/* SPDX-License-Identifier: MIT */
/* GpuDevice's memory: what programs make and share, and when its pages are the GPU's. */
#include "GpuDevice.h"
#include <IOKit/IOLib.h>

namespace {
enum : uint32_t {IdleTicks=2};                         /* a surface unused for a whole tick */
constexpr GpuAccess kSharedPages={ArmSmmu4KRead|ArmSmmu4KWrite,true};
constexpr uint64_t pageUp(uint64_t bytes) {return (bytes+GpuPageSize-1)&~uint64_t(GpuPageSize-1);}
}

/* ---- buffers */

/* Not its surfaces: any program can make those. */
uint64_t GpuDevice::keptLocked() const
{
    uint64_t has=0;
    for(const GpuConnection *c=connections_;c;c=c->next)if(c->render_server)has+=c->bytes;
    return has<config_.render_reserve?config_.render_reserve-has:0;
}
IOReturn GpuDevice::charge(uint64_t bytes,bool render_server)
{
    bool gave=false;
    IOReturn status=kIOReturnNoResources;
    for(bool last=false;;) {
        bool enough;                                   /* the idle surfaces' pages would be */
        {
            GpuHeld held(lock_);
            const uint64_t all=wired_+bytes+(render_server?0:keptLocked()),budget=config_.info.budget_bytes;
            if(all<=budget) {wired_+=bytes;status=kIOReturnSuccess;break;}
            uint64_t idle=0;
            for(const GpuSurfaceList &list:idle_)for(const GpuSurface *s=list.first;s;s=s->next_listed)idle+=s->memory.bytes();
            enough=all-idle<=budget;
        }
        if(last)break;
        const bool freed=giveBack(enough);             /* what was closed a moment ago may be all that is missing */
        gave|=freed;
        last=!freed;
    }
    if(gave)bury();
    return status;
}
void GpuDevice::refund(uint64_t bytes)
{
    GpuHeld held(lock_);
    wired_-=bytes;
}
GpuBuffer *GpuDevice::newBuffer(GpuConnection *c)
{
    auto *b=new GpuBuffer;
    if(!b)return nullptr;
    b->owner=c;b->range.owner=c->id;
    GpuHeld held(lock_);
    b->since=c->submitted;
    ++c->references;
    return b;
}
IOReturn GpuDevice::back(GpuBuffer *b)
{
    if(config_.space->dead() || config_.space->dmaQuarantined()) {
        GpuHeld held(lock_);
        wired_-=b->memory.bytes();
        return kIOReturnNotReady;
    }
    IOReturn status=b->memory.wired()?kIOReturnSuccess:b->memory.wire();
    bool exposed=false;
    if(!status && (status=config_.space->map(&b->range,b->memory,b->access,&exposed))) {
        if(exposed)b->memory.quarantine();
        else b->memory.unwire();
    }
    GpuHeld held(lock_);
    if(status) {
        if(!exposed)wired_-=b->memory.bytes();
    } else b->owner->bytes+=b->memory.bytes();
    return status;
}
void GpuDevice::unback(GpuBuffer *b)
{
    if(b->memory.quarantined())return;
    const uint64_t bytes=b->memory.bytes();
    const bool safe=config_.space->unmapSafe(&b->range);
    if(safe)b->memory.unwire();
    else b->memory.quarantine();
    GpuHeld held(lock_);
    if(safe)wired_-=bytes;
    if(b->owner->bytes>=bytes)b->owner->bytes-=bytes;
    else b->owner->bytes=0;
}
/* Addresses without pages. */
IOReturn GpuDevice::hollow(GpuBuffer *b,uint64_t bytes,uint64_t kept)
{
    IOReturn status=config_.space->reserve(&b->range,bytes,kept);
    if(status)return status;
    const GpuPower &power=config_.power;
    if((status=power.acquire(power.context)))return status;
    status=config_.space->hollow(&b->range);
    power.release(power.context);
    if(!status && !(b->bound=static_cast<GpuBuffer **>(IOMallocZero(bytes/GpuPageSize*sizeof *b->bound))))status=kIOReturnNoMemory;
    return status;
}
/* Under pages_: whose pages the range has by now. */
void GpuDevice::assign(GpuBuffer *sparse,const GpuBindRange &range,GpuBuffer *memory)
{
    for(uint32_t page=range.page;page<range.page+range.pages;++page) {
        GpuBuffer *const before=sparse->bound[page];
        sparse->bound[page]=memory;
        if(memory)++memory->bindings;
        if(!before || --before->bindings)continue;
        GpuHeld held(lock_);
        if(before->closed)whenIdleLocked(before,before->owner->last);
    }
}
void GpuDevice::rebind()
{
    for(;;) {
        GpuHeld pages(pages_);
        GpuJob *job;
        bool skipped;
        {
            GpuHeld held(lock_);
            if(!(job=scheduler_.takeBind()))break;
            skipped=job->skipped;
        }
        GpuBuffer *const memory=job->memory;
        if(!skipped) {
            if(config_.space->dead() || config_.space->dmaQuarantined())skipped=true;
            else if(memory && memory->applied!=GpuPurge::Keep)skipped=true;
            else {
                const IOReturn st=config_.space->rebind(&job->sparse->range,job->range(),job->ranges,
                    memory?&memory->memory:nullptr,memory?memory->access:GpuAccess{});
                if(st==kIOReturnSuccess)for(unsigned i=0;i<job->ranges;++i)assign(job->sparse,job->range()[i],memory);
                else {
                    skipped=true;
                    if(!config_.space->dead())for(unsigned i=0;i<job->ranges;++i)assign(job->sparse,job->range()[i],nullptr);
                }
            }
        }
        GpuHeld held(lock_);
        job->skipped=skipped;
        scheduler_.bound(job);
    }
    retired();
}
void GpuDevice::destroy(GpuBuffer *b)
{
    if(b->cpu)config_.services.unmap(b->cpu);
    if(b->range.mapped && !b->range.hollow && !b->memory.quarantined())unback(b);
    const uint32_t hollow=uint32_t(b->range.bytes/GpuPageSize);
    config_.space->release(&b->range);
    if(b->bound) {
        assign(b,{0,0,hollow},nullptr);
        IOFree(b->bound,hollow*sizeof *b->bound);
        refund(GpuBuffer::sparseBytes(hollow*uint64_t(GpuPageSize)));
    }
    b->memory.release();
    {
        GpuHeld held(lock_);
        dropLocked(b->owner);
    }
    delete b;
}
IOReturn GpuDevice::createBo(GpuConnection *c,void *task,const GpuBoCreate &request,GpuBoCreated *out)
{
    *out={};
    if(request.source==GpuBoSurface)
        return request.bytes || request.flags || request.object>UINT32_MAX?kIOReturnBadArgument:
            importSurface(c,task,uint32_t(request.object),out);
    const bool made=request.source==GpuBoNew,sparse=made && request.flags==GpuBoSparse;
    const unsigned allowed=sparse?unsigned(GpuBoSparse):made?GpuBoCached|GpuBoNoCpu|GpuBoGpuReadOnly|GpuBoUnbacked:unsigned(GpuBoGpuReadOnly);
    if(request.source>GpuBoPages || request.flags&~allowed || !request.bytes || request.bytes>GpuMemoryMaxBytes ||
        (made?request.object!=0:request.object%GpuPageSize || request.bytes%GpuPageSize))return kIOReturnBadArgument;
    if(config_.space->dead() || config_.space->dmaQuarantined())return kIOReturnNotReady;
    if(lost())return kIOReturnNotResponding;
    const uint64_t bytes=pageUp(request.bytes);
    const bool backed=!(request.flags&(GpuBoUnbacked|GpuBoSparse)),cached=!made || request.flags&GpuBoCached;
    const uint64_t charged=sparse?GpuBuffer::sparseBytes(bytes):backed?bytes:0,kept=c->render_server?0:RenderAddresses;
    IOReturn status=charged?charge(charged,c->render_server):kIOReturnSuccess;
    if(status)return status;
    GpuBuffer *b=newBuffer(c);
    if(!b)status=kIOReturnNoMemory;
    else if(sparse)status=hollow(b,bytes,kept);
    else {
        b->made=made;
        b->access={ArmSmmu4KRead|(request.flags&GpuBoGpuReadOnly?0u:unsigned(ArmSmmu4KWrite)),cached};
        status=made?b->memory.create(bytes,config_.output_bits,cached):b->memory.importTask(task,request.object,bytes,config_.output_bits);
        if(!status)status=config_.space->reserve(&b->range,bytes,kept);
    }
    if(status) {
        if(charged)refund(charged);
    } else if(backed)status=back(b);
    else if(!sparse)b->wanted=b->applied=GpuPurge::Empty;
    if(!status && made && !(request.flags&(GpuBoNoCpu|GpuBoSparse)) &&
        !(b->cpu=config_.services.map(b->memory.descriptor(),task,cached,&out->cpu)))status=kIOReturnNoMemory;
    if(!status) {
        GpuHeld held(lock_);
        out->iova=b->range.iova;out->bytes=bytes;
        /* Last: a program that guesses the handle may close it from here on. */
        out->handle=c->closed?0:addHandleLocked(c,GpuHandleEntry::Buffer,b);
        if(!out->handle)status=kIOReturnNoResources;
    }
    if(status) {
        if(b)destroy(b);
        bury();
        *out={};
    }
    return status;
}
/* last: the newest unfinished job that could use it. When that is done the next older one takes over, down to the first since the buffer
 * was made: a queue that waits for long holds up nothing that is younger than its jobs. */
void GpuDevice::whenIdleLocked(GpuBuffer *b,GpuJob *last)
{
    if(b->idle_at)b->unlinkIdle();
    b->linkIdle(last && last->serial>b->since?last->idle:b->owner->idle);
}
IOReturn GpuDevice::setBoState(GpuConnection *c,const GpuBoState &request,uint32_t *before)
{
    if(request.zero || request.state>GpuBoEmpty)return kIOReturnBadArgument;
    const auto state=GpuPurge(request.state);
    if(state==GpuPurge::Keep && (config_.space->dead() || config_.space->dmaQuarantined()))return kIOReturnNotReady;
    const auto buffer=[&] {
        GpuHandleEntry *e=entryLocked(c,request.handle,1u<<GpuHandleEntry::Buffer);
        return e && e->buffer->made?e->buffer:nullptr;
    };
    uint64_t missing=0,charged=0;                      /* charge() may need pages_ itself */
    IOReturn status;
    do {
        if(missing && (status=charge(missing,c->render_server)))return status;
        charged=missing;missing=0;status=kIOReturnSuccess;
        GpuHeld pages(pages_);                         /* no buffer goes away and no state is applied meanwhile */
        GpuBuffer *b;
        {
            GpuHeld held(lock_);
            b=buffer();
            if(!b)status=kIOReturnBadArgument;
            else if(state==GpuPurge::Keep && b->memory.quarantined()) {status=kIOReturnNotReady;b=nullptr;}
            else if(state!=GpuPurge::Keep && b->kept) {status=kIOReturnBusy;b=nullptr;}
            else if(state==GpuPurge::Keep && b->applied!=GpuPurge::Keep && !charged)missing=b->memory.bytes();
            else {
                *before=uint32_t(b->wanted);
                b->wanted=state;
                if(state!=GpuPurge::Keep && b->applied==GpuPurge::Keep)whenIdleLocked(b,c->last);
            }
        }
        if(missing || !b || b->applied==GpuPurge::Keep)continue;
        if(b->memory.purge(state)==GpuPurge::Empty)*before=GpuBoEmpty;
        if(state!=GpuPurge::Keep)b->applied=state;
        else {
            status=back(b);
            charged=0;
            if(status) {b->memory.purge(b->applied);b->wanted=b->applied;}
            else b->applied=GpuPurge::Keep;
        }
    } while(missing);
    if(charged)refund(charged);
    GpuCallEnter(sweeper_);
    return status;
}

/* ---- surfaces */

IOReturn GpuDevice::importSurface(GpuConnection *c,void *task,uint32_t id,GpuBoCreated *out)
{
    void *surface=nullptr;
    IOMemoryDescriptor *memory=nullptr;
    uint64_t offset=0,bytes=0;
    if(!config_.services.surface(task,id,&surface,&memory,&offset,&bytes))return kIOReturnNotFound;
    return useSurface(c,surface,memory,offset,bytes,out);
}
IOReturn GpuDevice::useSurface(GpuConnection *c,void *surface,IOMemoryDescriptor *memory,uint64_t offset,uint64_t bytes,GpuBoCreated *out)
{
    const GpuServices &services=config_.services;
    if(config_.space->dead() || config_.space->dmaQuarantined()) {services.surface_done(surface,nullptr);return kIOReturnNotReady;}
    void *const watch=services.surface_watch(surface);  /* the surface's own for this device, however often it is imported */
    if(!watch) {services.surface_done(surface,nullptr);return kIOReturnNoMemory;}
    const uint64_t into=offset%GpuPageSize;
    IOReturn status=kIOReturnSuccess;
    {
        GpuHeld held(lock_);
        GpuSurface *s=surfaceLocked(surface);
        if(!s && !(s=new GpuSurface))status=kIOReturnNoMemory;
        if(!status && !s->surface) {
            status=s->memory.import(memory,offset-into,pageUp(into+bytes),config_.output_bits);
            if(!status)status=config_.space->reserve(&s->range,s->memory.bytes(),c->render_server?0:RenderAddresses);
            if(status) {s->memory.release();delete s;}
            else {s->surface=surface;s->watch=watch;surface=nullptr;s->next=surfaces_;surfaces_=s;}
        }
        if(!status) {
            ++s->handles;
            askLocked(s,c->render_server);             /* it is about to be used */
            out->handle=c->closed?0:addHandleLocked(c,GpuHandleEntry::Surface,s);
            out->iova=s->range.iova+into;out->bytes=bytes;
            if(!out->handle) {--s->handles;status=kIOReturnNoResources;}
        }
    }
    if(surface)services.surface_done(surface,watch);
    if(status)GpuCallEnter(sweeper_);
    return status;
}
/* worker_ is their thread: wiring a large surface takes milliseconds, most of them for zeroing its pages. */
void GpuDevice::askLocked(GpuSurface *s,bool render_server)
{
    if(s->pages==GpuSurfacePages::Wired)return;
    if(render_server && !s->for_render_server) {
        s->for_render_server=true;
        if(s->listed_at) {asked_[false].remove(s);asked_[true].add(s);}
    }
    if(s->pages!=GpuSurfacePages::Cold)return;
    s->pages=GpuSurfacePages::Asked;++s->jobs;
    s->asked=GpuNow();
    asked_[s->for_render_server].add(s);
    GpuCallEnter(worker_);
}
void GpuDevice::useLocked(GpuSurface *s)
{
    if(!s->jobs++ && s->listed_at)idle_[s->purgeable].remove(s);
}
void GpuDevice::leaveLocked(GpuSurface *s)
{
    if(--s->jobs)return;
    s->idle_since=ticks_;
    if(s->pages==GpuSurfacePages::Wired)idle_[s->purgeable].add(s);
}
void GpuDevice::work()
{
    for(;;) {
        GpuSurface *s;
        bool render_server;
        {
            GpuHeld held(lock_);
            GpuSurfaceList &list=asked_[asked_[true].first!=nullptr];   /* the screen waits for the render server */
            if(!(s=list.first))break;
            list.remove(s);
            render_server=s->for_render_server;
        }
        IOReturn status=charge(s->memory.bytes(),render_server);
        if(!status && (status=pin(s)) && !s->memory.quarantined())refund(s->memory.bytes());
        {
            GpuHeld held(lock_);
            s->pages=status?GpuSurfacePages::Cold:GpuSurfacePages::Wired;
            s->for_render_server=false;
            if(!status)surface_bytes_+=s->memory.bytes();
            unsigned lost=0;
            scheduler_.eachPending([&](GpuJob *job) {
                for(unsigned i=0;i<job->surfaces;++i)if(job->surface()[i]==s) {
                    --job->cold;
                    if(status) {lost+=!job->skipped;job->skipped=true;}
                }
            });
            if(lost) {
                char line[96];
                snprintf(line,sizeof line,"a surface's pages cannot be the GPU's (%#x): skipped %u jobs",unsigned(status),lost);
                config_.power.log(line);
            }
            const auto took=uint32_t(GpuAbsToNs(GpuNow()-s->asked)/1000);
            if(arrivals_.add(took))arrivals_.longest=took;
            leaveLocked(s);
        }
        drive();
    }
    drive();
}
IOReturn GpuDevice::pin(GpuSurface *s)
{
    if(config_.space->dead() || config_.space->dmaQuarantined())return kIOReturnNotReady;
    IOReturn status=s->memory.wire();
    bool exposed=false;
    if(!status && (status=config_.space->map(&s->range,s->memory,kSharedPages,&exposed))) {
        if(exposed)s->memory.quarantine();
        else s->memory.unwire();
    }
    return status;
}
void GpuDevice::unpin(GpuSurface *s)
{
    const uint64_t bytes=s->memory.bytes();
    const bool safe=config_.space->unmapSafe(&s->range);
    if(safe) {
        s->memory.unwire();
        s->memory.settlePurge();
    } else {
        s->memory.quarantine();
    }
    GpuHeld held(lock_);
    if(safe)wired_-=bytes;
    surface_bytes_-=bytes;
}
void GpuDevice::destroy(GpuSurface *s)
{
    if(s->range.mapped)unpin(s);
    config_.space->release(&s->range);
    s->memory.release();
    if(s->written.timeline) {
        GpuHeld held(lock_);
        dropTimelineLocked(s->written.timeline);
    }
    config_.services.surface_done(s->surface,s->watch);
    delete s;
}
IOReturn GpuDevice::waitMoment(const GpuMoment &moment,uint64_t deadline,GpuRun *run)
{
    const IOReturn status=sleep(&moment.timeline->waiting,nullptr,deadline,[&] {return moment.timeline->reached()>=moment.value;});
    GpuRun last;
    if(!status && scheduler_.ran(moment,&last) && last.done>run->done)*run=last;
    return status;
}
GpuSurface *GpuDevice::surfaceLocked(const void *surface) const
{
    GpuSurface *s=surfaces_;
    while(s && s->surface!=surface && s->watch!=surface)s=s->next;
    return s;
}
void GpuDevice::surfacePurgeable(const void *watch,bool purgeable)
{
    GpuHeld held(lock_);
    GpuSurface *s=surfaceLocked(watch);
    if(!s || s->purgeable==purgeable)return;
    useLocked(s);
    s->purgeable=purgeable;
    leaveLocked(s);
}
IOReturn GpuDevice::waitSurface(const void *surface,uint64_t deadline,GpuRun *run)
{
    GpuMoment written;
    {
        GpuHeld held(lock_);
        const GpuSurface *s=surfaceLocked(surface);
        if(!s || !s->written.timeline)return kIOReturnSuccess;
        written=s->written;++written.timeline->references;
    }
    const IOReturn status=waitMoment(written,deadline,run);
    {
        GpuHeld held(lock_);
        dropTimelineLocked(written.timeline);
    }
    return status;
}
IOReturn GpuDevice::waitSurfaceMemory(const IOMemoryDescriptor *memory,uint64_t deadline,GpuRun *run)
{
    if(!__atomic_load_n(&started_,__ATOMIC_ACQUIRE) || !memory)return kIOReturnNotReady;
    GpuRun ignored{};
    GpuRun *const outRun=run?run:&ignored;
    enum : size_t {InlineMoments=16};
    GpuMoment inlineMoments[InlineMoments];
    GpuMoment *moments=inlineMoments;
    size_t count=0,capacity=InlineMoments;
    bool matched=false;
    bool oom=false;
    {
        GpuHeld held(lock_);
        for(const GpuSurface *s=surfaces_;s;s=s->next) {
            if(s->memory.descriptor()!=memory)continue;
            matched=true;
            if(!s->written.timeline)continue;
            if(count==capacity) {
                const size_t nextCap=capacity*2;
                GpuMoment *grown=IONew(GpuMoment,nextCap);
                if(!grown) {
                    for(size_t i=0;i<count;++i)dropTimelineLocked(moments[i].timeline);
                    oom=true;
                    break;
                }
                for(size_t i=0;i<count;++i)grown[i]=moments[i];
                if(moments!=inlineMoments)IODelete(moments,GpuMoment,capacity);
                moments=grown;capacity=nextCap;
            }
            ++s->written.timeline->references;
            moments[count++]=s->written;
        }
    }
    if(oom) {
        if(moments!=inlineMoments)IODelete(moments,GpuMoment,capacity);
        bury();
        return kIOReturnNoMemory;
    }
    if(!matched)return kIOReturnNotFound;
    IOReturn status=kIOReturnSuccess;
    for(size_t i=0;i<count;++i) {
        if(status==kIOReturnSuccess)status=waitMoment(moments[i],deadline,outRun);
    }
    if(count) {
        {
            GpuHeld held(lock_);
            for(size_t i=0;i<count;++i)dropTimelineLocked(moments[i].timeline);
        }
        bury();
    }
    if(moments!=inlineMoments)IODelete(moments,GpuMoment,capacity);
    return status;
}

/* ---- giving back */

/* One buffer or surface; false when nothing is left. A program that waits for pages_ gets its turn in between.
 * To wire a large surface again takes milliseconds, so one that no job names keeps its pages while there is memory. It gives them back after
 * a whole tick when its owner made it purgeable or the system is short of memory, and at once when needed says that others need the bytes. */
bool GpuDevice::giveBack(bool needed)
{
    GpuHeld pages(pages_);
    GpuBuffer *b=nullptr;
    GpuSurface *gone=nullptr,*cold=nullptr;
    bool closed=false;                                 /* else its program may still close it, which brings it back here */
    {
        GpuHeld held(lock_);
        for(GpuConnection *c=connections_;c && !b;c=c->next)b=c->idle;
        if(b) {b->unlinkIdle();closed=b->closed;}
        if(!b)for(GpuSurface **at=&surfaces_;*at;at=&(*at)->next) {
            GpuSurface *s=*at;
            if(s->jobs || s->handles)continue;
            gone=s;*at=s->next;
            useLocked(s);
            break;
        }
        if(!b && !gone) {
            const auto due=[&](GpuSurface *s) {return s && (needed || ticks_-s->idle_since>=IdleTicks);};
            GpuSurface *const purgeable=idle_[true].first,*const oldest=idle_[false].first;
            cold=due(purgeable)?purgeable:due(oldest) && (needed || GpuMemoryShort())?oldest:nullptr;
            if(cold) {useLocked(cold);cold->pages=GpuSurfacePages::Leaving;}
        }
    }
    if(b) {
        if(closed) {if(!b->bindings)destroy(b);}       /* else assign() brings it back */
        else if(b->wanted!=GpuPurge::Keep && b->applied==GpuPurge::Keep) {
            unback(b);
            if(!b->memory.quarantined())b->memory.purge(b->wanted);
            b->applied=b->wanted;
        }
    } else if(gone)destroy(gone);
    else if(cold) {
        unpin(cold);
        GpuHeld held(lock_);
        cold->pages=GpuSurfacePages::Cold;
        leaveLocked(cold);
        if(cold->jobs)askLocked(cold,false);           /* a job came meanwhile */
    }
    return b || gone || cold;
}
void GpuDevice::sweep()
{
    while(giveBack(false)) {}
    bury();
}
void GpuDevice::tick()
{
    if(!started_)return;
    __atomic_fetch_add(&ticks_,1,__ATOMIC_RELAXED);
    GpuCallEnter(sweeper_);
}
void GpuDevice::sweepCall(void *self,void *)
{
    auto *device=static_cast<GpuDevice *>(self);
    device->retired();                                 /* place() may already have seen the fence */
    device->probe();
    device->sweep();
}
void GpuDevice::probe()
{
    const uint32_t tick=__atomic_load_n(&ticks_,__ATOMIC_RELAXED);
    if(tick==probed_)return;
    probed_=tick;
    if(lost() || config_.space->dead() || config_.space->dmaQuarantined())return;
    const GpuPower &power=config_.power;
    if(!scheduler_.running() || power.acquire(power.context))return;
    bool well=true;
    {
        GpuHeld held(lock_);
        if(!lost_ && !config_.space->dead() && !config_.space->dmaQuarantined())well=scheduler_.tick();
    }
    power.release(power.context);
    if(!well)power.ring_failed(power.context);
}
