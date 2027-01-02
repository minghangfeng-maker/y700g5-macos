/* SPDX-License-Identifier: MIT */
#include "GpuDevice.h"
#include <IOKit/IOLib.h>
#include <string.h>

template<class T> static T read(const uint8_t *&at) {T v;memcpy(&v,at,sizeof v);at+=sizeof v;return v;}

IOReturn GpuDevice::start(const GpuDeviceConfig &config)
{
    config_=config;
    if(!pages_.init() || !lock_.init() || !scheduler_.init(config.rings) || !(sweeper_=GpuCallAllocate(sweepCall,this)) ||
        !(worker_=GpuCallAllocate(workCall,this)) || !(binder_=GpuCallAllocate(bindCall,this)))
        return kIOReturnNoMemory;
    if(config_.space)config_.space->setDeadCallback([](void *c) {static_cast<GpuDevice *>(c)->lose();},this);
    __atomic_store_n(&started_,true,__ATOMIC_RELEASE);
    return kIOReturnSuccess;
}

/* ---- connections */

GpuConnection *GpuDevice::open(GpuPage *page,void *page_owner,int pid,const char *name,bool render_server)
{
    auto *c=new GpuConnection;
    if(!c)return nullptr;
    c->pid=pid;c->render_server=render_server;c->page_owner=page_owner;c->slots.page=page;
    snprintf(c->name,sizeof c->name,"%s",name);
    GpuHeld held(lock_);
    c->id=next_id_++;
    page->lost=lost_;page->clock_zero=clock_zero_;
    c->next=connections_;connections_=c;
    return c;
}
void GpuDevice::close(GpuConnection *c)
{
    GpuJob *marked;
    {
        GpuHeld held(lock_);
        __atomic_store_n(&c->closed,true,__ATOMIC_RELEASE);
        marked=skipLocked(c,nullptr);
        for(size_t i=0;i<c->capacity;++i)if(c->handles[i].kind)dropHandleLocked(c,c->handles[i]);
        c->slots.wake();
    }
    mark(marked);
    arm();
    GpuCallEnter(sweeper_);
    drive();
    bury();
}
void GpuDevice::forget(GpuConnection *c)
{
    {
        GpuHeld held(lock_);
        dropLocked(c);
    }
    bury();
}
void GpuDevice::dropLocked(GpuConnection *c)
{
    if(--c->references)return;
    GpuConnection **at=&connections_;
    while(*at!=c)at=&(*at)->next;
    *at=c->next;
    c->next=buried_;buried_=c;
}
void GpuDevice::dropTimelineLocked(GpuTimeline *t)
{
    if(--t->references)return;
    if(!t->shared) {delete t;return;}
    *sharedLocked(t->shared)=t->next_shared;
    t->next_shared=buried_events_;buried_events_=t;
}
void GpuDevice::bury()
{
    GpuConnection *dead;
    GpuTimeline *events;
    {
        GpuHeld held(lock_);
        dead=buried_;buried_=nullptr;
        events=buried_events_;buried_events_=nullptr;
    }
    while(GpuConnection *c=dead) {
        dead=c->next;
        config_.services.page_done(c->page_owner);
        delete[] c->handles;
        delete c;
    }
    while(GpuTimeline *t=events) {
        events=t->next_shared;
        config_.services.event_done(t->shared);
        delete t;
    }
}

/* ---- handles */

GpuHandleEntry *GpuDevice::entryLocked(GpuConnection *c,uint64_t handle,unsigned kinds)
{
    const uint32_t index=uint32_t(handle)-1;
    if(index>=c->capacity)return nullptr;
    GpuHandleEntry &e=c->handles[index];
    return e.generation==uint32_t(handle>>32) && (kinds>>e.kind&1) && e.kind?&e:nullptr;
}
uint64_t GpuDevice::addHandleLocked(GpuConnection *c,GpuHandleEntry::Kind kind,void *object)
{
    size_t i=c->free_from;
    while(i<c->capacity && c->handles[i].kind)++i;
    if(i==c->capacity) {
        const size_t capacity=i?2*i:256;
        GpuHandleEntry *wider=capacity<=MaxHandles?new GpuHandleEntry[capacity]:nullptr;
        if(!wider)return 0;
        for(size_t k=0;k<i;++k)wider[k]=c->handles[k];
        delete[] c->handles;
        c->handles=wider;c->capacity=capacity;
    }
    c->free_from=i+1;
    GpuHandleEntry &e=c->handles[i];
    e.kind=kind;++e.generation;e.buffer=static_cast<GpuBuffer *>(object);
    return uint64_t(e.generation)<<32|(i+1);
}
IOReturn GpuDevice::addTimelineLocked(GpuConnection *c,GpuTimeline *t,GpuHandleEntry::Kind kind,uint64_t *handle,uint32_t *slot)
{
    GpuView *view=t->views;
    while(view && view->slots!=&c->slots)view=view->next;
    if(!view) {
        const int taken=c->slots.take();
        if(taken<0)return kIOReturnNoResources;
        if(!(view=new GpuView)) {c->slots.give(uint32_t(taken));return kIOReturnNoMemory;}
        view->slots=&c->slots;view->slot=uint32_t(taken);
        GpuHeld held(scheduler_.completion());
        c->slots.store(view->slot,t->value);
        view->link(t->views);
    }
    ++view->handles;
    *slot=view->slot;
    if((*handle=addHandleLocked(c,kind,t))) {entryLocked(c,*handle,~0u)->view=view;return kIOReturnSuccess;}
    dropViewLocked(view);
    return kIOReturnNoResources;
}
void GpuDevice::dropViewLocked(GpuView *view)
{
    if(--view->handles)return;
    GpuSlots *const slots=view->slots;
    {
        GpuHeld held(scheduler_.completion());
        view->unlink();
        slots->store(view->slot,UINT64_MAX);           /* whoever waits for it is done waiting */
    }
    slots->give(view->slot);
    slots->wake();
    delete view;
}
void GpuDevice::dropHandleLocked(GpuConnection *c,GpuHandleEntry &e)
{
    const GpuHandleEntry::Kind kind=e.kind;
    if(kind==GpuHandleEntry::Buffer) {e.buffer->closed=true;whenIdleLocked(e.buffer,c->last);}
    if(kind==GpuHandleEntry::Surface)--e.surface->handles;
    if(kind==GpuHandleEntry::Queue || kind==GpuHandleEntry::Event) {
        GpuTimeline *t=e.timeline;
        dropViewLocked(e.view);
        if(kind==GpuHandleEntry::Queue) {
            c->slots.give(t->faults.slot);
            GpuHeld held(scheduler_.completion());
            t->faults={};
        }
        dropTimelineLocked(t);
    }
    e.kind=GpuHandleEntry::None;e.view=nullptr;
    const size_t index=size_t(&e-c->handles);
    if(index<c->free_from)c->free_from=index;
}
IOReturn GpuDevice::closeHandle(GpuConnection *c,uint64_t handle)
{
    {
        GpuHeld held(lock_);
        GpuHandleEntry *e=entryLocked(c,handle,~0u);
        if(!e)return kIOReturnBadArgument;
        dropHandleLocked(c,*e);
    }
    bury();
    GpuCallEnter(sweeper_);
    return kIOReturnSuccess;
}

/* ---- timelines */

IOReturn GpuDevice::createQueue(GpuConnection *c,GpuQueueCreated *out)
{
    *out={};
    auto *t=new GpuTimeline;
    if(!t)return kIOReturnNoMemory;
    GpuHeld held(lock_);
    const int fault=c->closed?-1:c->slots.take();
    IOReturn status=fault<0?kIOReturnNoResources:addTimelineLocked(c,t,GpuHandleEntry::Queue,&out->handle,&out->value_slot);
    if(status) {
        if(fault>=0)c->slots.give(uint32_t(fault));
        delete t;
        return status;
    }
    out->fault_slot=uint32_t(fault);
    c->slots.store(out->fault_slot,0);
    GpuHeld completion(scheduler_.completion());
    t->faults={&c->slots,out->fault_slot};
    return kIOReturnSuccess;
}
IOReturn GpuDevice::createEvent(GpuConnection *c,void *task,uint32_t port,uint64_t initial,GpuEventCreated *out)
{
    *out={};
    if(port && initial)return kIOReturnBadArgument;
    void *shared=port?config_.services.event(task,port):nullptr;
    if(port && !shared)return kIOReturnBadArgument;
    IOReturn status=kIOReturnAborted;
    {
        GpuHeld held(lock_);
        GpuTimeline **const at=shared?sharedLocked(shared):nullptr,*t=at?*at:nullptr;
        if(t)++t->references;
        else if((t=new GpuTimeline)) {
            t->value=shared?config_.services.event_value(shared):initial;
            if(at) {t->shared=shared;shared=nullptr;*at=t;}
        } else status=kIOReturnNoMemory;
        if(t && !c->closed)status=addTimelineLocked(c,t,GpuHandleEntry::Event,&out->handle,&out->value_slot);
        if(t && status)dropTimelineLocked(t);
    }
    if(shared)config_.services.event_done(shared);
    if(status)bury();
    return status;
}
GpuTimeline **GpuDevice::sharedLocked(const void *shared)
{
    GpuTimeline **at=&shared_[reinterpret_cast<uintptr_t>(shared)*UINT64_C(0x9e3779b97f4a7c15)>>58];
    while(*at && (*at)->shared!=shared)at=&(*at)->next_shared;
    return at;
}
/* Whether what its held jobs wait for has to be looked at again: the event moved, or nobody will be told of it any more. */
bool GpuDevice::followLocked(GpuTimeline *t)
{
    const uint64_t before=t->reached(),now=config_.services.event_value(t->shared);
    {
        GpuHeld held(scheduler_.completion());
        t->advance(now);
    }
    const bool told=t->armed && t->armed<=t->reached();
    if(told)t->armed=0;
    return told || t->reached()!=before;
}
void GpuDevice::awaitLocked(GpuTimeline *t,uint64_t value)
{
    if(t->armed && t->armed<=value)return;
    t->armed=value;
    if(t->to_arm)return;
    t->to_arm=true;++t->references;
    t->next_to_arm=to_arm_;to_arm_=t;
}
void GpuDevice::arm()
{
    bool any=false;
    while(__atomic_load_n(&to_arm_,__ATOMIC_RELAXED)) {
        GpuTimeline *t;
        uint64_t value;
        {
            GpuHeld held(lock_);
            if(!(t=to_arm_))break;
            to_arm_=t->next_to_arm;
            t->to_arm=false;
            value=t->armed;
        }
        const bool refused=value && config_.services.event_notify(t->shared,value);
        GpuJob *marked=nullptr;
        {
            GpuHeld held(lock_);
            if(refused) {                              /* no memory to be told with: what waits runs nothing and still signals */
                {
                    GpuHeld completion(scheduler_.completion());
                    for(GpuJob *job=t->held.first;job;job=job->next)job->skipped=true;
                }
                t->armed=0;
                marked=lineUpLocked(t->held);
            }
            dropTimelineLocked(t);
        }
        mark(marked);
        any=true;
    }
    if(any)bury();
}
IOReturn GpuDevice::signal(GpuConnection *c,const GpuPoint &point)
{
    GpuJob *marked;
    GpuTimeline *shared=nullptr;
    {
        GpuHeld held(lock_);
        const GpuHandleEntry *e=entryLocked(c,point.handle,1u<<GpuHandleEntry::Event);
        if(!e)return kIOReturnBadArgument;
        {
            GpuHeld completion(scheduler_.completion());
            e->timeline->advance(point.value);
        }
        marked=lineUpLocked(e->timeline->held);
        if(e->timeline->shared) {shared=e->timeline;++shared->references;}
    }
    mark(marked);
    arm();
    drive();
    if(shared) {
        config_.services.event_signal(shared->shared,point.value);
        {
            GpuHeld held(lock_);
            dropTimelineLocked(shared);
        }
        bury();
    }
    return kIOReturnSuccess;
}
/* On a thread that all of IOSurface's listeners share. */
void GpuDevice::eventSignaled(const void *shared)
{
    GpuJob *marked=nullptr;
    {
        GpuHeld held(lock_);
        GpuTimeline *const t=*sharedLocked(shared);
        if(t && followLocked(t))marked=lineUpLocked(t->held);
    }
    mark(marked);
    arm();
    if(config_.power.awake(config_.power.context))drive();
    else GpuCallEnter(worker_);
}

IOReturn GpuDevice::wait(GpuConnection *c,const void *input,size_t bytes)
{
    const auto *at=static_cast<const uint8_t *>(input);
    if(bytes<sizeof(GpuWait))return kIOReturnBadArgument;
    const auto request=read<GpuWait>(at);
    if(!request.count || request.flags&~GpuWaitAny || bytes!=sizeof request+request.count*uint64_t(sizeof(GpuPoint)))
        return kIOReturnBadArgument;
    struct Slot {uint32_t slot;uint64_t value;};
    Slot few[8],*slots=request.count<=8?few:IONewData(Slot,request.count);
    if(!slots)return kIOReturnNoMemory;
    IOReturn status=kIOReturnSuccess;
    {
        GpuHeld held(lock_);
        for(uint32_t i=0;i<request.count;++i) {
            const auto point=read<GpuPoint>(at);
            const GpuHandleEntry *e=entryLocked(c,point.handle,1u<<GpuHandleEntry::Queue|1u<<GpuHandleEntry::Event);
            if(!e || e->timeline->shared) {status=kIOReturnBadArgument;break;}
            slots[i]={e->view->slot,point.value};
        }
    }
    if(!status)status=sleep(&c->slots.waiting,&c->closed,request.deadline,[&] {
        uint32_t reached=0;
        for(uint32_t i=0;i<request.count;++i)reached+=c->slots.load(slots[i].slot)>=slots[i].value;
        return request.flags&GpuWaitAny?reached!=0:reached==request.count;
    });
    if(slots!=few)IODeleteData(slots,Slot,request.count);
    return status;
}

/* ---- jobs */

GpuJob *GpuDevice::newJob(size_t ibs,size_t surfaces,size_t waits,size_t signals,size_t ranges)
{
    auto *job=static_cast<GpuJob *>(IOMallocZero(GpuJob::bytes(ibs,surfaces,waits,signals,ranges)));   /* its defaults are zeros */
    if(!job)return nullptr;
    job->ibs=uint16_t(ibs);job->surfaces=uint16_t(surfaces);job->waits=uint16_t(waits);job->signals=uint16_t(signals);job->ranges=uint16_t(ranges);
    return job;
}
void GpuDevice::deleteJob(GpuJob *job) {IOFree(job,GpuJob::bytes(job->ibs,job->surfaces,job->waits,job->signals,job->ranges));}

/* These fill the job from what the caller gave and take a reference on everything it names; what is null was not reached. */
IOReturn GpuDevice::queueLocked(GpuConnection *c,GpuJob *job,uint64_t handle)
{
    if(lost_)return kIOReturnNotResponding;
    if(config_.space->dead() || config_.space->dmaQuarantined())return kIOReturnNotReady;
    if(c->revoked())return kIOReturnNotPermitted;
    if(c->unfinished==GpuConnection::MaxJobs)return kIOReturnNoResources;
    const GpuHandleEntry *queue=entryLocked(c,handle,1u<<GpuHandleEntry::Queue);
    if(c->closed || !queue)return kIOReturnBadArgument;
    job->queue=queue->timeline;++job->queue->references;
    return kIOReturnSuccess;
}
/* The caller's waits, then the signals. */
bool GpuDevice::pointsLocked(GpuConnection *c,GpuJob *job,const uint8_t *at)
{
    const auto moments=[&](GpuMoment *out,unsigned count,unsigned kinds) {
        for(unsigned i=0;i<count;++i) {
            const auto point=read<GpuPoint>(at);
            const GpuHandleEntry *e=entryLocked(c,point.handle,kinds);
            if(!e)return false;
            out[i]={e->timeline,point.value};++e->timeline->references;
        }
        return true;
    };
    return moments(job->wait()+job->surfaces,job->waits-job->surfaces,1u<<GpuHandleEntry::Queue|1u<<GpuHandleEntry::Event) &&
        moments(job->signal(),job->signals,1u<<GpuHandleEntry::Event);
}
IOReturn GpuDevice::resolveLocked(GpuConnection *c,GpuJob *job,const GpuSubmit &request,const uint8_t *at)
{
    if(const IOReturn status=queueLocked(c,job,request.queue))return status;
    for(unsigned i=0;i<request.ibs;++i) {
        const auto ib=job->ib()[i]=read<GpuIb>(at);
        if(ib.flags&~unsigned(GpuIbBegins) || !ib.dwords || ib.dwords>MaxIbDwords || ib.iova%4 || !config_.space->readable(c->id,ib.iova,ib.dwords*UINT64_C(4)))
            return kIOReturnBadArgument;
    }
    for(unsigned i=0,reads=0;i<request.surfaces;++i) {
        const auto use=read<GpuSurfaceUse>(at);
        const GpuHandleEntry *e=entryLocked(c,use.bo,1u<<GpuHandleEntry::Surface);
        if(!e || use.zero || !use.access || use.access&~unsigned(GpuSurfaceRead|GpuSurfaceWrite))return kIOReturnBadArgument;
        job->surface()[use.access&GpuSurfaceWrite?job->writes++:request.surfaces-++reads]=e->surface;
        useLocked(e->surface);
    }
    return pointsLocked(c,job,at)?kIOReturnSuccess:kIOReturnBadArgument;
}
/* The buffers need no reference: closed ones outlive the jobs submitted before. */
IOReturn GpuDevice::resolveLocked(GpuConnection *c,GpuJob *job,const GpuBind &request,const uint8_t *at)
{
    if(const IOReturn status=queueLocked(c,job,request.queue))return status;
    const GpuHandleEntry *sparse=entryLocked(c,request.bo,1u<<GpuHandleEntry::Buffer),
        *memory=request.memory?entryLocked(c,request.memory,1u<<GpuHandleEntry::Buffer):nullptr;
    if(!sparse || !sparse->buffer->bound || (request.memory && (!memory || !memory->buffer->made || memory->buffer->wanted!=GpuPurge::Keep)) ||
        !pointsLocked(c,job,at))return kIOReturnBadArgument;
    at+=(size_t(request.waits)+request.signals)*sizeof(GpuPoint);
    const auto fits=[](uint32_t page,uint32_t pages,uint64_t bytes) {return (uint64_t(page)+pages)*GpuPageSize<=bytes;};
    for(unsigned i=0,end=0;i<request.ranges;++i) {
        const auto r=job->range()[i]=read<GpuBindRange>(at);
        if(!r.pages || r.page<end || !fits(r.page,r.pages,sparse->buffer->range.bytes) ||
            (memory?!fits(r.memory_page,r.pages,memory->buffer->memory.bytes()):r.memory_page!=0))return kIOReturnBadArgument;
        end=r.page+r.pages;
    }
    job->sparse=sparse->buffer;
    if(memory) {
        job->memory=memory->buffer;job->memory->kept=true;
        job->memory->since=0;                          /* an older job may know the sparse buffer's addresses */
    }
    return kIOReturnSuccess;
}
/* The jobs to be marked. */
GpuJob *GpuDevice::appendLocked(GpuConnection *c,GpuJob *job)
{
    job->owner=c;++c->references;++c->unfinished;
    job->context=c->id;
    job->value=++job->queue->submitted;
    job->serial=++c->submitted;
    job->earlier=c->last;
    if(c->last)c->last->later=job;else c->first=job;
    c->last=job;
    GpuJobList submitted;
    submitted.add(job);
    return lineUpLocked(submitted);
}
/* The first moment that nothing in the line brings about. */
static GpuMoment missing(GpuJob *job)
{
    if(!job->queue->certain(job->value-1))return {job->queue,job->value-1};
    if(!job->skipped)for(unsigned i=job->surfaces;i<job->waits;++i)
        if(const GpuMoment &moment=job->wait()[i];!moment.timeline->certain(moment.value))return moment;
    return {};
}
GpuJob *GpuDevice::lineUpLocked(GpuJobList &released)
{
    GpuJobList jobs;
    GpuJob *marked=nullptr;
    jobs.add(released);
    while(GpuJob *job=jobs.pop()) {
        const GpuMoment moment=missing(job);
        if((job->held_by=moment.timeline)) {
            GpuTimeline *const t=moment.timeline;
            t->held.add(job);
            if(!t->shared)continue;
            if(followLocked(t))jobs.add(t->held);
            else awaitLocked(t,moment.value);
            continue;
        }
        if(!job->skipped) {
            for(unsigned i=0;i<job->surfaces;++i) {
                GpuSurface *s=job->surface()[i];
                if(s->written.timeline && s->written.timeline->reached()<s->written.value) {
                    job->wait()[i]=s->written;
                    ++s->written.timeline->references;
                }
                if(s->pages!=GpuSurfacePages::Wired) {++job->cold;askLocked(s,job->owner->render_server);}
            }
            for(unsigned i=0;i<job->writes;++i) {
                GpuMoment &written=job->surface()[i]->written;
                ++job->queue->references;
                if(written.timeline)dropTimelineLocked(written.timeline);
                written={job->queue,job->value};
            }
            if(job->writes) {job->marking=true;job->next_marked=marked;marked=job;}
        }
        job->desktop=job->owner->render_server;
        scheduler_.add(job);
        const auto comes=[&](GpuTimeline *t,uint64_t value) {
            if(t->coming>=value)return;
            t->coming=value;
            jobs.add(t->held);
        };
        comes(job->queue,job->value);
        for(unsigned i=0;i<job->signals;++i)comes(job->signal()[i].timeline,job->signal()[i].value);
    }
    return marked;
}
/* What the connection submitted, on this queue or any, and no ring has runs nothing and still signals; so does what a recovery takes back
 * from one. */
GpuJob *GpuDevice::skipLocked(GpuConnection *c,const GpuTimeline *queue)
{
    GpuJobList released;
    {
        GpuHeld completion(scheduler_.completion());
        for(GpuJob *job=c->first;job;job=job->later)job->skipped|=!queue || job->queue==queue;
    }
    for(GpuJob *job=c->first;job;job=job->later)if(job->skipped && job->held_by)released.add(job->held_by->held);
    return lineUpLocked(released);
}
/* Once the jobs count as their surfaces' last writes, so that a lock which takes a mark off waits for them. */
void GpuDevice::mark(GpuJob *job)
{
    while(job) {
        GpuJob *const next=job->next_marked;
        for(unsigned i=0;i<job->writes;++i)config_.services.surface_written(job->surface()[i]->watch);
        __atomic_store_n(&job->marking,false,__ATOMIC_RELEASE);
        job=next;
    }
}
void GpuDevice::letGoLocked(GpuJob *job)
{
    for(unsigned i=0;i<job->surfaces;++i)if(GpuSurface *s=job->surface()[i])leaveLocked(s);
    for(unsigned i=0;i<unsigned(job->waits)+job->signals;++i)if(GpuTimeline *t=job->wait()[i].timeline)dropTimelineLocked(t);
    if(job->queue)dropTimelineLocked(job->queue);
}
IOReturn GpuDevice::submit(GpuConnection *c,const void *input,size_t bytes,uint64_t *value)
{
    const uint64_t began=GpuNow();
    const auto *at=static_cast<const uint8_t *>(input);
    if(bytes<sizeof(GpuSubmit) || bytes>GpuMaxInput)return kIOReturnBadArgument;
    const auto request=read<GpuSubmit>(at);
    if(bytes!=sizeof request+request.ibs*sizeof(GpuIb)+request.surfaces*sizeof(GpuSurfaceUse)+
        (size_t(request.waits)+request.signals)*sizeof(GpuPoint))return kIOReturnBadArgument;
    GpuJob *job=newJob(request.ibs,request.surfaces,size_t(request.surfaces)+request.waits,request.signals);
    if(!job)return kIOReturnNoMemory;
    GpuJob *writers=nullptr;
    IOReturn status;
    {
        GpuHeld held(lock_);
        status=resolveLocked(c,job,request,at);
        if(status)letGoLocked(job);
        else {
            writers=appendLocked(c,job);
            *value=job->value;
        }
    }
    const uint64_t placed=GpuNow();
    if(status) {deleteJob(job);bury();return status;}
    mark(writers);
    arm();
    const uint64_t marked=GpuNow();
    /* The caller goes on with its next frame while a surface's pages come or the GPU wakes. */
    if(config_.power.awake(config_.power.context))drive();
    else GpuCallEnter(worker_);
    const uint64_t done=GpuNow();
    const auto us=[](uint64_t ticks) {return uint32_t(GpuAbsToNs(ticks)/1000);};
    if(const uint32_t took=us(done-began);submits_.add(took)) {
        GpuHeld held(lock_);
        if(took>submits_.longest) {
            submits_.longest=took;
            longest_[0]=us(placed-began);longest_[1]=us(marked-placed);longest_[2]=us(done-marked);
        }
    }
    return kIOReturnSuccess;
}
IOReturn GpuDevice::bind(GpuConnection *c,const void *input,size_t bytes,uint64_t *value)
{
    const auto *at=static_cast<const uint8_t *>(input);
    if(bytes<sizeof(GpuBind) || bytes>GpuMaxInput)return kIOReturnBadArgument;
    const auto request=read<GpuBind>(at);
    if(request.zero || !request.ranges || bytes!=sizeof request+(size_t(request.waits)+request.signals)*sizeof(GpuPoint)+
        request.ranges*sizeof(GpuBindRange))return kIOReturnBadArgument;
    GpuJob *job=newJob(0,0,request.waits,request.signals,request.ranges);
    if(!job)return kIOReturnNoMemory;
    IOReturn status;
    GpuJob *marked=nullptr;                            /* others', that only waited for this one to be in the line */
    {
        GpuHeld held(lock_);
        status=resolveLocked(c,job,request,at);
        if(status)letGoLocked(job);
        else {
            marked=appendLocked(c,job);
            *value=job->value;
        }
    }
    if(status) {deleteJob(job);bury();return status;}
    mark(marked);
    arm();
    if(config_.power.awake(config_.power.context))drive();
    else GpuCallEnter(worker_);
    return kIOReturnSuccess;
}
void GpuDevice::drainLostUnplaced()
{
    GpuJob *marked=nullptr;
    {
        GpuHeld held(lock_);
        scheduler_.halt(true);
        for(GpuConnection *c=connections_;c;c=c->next) {
            if(!__atomic_load_n(&c->closed,__ATOMIC_ACQUIRE))continue;
            GpuJob *m=skipLocked(c,nullptr);
            while(m) {
                GpuJob *next=m->next_marked;
                m->next_marked=marked;
                marked=m;
                m=next;
            }
        }
    }
    if(marked)mark(marked);
    arm();
    bool work=retireDone();
    {
        GpuHeld held(lock_);
        for(GpuJob *aborted=scheduler_.abortUnplacedClosed();aborted;) {
            GpuJob *job=aborted;
            aborted=job->next;
            work=true;
            retireLocked(job);
        }
    }
    if(work)GpuCallEnter(sweeper_);
    bury();
}
void GpuDevice::drive()
{
    if(lost() || config_.space->dead() || config_.space->dmaQuarantined()) {
        if(!lost())lose();
        else drainLostUnplaced();
        return;
    }
    if(!scheduler_.pending())return;
    const GpuPower &power=config_.power;
    if(power.acquire(power.context))return;      /* whatever ends that calls retired() */
    IOReturn status=kIOReturnSuccess;
    bool placed=false,ended=false;
    bool spaceDied=false;
    {
        GpuHeld held(lock_);
        if(config_.space->settle())spaceDied=true;
        if(lost_ || config_.space->dead() || config_.space->dmaQuarantined()) {
            spaceDied|=config_.space->dead() || config_.space->dmaQuarantined();
        } else {
            status=scheduler_.place(&placed,&ended);
            if(scheduler_.bindable())GpuCallEnter(binder_);
        }
    }
    power.release(power.context);
    if(spaceDied)lose();
    if(ended)GpuCallEnter(sweeper_);                   /* its interrupt may have come before, and others wait for the shared events it signals */
    if(placed)power.placed(power.context);
    if(status)power.ring_failed(power.context);
}
void GpuDevice::retireLocked(GpuJob *job)
{
    GpuConnection *c=job->owner;
    while(job->idle)whenIdleLocked(job->idle,job->earlier);
    if(job->earlier)job->earlier->later=job->later;else c->first=job->later;
    if(job->later)job->later->earlier=job->earlier;else c->last=job->earlier;
    --c->unfinished;
    letGoLocked(job);
    deleteJob(job);
    dropLocked(c);
}
bool GpuDevice::retireDone()
{
    scheduler_.complete();
    GpuJob *done=scheduler_.takeDone();
    for(GpuJob *job=done;job;job=job->next)
        for(unsigned i=0;i<job->signals;++i)
            if(const GpuMoment &signal=job->signal()[i];signal.timeline->shared)
                config_.services.event_signal(signal.timeline->shared,signal.value);
    bool work=false;
    while(done) {
        GpuHeld held(lock_);
        for(unsigned batch=0;done && batch<16;++batch) {
            GpuJob *job=done;
            done=job->next;
            work=true;
            retireLocked(job);
        }
    }
    return work;
}
void GpuDevice::retired()
{
    if(!started_)return;
    const bool work=retireDone();
    drive();
    if(work)GpuCallEnter(sweeper_);
    bury();
}

/* ---- recovery */

void GpuDevice::halt(bool halted)
{
    if(!started_)return;
    GpuHeld held(lock_);
    if(halted)config_.rings->stop();
    scheduler_.halt(halted);
}
uint32_t GpuDevice::rewind(bool blame,uint32_t *replayed)
{
    *replayed=0;
    if(!started_)return 0;
    GpuJob *marked;
    {
        GpuHeld held(lock_);
        GpuScheduler::Replay replay;
        const GpuJob *culprit=scheduler_.rewind(blame,replay);
        *replayed=replay.others;
        if(!culprit)return 0;
        GpuConnection *c=culprit->owner;
        const uint64_t now=GpuNow();
        if(GpuAbsToNs(now-c->hung_at)>GpuConnection::HangMemory)c->hangs=0;
        c->hung_at=now;++c->hangs;
        /* The rest of its queue may be as bad, and everybody would wait for each of them. The program's other queues go on: a browser draws a
         * page's WebGL on one and its own windows on another. */
        const bool all=c->closed || c->revoked();
        marked=skipLocked(c,all?nullptr:culprit->queue);
        if(!all)*replayed+=replay.siblings;
        char line[96];
        snprintf(line,sizeof line,"recovery: skipped %s of %s[%d], %u jobs run again",all?"all queues":"one queue",c->name,c->pid,*replayed);
        config_.power.log(line);
    }
    mark(marked);
    arm();
    return 1;
}
void GpuDevice::lose()
{
    const bool already=__atomic_exchange_n(&lost_,true,__ATOMIC_ACQ_REL);
    if(!started_)return;
    if(config_.power.lost)config_.power.lost(config_.power.context);
    if(!already)config_.power.log("DEVICE LOST: no recovery brought the GPU back; every program's waits end");
    {
        GpuHeld held(lock_);
        scheduler_.halt(true);
        for(GpuConnection *c=connections_;c;c=c->next) {
            __atomic_store_n(&c->slots.page->lost,1u,__ATOMIC_RELEASE);
            c->slots.wake();
            for(GpuJob *job=c->first;job;job=job->later)GpuWakeup(&job->queue->waiting);   /* the kernel waits for no other */
        }
    }
    drainLostUnplaced();
}
void GpuDevice::faulted(uint64_t iova)
{
    if(!started_)return;
    const uint32_t owner=config_.space->ownerAt(iova);
    GpuHeld held(lock_);
    uint32_t mark=1;
    ++faults_;
    while(mark<faults_)mark*=10;
    if(mark!=faults_)return;                           /* the 1st, 10th, 100th, ... */
    const GpuConnection *c=connections_;
    while(c && (!owner || c->id!=owner))c=c->next;
    const GpuSurface *s=surfaces_;
    while(s && iova-s->range.iova>=s->memory.bytes())s=s->next;
    char line[96];
    snprintf(line,sizeof line,"page fault %u at %#llx: %s[%d]",faults_,static_cast<unsigned long long>(iova),
        c?c->name:!s?"nobody's":s->pages==GpuSurfacePages::Wired?"a surface's":"a surface's, which no job named",c?c->pid:0);
    config_.power.log(line);
}
void GpuDevice::setClock(uint64_t gpu,uint64_t cpu)
{
    if(!started_)return;
    GpuHeld held(lock_);
    const uint64_t zero=cpu-GpuNsToAbs(GpuTicksToNs(gpu));
    if(clocks_++) {clock_drift_=int64_t(zero-clock_zero_);clock_span_=cpu-clock_at_;}
    clock_zero_=zero;clock_at_=cpu;
    for(GpuConnection *c=connections_;c;c=c->next)__atomic_store_n(&c->slots.page->clock_zero,zero,__ATOMIC_RELEASE);
}

size_t GpuDevice::describe(char *out,size_t size)
{
    size_t used=0;
    const auto line=[&](const char *format,auto... values) {
        const int n=snprintf(out+used,size-used,format,values...);
        if(n>0)used+=size_t(n)<size-used?size_t(n):size-used-1;
    };
    out[0]=0;
    if(!started_)return 0;
    GpuHeld held(lock_);
    unsigned surfaces=0,wired=0;
    for(const GpuSurface *s=surfaces_;s;s=s->next) {++surfaces;wired+=s->pages==GpuSurfacePages::Wired;}
    line("wired %llu MiB of %llu, surfaces %u wired %u %llu MiB, tables %llu KiB, writes to unbound pages: %s, faults %u%s\n",
        static_cast<unsigned long long>(wired_>>20),static_cast<unsigned long long>(config_.info.budget_bytes>>20),surfaces,wired,
        static_cast<unsigned long long>(surface_bytes_>>20),static_cast<unsigned long long>(config_.space->tableBytes()>>10),
        config_.space->hollowWrites(),faults_,
        lost_?", LOST":"");
    const auto times=[&](const char *what,GpuTimes &t) {
        const uint32_t *n=t.counts;
        line("%s: %u under 50 us, %u under 200, %u under 1000, %u under 5000, %u longer; longest since the last look %u us\n",what,n[0],n[1],n[2],
            n[3],n[4],t.longest);
        t.longest=0;
    };
    const uint64_t drift=GpuAbsToNs(uint64_t(clock_drift_<0?-clock_drift_:clock_drift_))/1000;
    line("clocks: paired %u times, last %llu ms ago; the pair before was %s%llu us off after %llu ms\n",clocks_,
        static_cast<unsigned long long>(GpuAbsToNs(GpuNow()-clock_at_)/1000000),clock_drift_<0?"-":"",static_cast<unsigned long long>(drift),
        static_cast<unsigned long long>(GpuAbsToNs(clock_span_)/1000000));
    times("surfaces' pages",arrivals_);
    times("ring switches",config_.rings->switches());
    times("submissions",submits_);
    line("  of that %u for its place in the line, %u for the surfaces' marks, %u for the ring\n",longest_[0],longest_[1],longest_[2]);
    longest_[0]=longest_[1]=longest_[2]=0;
    for(const GpuConnection *c=connections_;c;c=c->next)
        line("%s[%d]%s %llu MiB, jobs %llu unfinished %llu\n",c->name,c->pid,c->closed?" closed":"",
            static_cast<unsigned long long>(c->bytes>>20),static_cast<unsigned long long>(c->submitted),
            static_cast<unsigned long long>(c->unfinished));
    return used;
}
