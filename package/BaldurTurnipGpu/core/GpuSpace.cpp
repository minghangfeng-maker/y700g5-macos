/* SPDX-License-Identifier: MIT */
#include "GpuSpace.h"
#include <IOKit/IOLib.h>
#include <string.h>

namespace {
enum : uint64_t {PoolAlign=0x10000,Line=UINT64_C(1)<<32};
constexpr uint64_t alignUp(uint64_t v,uint64_t a) {return (v+a-1)&~(a-1);}

struct RunCursor {const GpuSpan *span;uint64_t from=0;};   /* the object's part at from, which is in the span or a later one */
int nextRun(void *cookie,uint64_t offset,uint64_t *physical,uint64_t *bytes)
{
    auto *c=static_cast<RunCursor *>(cookie);
    offset+=c->from;
    while(c->span->offset+c->span->bytes<=offset)++c->span;
    const uint64_t into=offset-c->span->offset;
    *physical=c->span->physical+into;*bytes=c->span->bytes-into;
    return 0;
}
RunCursor runsAt(const GpuMemory &memory,uint64_t from)
{
    const GpuSpan *spans=memory.spans();
    size_t low=0,high=memory.spanCount();
    while(high-low>1) {
        const size_t mid=low+(high-low)/2;
        (spans[mid].offset<=from?low:high)=mid;
    }
    return {spans+low,from};
}
constexpr ArmSmmu4KPagedAttrs attrsOf(GpuAccess access)
{
    return {access.permissions,access.cached?1u:0u,access.cached?3u:2u};   /* inner or outer shareable */
}
int samePage(void *physical,uint64_t,uint64_t *run,uint64_t *bytes) {*run=*static_cast<uint64_t *>(physical);*bytes=GpuPageSize;return 0;}
}

/* ---- table pages */

volatile uint64_t *GpuSpace::tableCpu(void *cookie,uint64_t physical)
{
    const auto *s=static_cast<const GpuSpace *>(cookie);
    for(size_t i=0;i<s->chunk_count_;++i) {
        const Chunk &c=s->chunks_[i];
        if(physical>=c.physical && physical-c.physical<c.bytes && !(physical%GpuPageSize))
            return reinterpret_cast<volatile uint64_t *>(c.cpu+(physical-c.physical));
    }
    return nullptr;
}
int GpuSpace::tableAllocate(void *cookie,uint64_t *physical,volatile uint64_t **cpu)
{
    auto *s=static_cast<GpuSpace *>(cookie);
    if(!s->free_pages_)return 1;
    *physical=s->free_head_;*cpu=tableCpu(cookie,s->free_head_);
    s->free_head_=(*cpu)[0];
    __atomic_store_n(&s->free_pages_,s->free_pages_-1,__ATOMIC_RELAXED);
    return 0;
}
void GpuSpace::tableRelease(void *cookie,uint64_t physical,volatile uint64_t *cpu)
{
    auto *s=static_cast<GpuSpace *>(cookie);
    if(!cpu)cpu=tableCpu(cookie,physical);
    cpu[0]=s->free_head_;
    s->free_head_=physical;
    __atomic_store_n(&s->free_pages_,s->free_pages_+1,__ATOMIC_RELAXED);
}
/* When coherent_walk_ is true the SMMU walker snoops the CPU's caches (WBWA inner-shareable), so ordering suffices;
 * when coherent_walk_ is false (outer NC walk), clean the modified table page to PoC before any TLBI/TLBSYNC. */
int GpuSpace::tablePublish(void *cookie,volatile uint64_t *page,size_t bytes)
{
    const auto *s=static_cast<const GpuSpace *>(cookie);
#ifndef GPU_HOST_TEST
    if(s && !s->coherent_walk_) {
        if(!page || !bytes)return 1;
        return GpuCacheMaintain(const_cast<uint64_t *>(page),bytes,GpuCacheClean)==kIOReturnSuccess?0:1;
    }
#else
    (void)s;(void)page;(void)bytes;
#endif
#ifdef __aarch64__
    __asm__ volatile("dsb ishst" ::: "memory");
#else
    __atomic_thread_fence(__ATOMIC_RELEASE);
#endif
    return 0;
}
IOReturn GpuSpace::addChunk(size_t bytes)
{
    if(chunk_count_==MaxChunks)return kIOReturnNoResources;
    Chunk &c=chunks_[chunk_count_];                    /* only growers get here, under grow_ */
    const IOReturn status=c.memory.allocate(bytes,config_.output_bits,true);
    if(status)return status;
    c.physical=c.memory.spans()[0].physical;c.cpu=static_cast<unsigned char *>(c.memory.mapping());c.bytes=bytes;
    GpuHeld held(lock_);
    ++chunk_count_;
    for(size_t at=bytes;at;at-=GpuPageSize)tableRelease(this,c.physical+at-GpuPageSize,nullptr);
    return kIOReturnSuccess;
}
/* Outside lock_, which every submission takes: contiguous memory can take long to find. */
IOReturn GpuSpace::grow(size_t pages)
{
    GpuHeld held(grow_);
    while(__atomic_load_n(&free_pages_,__ATOMIC_RELAXED)<pages) {
        IOReturn status=kIOReturnNoMemory;
        for(size_t bytes=chunk_count_?size_t(2)<<20:size_t(128)<<10;status && bytes>=size_t(128)<<10;bytes/=4)status=addChunk(bytes);
        if(status)return status;
    }
    return kIOReturnSuccess;
}

/* ---- bring-up */

IOReturn GpuSpace::prepare(const GpuSpaceConfig &config,uint64_t *root)
{
    if(chunks_)return kIOReturnBusy;
    if(!lock_.init() || !grow_.init() || !(chunks_=new Chunk[MaxChunks]{}))return kIOReturnNoMemory;
    config_=config;hint_=config.pool_start;
    IOReturn status=grow(1);
    if(status)return status;
    const ArmSmmu4KPagedConfig kit={config.input_bits,config.output_bits,0,config.bytes};
    const ArmSmmu4KPagedPages pages={this,tableAllocate,tableRelease,tableCpu,tablePublish,nullptr};
    if(ArmSmmu4KPagedInit(&space_,&kit,&pages))return kIOReturnBadArgument;
    *root=space_.root_physical;
    return kIOReturnSuccess;
}
IOReturn GpuSpace::attach(const GpuWalker &walker)
{
    if(!space_.prepared || attached_ || walker.root!=space_.root_physical)return kIOReturnBadArgument;
    walker_=walker;attached_=true;
    return kIOReturnSuccess;
}

/* ---- addresses */

/* The first range that ends past iova. */
size_t GpuSpace::after(uint64_t iova) const
{
    size_t low=0,high=count_;
    while(low<high) {
        const size_t mid=low+(high-low)/2;
        if(ranges_[mid]->iova+ranges_[mid]->bytes<=iova)low=mid+1;else high=mid;
    }
    return low;
}
IOReturn GpuSpace::insert(GpuRange *range,size_t at)
{
    if(count_==capacity_) {
        const size_t capacity=capacity_?2*capacity_:1024;
        GpuRange **wider=IONew(GpuRange *,capacity);
        if(!wider)return kIOReturnNoMemory;
        if(count_)memcpy(wider,ranges_,count_*sizeof *ranges_);
        if(ranges_)IODelete(ranges_,GpuRange *,capacity_);
        ranges_=wider;capacity_=capacity;
    }
    memmove(ranges_+at+1,ranges_+at,(count_-at)*sizeof *ranges_);
    ranges_[at]=range;++count_;
    return kIOReturnSuccess;
}
IOReturn GpuSpace::reserve(GpuRange *range,uint64_t bytes,uint64_t kept)
{
    if(range->bytes || !bytes || bytes%GpuPageSize || bytes>GpuMemoryMaxBytes)return kIOReturnBadArgument;
    GpuHeld held(lock_);
    if(taken_+bytes+kept>config_.pool_end-config_.pool_start)return kIOReturnNoResources;
    uint64_t iova=hint_;
    size_t at=after(iova);
    for(;;) {
        if((iova^(iova+bytes-1))>=Line) {iova=alignUp(iova+1,Line);at=after(iova);}
        if(iova>=config_.pool_end || bytes>config_.pool_end-iova)return kIOReturnNoResources;
        if(at==count_ || ranges_[at]->iova>=iova+bytes)break;
        const uint64_t end=alignUp(ranges_[at]->iova+ranges_[at]->bytes,PoolAlign);
        if(end>iova)iova=end;
        ++at;
    }
    const IOReturn status=insert(range,at);
    if(status)return status;
    range->iova=iova;range->bytes=bytes;taken_+=bytes;
    if(iova==hint_)hint_=alignUp(iova+bytes,PoolAlign);
    return kIOReturnSuccess;
}
IOReturn GpuSpace::reserveAt(GpuRange *range,uint64_t iova,uint64_t bytes)
{
    if(range->bytes || !bytes || (iova|bytes)%GpuPageSize || bytes>config_.bytes || iova>config_.bytes-bytes)
        return kIOReturnBadArgument;
    GpuHeld held(lock_);
    const size_t at=after(iova);
    if(at<count_ && ranges_[at]->iova<iova+bytes)return kIOReturnBusy;
    const IOReturn status=insert(range,at);
    if(!status) {range->iova=iova;range->bytes=bytes;taken_+=bytes;}
    return status;
}
void GpuSpace::release(GpuRange *range)
{
    if(!range->bytes)return;
    unmap(range);
    GpuHeld held(lock_);
    const size_t at=after(range->iova);
    memmove(ranges_+at,ranges_+at+1,(count_-at-1)*sizeof *ranges_);
    --count_;taken_-=range->bytes;
    if(range->iova>=config_.pool_start && range->iova<hint_)hint_=range->iova&~(PoolAlign-1);
    *range=GpuRange{};
}

/* ---- the tables */

/* The tables or the TLB are in an unknown state: the streams fault from now on, so no page is reached any more. */
void GpuSpace::fail()
{
    dead_=true;
    walker_.fault(walker_.context);
}
IOReturn GpuSpace::map(GpuRange *range,const GpuMemory &memory,GpuAccess access)
{
    if(!memory.wired() || memory.bytes()!=range->bytes)return kIOReturnBadArgument;
    if(memory.readOnly())access.permissions&=~unsigned(ArmSmmu4KWrite);
    RunCursor cursor={memory.spans()};
    return mapRuns(range,{&cursor,nextRun},access);
}
IOReturn GpuSpace::fill(GpuRange *range,const GpuMemory &page,GpuAccess access)
{
    if(!page.wired() || page.bytes()!=GpuPageSize)return kIOReturnBadArgument;
    uint64_t physical=page.spans()[0].physical;
    return mapRuns(range,{&physical,samePage},access);
}
/* A refused try reads no run. */
IOReturn GpuSpace::mapRuns(GpuRange *range,const ArmSmmu4KPagedRuns &runs,GpuAccess access)
{
    if(!range->bytes || range->mapped)return kIOReturnBadArgument;
    for(;;) {
        size_t need=0;
        {
            GpuHeld held(lock_);
            if(!attached_ || dead_)return kIOReturnNotReady;
            if(ArmSmmu4KPagedNeed(&space_,range->iova,range->bytes,&need)) {fail();return kIOReturnIOError;}
            ArmSmmu4KPagedReservation tables{};
            if(need<=free_pages_ && !ArmSmmu4KPagedReserve(&space_,need,&tables)) {
                range->attrs=attrsOf(access);
                ArmSmmu4KPagedPlan plan;
                const ArmSmmu4KStatus status=ArmSmmu4KPagedMap(&space_,&tables,range->iova,range->bytes,&runs,&range->attrs,&plan);
                ArmSmmu4KPagedCancel(&space_,&tables);
                if(status) {fail();return kIOReturnIOError;}
                range->mapped=true;
                return kIOReturnSuccess;
            }
        }
        const IOReturn status=grow(need);
        if(status)return status;
    }
}
/* The page that every hollow range has comes with the first of them. */
IOReturn GpuSpace::hollow(GpuRange *range)
{
    {
        GpuHeld held(grow_);
        if(!attached_)return kIOReturnNotReady;
        if(!nothing_.wired()) {
            IOReturn status=nothing_.allocate(GpuPageSize,config_.output_bits,true);
            if(status)return status;
            status=walker_.discard?walker_.discard(walker_.context,nothing_.spans()[0].physical):kIOReturnUnsupported;
            if(status && status!=kIOReturnUnsupported) {nothing_.release();return status;}
            /* Without the SMMU's help the writes are lost to a fault each. */
            nothing_access_={ArmSmmu4KRead|(status?0u:unsigned(ArmSmmu4KWrite)),true};
        }
    }
    const IOReturn status=fill(range,nothing_,nothing_access_);
    range->hollow=!status;
    return status;
}
IOReturn GpuSpace::rebind(GpuRange *range,const GpuBindRange *pieces,unsigned count,const GpuMemory *memory,GpuAccess access)
{
    if(!range->hollow || (memory && !memory->wired()))return kIOReturnBadArgument;
    const ArmSmmu4KPagedAttrs attrs=attrsOf(memory?access:nothing_access_);
    uint64_t nothing=nothing_.spans()[0].physical;
    cut(range,pieces,count);
    GpuHeld held(lock_);
    for(unsigned i=0;i<count;++i) {
        if(dead_)return kIOReturnNotReady;
        RunCursor cursor=memory?runsAt(*memory,pieces[i].memory_page*uint64_t(GpuPageSize)):RunCursor{};
        const ArmSmmu4KPagedRuns runs=memory?ArmSmmu4KPagedRuns{&cursor,nextRun}:ArmSmmu4KPagedRuns{&nothing,samePage};
        ArmSmmu4KPagedReservation none{};              /* cut() left the tables */
        ArmSmmu4KPagedPlan plan;
        if(ArmSmmu4KPagedMap(&space_,&none,range->iova+pieces[i].page*uint64_t(GpuPageSize),pieces[i].pages*uint64_t(GpuPageSize),&runs,&attrs,
            &plan))fail();
    }
    return dead_?kIOReturnIOError:kIOReturnSuccess;
}
/* Under lock_. False: left to settle(). */
bool GpuSpace::flush(uint64_t iova,uint64_t bytes)
{
    const IOReturn status=walker_.flush(walker_.context,iova,bytes);
    if(status==kIOReturnNotReady) {stale_=true;return false;}
    if(status)fail();
    return true;
}
void GpuSpace::unmap(GpuRange *range)
{
    if(!range->mapped)return;
    {
        GpuHeld held(lock_);
        range->mapped=false;
    }
    const GpuBindRange all={0,0,uint32_t(range->bytes/GpuPageSize)};
    cut(range,&all,1);
    range->hollow=false;
}
/* The pieces have no page, and the TLB knows none for them, when this returns. */
void GpuSpace::cut(const GpuRange *range,const GpuBindRange *pieces,unsigned count)
{
    const GpuBindRange &first=pieces[0],&last=pieces[count-1];
    const uint64_t iova=range->iova+first.page*uint64_t(GpuPageSize),bytes=(uint64_t(last.page)+last.pages-first.page)*GpuPageSize;
    bool flushed;
    {
        GpuHeld held(lock_);
        if(dead_)return;
        for(unsigned i=0;i<count;++i) {
            ArmSmmu4KPagedPlan plan;
            if(ArmSmmu4KPagedUnmap(&space_,range->iova+pieces[i].page*uint64_t(GpuPageSize),pieces[i].pages*uint64_t(GpuPageSize),
                range->hollow?nullptr:&range->attrs,nullptr,0,&plan)) {fail();return;}
        }
        flushed=flush(iova,bytes);
    }
    while(!flushed && !walker_.still(walker_.context)) {
        GpuHeld held(lock_);
        flushed=dead_ || flush(iova,bytes);
    }
}
void GpuSpace::settle()
{
    GpuHeld held(lock_);
    if(!stale_ || dead_)return;
    stale_=false;
    if(walker_.settle(walker_.context))fail();
}

bool GpuSpace::readable(uint32_t owner,uint64_t iova,uint64_t bytes)
{
    GpuHeld held(lock_);
    const size_t at=after(iova);
    if(at==count_)return false;
    const GpuRange &r=*ranges_[at];
    return r.mapped && r.owner==owner && iova>=r.iova && bytes<=r.bytes && iova-r.iova<=r.bytes-bytes;
}
uint32_t GpuSpace::ownerAt(uint64_t iova)
{
    GpuHeld held(lock_);
    const size_t at=after(iova);
    return at<count_ && ranges_[at]->iova<=iova?ranges_[at]->owner:0;
}
IOReturn GpuSpace::lookup(uint64_t iova,uint64_t *descriptor)
{
    if(!descriptor)return kIOReturnBadArgument;
    GpuHeld held(lock_);
    if(!space_.prepared)return kIOReturnNotReady;
    return ArmSmmu4KPagedLookup(&space_,iova,descriptor)==ArmSmmu4KSuccess?kIOReturnSuccess:kIOReturnBadArgument;
}
