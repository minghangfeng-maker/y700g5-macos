/* SPDX-License-Identifier: MIT */
#include "GpuMemory.h"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <string.h>

/* The span lists come from the shared data range, where the buffers themselves are: the private one also holds RAM disk chunks and
 * can run out. */
#ifndef GPU_HOST_TEST
#define NEW_SPANS(count) IONewDataShareable(GpuSpan,count)
#define DELETE_SPANS(spans,count) IODeleteDataShareable(spans,GpuSpan,count)
#else
#define NEW_SPANS(count) IONewData(GpuSpan,count)
#define DELETE_SPANS(spans,count) IODeleteData(spans,GpuSpan,count)
#endif

static bool sizeFits(size_t bytes,unsigned bits)
{
    return bytes && !(bytes%GpuPageSize) && bytes<=GpuMemoryMaxBytes && bits>=32 && bits<=48;
}

void GpuMemory::forgetSpans()
{
    if(spans_)DELETE_SPANS(spans_,span_capacity_);
    spans_=nullptr;span_count_=span_capacity_=0;
}

IOReturn GpuMemory::lookUp(IOMemoryDescriptor *descriptor,bool contiguous)
{
    const uint64_t limit=UINT64_C(1)<<bits_;
    span_capacity_=bytes_/GpuPageSize;
    spans_=NEW_SPANS(span_capacity_);
    if(!spans_) {span_capacity_=0;return kIOReturnNoMemory;}
    for(size_t offset=0,bytes;offset<bytes_;offset+=bytes) {
        IOByteCount run=0;
        const uint64_t physical=descriptor->getPhysicalSegment(first_+offset,&run,kIOMemoryMapperNone);
        bytes=size_t(run<bytes_-offset?run:bytes_-offset)&~size_t(GpuPageSize-1);
        if(!physical || physical%GpuPageSize || !bytes || physical>limit-bytes) {forgetSpans();return kIOReturnUnsupported;}
        GpuSpan *last=span_count_?&spans_[span_count_-1]:nullptr;
        if(last && physical==last->physical+last->bytes)last->bytes+=bytes;
        else if(last && contiguous) {forgetSpans();return kIOReturnUnsupported;}
        else spans_[span_count_++]={offset,physical,bytes};
    }
    return kIOReturnSuccess;
}

IOReturn GpuMemory::allocate(size_t bytes,unsigned bits,bool contiguous)
{
    if(bytes_)return kIOReturnBusy;
    if(!sizeFits(bytes,bits) || !GpuCpuPagesFit())return kIOReturnBadArgument;
    IOOptionBits options=IOOptionBits(kIODirectionInOut)|IOOptionBits(kIOMemoryMapperNone);
    if(contiguous)options|=kIOMemoryPhysicallyContiguous;
    buffer_=IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,options,bytes,((UINT64_C(1)<<bits)-1)&~uint64_t(GpuPageSize-1));
    if(!buffer_)return kIOReturnNoMemory;
    bytes_=bytes;bits_=bits;
    IOReturn status=buffer_->prepare();
    if(status) {release();return status;}
    wired_=true;
    mapping_=buffer_->getBytesNoCopy();
    if(!mapping_ || uintptr_t(mapping_)%GpuPageSize) {release();return kIOReturnUnsupported;}
    status=lookUp(buffer_,contiguous);
    if(!status) {
        memset(mapping_,0,bytes);
        status=GpuCacheMaintain(mapping_,bytes,GpuCacheClean);
    }
    if(status)release();
    return status;
}

IOReturn GpuMemory::makeWriteCombined()
{
    if(!buffer_ || !wired_ || write_combined_)return kIOReturnNotReady;
    IOReturn status=GpuCacheMaintain(mapping_,bytes_,GpuCacheCleanInvalidate);
    if(!status)status=GpuCacheSetWriteCombined(spans_,span_count_,true);
    if(!status)write_combined_=true;
    return status;
}

IOReturn GpuMemory::create(size_t bytes,unsigned bits,bool cached)
{
    if(bytes_)return kIOReturnBusy;
    if(!sizeFits(bytes,bits) || !GpuCpuPagesFit())return kIOReturnBadArgument;
    const IOOptionBits options=IOOptionBits(kIODirectionInOut)|IOOptionBits(kIOMemoryMapperNone)|kIOMemoryPageable|kIOMemoryPurgeable|
        (cached?0:kIOMapWriteCombineCache);
    shared_=IOBufferMemoryDescriptor::inTaskWithOptions(nullptr,options,bytes,GpuPageSize);
    if(!shared_)return kIOReturnNoMemory;
    bytes_=bytes;bits_=bits;
    return kIOReturnSuccess;
}

IOReturn GpuMemory::importTask(void *task,uint64_t address,size_t bytes,unsigned bits)
{
    if(bytes_)return kIOReturnBusy;
    if(!task || !address || address%GpuPageSize || !sizeFits(bytes,bits) || address>UINT64_MAX-bytes)return kIOReturnBadArgument;
    /* Memory the owner may only read (a mapped file, constant data) cannot be wired for writing. */
    static constexpr IODirection directions[]={kIODirectionInOut,kIODirectionOut};
    IOReturn status=kIOReturnNoMemory;
    for(const IODirection direction:directions) {
        /* Persistent: the descriptor holds the memory object itself, so the owner may unmap or replace the range. */
        IOMemoryDescriptor *pages=IOMemoryDescriptor::withAddressRange(address,bytes,
            IOOptionBits(direction)|IOOptionBits(kIOMemoryMapperNone)|kIOMemoryPersistent,static_cast<task_t>(task));
        if(!pages)continue;
        status=import(pages,0,bytes,bits);
        pages->release();
        if(!status)status=wire();
        if(!status) {read_only_=read_only_ || direction==kIODirectionOut;return kIOReturnSuccess;}
        release();
    }
    return status;
}

IOReturn GpuMemory::import(IOMemoryDescriptor *descriptor,size_t offset,size_t bytes,unsigned bits)
{
    if(bytes_)return kIOReturnBusy;
    if(!descriptor || offset%GpuPageSize || !sizeFits(bytes,bits) || offset>descriptor->getLength() ||
        bytes>descriptor->getLength()-offset)return kIOReturnBadArgument;
    descriptor->retain();
    shared_=descriptor;first_=offset;bytes_=bytes;bits_=bits;
    return kIOReturnSuccess;
}

IOReturn GpuMemory::wire()
{
    if(!shared_ || wired_)return kIOReturnNotReady;
    /* Direction None is the descriptor's own. Memory another holder prepared for reading only refuses a prepare that may write. */
    IOReturn status=read_only_?kIOReturnNotWritable:shared_->prepare(kIODirectionNone);
    if(status && shared_->prepare(kIODirectionOut)==kIOReturnSuccess) {read_only_=true;status=kIOReturnSuccess;}
    if(status)return status;
    status=lookUp(shared_,false);
    if(status) {shared_->complete(kIODirectionNone);return status;}
    wired_=true;
    return kIOReturnSuccess;
}

void GpuMemory::unwire()
{
    if(!wired_)return;
    wired_=false;
    forgetSpans();
    if(shared_)shared_->complete(kIODirectionNone);
    else buffer_->complete(kIODirectionNone);
}

void GpuMemory::quarantine()
{
    /* SMMU TLB invalidation AND stream fault isolation both failed: keep the descriptor
     * retained and prepared (wired) so physical pages are never recycled to XNU while
     * stale GPU TLB entries could still hit them. */
    forgetSpans();
    buffer_=nullptr;shared_=nullptr;mapping_=nullptr;
    first_=0;bits_=0;wired_=false;read_only_=false;write_combined_=false;
    quarantined_=true;
}

GpuPurge GpuMemory::purge(GpuPurge state)
{
    if(quarantined_ || !shared_)return GpuPurge::Keep;
    IOOptionBits before=kIOMemoryPurgeableNonVolatile;
    shared_->setPurgeable(state==GpuPurge::Keep?kIOMemoryPurgeableNonVolatile:state==GpuPurge::Volatile?kIOMemoryPurgeableVolatile:
        kIOMemoryPurgeableEmpty,&before);
    return before==kIOMemoryPurgeableEmpty?GpuPurge::Empty:before==kIOMemoryPurgeableVolatile?GpuPurge::Volatile:GpuPurge::Keep;
}

void GpuMemory::settlePurge()
{
    if(quarantined_ || !shared_)return;
    IOOptionBits state=0;
    if(shared_->setPurgeable(kIOMemoryPurgeableKeepCurrent,&state)==kIOReturnSuccess && state==kIOMemoryPurgeableEmpty)
        shared_->setPurgeable(kIOMemoryPurgeableEmpty,&state);
}

void GpuMemory::release()
{
    if(quarantined_) {bytes_=0;return;}
    if(write_combined_)GpuCacheSetWriteCombined(spans_,span_count_,false);
    unwire();
    if(buffer_)buffer_->release();
    if(shared_)shared_->release();
    buffer_=nullptr;shared_=nullptr;mapping_=nullptr;
    bytes_=first_=0;bits_=0;read_only_=write_combined_=false;
}
