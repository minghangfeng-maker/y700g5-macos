/* SPDX-License-Identifier: MIT */
#ifndef GPU_MEMORY_H
#define GPU_MEMORY_H
#include <IOKit/IOTypes.h>
#include <stddef.h>
#include <stdint.h>
class IOBufferMemoryDescriptor;
class IOMemoryDescriptor;

enum : size_t {GpuPageSize=4096};                      /* the SMMU's granule and this kernel's page */
/* The most one object holds: a page below the 4 GiB line no object crosses (GpuSpace::reserve). */
enum : uint64_t {GpuMemoryMaxBytes=0xFFFFF000};

struct GpuSpan {uint64_t offset,physical,bytes;};      /* a physically contiguous run of an object */

enum GpuCacheOperation {GpuCacheClean,GpuCacheCleanInvalidate,GpuCacheInvalidate};
/* Whole pages of a kernel mapping, to the point of coherency. */
IOReturn GpuCacheMaintain(void *mapping,size_t bytes,GpuCacheOperation);
/* Every CPU mapping of the pages becomes write-combined, or cacheable again. */
IOReturn GpuCacheSetWriteCombined(const GpuSpan *,size_t count,bool write_combined);
/* The kernel runs on 4 KiB pages. */
bool GpuCpuPagesFit();

enum class GpuPurge {Keep,Volatile,Empty};

/* Pages the GPU reaches: the driver's own (kernel mapped), a client's (a named entry, pageable while the GPU does not need it), or
 * somebody else's (a task's range, an IOSurface's memory). The physical runs exist while the pages are wired. */
class GpuMemory final {
    IOBufferMemoryDescriptor *buffer_=nullptr;         /* the driver's own */
    IOMemoryDescriptor *shared_=nullptr;               /* a client's or somebody else's */
    void *mapping_=nullptr;
    GpuSpan *spans_=nullptr;
    size_t bytes_=0,first_=0,span_count_=0,span_capacity_=0;
    unsigned bits_=0;
    bool wired_=false,read_only_=false,write_combined_=false,quarantined_=false;
    IOReturn lookUp(IOMemoryDescriptor *,bool contiguous);
    void forgetSpans();
public:
    GpuMemory()=default;
    GpuMemory(const GpuMemory &)=delete;
    GpuMemory &operator=(const GpuMemory &)=delete;
    /* Zeroed pages below 2^bits with a kernel mapping, cleaned to the point of coherency. */
    IOReturn allocate(size_t bytes,unsigned bits,bool contiguous);
    IOReturn makeWriteCombined();
    /* A client's memory, not wired yet: it takes no page before wire(). */
    IOReturn create(size_t bytes,unsigned bits,bool cached);
    /* The very pages a task has at an address now. */
    IOReturn importTask(void *task,uint64_t address,size_t bytes,unsigned bits);
    /* Pages [offset, offset + bytes) of a descriptor; takes a reference. */
    IOReturn import(IOMemoryDescriptor *,size_t offset,size_t bytes,unsigned bits);
    IOReturn wire();
    void unwire();
    /* Retain wired backing pages without unwiring or releasing when SMMU DMA isolation failed. */
    void quarantine();
    /* The state the pages were in. Volatile and Empty need them unwired. */
    GpuPurge purge(GpuPurge);
    /* Once unwired: pages the owner emptied while they were wired were kept until now. */
    void settlePurge();
    void release();
    bool wired() const {return wired_;}
    bool quarantined() const {return quarantined_;}
    bool readOnly() const {return read_only_;}         /* the owner's pages could only be wired for reading */
    size_t bytes() const {return bytes_;}
    size_t spanCount() const {return span_count_;}
    const GpuSpan *spans() const {return spans_;}
    void *mapping() const {return mapping_;}
    IOMemoryDescriptor *descriptor() const {return shared_;}
};
#endif
