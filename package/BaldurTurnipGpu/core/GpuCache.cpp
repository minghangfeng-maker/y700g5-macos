/* SPDX-License-Identifier: MIT */
#include "GpuMemory.h"
#include <kern/cpu_data.h>
#include <mach/vm_param.h>
#include <vm/memory_types.h>
#include <vm/vm_map.h>
extern "C" boolean_t pmap_valid_address(uint64_t physical);
extern "C" void pmap_set_cache_attributes(ppnum_t pn,unsigned int cacheattr);

bool GpuCpuPagesFit()
{
    uint64_t tcr;
    __asm__ volatile("mrs %0, tcr_el1" : "=r"(tcr));
    /* TG0 and TG1: 4 KiB. */
    return PAGE_SIZE==GpuPageSize && vm_map_page_size(kernel_map)==int(GpuPageSize) && ((tcr>>14)&3)==0 && ((tcr>>30)&3)==2;
}

IOReturn GpuCacheMaintain(void *mapping,size_t bytes,GpuCacheOperation op)
{
    const uintptr_t end=uintptr_t(mapping)+bytes;
    if(!mapping || !bytes || (uintptr_t(mapping)|bytes)%GpuPageSize)return kIOReturnBadArgument;
    /* 64 pages at a time with the CPU pinned: the closing barrier completes the operations of the core that issued them, and preemption
     * stays off for a bounded time. */
    for(uintptr_t at=uintptr_t(mapping);at<end;) {
        disable_preemption();
        uint64_t ctr;
        __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
        const size_t line=size_t(4)<<((ctr>>16)&15);
        const uintptr_t stop=end-at>64*GpuPageSize?at+64*GpuPageSize:end;
        __asm__ volatile("dsb sy" ::: "memory");
        for(;at<stop;at+=line) {
            if(op==GpuCacheClean)__asm__ volatile("dc cvac, %0" :: "r"(at) : "memory");
            else if(op==GpuCacheCleanInvalidate)__asm__ volatile("dc civac, %0" :: "r"(at) : "memory");
            else __asm__ volatile("dc ivac, %0" :: "r"(at) : "memory");
        }
        __asm__ volatile("dsb sy" ::: "memory");
        enable_preemption();
    }
    return kIOReturnSuccess;
}

IOReturn GpuCacheSetWriteCombined(const GpuSpan *spans,size_t count,bool write_combined)
{
    /* All of them first: a physically contiguous run can cross a hole in DRAM. */
    for(size_t i=0;i<count;++i)
        for(uint64_t at=0;at<spans[i].bytes;at+=GpuPageSize)if(!pmap_valid_address(spans[i].physical+at))return kIOReturnBadArgument;
    for(size_t i=0;i<count;++i)
        for(uint64_t at=0;at<spans[i].bytes;at+=GpuPageSize)
            pmap_set_cache_attributes(ppnum_t((spans[i].physical+at)/GpuPageSize),write_combined?VM_WIMG_WCOMB:VM_WIMG_USE_DEFAULT);
    return kIOReturnSuccess;
}
