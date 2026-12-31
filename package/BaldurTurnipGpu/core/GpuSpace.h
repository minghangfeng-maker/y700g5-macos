/* SPDX-License-Identifier: MIT */
#ifndef GPU_SPACE_H
#define GPU_SPACE_H
#include "ArmSmmu4KPaged.h"
#include "GpuHardware.h"
#include "GpuMemory.h"

/* A stretch of GPU addresses, owned by whoever embeds it. */
struct GpuRange {
    uint64_t iova=0,bytes=0;
    uint32_t owner=0;                                  /* the connection whose jobs may run it and whom a fault in it names */
    ArmSmmu4KPagedAttrs attrs{};
    bool mapped=false,hollow=false;                    /* hollow: rebind() chooses its pages, each with its own attributes */
};
struct GpuAccess {unsigned permissions;bool cached;};  /* ArmSmmu4KRead...; cached: write-back, snooping the CPU's caches */

struct GpuSpaceConfig {
    unsigned input_bits,output_bits;
    uint64_t bytes;                                    /* the space is [0, bytes) */
    uint64_t pool_start,pool_end;                      /* where reserve() looks */
};
/* One SMMU context's address space: which ranges are taken, and the page tables, whose pages come as they are needed. */
class GpuSpace final {
public:
    GpuSpace()=default;
    GpuSpace(const GpuSpace &)=delete;
    GpuSpace &operator=(const GpuSpace &)=delete;
    IOReturn prepare(const GpuSpaceConfig &,uint64_t *root);
    /* Must be set before prepare() when the SMMU walker is configured non-coherent (outer NC):
     * tablePublish() cleans modified table pages to PoC before TLB maintenance. */
    void setCoherentWalk(bool coherent) {coherent_walk_=coherent;}
    IOReturn attach(const GpuWalker &);

    /* The lowest free addresses of the pool, 64 KiB aligned and never across a 4 GiB line, which the firmware cannot fetch over. Refused
     * when less than kept would be left. */
    IOReturn reserve(GpuRange *,uint64_t bytes,uint64_t kept=0);
    IOReturn reserveAt(GpuRange *,uint64_t iova,uint64_t bytes);
    IOReturn map(GpuRange *,const GpuMemory &,GpuAccess,bool *exposed=nullptr);
    /* The one page of the object, all over the range. */
    IOReturn fill(GpuRange *,const GpuMemory &page,GpuAccess,bool *exposed=nullptr);
    /* The whole range reads as zeros, and what the GPU writes to it is lost. The GPU is awake. */
    IOReturn hollow(GpuRange *);
    /* These pieces of a hollow range get the memory's pages, or are hollow again without one; in their order, none over another. As unmap()
     * for what they had. */
    IOReturn rebind(GpuRange *,const GpuBindRange *pieces,unsigned count,const GpuMemory *,GpuAccess);
    /* When this returns the GPU no longer reaches the pages. It may wait for a recovery. */
    void unmap(GpuRange *);
    /* Same as unmap(), returning false if TLB invalidation AND stream isolation both failed (pages must stay quarantined). */
    bool unmapSafe(GpuRange *);
    void release(GpuRange *);
    /* What was unmapped while the GPU slept leaves the TLB here, before the first job after the wake.
     * Returns true if the space is dead (caller must invoke device->lose() outside locks). */
    bool settle();
    /* Optional callback invoked strictly outside GpuSpace::lock_ when space transitions to dead_. */
    void setDeadCallback(void (*fn)(void *),void *context) {dead_cb_=fn;dead_cb_context_=context;}

    bool readable(uint32_t owner,uint64_t iova,uint64_t bytes);
    uint32_t ownerAt(uint64_t iova);
    IOReturn lookup(uint64_t iova,uint64_t *descriptor);
    uint64_t tableBytes() const {return uint64_t(space_.counters.table_pages)*GpuPageSize;}
    size_t rangeCount() const {return count_;}
    /* For the log: what becomes of a write to a hollow range. */
    const char *hollowWrites() const {return !nothing_.wired()?"none yet":nothing_access_.permissions&ArmSmmu4KWrite?"lost":"a fault each";}
    bool dead() const {return __atomic_load_n(&dead_,__ATOMIC_ACQUIRE);}
    bool dmaIsolated() const {return __atomic_load_n(&isolation_confirmed_,__ATOMIC_ACQUIRE);}
    bool dmaQuarantined() const {return __atomic_load_n(&dma_quarantined_,__ATOMIC_ACQUIRE);}
#ifdef GPU_HOST_TEST
    /* Host-test injection: fail the N-th put() piece with kIOReturnNoMemory (-1 disables). */
    void testFailPutAfter(int count) {test_fail_put_after_=count;}
#endif

private:
    enum : size_t {MaxChunks=256};
    struct Chunk {uint64_t physical;unsigned char *cpu;size_t bytes;GpuMemory memory;};
    GpuMutex lock_,grow_;
    GpuSpaceConfig config_{};
    ArmSmmu4KPagedSpace space_{};
    GpuRange **ranges_=nullptr;                        /* by address */
    size_t count_=0,capacity_=0;
    uint64_t taken_=0;                                 /* bytes of the ranges */
    uint64_t hint_=0;                                  /* nothing free in the pool below it */
    Chunk *chunks_=nullptr;
    size_t chunk_count_=0,free_pages_=0;
    uint64_t free_head_=0;                             /* free table pages, linked through their first word */
    GpuWalker walker_{};
    GpuMemory nothing_;                                /* the page of zeros that hollow ranges have everywhere */
    GpuAccess nothing_access_{};
    bool coherent_walk_=true;
    bool attached_=false,dead_=false,stale_=false;
    bool isolation_confirmed_=true,dma_quarantined_=false;
    void (*dead_cb_)(void *)=nullptr;
    void *dead_cb_context_=nullptr;
#ifdef GPU_HOST_TEST
    int test_fail_put_after_=-1;
#endif

    size_t after(uint64_t iova) const;
    IOReturn insert(GpuRange *,size_t at);
    IOReturn grow(size_t pages);
    IOReturn addChunk(size_t bytes);
    IOReturn put(uint64_t iova,uint64_t bytes,const ArmSmmu4KPagedRuns &,const ArmSmmu4KPagedAttrs &,uint64_t *done);
    IOReturn mapRuns(GpuRange *,const ArmSmmu4KPagedRuns &,GpuAccess,bool *exposed=nullptr);
    void cut(const GpuRange *,const GpuBindRange *pieces,unsigned count);
    bool flush(uint64_t iova,uint64_t bytes,bool *justDied=nullptr);
    bool failLocked();
    void notifyDead();
    static int tableAllocate(void *,uint64_t *,volatile uint64_t **);
    static void tableRelease(void *,uint64_t,volatile uint64_t *);
    static volatile uint64_t *tableCpu(void *,uint64_t);
    static int tablePublish(void *,volatile uint64_t *,size_t);
};
#endif
