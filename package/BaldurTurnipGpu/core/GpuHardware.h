/* SPDX-License-Identifier: MIT */
#ifndef GPU_HARDWARE_H
#define GPU_HARDWARE_H
#include "GpuPlatform.h"
#include "../gpu_abi.h"

/* What the core asks of a GPU. The driver of one implements GpuRings, GpuWalker and GpuPower, gives them to GpuDevice::start(), and calls
 * GpuDevice for what happens to the hardware: completed(), retired(), tick(), faulted(), and halt() and rewind() around a recovery. */

/* As many as fit in one submission. */
enum : size_t {GpuMaxIbs=(GpuMaxInput-sizeof(GpuSubmit))/sizeof(GpuIb)};

/* The rings the command processor takes jobs from, and which of them it is on. A ring runs its jobs one after another, the caches flushed
 * between them. Desktop has the render server's: the GPU leaves any other ring for it, in the middle of a job too, and leaves it only
 * between jobs. The others take turns by the time that the program each of them has got so far. */
class GpuRings {
public:
    enum : unsigned {Desktop,Count=4};
    /* The next job of the ring, its number in seq. It runs with the state of the context, a program's own, and without IBs it is only the
     * number. kIOReturnBusy: the ring is full for now. One thread at a time, the GPU held awake. */
    virtual IOReturn submit(unsigned ring,uint32_t context,const GpuIb *ibs,unsigned count,uint32_t *seq)=0;
    /* Any context: the number of the newest job of the ring that is done, everything it wrote being in memory. Numbers only grow, and wrap. */
    virtual uint32_t completed(unsigned ring) const=0;
    /* Any context, after every submission and every interrupt, and by whoever waits, should an interrupt get lost: has the GPU go to another
     * ring when that one's turn has come. */
    virtual void look()=0;
    virtual unsigned current() const=0;
    /* An idle ring other than Desktop gets a program that has had so much of the GPU's time; how much that is by now. */
    virtual void enter(unsigned ring,uint64_t used)=0;
    virtual uint64_t used(unsigned ring) const=0;
    /* No register is touched any more, until the driver of the GPU starts it again. */
    virtual void stop()=0;
    /* How long it took to go from ring to ring, for describe(). */
    virtual GpuTimes &switches()=0;
    /* True when single-ring mode is forced (baldur-turnip-preempt=0): all queues share Desktop ring 0. */
    virtual bool singleRing() const {return false;}
protected:
    ~GpuRings()=default;
};

/* The SMMU context that walks a GpuSpace's tables. */
struct GpuWalker {
    void *context;
    uint64_t root;                                     /* the table it begins at */
    /* Nothing of the range is left in the TLB. kIOReturnNotReady: the registers do not answer, though a job may still run. */
    IOReturn (*flush)(void *,uint64_t iova,uint64_t bytes);
    /* After that, may wait: true once no job runs before settle(); false: ask flush() again. */
    bool (*still)(void *);
    /* Nothing at all is left in it, before the first job after the GPU slept. */
    IOReturn (*settle)(void *);
    void (*fault)(void *);                             /* from now on nobody gets through */
    /* What the GPU writes to this page of memory is lost from now on, after it slept too, and faults nowhere. Asked once, the GPU awake.
     * kIOReturnUnsupported: it cannot do that. */
    IOReturn (*discard)(void *,uint64_t physical);
    /* Optional: fault the stream(s) and return true ONLY when hardware readback confirms DMA isolation. */
    bool (*fault_verified)(void *)=nullptr;
};

struct GpuPower {
    void *context;
    /* Held while jobs go on the ring; acquire wakes the GPU and fails while it is lost or the system sleeps. */
    IOReturn (*acquire)(void *);
    void (*release)(void *);
    bool (*awake)(void *);                             /* acquire would not have to wait */
    void (*placed)(void *);                            /* the GPU got jobs: the governor's sign of work */
    bool (*polled)(void *);                            /* no fence interrupt comes */
    void (*ring_failed)(void *);                       /* the ring takes nothing until a recovery */
    void (*log)(const char *line);
    /* Optional: called outside GpuDevice::lock_ when the device transitions to permanent lost state. */
    void (*lost)(void *)=nullptr;
};
#endif
