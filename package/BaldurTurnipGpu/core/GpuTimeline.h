/* SPDX-License-Identifier: MIT */
#ifndef GPU_TIMELINE_H
#define GPU_TIMELINE_H
#include "GpuHardware.h"

/* A connection's shared page as the driver sees it. The slots are written under the completion lock. */
struct GpuSlots {
    GpuPage *page=nullptr;
    uint32_t waiting=0;                                /* threads asleep on this page; also what they sleep on */
    uint64_t used[(GpuPageSlots+63)/64]={};

    int take()
    {
        for(uint32_t i=0;i<GpuPageSlots;++i)
            if(!(used[i/64]>>(i%64)&1)) {used[i/64]|=UINT64_C(1)<<(i%64);return int(i);}
        return -1;
    }
    void give(uint32_t slot) {used[slot/64]&=~(UINT64_C(1)<<(slot%64));}
    void store(uint32_t slot,uint64_t value) {__atomic_store_n(&page->slots[slot],value,__ATOMIC_RELEASE);}
    uint64_t load(uint32_t slot) const {return __atomic_load_n(&page->slots[slot],__ATOMIC_ACQUIRE);}
    /* After a store. The fence orders it before the look at waiting, as a waiter counts itself before it looks at the slot. */
    void wake()
    {
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        if(__atomic_load_n(&waiting,__ATOMIC_RELAXED))GpuWakeup(&waiting);
    }
};

/* Where a timeline's value shows in one connection, whose handles of it share the slot. */
struct GpuView {
    GpuSlots *slots=nullptr;
    uint32_t slot=0,handles=0;
    GpuView *next=nullptr,**at=nullptr;                /* at: what points here */

    void link(GpuView *&list) {at=&list;next=list;if(next)next->at=&next;list=this;}
    void unlink() {*at=next;if(next)next->at=at;}
};

struct GpuJob;
struct GpuJobList {
    GpuJob *first=nullptr,**last=&first;
    void add(GpuJob *);
    void add(GpuJobList &others) {if(!others.first)return;*last=others.first;last=others.last;others.take();}
    GpuJob *pop();
    GpuJob *take() {GpuJob *all=first;first=nullptr;last=&first;return all;}
};

/* When the GPU did a job: since is when it last had nothing to do before it, so the time up to done went into this job and the ones right
 * before it. mach_absolute_time. */
struct GpuRun {uint32_t seq;uint64_t since,done;};

/* A value that only grows: a queue's jobs done, or an event's signalled value. Counted by its handles, its queue, the jobs that name it,
 * the surfaces it wrote last and who uses it without the device's lock; the count is under that lock. */
struct GpuTimeline {
    uint32_t references=1;
    uint64_t value=0;                                  /* written under the completion lock */
    uint64_t promised[GpuRings::Count]={};            /* what the work already on each ring will bring it to */
    uint64_t coming=0;                                 /* what the jobs in the line will bring it to */
    GpuJobList held;                                   /* jobs not in the line, for want of a value of this one */
    GpuView *views=nullptr;                            /* written under the device's and the completion lock */
    uint32_t waiting=0;                                /* threads of the kernel asleep on it, as GpuSlots::waiting */
    /* Of a shared event: the IOSurfaceSharedEvent, retained, whose value this one follows; the next one in its list; the lowest value that
     * held jobs wait for and IOSurface tells of, or zero; whether it has yet to be asked to, and the next such one. */
    void *shared=nullptr;
    GpuTimeline *next_shared=nullptr;
    uint64_t armed=0;
    bool to_arm=false;
    GpuTimeline *next_to_arm=nullptr;
    /* Of a queue. */
    uint64_t submitted=0;                              /* the value of its newest job */
    uint64_t served=0;                                 /* the number, among all, of its last job that went on a ring */
    GpuView faults{};                                  /* where the newest job skipped shows; under the completion lock */
    GpuRun run{};                                      /* of the job that brought it to value; under the completion lock */

    uint64_t reached() const {return __atomic_load_n(&value,__ATOMIC_ACQUIRE);}
    void forget() {for(uint64_t &p:promised)p=reached();}
    bool certain(uint64_t to) const {return coming>=to || reached()>=to;}
    /* Under the completion lock. */
    void advance(uint64_t to)
    {
        if(to<=value)return;
        __atomic_store_n(&value,to,__ATOMIC_RELEASE);
        for(GpuView *v=views;v;v=v->next) {v->slots->store(v->slot,to);v->slots->wake();}
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        if(__atomic_load_n(&waiting,__ATOMIC_RELAXED))GpuWakeup(&waiting);
    }
};
struct GpuMoment {GpuTimeline *timeline=nullptr;uint64_t value=0;};
#endif
