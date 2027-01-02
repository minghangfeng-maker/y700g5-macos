/* SPDX-License-Identifier: MIT */
#ifndef GPU_SCHEDULER_H
#define GPU_SCHEDULER_H
#include "GpuTimeline.h"
struct GpuBuffer;
struct GpuConnection;
struct GpuSurface;

/* A submission, from the call until its fence passed and its references went. */
struct GpuJob {
    GpuJob *next=nullptr;                              /* on the list it is on */
    GpuConnection *owner=nullptr;
    GpuJob *earlier=nullptr,*later=nullptr;            /* its connection's unfinished jobs */
    uint64_t serial=0;                                 /* its place among its connection's jobs */
    GpuBuffer *idle=nullptr;                           /* what its connection let go of and the GPU may use until this job is done */
    GpuTimeline *queue=nullptr;
    uint64_t value=0;                                  /* the queue's value once it is done */
    uint32_t context=0,seq=0;                          /* the GPU state it runs in; the ring's number for it */
    bool desktop=false;                                /* the render server's */
    GpuTimeline *held_by=nullptr;                      /* not in the line yet: on this timeline's list */
    GpuJob *next_marked=nullptr;                       /* jobs whose surfaces one thread marks */
    bool marking=false;                                /* that is not done: not on the ring yet */
    uint32_t cold=0;                                   /* of its surfaces, those whose pages are not the GPU's yet; under the scheduler's lock */
    bool skipped=false;                                /* it runs nothing and still signals */
    bool stood=false;                                  /* the GPU was in it when a recovery that blamed nobody began */
    uint16_t ibs=0,surfaces=0,writes=0,signals=0;      /* writes: how many of its surfaces, the first ones, it writes */
    uint16_t waits=0;                                  /* one per surface, for the write it follows, and the caller's */
    uint16_t ranges=0;                                 /* not zero: it is GpuDevice::rebind()'s, and no ring's */
    GpuBuffer *sparse=nullptr,*memory=nullptr;         /* the ranges' and, or null, their pages' */

    /* Each surface remembers only its latest writer. Even a skipped writer must retire after its predecessor. */
    unsigned waitCount() const {return skipped?writes:waits;}
    GpuMoment *wait() {return reinterpret_cast<GpuMoment *>(this+1);}
    GpuMoment *signal() {return wait()+waits;}
    GpuSurface **surface() {return reinterpret_cast<GpuSurface **>(signal()+signals);}
    GpuIb *ib() {return reinterpret_cast<GpuIb *>(surface()+surfaces);}
    GpuBindRange *range() {return reinterpret_cast<GpuBindRange *>(ib()+ibs);}
    static size_t bytes(size_t ibs,size_t surfaces,size_t waits,size_t signals,size_t ranges)
    {return sizeof(GpuJob)+(waits+signals)*sizeof(GpuMoment)+surfaces*sizeof(GpuSurface *)+ibs*sizeof(GpuIb)+ranges*sizeof(GpuBindRange);}
};
inline void GpuJobList::add(GpuJob *job) {job->next=nullptr;*last=job;last=&job->next;}
inline GpuJob *GpuJobList::pop() {GpuJob *job=first;if(job && !(first=job->next))last=&first;return job;}

/* Which job of the line goes on which ring next, and what is done. The desktop's go on its ring, which interrupts the others; nobody can ask
 * for it. Any other ring has one program's jobs, and a program one ring at a time: the rings take turns, and nothing of a program interrupts
 * another of its jobs, for Turnip has one place per device for what the GPU keeps from binning until a tile is drawn. A ring runs jobs one
 * after another with the caches flushed between them. */
class GpuScheduler final {
public:
    enum : unsigned {RingDepth=2};                     /* one runs, one is ready behind it; the rest wait in software */
    /* The caller's lock serializes everything but complete() and takeDone(). */
    bool init(GpuRings *);
    void add(GpuJob *job) {(job->ranges?binds_:pending_).add(job);}
    bool pending() const {return __atomic_load_n(&pending_.first,__ATOMIC_RELAXED) || __atomic_load_n(&binds_.first,__ATOMIC_RELAXED);}
    /* Puts every job that can run on its ring; placed: whether there was one; ended: whether one that the rings had is done. The GPU is held
     * awake. */
    IOReturn place(bool *placed,bool *ended);
    /* Jobs with ranges are done by the caller, once everything before them is: whether there is one, its taking, and its end. */
    bool bindable() const {return const_cast<GpuScheduler *>(this)->nextBind()!=nullptr;}
    GpuJob *takeBind();
    void bound(GpuJob *);
    void halt(bool halted) {halted_=halted;}
    /* Removes and returns unplaced jobs (pending_ / binds_) belonging to closed connections whose marking has finished after device loss,
     * without advancing timelines or pushing onto done_. */
    GpuJob *abortUnplacedClosed();
    /* Any context, the fence interrupt's included: publishes what the rings finished; whether that was anything. */
    bool complete();
    bool running() const
    {
        for(const Lane &lane:lanes_)if(lane.depth())return true;
        return false;
    }
    /* About once a second, the GPU held awake. A job that has had it to itself since the last time is asked to make room for an empty one,
     * for what cannot do that is hung. False: only a recovery helps. A ring takes nothing more, or all that is left is a job of a program that
     * is gone, which may never end; nothing is placed until then, for a recovery runs whatever else is on the rings from its beginning. */
    bool tick();
    GpuJob *takeDone();
    /* False when the timeline has moved on since. */
    bool ran(const GpuMoment &,GpuRun *);
    /* The GPU stopped for a recovery. The job it stood in is skipped when the hang can be a job's fault (or it stood there twice); the rest
     * go back to the front of the line. Other queues of the same connection can run again unless the connection is closed or revoked. */
    struct Replay {uint32_t others=0,siblings=0;};
    GpuJob *rewind(bool blame,Replay &replay);
    template<class F> void eachPending(F f) {for(GpuJob *job=pending_.first;job;job=job->next)f(job);}
    GpuSpin &completion() {return completion_;}

private:
    GpuRings *rings_=nullptr;
    enum : unsigned {NotYet=~0u,FreeRing=GpuRings::Count};
    /* A ring's jobs, in its order; since when it has had any; the first job at the last tick. */
    struct Lane {
        GpuJobList running;
        const GpuConnection *owner=nullptr;            /* of its last job */
        uint64_t busy_since=0;
        uint32_t ticked=0,jobs=0;
        unsigned depth() const {return __atomic_load_n(&jobs,__ATOMIC_RELAXED);}
    };
    GpuSpin completion_;
    GpuJobList pending_,binds_;                        /* the line; binds_: of it, the jobs with ranges */
    Lane lanes_[GpuRings::Count];                     /* under completion_, as the next one */
    GpuJobList done_;
    uint64_t placed_=0;                                /* jobs put on the rings */
    bool halted_=false;
    unsigned ringFor(GpuJob *) const;
    unsigned freeRing() const;
    IOReturn emit(GpuJob *,unsigned ring);
    void finish(GpuJob *,unsigned ring);
    void end(GpuJob *);
    GpuJob **nextBind();
};
#endif
