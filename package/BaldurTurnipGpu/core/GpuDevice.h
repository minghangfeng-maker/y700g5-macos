/* SPDX-License-Identifier: MIT */
#ifndef GPU_DEVICE_H
#define GPU_DEVICE_H
#include "GpuMemory.h"
#include "GpuScheduler.h"
#include "GpuSpace.h"
class IOMemoryMap;

/* What IOKit does for the core: GpuUserClient.cpp and GpuSurfaceCache.cpp, or a test. */
struct GpuServices {
    /* An IOSurface the task may look up (retained), with its memory. */
    bool (*surface)(void *task,uint32_t id,void **surface,IOMemoryDescriptor **memory,uint64_t *offset,uint64_t *bytes);
    /* For a surface the GPU may write: null when there is no memory. Once it was marked as written, the next CPU lock of the surface takes
     * the mark off and calls waitSurface(watch). These three take the surface's lock: never under the device's. */
    void *(*surface_watch)(void *surface);
    void (*surface_written)(void *watch);
    void (*surface_done)(void *surface,void *watch);   /* watch: or null */
    /* A descriptor's memory in a task: write-back, or write-combined; null when refused. address receives where. */
    IOMemoryMap *(*map)(IOMemoryDescriptor *,void *task,bool cached,uint64_t *address);
    void (*unmap)(IOMemoryMap *);
    void (*page_done)(void *page_owner);               /* nothing writes a connection's shared page any more */
    /* The IOSurfaceSharedEvent (retained) that a port of the task names, or null; and its value, which takes no lock. */
    void *(*event)(void *task,uint32_t port);
    uint64_t (*event_value)(const void *event);
    /* These call out, so never under a lock of the device's. event_notify: eventSignaled is called, on another thread, once the value is
     * reached, at once when it is already. */
    void (*event_signal)(void *event,uint64_t value);
    IOReturn (*event_notify)(void *event,uint64_t value);
    void (*event_done)(void *event);
};
struct GpuDeviceConfig {
    GpuRings *rings;
    GpuSpace *space;
    GpuPower power;
    GpuServices services;
    GpuInfo info;                                      /* page is the connection's */
    unsigned output_bits;
    uint64_t render_reserve;                           /* what of the budget only the render server may take */
};

struct GpuBuffer {
    GpuConnection *owner=nullptr;
    GpuMemory memory;
    GpuRange range;
    GpuAccess access{};
    IOMemoryMap *cpu=nullptr;
    bool made=false;                                   /* the driver's pages, not a task's */
    GpuPurge wanted=GpuPurge::Keep,applied=GpuPurge::Keep;
    bool closed=false;
    uint64_t since=0;                                  /* its connection's jobs up to this one came before it and cannot reach it */
    GpuBuffer *next=nullptr,**idle_at=nullptr;         /* idle_at: what points here on the idle list it is on */
    /* Under pages_. A sparse buffer has no memory of its own: bound says of each page whose it is, or null. bindings counts the pages of
     * sparse ones that are this buffer's, which stays as long as there are any. */
    GpuBuffer **bound=nullptr;
    uint64_t bindings=0;
    bool kept=false;                                   /* a job binds it, or did: it stays backed */

    void linkIdle(GpuBuffer *&list) {next=list;idle_at=&list;if(next)next->idle_at=&next;list=this;}   /* under the device lock */
    void unlinkIdle() {*idle_at=next;if(next)next->idle_at=idle_at;idle_at=nullptr;next=nullptr;}
    /* What a sparse one costs: its tables and bound, eight bytes a page each. */
    static uint64_t sparseBytes(uint64_t bytes) {return (bytes/256+GpuPageSize-1)&~uint64_t(GpuPageSize-1);}
};
/* Cold, Asked (soon wired, by GpuDevice::work), Wired, Leaving (the sweeper unwires them). */
enum class GpuSurfacePages : uint8_t {Cold,Asked,Wired,Leaving};
struct GpuSurface {
    void *surface=nullptr;
    GpuMemory memory;
    GpuRange range;
    void *watch=nullptr;
    uint32_t handles=0,jobs=0;                         /* unfinished jobs that name it, and one while its pages are Asked or Leaving */
    GpuSurfacePages pages=GpuSurfacePages::Cold;
    bool for_render_server=false;                      /* it asked for them, too */
    bool purgeable=false;                              /* its owner can do without what is in it */
    uint32_t idle_since=0;                             /* the tick its last job ended in */
    uint64_t asked=0;                                  /* when its pages were asked for */
    GpuSurface *next_listed=nullptr,**listed_at=nullptr;   /* listed_at: what points here on the GpuSurfaceList it is on */
    GpuMoment written;                                 /* the newest write in the line, by any process */
    GpuSurface *next=nullptr;
};
/* In the order they were added. */
struct GpuSurfaceList {
    GpuSurface *first=nullptr,**last=&first;
    void add(GpuSurface *s) {s->next_listed=nullptr;s->listed_at=last;*last=s;last=&s->next_listed;}
    void remove(GpuSurface *s)
    {
        *s->listed_at=s->next_listed;
        (s->next_listed?s->next_listed->listed_at:last)=s->listed_at;
        s->listed_at=nullptr;
    }
};
struct GpuHandleEntry {
    enum Kind : uint8_t {None,Buffer,Surface,Queue,Event} kind=None;
    uint32_t generation=0;
    union {GpuBuffer *buffer;GpuSurface *surface;GpuTimeline *timeline;};
    GpuView *view=nullptr;                             /* a Queue's or an Event's */
    GpuHandleEntry():buffer(nullptr) {}
};
/* One client. It outlives its close until its last job and its last page are done. */
struct GpuConnection {
    /* Unfinished ones: 64 queues of 64 command buffers, an MTLCommandQueue's default. */
    enum : uint32_t {MaxJobs=4096};
    /* A program that hangs the GPU so many times, each within HangMemory of the last, gets no more of it (what Metal calls
     * MTLCommandBufferErrorAccessRevoked): an endless shader stops everybody until the hardware's driver calls it hung. The render server always does,
     * or the screen is gone. */
    enum : uint32_t {MaxHangs=3};
    static constexpr uint64_t HangMemory=UINT64_C(60000000000);   /* ns */

    uint32_t id=0,references=1;
    int pid=0;
    char name[20]={};
    bool render_server=false,closed=false;
    GpuSlots slots;
    void *page_owner=nullptr;
    GpuHandleEntry *handles=nullptr;
    size_t capacity=0,free_from=0;                     /* no free entry below free_from */
    GpuJob *first=nullptr,*last=nullptr;               /* unfinished, in the order of submission */
    uint64_t submitted=0;
    uint64_t used=0;                                   /* the GPU time its jobs have had, as GpuRings counts it */
    uint32_t unfinished=0,hangs=0;
    uint64_t hung_at=0;
    GpuBuffer *idle=nullptr;                           /* closed, or to be made purgeable, and the GPU is done with them */
    uint64_t bytes=0;                                  /* of wired buffers */
    GpuConnection *next=nullptr;

    bool revoked() const {return hangs>=MaxHangs && !render_server;}
};

class GpuDevice final {
public:
    IOReturn start(const GpuDeviceConfig &);

    /* page: GpuPageBytes of zeroed kernel memory, page_owner's until page_done. */
    GpuConnection *open(GpuPage *page,void *page_owner,int pid,const char *name,bool render_server);
    /* The client is gone: every wait ends and every handle goes. What it submitted finishes, except that jobs not on the ring yet run
     * nothing: what they still wait for may never come. */
    void close(GpuConnection *);
    /* After close, once no call uses the connection. */
    void forget(GpuConnection *);

    /* A program hears of what the render server's reserve, and as much again for the windows and the other programs, leave. */
    void info(const GpuConnection *c,GpuInfo *out) const {*out=config_.info;if(!c->render_server)out->budget_bytes-=2*config_.render_reserve;}
    IOReturn createBo(GpuConnection *,void *task,const GpuBoCreate &,GpuBoCreated *);
    /* For a client in the kernel that has the surface at hand: takes its reference to it (GpuServices::surface). */
    IOReturn useSurface(GpuConnection *,void *surface,IOMemoryDescriptor *,uint64_t offset,uint64_t bytes,GpuBoCreated *);
    IOReturn setBoState(GpuConnection *,const GpuBoState &,uint32_t *before);
    IOReturn createQueue(GpuConnection *,GpuQueueCreated *);
    IOReturn createEvent(GpuConnection *,void *task,uint32_t port,uint64_t initial,GpuEventCreated *);
    IOReturn signal(GpuConnection *,const GpuPoint &);
    void eventSignaled(const void *shared);
    IOReturn submit(GpuConnection *,const void *input,size_t bytes,uint64_t *value);
    IOReturn bind(GpuConnection *,const void *input,size_t bytes,uint64_t *value);
    IOReturn wait(GpuConnection *,const void *input,size_t bytes);
    IOReturn closeHandle(GpuConnection *,uint64_t handle);

    /* For the other drivers: returns once the GPU's last write of the surface, of those submitted by now, is done. surface: or
     * its watch. run becomes that write's when it ended later than the run there. */
    IOReturn waitSurface(const void *surface,uint64_t deadline,GpuRun *run);
    /* The owner makes a surface purgeable, or wants what is in it to stay. */
    void surfacePurgeable(const void *watch,bool purgeable);
    /* Same synchronization by backing IOMemoryDescriptor (used by BaldurDpuPresent zero-copy scanout). */
    IOReturn waitSurfaceMemory(const IOMemoryDescriptor *memory,uint64_t deadline,GpuRun *run);

    /* The fence interrupt. */
    void completed() {if(started_)scheduler_.complete();}
    /* Soon after it, on a thread: other programs hear of shared events, references go, waiting jobs get their turn. */
    void retired();
    /* About once a second, whether the GPU sleeps or not: when the system is short of memory, surfaces nothing used since the last tick give
     * their pages back; a lost interrupt is made good, and a job that never ends is found. */
    void tick();

    /* A recovery, in this order; the GPU stops between halt and rewind. */
    void halt(bool halted);                            /* false: retired() then puts the jobs back on the ring */
    uint32_t rewind(bool blame,uint32_t *replayed);
    void lose();
    bool lost() const {return __atomic_load_n(&lost_,__ATOMIC_ACQUIRE);}
    void faulted(uint64_t iova);
    /* The GPU's counter and mach_absolute_time at one instant; again after the GPU was off. */
    void setClock(uint64_t gpu,uint64_t cpu);

    size_t describe(char *out,size_t size);
    uint64_t wiredBytes() const {return __atomic_load_n(&wired_,__ATOMIC_RELAXED);}
    GpuSpace &space() {return *config_.space;}
#ifdef GPU_HOST_TEST
    bool holdsCoreLock() {return pages_.held() || lock_.held() || scheduler_.completion().held();}
#endif

private:
    enum : uint32_t {MaxHandles=65536,MaxIbDwords=0xfffff};   /* CP_INDIRECT_BUFFER's IB_SIZE, bits 0..19 (adreno_pm4.xml) */
    static constexpr uint64_t RenderAddresses=UINT64_C(64)<<30;   /* of the space's 512 GiB, what only the render server may take */
    GpuDeviceConfig config_{};
    /* pages_ serializes what wires buffers and what gives pages back; lock_ everything else: pages_ -> lock_ -> completion_ -> space. */
    GpuMutex pages_,lock_;
    GpuScheduler scheduler_;
    GpuCall *sweeper_=nullptr,*worker_=nullptr,*binder_=nullptr;
    GpuConnection *connections_=nullptr;
    GpuSurface *surfaces_=nullptr;
    GpuSurfaceList asked_[2];                          /* whose pages are to be wired: programs' and, before them, the render server's */
    GpuSurfaceList idle_[2];                           /* wired ones no job names, the least recently used first; [true]: the purgeable ones */
    GpuTimes submits_,arrivals_;                       /* of a submission's call; from asking for a surface's pages until they are the GPU's */
    uint32_t longest_[3]={};                           /* the longest submission's parts, us: its place in the line, the marks, the ring */
    uint32_t next_id_=1,ticks_=0,probed_=0,faults_=0;
    uint64_t wired_=0,surface_bytes_=0;                /* all pages the GPU holds, and the surfaces' part */
    uint64_t clock_zero_=0,clock_at_=0;                /* GpuPage::clock_zero, and when it was found */
    uint64_t clock_span_=0;                            /* between the last two pairs */
    int64_t clock_drift_=0;                            /* what the last pair changed */
    uint32_t clocks_=0;                                /* pairs so far */
    bool started_=false,lost_=false;

    GpuConnection *buried_=nullptr;                    /* unreferenced, to be freed outside lock_ */
    enum : unsigned {EventLists=64};
    GpuTimeline *shared_[EventLists]={};               /* the shared events', by their IOSurfaceSharedEvent */
    GpuTimeline *buried_events_=nullptr;               /* and the unreferenced, to be freed outside lock_ */
    GpuTimeline *to_arm_=nullptr;                      /* each counted */

    /* Suffix Locked: under lock_. */
    void dropLocked(GpuConnection *);
    void dropTimelineLocked(GpuTimeline *);
    void bury();
    GpuTimeline **sharedLocked(const void *shared);    /* what points to its timeline, or to the null where that one goes */
    bool followLocked(GpuTimeline *);
    void awaitLocked(GpuTimeline *,uint64_t value);
    void arm();                                        /* without lock_, after whatever may have lined jobs up */
    uint64_t keptLocked() const;                       /* what of its reserve the render server has yet to take */
    IOReturn charge(uint64_t bytes,bool render_server);
    void refund(uint64_t bytes);
    GpuHandleEntry *entryLocked(GpuConnection *,uint64_t handle,unsigned kinds);
    uint64_t addHandleLocked(GpuConnection *,GpuHandleEntry::Kind,void *object);
    IOReturn addTimelineLocked(GpuConnection *,GpuTimeline *,GpuHandleEntry::Kind,uint64_t *handle,uint32_t *slot);
    void dropHandleLocked(GpuConnection *,GpuHandleEntry &);
    void dropViewLocked(GpuView *);
    static void whenIdleLocked(GpuBuffer *,GpuJob *last);
    GpuBuffer *newBuffer(GpuConnection *);
    IOReturn back(GpuBuffer *);                        /* wires and maps; the bytes are charged */
    void unback(GpuBuffer *);
    IOReturn hollow(GpuBuffer *,uint64_t bytes,uint64_t kept);
    void assign(GpuBuffer *sparse,const GpuBindRange &,GpuBuffer *memory);
    void destroy(GpuBuffer *);
    IOReturn importSurface(GpuConnection *,void *task,uint32_t id,GpuBoCreated *);
    GpuSurface *surfaceLocked(const void *surface) const;   /* by its IOSurface or its watch, or null */
    void askLocked(GpuSurface *,bool render_server);
    void useLocked(GpuSurface *);                      /* one more job names it */
    void leaveLocked(GpuSurface *);                    /* and one less */
    IOReturn pin(GpuSurface *);
    void unpin(GpuSurface *);
    void destroy(GpuSurface *);
    static GpuJob *newJob(size_t ibs,size_t surfaces,size_t waits,size_t signals,size_t ranges=0);
    static void deleteJob(GpuJob *);
    IOReturn queueLocked(GpuConnection *,GpuJob *,uint64_t queue);
    bool pointsLocked(GpuConnection *,GpuJob *,const uint8_t *points);
    IOReturn resolveLocked(GpuConnection *,GpuJob *,const GpuSubmit &,const uint8_t *arrays);
    IOReturn resolveLocked(GpuConnection *,GpuJob *,const GpuBind &,const uint8_t *arrays);
    GpuJob *appendLocked(GpuConnection *,GpuJob *);
    /* The line: jobs that come to run whatever any program does from now on, in the order in which that became certain. Only what is in it
     * holds others up. Both return the jobs to be marked. */
    GpuJob *lineUpLocked(GpuJobList &);
    GpuJob *skipLocked(GpuConnection *,const GpuTimeline *queue);
    void mark(GpuJob *);
    void letGoLocked(GpuJob *);
    void retireLocked(GpuJob *);
    bool retireDone();
    void drainLostUnplaced();
    void drive();
    void work();
    void rebind();
    bool giveBack(bool needed);
    void sweep();
    void probe();
    IOReturn waitMoment(const GpuMoment &,uint64_t deadline,GpuRun *run);
    static void sweepCall(void *self,void *);
    static void workCall(void *self,void *) {static_cast<GpuDevice *>(self)->work();}
    static void bindCall(void *self,void *) {static_cast<GpuDevice *>(self)->rebind();}
    /* deadline: mach_absolute_time, UINT64_MAX for none. ready() is looked at once the thread is counted and about to sleep, so a wake in
     * between is not lost. Aborted when *closed or the GPU is gone. Signals end only a program's own waits, those with closed: nobody
     * calls the others again. */
    template<class Ready> IOReturn sleep(uint32_t *waiting,const bool *closed,uint64_t deadline,Ready ready);
};

/* A wait also publishes what the ring finished itself, in case the fence interrupt is off or got lost. With an idle GPU it looks at nothing
 * but its deadline: tick() finds a completion no interrupt told of. */
template<class Ready> IOReturn GpuDevice::sleep(uint32_t *waiting,const bool *closed,uint64_t deadline,Ready ready)
{
    if(ready())return kIOReturnSuccess;
    enum : uint64_t {PollNs=1000000,LostNs=16000000};  /* how long an interrupt that does not come can go unnoticed */
    const GpuPower &power=config_.power;
    __atomic_fetch_add(waiting,1,__ATOMIC_SEQ_CST);
    IOReturn status=kIOReturnTimeout;
    for(bool interrupted=false;!interrupted;) {
        const bool polled=power.polled(power.context);
        if(polled)retired();
        const uint64_t now=GpuNow();
        const uint64_t slice=!polled && !scheduler_.running()?UINT64_MAX:
            now+GpuNsToAbs(polled?PollNs:LostNs);
        int result=GpuAssertWait(waiting,slice<deadline?slice:deadline,closed!=nullptr,deadline<slice && !closed);
        scheduler_.complete();
        const bool left=closed && __atomic_load_n(closed,__ATOMIC_ACQUIRE),done=ready();
        if(left || done || lost() || now>=deadline) {
            if(result==GpuWaitWaiting)GpuClearWait();
            status=left?kIOReturnAborted:done?kIOReturnSuccess:lost()?kIOReturnAborted:kIOReturnTimeout;
            break;
        }
        if(result==GpuWaitWaiting)result=GpuBlock();
        interrupted=result==GpuWaitInterrupted;
    }
    __atomic_fetch_sub(waiting,1,__ATOMIC_SEQ_CST);
    return status;
}
#endif
