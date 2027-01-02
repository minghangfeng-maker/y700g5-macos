/* SPDX-License-Identifier: MIT */
#ifndef GPU_PLATFORM_H
#define GPU_PLATFORM_H
#include <IOKit/IOTypes.h>
#include <stddef.h>
#include <stdint.h>

/* The kernel's threads, clocks and locks, as the core and a hardware driver use them: XNU's own calls, inline. With GPU_HOST_TEST they are
 * declared here and tests/kernel/HostSched.cpp implements them on the host's threads. */

/* wait_result_t (kern/kern_types.h). */
enum : int {GpuWaitWaiting=-1,GpuWaitAwakened=0,GpuWaitTimedOut=1,GpuWaitInterrupted=2,GpuWaitRestart=3};
typedef void (*GpuCallFn)(void *param0,void *param1);

#ifndef GPU_HOST_TEST
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <machine/machine_routines.h>
static_assert(GpuWaitWaiting==THREAD_WAITING && GpuWaitAwakened==THREAD_AWAKENED && GpuWaitTimedOut==THREAD_TIMED_OUT &&
              GpuWaitInterrupted==THREAD_INTERRUPTED && GpuWaitRestart==THREAD_RESTART,"wait results are XNU's");
typedef struct thread_call GpuCall;
static inline uint64_t GpuNow(void) {return mach_absolute_time();}
static inline uint64_t GpuNsToAbs(uint64_t ns) {uint64_t abs=0;nanoseconds_to_absolutetime(ns,&abs);return abs;}
static inline uint64_t GpuAbsToNs(uint64_t abs) {uint64_t ns=0;absolutetime_to_nanoseconds(abs,&ns);return ns;}
/* The thread waits for the event from here on, and sleeps in GpuBlock(). signals: any signal ends the wait, else only the thread's end.
 * exact: the deadline is the caller's, which the kernel may not put off to join other timers. */
static inline int GpuAssertWait(void *event,uint64_t deadline,bool signals=true,bool exact=false)
{
    const wait_interrupt_t interrupt=signals?THREAD_ABORTSAFE:THREAD_INTERRUPTIBLE;
    return exact?assert_wait_deadline_with_leeway(static_cast<event_t>(event),interrupt,TIMEOUT_URGENCY_SYS_CRITICAL,deadline,0):
                 assert_wait_deadline(static_cast<event_t>(event),interrupt,deadline);
}
static inline int GpuBlock(void) {return thread_block(THREAD_CONTINUE_NULL);}
static inline void GpuClearWait(void) {clear_wait(current_thread(),THREAD_AWAKENED);}
static inline void GpuWakeup(void *event) {thread_wakeup(static_cast<event_t>(event));}
/* An entry while the call runs has it run once more afterwards, never beside itself. Entered from any context, the interrupt's included. */
static inline GpuCall *GpuCallAllocate(GpuCallFn function,void *param0)
{
    return thread_call_allocate_with_options(function,param0,THREAD_CALL_PRIORITY_KERNEL_HIGH,THREAD_CALL_OPTIONS_ONCE);
}
static inline bool GpuCallEnter(GpuCall *call) {return thread_call_enter(call);}
static inline bool GpuCallEnterDelayed(GpuCall *call,uint64_t deadline) {return thread_call_enter_delayed(call,deadline);}
static inline bool GpuCallCancel(GpuCall *call) {return thread_call_cancel(call);}
static inline bool GpuCallCancelWait(GpuCall *call) {return thread_call_cancel_wait(call);}
static inline void GpuSleepUs(uint32_t microseconds)
{
    if(microseconds>=1000)IOSleep(microseconds/1000);
    if(microseconds%1000)IODelay(microseconds%1000);
}
static inline void GpuDelayUs(uint32_t microseconds) {IODelay(microseconds);}
/* Whether the system is short of memory: at any level above kVMPressureNormal, 0, at which it asks programs, too, to give some back
 * (osfmk/vm/vm_pageout.c, exported by Mach.exports; the SDK has no header for it). */
extern "C" kern_return_t mach_vm_pressure_level_monitor(boolean_t wait_for_pressure,unsigned int *pressure_level);
static inline bool GpuMemoryShort(void)
{
    unsigned int level=0;
    return mach_vm_pressure_level_monitor(false,&level)==KERN_SUCCESS && level;
}

/* GpuMutex may be held across a sleep; GpuSpin is what an interrupt takes. init() allocates them: the driver's objects are static and the
 * kernel has no allocator when their constructors run. */
class GpuMutex {
    IOLock *lock_=nullptr;
public:
    bool init() {return lock_ || (lock_=IOLockAlloc());}
    void lock() {IOLockLock(lock_);}
    void unlock() {IOLockUnlock(lock_);}
};
class GpuSpin {
    IOSimpleLock *lock_=nullptr;
    IOInterruptState interrupts_=0;                    /* the holder's */
public:
    bool init() {return lock_ || (lock_=IOSimpleLockAlloc());}
    void lock() {const IOInterruptState before=IOSimpleLockLockDisableInterrupt(lock_);interrupts_=before;}
    void unlock() {IOSimpleLockUnlockEnableInterrupt(lock_,interrupts_);}
};
#else
#include <atomic>
#include <functional>
#include <mutex>
#include <thread>
struct GpuCall;
uint64_t GpuNow(void);
uint64_t GpuNsToAbs(uint64_t ns);
uint64_t GpuAbsToNs(uint64_t abs);
int GpuAssertWait(void *event,uint64_t deadline,bool signals=true,bool exact=false);
int GpuBlock(void);
void GpuClearWait(void);
void GpuWakeup(void *event);
GpuCall *GpuCallAllocate(GpuCallFn function,void *param0);
bool GpuCallEnter(GpuCall *call);
bool GpuCallEnterDelayed(GpuCall *call,uint64_t deadline);
bool GpuCallCancel(GpuCall *call);
static inline bool GpuCallCancelWait(GpuCall *call) {return GpuCallCancel(call);}
void GpuSleepUs(uint32_t microseconds);
void GpuDelayUs(uint32_t microseconds);
bool GpuMemoryShort(void);
/* A test's, called whenever a mutex was let go of. Set while no other thread runs. */
inline std::function<void(const void *mutex)> HostUnlocked;
/* As with XNU's (lck_mtx_lock_fastpath in osfmk/kern/lock_mtx.c), an owner that takes it again is behind those who wait for it. */
class GpuMutex {
    std::mutex next_,m_;
    std::atomic<std::thread::id> owner_{};
public:
    bool init() {return true;}
    void lock() {const std::lock_guard<std::mutex> turn(next_);m_.lock();owner_.store(std::this_thread::get_id(),std::memory_order_relaxed);}
    void unlock() {owner_.store(std::thread::id(),std::memory_order_relaxed);m_.unlock();if(HostUnlocked)HostUnlocked(this);}
    bool held() const {return owner_.load(std::memory_order_relaxed)==std::this_thread::get_id();}
};
using GpuSpin=GpuMutex;
#endif

/* A deadline timeout_ns from now; UINT64_MAX stays "never". */
static inline uint64_t GpuDeadlineAfterNs(uint64_t timeout_ns)
{
    if(timeout_ns==UINT64_MAX)return UINT64_MAX;
    const uint64_t now=GpuNow(),delta=GpuNsToAbs(timeout_ns);
    return delta>UINT64_MAX-now?UINT64_MAX:now+delta;
}

template<class Lock> class GpuHeld {
    Lock &lock_;
public:
    explicit GpuHeld(Lock &lock):lock_(lock) {lock_.lock();}
    ~GpuHeld() {lock_.unlock();}
    GpuHeld(const GpuHeld &)=delete;
    GpuHeld &operator=(const GpuHeld &)=delete;
};

/* How long something took, for describe(). */
struct GpuTimes {
    static constexpr uint32_t Below[]={50,200,1000,5000,UINT32_MAX};   /* us */
    uint32_t counts[5]={};                             /* since the start */
    uint32_t longest=0;                                /* us, since the last describe() */
    /* True when it is the longest yet. */
    bool add(uint32_t us)
    {
        unsigned i=0;
        while(us>=Below[i] && i<4)++i;
        __atomic_fetch_add(&counts[i],1u,__ATOMIC_RELAXED);
        return us>__atomic_load_n(&longest,__ATOMIC_RELAXED);
    }
};
#endif
