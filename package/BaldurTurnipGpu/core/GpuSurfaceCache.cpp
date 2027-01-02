/* SPDX-License-Identifier: MIT */
#include "GpuSurfaceCache.h"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <libkern/c++/OSObject.h>
#ifndef GPU_HOST_TEST
#include <sys/kernel_types.h>
#include "BaldurIosurfaceResolver.h"
#endif

/* IOSurface.kext's exported members, called with the object first. A surface's current device cache is the one whose device wrote it last.
 * A CPU lock of the surface makes it nobody's and calls the cache's control function (IOSurface::synchronize_device_caches). */
class IOSurfaceDeviceCache;
class IOSurfaceSharedEvent;
class IOSurfaceSharedEventListener;
using DeviceCacheControl=void (*)(void *accelerator,IOSurfaceDeviceCache *,unsigned operation,unsigned long long,unsigned long long);
using EventSignaled=void (*)(OSObject *target,IOSurfaceSharedEvent *,unsigned long long value,unsigned long long options);
#ifndef GPU_HOST_TEST
static_assert(__builtin_ptrauth_type_discriminator(DeviceCacheControl)==0xf8d7,"IOSurfaceDeviceCache::wait authenticates the pointer with it");
static_assert(__builtin_ptrauth_type_discriminator(EventSignaled)==0xe90c,"IOSurfaceSharedEventNotification::sendNotification does, too");
#endif
/* wait(), accelRelease(), unpurge(), setPurgeable() with the memory's new state, signalEventOperation(): called without the surface's lock,
 * which the last release of a cache takes. free() and purge(), 4 and 5, come with it held. */
enum : unsigned {CacheWait=2,CacheRelease=3,CacheUnpurge=6,CacheSetPurgeable=7,CacheSignal=9};
struct CacheSignalRequest {uint64_t operation,value;IOSurfaceSharedEvent *event;IOReturn result;};
/* Retained, and in the surface's list of caches: IOSurface::setPurgeable takes for granted that the current one is, and releases one that is not
 * under the lock its release takes. withSurfaceBufferOnAccelerator() makes a cache without listing it. */
#ifdef GPU_HOST_TEST
IOSurfaceDeviceCache *cacheOf(OSObject *surface,void *accelerator,unsigned buffer,unsigned plane) __asm("__ZN9IOSurface25deviceCacheForAcceleratorEPvjj");
void cacheSetControl(IOSurfaceDeviceCache *,void *context,DeviceCacheControl) __asm("__ZN20IOSurfaceDeviceCache14setControlFuncEPvPFvS0_PS_jyyE");
int cacheSetCurrent(IOSurfaceDeviceCache *) __asm("__ZN20IOSurfaceDeviceCache10setCurrentEv");
void cacheMemoryValid(IOSurfaceDeviceCache *,bool flush) __asm("__ZN20IOSurfaceDeviceCache20processorDataUpdatedEb");
IOSurfaceSharedEvent *eventNamed(task_t,uint32_t port) __asm("__ZN20IOSurfaceSharedEvent14retainFromTaskEP4taskj");
unsigned long long eventValue(const IOSurfaceSharedEvent *) __asm("__ZNK20IOSurfaceSharedEvent17getCompletedValueEv");
void eventSignal(IOSurfaceSharedEvent *,unsigned long long value) __asm("__ZN20IOSurfaceSharedEvent15signalCompletedEy");
IOSurfaceSharedEventListener *eventListener(thread_call_priority_t) __asm("__ZN28IOSurfaceSharedEventListener8listenerE22thread_call_priority_t");
IOReturn eventNotify(IOSurfaceSharedEvent *,IOSurfaceSharedEventListener *,unsigned long long value,unsigned long long options,
    OSObject *target,EventSignaled) __asm("__ZN20IOSurfaceSharedEvent14notifyListenerEP28IOSurfaceSharedEventListeneryyP8OSObjectPFvS3_PS_yyE");
#else
static inline IOSurfaceDeviceCache *cacheOf(OSObject *surface,void *accelerator,unsigned buffer,unsigned plane)
{
    const BaldurIosurfaceApi *api=BaldurIosurfaceResolve();
    return api?api->deviceCacheForAccelerator(surface,accelerator,buffer,plane):nullptr;
}
static inline void cacheSetControl(IOSurfaceDeviceCache *cache,void *context,DeviceCacheControl fn)
{
    const BaldurIosurfaceApi *api=BaldurIosurfaceResolve();
    if(api)api->cacheSetControlFunc(cache,context,fn);
}
static inline int cacheSetCurrent(IOSurfaceDeviceCache *cache)
{
    const BaldurIosurfaceApi *api=BaldurIosurfaceResolve();
    return api?api->cacheSetCurrent(cache):0;
}
static inline void cacheMemoryValid(IOSurfaceDeviceCache *cache,bool flush)
{
    const BaldurIosurfaceApi *api=BaldurIosurfaceResolve();
    if(api)api->cacheProcessorDataUpdated(cache,flush);
}
static inline IOSurfaceSharedEvent *eventNamed(task_t task,uint32_t port)
{
    const BaldurIosurfaceApi *api=BaldurIosurfaceResolve();
    return (api && api->eventRetainFromTask)?api->eventRetainFromTask(task,port):nullptr;
}
static inline unsigned long long eventValue(const IOSurfaceSharedEvent *event)
{
    const BaldurIosurfaceApi *api=BaldurIosurfaceResolve();
    return (api && api->eventGetCompletedValue)?api->eventGetCompletedValue(event):0;
}
static inline void eventSignal(IOSurfaceSharedEvent *event,unsigned long long value)
{
    const BaldurIosurfaceApi *api=BaldurIosurfaceResolve();
    if(api)api->eventSignalCompleted(event,value);
}
static inline IOSurfaceSharedEventListener *eventListener(thread_call_priority_t priority)
{
    const BaldurIosurfaceApi *api=BaldurIosurfaceResolve();
    return (api && api->eventListener)?api->eventListener(priority):nullptr;
}
static inline IOReturn eventNotify(IOSurfaceSharedEvent *event,IOSurfaceSharedEventListener *listener,unsigned long long value,
    unsigned long long options,OSObject *target,EventSignaled fn)
{
    const BaldurIosurfaceApi *api=BaldurIosurfaceResolve();
    return (api && api->eventNotifyListener)?api->eventNotifyListener(event,listener,value,options,target,fn):kIOReturnNotReady;
}
#endif

namespace {
GpuDevice *gDevice;
OSObject *gAccelerator;
IOSurfaceSharedEventListener *gListener;

void control(void *,IOSurfaceDeviceCache *cache,unsigned operation,unsigned long long argument,unsigned long long)
{
    GpuDevice *const device=__atomic_load_n(&gDevice,__ATOMIC_ACQUIRE);
    GpuRun run{};
    if(operation==CacheWait) {if(device)device->waitSurface(cache,UINT64_MAX,&run);}
    else if(operation==CacheRelease)reinterpret_cast<OSObject *>(cache)->release();
    else if(operation==CacheUnpurge || (operation==CacheSetPurgeable && argument!=kIOMemoryPurgeableKeepCurrent)) {
        if(device)device->surfacePurgeable(cache,operation==CacheSetPurgeable && argument!=kIOMemoryPurgeableNonVolatile);
    }
    else if(operation==CacheSignal) {
        auto *signal=reinterpret_cast<CacheSignalRequest *>(argument);
        signal->result=device?device->waitSurface(cache,UINT64_MAX,&run):kIOReturnNotReady;
        if(!signal->result)eventSignal(signal->event,signal->value);
    }
}
void *watch(void *surface)
{
    OSObject *const accelerator=__atomic_load_n(&gAccelerator,__ATOMIC_ACQUIRE);
    GpuDevice *const device=__atomic_load_n(&gDevice,__ATOMIC_ACQUIRE);
    if(!accelerator || !device)return nullptr;
    IOSurfaceDeviceCache *cache=cacheOf(static_cast<OSObject *>(surface),accelerator,1,0);   /* buffer 0 is the CPU's */
    if(cache)cacheSetControl(cache,device,control);
    return cache;
}
void written(void *watch)
{
    auto *cache=static_cast<IOSurfaceDeviceCache *>(watch);
    cacheSetCurrent(cache);
    cacheMemoryValid(cache,false);                     /* the GPU writes the surface's own pages: purging them loses the picture */
}
void done(void *surface,void *watch)
{
    if(watch)static_cast<OSObject *>(watch)->release();
    static_cast<OSObject *>(surface)->release();
}
void signaled(OSObject *,IOSurfaceSharedEvent *event,unsigned long long,unsigned long long)
{
    GpuDevice *const device=__atomic_load_n(&gDevice,__ATOMIC_ACQUIRE);
    if(device)device->eventSignaled(event);
}
void *eventOf(void *task,uint32_t port) {return eventNamed(static_cast<task_t>(task),port);}
uint64_t valueOf(const void *event) {return eventValue(static_cast<const IOSurfaceSharedEvent *>(event));}
void reach(void *event,uint64_t value) {eventSignal(static_cast<IOSurfaceSharedEvent *>(event),value);}
IOReturn tellOf(void *event,uint64_t value)
{
    IOSurfaceSharedEventListener *const listener=__atomic_load_n(&gListener,__ATOMIC_ACQUIRE);
    OSObject *const accelerator=__atomic_load_n(&gAccelerator,__ATOMIC_ACQUIRE);
    if(!listener || !accelerator)return kIOReturnNotReady;
    return eventNotify(static_cast<IOSurfaceSharedEvent *>(event),listener,value,0,accelerator,signaled);
}
void drop(void *event) {static_cast<OSObject *>(event)->release();}
}

bool GpuSurfaceCachesStart(GpuDevice *device,OSObject *accelerator,GpuServices *services)
{
    IOSurfaceSharedEventListener *listener=eventListener(THREAD_CALL_PRIORITY_KERNEL_HIGH);
    if(!listener)return false;
    IOSurfaceSharedEventListener *prior=__atomic_exchange_n(&gListener,listener,__ATOMIC_ACQ_REL);
#ifndef GPU_HOST_TEST
    if(prior)reinterpret_cast<OSObject *>(prior)->release();
#else
    (void)prior;
#endif
    __atomic_store_n(&gDevice,device,__ATOMIC_RELEASE);
    __atomic_store_n(&gAccelerator,accelerator,__ATOMIC_RELEASE);
    services->surface_watch=watch;services->surface_written=written;services->surface_done=done;
    services->event=eventOf;services->event_value=valueOf;services->event_signal=reach;services->event_notify=tellOf;services->event_done=drop;
    return true;
}
void GpuSurfaceCachesStop(GpuDevice *device)
{
    GpuDevice *expected=device;
    if(__atomic_compare_exchange_n(&gDevice,&expected,nullptr,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE)) {
        __atomic_store_n(&gAccelerator,nullptr,__ATOMIC_RELEASE);
        IOSurfaceSharedEventListener *listener=__atomic_exchange_n(&gListener,nullptr,__ATOMIC_ACQ_REL);
#ifndef GPU_HOST_TEST
        if(listener)reinterpret_cast<OSObject *>(listener)->release();
#else
        (void)listener;
#endif
    }
}
