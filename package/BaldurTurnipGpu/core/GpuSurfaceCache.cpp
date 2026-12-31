/* SPDX-License-Identifier: MIT */
#include "GpuSurfaceCache.h"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <libkern/c++/OSObject.h>
#ifndef GPU_HOST_TEST
#include "BaldurIosurfaceResolver.h"
#endif

/* IOSurface.kext's exported members, called with the object first. A surface's current device cache is the one whose device wrote it last.
 * A CPU lock of the surface makes it nobody's and calls the cache's control function (IOSurface::synchronize_device_caches). */
class IOSurfaceDeviceCache;
class IOSurfaceSharedEvent;
using DeviceCacheControl=void (*)(void *accelerator,IOSurfaceDeviceCache *,unsigned operation,unsigned long long,unsigned long long);
#ifndef GPU_HOST_TEST
static_assert(__builtin_ptrauth_type_discriminator(DeviceCacheControl)==0xf8d7,"IOSurfaceDeviceCache::wait authenticates the pointer with it");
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
void eventSignal(IOSurfaceSharedEvent *,uint64_t value) __asm("__ZN20IOSurfaceSharedEvent15signalCompletedEy");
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
static inline void eventSignal(IOSurfaceSharedEvent *event,uint64_t value)
{
    const BaldurIosurfaceApi *api=BaldurIosurfaceResolve();
    if(api)api->eventSignalCompleted(event,value);
}
#endif

namespace {
GpuDevice *gDevice;
void *gAccelerator;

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
    void *const accelerator=__atomic_load_n(&gAccelerator,__ATOMIC_ACQUIRE);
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
}

void GpuSurfaceCachesStart(GpuDevice *device,void *accelerator,GpuServices *services)
{
    __atomic_store_n(&gDevice,device,__ATOMIC_RELEASE);
    __atomic_store_n(&gAccelerator,accelerator,__ATOMIC_RELEASE);
    services->surface_watch=watch;services->surface_written=written;services->surface_done=done;
}
void GpuSurfaceCachesStop(GpuDevice *device)
{
    GpuDevice *expected=device;
    if(__atomic_compare_exchange_n(&gDevice,&expected,nullptr,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE))
        __atomic_store_n(&gAccelerator,nullptr,__ATOMIC_RELEASE);
}
