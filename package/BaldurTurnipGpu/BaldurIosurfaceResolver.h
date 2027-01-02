// SPDX-License-Identifier: BSD-2-Clause-Patent
// Runtime resolver for com.apple.iokit.IOSurface C++ KPIs when BaldurTurnipGpu is
// linked as a static archive into mach.development.bcm2837 (XNU base kernel).
#pragma once

#include <IOKit/IOTypes.h>
#include <kern/thread_call.h>
#include <stdint.h>

class IOMemoryDescriptor;
class IOSurfaceDeviceCache;
class IOSurfaceSharedEvent;
class IOSurfaceSharedEventListener;
class OSObject;

using BaldurDeviceCacheControl = void (*)(void *accelerator, IOSurfaceDeviceCache *,
                                          unsigned operation, unsigned long long,
                                          unsigned long long);
using BaldurEventSignaled = void (*)(OSObject *target, IOSurfaceSharedEvent *,
                                     unsigned long long value, unsigned long long options);

struct BaldurIosurfaceApi {
    OSObject *(*lookupSurface)(OSObject *root, uint32_t id, task_t task);
    IOReturn (*copyPortNameForSurfaceInTask)(OSObject *root, task_t task, OSObject *surface, uint32_t *name);
    IOMemoryDescriptor *(*getMemoryDescriptor)(const OSObject *surface);
    uint64_t (*getAllocOffset)(const OSObject *surface);
    uint64_t (*getAllocSize)(const OSObject *surface);
    IOSurfaceDeviceCache *(*deviceCacheForAccelerator)(OSObject *surface, void *accelerator,
                                                       unsigned buffer, unsigned plane);
    void (*cacheSetControlFunc)(IOSurfaceDeviceCache *cache, void *context, BaldurDeviceCacheControl control);
    int (*cacheSetCurrent)(IOSurfaceDeviceCache *cache);
    void (*cacheProcessorDataUpdated)(IOSurfaceDeviceCache *cache, bool flush);
    void (*eventSignalCompleted)(IOSurfaceSharedEvent *event, uint64_t value);
    IOSurfaceSharedEvent *(*eventRetainFromTask)(task_t task, uint32_t port);
    unsigned long long (*eventGetCompletedValue)(const IOSurfaceSharedEvent *event);
    IOSurfaceSharedEventListener *(*eventListener)(thread_call_priority_t priority);
    IOReturn (*eventNotifyListener)(IOSurfaceSharedEvent *event,
                                    IOSurfaceSharedEventListener *listener,
                                    unsigned long long value, unsigned long long options,
                                    OSObject *target, BaldurEventSignaled fn);
    uint32_t (*getPixelFormat)(const OSObject *surface);
    uint32_t (*getPlaneCount)(const OSObject *surface);
    uint64_t (*getPlaneWidth)(const OSObject *surface, uint32_t plane);
    uint64_t (*getPlaneHeight)(const OSObject *surface, uint32_t plane);
    uint64_t (*getPlaneOffset)(const OSObject *surface, uint32_t plane);
    uint64_t (*getPlaneBytesPerRow)(const OSObject *surface, uint32_t plane);
    uint8_t (*getCompressionTypeOfPlane)(const OSObject *surface, uint32_t plane);
    IOReturn (*deviceLockSurface)(OSObject *surface, uint32_t options);
    IOReturn (*deviceUnlockSurface)(OSObject *surface, uint32_t options);
    bool videoReady;
};

/* Resolves and validates the 14 core (10 base + 4 shared-event) + 9 optional video = 23
 * com.apple.iokit.IOSurface entry points once (idempotent). The 9 optional VideoToolbox KPIs
 * are validated independently and gate `videoReady` without ever failing core TurnipMetal
 * resolution. Returns nullptr if IOSurface.kext is not loaded or core validation fails. */
const BaldurIosurfaceApi *BaldurIosurfaceResolve(void);
