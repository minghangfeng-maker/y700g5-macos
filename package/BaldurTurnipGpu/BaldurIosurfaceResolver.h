// SPDX-License-Identifier: BSD-2-Clause-Patent
// Runtime resolver for com.apple.iokit.IOSurface C++ KPIs when BaldurTurnipGpu is
// linked as a static archive into mach.development.bcm2837 (XNU base kernel).
#pragma once

#include <IOKit/IOTypes.h>
#include <stdint.h>

class IOMemoryDescriptor;
class IOSurfaceDeviceCache;
class IOSurfaceSharedEvent;
class OSObject;

using BaldurDeviceCacheControl = void (*)(void *accelerator, IOSurfaceDeviceCache *,
                                          unsigned operation, unsigned long long,
                                          unsigned long long);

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
};

/* Resolves and validates all 10 com.apple.iokit.IOSurface entry points once (idempotent).
 * Returns nullptr if IOSurface.kext is not loaded or validation fails. */
const BaldurIosurfaceApi *BaldurIosurfaceResolve(void);
