/* SPDX-License-Identifier: MIT */
#ifndef GPU_SURFACE_CACHE_H
#define GPU_SURFACE_CACHE_H
#include "GpuDevice.h"
class OSObject;

/* The CPU's lock of an IOSurface waits for the GPU's writes: through the device cache that IOSurface.kext keeps in a surface for each
 * device. And shared events are its IOSurfaceSharedEvents. Fills services' members for both; false without memory. accelerator: the
 * IOService the caches are for. */
bool GpuSurfaceCachesStart(GpuDevice *,OSObject *accelerator,GpuServices *services);
void GpuSurfaceCachesStop(GpuDevice *);
#endif
