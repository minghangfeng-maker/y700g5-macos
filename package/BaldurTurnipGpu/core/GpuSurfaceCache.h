/* SPDX-License-Identifier: MIT */
#ifndef GPU_SURFACE_CACHE_H
#define GPU_SURFACE_CACHE_H
#include "GpuDevice.h"

/* The CPU's lock of an IOSurface waits for the GPU's writes: through the device cache that IOSurface.kext keeps in a surface for each
 * device. Fills services' surface_watch, surface_written and surface_done. accelerator: the IOService the caches are for. */
void GpuSurfaceCachesStart(GpuDevice *,void *accelerator,GpuServices *services);
void GpuSurfaceCachesStop(GpuDevice *);
#endif
