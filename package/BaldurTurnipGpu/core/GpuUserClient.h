/* SPDX-License-Identifier: MIT */
#ifndef GPU_USER_CLIENT_H
#define GPU_USER_CLIENT_H
#include "GpuDevice.h"
class IOService;
class IOUserClient;
class OSDictionary;
class OSObject;
struct GpuWindow;
struct GpuWindowImage;

/* Starts the device with IOKit's side of the services. service stands for the GPU: its newUserClient is GpuNewUserClient, and once it is
 * registered programs can open it. */
IOReturn GpuStart(GpuDevice *,IOService *service,GpuDeviceConfig);
void GpuStop(GpuDevice *);
GpuDevice *GpuStarted();                               /* null before that */
IOReturn GpuNewUserClient(IOService *provider,task_t,void *security,uint32_t type,OSDictionary *properties,IOUserClient **);

/* A retained IOSurface that the task may look up, and a send right to one for the task. */
OSObject *GpuSurfaceLookUp(task_t,uint32_t id);
IOReturn GpuSurfacePort(task_t,OSObject *surface,uint32_t *name);

/* GpuWindows.cpp */
bool GpuWindowsStart();
IOReturn GpuNewWindowClient(IOService *provider,task_t,void *security,OSDictionary *properties,IOUserClient **);
IOReturn GpuFindWindow(task_t,GpuWindow *);
IOReturn GpuSetWindowImage(task_t,GpuWindowImage *);
#endif
