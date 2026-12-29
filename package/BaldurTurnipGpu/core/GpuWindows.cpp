/* SPDX-License-Identifier: MIT */
/* The windows of OpenGL. IOKit's IOAccelSurface functions open a connection for each: the window server's library says how big the window is
 * and, whenever the program flushes, asks for the image to show. The Metal driver, which OpenGL draws with in the same task, finds the
 * window by its id over its own connection and leaves the images here (gpu_abi.h). */
#include "GpuUserClient.h"
#include <IOKit/IOLib.h>
#include <IOKit/IOUserClient.h>

namespace {
IOLock *gLock;                                         /* of the list and of every window in it */
}

class GpuWindowClient final : public IOUserClient {
    OSDeclareFinalStructors(GpuWindowClient)
public:
    enum Method : uint32_t {SetId=7,SetShape=9,Control=16};              /* IOKit's numbers */
    enum : uint32_t {ControlImagePort=0x14};
    struct Shape {uint32_t rects;int16_t x,y,width,height;};             /* and the rectangles, which nobody needs */

    static GpuWindowClient *first;
    GpuWindowClient *next=nullptr;
    task_t task=nullptr;
    GpuWindow window{};
    struct {OSObject *surface;uint32_t id;} images[2]={};

    void dropImages() {for(auto &image:images) {OSSafeReleaseNULL(image.surface);image.id=0;}}
    void open(task_t);
    IOReturn clientClose() APPLE_KEXT_OVERRIDE;
    IOReturn externalMethod(uint32_t selector,IOExternalMethodArguments *,IOExternalMethodDispatch *,OSObject *,void *) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndFinalStructors(GpuWindowClient,IOUserClient)
GpuWindowClient *GpuWindowClient::first;

void GpuWindowClient::open(task_t owner)
{
    task=owner;
    IOLockLock(gLock);
    next=first;first=this;
    IOLockUnlock(gLock);
}
IOReturn GpuWindowClient::clientClose()
{
    IOLockLock(gLock);
    for(GpuWindowClient **at=&first;*at;at=&(*at)->next)
        if(*at==this) {*at=next;break;}
    dropImages();
    IOLockUnlock(gLock);
    terminate();
    return kIOReturnSuccess;
}
IOReturn GpuWindowClient::externalMethod(uint32_t selector,IOExternalMethodArguments *a,IOExternalMethodDispatch *,OSObject *,void *)
{
    if(!a || a->scalarInputCount!=2 || a->structureInputDescriptor || a->structureOutputDescriptor)return kIOReturnBadArgument;
    const uint64_t *in=a->scalarInput;
    switch(selector) {
    case SetId:
        IOLockLock(gLock);
        window.id=uint32_t(in[0]);window.mode=uint32_t(in[1]);
        IOLockUnlock(gLock);
        return kIOReturnSuccess;
    case SetShape: {
        Shape shape;
        if(a->structureInputSize<sizeof shape)return kIOReturnBadArgument;
        memcpy(&shape,a->structureInput,sizeof shape);
        const uint32_t width=shape.width>0?shape.width:1,height=shape.height>0?shape.height:1;
        IOLockLock(gLock);
        if(width!=window.width || height!=window.height)dropImages();
        window.width=width;window.height=height;
        IOLockUnlock(gLock);
        return kIOReturnSuccess;
    }
    case Control: {
        if(in[0]!=ControlImagePort)return kIOReturnUnsupported;
        if(in[1]>=2 || a->scalarOutputCount!=1)return kIOReturnBadArgument;
        IOLockLock(gLock);
        OSObject *surface=images[in[1]].surface;
        if(surface)surface->retain();
        IOLockUnlock(gLock);
        if(!surface)return kIOReturnNotReady;
        uint32_t name=0;
        const IOReturn status=GpuSurfacePort(task,surface,&name);
        surface->release();
        a->scalarOutput[0]=name;
        return status;
    }
    default: return kIOReturnUnsupported;
    }
}

/* With the lock. */
static GpuWindowClient *find(task_t task,uint32_t id)
{
    for(GpuWindowClient *one=GpuWindowClient::first;one;one=one->next)
        if(one->task==task && one->window.id==id && one->window.width)return one;
    return nullptr;
}
IOReturn GpuFindWindow(task_t task,GpuWindow *window)
{
    if(window->mode || window->width || window->height)return kIOReturnBadArgument;
    IOLockLock(gLock);
    const GpuWindowClient *found=find(task,window->id);
    if(found)*window=found->window;
    IOLockUnlock(gLock);
    return found?kIOReturnSuccess:kIOReturnNotFound;
}
IOReturn GpuSetWindowImage(task_t task,GpuWindowImage *image)
{
    if(image->zero || image->index>=2)return kIOReturnBadArgument;
    OSObject *surface=image->surface?GpuSurfaceLookUp(task,image->surface):nullptr;
    if(image->surface && !surface)return kIOReturnBadArgument;
    IOReturn status=kIOReturnSuccess;
    IOLockLock(gLock);
    GpuWindowClient *window=find(task,image->id);
    if(!window)status=kIOReturnNotFound;
    else if(window->window.width!=image->width || window->window.height!=image->height)status=kIOReturnNotReady;
    else {
        auto &held=window->images[image->index];
        if(surface) {
            OSObject *old=held.surface;
            held={surface,image->surface};
            surface=old;
        }
        image->surface=held.id;
    }
    IOLockUnlock(gLock);
    OSSafeReleaseNULL(surface);
    return status;
}

IOReturn GpuNewWindowClient(IOService *provider,task_t task,void *security,OSDictionary *properties,IOUserClient **handler)
{
    auto *client=new GpuWindowClient;
    if(!client)return kIOReturnNoMemory;
    if(!client->initWithTask(task,security,GpuWindowOpenType,properties) || !client->attach(provider)) {
        client->release();
        return kIOReturnNoResources;
    }
    if(!client->start(provider)) {
        client->detach(provider);
        client->release();
        return kIOReturnNoResources;
    }
    client->open(task);
    *handler=client;
    return kIOReturnSuccess;
}
bool GpuWindowsStart() {return gLock || (gLock=IOLockAlloc());}
