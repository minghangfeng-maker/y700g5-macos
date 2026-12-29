/* SPDX-License-Identifier: MIT */
#include "GpuUserClient.h"
#include "GpuSurfaceCache.h"
#include "BaldurIosurfaceResolver.h"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <string.h>
#include <sys/kernel_types.h>

extern "C" {
void proc_name(int pid,char *,int);
int proc_selfpid(void);
proc_t current_proc(void);
int csproc_get_platform_binary(proc_t);
const char *cs_identity_get(proc_t);
}
/* IOSurface.kext's exported members, resolved dynamically via BaldurIosurfaceResolver. */
static inline OSObject *surfaceLookUp(OSObject *root,uint32_t id,task_t task)
{
    const BaldurIosurfaceApi *api=BaldurIosurfaceResolve();
    return api?api->lookupSurface(root,id,task):nullptr;
}
static inline IOReturn surfacePort(OSObject *root,task_t task,OSObject *surface,uint32_t *name)
{
    const BaldurIosurfaceApi *api=BaldurIosurfaceResolve();
    return api?api->copyPortNameForSurfaceInTask(root,task,surface,name):kIOReturnNotReady;
}
static inline IOMemoryDescriptor *surfaceMemory(const OSObject *surface)
{
    const BaldurIosurfaceApi *api=BaldurIosurfaceResolve();
    return api?api->getMemoryDescriptor(surface):nullptr;
}
static inline uint64_t surfaceOffset(const OSObject *surface)
{
    const BaldurIosurfaceApi *api=BaldurIosurfaceResolve();
    return api?api->getAllocOffset(surface):0;
}
static inline uint64_t surfaceBytes(const OSObject *surface)
{
    const BaldurIosurfaceApi *api=BaldurIosurfaceResolve();
    return api?api->getAllocSize(surface):0;
}

namespace {
GpuDevice *gDevice;
IOService *gSurfaceRoot;

bool callerIsRenderServer()
{
    proc_t process=current_proc();
    const char *id=process && csproc_get_platform_binary(process)?cs_identity_get(process):nullptr;
    return id && !strcmp(id,"com.apple.WindowServer");
}

bool findSurface(void *task,uint32_t id,void **surface,IOMemoryDescriptor **memory,uint64_t *offset,uint64_t *bytes)
{
    OSObject *found=GpuSurfaceLookUp(static_cast<task_t>(task),id);
    if(!found)return false;
    *memory=surfaceMemory(found);*offset=surfaceOffset(found);*bytes=surfaceBytes(found);
    if(!*memory || !*bytes) {found->release();return false;}
    *surface=found;
    return true;
}
IOMemoryMap *mapIn(IOMemoryDescriptor *memory,void *task,bool cached,uint64_t *address)
{
    IOMemoryMap *map=memory->createMappingInTask(static_cast<task_t>(task),0,kIOMapAnywhere|(cached?0:kIOMapWriteCombineCache));
    if(map)*address=map->getAddress();
    return map;
}
void unmap(IOMemoryMap *map) {map->release();}
void pageDone(void *page) {static_cast<IOBufferMemoryDescriptor *>(page)->release();}
}

static OSObject *surfaceRoot()
{
    IOService *root=__atomic_load_n(&gSurfaceRoot,__ATOMIC_ACQUIRE);
    if(root)return root;
    OSDictionary *match=IOService::nameMatching("IOSurfaceRoot");
    root=match?IOService::copyMatchingService(match):nullptr;
    if(match)match->release();
    if(!root || !root->metaCast("IOSurfaceRoot")) {OSSafeReleaseNULL(root);return nullptr;}
    IOService *none=nullptr;
    if(!__atomic_compare_exchange_n(&gSurfaceRoot,&none,root,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE)) {root->release();root=none;}
    return root;
}
OSObject *GpuSurfaceLookUp(task_t task,uint32_t id)
{
    OSObject *root=surfaceRoot();
    return root?surfaceLookUp(root,id,task):nullptr;
}
IOReturn GpuSurfacePort(task_t task,OSObject *surface,uint32_t *name)
{
    OSObject *root=surfaceRoot();
    return root?surfacePort(root,task,surface,name):kIOReturnNotReady;
}

/* An event on its way to another task: what the send right names. */
class GpuEventPort final : public OSObject {
    OSDeclareFinalStructors(GpuEventPort)
public:
    GpuTimeline *timeline=nullptr;                     /* counted */
    /* Takes the caller's reference. */
    static GpuEventPort *with(GpuTimeline *event)
    {
        auto *port=new GpuEventPort;
        if(!port || !port->init()) {event->release();OSSafeReleaseNULL(port);return nullptr;}
        port->timeline=event;
        return port;
    }
    void free() APPLE_KEXT_OVERRIDE {if(timeline)timeline->release();OSObject::free();}
};
OSDefineMetaClassAndFinalStructors(GpuEventPort,OSObject)

/* The sandbox profiles of the system's programs let them open a class of this name. */
class AGXDeviceUserClient final : public IOUserClient {
    OSDeclareFinalStructors(AGXDeviceUserClient)
    task_t task_=nullptr;
    GpuConnection *connection_=nullptr;
    IOMemoryMap *page_=nullptr;
    uint32_t closed_=0;
    IOReturn call(uint32_t method,const void *in,uint32_t in_bytes,void *out,uint32_t out_bytes);
public:
    IOReturn mount(task_t);
    void close();
    IOReturn clientClose() APPLE_KEXT_OVERRIDE;
    void free() APPLE_KEXT_OVERRIDE;
    IOReturn externalMethod(uint32_t selector,IOExternalMethodArguments *,IOExternalMethodDispatch *,OSObject *,void *) APPLE_KEXT_OVERRIDE;
};
OSDefineMetaClassAndFinalStructors(AGXDeviceUserClient,IOUserClient)

IOReturn AGXDeviceUserClient::mount(task_t task)
{
    task_=task;
    if(gDevice->lost())return kIOReturnNotResponding;
    auto *page=IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,kIODirectionInOut,GpuPageBytes,GpuPageSize);
    if(!page)return kIOReturnNoMemory;
    memset(page->getBytesNoCopy(),0,GpuPageBytes);
    char name[32]={};
    proc_name(proc_selfpid(),name,sizeof name);        /* for the log lines */
    connection_=gDevice->open(static_cast<GpuPage *>(page->getBytesNoCopy()),page,proc_selfpid(),name,callerIsRenderServer());
    if(!connection_) {page->release();return kIOReturnNoMemory;}
    return (page_=page->createMappingInTask(task,0,kIOMapAnywhere|kIOMapReadOnly))?kIOReturnSuccess:kIOReturnNoMemory;
}
void AGXDeviceUserClient::close()
{
    if(__atomic_exchange_n(&closed_,1,__ATOMIC_ACQ_REL))return;
    if(connection_)gDevice->close(connection_);
}
IOReturn AGXDeviceUserClient::clientClose()
{
    close();
    terminate();
    return kIOReturnSuccess;
}
void AGXDeviceUserClient::free()
{
    if(connection_)gDevice->forget(connection_);
    OSSafeReleaseNULL(page_);
    IOUserClient::free();
}
IOReturn AGXDeviceUserClient::externalMethod(uint32_t selector,IOExternalMethodArguments *a,IOExternalMethodDispatch *,OSObject *,void *)
{
    if(!a || a->scalarInputCount || a->scalarOutputCount || a->structureInputDescriptor || a->structureOutputDescriptor)
        return kIOReturnBadArgument;
    return call(selector,a->structureInput,a->structureInputSize,a->structureOutput,a->structureOutputSize);
}
IOReturn AGXDeviceUserClient::call(uint32_t method,const void *in,uint32_t in_bytes,void *out,uint32_t out_bytes)
{
    enum : uint16_t {Arrays=UINT16_MAX};               /* a header and its arrays, which the device measures */
    static const struct {uint16_t in,out;} sizes[GpuMethodCount]={
        {0,sizeof(GpuInfo)},{sizeof(GpuBoCreate),sizeof(GpuBoCreated)},{sizeof(GpuBoState),sizeof(GpuBoState)},{0,sizeof(GpuQueueCreated)},
        {sizeof(GpuEventCreate),sizeof(GpuEventCreated)},{sizeof(GpuHandle),sizeof(GpuPort)},{sizeof(GpuPoint),0},
        {Arrays,sizeof(GpuSubmitted)},{Arrays,0},{sizeof(GpuHandle),0},{sizeof(GpuWindow),sizeof(GpuWindow)},
        {sizeof(GpuWindowImage),sizeof(GpuWindowImage)},{Arrays,sizeof(GpuSubmitted)}};
    if(method>=GpuMethodCount)return kIOReturnUnsupported;
    if((sizes[method].in!=Arrays && in_bytes!=sizes[method].in) || out_bytes!=sizes[method].out)return kIOReturnBadArgument;
    const auto request=[in]<class T>(T *v) {memcpy(v,in,sizeof *v);};
    const auto reply=[out](const auto &v) {memcpy(out,&v,sizeof v);return kIOReturnSuccess;};
    IOReturn status;
    switch(method) {
    case GpuMethodInfo: {
        GpuInfo info;
        gDevice->info(connection_,&info);
        info.page=page_->getAddress();
        return reply(info);
    }
    case GpuMethodBoCreate: {
        GpuBoCreate create;
        GpuBoCreated created;
        request(&create);
        status=gDevice->createBo(connection_,task_,create,&created);
        return status?status:reply(created);
    }
    case GpuMethodBoState: {
        GpuBoState state;
        request(&state);
        status=gDevice->setBoState(connection_,state,&state.state);
        return status?status:reply(state);
    }
    case GpuMethodQueueCreate: {
        GpuQueueCreated created;
        status=gDevice->createQueue(connection_,&created);
        return status?status:reply(created);
    }
    case GpuMethodEventCreate: {
        GpuEventCreate create;
        GpuEventCreated created;
        request(&create);
        if(create.zero || (create.port && create.initial))return kIOReturnBadArgument;
        OSObject *named=nullptr;
        if(create.port && copyObjectForPortNameInTask(task_,create.port,&named)!=kIOReturnSuccess)return kIOReturnBadArgument;
        auto *port=OSDynamicCast(GpuEventPort,named);
        status=create.port && !port?kIOReturnBadArgument:gDevice->createEvent(connection_,port?port->timeline:nullptr,create.initial,&created);
        OSSafeReleaseNULL(named);
        return status?status:reply(created);
    }
    case GpuMethodEventExport: {
        GpuHandle event;
        request(&event);
        GpuTimeline *timeline=gDevice->copyEvent(connection_,event.handle);
        if(!timeline)return kIOReturnBadArgument;
        auto *port=GpuEventPort::with(timeline);
        if(!port)return kIOReturnNoMemory;
        GpuPort name{};
        status=copyPortNameForObjectInTask(task_,port,&name.name);
        port->release();
        return status?status:reply(name);
    }
    case GpuMethodEventSignal: {
        GpuPoint point;
        request(&point);
        return gDevice->signal(connection_,point);
    }
    case GpuMethodSubmit:
    case GpuMethodBind: {
        GpuSubmitted submitted;
        status=method==GpuMethodSubmit?gDevice->submit(connection_,in,in_bytes,&submitted.value):
            gDevice->bind(connection_,in,in_bytes,&submitted.value);
        return status?status:reply(submitted);
    }
    case GpuMethodWait: return gDevice->wait(connection_,in,in_bytes);
    case GpuMethodWindow: {
        GpuWindow window;
        request(&window);
        status=GpuFindWindow(task_,&window);
        return status?status:reply(window);
    }
    case GpuMethodWindowImage: {
        GpuWindowImage image;
        request(&image);
        status=GpuSetWindowImage(task_,&image);
        return status?status:reply(image);
    }
    default: {
        GpuHandle object;
        request(&object);
        return gDevice->closeHandle(connection_,object.handle);
    }
    }
}

IOReturn GpuNewUserClient(IOService *provider,task_t task,void *security,uint32_t type,OSDictionary *properties,IOUserClient **handler)
{
    *handler=nullptr;
    if(!gDevice)return kIOReturnNotReady;
    if(type==GpuWindowOpenType)return GpuNewWindowClient(provider,task,security,properties,handler);
    if(type!=GpuOpenType)return kIOReturnUnsupported;
    auto *client=new AGXDeviceUserClient;
    if(!client)return kIOReturnNoMemory;
    IOReturn status=client->initWithTask(task,security,type,properties)?client->mount(task):kIOReturnNoResources;
    if(!status && !client->attach(provider))status=kIOReturnNoResources;
    if(!status && !client->start(provider)) {client->detach(provider);status=kIOReturnNoResources;}
    if(status) {
        client->close();
        client->release();
        return status;
    }
    *handler=client;
    return kIOReturnSuccess;
}

IOReturn GpuStart(GpuDevice *device,IOService *service,GpuDeviceConfig config)
{
    if(!GpuWindowsStart())return kIOReturnNoMemory;
    GpuSurfaceCachesStart(device,service,&config.services);
    config.services.surface=findSurface;
    config.services.map=mapIn;config.services.unmap=unmap;config.services.page_done=pageDone;
    const IOReturn status=device->start(config);
    if(!status)__atomic_store_n(&gDevice,device,__ATOMIC_RELEASE);
    else GpuSurfaceCachesStop(device);
    return status;
}
void GpuStop(GpuDevice *device)
{
    GpuDevice *expected=device;
    (void)__atomic_compare_exchange_n(&gDevice,&expected,nullptr,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE);
    GpuSurfaceCachesStop(device);
}
GpuDevice *GpuStarted() {return __atomic_load_n(&gDevice,__ATOMIC_ACQUIRE);}
