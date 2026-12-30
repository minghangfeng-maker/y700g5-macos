// SPDX-License-Identifier: BSD-2-Clause-Patent
// AppleVideoToolboxParavirtualizationDriver & UserClient for BALDUR (SM8850P) Iris VPU 4.0.
// Selectors: 0 buffers (shared send buffer + 256 KiB IOSharedDataQueue),
// 1/2 UUID register/deregister, 3 message with up to 5 IOSurface IDs, 4 queue drained.
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOSharedDataQueue.h>
#include <IOKit/IOLib.h>
#include <libkern/c++/OSMetaClass.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <sys/proc.h>
#include <kern/task.h>
#include "BaldurVideoVTContract.h"

SYSCTL_DECL(_kern);

static IOBufferMemoryDescriptor *capture;

extern "C" {
void *baldur_vthost_client_open(void *transport, bool (*send)(void *, const uint8_t *, uint32_t), task_t task, int pid);
bool baldur_vthost_available(void);
void baldur_vthost_client_close(void *host);
int baldur_vthost_message(void *host, const uint8_t *m, uint32_t n, const uint32_t *surfaces, unsigned surfaceCount);
volatile uint32_t baldur_vtpv_sent, baldur_vtpv_dropped;
}

namespace {
constexpr uint32_t FirstSendBytes = 0x4000;
constexpr uint64_t MaxSendBytes = baldurvideo::vtcontract::kMaxMessageBytes;
constexpr uint32_t QueueBytes = baldurvideo::vtcontract::kHostQueueBytes; // 256 KiB host->guest IOSharedDataQueue
constexpr uint32_t HeaderBytes = 48;        // 'vtpv' atom
constexpr uint32_t MaxSurfaces = 5;
constexpr unsigned LogEntries = 32, CaptureEntries = 32, CaptureBytes = baldurvideo::vtcontract::kCaptureSlotBytes;

uint32_t big32(const uint8_t *p) { return uint32_t(p[0]) << 24 | uint32_t(p[1]) << 16 | uint32_t(p[2]) << 8 | p[3]; }
uint64_t big64(const uint8_t *p) { return uint64_t(big32(p)) << 32 | big32(p + 4); }
} // namespace

extern "C" {
struct baldur_vtpv_record {
    uint32_t seq, pid, length, surface_count;
    uint32_t type, flags;
    uint64_t request;
    uint8_t uuid[16];
    uint32_t surfaces[MaxSurfaces];
    uint32_t reserved;
    uint8_t payload[64];
};
// 1 classes registered, 2 service published.
volatile uint32_t baldur_vtpv_stage, baldur_vtpv_opens, baldur_vtpv_messages, baldur_vtpv_refused, baldur_vtpv_uuids;
volatile uint32_t baldur_vtpv_selectors[8];
volatile uint32_t baldur_vtpv_notify_calls, baldur_vtpv_notify_type, baldur_vtpv_notify_result, baldur_vtpv_buffer_fail;
volatile uint32_t baldur_vtpv_closes;
struct baldur_vtpv_record baldur_vtpv_log[LogEntries];
volatile uint64_t baldur_vtpv_capture_pa;
int baldur_video_vt_attach(void);
}

static IOLock *captureLock;
struct CaptureKey { uint32_t type, dir; };
static CaptureKey captureKeys[CaptureEntries];
static uint32_t captureCount;

static void captureMessage(const uint8_t *bytes, uint32_t length, uint32_t direction) {
    if (!capture || !captureLock || length < HeaderBytes) return;
    const uint32_t type = big32(bytes + 8);
    const uint32_t seen = __atomic_load_n(&captureCount, __ATOMIC_ACQUIRE);
    if (seen >= CaptureEntries) return;
    for (unsigned i = 0; i < seen; ++i)
        if (captureKeys[i].dir == direction && captureKeys[i].type == type) return;
    IOLockLock(captureLock);
    const uint32_t cur = __atomic_load_n(&captureCount, __ATOMIC_RELAXED);
    bool dup = false;
    for (unsigned i = 0; i < cur; ++i)
        if (captureKeys[i].dir == direction && captureKeys[i].type == type) { dup = true; break; }
    if (!dup && cur < CaptureEntries) {
        uint8_t *region = static_cast<uint8_t *>(capture->getBytesNoCopy());
        uint8_t *slot = region + cur * CaptureBytes;
        const uint32_t kept = length <= baldurvideo::vtcontract::kCapturePayloadBytes
                                  ? length
                                  : baldurvideo::vtcontract::kCapturePayloadBytes;
        memcpy(slot + 4, &direction, 4);
        memcpy(slot + 8, bytes, kept);
        memcpy(slot, &length, 4);
        captureKeys[cur] = {type, direction};
        __atomic_store_n(&captureCount, cur + 1u, __ATOMIC_RELEASE);
    }
    IOLockUnlock(captureLock);
}

class AppleVideoToolboxParavirtualizationDriver : public IOService {
    OSDeclareDefaultStructors(AppleVideoToolboxParavirtualizationDriver)
public:
    bool start(IOService *provider) override {
        if (!IOService::start(provider)) return false;
        setProperty("IOUserClientClass", "AppleVideoToolboxParavirtualizationUserClient");
        setProperty("baldur-video-vt-guest-gate", "IOServiceMatching(AppleVideoToolboxParavirtualizationDriver)+IOServiceOpen(type=0)");
        // Synchronously so a process writing kern.baldur_video_vt sees the service immediately.
        registerService(kIOServiceSynchronous);
        IOLog("BaldurVideo: vt service started: AppleVideoToolboxParavirtualizationDriver (kern.hv_vmm_present untouched)\n");
        return true;
    }
};
OSDefineMetaClassAndStructors(AppleVideoToolboxParavirtualizationDriver, IOService)

class AppleVideoToolboxParavirtualizationUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleVideoToolboxParavirtualizationUserClient)
    typedef IOUserClient super;
    task_t owner;
    int ownerPid;
    char ownerName[32];
    IOLock *lock;
    IOBufferMemoryDescriptor *send;
    IOMemoryMap *sendMap;
    IOSharedDataQueue *queue;
    IOMemoryMap *queueMap;
    uint64_t capacity;
    IOLock *sendLock;
    void *host;
    uint32_t hostBusy;
    bool hostClosing;
    uint8_t uuids[32][16];
    unsigned uuidCount;
    static bool sendToGuest(void *transport, const uint8_t *bytes, uint32_t size);

    IOReturn buffers(uint64_t size, uint64_t *out);
    IOReturn message(uint64_t length, const uint64_t *surfaces, unsigned count, uint64_t *status);
public:
    bool initWithTask(task_t task, void *token, UInt32 type, OSDictionary *properties) override;
    bool start(IOService *provider) override;
    IOReturn clientClose() override;
    void free() override;
    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *arguments, IOExternalMethodDispatch *dispatch,
                            OSObject *target, void *reference) override;
    IOReturn registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t refCon) override;
};
OSDefineMetaClassAndStructors(AppleVideoToolboxParavirtualizationUserClient, IOUserClient)

// No entitlement at open, as in Apple's own driver: sandbox grant (0017) decides open,
// and each IOSurface is resolved strictly with this task's own rights (BaldurVideoVTCallerSurface.h).
bool AppleVideoToolboxParavirtualizationUserClient::initWithTask(task_t task, void *token, UInt32 type, OSDictionary *properties) {
    if (type != 0 || !super::initWithTask(task, token, type, properties)) return false;
    owner = task;
    ownerPid = -1;
    strlcpy(ownerName, "?", sizeof ownerName);
    proc_t process = task ? (proc_t)get_bsdtask_info(task) : nullptr;
    if (process) {
        ownerPid = proc_pid(process);
        proc_name(ownerPid, ownerName, sizeof ownerName);
    }
    setProperty("baldur-video-owner-pid", uint64_t(ownerPid), 32);
    setProperty("baldur-video-owner-name", ownerName);
    lock = IOLockAlloc();
    sendLock = IOLockAlloc();
    hostBusy = 0;
    hostClosing = false;
    return lock && sendLock;
}

bool AppleVideoToolboxParavirtualizationUserClient::start(IOService *provider) {
    if (!super::start(provider)) return false;
    const uint32_t opens = __atomic_fetch_add(&baldur_vtpv_opens, 1u, __ATOMIC_RELAXED) + 1u;
    IOLog("BaldurVideo: vt user client opened by pid %d (%s, count %u)\n", ownerPid, ownerName, opens);
    host = baldur_vthost_client_open(this, sendToGuest, owner, ownerPid);
    return host != nullptr;
}

IOReturn AppleVideoToolboxParavirtualizationUserClient::clientClose() {
    __atomic_fetch_add(&baldur_vtpv_closes, 1u, __ATOMIC_RELAXED);
    IOLockLock(lock);
    hostClosing = true;
    void *closing = host;
    host = nullptr;
    while (hostBusy > 0) {
        IOLockSleep(lock, &hostBusy, THREAD_UNINT);
    }
    IOLockUnlock(lock);
    if (closing) baldur_vthost_client_close(closing);
    if (!isInactive()) terminate();
    return kIOReturnSuccess;
}

void AppleVideoToolboxParavirtualizationUserClient::free() {
    if (host) { baldur_vthost_client_close(host); host = nullptr; }
    OSSafeReleaseNULL(sendMap);
    OSSafeReleaseNULL(send);
    OSSafeReleaseNULL(queueMap);
    OSSafeReleaseNULL(queue);
    if (lock) IOLockFree(lock);
    if (sendLock) IOLockFree(sendLock);
    super::free();
}

IOReturn AppleVideoToolboxParavirtualizationUserClient::buffers(uint64_t size, uint64_t *out) {
    if (size > MaxSendBytes) { baldur_vtpv_buffer_fail = 5; return kIOReturnNoMemory; }
    size = size < FirstSendBytes ? FirstSendBytes : (size + page_size - 1) & ~uint64_t(page_size - 1);
    if (size > MaxSendBytes + page_size) { baldur_vtpv_buffer_fail = 5; return kIOReturnNoMemory; }
    if (!queue) {
        IOSharedDataQueue *localQueue = IOSharedDataQueue::withCapacity(QueueBytes);
        if (!localQueue) { baldur_vtpv_buffer_fail = 1; return kIOReturnNoMemory; }
        IOMemoryDescriptor *memory = localQueue->getMemoryDescriptor();
        IOMemoryMap *localMap = memory ? memory->createMappingInTask(owner, 0, kIOMapAnywhere) : nullptr;
        OSSafeReleaseNULL(memory);
        if (!localMap) {
            baldur_vtpv_buffer_fail = 2;
            OSSafeReleaseNULL(localQueue);
            return kIOReturnNoMemory;
        }
        IOLockLock(sendLock);
        queue = localQueue;
        IOLockUnlock(sendLock);
        queueMap = localMap;
    }
    if (!send || size > capacity) {
        IOBufferMemoryDescriptor *buffer =
            IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, IOOptionBits(kIODirectionInOut) | IOOptionBits(kIOMemoryKernelUserShared),
                                                        size, page_size);
        IOMemoryMap *map = buffer ? buffer->createMappingInTask(owner, 0, kIOMapAnywhere) : nullptr;
        if (!map) {
            baldur_vtpv_buffer_fail = buffer ? 4 : 3;
            OSSafeReleaseNULL(buffer);
            return kIOReturnNoMemory;
        }
        OSSafeReleaseNULL(sendMap);
        OSSafeReleaseNULL(send);
        send = buffer;
        sendMap = map;
        capacity = size;
    }
    out[0] = capacity;
    out[1] = sendMap->getAddress();
    out[2] = queueMap->getAddress();
    return kIOReturnSuccess;
}

IOReturn AppleVideoToolboxParavirtualizationUserClient::message(uint64_t length, const uint64_t *surfaces, unsigned count,
                                                                uint64_t *status) {
    if (length < HeaderBytes || length > MaxSendBytes) {
        __atomic_fetch_add(&baldur_vtpv_refused, 1u, __ATOMIC_RELAXED);
        return kIOReturnBadArgument;
    }
    uint8_t *bytes = static_cast<uint8_t *>(IOMallocData(length));
    if (!bytes) return kIOReturnNoMemory;

    IOLockLock(lock);
    if (!send || length > capacity) {
        IOLockUnlock(lock);
        IOFreeData(bytes, length);
        __atomic_fetch_add(&baldur_vtpv_refused, 1u, __ATOMIC_RELAXED);
        return kIOReturnBadArgument;
    }
    memcpy(bytes, send->getBytesNoCopy(), length);
    vtwire::Header checked;
    if (!vtwire::header(bytes, uint32_t(length), checked) ||
        !baldurvideo::vtcontract::message(bytes, uint32_t(length))) {
        IOLockUnlock(lock);
        IOFreeData(bytes, length);
        return kIOReturnBadArgument;
    }
    bool owned = checked.type == vtwire::cc("decs") || checked.type == vtwire::cc("encs");
    for (unsigned i = 0; i < uuidCount; ++i) if (!memcmp(uuids[i], checked.uuid, 16)) owned = true;
    if (!owned) {
        IOLockUnlock(lock);
        IOFreeData(bytes, length);
        return kIOReturnNotPermitted;
    }
    uint32_t ids[MaxSurfaces] = {};
    unsigned surfaceCount = 0;
    for (unsigned i = 0; i < count && i < MaxSurfaces && surfaces[i]; ++i) {
        ids[surfaceCount++] = uint32_t(surfaces[i]);
    }
    void *activeHost = (!hostClosing && host) ? host : nullptr;
    if (activeHost) {
        ++hostBusy;
    }
    IOLockUnlock(lock);

    const uint32_t seq = __atomic_fetch_add(&baldur_vtpv_messages, 1u, __ATOMIC_RELAXED);
    baldur_vtpv_record &r = baldur_vtpv_log[seq % LogEntries];
    r.seq = seq;
    r.pid = uint32_t(ownerPid);
    r.length = uint32_t(length);
    r.type = big32(bytes + 8);
    r.flags = big32(bytes + 12);
    memcpy(r.uuid, bytes + 16, sizeof r.uuid);
    r.request = big64(bytes + 32);
    r.surface_count = surfaceCount;
    for (unsigned i = 0; i < surfaceCount; ++i) r.surfaces[i] = ids[i];
    memset(r.payload, 0, sizeof r.payload);
    memcpy(r.payload, bytes + HeaderBytes, length - HeaderBytes < sizeof r.payload ? length - HeaderBytes : sizeof r.payload);
    captureMessage(bytes, uint32_t(length), 0);

    const int rc = activeHost ? baldur_vthost_message(activeHost, bytes, uint32_t(length), ids, surfaceCount) : -1;
    IOFreeData(bytes, length);
    if (activeHost) {
        IOLockLock(lock);
        if (--hostBusy == 0 && hostClosing) {
            IOLockWakeup(lock, &hostBusy, false);
        }
        IOLockUnlock(lock);
    }
    *status = uint64_t(int64_t(rc));
    if (rc) __atomic_fetch_add(&baldur_vtpv_refused, 1u, __ATOMIC_RELAXED);
    return kIOReturnSuccess;
}

bool AppleVideoToolboxParavirtualizationUserClient::sendToGuest(void *transport, const uint8_t *bytes, uint32_t size) {
    auto *self = static_cast<AppleVideoToolboxParavirtualizationUserClient *>(transport);
    captureMessage(bytes, size, 1);
    IOLockLock(self->sendLock);
    const bool sent = self->queue && self->queue->enqueue(const_cast<uint8_t *>(bytes), size);
    IOLockUnlock(self->sendLock);
    if (sent) baldur_vtpv_sent = baldur_vtpv_sent + 1;
    else { baldur_vtpv_dropped = baldur_vtpv_dropped + 1; IOLog("BaldurVideoVT: transport DROP size %u\n", size); }
    return sent;
}

IOReturn AppleVideoToolboxParavirtualizationUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments *a,
                                                                       IOExternalMethodDispatch *, OSObject *, void *) {
    if (selector < 8) __atomic_fetch_add(&baldur_vtpv_selectors[selector], 1u, __ATOMIC_RELAXED);
    if (selector == 3) {
        if (a->scalarInputCount < 1 || a->scalarInputCount > 1 + MaxSurfaces || a->scalarOutputCount < 1) {
            return kIOReturnBadArgument;
        }
        const IOReturn result = message(a->scalarInput[0], a->scalarInput + 1, a->scalarInputCount - 1, a->scalarOutput);
        if (!result) a->scalarOutputCount = 1;
        return result;
    }
    IOReturn result = kIOReturnUnsupported;
    IOLockLock(lock);
    switch (selector) {
    case 0:
        if (a->scalarInputCount != 1 || a->scalarOutputCount < 3) { result = kIOReturnBadArgument; break; }
        result = buffers(a->scalarInput[0], a->scalarOutput);
        if (!result) a->scalarOutputCount = 3;
        break;
    case 1: case 2:
        if (a->structureInputSize != 16 || !a->structureInput) { result = kIOReturnBadArgument; break; }
        {
            unsigned found = uuidCount;
            for (unsigned i = 0; i < uuidCount; ++i) if (!memcmp(uuids[i], a->structureInput, 16)) { found = i; break; }
            if (selector == 1) {
                if (found == uuidCount) {
                    if (uuidCount == 32) { result = kIOReturnNoResources; break; }
                    memcpy(uuids[uuidCount++], a->structureInput, 16);
                    __atomic_fetch_add(&baldur_vtpv_uuids, 1u, __ATOMIC_RELAXED);
                }
            } else {
                if (found == uuidCount) { result = kIOReturnBadArgument; break; }
                memcpy(uuids[found], uuids[--uuidCount], 16);
            }
            result = kIOReturnSuccess;
        }
        break;
    case 4:
        result = kIOReturnSuccess;
        break;
    }
    IOLockUnlock(lock);
    return result;
}

IOReturn AppleVideoToolboxParavirtualizationUserClient::registerNotificationPort(mach_port_t port, UInt32 type, io_user_reference_t) {
    baldur_vtpv_notify_calls = baldur_vtpv_notify_calls + 1;
    baldur_vtpv_notify_type = type;
    if (type != 0) { baldur_vtpv_notify_result = kIOReturnBadArgument; return kIOReturnBadArgument; }
    IOLockLock(lock);
    IOReturn result = kIOReturnNotReady;
    if (!queue) {
        uint64_t out[3];
        result = buffers(FirstSendBytes, out);
    }
    if (queue) {
        queue->setNotificationPort(port);
        result = kIOReturnSuccess;
    }
    IOLockUnlock(lock);
    baldur_vtpv_notify_result = uint32_t(result);
    return result;
}

// Publishes the service on IOResources, once.
static int publish(void) {
    if (baldur_vtpv_stage != 1) return baldur_vtpv_stage == 2 ? 0 : -1;
    if (!baldur_vthost_available()) return -1;
    if (!capture) {
        capture = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task, IOOptionBits(kIODirectionInOut) |
                                                                   IOOptionBits(kIOMemoryPhysicallyContiguous),
                                                                   CaptureEntries * CaptureBytes, 0x0000fffffffff000ULL);
        if (capture) {
            bzero(capture->getBytesNoCopy(), CaptureEntries * CaptureBytes);
            baldur_vtpv_capture_pa = capture->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
        }
    }
    if (!captureLock) {
        captureLock = IOLockAlloc();
    }
    IOService *resources = IOService::getResourceService();
    AppleVideoToolboxParavirtualizationDriver *driver = OSTypeAlloc(AppleVideoToolboxParavirtualizationDriver);
    if (!driver || !resources || !driver->init() || !driver->attach(resources)) {
        OSSafeReleaseNULL(driver);
        return -1;
    }
    if (!driver->start(resources)) {
        driver->detach(resources);
        driver->release();
        return -1;
    }
    driver->release();
    baldur_vtpv_stage = 2;
    return 0;
}

static IOLock *publishLock;

static void deferredPublishThread(void *) {
    // Wait up to 90 s for async VPU bring-up (baldur_video_probe) to mark native video ready.
    for (unsigned i = 0; i < 360u; ++i) {
        if (baldur_vtpv_stage == 2) break;
        if (baldur_vthost_available()) {
            IOLockLock(publishLock);
            (void)publish();
            IOLockUnlock(publishLock);
            if (baldur_vtpv_stage == 2) break;
        }
        IOSleep(250);
    }
    IOExitThread();
}

static int baldur_vtpv_sysctl(struct sysctl_oid *oidp, void *, int, struct sysctl_req *req) {
    int value = int(baldur_vtpv_stage);
    const int error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    if (value != 1) return EINVAL;
    IOLockLock(publishLock);
    const int published = publish();
    IOLockUnlock(publishLock);
    return published ? EIO : 0;
}

static struct sysctl_oid baldur_vtpv_oid;

// Registers kern.baldur_video_vt and, with baldur-video-vt=1, publishes AppleVideoToolboxParavirtualizationDriver
// immediately if native VPU is ready or asynchronously once baldur_video_probe() completes bring-up.
// OSMetaClass static constructors are deferred and run cleanly inside Macos27Services.cpp's preModLoad/postModLoad.
int baldur_video_vt_attach(void) {
    if (baldur_vtpv_stage) return -1;
    baldur_vtpv_stage = 1;
    if (!(publishLock = IOLockAlloc())) return -1;
    baldur_vtpv_oid.oid_parent = &sysctl__kern_children;
    baldur_vtpv_oid.oid_number = OID_AUTO;
    baldur_vtpv_oid.oid_kind = int(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    baldur_vtpv_oid.oid_name = "baldur_video_vt";
    baldur_vtpv_oid.oid_handler = baldur_vtpv_sysctl;
    baldur_vtpv_oid.oid_fmt = "I";
    baldur_vtpv_oid.oid_descr = "VideoToolbox paravirtualization: 1 classes registered, 2 service published; write 1 to publish";
    baldur_vtpv_oid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&baldur_vtpv_oid);
    uint32_t enabled = 0;
    PE_parse_boot_argn("baldur-video-vt", &enabled, sizeof enabled);
    if (!enabled) return 0;
    IOLockLock(publishLock);
    const int rc = publish();
    IOLockUnlock(publishLock);
    if (rc != 0) {
        (void)IOCreateThread(deferredPublishThread, nullptr);
    }
    return 0;
}
