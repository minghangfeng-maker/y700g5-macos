// SPDX-License-Identifier: BSD-2-Clause-Patent
// AGXAccelerator: deferred IOAccelerator subclass bound dynamically to the live
// IOGraphicsFamily IOAccelerator OSMetaClass, advertising NativeAdrenoMetal and
// routing user-client opens (type 0x4147) to baldur_a840_new_client / AGXDeviceUserClient.
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <pexpert/pexpert.h>
#include <string.h>

#include "BaldurA840.h"

extern "C" void proc_selfname(char *, int);

static volatile uint32_t gBaldurA840PropReads = 0;

extern "C" uint32_t baldur_a840_prop_reads(void)
{
    return __atomic_load_n(&gBaldurA840PropReads, __ATOMIC_RELAXED);
}

class AGXAccelerator : public IOService {
    OSDeclareDefaultStructors(AGXAccelerator)
private:
    uint8_t accelPad[0x180];
public:
    bool start(IOService *provider) override;
    IOReturn newUserClient(task_t owningTask, void *securityID, UInt32 type,
                           OSDictionary *properties, IOUserClient **handler) override;
    OSObject *copyProperty(const OSSymbol *key) const override;
    OSObject *copyProperty(const OSString *key) const override;
    OSObject *copyProperty(const char *key) const override;
};

AGXAccelerator::MetaClass AGXAccelerator::gMetaClass;
const OSMetaClass * const AGXAccelerator::metaClass = &AGXAccelerator::gMetaClass;
const OSMetaClass * const AGXAccelerator::superClass = &IOService::gMetaClass;

AGXAccelerator::AGXAccelerator(const OSMetaClass *meta) : IOService(meta)
{
    memset(accelPad, 0, sizeof(accelPad));
}

AGXAccelerator::~AGXAccelerator() {}

const OSMetaClass *AGXAccelerator::getMetaClass() const
{
    return &gMetaClass;
}

AGXAccelerator::MetaClass::MetaClass()
    : OSMetaClass("AGXAccelerator", native_baldur_a840_accel_parent(), sizeof(AGXAccelerator)) {}

OSDefineBasicStructors(AGXAccelerator, IOService)
OSDefineOperatorMethods(AGXAccelerator)

extern "C" IOService *baldur_a840_accel_allocate(void)
{
    return OSTypeAlloc(AGXAccelerator);
}

extern "C" uint32_t baldur_a840_accel_instance_size(void)
{
    return (uint32_t)sizeof(AGXAccelerator);
}

bool AGXAccelerator::start(IOService *provider)
{
    if (!provider || !IOService::start(provider)) {
        return false;
    }
    setProperty("IOClass", "AGXAccelerator");
    setProperty("IOProviderClass", "NativeAdrenoGpu");
    setProperty("IOMatchCategory", "AGXAccelerator");
    setProperty("MetalPluginName", "NativeAdrenoMetal");
    setProperty("MetalPluginClassName", "NativeAdrenoMetalDevice");
    uint32_t coherentImports = 0u;
    (void)PE_parse_boot_argn("baldur-a840-coherent-imports", &coherentImports, sizeof(coherentImports));
    setProperty("NativeAdrenoCoherentImports", coherentImports ? 1ULL : 0ULL, 32);
    setProperty("NativeAdrenoImportClean", coherentImports ? 0ULL : 1ULL, 32);
    static char sandboxClients[1024] =
        "WindowServer,loginwindow,Dock,Finder,WallpaperAgent,WallpaperImageEx,WallpaperAerials,"
        "ControlCenter,MenuBarAgent,SystemUIServer,NotificationCenter,WindowManager,"
        "Spotlight,talagentd,iconservicesagent,CoreServicesUIAgent,SecurityAgent,avconferenced,"
        "MTLCompilerService,System Settings,StorageSettings,StorageSettingsI,GeneralSettings,"
        "Sharing,SharingPrefsExte,LocalAuthenticat,Battery,Sound,Displays,com.apple.WebKit,"
        "com.apple.WebKit.GPU,Safari,Preview,QuickLookUISer,VoiceMemos,QuickTime Player,"
        "TextEdit,Terminal";
    (void)PE_parse_boot_argn("baldur-a840-clients", sandboxClients, sizeof(sandboxClients));
    setProperty("NativeSandboxGrantProcess", sandboxClients);
    registerService();
    printf("BALDUR A840: registered AGXAccelerator on %s (MetalPluginName=NativeAdrenoMetal)\n",
           provider->getName());
    return true;
}

IOReturn AGXAccelerator::newUserClient(task_t owningTask, void *securityID, UInt32 type,
                                       OSDictionary *properties, IOUserClient **handler)
{
    const IOReturn status = baldur_a840_new_client(
        this, owningTask, securityID, type, properties, handler);
    static uint32_t logged = 0;
    if ((type & 0xffff0000u) != 0x41470000u &&
        __atomic_fetch_add(&logged, 1u, __ATOMIC_RELAXED) < 96u) {
        char name[24] = {};
        proc_selfname(name, sizeof(name));
        printf("BALDUR A840: %s open AGXAccelerator type=%#x -> %#x\n",
               name, (unsigned)type, (unsigned)status);
    }
    return status;
}

static void notePropertyRead(const char *key)
{
    if (!key || (strcmp(key, "MetalPluginName") != 0 && strcmp(key, "MetalPluginClassName") != 0)) {
        return;
    }
    __atomic_fetch_add(&gBaldurA840PropReads, 1u, __ATOMIC_RELAXED);
    static uint32_t logged = 0;
    if (__atomic_fetch_add(&logged, 1u, __ATOMIC_RELAXED) < 48u) {
        char name[24] = {};
        proc_selfname(name, sizeof(name));
        printf("BALDUR A840: %s reads %s\n", name, key);
    }
}

OSObject *AGXAccelerator::copyProperty(const OSSymbol *key) const
{
    if (!key) {
        return nullptr;
    }
    notePropertyRead(key->getCStringNoCopy());
    return IORegistryEntry::copyProperty(key);
}

OSObject *AGXAccelerator::copyProperty(const OSString *key) const
{
    if (!key) {
        return nullptr;
    }
    notePropertyRead(key->getCStringNoCopy());
    return IORegistryEntry::copyProperty(key);
}

OSObject *AGXAccelerator::copyProperty(const char *key) const
{
    if (!key) {
        return nullptr;
    }
    notePropertyRead(key);
    return IORegistryEntry::copyProperty(key);
}
