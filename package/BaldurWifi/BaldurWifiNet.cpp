// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * BALDUR (TB323FU / SM8850P) macOS 27.3 (26C5035r) native Wi-Fi en0 interface
 * backed by the official UniXNU/Ath12kWifi stack (include/nw_abi.h).
 *
 * Follows upstream wuji (Lenovo Y700 TB324ZC, macOS 27.3) ShengEthernet.cpp +
 * WifiNet.cpp + WifiScan{,Result,Policy}.h verbatim for the Apple80211 /
 * IOUserClient / KEV / BPF / ifnet contract, combined with TB323FU's runtime-
 * adopted IOEthernetController / IOEthernetInterface (zero IONetworkingFamily
 * link symbols) and WPA2-PSK/WPA3-SAE RSN auto-detection.
 */
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <arm/caches_internal.h>
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/copyio.h>
#include <libkern/libkern.h>
#include <mach/kmod.h>
#include <net/if.h>
#include <net/if_media.h>
#include <net/if_types.h>
#include <net/kpi_interface.h>
extern "C" {
#include <net/bpf.h>
}
#include <pexpert/pexpert.h>
#include <ptrauth.h>
#include <stdint.h>
#include <string.h>
#include <sys/errno.h>
#include <sys/kern_event.h>
#include <sys/kpi_mbuf.h>
#include <sys/proc.h>
#include <sys/sockio.h>
#include <sys/systm.h>

#include "BaldurWifi.h"
#include "BaldurWifiPbkdf2.h"
#include "BaldurWifiSlots.h"
#include "WifiScan.h"
#include "WifiScanPolicy.h"
#include "WifiScanResult.h"
#include "nw_abi.h"

static_assert(SHENG_WIFI_SCAN_FREQUENCIES == NW_WIFI_SCAN_FREQUENCIES_MAX,
              "scan frequencies limit matches Ath12kWifi ABI");

extern kmod_info_t g_kernel_kmod_info;
extern "C" void baldur_wifi_net_uc_meta_init(void) __asm__("__GLOBAL__sub_I_BaldurWifiNet.cpp");
extern "C" int baldur_kev_post_msg(struct kev_msg *) __asm__("_kev_post_msg");
extern "C" errno_t ifnet_set_link_quality(ifnet_t interface, int quality);

namespace {

constexpr uint16_t kMetaClassBaseDiversity = 0xcda1;
constexpr unsigned long kSiocSa80211 = 0x802869c8UL; /* _IOW('i', 200, struct apple80211req) */
constexpr unsigned long kSiocGa80211 = 0xc02869c9UL; /* _IOWR('i', 201, struct apple80211req) */

/* IOEthernetController slots (26C5035r net-ether-26C5035r.json). */
constexpr unsigned kSlotGetMetaClass     = 7;
constexpr unsigned kSlotStart            = 190;
constexpr unsigned kSlotStop             = 191;
constexpr unsigned kSlotNewUserClient    = 245;
constexpr unsigned kSlotOutputPacket     = 273;
constexpr unsigned kSlotGetFeatures      = 274;
constexpr unsigned kSlotGetMediumDict    = 279;
constexpr unsigned kSlotSetSelectedMed   = 309;
constexpr unsigned kSlotSetLinkStatus    = 310;
constexpr unsigned kSlotEnable           = 316;
constexpr unsigned kSlotDisable          = 317;
constexpr unsigned kSlotAttachInterface  = 318;
constexpr unsigned kSlotDetachInterface  = 319;
constexpr unsigned kSlotCreateInterface  = 320;
constexpr unsigned kSlotGetHwAddress     = 362;
constexpr unsigned kSlotSetMulticastMode = 364;
constexpr unsigned kSlotSetMulticastList = 365;
constexpr unsigned kSlotSetPromiscMode   = 366;

/* IOEthernetInterface slots (26C5035r net-ether-26C5035r.json). */
constexpr unsigned kIfaceSlotGetMetaClass  = 7;
constexpr unsigned kIfaceSlotNewUserClient = 245;
constexpr unsigned kIfaceSlotInit          = 273;
constexpr unsigned kIfaceSlotGetNamePrefix = 282;
constexpr unsigned kIfaceSlotGetUnitNumber = 289;
constexpr unsigned kIfaceSlotPerformCmd    = 306;
constexpr unsigned kIfaceSlotGetIfnet      = 307;
constexpr unsigned kIfaceSlotAttachDLL     = 314;

constexpr uint32_t kIONetworkFeatureNoBSDWait = 0x00000001u;
constexpr uint32_t kIONetworkLinkValid        = 0x00000001u;
constexpr uint32_t kIONetworkLinkActive       = 0x00000002u;
constexpr uint32_t kIOMediumIEEE80211Auto     = 0x00000080u; /* IFM_IEEE80211 | IFM_AUTO */
constexpr uint64_t kLinkBaud                  = 1000ULL * 1000ULL * 1000ULL;

/* Apple80211 wire request (identical to upstream wuji WifiNet.cpp). */
struct apple80211req {
    char req_if_name[16];
    int32_t req_type;
    int32_t req_val;
    uint32_t req_len;
    uint32_t req_kernel; /* nonzero when req_data is a kernel buffer (UC); ioctl clears it */
    user_addr_t req_data;
};
static_assert(sizeof(apple80211req) == 40 && __builtin_offsetof(apple80211req, req_data) == 32,
              "apple80211req layout");

enum {
    kSsid = 1, kAuthType = 2, kCipherKey = 3, kChannel = 4, kPowerSave = 5, kTxPower = 7,
    kRate = 8, kBssid = 9, kScanReq = 10, kScanResult = 11, kCardCaps = 12, kState = 13,
    kPhyMode = 14, kOpMode = 15, kRssi = 16, kNoise = 17, kPower = 19, kAssociate = 20,
    kAssociateResult = 21, kDisassociate = 22, kSupportedChannels = 27, kLocale = 28,
    kDeauth = 29, kDriverVersion = 43, kHardwareVersion = 44, kCountryCode = 51,
    kRadioInfo = 54, kMcs = 57, kScanReqMultiple = 86, kScanCacheClear = 90,
    kCurrentNetwork = 103, kLinkChangedData = 156, kChannelsInfo = 207,
    kHwSupportedChannels = 254, kAbortScan = 382, kVirtualIfState = 503,
    kDeviceTypeInDhcpAllow = 552, kProtocolCleanupComplete = 560, kConnectionId = 563,
};

enum : uint32_t {
    kEvPowerChanged    = 1,
    kEvSsidChanged     = 2,
    kEvBssidChanged    = 3,
    kEvLinkChanged     = 4,
    kEvAssocDone       = 9,
    kEvScanDone        = 10,
    kEvDriverAvailable = 55,
};

enum : int {
    kAssocPending = 0,
    kAssocOk      = 1,
    kAssocFailed  = 2,
    kAssocTimeout = 9,
    kAssocBadKey  = 21,
};

/* 26C5035r apple80211_join_status (548 bytes, exact wuji WifiNet.cpp layout). */
struct assoc_event27 {
    uint8_t attempts[10][52];
    uint32_t reserved[2], reason, result, has_result;
    uint8_t join_addr[6], join_pad[2];
};
static_assert(sizeof(assoc_event27) == 548 &&
              __builtin_offsetof(assoc_event27, result) == 0x214 &&
              __builtin_offsetof(assoc_event27, has_result) == 0x218 &&
              __builtin_offsetof(assoc_event27, join_addr) == 0x21c,
              "26C5035r assoc_event27");

/* macOS 27 DRIVER_AVAILABLE (248 bytes, exact wuji WifiNet.cpp: offset 0 stays 0). */
struct driver_available_event {
    uint32_t version, flags, available, unused0, reason, subreason;
    uint8_t unused1[0xf8 - 24];
};
static_assert(sizeof(driver_available_event) == 0xf8 &&
              __builtin_offsetof(driver_available_event, available) == 8,
              "driver_available_event");

using channel = sheng_wifi_channel;
struct channels_list { uint32_t version, count; channel list[401]; uint32_t unused; };
using scan_result = sheng_wifi_scan_result;

struct assoc_parameters {
    uint32_t ssid_length; uint8_t ssid[32]; uint8_t bssid[6], unused[2];
    uint32_t key_version, key_length, key_cipher; uint16_t key_flags, key_index; uint8_t key[64];
};
struct assoc_request {
    uint32_t version; uint16_t mode, auth_lower, auth_upper, unused;
    assoc_parameters network; uint8_t rest[0x250 - 0x88];
};
struct assoc_request27 {
    uint32_t version; uint16_t mode, unused; uint32_t auth_lower, auth_upper;
    assoc_parameters network; uint8_t rest[0x290 - 0x8c];
};
struct link_event {
    uint8_t down, unused0[3]; int32_t rssi; uint16_t snr, noise;
    uint8_t unused1[4]; uint8_t involuntary, unused2[3]; uint32_t reason, subreason;
    uint8_t unused3[4];
};
static_assert(sizeof(scan_result) == SHENG_WIFI_SCAN_RESULT_BYTES &&
              __builtin_offsetof(scan_result, ssid_length) == 0x60 &&
              __builtin_offsetof(scan_result, age_ms) == 0x84 &&
              __builtin_offsetof(scan_result, elements) == SHENG_WIFI_SCAN_ELEMENTS &&
              __builtin_offsetof(scan_result, timestamp) == SHENG_WIFI_SCAN_TIMESTAMP,
              "scan_result layout");
static_assert(sizeof(assoc_parameters) == 0x7c &&
              __builtin_offsetof(assoc_parameters, key) == 0x3c &&
              __builtin_offsetof(assoc_parameters, key_length) == 0x30 &&
              __builtin_offsetof(assoc_parameters, key_cipher) == 0x34,
              "assoc_parameters layout");
static_assert(sizeof(assoc_request) == 592 &&
              __builtin_offsetof(assoc_request, network) == 0x0c, "assoc_request");
static_assert(sizeof(assoc_request27) == 656 &&
              __builtin_offsetof(assoc_request27, network) == 0x10, "assoc_request27");
static_assert(sizeof(channels_list) == 4824, "channels_list");
static_assert(sizeof(link_event) == 32, "link_event");

/* 2.4 GHz (1..13) + 5 GHz (UNII-1, UNII-2A, UNII-2C, UNII-3): 38 channels (<= 64).
 * Keeps unscoped scans strictly off 6 GHz so every scan finishes in ~2-4 s. */
constexpr uint32_t kDualBandFreqs[] = {
    2412, 2417, 2422, 2427, 2432, 2437, 2442, 2447, 2452, 2457, 2462, 2467, 2472,
    5180, 5200, 5220, 5240,
    5260, 5280, 5300, 5320,
    5500, 5520, 5540, 5560, 5580, 5600, 5620, 5640, 5660, 5680, 5700, 5720,
    5745, 5765, 5785, 5805, 5825,
};
static_assert(sizeof(kDualBandFreqs) / sizeof(kDualBandFreqs[0]) <= SHENG_WIFI_SCAN_FREQUENCIES,
              "dual-band scan list fits Ath12kWifi frequency limit");

/* ---- Runtime-adopted IOEthernetController / IOEthernetInterface ---- */

struct BaldurWifiNetObj {
    uint8_t familyStorage[BALDUR_WIFI_INSTANCE_SIZE];
    IOService *iface;
    const void *medium;
    uint8_t mac[6];
    volatile uint8_t enabled;
    volatile uint8_t linkUp;
    uint64_t linkSpeedBps;
    char ifName[16];
};
static_assert(offsetof(BaldurWifiNetObj, iface) == BALDUR_WIFI_INSTANCE_SIZE,
              "Family storage must match 26C5035r IOEthernetController instance size");

struct BaldurWifiIfaceObj {
    uint8_t familyStorage[BALDUR_WIFI_IFACE_INSTANCE_SIZE];
};
static_assert(sizeof(BaldurWifiIfaceObj) == BALDUR_WIFI_IFACE_INSTANCE_SIZE,
              "Interface storage must match 26C5035r IOEthernetInterface instance size");

class AdoptedMetaClass final : public OSMetaClass {
public:
    static void *operator new(size_t, void *p) noexcept { return p; }
    AdoptedMetaClass(const char *name, const OSMetaClass *superClass, unsigned int size)
        : OSMetaClass(name, superClass, size) {}
    OSObject *alloc() const override { return nullptr; }
};

alignas(AdoptedMetaClass) unsigned char gNetMetaStorage[sizeof(AdoptedMetaClass)];
alignas(AdoptedMetaClass) unsigned char gIfaceMetaStorage[sizeof(AdoptedMetaClass)];
const OSMetaClass *gNetMeta = nullptr;
const OSMetaClass *gIfaceMeta = nullptr;
uintptr_t gFamilySlide = 0;
const volatile uint64_t *gLiveFamilyVtable = nullptr;
const volatile uint64_t *gLiveIfaceVtable = nullptr;
uint64_t gAdoptedVtable[BALDUR_WIFI_SLOT_COUNT];
uint64_t gAdoptedIfaceVtable[BALDUR_WIFI_IFACE_SLOT_COUNT];
BaldurWifiNetObj *volatile gCtrl = nullptr;
uint32_t gNetStartCalled = 0;

/* ---- Ath12kWifi + Apple80211 state (following wuji WifiNet.cpp) ---- */

ifnet_t gIf = nullptr;
volatile uint32_t gRadioReady = 0;
volatile uint32_t gNetQuiescing = 0;
uint64_t gRadioReadyMs = 0;
volatile bool gAnnounceDriver = false;
bool gPower = true;
bool gLinkSuppressed = false;
bool gKeyed = false;
bool gAssocModern = false;
bool gJoinPending = false;
int gAssocResult = kAssocPending;
uint32_t gConnectionId = 0;
uint32_t gLastCleanedConnectionId = 0;
uint32_t gVirtualIfState[5] = {};
volatile uint32_t gPowerSaveMode = 0;
uint64_t gLastPsScanMs = 0;
unsigned gScanCursor = 0;
unsigned gScanning = 0; /* 0 idle, 1 radio, 2 cached */
unsigned gResultsShown = 0;
sheng_wifi_air gAir = {};
uint64_t gLinkUpMs = 0;
thread_call_t gCachedScan = nullptr;
link_event gLastLinkEvent = {};
uint32_t gLogged[256 / 32] = {};

/* RX batching + spare pool (exact wuji WifiNet.cpp). */
mbuf_t gRxHead = nullptr, gRxTail = nullptr;
mbuf_t gRxSpare = nullptr, gRxSpareParked = nullptr;
uint32_t gRxPendingPackets = 0, gRxPendingBytes = 0;
uint32_t gRxFrames = 0, gRxErrors = 0, gRxNoBuffer = 0;
uint32_t gTxFrames = 0, gTxRefused = 0;

uint64_t continuousMs(void)
{
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_continuous_time(), &ns);
    return ns / 1000000ull;
}

template <typename Fn>
Fn familySlot(unsigned slot)
{
    const volatile uint64_t *entryPtr = &gLiveFamilyVtable[slot];
    uintptr_t signedEntry = (uintptr_t)entryPtr[0];
    uint16_t div = baldur_wifi_slot_diversity[slot];
    void *resigned = ptrauth_auth_and_resign(
        (void *)signedEntry,
        ptrauth_key_function_pointer,
        ptrauth_blend_discriminator((void *)(uintptr_t)entryPtr, div),
        ptrauth_key_function_pointer,
        0);
    return reinterpret_cast<Fn>(resigned);
}

template <typename Fn>
Fn ifaceSlot(unsigned slot)
{
    const volatile uint64_t *entryPtr = &gLiveIfaceVtable[slot];
    uintptr_t signedEntry = (uintptr_t)entryPtr[0];
    uint16_t div = baldur_wifi_iface_slot_diversity[slot];
    void *resigned = ptrauth_auth_and_resign(
        (void *)signedEntry,
        ptrauth_key_function_pointer,
        ptrauth_blend_discriminator((void *)(uintptr_t)entryPtr, div),
        ptrauth_key_function_pointer,
        0);
    return reinterpret_cast<Fn>(resigned);
}

template <typename Fn>
Fn familyFunc(uintptr_t unslidVa)
{
    return reinterpret_cast<Fn>(
        ptrauth_sign_unauthenticated((void *)(unslidVa + gFamilySlide), ptrauth_key_function_pointer, 0));
}

void installOverride(unsigned slot, void *fn)
{
    uint16_t div = baldur_wifi_slot_diversity[slot];
    void *raw = ptrauth_strip(fn, ptrauth_key_function_pointer);
    void *signedPtr = ptrauth_sign_unauthenticated(
        raw,
        ptrauth_key_function_pointer,
        ptrauth_blend_discriminator((void *)&gAdoptedVtable[slot], div));
    gAdoptedVtable[slot] = (uint64_t)(uintptr_t)signedPtr;
}

void installIfaceOverride(unsigned slot, void *fn)
{
    uint16_t div = baldur_wifi_iface_slot_diversity[slot];
    void *raw = ptrauth_strip(fn, ptrauth_key_function_pointer);
    void *signedPtr = ptrauth_sign_unauthenticated(
        raw,
        ptrauth_key_function_pointer,
        ptrauth_blend_discriminator((void *)&gAdoptedIfaceVtable[slot], div));
    gAdoptedIfaceVtable[slot] = (uint64_t)(uintptr_t)signedPtr;
}

ifnet_t currentIfnet(void)
{
    if (gIf) return gIf;
    BaldurWifiNetObj *ctrl = gCtrl;
    if (ctrl && ctrl->iface && gLiveIfaceVtable) {
        typedef ifnet_t (*GetIfnetFn)(const void *);
        ifnet_t ifp = ifaceSlot<GetIfnetFn>(kIfaceSlotGetIfnet)(ctrl->iface);
        if (ifp) gIf = ifp;
    }
    return gIf;
}

void eraseMem(void *p, size_t n)
{
    volatile uint8_t *v = static_cast<volatile uint8_t *>(p);
    while (n--) *v++ = 0;
}

/* ---- BSD KEV events (exact wuji WifiNet.cpp) ---- */

void postEvent(uint32_t code, const void *payload, size_t length)
{
    char name[16] = "en0";
    BaldurWifiNetObj *ctrl = gCtrl;
    if (ctrl && ctrl->ifName[0]) strlcpy(name, ctrl->ifName, sizeof(name));
    struct kev_msg msg = {};
    msg.vendor_code = KEV_VENDOR_APPLE;
    msg.kev_class = 6; /* KEV_IEEE80211_CLASS */
    msg.kev_subclass = 1;
    msg.event_code = code;
    msg.dv[0].data_length = sizeof(name);
    msg.dv[0].data_ptr = name;
    msg.dv[1].data_length = static_cast<uint32_t>(length);
    msg.dv[1].data_ptr = const_cast<void *>(payload);
    const int err = baldur_kev_post_msg(&msg);
    if (code != kEvScanDone || err) {
        printf("[BALDUR-WIFI] event %u bytes %u -> %d\n", code, static_cast<unsigned>(length), err);
    }
}

void postDriverAvailable(void)
{
    driver_available_event ev = {};
    ev.available = 1u; /* offset 0 (version) stays 0 per macOS 27.3 layout */
    postEvent(kEvDriverAvailable, &ev, sizeof(ev));
    postEvent(kEvPowerChanged, nullptr, 0);
}

void syncControllerLink(BaldurWifiNetObj *obj)
{
    if (!obj || !gLiveFamilyVtable) return;
    typedef bool (*SetLinkFn)(void *, uint32_t, const void *, uint64_t, void *);
    SetLinkFn setLink = familySlot<SetLinkFn>(kSlotSetLinkStatus);
    bool up;
    do {
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        const bool radioAttached = (__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE) != 0u);
        up = (obj->enabled != 0u) && (!radioAttached || obj->linkUp != 0u);
        if (up) {
            const uint64_t bps = obj->linkSpeedBps ? obj->linkSpeedBps : kLinkBaud;
            setLink(obj, kIONetworkLinkValid | kIONetworkLinkActive, obj->medium, bps, nullptr);
        } else {
            setLink(obj, kIONetworkLinkValid, nullptr, 0ULL, nullptr);
        }
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
    } while (up != ((obj->enabled != 0u) &&
                    (!(__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE) != 0u) || obj->linkUp != 0u)));
}

void postLink(bool up, int rssi = 0)
{
    gLinkUpMs = up ? continuousMs() : 0ull;
    BaldurWifiNetObj *ctrl = gCtrl;
    if (ctrl) {
        ctrl->linkUp = up ? 1u : 0u;
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        if (ctrl->enabled) syncControllerLink(ctrl);
    }
    ifnet_t ifp = currentIfnet();
    if (ifp) {
        const int lqm = !up ? -2 : (!rssi || rssi >= -75) ? 100 : (rssi >= -82 ? 50 : 20);
        (void)ifnet_set_link_quality(ifp, lqm);
    }
}

void postLinkDown(bool involuntary, int reason)
{
    postLink(false);
    link_event ev = {};
    ev.down = 1u;
    ev.involuntary = involuntary ? 1u : 0u;
    ev.reason = static_cast<uint32_t>(reason);
    gLastLinkEvent = ev;
    postEvent(kEvLinkChanged, &ev, sizeof(ev));
    postEvent(kEvSsidChanged, nullptr, 0);
    postEvent(kEvBssidChanged, nullptr, 0);
}

void postAssociationResult(void)
{
    if (gAssocModern) {
        assoc_event27 ev = {};
        ev.result = static_cast<uint32_t>(gAssocResult);
        ev.has_result = 1u;
        if (__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE)) {
            nw_wifi_status current = {};
            nw_wifi_status_get(&current);
            memcpy(ev.attempts[0], current.bssid, 6);
            memcpy(ev.join_addr, current.bssid, 6);
        }
        postEvent(kEvAssocDone, &ev, sizeof(ev));
    } else {
        postEvent(kEvAssocDone, nullptr, 0);
    }
}

void disconnectUser(void)
{
    const bool pending = __atomic_exchange_n(&gJoinPending, false, __ATOMIC_ACQ_REL);
    gLinkSuppressed = true;
    gAssocResult = kAssocFailed;
    if (__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE)) {
        nw_wifi_disconnect();
        baldur_wifi_runtime_wake();
    }
    printf("[BALDUR-WIFI] explicit link down\n");
    postLinkDown(false, 0);
    if (pending) postAssociationResult();
}

int waitTeardown(void)
{
    if (!__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE)) return 0;
    baldur_wifi_runtime_wake();
    for (unsigned waited = 0; waited < 2000u; waited += 10u) {
        nw_wifi_status current = {};
        nw_wifi_status_get(&current);
        if (current.state < NW_STA_AUTH && !nw_wifi_teardown_pending()) {
            gLinkSuppressed = false;
            return 0;
        }
        IOSleep(10);
    }
    printf("[BALDUR-WIFI] disconnect did not drain within 2000 ms\n");
    return ETIMEDOUT;
}

int drainDisconnect(void)
{
    disconnectUser();
    return waitTeardown();
}

void visibleStatus(nw_wifi_status &st)
{
    memset(&st, 0, sizeof(st));
    if (!__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE)) return;
    nw_wifi_status_get(&st);
    if (gPower && gLinkSuppressed && st.state < NW_STA_AUTH && !nw_wifi_teardown_pending()) {
        gLinkSuppressed = false;
    }
    if (!gPower || gLinkSuppressed) {
        st.state = NW_STA_IDLE;
        st.ssid_len = 0;
        memset(st.ssid, 0, sizeof(st.ssid));
        memset(st.bssid, 0, sizeof(st.bssid));
        st.freq_mhz = 0;
        st.signal_dbm = 0;
    }
}

/* ---- Async cached scan completion (exact wuji WifiNet.cpp:277-297) ---- */

void cachedScanDone(thread_call_param_t, thread_call_param_t)
{
    unsigned owner = 2u;
    if (!__atomic_compare_exchange_n(&gScanning, &owner, 0u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return;
    }
    if (__atomic_load_n(&gNetQuiescing, __ATOMIC_ACQUIRE) ||
        !__atomic_load_n(&gPower, __ATOMIC_ACQUIRE) ||
        !__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE) ||
        !gCtrl) {
        return;
    }
    static unsigned completed = 0;
    if (++completed <= 16u || completed % 64u == 0u) {
        printf("[BALDUR-WIFI] cached scan done #%u (bss=%d)\n", completed, nw_wifi_bss_count());
    }
    postEvent(kEvScanDone, nullptr, 0);
}

int completeFromCache(uint32_t delayMs)
{
    if (__atomic_load_n(&gNetQuiescing, __ATOMIC_ACQUIRE)) return ESHUTDOWN;
    thread_call_t call = __atomic_load_n(&gCachedScan, __ATOMIC_ACQUIRE);
    if (!call) {
        thread_call_t candidate = thread_call_allocate(cachedScanDone, nullptr);
        if (!candidate) return ENOMEM;
        if (__atomic_compare_exchange_n(&gCachedScan, &call, candidate, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            call = candidate;
        } else {
            thread_call_free(candidate);
        }
    }
    if (__atomic_load_n(&gNetQuiescing, __ATOMIC_ACQUIRE)) return ESHUTDOWN;
    gScanCursor = 0;
    gResultsShown = 24;
    unsigned idle = 0u;
    if (__atomic_compare_exchange_n(&gScanning, &idle, 2u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        uint64_t at = 0;
        clock_interval_to_deadline(delayMs, kMillisecondScale, &at);
        thread_call_enter_delayed(call, at);
    }
    return 0;
}

/* ---- Ath12kWifi callbacks (exact wuji WifiNet.cpp) ---- */

void onScanDone(void)
{
    __atomic_store_n(&gScanning, 0u, __ATOMIC_RELEASE);
    gScanCursor = 0;
    printf("[BALDUR-WIFI] scan done: bss=%d\n", nw_wifi_bss_count());
    postEvent(kEvScanDone, nullptr, 0);
}

void onConnectDone(int result)
{
    if (!gPower || gLinkSuppressed) {
        printf("[BALDUR-WIFI] ignore join completion after disconnect: %d\n", result);
        return;
    }
    nw_wifi_status snapshot = {};
    nw_wifi_status_get(&snapshot);
    if (result == NW_RES_OK && snapshot.state != NW_STA_UP) {
        printf("[BALDUR-WIFI] ignore auth completion without active link\n");
        return;
    }
    gAssocResult = (result == NW_RES_OK)      ? kAssocOk :
                   (result == NW_RES_BAD_KEY) ? kAssocBadKey :
                   (result == NW_RES_TIMEOUT) ? kAssocTimeout : kAssocFailed;
    const bool pending = __atomic_exchange_n(&gJoinPending, false, __ATOMIC_ACQ_REL);
    printf("[BALDUR-WIFI] join finished: nw_res=%d -> a80211=%d freq=%u rssi=%d\n",
           result, gAssocResult, snapshot.freq_mhz, static_cast<int>(snapshot.signal_dbm));
    if (result == NW_RES_OK && ++gConnectionId == 0u) gConnectionId = 1u;
    postLink(result == NW_RES_OK, snapshot.signal_dbm);
    if (pending) postAssociationResult();
    if (result == NW_RES_OK) {
        postEvent(kEvSsidChanged, nullptr, 0);
        postEvent(kEvBssidChanged, nullptr, 0);
        nw_wifi_status st = {};
        nw_wifi_status_get(&st);
        link_event ev = {};
        ev.rssi = st.signal_dbm;
        ev.noise = static_cast<uint16_t>(-95);
        ev.snr = st.signal_dbm > -95 ? static_cast<uint16_t>(st.signal_dbm + 95) : 0u;
        gLastLinkEvent = ev;
        postEvent(kEvLinkChanged, &ev, sizeof(ev));
    }
}

void onLinkLost(int reason)
{
    printf("[BALDUR-WIFI] link lost: reason=%d\n", reason);
    gAssocResult = kAssocFailed;
    postLinkDown(true, reason);
}

void onLinkUpdate(const nw_wifi_status *st)
{
    if (!gPower || gLinkSuppressed || !st || st->state != NW_STA_UP) return;
    BaldurWifiNetObj *ctrl = gCtrl;
    if (ctrl && st->tx_rate_100kbps) {
        const uint64_t bps = static_cast<uint64_t>(st->tx_rate_100kbps) * 100000ULL;
        const uint64_t clamped = bps > kLinkBaud ? bps : kLinkBaud;
        if (clamped != ctrl->linkSpeedBps) {
            ctrl->linkSpeedBps = clamped;
            if (ctrl->enabled && ctrl->linkUp) syncControllerLink(ctrl);
        }
    }
    if (st->signal_dbm >= 0) return;
    link_event ev = {};
    ev.rssi = st->signal_dbm;
    ev.noise = static_cast<uint16_t>(-95);
    ev.snr = st->signal_dbm > -95 ? static_cast<uint16_t>(st->signal_dbm + 95) : 0u;
    gLastLinkEvent = ev;
    postEvent(kEvLinkChanged, &ev, sizeof(ev));
}

/* ---- RX data path (exact wuji WifiNet.cpp with bpf_tap_in + ifnet_input) ---- */

void freeRxList(mbuf_t list)
{
    while (list) {
        mbuf_t packet = list;
        list = mbuf_nextpkt(packet);
        mbuf_setnextpkt(packet, nullptr);
        mbuf_freem(packet);
    }
}

void flushRx(void)
{
    ifnet_t ifp = currentIfnet();
    if (gRxHead && ifp) {
        mbuf_t packets = gRxHead;
        const uint32_t count = gRxPendingPackets;
        const uint32_t bytes = gRxPendingBytes;
        gRxHead = gRxTail = nullptr;
        gRxPendingPackets = gRxPendingBytes = 0;
        const errno_t err = ifnet_input(ifp, packets, nullptr);
        if (err) {
            gRxErrors += count;
        } else {
            ifnet_stat_increment_in(ifp, count, bytes, 0);
            __atomic_fetch_add(&gRxFrames, count, __ATOMIC_RELAXED);
        }
    } else if (gRxHead) {
        freeRxList(gRxHead);
        gRxHead = gRxTail = nullptr;
        gRxPendingPackets = gRxPendingBytes = 0;
    }
    if (gRxSpare) {
        freeRxList(__atomic_exchange_n(&gRxSpareParked, gRxSpare, __ATOMIC_ACQ_REL));
        gRxSpare = nullptr;
    }
}

mbuf_t allocateRx(size_t length)
{
    if (length <= 2048u) {
        if (!gRxSpare) {
            gRxSpare = __atomic_exchange_n(&gRxSpareParked, static_cast<mbuf_t>(nullptr), __ATOMIC_ACQ_REL);
        }
        if (!gRxSpare) {
            unsigned chunks = 1u;
            (void)mbuf_allocpacket_list(64u, MBUF_DONTWAIT, 2048u, &chunks, &gRxSpare);
        }
        if (gRxSpare) {
            mbuf_t packet = gRxSpare;
            gRxSpare = mbuf_nextpkt(packet);
            mbuf_setnextpkt(packet, nullptr);
            return packet;
        }
    }
    mbuf_t packet = nullptr;
    if (mbuf_allocpacket(MBUF_DONTWAIT, length, nullptr, &packet)) return nullptr;
    return packet;
}

void onRxPacketEx(void *context, size_t length, nw_packet_reader reader, uint32_t)
{
    ifnet_t ifp = currentIfnet();
    if (!ifp || length < 14u) return;
    enum : size_t { Align = 2u };
    mbuf_t m = allocateRx(length + Align);
    if (!m && gRxHead) {
        flushRx();
        m = allocateRx(length + Align);
    }
    if (!m) {
        gRxNoBuffer++;
        return;
    }
    size_t done = 0;
    bool first = true;
    for (mbuf_t n = m; n; n = mbuf_next(n)) {
        size_t room = mbuf_maxlen(n) - mbuf_leadingspace(n);
        if (first) {
            if (room < Align + 14u) break;
            mbuf_setdata(n, static_cast<uint8_t *>(mbuf_datastart(n)) + mbuf_leadingspace(n) + Align, 0);
            room -= Align;
        }
        const size_t take = (length - done < room) ? (length - done) : room;
        if (reader(context, done, mbuf_data(n), take)) {
            done = 0;
            break;
        }
        mbuf_setlen(n, take);
        done += take;
        first = false;
    }
    if (done != length) {
        gRxNoBuffer++;
        mbuf_freem(m);
        return;
    }
    mbuf_pkthdr_setlen(m, length);
    mbuf_pkthdr_setrcvif(m, ifp);
    /* Deliver inbound Ethernet frames to /dev/bpf BEFORE stripping 14B header so
     * macOS IPConfiguration arp_client_detect() receives router ARP replies immediately. */
    bpf_tap_in(ifp, DLT_EN10MB, m, nullptr, 0);
    mbuf_pkthdr_setheader(m, mbuf_data(m));
    mbuf_adj(m, 14);
    mbuf_setnextpkt(m, nullptr);
    if (gRxTail) mbuf_setnextpkt(gRxTail, m);
    else gRxHead = m;
    gRxTail = m;
    gRxPendingPackets++;
    gRxPendingBytes += static_cast<uint32_t>(length);
    if (gRxPendingPackets >= 128u) flushRx();
}

void onRxPacket(void *context, size_t length, nw_packet_reader reader)
{
    onRxPacketEx(context, length, reader, 0u);
}

int flatPacketReader(void *context, size_t offset, void *destination, size_t length)
{
    memcpy(destination, static_cast<const uint8_t *>(context) + offset, length);
    return 0;
}

void onRxFlat(const uint8_t *eth, size_t length)
{
    onRxPacketEx(const_cast<uint8_t *>(eth), length, flatPacketReader, 0u);
}

const struct nw_wifi_events gNwEvents = {
    onScanDone,
    onConnectDone,
    onLinkLost,
    onRxFlat,
    flushRx,
    onRxPacket,
    onLinkUpdate,
    onRxPacketEx,
};

/* ---- Apple80211 helpers (exact wuji WifiNet.cpp) ---- */

bool isRadarMhz(uint32_t mhz)
{
    return (mhz >= 5260u && mhz <= 5320u) || (mhz >= 5500u && mhz <= 5720u);
}

void fillChannel(channel &c, uint32_t mhz)
{
    c.version = 1u;
    if (mhz >= 4900u) {
        c.channel = (mhz - 5000u) / 5u;
        c.flags = 0x2u | 0x10u;
    } else {
        c.channel = (mhz == 2484u) ? 14u : (mhz - 2407u) / 5u;
        c.flags = 0x2u | 0x8u;
    }
}

void fillResult(scan_result &r, const nw_bss_info &b, uint32_t requestBytes)
{
    memset(&r, 0, sizeof(r));
    r.version = 1u;
    fillChannel(r.ch, b.freq_mhz ? b.freq_mhz : 2412u);
    r.noise_known = 1u;
    r.noise = -95;
    r.rssi = static_cast<int16_t>(b.signal_dbm);
    r.snr = static_cast<int16_t>(b.signal_dbm + 95);
    r.beacon_interval = b.beacon_int;
    r.capability = b.caps;
    memcpy(r.bssid, b.bssid, 6);
    r.ssid_length = static_cast<uint8_t>(b.ssid_len <= 32u ? b.ssid_len : 32u);
    memcpy(r.ssid, b.ssid, r.ssid_length);
    uint64_t nowNs = 0;
    absolutetime_to_nanoseconds(mach_continuous_time(), &nowNs);
    const size_t ieLen = b.ie_len <= sizeof(b.ie) ? b.ie_len : sizeof(b.ie);
    sheng_wifi_scan_result_stamp(&r, b.ie, ieLen, b.age_ms, nowNs, requestBytes);
    r.rate_count = 0;
}

int copyOut(const apple80211req &rq, const void *src, size_t size)
{
    if (rq.req_len == 0 || !rq.req_data) return EINVAL;
    const size_t n = rq.req_len < size ? rq.req_len : size;
    if (rq.req_kernel) {
        memcpy(reinterpret_cast<void *>(rq.req_data), src, n);
        return 0;
    }
    return copyout(src, rq.req_data, n);
}

int answerValue(apple80211req &rq, uint32_t value)
{
    if (rq.req_len == 0 || !rq.req_data) {
        rq.req_val = static_cast<int32_t>(value);
        return 0;
    }
    const uint32_t w[2] = {1u, value};
    return copyOut(rq, w, sizeof(w));
}

int answerBytes(apple80211req &rq, const void *src, uint32_t size)
{
    if (!rq.req_data) return EINVAL;
    const uint32_t n = rq.req_len < size ? rq.req_len : size;
    rq.req_len = size;
    if (rq.req_kernel) {
        memcpy(reinterpret_cast<void *>(rq.req_data), src, n);
        return 0;
    }
    return copyout(src, rq.req_data, n);
}

int copyIn(const apple80211req &rq, void *dst, size_t size)
{
    if (!rq.req_data) return EINVAL;
    memset(dst, 0, size);
    const size_t n = rq.req_len < size ? rq.req_len : size;
    if (rq.req_kernel) {
        memcpy(dst, reinterpret_cast<const void *>(rq.req_data), n);
        return 0;
    }
    return copyin(rq.req_data, dst, n);
}

int copyAssociation(const apple80211req &rq, assoc_parameters &out)
{
    if (rq.req_len != sizeof(assoc_request) && rq.req_len != sizeof(assoc_request27)) {
        printf("[BALDUR-WIFI] unsupported association layout: %u bytes\n", rq.req_len);
        return EINVAL;
    }
    union {
        assoc_request legacy;
        assoc_request27 current;
    } wire = {};
    int err = copyIn(rq, &wire, sizeof(wire));
    if (!err) {
        if (rq.req_len == sizeof(assoc_request27)) {
            if (wire.current.version != 1u) err = EINVAL;
            else {
                out = wire.current.network;
                printf("[BALDUR-WIFI] join27 auth lower=%#x upper=%#x\n",
                       wire.current.auth_lower, wire.current.auth_upper);
            }
        } else {
            if (wire.legacy.version != 1u) err = EINVAL;
            else {
                out = wire.legacy.network;
                printf("[BALDUR-WIFI] join auth lower=%#x upper=%#x\n",
                       wire.legacy.auth_lower, wire.legacy.auth_upper);
            }
        }
    }
    eraseMem(&wire, sizeof(wire));
    return err;
}

bool bssWantsRawPassphrase(const uint8_t *ssid, uint8_t ssidLen, const uint8_t *bssid, bool hasBssid)
{
    const int count = nw_wifi_bss_count();
    bool matched = false;
    auto hasSaeAkm = [](const uint8_t *ie, size_t ieLen) -> bool {
        size_t pos = 0;
        while (pos + 2u <= ieLen) {
            const uint8_t id = ie[pos];
            const size_t elen = ie[pos + 1u];
            if (pos + 2u + elen > ieLen) break;
            if (id == 48u && elen >= 8u) {
                const uint8_t *p = ie + pos + 2u;
                const uint16_t pc = static_cast<uint16_t>(p[6] | (p[7] << 8));
                size_t off = 8u + static_cast<size_t>(pc) * 4u;
                if (off + 2u <= elen) {
                    const uint16_t ac = static_cast<uint16_t>(p[off] | (p[off + 1u] << 8));
                    off += 2u;
                    for (uint16_t k = 0; k < ac && off + 4u <= elen; ++k, off += 4u) {
                        if (p[off] == 0x00 && p[off + 1u] == 0x0f && p[off + 2u] == 0xac &&
                            (p[off + 3u] == 8u || p[off + 3u] == 9u || p[off + 3u] == 24u)) {
                            return true;
                        }
                    }
                }
            }
            pos += 2u + elen;
        }
        return false;
    };
    for (int pass = 0; pass < 2 && !matched; ++pass) {
        if (pass == 0 && !hasBssid) continue;
        const bool byBssid = (pass == 0);
        for (int i = 0; i < count; ++i) {
            nw_bss_info b = {};
            if (nw_wifi_bss_get(i, &b) != 0) continue;
            const bool hit = byBssid
                ? (memcmp(b.bssid, bssid, 6) == 0)
                : (b.ssid_len == ssidLen && memcmp(b.ssid, ssid, ssidLen) == 0);
            if (!hit) continue;
            matched = true;
            const size_t ieLen = b.ie_len <= sizeof(b.ie) ? b.ie_len : sizeof(b.ie);
            if (hasSaeAkm(b.ie, ieLen)) return true;
        }
    }
    return !matched;
}

void detectCountry(char cc[3])
{
    cc[0] = 'C'; cc[1] = 'N'; cc[2] = '\0';
    int best = -200;
    nw_bss_info b = {};
    for (int i = 0, n = nw_wifi_bss_count(); i < n; ++i) {
        if (nw_wifi_bss_get(i, &b) || b.signal_dbm <= best) continue;
        const size_t ieLen = b.ie_len <= sizeof(b.ie) ? b.ie_len : sizeof(b.ie);
        for (size_t o = 0; o + 2u <= ieLen && o + 2u + b.ie[o + 1u] <= ieLen; o += 2u + b.ie[o + 1u]) {
            if (b.ie[o] == 7u && b.ie[o + 1u] >= 2u &&
                b.ie[o + 2u] >= 'A' && b.ie[o + 2u] <= 'Z' &&
                b.ie[o + 3u] >= 'A' && b.ie[o + 3u] <= 'Z') {
                cc[0] = static_cast<char>(b.ie[o + 2u]);
                cc[1] = static_cast<char>(b.ie[o + 3u]);
                best = b.signal_dbm;
                break;
            }
        }
    }
}

uint32_t effectivePowerSave(void)
{
    return __atomic_load_n(&gPowerSaveMode, __ATOMIC_ACQUIRE);
}

int mapState(unsigned s)
{
    switch (s) {
        case NW_STA_SCANNING: return 1;
        case NW_STA_AUTH:     return 2;
        case NW_STA_ASSOC:
        case NW_STA_KEYS:     return 3;
        case NW_STA_UP:       return 4;
        default:              return 0;
    }
}

/* ---- Apple80211 request dispatcher (exact wuji WifiNet.cpp) ---- */

int apple80211(bool set, apple80211req &rq)
{
    if (__atomic_exchange_n(&gAnnounceDriver, false, __ATOMIC_ACQ_REL)) {
        postDriverAvailable();
    }
    nw_wifi_status st = {};
    visibleStatus(st);
    const int type = rq.req_type;

    union Out {
        uint8_t raw[5120];
        channels_list chans;
        scan_result res;
    };
    Out *outp = static_cast<Out *>(IOMallocZeroData(sizeof(Out)));
    if (!outp) return ENOMEM;
    struct Free { Out *p; ~Free() { IOFreeData(p, sizeof(Out)); } } freeOut{outp};
    Out &out = *outp;
    uint32_t *w = reinterpret_cast<uint32_t *>(out.raw);

    if (set) {
        switch (type) {
        case kPower: {
            uint32_t in[6] = {};
            if (copyIn(rq, in, sizeof(in))) return EFAULT;
            const bool next = in[2] != 0u;
            static bool gSawPowerOn = false;
            const uint64_t nowMs = continuousMs();
            const uint64_t readyMs = __atomic_load_n(&gRadioReadyMs, __ATOMIC_ACQUIRE);
            if (next) gSawPowerOn = true;
            if (!next && !gSawPowerOn && readyMs != 0ull && nowMs < readyMs + 20000ull) {
                __atomic_store_n(&gPower, true, __ATOMIC_SEQ_CST);
                nw_wifi_status raw = {};
                nw_wifi_status_get(&raw);
                printf("[BALDUR-WIFI] power set 0 ignored during post-ready guard (+%llu ms, state=%u) -> ON\n",
                       (unsigned long long)(nowMs - readyMs), raw.state);
                if (raw.state == NW_STA_OFF) {
                    nw_wifi_power(1);
                    baldur_wifi_runtime_wake();
                }
                postEvent(kEvPowerChanged, nullptr, 0);
                postDriverAvailable();
                return 0;
            }
            nw_wifi_status raw = {};
            nw_wifi_status_get(&raw);
            if (next == gPower && (!next || raw.state != NW_STA_OFF)) {
                printf("[BALDUR-WIFI] power set %u (unchanged, state=%u)\n", in[2], raw.state);
                postEvent(kEvPowerChanged, nullptr, 0);
                return 0;
            }
            __atomic_store_n(&gPower, next, __ATOMIC_SEQ_CST);
            printf("[BALDUR-WIFI] power set %u (prev_state=%u)\n", in[2], raw.state);
            if (!gPower) disconnectUser();
            nw_wifi_power(gPower ? 1 : 0);
            baldur_wifi_runtime_wake();
            postEvent(kEvPowerChanged, nullptr, 0);
            return 0;
        }
        case kScanReq:
        case kScanReqMultiple: {
            if (!gPower) return ENETDOWN;
            if (gLinkSuppressed) {
                nw_wifi_status current = {};
                nw_wifi_status_get(&current);
                if (current.state >= NW_STA_AUTH || nw_wifi_teardown_pending()) return EBUSY;
                gLinkSuppressed = false;
            }
            uint32_t ssidLength = 0, scanType = 0, frequencies = 0;
            uint32_t mhz[SHENG_WIFI_SCAN_FREQUENCIES] = {};
            const uint8_t *ssid = nullptr;

            if (type == kScanReq) {
                const uint32_t copied = SHENG_WIFI_SCAN_ONE_CHANNELS +
                                        SHENG_WIFI_SCAN_CHANNELS_READ * SHENG_WIFI_SCAN_CHANNEL_ENTRY;
                if (copyIn(rq, out.raw, copied)) return EFAULT;
                memcpy(&ssidLength, out.raw + 16u, 4u);
                ssid = out.raw + 20u;
                memcpy(&scanType, out.raw + 0x34u, 4u);
                const uint32_t held = rq.req_len < copied ? rq.req_len : copied;
                frequencies = sheng_wifi_scan_frequencies(
                    out.raw, held, SHENG_WIFI_SCAN_ONE_CHANNEL_COUNT,
                    SHENG_WIFI_SCAN_ONE_CHANNELS, mhz);
            } else {
                const uint32_t copied = SHENG_WIFI_SCAN_MULTIPLE_CHANNELS +
                                        SHENG_WIFI_SCAN_CHANNELS_READ * SHENG_WIFI_SCAN_CHANNEL_ENTRY;
                static_assert(0x900u >= SHENG_WIFI_SCAN_MULTIPLE_CHANNELS +
                                            SHENG_WIFI_SCAN_CHANNELS_READ * SHENG_WIFI_SCAN_CHANNEL_ENTRY &&
                              0x900u + sizeof(sheng_wifi_scan_multiple) <= sizeof(Out),
                              "parsed multiple scan names fit behind request");
                if (copyIn(rq, out.raw, copied)) return EFAULT;
                auto *names = reinterpret_cast<sheng_wifi_scan_multiple *>(out.raw + 0x900u);
                const uint32_t held = rq.req_len < copied ? rq.req_len : copied;
                const int bad = sheng_wifi_scan_multiple_parse(out.raw, held, names);
                if (bad) return EINVAL;
                frequencies = sheng_wifi_scan_frequencies(
                    out.raw, held, SHENG_WIFI_SCAN_MULTIPLE_CHANNEL_COUNT,
                    SHENG_WIFI_SCAN_MULTIPLE_CHANNELS, mhz);
                scanType = names->scan_type;
                sheng_wifi_scan_multiple_target(names, &ssid, &ssidLength);
            }

            const int heldCount = nw_wifi_bss_count();
            {
                static unsigned said = 0;
                if (++said <= 32u) {
                    printf("[BALDUR-WIFI] scan req #%u t=%d scanType=%u ssidLen=%u freqs=%u held=%d\n",
                           said, type, scanType, ssidLength, frequencies, heldCount);
                }
            }

            if (scanType == SHENG_WIFI_SCAN_TYPE_CACHED && heldCount > 0) {
                return completeFromCache(100u);
            }

            /* Never launch an unscoped 101-channel (including 6 GHz) scan that exceeds timeout:
             * if caller passed no 2.4/5 GHz list, scan our 38 dual-band 2.4+5 GHz channels. */
            if (frequencies == 0u) {
                frequencies = static_cast<uint32_t>(sizeof(kDualBandFreqs) / sizeof(kDualBandFreqs[0]));
                memcpy(mhz, kDualBandFreqs, sizeof(kDualBandFreqs));
            }

            const uint64_t now = continuousMs();
            if (st.state != NW_STA_UP) gLinkUpMs = 0;
            else if (!gLinkUpMs) gLinkUpMs = now;
            const sheng_wifi_link link =
                (st.state == NW_STA_UP)    ? ShengWifiLinkUp :
                (st.state >= NW_STA_AUTH)  ? ShengWifiLinkJoining : ShengWifiLinkNone;
            const bool psThrottle = (link == ShengWifiLinkUp && heldCount > 0 &&
                                     effectivePowerSave() != 0u && gLastPsScanMs != 0u &&
                                     now >= gLastPsScanMs && (now - gLastPsScanMs) < 60000ull);
            if (psThrottle || !sheng_wifi_scan_on_air(&gAir, link, now - gLinkUpMs,
                                                      heldCount > 0, mhz, frequencies, now)) {
                return completeFromCache(2000u);
            }

            const bool merged = (__atomic_exchange_n(&gScanning, 1u, __ATOMIC_ACQ_REL) == 1u);
            gScanCursor = 0;
            gResultsShown = (link == ShengWifiLinkNone) ? 0u : 24u;
            const int rc = nw_wifi_scan_frequencies(
                (ssid && ssidLength && ssidLength <= 32u) ? ssid : nullptr,
                (ssid && ssidLength <= 32u) ? ssidLength : 0u,
                mhz, frequencies);
            if (rc) {
                __atomic_store_n(&gScanning, 0u, __ATOMIC_RELEASE);
                return ENETDOWN;
            }
            if (!merged) {
                sheng_wifi_air_mark(&gAir, mhz, frequencies, now);
                gLastPsScanMs = now;
            }
            baldur_wifi_runtime_wake();
            return 0;
        }
        case kAssociate: {
            assoc_parameters a = {};
            struct Clear { assoc_parameters &p; ~Clear() { eraseMem(&p, sizeof(p)); } } clear{a};
            int err = copyAssociation(rq, a);
            if (err) return err;
            if (!a.ssid_length || a.ssid_length > 32u || a.key_length > 64u) return EINVAL;
            if (a.key_length && !((a.key_cipher == 6u && a.key_length == 32u) ||
                                  (a.key_cipher == 10u && a.key_length >= 8u && a.key_length <= 63u))) {
                return EINVAL;
            }
            const bool hasBssid = (a.bssid[0] | a.bssid[1] | a.bssid[2] |
                                   a.bssid[3] | a.bssid[4] | a.bssid[5]) != 0;
            const bool hasKey = (a.key_length != 0u && a.key_length <= 64u);
            if (!gPower) return ENETDOWN;

            nw_wifi_status current = {};
            nw_wifi_status_get(&current);
            if (current.state >= NW_STA_AUTH) {
                printf("[BALDUR-WIFI] switching network: draining state %u\n", current.state);
                err = drainDisconnect();
                if (err) return err;
                if (!gPower) return ENETDOWN;
            } else if (nw_wifi_teardown_pending()) {
                printf("[BALDUR-WIFI] waiting for pending teardown before join\n");
                err = waitTeardown();
                if (err) return err;
                if (!gPower) return ENETDOWN;
            }

            char pass[65] = {};
            unsigned keyLength = 0;
            static const char hex[] = "0123456789abcdef";
            if (hasKey && a.key_cipher == 6u && a.key_length == 32u) {
                for (int i = 0; i < 32; i++) {
                    pass[2 * i] = hex[a.key[i] >> 4];
                    pass[2 * i + 1] = hex[a.key[i] & 15u];
                }
                keyLength = 64u;
            } else if (hasKey && a.key_cipher == 10u && a.key_length >= 8u && a.key_length <= 63u) {
                if (bssWantsRawPassphrase(a.ssid, static_cast<uint8_t>(a.ssid_length), a.bssid, hasBssid)) {
                    memcpy(pass, a.key, a.key_length);
                    keyLength = a.key_length;
                } else {
                    uint8_t pmk[32];
                    baldur_wpa2_pmk(reinterpret_cast<const char *>(a.key), a.key_length,
                                    a.ssid, a.ssid_length, pmk);
                    for (int i = 0; i < 32; i++) {
                        pass[2 * i] = hex[pmk[i] >> 4];
                        pass[2 * i + 1] = hex[pmk[i] & 15u];
                    }
                    eraseMem(pmk, sizeof(pmk));
                    keyLength = 64u;
                }
            }

            gAssocResult = kAssocPending;
            gAssocModern = (rq.req_len == sizeof(assoc_request27));
            gLinkSuppressed = false;
            __atomic_store_n(&gJoinPending, true, __ATOMIC_RELEASE);
            printf("[BALDUR-WIFI] join: layout=%u ssid_len=%u bssid=%d key_len=%u cipher=%u -> pass_len=%u\n",
                   rq.req_len, a.ssid_length, hasBssid ? 1 : 0, a.key_length, a.key_cipher, keyLength);
            gKeyed = hasKey;
            const int r = nw_wifi_connect(a.ssid, a.ssid_length, hasBssid ? a.bssid : nullptr,
                                          hasKey ? pass : nullptr, hasKey ? keyLength : 0u);
            if (!r) {
                baldur_wifi_runtime_wake();
            } else {
                gAssocResult = kAssocFailed;
                __atomic_store_n(&gJoinPending, false, __ATOMIC_RELEASE);
            }
            eraseMem(pass, sizeof(pass));
            return r ? EINVAL : 0;
        }
        case kDisassociate:
        case kDeauth:
            printf("[BALDUR-WIFI] leave\n");
            disconnectUser();
            return 0;
        case kPowerSave: {
            uint32_t mode = 0;
            if (rq.req_len >= 8u && rq.req_data) {
                uint32_t v[2] = {};
                if (copyIn(rq, v, sizeof(v))) return EFAULT;
                mode = v[1];
            } else if (rq.req_len >= 4u && rq.req_data) {
                if (copyIn(rq, &mode, sizeof(mode))) return EFAULT;
            } else {
                mode = static_cast<uint32_t>(rq.req_val);
            }
            if (mode > 2u) return EINVAL;
            __atomic_store_n(&gPowerSaveMode, mode, __ATOMIC_RELEASE);
            baldur_wifi_runtime_ps_hint(mode);
            return 0;
        }
        case kScanCacheClear:
        case kLocale:
        case kCountryCode:
        case kAuthType:
        case kCipherKey:
        case kAbortScan:
            return 0;
        case kVirtualIfState: {
            if (rq.req_len != sizeof(gVirtualIfState) || !rq.req_data) return EINVAL;
            uint32_t vif[5] = {};
            if (copyIn(rq, vif, sizeof(vif))) return EFAULT;
            memcpy(gVirtualIfState, vif, sizeof(gVirtualIfState));
            return 0;
        }
        case kProtocolCleanupComplete: {
            uint32_t id = 0;
            if (rq.req_len >= sizeof(id) && rq.req_data) {
                if (copyIn(rq, &id, sizeof(id))) return EFAULT;
            } else {
                id = static_cast<uint32_t>(rq.req_val);
            }
            gLastCleanedConnectionId = id;
            return 0;
        }
        default:
            return EOPNOTSUPP;
        }
    }

    switch (type) {
    case kPower:
        w[0] = 1u;
        w[1] = 1u;
        w[2] = (gPower && st.state != NW_STA_OFF) ? 1u : 0u;
        return copyOut(rq, w, 24u);
    case kState:
        return answerValue(rq, static_cast<uint32_t>(gPower ? mapState(st.state) : 0));
    case kOpMode:
        return answerValue(rq, 1u);
    case kAuthType:
        w[0] = 1u; w[1] = 1u; w[2] = gKeyed ? 0x10u : 0u; w[3] = 0u;
        return copyOut(rq, w, 16u);
    case kPowerSave:
        return answerValue(rq, effectivePowerSave());
    case kCardCaps:
        sheng_wifi_caps_fill(out.raw);
        return answerBytes(rq, out.raw, SHENG_WIFI_CAPS_BYTES);
    case kPhyMode:
        w[0] = 1u;
        w[1] = 0x1u | 0x2u | 0x4u | 0x8u | 0x10u | 0x20u | 0x40u;
        w[2] = (st.state == NW_STA_UP) ? 0x8u : 0u;
        return copyOut(rq, w, 12u);
    case kSsid:
        if (st.state < NW_STA_ASSOC) return ENOENT;
        return answerBytes(rq, st.ssid, st.ssid_len);
    case kBssid:
        if (st.state < NW_STA_ASSOC) return ENOENT;
        return answerBytes(rq, st.bssid, 6u);
    case kChannel:
        if (st.state < NW_STA_AUTH) return ENOENT;
        w[0] = 1u;
        fillChannel(*reinterpret_cast<channel *>(out.raw + 4u), st.freq_mhz);
        return copyOut(rq, w, 16u);
    case kRssi:
    case kNoise: {
        if (type == kRssi && st.state != NW_STA_UP) return ENOENT;
        const uint32_t v = static_cast<uint32_t>(
            type == kRssi ? static_cast<int32_t>(st.signal_dbm) : -95);
        w[0] = 1u; w[1] = 1u; w[2] = 0u;
        for (int i = 3; i < 13; i++) w[i] = v;
        return copyOut(rq, w, 13u * 4u);
    }
    case kRate:
        return answerValue(rq, st.state == NW_STA_UP ? st.tx_rate_100kbps / 10u : 0u);
    case kTxPower:
        return answerValue(rq, 15u);
    case kLocale:
        return answerValue(rq, 1u);
    case kRadioInfo:
        w[0] = 1u; w[1] = 1u;
        return copyOut(rq, w, 8u);
    case kMcs:
        return answerValue(rq, st.state == NW_STA_UP ? 7u : 0u);
    case kDriverVersion:
    case kHardwareVersion: {
        const char *v = (type == kDriverVersion) ? "nativewifi 1" : "WCN7860";
        strlcpy(reinterpret_cast<char *>(out.raw), v, 256u);
        return copyOut(rq, out.raw, 256u);
    }
    case kCountryCode: {
        char cc[3];
        detectCountry(cc);
        return answerBytes(rq, cc, 3u);
    }
    case kAssociateResult:
        return answerValue(rq, static_cast<uint32_t>(gAssocResult));
    case kSupportedChannels:
    case kHwSupportedChannels: {
        out.chans.version = 1u;
        unsigned n = 0;
        for (uint32_t f : kDualBandFreqs) {
            fillChannel(out.chans.list[n], f);
            if (!isRadarMhz(f)) out.chans.list[n].flags |= 0x80u;
            n++;
        }
        out.chans.count = n;
        return copyOut(rq, &out.chans, sizeof(out.chans));
    }
    case kScanResult: {
        nw_bss_info b = {};
        const int count = nw_wifi_bss_count();
        do {
            if (gScanCursor >= static_cast<unsigned>(count) ||
                nw_wifi_bss_get(static_cast<int>(gScanCursor), &b)) {
                gScanCursor = 0;
                return EIO;
            }
            gScanCursor++;
        } while (sheng_wifi_held_stale(b.age_ms));
        fillResult(out.res, b, rq.req_len);
        if (gResultsShown < 24u) {
            ++gResultsShown;
            printf("[BALDUR-WIFI] scan result #%u: %u MHz %d dBm %.*s\n",
                   gScanCursor, b.freq_mhz, static_cast<int>(b.signal_dbm),
                   static_cast<int>(b.ssid_len), reinterpret_cast<const char *>(b.ssid));
        }
        return copyOut(rq, &out.res, sizeof(out.res));
    }
    case kCurrentNetwork: {
        if (st.state < NW_STA_ASSOC) return ENOENT;
        nw_bss_info b = {};
        const int count = nw_wifi_bss_count();
        for (int i = 0; i < count; i++) {
            if (!nw_wifi_bss_get(i, &b) && memcmp(b.bssid, st.bssid, 6) == 0) {
                fillResult(out.res, b, rq.req_len);
                out.res.rssi = static_cast<int16_t>(st.signal_dbm);
                out.res.snr = (st.signal_dbm > -95 && st.signal_dbm < 0)
                                  ? static_cast<int16_t>(st.signal_dbm + 95)
                                  : 0;
                return copyOut(rq, &out.res, sizeof(out.res));
            }
        }
        return ENOENT;
    }
    case kLinkChangedData:
        return copyOut(rq, &gLastLinkEvent, sizeof(gLastLinkEvent));
    case kChannelsInfo: {
        /* Exact wuji WifiNet.cpp:951 (26C5035r verified): version=1, count=0. */
        const uint32_t hdr[4] = {1u, 0u, 0u, 0u};
        return copyOut(rq, hdr, sizeof(hdr));
    }
    case kDeviceTypeInDhcpAllow: {
        if (rq.req_len == 0 || !rq.req_data) {
            rq.req_val = 0;
            return 0;
        }
        const uint32_t allow = 0u;
        return copyOut(rq, &allow, sizeof(allow));
    }
    case kConnectionId: {
        const uint32_t id = (st.state == NW_STA_UP) ? gConnectionId : 0u;
        if (rq.req_len == 0 || !rq.req_data) {
            rq.req_val = static_cast<int32_t>(id);
            return 0;
        }
        return copyOut(rq, &id, sizeof(id));
    }
    default:
        return EOPNOTSUPP;
    }
}

int dispatchRequest(bool fromKernel, unsigned long cmd, apple80211req &rq)
{
    if (!fromKernel) rq.req_kernel = 0;
    const uint32_t inLen = rq.req_len;
    const int32_t inVal = rq.req_val;
    const int e = apple80211(cmd == kSiocSa80211, rq);

    static unsigned shown = 0;
    const int type = rq.req_type;
    const bool first = (type >= 0 && type < 256 &&
                        !(gLogged[type / 32] & (1u << (type % 32))));
    if (type >= 0 && type < 256) gLogged[type / 32] |= (1u << (type % 32));
    const bool important = (type == kPower || type == kScanReq || type == kScanReqMultiple ||
                            type == kAssociate || type == kAssociateResult || type == kDisassociate);
    if (shown < 120u || first || important) {
        ++shown;
        if (shown <= 200u) {
            printf("[BALDUR-WIFI-IOC] #%u %s %c t=%d len=%u val=%d -> %d (len=%u val=%d)\n",
                   shown, fromKernel ? "uc" : "ioc",
                   cmd == kSiocSa80211 ? 'S' : 'G',
                   type, inLen, inVal, e, rq.req_len, rq.req_val);
        }
    }
    return e;
}

int kernelRequestHandler(unsigned long cmd, void *req, void *buffer, uint32_t capacity)
{
    if (cmd != kSiocGa80211 && cmd != kSiocSa80211) return EOPNOTSUPP;
    apple80211req rq = {};
    memcpy(&rq, req, sizeof(rq));
    rq.req_kernel = 1u;
    rq.req_data = reinterpret_cast<user_addr_t>(buffer);
    if (rq.req_len > capacity) rq.req_len = capacity;
    if (!rq.req_len) rq.req_data = 0;
    const int e = dispatchRequest(true, cmd, rq);
    apple80211req *out = static_cast<apple80211req *>(req);
    out->req_val = rq.req_val;
    out->req_len = rq.req_len;
    return e;
}

}  // namespace

/* ---- Apple80211 IOUserClient (exact wuji ShengEthernet.cpp:393-468) ---- */

class BaldurWifiUserClient : public IOUserClient {
    OSDeclareDefaultStructors(BaldurWifiUserClient)
    bool fAdmin = false;

public:
    bool initWithTask(task_t owningTask, void *securityID, UInt32 type) override
    {
        if (!IOUserClient::initWithTask(owningTask, securityID, type)) {
            return false;
        }
        OSObject *ent = copyClientEntitlement(owningTask, "com.apple.wlan.authentication");
        const bool entitled = (ent == kOSBooleanTrue);
        OSSafeReleaseNULL(ent);
        fAdmin = entitled ||
                 (clientHasPrivilege(securityID, kIOClientPrivilegeAdministrator) == kIOReturnSuccess);
        return true;
    }

    IOReturn clientClose() override
    {
        terminate();
        return kIOReturnSuccess;
    }

    static IOReturn answerByte(IOExternalMethodArguments *args, uint8_t value)
    {
        if (args->structureOutput && args->structureOutputSize >= 1u) {
            *static_cast<uint8_t *>(args->structureOutput) = value;
            args->structureOutputSize = 1u;
            return kIOReturnSuccess;
        }
        if (args->scalarOutput && args->scalarOutputCount >= 1u) {
            args->scalarOutput[0] = value;
            return kIOReturnSuccess;
        }
        return kIOReturnBadArgument;
    }

    IOReturn handleRequest(IOExternalMethodArguments *args)
    {
        if (!__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE)) return ENXIO;
        constexpr uint32_t inputSize = 0x3c30u;
        constexpr uint32_t reqAt = 0x3c08u;
        constexpr uint32_t dataAt = 8u;
        constexpr uint32_t dataMax = 0x3c00u;

        uint8_t *input = static_cast<uint8_t *>(IOMallocData(inputSize));
        if (!input) return kIOReturnNoMemory;

        IOReturn result = kIOReturnBadArgument;
        bool have = false;
        if (IOMemoryDescriptor *in = args->structureInputDescriptor) {
            if (in->getLength() == inputSize && in->prepare() == kIOReturnSuccess) {
                have = (in->readBytes(0, input, inputSize) == inputSize);
                in->complete();
            }
        } else if (args->structureInput && args->structureInputSize == inputSize) {
            memcpy(input, args->structureInput, inputSize);
            have = true;
        }

        if (have) {
            uint32_t code = 0, sent = 0, length = 0;
            memcpy(&code, input, 4u);
            memcpy(&sent, input + 4u, 4u);
            memcpy(&length, input + reqAt + 24u, 4u);
            const bool set = (code == static_cast<uint32_t>(kSiocSa80211));
            const uint32_t outDescSize = args->structureOutputDescriptor
                ? (args->structureOutputDescriptorSize
                       ? args->structureOutputDescriptorSize
                       : static_cast<uint32_t>(args->structureOutputDescriptor->getLength()))
                : 0u;
            const uint32_t room = args->structureOutputDescriptor ? outDescSize : args->structureOutputSize;

            if (!length) {
                if (set) {
                    length = sent;
                } else if (room > 0u && room != 4u) {
                    length = (room < dataMax) ? room : dataMax;
                }
                memcpy(input + reqAt + 24u, &length, 4u);
            }

            if ((set || code == static_cast<uint32_t>(kSiocGa80211)) &&
                length <= dataMax && sent <= dataMax) {
                if (set && !fAdmin) {
                    result = kIOReturnNotPrivileged;
                } else {
                    if (sent < length) {
                        memset(input + dataAt + sent, 0, length - sent);
                    }
                    result = static_cast<IOReturn>(
                        kernelRequestHandler(code, input + reqAt, input + dataAt, length));
                    if (!result && !set) {
                        uint32_t value = 0;
                        memcpy(&value, input + reqAt + 20u, 4u);
                        memcpy(&length, input + reqAt + 24u, 4u);
                        if (length > dataMax) length = dataMax;
                        const void *from = length ? static_cast<const void *>(input + dataAt) : &value;
                        const uint32_t bytes = length ? length : 4u;
                        if (IOMemoryDescriptor *out = args->structureOutputDescriptor) {
                            const uint32_t n = (bytes < outDescSize) ? bytes : outDescSize;
                            if (out->prepare() != kIOReturnSuccess) {
                                result = kIOReturnVMError;
                            } else {
                                if (out->writeBytes(0, from, n) != n) result = kIOReturnVMError;
                                else args->structureOutputDescriptorSize = n;
                                out->complete();
                            }
                        } else if (args->structureOutput) {
                            const uint32_t n = (bytes < args->structureOutputSize) ? bytes : args->structureOutputSize;
                            memcpy(args->structureOutput, from, n);
                            args->structureOutputSize = n;
                        }
                    }
                }
            }
        }

        IOFreeData(input, inputSize);
        return result;
    }

    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                            IOExternalMethodDispatch *, OSObject *, void *) override
    {
        if (!args) return kIOReturnBadArgument;
        switch (selector) {
        case 0: return handleRequest(args);
        case 1: return answerByte(args, 1u);
        case 5:
        case 7: return answerByte(args, 0u);
        default: return kIOReturnUnsupported;
        }
    }
};

OSDefineMetaClassAndStructors(BaldurWifiUserClient, IOUserClient)

namespace {

IOReturn openWifiUserClient(void *self, task_t owningTask, void *securityID, UInt32 type, IOUserClient **handler)
{
    /* Wait up to 45 s per caller while Ath12kWifi completes firmware boot so airportd
     * binds to a ready radio instead of giving up permanently. */
    unsigned waitedMs = 0u;
    while (!__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE) &&
           baldur_wifi_settle_state() >= 0 &&
           waitedMs < 45000u) {
        waitedMs += 50u;
        IOSleep(50);
    }
    if (!__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE)) {
        printf("[BALDUR-WIFI] openWifiUserClient timed out after %u ms (settle=%d)\n",
               waitedMs, baldur_wifi_settle_state());
        return kIOReturnNotReady;
    }
    IOService *svc = reinterpret_cast<IOService *>(self);
    BaldurWifiUserClient *client = OSTypeAlloc(BaldurWifiUserClient);
    if (!client || !client->initWithTask(owningTask, securityID, type)) {
        OSSafeReleaseNULL(client);
        return kIOReturnNoMemory;
    }
    if (!client->attach(svc) || !client->start(svc)) {
        client->detach(svc);
        client->release();
        return kIOReturnError;
    }
    __atomic_store_n(&gAnnounceDriver, true, __ATOMIC_RELEASE);
    *handler = client;
    return kIOReturnSuccess;
}

/* ---- IOEthernetInterface overrides ---- */

const OSMetaClass *iface_getMetaClass(const void *) { return gIfaceMeta; }

IOReturn iface_newUserClient(void *self, task_t owningTask, void *securityID, UInt32 type, IOUserClient **handler)
{
    if (type == 0) {
        return openWifiUserClient(self, owningTask, securityID, type, handler);
    }
    typedef IOReturn (*NewUcFn)(void *, task_t, void *, UInt32, IOUserClient **);
    return ifaceSlot<NewUcFn>(kIfaceSlotNewUserClient)(self, owningTask, securityID, type, handler);
}

SInt32 iface_performCommand(void *self, void *controller, unsigned long cmd, void *arg0, void *arg1)
{
    if (cmd == kSiocSa80211 || cmd == kSiocGa80211) {
        if (!__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE) || !arg1) return ENXIO;
        if (cmd == kSiocSa80211 &&
            IOUserClient::clientHasPrivilege(current_task(), kIOClientPrivilegeAdministrator) != kIOReturnSuccess) {
            return EPERM;
        }
        apple80211req rq = {};
        memcpy(&rq, arg1, sizeof(rq));
        const int err = dispatchRequest(false, cmd, rq);
        memcpy(arg1, &rq, sizeof(rq));
        return err;
    }
    if (cmd == SIOCGIFMEDIA && arg1) {
        struct ifmediareq *m = static_cast<struct ifmediareq *>(arg1);
        m->ifm_current = IFM_IEEE80211 | IFM_AUTO;
        m->ifm_active = IFM_IEEE80211 | IFM_AUTO;
        m->ifm_mask = 0;
        m->ifm_count = 1;
        nw_wifi_status st = {};
        visibleStatus(st);
        m->ifm_status = IFM_AVALID | (st.state == NW_STA_UP ? IFM_ACTIVE : 0);
        return 0;
    }
    typedef SInt32 (*PerformFn)(void *, void *, unsigned long, void *, void *);
    return ifaceSlot<PerformFn>(kIfaceSlotPerformCmd)(self, controller, cmd, arg0, arg1);
}

IOReturn iface_attachToDataLinkLayer(void *self, IOOptionBits options, void *parameter)
{
    typedef bool (*SetSubTypeFn)(void *, uint32_t);
    (void)familyFunc<SetSubTypeFn>(BALDUR_WIFI_SET_SUBTYPE_VA)(self, IFNET_SUBFAMILY_WIFI);

    typedef IOReturn (*AttachDllFn)(void *, IOOptionBits, void *);
    const IOReturn rc = ifaceSlot<AttachDllFn>(kIfaceSlotAttachDLL)(self, options, parameter);
    if (rc == kIOReturnSuccess) {
        typedef const char *(*PrefixFn)(const void *);
        typedef uint16_t (*UnitFn)(const void *);
        const char *prefix = ifaceSlot<PrefixFn>(kIfaceSlotGetNamePrefix)(self);
        const uint16_t unit = ifaceSlot<UnitFn>(kIfaceSlotGetUnitNumber)(self);
        char name[16];
        snprintf(name, sizeof(name), "%s%u", prefix ? prefix : "en", static_cast<unsigned>(unit));
        reinterpret_cast<IOService *>(self)->setProperty("IOInterfaceName", name);
        if (gCtrl) strlcpy(gCtrl->ifName, name, sizeof(gCtrl->ifName));
        (void)currentIfnet();
        printf("[BALDUR-WIFI] attached %s (IFNET_SUBFAMILY_WIFI)\n", name);
    }
    return rc;
}

void *wifi_createInterface(void *self)
{
    BaldurWifiIfaceObj *iface = static_cast<BaldurWifiIfaceObj *>(
        OSObject::operator new(sizeof(BaldurWifiIfaceObj)));
    if (!iface) return nullptr;
    memset(iface, 0, sizeof(BaldurWifiIfaceObj));
    typedef void (*IfaceC2Fn)(void *, const OSMetaClass *);
    familyFunc<IfaceC2Fn>(BALDUR_WIFI_IFACE_C2_VA)(iface, gIfaceMeta);
    void *signedVptr = ptrauth_sign_unauthenticated(
        (void *)gAdoptedIfaceVtable,
        ptrauth_key_cxx_vtable_pointer,
        ptrauth_blend_discriminator((void *)iface, kMetaClassBaseDiversity));
    memcpy(iface, &signedVptr, sizeof(signedVptr));
    typedef bool (*IfaceInitFn)(void *, void *);
    if (!ifaceSlot<IfaceInitFn>(kIfaceSlotInit)(iface, self)) {
        reinterpret_cast<OSObject *>(iface)->release();
        return nullptr;
    }
    return iface;
}

/* ---- IOEthernetController overrides ---- */

const OSMetaClass *wifi_getMetaClass(const void *) { return gNetMeta; }
uint32_t wifi_getFeatures(const void *) { return kIONetworkFeatureNoBSDWait; }

IOReturn wifi_newUserClient(void *self, task_t owningTask, void *securityID, UInt32 type, IOUserClient **handler)
{
    if (type == 0) {
        return openWifiUserClient(self, owningTask, securityID, type, handler);
    }
    typedef IOReturn (*NewUcFn)(void *, task_t, void *, UInt32, IOUserClient **);
    return familySlot<NewUcFn>(kSlotNewUserClient)(self, owningTask, securityID, type, handler);
}

IOReturn wifi_getHardwareAddress(void *self, void *out)
{
    if (!self || !out) return kIOReturnBadArgument;
    memcpy(out, reinterpret_cast<BaldurWifiNetObj *>(self)->mac, 6);
    return kIOReturnSuccess;
}

IOReturn wifi_enable(void *self, void *)
{
    BaldurWifiNetObj *obj = reinterpret_cast<BaldurWifiNetObj *>(self);
    obj->enabled = 1u;
    syncControllerLink(obj);
    return kIOReturnSuccess;
}

IOReturn wifi_disable(void *self, void *)
{
    BaldurWifiNetObj *obj = reinterpret_cast<BaldurWifiNetObj *>(self);
    obj->enabled = 0u;
    syncControllerLink(obj);
    return kIOReturnSuccess;
}

int mbufPacketReader(void *context, size_t offset, void *destination, size_t length)
{
    return mbuf_copydata(static_cast<mbuf_t>(context), offset, length, destination);
}

void mbufPacketRelease(void *context)
{
    mbuf_freem(static_cast<mbuf_t>(context));
}

errno_t wifiTxErrno(int result)
{
    switch (result) {
        case -12:  return ENOMEM;
        case -22:  return EINVAL;
        case -105: return ENOBUFS;
        default:   return ENOBUFS;
    }
}

uint32_t wifi_outputPacket(void *, void *pkt, void *)
{
    mbuf_t m = reinterpret_cast<mbuf_t>(pkt);
    if (!m) return 0u;
    ifnet_t ifp = currentIfnet();
    const size_t len = mbuf_pkthdr_len(m);
    errno_t err = ENOBUFS;
    if (len >= 14u && len <= 2000u && __atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE)) {
        int wakeNeeded = 0;
        const int rc = nw_wifi_tx_packet_ex(m, len, mbufPacketReader, mbufPacketRelease, 0u, &wakeNeeded);
        if (rc == 0) {
            __atomic_fetch_add(&gTxFrames, 1u, __ATOMIC_RELAXED);
            if (ifp) ifnet_stat_increment_out(ifp, 1u, static_cast<uint32_t>(len), 0u);
            if (wakeNeeded) baldur_wifi_runtime_wake();
            return 0u;
        }
        gTxRefused++;
        err = wifiTxErrno(rc);
    } else if (len < 14u || len > 2000u) {
        err = EINVAL;
    }
    mbuf_freem(m);
    if (ifp) ifnet_stat_increment_out(ifp, 0u, 0u, 1u);
    return static_cast<uint32_t>(err);
}

IOReturn wifi_setMulticastMode(void *, bool) { return kIOReturnSuccess; }
IOReturn wifi_setMulticastList(void *, void *, uint32_t) { return kIOReturnSuccess; }
IOReturn wifi_setPromiscuousMode(void *, bool) { return kIOReturnSuccess; }

bool wifi_start(void *self, IOService *provider)
{
    BaldurWifiNetObj *obj = reinterpret_cast<BaldurWifiNetObj *>(self);
    IOService *svc = reinterpret_cast<IOService *>(self);
    baldur_wifi_get_mac(obj->mac);
    obj->linkSpeedBps = kLinkBaud;
    printf("[BALDUR-WIFI] en0 start MAC %02x:%02x:%02x:%02x:%02x:%02x\n",
           obj->mac[0], obj->mac[1], obj->mac[2], obj->mac[3], obj->mac[4], obj->mac[5]);

    typedef bool (*BaseStartFn)(void *, IOService *);
    if (!familySlot<BaseStartFn>(kSlotStart)(self, provider)) {
        printf("[BALDUR-WIFI] base IONetworkController::start failed\n");
        return false;
    }

    OSDictionary *media = OSDictionary::withCapacity(1);
    typedef OSObject *(*MedCreateFn)(uint32_t, uint64_t, uint32_t, uint32_t, const char *);
    typedef bool (*MedAddFn)(OSDictionary *, const OSObject *);
    typedef bool (*PubMedFn)(void *, const OSDictionary *);
    typedef const OSDictionary *(*GetMedDictFn)(const void *);
    typedef const OSObject *(*MedGetTypeFn)(const OSDictionary *, uint32_t, uint32_t);
    typedef bool (*SetSelMedFn)(void *, const void *);

    OSObject *med11 = familyFunc<MedCreateFn>(BALDUR_WIFI_MED_CREATE_VA)(
        kIOMediumIEEE80211Auto, kLinkBaud, 0, 0, nullptr);
    const bool ok = media && med11 &&
                    familyFunc<MedAddFn>(BALDUR_WIFI_MED_ADD_VA)(media, med11) &&
                    familyFunc<PubMedFn>(BALDUR_WIFI_PUB_MED_VA)(self, media);
    const OSDictionary *published = ok ? familySlot<GetMedDictFn>(kSlotGetMediumDict)(self) : nullptr;
    const OSObject *selected = published
        ? familyFunc<MedGetTypeFn>(BALDUR_WIFI_MED_GET_TYPE_VA)(published, kIOMediumIEEE80211Auto, 0u)
        : nullptr;
    obj->medium = selected;
    OSSafeReleaseNULL(med11);
    OSSafeReleaseNULL(media);
    if (!ok || !obj->medium || !familySlot<SetSelMedFn>(kSlotSetSelectedMed)(self, obj->medium)) {
        printf("[BALDUR-WIFI] medium setup failed\n");
        return false;
    }

    svc->setProperty("IOBuiltin", true);
    svc->setProperty("IOClassNameOverride", "IO80211Controller");

    typedef bool (*AttachIfFn)(void *, IOService **, bool);
    IOService *iface = nullptr;
    if (!familySlot<AttachIfFn>(kSlotAttachInterface)(self, &iface, false) || !iface) {
        printf("[BALDUR-WIFI] attachInterface failed\n");
        return false;
    }
    obj->iface = iface;
    strlcpy(obj->ifName, "en0", sizeof(obj->ifName));
    iface->setProperty("IOBuiltin", true);
    iface->setProperty("IOPrimaryInterface", true);
    iface->setProperty("IO80211InterfaceRole", "Infrastructure");
    iface->setProperty("NativeSandboxGrantProcess",
                       "airportd,sharingd,wifivelocityd,wifip2pd,rapportd,WiFiAgent,networksetup,configd,ControlCenter,locationd");
    iface->registerService();
    return true;
}

void wifi_stop(void *self, IOService *provider)
{
    BaldurWifiNetObj *obj = reinterpret_cast<BaldurWifiNetObj *>(self);
    if (gCtrl == obj) {
        baldur_wifi_net_quiesce_sync(1);
        thread_call_t call = __atomic_exchange_n(&gCachedScan, nullptr, __ATOMIC_ACQ_REL);
        if (call) {
            (void)thread_call_cancel_wait(call);
            thread_call_free(call);
        }
        gIf = nullptr;
        gCtrl = nullptr;
    }
    if (obj->iface) {
        typedef void (*DetachIfFn)(void *, IOService *, bool);
        familySlot<DetachIfFn>(kSlotDetachInterface)(self, obj->iface, true);
        obj->iface->release();
        obj->iface = nullptr;
    }
    typedef void (*BaseStopFn)(void *, IOService *);
    familySlot<BaseStopFn>(kSlotStop)(self, provider);
}

const OSMetaClass *findMetaClass(const char *name)
{
    const OSSymbol *sym = OSSymbol::withCString(name);
    if (!sym) return nullptr;
    const OSMetaClass *meta = OSMetaClass::getMetaClassWithName(sym);
    sym->release();
    return meta;
}

void wifiNetWorker(void *, wait_result_t)
{
    const OSMetaClass *ioEthMeta = findMetaClass("IOEthernetController");
    if (!ioEthMeta) {
        (void)OSKextLoadKextWithIdentifier("com.apple.iokit.IONetworkingFamily");
        ioEthMeta = findMetaClass("IOEthernetController");
    }
    const OSMetaClass *ioIfaceMeta = findMetaClass("IOEthernetInterface");
    if (!ioEthMeta || !ioIfaceMeta) {
        printf("[BALDUR-WIFI] IONetworkingFamily metaclasses missing\n");
        thread_terminate(current_thread());
        return;
    }
    if (ioEthMeta->getClassSize() != BALDUR_WIFI_INSTANCE_SIZE ||
        ioIfaceMeta->getClassSize() != BALDUR_WIFI_IFACE_INSTANCE_SIZE) {
        printf("[BALDUR-WIFI] size mismatch ctrl=0x%x iface=0x%x\n",
               ioEthMeta->getClassSize(), ioIfaceMeta->getClassSize());
        thread_terminate(current_thread());
        return;
    }
    const uintptr_t slide = (uintptr_t)ioEthMeta - BALDUR_WIFI_METACLASS_VA;
    if ((slide & 0x3fffull) != 0 ||
        (uintptr_t)ioIfaceMeta - BALDUR_WIFI_IFACE_METACLASS_VA != slide) {
        printf("[BALDUR-WIFI] slide mismatch %llx\n", (unsigned long long)slide);
        thread_terminate(current_thread());
        return;
    }
    gFamilySlide = slide;

    const uintptr_t liveVtableAddr = BALDUR_WIFI_VTABLE_VA + slide;
    const uintptr_t liveIfaceVtableAddr = BALDUR_WIFI_IFACE_VTABLE_VA + slide;
    const uintptr_t c2Addr = BALDUR_WIFI_C2_VA + slide;
    const uintptr_t ifaceC2Addr = BALDUR_WIFI_IFACE_C2_VA + slide;
    auto canonicalVa = [](uintptr_t a) -> bool { return (a >> 48) == 0xffffull && (a & 1u) == 0; };
    if (!canonicalVa(liveVtableAddr) || (liveVtableAddr & 7u) != 0 ||
        !canonicalVa(liveIfaceVtableAddr) || (liveIfaceVtableAddr & 7u) != 0 ||
        !canonicalVa(c2Addr) || (c2Addr & 3u) != 0 ||
        !canonicalVa(ifaceC2Addr) || (ifaceC2Addr & 3u) != 0) {
        printf("[BALDUR-WIFI] invalid family vtable/c2 addresses\n");
        thread_terminate(current_thread());
        return;
    }
    uint32_t c2Prologue = 0, ifaceC2Prologue = 0;
    memcpy(&c2Prologue, (const void *)c2Addr, sizeof(c2Prologue));
    memcpy(&ifaceC2Prologue, (const void *)ifaceC2Addr, sizeof(ifaceC2Prologue));
    if (c2Prologue != 0xd503245fu || ifaceC2Prologue != 0xd503245fu) {
        printf("[BALDUR-WIFI] C2 prologue mismatch (%08x / %08x)\n", c2Prologue, ifaceC2Prologue);
        thread_terminate(current_thread());
        return;
    }

    const volatile uint64_t *liveVtable = (const volatile uint64_t *)liveVtableAddr;
    const volatile uint64_t *liveIfaceVtable = (const volatile uint64_t *)liveIfaceVtableAddr;
    for (unsigned s = 0; s < BALDUR_WIFI_SLOT_COUNT; ++s) {
        uintptr_t t = (uintptr_t)ptrauth_strip((void *)(uintptr_t)liveVtable[s], ptrauth_key_function_pointer);
        if (!canonicalVa(t) || (t & 3u) != 0) {
            printf("[BALDUR-WIFI] invalid ctrl vtable slot %u\n", s);
            thread_terminate(current_thread());
            return;
        }
    }
    for (unsigned s = 0; s < BALDUR_WIFI_IFACE_SLOT_COUNT; ++s) {
        uintptr_t t = (uintptr_t)ptrauth_strip((void *)(uintptr_t)liveIfaceVtable[s], ptrauth_key_function_pointer);
        if (!canonicalVa(t) || (t & 3u) != 0) {
            printf("[BALDUR-WIFI] invalid iface vtable slot %u\n", s);
            thread_terminate(current_thread());
            return;
        }
    }
    gLiveFamilyVtable = liveVtable;
    gLiveIfaceVtable = liveIfaceVtable;

    void *modHandle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!modHandle) {
        printf("[BALDUR-WIFI] preModLoad failed\n");
        thread_terminate(current_thread());
        return;
    }
    baldur_wifi_net_uc_meta_init();
    gNetMeta = new (gNetMetaStorage) AdoptedMetaClass(
        "BaldurWifiNet", ioEthMeta, static_cast<unsigned int>(sizeof(BaldurWifiNetObj)));
    gIfaceMeta = new (gIfaceMetaStorage) AdoptedMetaClass(
        "BaldurWifiInterface", ioIfaceMeta, static_cast<unsigned int>(sizeof(BaldurWifiIfaceObj)));
    const OSReturn postStatus = OSMetaClass::postModLoad(modHandle);
    printf("[BALDUR-WIFI] en0 metaclasses ready postModLoad=%x slide=%llx\n",
           postStatus, (unsigned long long)slide);
    if (postStatus != kOSReturnSuccess) {
        thread_terminate(current_thread());
        return;
    }

    for (unsigned s = 0; s < BALDUR_WIFI_SLOT_COUNT; ++s) {
        uint16_t div = baldur_wifi_slot_diversity[s];
        void *resigned = ptrauth_auth_and_resign(
            (void *)(uintptr_t)liveVtable[s], ptrauth_key_function_pointer,
            ptrauth_blend_discriminator((void *)(uintptr_t)&liveVtable[s], div),
            ptrauth_key_function_pointer,
            ptrauth_blend_discriminator((void *)&gAdoptedVtable[s], div));
        gAdoptedVtable[s] = (uint64_t)(uintptr_t)resigned;
    }
    installOverride(kSlotGetMetaClass,     (void *)&wifi_getMetaClass);
    installOverride(kSlotStart,            (void *)&wifi_start);
    installOverride(kSlotStop,             (void *)&wifi_stop);
    installOverride(kSlotNewUserClient,    (void *)&wifi_newUserClient);
    installOverride(kSlotOutputPacket,     (void *)&wifi_outputPacket);
    installOverride(kSlotGetFeatures,      (void *)&wifi_getFeatures);
    installOverride(kSlotEnable,           (void *)&wifi_enable);
    installOverride(kSlotDisable,          (void *)&wifi_disable);
    installOverride(kSlotCreateInterface,  (void *)&wifi_createInterface);
    installOverride(kSlotGetHwAddress,     (void *)&wifi_getHardwareAddress);
    installOverride(kSlotSetMulticastMode, (void *)&wifi_setMulticastMode);
    installOverride(kSlotSetMulticastList, (void *)&wifi_setMulticastList);
    installOverride(kSlotSetPromiscMode,   (void *)&wifi_setPromiscuousMode);

    for (unsigned s = 0; s < BALDUR_WIFI_IFACE_SLOT_COUNT; ++s) {
        uint16_t div = baldur_wifi_iface_slot_diversity[s];
        void *resigned = ptrauth_auth_and_resign(
            (void *)(uintptr_t)liveIfaceVtable[s], ptrauth_key_function_pointer,
            ptrauth_blend_discriminator((void *)(uintptr_t)&liveIfaceVtable[s], div),
            ptrauth_key_function_pointer,
            ptrauth_blend_discriminator((void *)&gAdoptedIfaceVtable[s], div));
        gAdoptedIfaceVtable[s] = (uint64_t)(uintptr_t)resigned;
    }
    installIfaceOverride(kIfaceSlotGetMetaClass,  (void *)&iface_getMetaClass);
    installIfaceOverride(kIfaceSlotNewUserClient, (void *)&iface_newUserClient);
    installIfaceOverride(kIfaceSlotPerformCmd,    (void *)&iface_performCommand);
    installIfaceOverride(kIfaceSlotAttachDLL,     (void *)&iface_attachToDataLinkLayer);

    BaldurWifiNetObj *obj = static_cast<BaldurWifiNetObj *>(OSObject::operator new(sizeof(BaldurWifiNetObj)));
    if (!obj) {
        thread_terminate(current_thread());
        return;
    }
    memset(obj, 0, sizeof(BaldurWifiNetObj));
    typedef void (*C2Fn)(void *, const OSMetaClass *);
    familyFunc<C2Fn>(BALDUR_WIFI_C2_VA)(obj, gNetMeta);
    void *signedVptr = ptrauth_sign_unauthenticated(
        (void *)gAdoptedVtable, ptrauth_key_cxx_vtable_pointer,
        ptrauth_blend_discriminator((void *)obj, kMetaClassBaseDiversity));
    memcpy(obj, &signedVptr, sizeof(signedVptr));

    IOService *resources = IOService::getResourceService();
    for (unsigned tries = 0; !resources && tries < 50u; ++tries) {
        IOSleep(100);
        resources = IOService::getResourceService();
    }
    if (!resources) {
        thread_terminate(current_thread());
        return;
    }

    gCtrl = obj;
    IOService *svc = reinterpret_cast<IOService *>(obj);
    if (!svc->init() || !svc->attach(resources) || !svc->start(resources)) {
        printf("[BALDUR-WIFI] en0 attach/start failed\n");
        gCtrl = nullptr;
        thread_terminate(current_thread());
        return;
    }
    svc->registerService();
    printf("[BALDUR-WIFI] macOS 27.3 en0 Wi-Fi controller registered (%p)\n", (void *)obj);
    thread_terminate(current_thread());
}

}  // namespace

extern "C" {

void baldur_wifi_net_quiesce_sync(int can_wait)
{
    __atomic_store_n(&gNetQuiescing, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&gRadioReady, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&gPower, false, __ATOMIC_RELEASE);
    __atomic_store_n(&gScanning, 0u, __ATOMIC_RELEASE);
    thread_call_t call = __atomic_load_n(&gCachedScan, __ATOMIC_ACQUIRE);
    if (call) {
        if (can_wait) {
            (void)thread_call_cancel_wait(call);
        } else {
            (void)thread_call_cancel(call);
        }
    }
}

void baldur_wifi_net_quiesce(void)
{
    baldur_wifi_net_quiesce_sync(0);
}

void baldur_wifi_net_stats(uint64_t *tx_frames, uint64_t *rx_frames, uint32_t *ps_hint)
{
    if (tx_frames) *tx_frames = __atomic_load_n(&gTxFrames, __ATOMIC_RELAXED);
    if (rx_frames) *rx_frames = __atomic_load_n(&gRxFrames, __ATOMIC_RELAXED);
    if (ps_hint)   *ps_hint   = __atomic_load_n(&gPowerSaveMode, __ATOMIC_RELAXED);
}

void baldur_wifi_net_start(void)
{
    if (__atomic_load_n(&gNetQuiescing, __ATOMIC_ACQUIRE)) return;
    if (__atomic_exchange_n(&gNetStartCalled, 1u, __ATOMIC_ACQ_REL)) return;
    thread_t thread = nullptr;
    if (kernel_thread_start(wifiNetWorker, nullptr, &thread) == KERN_SUCCESS) {
        thread_deallocate(thread);
    }
}

void baldur_wifi_net_radio_ready(const uint8_t mac[6])
{
    if (__atomic_load_n(&gNetQuiescing, __ATOMIC_ACQUIRE)) return;
    baldur_wifi_net_start();
    BaldurWifiNetObj *ctrl = gCtrl;
    for (unsigned waited = 0; !ctrl && waited < 10000u; waited += 100u) {
        if (__atomic_load_n(&gNetQuiescing, __ATOMIC_ACQUIRE)) return;
        IOSleep(100);
        ctrl = gCtrl;
    }
    if (__atomic_load_n(&gNetQuiescing, __ATOMIC_ACQUIRE)) return;
    if (ctrl && mac && memcmp(mac, "\0\0\0\0\0\0", 6) != 0) {
        memcpy(ctrl->mac, mac, 6);
    }
    nw_wifi_set_events(&gNwEvents);
    if (__atomic_load_n(&gNetQuiescing, __ATOMIC_ACQUIRE)) return;
    __atomic_store_n(&gPower, true, __ATOMIC_SEQ_CST);
    __atomic_store_n(&gRadioReadyMs, continuousMs(), __ATOMIC_RELEASE);
    __atomic_store_n(&gRadioReady, 1u, __ATOMIC_RELEASE);
    if (ctrl) {
        ctrl->linkUp = 0u;
        if (ctrl->enabled) syncControllerLink(ctrl);
    }
    postDriverAvailable();
    printf("[BALDUR-WIFI] Ath12kWifi radio bound to en0 (ifnet=%s)\n",
           currentIfnet() ? "attached" : "pending");
}

/* ---- xnu-12377 IOKit MMIO & DMA helpers for BaldurWifiHw.c ---- */

uintptr_t baldur_wifi_map_mmio(uint64_t pa, size_t bytes)
{
    if (!bytes) return 0;
    const uint64_t pageBase = pa & ~4095ull;
    const uint64_t lead = pa - pageBase;
    const size_t mapLen = (bytes + static_cast<size_t>(lead) + 4095u) & ~(size_t)4095u;
    IODeviceMemory *mem = IODeviceMemory::withRange(pageBase, mapLen);
    if (!mem) return 0;
    IOMemoryMap *map = mem->map(kIOMapAnywhere | kIOMapInhibitCache);
    mem->release();
    if (!map) return 0;
    return static_cast<uintptr_t>(map->getVirtualAddress() + lead);
}

uintptr_t baldur_wifi_alloc_dma_contig(size_t bytes, int nocache, uint64_t *pa_out)
{
    if (!bytes || !pa_out) return 0;
    const uint64_t allocBytes = (static_cast<uint64_t>(bytes) + 4095ull) & ~4095ull;
    if (allocBytes == 0 || allocBytes >= ((UINT64_C(2) << 30) - 4096ull)) return 0;
    const uint64_t limit = UINT64_C(1) << 40;

    IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task,
        static_cast<IOOptionBits>(kIODirectionInOut) |
            static_cast<IOOptionBits>(kIOMemoryMapperNone) |
            static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
        static_cast<mach_vm_size_t>(allocBytes),
        (limit - 1ull) & ~UINT64_C(4095));
    if (!desc) return 0;
    if (desc->prepare() != kIOReturnSuccess) {
        desc->release();
        return 0;
    }
    IOByteCount segLen = 0, tailLen = 0;
    const addr64_t first = desc->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
    const addr64_t last = desc->getPhysicalSegment(
        static_cast<IOByteCount>(allocBytes - 4096ull), &tailLen, kIOMemoryMapperNone);
    void *virt = desc->getBytesNoCopy();
    if (!first || (first & 4095ull) || !virt || (reinterpret_cast<uintptr_t>(virt) & 4095ull) ||
        last != first + allocBytes - 4096ull || first >= limit || allocBytes > limit - first) {
        (void)desc->complete();
        desc->release();
        return 0;
    }
    bzero(virt, static_cast<size_t>(allocBytes));
    flush_dcache64(static_cast<addr64_t>(first), static_cast<unsigned>(allocBytes), TRUE);
    __asm__ volatile("dsb sy" ::: "memory");

    uintptr_t outVa = reinterpret_cast<uintptr_t>(virt);
    if (nocache) {
        IOMemoryMap *ncMap = desc->createMappingInTask(
            kernel_task, 0, kIOMapAnywhere | kIOMapWriteCombineCache);
        if (!ncMap) {
            (void)desc->complete();
            desc->release();
            return 0;
        }
        outVa = static_cast<uintptr_t>(ncMap->getVirtualAddress());
    }
    *pa_out = static_cast<uint64_t>(first);
    return outVa;
}

uintptr_t baldur_wifi_alloc_dma_pages(size_t bytes, int nocache, uint64_t *pa_pages,
                                      unsigned max_pages, unsigned *out_pages)
{
    if (!bytes || !pa_pages || !out_pages) return 0;
    const uint64_t allocBytes = (static_cast<uint64_t>(bytes) + 4095ull) & ~4095ull;
    const unsigned npages = static_cast<unsigned>(allocBytes / 4096ull);
    if (npages == 0 || npages > max_pages) return 0;
    const uint64_t limit = UINT64_C(1) << 40;

    IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task,
        static_cast<IOOptionBits>(kIODirectionInOut) |
            static_cast<IOOptionBits>(kIOMemoryMapperNone),
        static_cast<mach_vm_size_t>(allocBytes),
        (limit - 1ull) & ~UINT64_C(4095));
    if (!desc) return 0;
    if (desc->prepare() != kIOReturnSuccess) {
        desc->release();
        return 0;
    }
    void *virt = desc->getBytesNoCopy();
    if (!virt || (reinterpret_cast<uintptr_t>(virt) & 4095ull)) {
        (void)desc->complete();
        desc->release();
        return 0;
    }
    bzero(virt, static_cast<size_t>(allocBytes));

    unsigned p = 0;
    while (p < npages) {
        IOByteCount segLen = 0;
        const addr64_t pa = desc->getPhysicalSegment(
            static_cast<IOByteCount>(static_cast<uint64_t>(p) * 4096ull), &segLen, kIOMemoryMapperNone);
        if (!pa || (pa & 4095ull) || pa >= limit || segLen < 4096u || (segLen & 4095u)) {
            (void)desc->complete();
            desc->release();
            return 0;
        }
        unsigned runPages = static_cast<unsigned>(segLen / 4096u);
        if (runPages > npages - p) runPages = npages - p;
        flush_dcache64(pa, runPages * 4096u, TRUE);
        for (unsigned k = 0; k < runPages; ++k) {
            pa_pages[p + k] = static_cast<uint64_t>(pa) + static_cast<uint64_t>(k) * 4096ull;
        }
        p += runPages;
    }
    __asm__ volatile("dsb sy" ::: "memory");

    uintptr_t outVa = reinterpret_cast<uintptr_t>(virt);
    if (nocache) {
        IOMemoryMap *ncMap = desc->createMappingInTask(
            kernel_task, 0, kIOMapAnywhere | kIOMapWriteCombineCache);
        if (!ncMap) {
            (void)desc->complete();
            desc->release();
            return 0;
        }
        outVa = static_cast<uintptr_t>(ncMap->getVirtualAddress());
    }
    *out_pages = npages;
    return outVa;
}

}  // extern "C"
