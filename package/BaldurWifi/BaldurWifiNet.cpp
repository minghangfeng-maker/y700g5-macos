// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * BALDUR (TB323FU / SM8850P) macOS 27.3 (26C5035r) native Wi-Fi en0 interface
 * backed by the official UniXNU/Ath12kWifi stack (include/nw_abi.h):
 *   - Runtime-adopted IOEthernetController + IOEthernetInterface (zero
 *     IONetworkingFamily link symbols, zero IO80211Family metaclass collision)
 *   - IFNET_SUBFAMILY_WIFI (3), IOClassNameOverride = IO80211Controller /
 *     IO80211Interface, NativeSandboxGrantProcess = airportd,sharingd,wifivelocityd
 *   - BaldurWifiUserClient (CoreWiFi / airportd selectors 0/1/5/6/7)
 *   - macOS 27.3 Apple80211 protocol handler (2280-byte scan results with 0x8d0
 *     continuous-time timestamp, 0x2720-byte CHANNELS_INFO, 23-byte card
 *     capabilities with WPA2 + MFP + WPA3-SAE + named-scan + scan-done bits,
 *     592/656-byte ASSOCIATE with WPA2 PBKDF2-SHA1 & WPA3-SAE auto-detection,
 *     540-byte macOS 27.3 ASSOC_DONE event, DRIVER_AVAILABLE 0xf8-byte +
 *     POWER_CHANGED 24-byte + LINK_CHANGED 32-byte BSD kernel events)
 *   - xnu-12377 IOKit MMIO & DMA allocation helpers for BaldurWifiHw.c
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
#include <pexpert/pexpert.h>
#include <ptrauth.h>
#include <stdint.h>
#include <string.h>
#include <sys/errno.h>
#include <sys/kern_event.h>
#include <sys/kpi_mbuf.h>
#include <sys/proc.h>
#include <sys/sockio.h>

#include "BaldurWifi.h"
#include "BaldurWifiPbkdf2.h"
#include "BaldurWifiSlots.h"
#include "nw_abi.h"

extern kmod_info_t g_kernel_kmod_info;
extern "C" void baldur_wifi_net_uc_meta_init(void) __asm__("__GLOBAL__sub_I_BaldurWifiNet.cpp");
extern "C" int baldur_kev_post_msg(struct kev_msg *) __asm__("_kev_post_msg");
extern "C" errno_t ifnet_set_link_quality(ifnet_t interface, int quality);

namespace {

constexpr uint16_t kMetaClassBaseDiversity = 0xcda1;
constexpr unsigned long kSiocSa80211 = 0x802869c8UL;
constexpr unsigned long kSiocGa80211 = 0xc02869c9UL;
constexpr uint32_t kUcSetCmd = 0x802869c8u;
constexpr uint32_t kUcGetCmd = 0xc02869c9u;

/* IOEthernetController slots (26C5035r net-ether-26C5035r.json). */
constexpr unsigned kSlotGetMetaClass     = 7;
constexpr unsigned kSlotStart            = 190;
constexpr unsigned kSlotStop             = 191;
constexpr unsigned kSlotNewUserClient    = 245;
constexpr unsigned kSlotOutputPacket     = 273;
constexpr unsigned kSlotGetFeatures      = 274;
constexpr unsigned kSlotAllocatePacket   = 299;
constexpr unsigned kSlotFreePacket       = 303;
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
constexpr unsigned kIfaceSlotInputPacket   = 277;
constexpr unsigned kIfaceSlotGetNamePrefix = 282;
constexpr unsigned kIfaceSlotGetUnitNumber = 289;
constexpr unsigned kIfaceSlotPerformCmd    = 306;
constexpr unsigned kIfaceSlotGetIfnet      = 307;
constexpr unsigned kIfaceSlotAttachDLL     = 314;

constexpr uint32_t kUcSmallReqAt = 0x3c08u;
constexpr uint32_t kUcLargeReqAt = 0x3c008u;
constexpr uint32_t kUcDataAt     = 0x08u;

constexpr uint32_t kIONetworkFeatureNoBSDWait = 0x00000001u;
constexpr uint32_t kIONetworkLinkValid        = 0x00000001u;
constexpr uint32_t kIONetworkLinkActive       = 0x00000002u;
constexpr uint32_t kIOReturnOutputSuccess     = 0x00000000u;
constexpr uint32_t kIOMediumIEEE80211Auto     = 0x00000080u; /* IFM_IEEE80211 | IFM_AUTO */
constexpr uint64_t kLinkBaud                  = 866000000ULL;

/* macOS 27.3 Apple80211 wire structures. */
struct AppleRequest {
    char interface[16];
    int32_t type, value;
    uint32_t length;
    uint32_t pad;
    uint64_t data;
};
static_assert(sizeof(AppleRequest) == 40 && offsetof(AppleRequest, data) == 32,
              "Apple80211 ioctl envelope");

struct AppleChannel {
    uint32_t version, channel, flags;
};
struct AppleChannels {
    uint32_t version, count;
    AppleChannel channels[401];
    uint32_t unused;
};
static_assert(sizeof(AppleChannels) == 4824, "AppleChannels");

constexpr uint32_t kChannelsInfoBytes = 0x2720u;
constexpr uint32_t kScanResultBytes27 = 2280u;
constexpr uint32_t kScanResultTimestampAt = 0x8d0u;

struct AppleScanResultHead {
    uint32_t version;           /* 0x00 */
    AppleChannel channel;       /* 0x04 */
    uint16_t noise_known;       /* 0x10 */
    int16_t noise, snr, rssi;   /* 0x12 0x14 0x16 */
    uint16_t beacon_interval;   /* 0x18 */
    uint16_t capability;        /* 0x1a */
    uint8_t bssid[6];           /* 0x1c */
    uint8_t rate_count, unused0;/* 0x22 */
    uint32_t rates[15];         /* 0x24 */
    uint8_t ssid_bytes;         /* 0x60 */
    uint8_t ssid[32];           /* 0x61 */
    uint8_t unused1[3];
    uint32_t age_ms;            /* 0x84 */
    uint8_t flags, unused2;     /* 0x88 */
    uint16_t ie_bytes;          /* 0x8a */
};
static_assert(sizeof(AppleScanResultHead) == 0x8c, "AppleScanResultHead");

struct AppleJoinLegacy {
    uint32_t version;
    uint16_t mode, auth_lower, auth_upper, unused0;
    uint32_t ssid_bytes;
    uint8_t ssid[32], bssid[6], unused1[2];
    uint32_t key_version, key_bytes, key_cipher;
    uint16_t key_flags, key_index;
    uint8_t key[64];
};
struct AppleJoin27 {
    uint32_t version;
    uint16_t mode, unused0;
    uint32_t auth_lower, auth_upper;
    uint32_t ssid_bytes;
    uint8_t ssid[32], bssid[6], unused1[2];
    uint32_t key_version, key_bytes, key_cipher;
    uint16_t key_flags, key_index;
    uint8_t key[64];
};
struct AppleLinkEvent {
    uint8_t down, unused0[3];
    int32_t rssi;
    uint16_t snr, noise;
    uint8_t unused1[4], involuntary, unused2[3];
    uint32_t reason, subreason;
    uint8_t unused3[4];
};
struct ApplePower {
    uint32_t version, radios, state[4];
};
struct AppleDriverAvail {
    uint32_t version, flags, available, unused0, reason, subreason;
    uint8_t unused1[0xf8 - 24];
};
struct AppleAssocEvent27 {
    uint8_t attempts[10][52];
    uint32_t reserved[2], reason, result, has_result;
};
static_assert(sizeof(AppleJoinLegacy) == 0x88 && offsetof(AppleJoinLegacy, key) == 0x48, "JoinLegacy");
static_assert(sizeof(AppleJoin27) == 0x8c && offsetof(AppleJoin27, key) == 0x4c, "Join27");
static_assert(sizeof(AppleLinkEvent) == 32, "AppleLinkEvent");
static_assert(sizeof(ApplePower) == 24, "ApplePower");
static_assert(sizeof(AppleDriverAvail) == 0xf8, "AppleDriverAvail");
static_assert(sizeof(AppleAssocEvent27) == 540 && offsetof(AppleAssocEvent27, result) == 0x214 &&
              offsetof(AppleAssocEvent27, has_result) == 0x218, "AppleAssocEvent27");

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

constexpr uint16_t kBaseChannelFreqs[] = {
    /* 2.4 GHz 1..13 */
    2412, 2417, 2422, 2427, 2432, 2437, 2442, 2447, 2452, 2457, 2462, 2467, 2472,
    /* 5 GHz UNII-1 (36..48) */
    5180, 5200, 5220, 5240,
    /* 5 GHz UNII-2A DFS (52..64) */
    5260, 5280, 5300, 5320,
    /* 5 GHz UNII-2C DFS (100..144) */
    5500, 5520, 5540, 5560, 5580, 5600, 5620, 5640, 5660, 5680, 5700, 5720,
    /* 5 GHz UNII-3 (149..165) */
    5745, 5765, 5785, 5805, 5825,
};

/* ---- Runtime-adopted IOEthernetController / IOEthernetInterface ---- */

struct BaldurWifiNetObj {
    uint8_t familyStorage[BALDUR_WIFI_INSTANCE_SIZE];
    IOService *iface;
    const void *medium;
    uint8_t mac[6];
    uint8_t enabled;
    uint8_t linkUp;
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

/* ---- Ath12kWifi + Apple80211 shared state ---- */

LCK_GRP_DECLARE(gNetGroup, "baldur-wifi-net");
LCK_MTX_DECLARE(gAppleLock, &gNetGroup);

volatile uint32_t gRadioReady = 0;
uint64_t gRadioReadyNs = 0;
unsigned gSoftPower = 1;
bool gLinkSuppressed = false;
bool gKeyed = false;
bool gAssocModern = false;
bool gJoinPending = false;
int gAssocResult = kAssocPending;
unsigned gResultNext = 0;
unsigned gResultGen = 0;
int gDriverAvailPosted = -1;
AppleLinkEvent gLastLinkEvent = {};
unsigned gIocLogCount = 0;
uint32_t gRxFrames = 0;
uint32_t gTxFrames = 0;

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

void eraseMem(void *p, size_t n)
{
    volatile uint8_t *v = static_cast<volatile uint8_t *>(p);
    while (n--) *v++ = 0;
}

void post80211Event(uint32_t code, const void *payload, uint32_t payloadLen)
{
    char ifName[16] = "en0";
    BaldurWifiNetObj *ctrl = gCtrl;
    if (ctrl && ctrl->ifName[0]) {
        strlcpy(ifName, ctrl->ifName, sizeof(ifName));
    }
    struct kev_msg msg = {};
    msg.vendor_code = KEV_VENDOR_APPLE;
    msg.kev_class = 6;     /* KEV_IEEE80211_CLASS */
    msg.kev_subclass = 1;
    msg.event_code = code;
    msg.dv[0].data_ptr = ifName;
    msg.dv[0].data_length = sizeof(ifName);
    if (payload && payloadLen) {
        msg.dv[1].data_ptr = const_cast<void *>(payload);
        msg.dv[1].data_length = payloadLen;
    }
    (void)baldur_kev_post_msg(&msg);
}

void postPowerEvent(unsigned powered)
{
    ApplePower p = {1u, 1u, {powered ? 1u : 0u, 0u, 0u, 0u}};
    post80211Event(kEvPowerChanged, &p, sizeof(p));
}

void postDriverAvailable(bool avail, bool force = false)
{
    const int want = avail ? 1 : 0;
    lck_mtx_lock(&gAppleLock);
    const bool changed = force || (gDriverAvailPosted != want);
    gDriverAvailPosted = want;
    lck_mtx_unlock(&gAppleLock);
    if (!changed) return;
    AppleDriverAvail rec = {};
    rec.version = 1u;
    rec.available = avail ? 1u : 0u;
    post80211Event(kEvDriverAvailable, &rec, sizeof(rec));
}

void applyLink(BaldurWifiNetObj *obj, bool up, int rssi)
{
    if (!obj || !gLiveFamilyVtable) return;
    typedef bool (*SetLinkFn)(void *, uint32_t, const void *, uint64_t, void *);
    SetLinkFn setLink = familySlot<SetLinkFn>(kSlotSetLinkStatus);
    if (up) {
        setLink(obj, kIONetworkLinkValid | kIONetworkLinkActive, obj->medium, kLinkBaud, nullptr);
    } else {
        setLink(obj, kIONetworkLinkValid, nullptr, 0ULL, nullptr);
    }
    if (obj->iface && gLiveIfaceVtable) {
        typedef ifnet_t (*GetIfnetFn)(const void *);
        ifnet_t ifp = ifaceSlot<GetIfnetFn>(kIfaceSlotGetIfnet)(obj->iface);
        if (ifp) {
            const int lqm = !up ? -2 : (!rssi || rssi >= -75) ? 100 : (rssi >= -82 ? 50 : 20);
            (void)ifnet_set_link_quality(ifp, lqm);
        }
    }
}

void postLinkState(bool up, int rssi, bool involuntary, uint32_t reason)
{
    BaldurWifiNetObj *ctrl = gCtrl;
    if (ctrl) {
        ctrl->linkUp = up ? 1u : 0u;
        if (ctrl->enabled) applyLink(ctrl, up, rssi);
    }
    AppleLinkEvent ev = {};
    ev.down = up ? 0u : 1u;
    ev.rssi = up ? rssi : 0;
    ev.noise = static_cast<uint16_t>(-95);
    ev.snr = (up && rssi > -95) ? static_cast<uint16_t>(rssi + 95) : 0u;
    ev.involuntary = (!up && involuntary) ? 1u : 0u;
    ev.reason = (!up && involuntary) ? reason : 0u;
    lck_mtx_lock(&gAppleLock);
    gLastLinkEvent = ev;
    lck_mtx_unlock(&gAppleLock);

    post80211Event(kEvSsidChanged, nullptr, 0);
    post80211Event(kEvBssidChanged, nullptr, 0);
    post80211Event(kEvLinkChanged, &ev, sizeof(ev));
}

void postAssocResult(void)
{
    lck_mtx_lock(&gAppleLock);
    const bool modern = gAssocModern;
    const int res = gAssocResult;
    lck_mtx_unlock(&gAppleLock);
    if (modern) {
        AppleAssocEvent27 ev = {};
        ev.result = static_cast<uint32_t>(res);
        ev.has_result = 1u;
        if (__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE)) {
            nw_wifi_status st = {};
            nw_wifi_status_get(&st);
            memcpy(ev.attempts[0], st.bssid, 6);
        }
        post80211Event(kEvAssocDone, &ev, sizeof(ev));
    } else {
        post80211Event(kEvAssocDone, nullptr, 0);
    }
}

void visibleStatus(nw_wifi_status &st)
{
    memset(&st, 0, sizeof(st));
    if (!__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE)) return;
    nw_wifi_status_get(&st);
    lck_mtx_lock(&gAppleLock);
    const bool hide = (!gSoftPower || gLinkSuppressed);
    lck_mtx_unlock(&gAppleLock);
    if (hide) {
        st.state = NW_STA_IDLE;
        st.ssid_len = 0;
        memset(st.ssid, 0, sizeof(st.ssid));
        memset(st.bssid, 0, sizeof(st.bssid));
        st.freq_mhz = 0;
        st.signal_dbm = 0;
    }
}

/* ---- Ath12kWifi event callbacks (invoked on BaldurAth12kRuntime worker thread) ---- */

void nwOnScanDone(void)
{
    lck_mtx_lock(&gAppleLock);
    gResultNext = 0;
    gResultGen++;
    lck_mtx_unlock(&gAppleLock);
    printf("[BALDUR-WIFI] scan done: bss=%d\n", nw_wifi_bss_count());
    post80211Event(kEvScanDone, nullptr, 0);
}

void nwOnConnectDone(int result)
{
    lck_mtx_lock(&gAppleLock);
    const bool ignore = (!gSoftPower || gLinkSuppressed);
    lck_mtx_unlock(&gAppleLock);
    if (ignore) return;

    nw_wifi_status st = {};
    nw_wifi_status_get(&st);
    if (result == NW_RES_OK && st.state != NW_STA_UP) return;

    const int mapped = (result == NW_RES_OK)      ? kAssocOk :
                       (result == NW_RES_BAD_KEY) ? kAssocBadKey :
                       (result == NW_RES_TIMEOUT) ? kAssocTimeout : kAssocFailed;
    lck_mtx_lock(&gAppleLock);
    gAssocResult = mapped;
    const bool pending = gJoinPending;
    gJoinPending = false;
    lck_mtx_unlock(&gAppleLock);

    printf("[BALDUR-WIFI] join finished: nw_res=%d -> a80211=%d freq=%u rssi=%d\n",
           result, mapped, st.freq_mhz, static_cast<int>(st.signal_dbm));
    postLinkState(result == NW_RES_OK, st.signal_dbm, false, 0);
    if (pending) postAssocResult();
}

void nwOnLinkLost(int reason)
{
    printf("[BALDUR-WIFI] link lost: reason=%d\n", reason);
    lck_mtx_lock(&gAppleLock);
    gAssocResult = kAssocFailed;
    gJoinPending = false;
    lck_mtx_unlock(&gAppleLock);
    postLinkState(false, 0, true, static_cast<uint32_t>(reason > 0 ? reason : 4));
}

void nwOnLinkUpdate(const nw_wifi_status *st)
{
    if (!st || st->state != NW_STA_UP || st->signal_dbm >= 0) return;
    lck_mtx_lock(&gAppleLock);
    const bool ok = (gSoftPower != 0u && !gLinkSuppressed);
    lck_mtx_unlock(&gAppleLock);
    if (!ok) return;
    AppleLinkEvent ev = {};
    ev.rssi = st->signal_dbm;
    ev.noise = static_cast<uint16_t>(-95);
    ev.snr = (st->signal_dbm > -95) ? static_cast<uint16_t>(st->signal_dbm + 95) : 0u;
    lck_mtx_lock(&gAppleLock);
    gLastLinkEvent = ev;
    lck_mtx_unlock(&gAppleLock);
    post80211Event(kEvLinkChanged, &ev, sizeof(ev));
}

void nwOnRxPacket(void *context, size_t length, nw_packet_reader reader)
{
    BaldurWifiNetObj *ctrl = gCtrl;
    if (!ctrl || !ctrl->iface || !gLiveFamilyVtable || !gLiveIfaceVtable ||
        length < 14u || length > 2048u) {
        return;
    }
    typedef mbuf_t (*AllocPktFn)(void *, uint32_t);
    mbuf_t m = familySlot<AllocPktFn>(kSlotAllocatePacket)(ctrl, static_cast<uint32_t>(length));
    if (!m) return;

    size_t done = 0;
    for (mbuf_t n = m; n && done < length; n = mbuf_next(n)) {
        const size_t cap = mbuf_maxlen(n) - mbuf_leadingspace(n);
        const size_t take = (length - done < cap) ? (length - done) : cap;
        if (reader(context, done, mbuf_data(n), take) != 0) {
            mbuf_freem(m);
            return;
        }
        mbuf_setlen(n, take);
        done += take;
    }
    if (done != length) {
        mbuf_freem(m);
        return;
    }
    mbuf_pkthdr_setlen(m, length);
    __atomic_fetch_add(&gRxFrames, 1u, __ATOMIC_RELAXED);
    typedef uint32_t (*InputPktFn)(void *, mbuf_t, uint32_t, IOOptionBits, void *);
    (void)ifaceSlot<InputPktFn>(kIfaceSlotInputPacket)(
        ctrl->iface, m, static_cast<uint32_t>(length), 0, nullptr);
}

int flatPacketReader(void *context, size_t offset, void *destination, size_t length)
{
    memcpy(destination, static_cast<const uint8_t *>(context) + offset, length);
    return 0;
}

void nwOnRxFlat(const uint8_t *eth, size_t length)
{
    nwOnRxPacket(const_cast<uint8_t *>(eth), length, flatPacketReader);
}

void nwOnRxFlush(void) {}

const struct nw_wifi_events gNwEvents = {
    nwOnScanDone,
    nwOnConnectDone,
    nwOnLinkLost,
    nwOnRxFlat,
    nwOnRxFlush,
    nwOnRxPacket,
    nwOnLinkUpdate,
    nullptr,
};

/* ---- Unified CopyIn / CopyOut for BSD ioctl + IOUserClient ---- */

struct IoOps {
    void *ctx;
    int (*in)(void *ctx, uint64_t from, void *to, uint32_t len);
    int (*out)(void *ctx, const void *from, uint64_t to, uint32_t len);
};

int bsdCopyIn(void *, uint64_t from, void *to, uint32_t len) { return copyin(from, to, len); }
int bsdCopyOut(void *, const void *from, uint64_t to, uint32_t len) { return copyout(from, to, len); }

struct UcCopyCtx {
    const uint8_t *inBase = nullptr;
    uint32_t inBytes = 0;
    uint8_t *outBase = nullptr;
    uint32_t outBytes = 0;
    IOMemoryDescriptor *outDesc = nullptr;
    uint32_t outDescBytes = 0;
    uint64_t outDescToken = 0;
    bool inlineIn = false;
};

int ucCopyIn(void *ctx, uint64_t from, void *to, uint32_t len)
{
    UcCopyCtx *c = static_cast<UcCopyCtx *>(ctx);
    if (c && c->inlineIn && c->inBase) {
        const uint64_t base = reinterpret_cast<uint64_t>(c->inBase);
        if (from >= base && from - base <= c->inBytes && len <= c->inBytes - (from - base)) {
            memcpy(to, reinterpret_cast<const void *>(from), len);
            return 0;
        }
    }
    return copyin(from, to, len);
}

int ucCopyOut(void *ctx, const void *from, uint64_t to, uint32_t len)
{
    UcCopyCtx *c = static_cast<UcCopyCtx *>(ctx);
    if (c && c->outDesc && c->outDescToken && to >= c->outDescToken) {
        const uint64_t off = to - c->outDescToken;
        if (off <= c->outDescBytes && len <= c->outDescBytes - off) {
            return (c->outDesc->writeBytes(off, from, len) == len) ? 0 : EFAULT;
        }
        return EFAULT;
    }
    if (c && c->outBase) {
        const uint64_t base = reinterpret_cast<uint64_t>(c->outBase);
        if (to >= base && to - base <= c->outBytes && len <= c->outBytes - (to - base)) {
            memcpy(reinterpret_cast<void *>(to), from, len);
            return 0;
        }
    }
    return copyout(from, to, len);
}

/* ---- macOS 27.3 Apple80211 protocol implementation ---- */

int giveExact(AppleRequest *r, const IoOps &io, const void *src, size_t bytes)
{
    if (r->length < bytes) {
        r->length = static_cast<uint32_t>(bytes);
        return EMSGSIZE;
    }
    if (!r->data && bytes) return EFAULT;
    return bytes ? io.out(io.ctx, src, r->data, static_cast<uint32_t>(bytes)) : 0;
}

int giveTrunc(AppleRequest *r, const IoOps &io, const void *src, size_t bytes)
{
    if (!r->length || !r->data) return EINVAL;
    size_t n = r->length < bytes ? r->length : bytes;
    return io.out(io.ctx, src, r->data, static_cast<uint32_t>(n));
}

int giveVal(AppleRequest *r, const IoOps &io, uint32_t v)
{
    if (!r->length || !r->data) {
        r->value = static_cast<int32_t>(v);
        return 0;
    }
    if (r->length == sizeof(uint32_t)) {
        return io.out(io.ctx, &v, r->data, sizeof(v));
    }
    uint32_t w[2] = {1u, v};
    size_t n = r->length < sizeof(w) ? r->length : sizeof(w);
    return io.out(io.ctx, w, r->data, static_cast<uint32_t>(n));
}

bool isRadarMhz(uint32_t mhz)
{
    return (mhz >= 5260u && mhz <= 5320u) || (mhz >= 5500u && mhz <= 5720u);
}

AppleChannel makeChannel(uint32_t frequency)
{
    const uint32_t ch = (frequency == 2484u) ? 14u :
                        (frequency < 2500u)  ? (frequency - 2407u) / 5u :
                                               (frequency - 5000u) / 5u;
    const uint32_t cf = 2u | (frequency < 2500u ? 8u : 16u) | (isRadarMhz(frequency) ? 0x100u : 0x80u);
    return {1u, ch, cf};
}

unsigned collectChannels(uint32_t mhz[400])
{
    unsigned n = 0;
    for (uint16_t f : kBaseChannelFreqs) mhz[n++] = f;
    if (__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE)) {
        const int bssCount = nw_wifi_bss_count();
        for (int i = 0; i < bssCount && n < 400u; ++i) {
            nw_bss_info b = {};
            if (nw_wifi_bss_get(i, &b) != 0 || b.freq_mhz < 2400u || b.freq_mhz > 5900u) continue;
            bool seen = false;
            for (unsigned k = 0; k < n; ++k) {
                if (mhz[k] == b.freq_mhz) { seen = true; break; }
            }
            if (!seen) mhz[n++] = b.freq_mhz;
        }
    }
    return n;
}

void detectCountry(char cc[3])
{
    cc[0] = 'U'; cc[1] = 'S'; cc[2] = '\0';
    if (!__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE)) return;
    int best = -200;
    const int n = nw_wifi_bss_count();
    for (int i = 0; i < n; ++i) {
        nw_bss_info b = {};
        if (nw_wifi_bss_get(i, &b) != 0 || b.signal_dbm <= best) continue;
        const size_t ieLen = b.ie_len <= sizeof(b.ie) ? b.ie_len : sizeof(b.ie);
        for (size_t o = 0; o + 2 <= ieLen && o + 2 + b.ie[o + 1] <= ieLen; o += 2 + b.ie[o + 1]) {
            if (b.ie[o] == 7 && b.ie[o + 1] >= 2 &&
                b.ie[o + 2] >= 'A' && b.ie[o + 2] <= 'Z' &&
                b.ie[o + 3] >= 'A' && b.ie[o + 3] <= 'Z') {
                cc[0] = static_cast<char>(b.ie[o + 2]);
                cc[1] = static_cast<char>(b.ie[o + 3]);
                best = b.signal_dbm;
                break;
            }
        }
    }
}

int emitScanResult(AppleRequest *r, const IoOps &io, const nw_bss_info *b)
{
    if (r->length < sizeof(AppleScanResultHead) || !r->data) return EINVAL;
    const uint32_t recSize = (r->length >= kScanResultBytes27) ? kScanResultBytes27 : 1164u;
    const uint32_t outLen = (r->length < recSize) ? r->length : recSize;

    uint8_t *buf = static_cast<uint8_t *>(IOMallocZeroData(recSize));
    if (!buf) return ENOMEM;

    const uint32_t maxRoom = (recSize >= kScanResultBytes27) ? 2048u : 1024u;
    AppleScanResultHead *h = reinterpret_cast<AppleScanResultHead *>(buf);
    h->version = 1u;
    h->channel = makeChannel(b->freq_mhz ? b->freq_mhz : 2412u);
    h->noise_known = 1u;
    h->noise = -95;
    h->rssi = static_cast<int16_t>(b->signal_dbm);
    h->snr = static_cast<int16_t>(b->signal_dbm + 95);
    h->beacon_interval = b->beacon_int ? b->beacon_int : 100u;
    h->capability = b->caps ? b->caps : 0x0011u;
    memcpy(h->bssid, b->bssid, 6);
    h->ssid_bytes = static_cast<uint8_t>(b->ssid_len <= 32u ? b->ssid_len : 32u);
    memcpy(h->ssid, b->ssid, h->ssid_bytes);

    uint32_t ieCopy = b->ie_len;
    if (ieCopy > sizeof(b->ie)) ieCopy = sizeof(b->ie);
    if (ieCopy > maxRoom) ieCopy = 0;
    h->ie_bytes = static_cast<uint16_t>(ieCopy);
    if (ieCopy) memcpy(buf + sizeof(AppleScanResultHead), b->ie, ieCopy);
    h->age_ms = b->age_ms;

    for (unsigned off = 0; off + 2 <= ieCopy && b->ie[off + 1] <= ieCopy - off - 2;) {
        unsigned n = b->ie[off + 1];
        if (b->ie[off] == 1 || b->ie[off] == 50) {
            for (unsigned i = 0; i < n && h->rate_count < 15u; i++) {
                unsigned rate = (b->ie[off + 2 + i] & 127u) / 2u;
                if (rate && rate <= 54u) h->rates[h->rate_count++] = rate;
            }
        }
        off += n + 2;
    }

    if (recSize >= kScanResultBytes27) {
        uint64_t nowContNs = 0;
        absolutetime_to_nanoseconds(mach_continuous_time(), &nowContNs);
        const uint64_t ageNs = static_cast<uint64_t>(b->age_ms) * 1000000ull;
        const uint64_t tsNs = (nowContNs > ageNs) ? (nowContNs - ageNs) : nowContNs;
        memcpy(buf + kScanResultTimestampAt, &tsNs, sizeof(tsNs));
    }

    r->length = outLen;
    const int err = io.out(io.ctx, buf, r->data, outLen);
    IOFreeData(buf, recSize);
    return err;
}

bool bssWantsRawPassphrase(const uint8_t *ssid, uint8_t ssidLen, const uint8_t *bssid, bool hasBssid)
{
    if (!__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE)) return true;
    const int count = nw_wifi_bss_count();
    bool matched = false;
    auto hasSaeAkm = [](const uint8_t *ie, size_t ieLen) -> bool {
        size_t pos = 0;
        while (pos + 2 <= ieLen) {
            const uint8_t id = ie[pos];
            const size_t elen = ie[pos + 1];
            if (pos + 2 + elen > ieLen) break;
            if (id == 48 && elen >= 8) {
                const uint8_t *p = ie + pos + 2;
                const uint16_t pc = static_cast<uint16_t>(p[6] | (p[7] << 8));
                size_t off = 8u + static_cast<size_t>(pc) * 4u;
                if (off + 2u <= elen) {
                    const uint16_t ac = static_cast<uint16_t>(p[off] | (p[off + 1] << 8));
                    off += 2u;
                    for (uint16_t k = 0; k < ac && off + 4u <= elen; ++k, off += 4u) {
                        if (p[off] == 0x00 && p[off + 1] == 0x0f && p[off + 2] == 0xac &&
                            (p[off + 3] == 8 || p[off + 3] == 9 || p[off + 3] == 24)) {
                            return true;
                        }
                    }
                }
            }
            pos += 2 + elen;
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

void disconnectUser(void)
{
    lck_mtx_lock(&gAppleLock);
    const bool pending = gJoinPending;
    gJoinPending = false;
    gLinkSuppressed = true;
    gAssocResult = kAssocFailed;
    lck_mtx_unlock(&gAppleLock);
    if (__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE)) {
        nw_wifi_disconnect();
        baldur_wifi_runtime_wake();
    }
    postLinkState(false, 0, false, 0);
    if (pending) postAssocResult();
}

int drainDisconnect(void)
{
    disconnectUser();
    if (!__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE)) return 0;
    for (unsigned waited = 0; waited < 2000u; waited += 10u) {
        nw_wifi_status cur = {};
        nw_wifi_status_get(&cur);
        if (cur.state < NW_STA_AUTH) return 0;
        IOSleep(10);
    }
    return ETIMEDOUT;
}

int apple80211Get(AppleRequest *r, const IoOps &io)
{
    nw_wifi_status st = {};
    visibleStatus(st);
    const bool ready = (__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE) != 0u);
    lck_mtx_lock(&gAppleLock);
    const unsigned softOn = gSoftPower;
    const int assocRes = gAssocResult;
    const bool keyed = gKeyed;
    lck_mtx_unlock(&gAppleLock);
    /* Report soft power (default ON) even while Ath12kWifi is still loading firmware so
     * airportd never persists OFF during boot before the radio comes online. */
    const unsigned powered = softOn ? 1u : 0u;

    switch (r->type) {
    case 43: /* DRIVER_VERSION */
    case 44: /* HARDWARE_VERSION */
    case 23: /* STATUS_DEV_NAME */ {
        static const char name[384] = "BaldurWifi 2.0 (Ath12kWifi WCN7860)";
        return giveTrunc(r, io, name, sizeof(name));
    }
    case 12: /* CARD_CAPABILITIES (23-byte macOS 27.3 bitmap) */ {
        uint8_t caps[23] = {};
        /* TKIP(1), AES(2), AES-CCM(3), PM(6), ShortSlot(9), ShortPreamble(10),
         * WPA(13), WPA2(14), ShortGI20(17), TSN(19), NamedScan(22), DualBand(29),
         * ScanDoneEvent(46), MFP(48), WPA3-SAE(75). */
        static const uint8_t bits[] = {1, 2, 3, 6, 9, 10, 13, 14, 17, 19, 22, 29, 46, 48, 75};
        for (uint8_t bit : bits) {
            caps[bit / 8u] |= static_cast<uint8_t>(1u << (bit % 8u));
        }
        if (!r->data) return EFAULT;
        const uint32_t n = (r->length < sizeof(caps)) ? r->length : static_cast<uint32_t>(sizeof(caps));
        r->length = static_cast<uint32_t>(sizeof(caps));
        return n ? io.out(io.ctx, caps, r->data, n) : 0;
    }
    case 5:   return giveVal(r, io, 0u);  /* POWERSAVE */
    case 7:   return giveVal(r, io, 15u); /* TXPOWER */
    case 8:   return giveVal(r, io, (powered && st.state == NW_STA_UP) ? (st.tx_rate_100kbps ? st.tx_rate_100kbps / 10u : 54u) : 0u);
    case 28:  return giveVal(r, io, 1u);  /* LOCALE: FCC */
    case 55:  return giveVal(r, io, 0u);  /* GUARD_INTERVAL */
    case 57:  return giveVal(r, io, (powered && st.state == NW_STA_UP) ? 7u : 0u);
    case 353: return giveVal(r, io, (powered && st.state == NW_STA_UP) ? 2u : 0u);
    case 512: return giveVal(r, io, 1u);  /* INFRA_ENUMERATED */
    case 14: /* PHY_MODE */ {
        uint32_t phy[3] = {1u, 0x19fu, (powered && st.state == NW_STA_UP) ? 0x10u : 0u};
        return giveTrunc(r, io, phy, sizeof(phy));
    }
    case 15: return giveVal(r, io, 1u); /* OP_MODE: station */
    case 54: /* RADIO_INFO */ {
        uint32_t ri[2] = {1u, 1u};
        return giveTrunc(r, io, ri, sizeof(ri));
    }
    case 17: /* NOISE */ {
        struct { uint32_t version, radios, unit; int32_t each[4], all, each_ext[4], all_ext; }
            a = {1u, 1u, 0u, {-95, -95, -95, -95}, -95, {-95, -95, -95, -95}, -95};
        return giveTrunc(r, io, &a, sizeof(a));
    }
    case 19: /* POWER */ {
        ApplePower p = {1u, 1u, {powered, 0u, 0u, 0u}};
        return giveTrunc(r, io, &p, sizeof(p));
    }
    case 13: /* STATE */ {
        uint32_t mapped = 0u;
        if (powered) {
            switch (st.state) {
                case NW_STA_SCANNING: mapped = 1u; break;
                case NW_STA_AUTH:     mapped = 2u; break;
                case NW_STA_ASSOC:
                case NW_STA_KEYS:     mapped = 3u; break;
                case NW_STA_UP:       mapped = 4u; break;
                default:              mapped = 0u; break;
            }
        }
        return giveVal(r, io, mapped);
    }
    case 21: /* ASSOCIATE_RESULT */
        return giveVal(r, io, static_cast<uint32_t>(assocRes));
    case 51: /* COUNTRY_CODE */ {
        char cc[3];
        detectCountry(cc);
        if (!r->data) return EFAULT;
        const uint32_t n = (r->length < sizeof(cc)) ? r->length : static_cast<uint32_t>(sizeof(cc));
        r->length = static_cast<uint32_t>(sizeof(cc));
        return n ? io.out(io.ctx, cc, r->data, n) : 0;
    }
    case 27:  /* SUPPORTED_CHANNELS */
    case 254: /* HW_SUPPORTED_CHANNELS */
    case 207: /* CHANNELS_INFO */ {
        uint32_t mhz[400];
        const unsigned count = collectChannels(mhz);
        if (r->type == 207) {
            uint8_t *out = static_cast<uint8_t *>(IOMallocZeroData(kChannelsInfoBytes));
            if (!out) return ENOMEM;
            out[0] = 1u;
            const uint16_t cnt = static_cast<uint16_t>(count <= 400u ? count : 400u);
            out[0x0c] = static_cast<uint8_t>(cnt & 0xffu);
            out[0x0d] = static_cast<uint8_t>(cnt >> 8);
            for (unsigned i = 0; i < cnt; i++) {
                const uint32_t freq = mhz[i];
                const bool radar = isRadarMhz(freq);
                const bool is5g = freq >= 5000u;
                const bool canWide = is5g && freq != 5825u;
                AppleChannel c = makeChannel(freq);
                const uint16_t spec = static_cast<uint16_t>((is5g ? 0xd000u : 0x1000u) | (c.channel & 0xffu));
                out[0x0e + i * 2u] = static_cast<uint8_t>(spec & 0xffu);
                out[0x0e + i * 2u + 1u] = static_cast<uint8_t>(spec >> 8);
                out[0x32e + i] = static_cast<uint8_t>(c.channel);
                out[0x4be + i] = 0u; /* indoor */
                out[0x64e + i] = radar ? 1u : 0u; /* dfs */
                out[0x7de + i] = radar ? 1u : 0u; /* passive */
                out[0x96e + i] = canWide ? 1u : 0u; /* wide40 */
                out[0xafe + i] = canWide ? 1u : 0u; /* wide80 */
                memcpy(out + 0x12d0 + i * 4u, &c.flags, 4);
            }
            const int err = giveExact(r, io, out, kChannelsInfoBytes);
            IOFreeData(out, kChannelsInfoBytes);
            return err;
        }
        AppleChannels *out = static_cast<AppleChannels *>(IOMallocZeroData(sizeof(*out)));
        if (!out) return ENOMEM;
        out->version = 1u;
        out->count = count <= 401u ? count : 401u;
        for (unsigned i = 0; i < out->count; i++) {
            out->channels[i] = makeChannel(mhz[i]);
        }
        const int err = giveTrunc(r, io, out, sizeof(*out));
        IOFreeData(out, sizeof(*out));
        return err;
    }
    case 156: /* LINK_CHANGED_EVENT_DATA */ {
        AppleLinkEvent ev;
        lck_mtx_lock(&gAppleLock);
        ev = gLastLinkEvent;
        lck_mtx_unlock(&gAppleLock);
        return giveTrunc(r, io, &ev, sizeof(ev));
    }
    case 11: /* SCAN_RESULT */ {
        if (!powered || !ready) return EIO;
        const int count = nw_wifi_bss_count();
        nw_bss_info b = {};
        lck_mtx_lock(&gAppleLock);
        const unsigned index = gResultNext, gen = gResultGen;
        int err = (static_cast<int>(index) >= count) ? EIO : nw_wifi_bss_get(static_cast<int>(index), &b);
        lck_mtx_unlock(&gAppleLock);
        if (!err) err = emitScanResult(r, io, &b);
        else err = EIO;
        lck_mtx_lock(&gAppleLock);
        if (!err && gResultNext == index && gResultGen == gen) {
            gResultNext++;
        } else if (err == EIO && gResultNext == index && gResultGen == gen) {
            gResultNext = 0;
        }
        lck_mtx_unlock(&gAppleLock);
        return err;
    }
    default:
        break;
    }

    if (!powered || !ready || st.state < NW_STA_ASSOC) return ENOENT;

    switch (r->type) {
    case 1: /* SSID */ {
        int err = giveExact(r, io, st.ssid, st.ssid_len);
        if (!err) r->length = st.ssid_len;
        return err;
    }
    case 9: /* BSSID */
        return giveExact(r, io, st.bssid, 6);
    case 4: /* CHANNEL */ {
        struct { uint32_t version; AppleChannel channel; } a = {1u, makeChannel(st.freq_mhz ? st.freq_mhz : 2412u)};
        return giveTrunc(r, io, &a, sizeof(a));
    }
    case 16: /* RSSI */ {
        if (st.state != NW_STA_UP) return ENOENT;
        struct { uint32_t version, radios, unit; int32_t each[4], all, each_ext[4], all_ext; }
            a = {1u, 1u, 0u, {st.signal_dbm, -95, -95, -95}, st.signal_dbm,
                 {st.signal_dbm, -95, -95, -95}, st.signal_dbm};
        return giveTrunc(r, io, &a, sizeof(a));
    }
    case 2: /* AUTH_TYPE */ {
        uint32_t auth[4] = {1u, 1u, keyed ? 0x10u : 0u, 0u};
        return giveTrunc(r, io, auth, sizeof(auth));
    }
    case 103: /* CURRENT_NETWORK */ {
        nw_bss_info cur = {};
        bool found = false;
        const int cnt = nw_wifi_bss_count();
        for (int i = 0; i < cnt; ++i) {
            if (nw_wifi_bss_get(i, &cur) == 0 && memcmp(cur.bssid, st.bssid, 6) == 0) {
                found = true;
                break;
            }
        }
        if (!found) {
            memcpy(cur.bssid, st.bssid, 6);
            cur.ssid_len = st.ssid_len;
            memcpy(cur.ssid, st.ssid, st.ssid_len <= 32u ? st.ssid_len : 32u);
            cur.freq_mhz = st.freq_mhz;
            cur.signal_dbm = st.signal_dbm;
            cur.beacon_int = 100u;
            cur.caps = keyed ? 0x0011u : 0x0001u;
        }
        return emitScanResult(r, io, &cur);
    }
    default:
        return EOPNOTSUPP;
    }
}

int apple80211Join(const AppleRequest *r, const IoOps &io)
{
    lck_mtx_lock(&gAppleLock);
    const unsigned softOn = gSoftPower;
    lck_mtx_unlock(&gAppleLock);
    if (!softOn || !__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE)) return ENETDOWN;
    if ((r->length != 592u && r->length != 656u) || !r->data) return EINVAL;

    union {
        AppleJoinLegacy legacy;
        AppleJoin27 modern;
    } wire = {};

    const bool is27 = (r->length == 656u);
    const uint32_t copyLen = is27 ? sizeof(AppleJoin27) : sizeof(AppleJoinLegacy);
    int err = io.in(io.ctx, r->data, &wire, copyLen);
    if (err) {
        eraseMem(&wire, sizeof(wire));
        return err;
    }

    const uint32_t version   = is27 ? wire.modern.version    : wire.legacy.version;
    const uint32_t authLower = is27 ? wire.modern.auth_lower : wire.legacy.auth_lower;
    const uint32_t authUpper = is27 ? wire.modern.auth_upper : wire.legacy.auth_upper;
    const uint32_t ssidBytes = is27 ? wire.modern.ssid_bytes : wire.legacy.ssid_bytes;
    const uint8_t *ssid      = is27 ? wire.modern.ssid       : wire.legacy.ssid;
    const uint8_t *bssid     = is27 ? wire.modern.bssid      : wire.legacy.bssid;
    const uint32_t keyBytes  = is27 ? wire.modern.key_bytes  : wire.legacy.key_bytes;
    const uint32_t keyCipher = is27 ? wire.modern.key_cipher : wire.legacy.key_cipher;
    const uint8_t *key       = is27 ? wire.modern.key        : wire.legacy.key;

    printf("[BALDUR-WIFI] a80211 join len=%u ver=%u auth=%#x/%#x ssid_len=%u key_len=%u cipher=%u\n",
           r->length, version, authLower, authUpper, ssidBytes, keyBytes, keyCipher);

    char pass[65] = {};
    unsigned passLen = 0;
    bool hasBssid = false;
    bool hasKey = false;

    const bool verOk = (version == 1u) || (is27 && version == 0u && authLower == 1u);
    if (!verOk || (authLower & ~1u) || !ssidBytes || ssidBytes > 32u || keyBytes > 64u) {
        err = EINVAL;
        goto out;
    }
    if (keyBytes && !((keyCipher == 6u && keyBytes == 32u) ||
                      (keyCipher == 10u && keyBytes >= 8u && keyBytes <= 63u))) {
        err = EOPNOTSUPP;
        goto out;
    }

    hasBssid = (memcmp(bssid, "\0\0\0\0\0\0", 6) != 0);
    hasKey = (keyBytes != 0u);

    {
        nw_wifi_status cur = {};
        nw_wifi_status_get(&cur);
        if (cur.state >= NW_STA_AUTH) {
            err = drainDisconnect();
            if (err) goto out;
        }
    }

    static const char hex[] = "0123456789abcdef";
    if (hasKey && keyCipher == 6u && keyBytes == 32u) {
        for (int i = 0; i < 32; i++) {
            pass[2 * i] = hex[key[i] >> 4];
            pass[2 * i + 1] = hex[key[i] & 15u];
        }
        passLen = 64u;
    } else if (hasKey && keyCipher == 10u && keyBytes >= 8u && keyBytes <= 63u) {
        if (bssWantsRawPassphrase(ssid, static_cast<uint8_t>(ssidBytes), bssid, hasBssid)) {
            memcpy(pass, key, keyBytes);
            passLen = keyBytes;
        } else {
            uint8_t pmk[32];
            baldur_wpa2_pmk(reinterpret_cast<const char *>(key), keyBytes, ssid, ssidBytes, pmk);
            for (int i = 0; i < 32; i++) {
                pass[2 * i] = hex[pmk[i] >> 4];
                pass[2 * i + 1] = hex[pmk[i] & 15u];
            }
            eraseMem(pmk, sizeof(pmk));
            passLen = 64u;
        }
    }

    lck_mtx_lock(&gAppleLock);
    gAssocResult = kAssocPending;
    gAssocModern = is27;
    gLinkSuppressed = false;
    gKeyed = hasKey;
    gJoinPending = true;
    lck_mtx_unlock(&gAppleLock);

    {
        const int rc = nw_wifi_connect(ssid, ssidBytes, hasBssid ? bssid : nullptr,
                                       hasKey ? pass : nullptr, hasKey ? passLen : 0u);
        if (rc == 0) {
            baldur_wifi_runtime_wake();
            err = 0;
        } else {
            lck_mtx_lock(&gAppleLock);
            gAssocResult = kAssocFailed;
            gJoinPending = false;
            lck_mtx_unlock(&gAppleLock);
            err = EINVAL;
        }
    }
out:
    eraseMem(pass, sizeof(pass));
    eraseMem(&wire, sizeof(wire));
    return err;
}

int apple80211Set(const AppleRequest *r, const IoOps &io)
{
    if (r->type == 20) return apple80211Join(r, io);
    if (r->type == 22 || r->type == 29) {
        disconnectUser();
        return 0;
    }
    if (r->type == 10 || r->type == 86) {
        lck_mtx_lock(&gAppleLock);
        const unsigned softOn = gSoftPower;
        gResultNext = 0;
        gResultGen++;
        lck_mtx_unlock(&gAppleLock);
        if (!softOn) return ENETDOWN;

        uint32_t scanType = 0;
        uint32_t ssidLen = 0;
        uint8_t ssidBuf[32] = {};
        if (r->type == 10 && r->data && r->length >= 0x38u) {
            (void)io.in(io.ctx, r->data + 16u, &ssidLen, sizeof(ssidLen));
            if (ssidLen > 0u && ssidLen <= 32u) {
                (void)io.in(io.ctx, r->data + 20u, ssidBuf, ssidLen);
            } else {
                ssidLen = 0u;
            }
            (void)io.in(io.ctx, r->data + 0x34u, &scanType, sizeof(scanType));
        } else if (r->type == 86 && r->data && r->length >= 0x204u) {
            (void)io.in(io.ctx, r->data + 0x200u, &scanType, sizeof(scanType));
        }
        if (scanType == 3u && __atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE) && nw_wifi_bss_count() > 0) {
            return 0;
        }
        if (!__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE)) {
            return 0; /* radio still booting; airportd will rescan after DRIVER_AVAILABLE */
        }
        const int rc = nw_wifi_scan(ssidLen ? ssidBuf : nullptr, ssidLen);
        if (rc == 0) baldur_wifi_runtime_wake();
        return (rc == 0) ? 0 : ENETDOWN;
    }
    if (r->type == 19) {
        ApplePower p = {};
        if (r->length < 12u || !r->data) return EINVAL;
        const uint32_t n = r->length < sizeof(p) ? r->length : static_cast<uint32_t>(sizeof(p));
        int err = io.in(io.ctx, r->data, &p, n);
        if (err) return err;
        if (p.version != 1u || p.radios < 1u) return EINVAL;
        const bool ready = (__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE) != 0u);
        unsigned wantOn = p.state[0] != 0u ? 1u : 0u;
        uint64_t nowNs = 0;
        absolutetime_to_nanoseconds(mach_absolute_time(), &nowNs);
        static bool gSawPostReadyOn = false;
        static uint32_t gPostReadyOffIgnored = 0u;
        if (ready && wantOn) gSawPostReadyOn = true;
        if (!wantOn) {
            if (!ready) {
                printf("[BALDUR-WIFI] ignoring power-OFF before radio ready (%llu s)\n",
                       (unsigned long long)(nowNs / NSEC_PER_SEC));
                wantOn = 1u;
            } else if (!gSawPostReadyOn && (nowNs - gRadioReadyNs) < 25ull * NSEC_PER_SEC &&
                       __atomic_exchange_n(&gPostReadyOffIgnored, 1u, __ATOMIC_ACQ_REL) == 0u) {
                printf("[BALDUR-WIFI] ignoring stale persisted airportd power-OFF (%llu s after ready)\n",
                       (unsigned long long)((nowNs - gRadioReadyNs) / NSEC_PER_SEC));
                wantOn = 1u;
            }
        }
        printf("[BALDUR-WIFI] power set req=%u -> want=%u (ready=%u)\n",
               p.state[0], wantOn, ready ? 1u : 0u);
        lck_mtx_lock(&gAppleLock);
        gSoftPower = wantOn;
        if (!wantOn) {
            gResultNext = 0;
            gResultGen++;
        }
        lck_mtx_unlock(&gAppleLock);
        if (!wantOn) disconnectUser();
        if (ready) {
            nw_wifi_power(wantOn ? 1 : 0);
            baldur_wifi_runtime_wake();
        }
        postPowerEvent(wantOn ? 1u : 0u);
        postDriverAvailable(wantOn != 0u, true);
        return 0;
    }
    if (r->type == 90) {
        lck_mtx_lock(&gAppleLock);
        gResultNext = 0;
        gResultGen++;
        lck_mtx_unlock(&gAppleLock);
        return 0;
    }
    if (r->type == 28 || r->type == 51 || r->type == 5 || r->type == 2 || r->type == 3 ||
        r->type == 46 || r->type == 382) {
        return 0;
    }
    return EOPNOTSUPP;
}

int dispatchApple80211(bool isSet, AppleRequest *r, const IoOps &io)
{
    const int err = isSet ? apple80211Set(r, io) : apple80211Get(r, io);
    const unsigned n = __atomic_fetch_add(&gIocLogCount, 1u, __ATOMIC_RELAXED);
    if (n < 40u || r->type == 10 || r->type == 86 || r->type == 19 || r->type == 20 || r->type == 22) {
        if (n < 120u) {
            printf("[BALDUR-WIFI-IOC] #%u %c t=%d len=%u val=%d -> %d\n",
                   n + 1u, isSet ? 'S' : 'G', r->type, r->length, r->value, err);
        }
    }
    return err;
}

}  // namespace

/* ---- Apple80211 IOUserClient (macOS 27.3 CoreWiFi / airportd selectors 0/1/5/6/7) ---- */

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

    IOReturn handleRequest(IOExternalMethodArguments *args, bool large)
    {
        const uint32_t reqAt = large ? kUcLargeReqAt : kUcSmallReqAt;
        uint8_t *stagedIn = nullptr;
        const uint8_t *in = static_cast<const uint8_t *>(args->structureInput);
        uint32_t inBytes = args->structureInputSize;

        if (IOMemoryDescriptor *inDesc = args->structureInputDescriptor) {
            const IOByteCount dlen = inDesc->getLength();
            if (dlen < reqAt + 40u || dlen > 0x40000u) return kIOReturnBadArgument;
            stagedIn = static_cast<uint8_t *>(IOMallocData(static_cast<size_t>(dlen)));
            if (!stagedIn) return kIOReturnNoMemory;
            if (inDesc->prepare(kIODirectionOut) != kIOReturnSuccess) {
                IOFreeData(stagedIn, static_cast<size_t>(dlen));
                return kIOReturnVMError;
            }
            const bool ok = (inDesc->readBytes(0, stagedIn, static_cast<size_t>(dlen)) == dlen);
            inDesc->complete(kIODirectionOut);
            if (!ok) {
                IOFreeData(stagedIn, static_cast<size_t>(dlen));
                return kIOReturnVMError;
            }
            in = stagedIn;
            inBytes = static_cast<uint32_t>(dlen);
        }
        if (!in || inBytes < reqAt + 40u) {
            if (stagedIn) IOFreeData(stagedIn, inBytes);
            return kIOReturnBadArgument;
        }

        uint32_t cmd = 0;
        memcpy(&cmd, in, 4);
        const bool isSet = (cmd == kUcSetCmd);
        const bool isGet = (cmd == kUcGetCmd);
        if (!isSet && !isGet) {
            if (stagedIn) IOFreeData(stagedIn, inBytes);
            return kIOReturnBadArgument;
        }
        if (isSet && !fAdmin) {
            if (stagedIn) IOFreeData(stagedIn, inBytes);
            return kIOReturnNotPrivileged;
        }

        AppleRequest rq = {};
        memcpy(rq.interface, in + reqAt, 16);
        rq.interface[15] = 0;
        memcpy(&rq.type, in + reqAt + 16, 4);
        memcpy(&rq.value, in + reqAt + 20, 4);
        /* macOS 27.3 IOUserClient envelope: {code(4), sentLen(4), data[...], apple80211req(40)}.
         * For SET, sentLen at in+4 is the inline payload length at in+8.
         * For GET, room==4 means a value-only query (rq.length=0, answer is 4-byte rq.value). */
        uint32_t sentLen = 0;
        memcpy(&sentLen, in + 4, 4);
        memcpy(&rq.length, in + reqAt + 24, 4);
        memcpy(&rq.data, in + reqAt + 32, 8);

        UcCopyCtx uc;
        uc.inBase = in;
        uc.inBytes = inBytes;
        uc.outBase = static_cast<uint8_t *>(args->structureOutput);
        uc.outBytes = args->structureOutputSize;

        IOMemoryDescriptor *outDesc = args->structureOutputDescriptor;
        uint32_t outDescBytes = 0;
        bool outPrepared = false;
        if (outDesc) {
            const IOByteCount olen = outDesc->getLength();
            outDescBytes = (olen > UINT32_MAX) ? UINT32_MAX : static_cast<uint32_t>(olen);
            if (args->structureOutputDescriptorSize && args->structureOutputDescriptorSize < outDescBytes) {
                outDescBytes = args->structureOutputDescriptorSize;
            }
            if (outDesc->prepare(kIODirectionIn) != kIOReturnSuccess) {
                if (stagedIn) IOFreeData(stagedIn, inBytes);
                return kIOReturnVMError;
            }
            outPrepared = true;
            uc.outDesc = outDesc;
            uc.outDescBytes = outDescBytes;
            uc.outDescToken = 0xffffffffffff0000ull;
        }

        const uint32_t outRoom = outDesc ? outDescBytes : uc.outBytes;
        bool valueOnlyGet = false;
        if (isGet) {
            if (outRoom == 4u && rq.length == 0u) {
                valueOnlyGet = true;
                rq.length = 0u;
                rq.data = 0ull;
            } else if (outDesc && outDescBytes) {
                rq.data = uc.outDescToken;
                rq.length = outDescBytes;
            } else if (uc.outBase && uc.outBytes) {
                rq.data = reinterpret_cast<uint64_t>(uc.outBase);
                rq.length = uc.outBytes;
            }
        } else {
            if (rq.length == 0u) rq.length = sentLen;
            if (kUcDataAt <= inBytes && uint64_t(rq.length) <= uint64_t(inBytes - kUcDataAt)) {
                uc.inlineIn = true;
                rq.data = reinterpret_cast<uint64_t>(in + kUcDataAt);
            }
        }

        const IoOps io = {&uc, ucCopyIn, ucCopyOut};
        const int err = dispatchApple80211(isSet, &rq, io);

        if (isGet && err == 0 && (valueOnlyGet || rq.length == 0u) && outRoom >= 4u) {
            const uint32_t v = static_cast<uint32_t>(rq.value);
            if (outDesc && outDescBytes >= 4u) {
                (void)outDesc->writeBytes(0, &v, 4u);
                args->structureOutputDescriptorSize = 4u;
            } else if (uc.outBase && uc.outBytes >= 4u) {
                memcpy(uc.outBase, &v, 4u);
                args->structureOutputSize = 4u;
            }
        } else if (isGet && outDesc && outDescBytes) {
            args->structureOutputDescriptorSize = (rq.length < outDescBytes) ? rq.length : outDescBytes;
        } else if (isGet && uc.outBase && uc.outBytes) {
            args->structureOutputSize = (rq.length < uc.outBytes) ? rq.length : uc.outBytes;
        } else if (isSet) {
            uint32_t pair[2] = {rq.length, static_cast<uint32_t>(rq.value)};
            if (outDesc && outDescBytes >= 8u) {
                (void)outDesc->writeBytes(0, pair, 8u);
                args->structureOutputDescriptorSize = 8u;
            } else if (uc.outBase && uc.outBytes >= 8u) {
                memcpy(uc.outBase, pair, 8u);
                args->structureOutputSize = 8u;
            }
        }

        if (outPrepared) outDesc->complete(kIODirectionIn);
        if (stagedIn) IOFreeData(stagedIn, inBytes);
        return (err == 0) ? kIOReturnSuccess : (err > 0 ? static_cast<IOReturn>(err) : kIOReturnError);
    }

    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                            IOExternalMethodDispatch *, OSObject *, void *) override
    {
        if (!args) return kIOReturnBadArgument;
        switch (selector) {
        case 0: return handleRequest(args, false);
        case 6: return handleRequest(args, true);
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
    *handler = client;
    if (__atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE)) {
        lck_mtx_lock(&gAppleLock);
        const unsigned softOn = gSoftPower;
        lck_mtx_unlock(&gAppleLock);
        postDriverAvailable(true, true);
        postPowerEvent(softOn ? 1u : 0u);
    }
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
        if (!arg1) return EINVAL;
        if (cmd == kSiocSa80211 && proc_suser(current_proc()) != 0) return EPERM;
        AppleRequest rq = {};
        memcpy(&rq, arg1, sizeof(rq));
        const IoOps io = {nullptr, bsdCopyIn, bsdCopyOut};
        const int err = dispatchApple80211(cmd == kSiocSa80211, &rq, io);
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
    typedef bool (*SetFlagsFn)(void *, unsigned short, unsigned short);
    typedef bool (*SetSubTypeFn)(void *, uint32_t);
    (void)familyFunc<SetFlagsFn>(BALDUR_WIFI_SET_FLAGS_VA)(self, IFF_UP, 0);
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
        if (gCtrl) {
            strlcpy(gCtrl->ifName, name, sizeof(gCtrl->ifName));
            reinterpret_cast<IOService *>(gCtrl)->setProperty("IOInterfaceName", name);
        }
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
    obj->enabled = 1;
    nw_wifi_status st = {};
    visibleStatus(st);
    applyLink(obj, st.state == NW_STA_UP, st.signal_dbm);
    return kIOReturnSuccess;
}

IOReturn wifi_disable(void *self, void *)
{
    BaldurWifiNetObj *obj = reinterpret_cast<BaldurWifiNetObj *>(self);
    obj->enabled = 0;
    applyLink(obj, false, 0);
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

uint32_t wifi_outputPacket(void *self, void *pkt, void *)
{
    mbuf_t m = reinterpret_cast<mbuf_t>(pkt);
    if (!m) return kIOReturnOutputSuccess;
    const size_t len = mbuf_pkthdr_len(m);
    if (len >= 14u && len <= 2000u && __atomic_load_n(&gRadioReady, __ATOMIC_ACQUIRE)) {
        if (nw_wifi_tx_packet(m, len, mbufPacketReader, mbufPacketRelease) == 0) {
            __atomic_fetch_add(&gTxFrames, 1u, __ATOMIC_RELAXED);
            baldur_wifi_runtime_wake();
            return kIOReturnOutputSuccess;
        }
    }
    typedef void (*FreePktFn)(void *, void *, uint32_t);
    familySlot<FreePktFn>(kSlotFreePacket)(self, pkt, 0);
    return kIOReturnOutputSuccess;
}

IOReturn wifi_setMulticastMode(void *, bool) { return kIOReturnSuccess; }
IOReturn wifi_setMulticastList(void *, void *, uint32_t) { return kIOReturnSuccess; }
IOReturn wifi_setPromiscuousMode(void *, bool) { return kIOReturnSuccess; }

bool wifi_start(void *self, IOService *provider)
{
    BaldurWifiNetObj *obj = reinterpret_cast<BaldurWifiNetObj *>(self);
    IOService *svc = reinterpret_cast<IOService *>(self);
    baldur_wifi_get_mac(obj->mac);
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
    OSObject *med11 = familyFunc<MedCreateFn>(BALDUR_WIFI_MED_CREATE_VA)(
        kIOMediumIEEE80211Auto, kLinkBaud, 0, 0, nullptr);
    if (media && med11 && familyFunc<MedAddFn>(BALDUR_WIFI_MED_ADD_VA)(media, med11) &&
        familyFunc<PubMedFn>(BALDUR_WIFI_PUB_MED_VA)(self, media)) {
        med11->retain();
        obj->medium = med11;
    }
    OSSafeReleaseNULL(med11);
    OSSafeReleaseNULL(media);

    svc->setProperty("IOBuiltin", true);
    svc->setProperty("IOClassNameOverride", "IO80211Controller");
    svc->setProperty("IO80211InterfaceRole", "Infrastructure");
    svc->setProperty("IOInterfaceNamePrefix", "en");
    svc->setProperty("IOInterfaceName", "en0");
    svc->setProperty("IOUserClientClass", "BaldurWifiUserClient");
    svc->setProperty("NativeSandboxGrantProcess", "airportd,sharingd,wifivelocityd");

    typedef bool (*AttachIfFn)(void *, IOService **, bool);
    IOService *iface = nullptr;
    if (!familySlot<AttachIfFn>(kSlotAttachInterface)(self, &iface, false) || !iface) {
        printf("[BALDUR-WIFI] attachInterface failed\n");
        return false;
    }
    obj->iface = iface;
    strlcpy(obj->ifName, "en0", sizeof(obj->ifName));
    iface->setProperty("IOPrimaryInterface", true);
    iface->setProperty("IOClassNameOverride", "IO80211Interface");
    iface->setProperty("IO80211InterfaceRole", "Infrastructure");
    iface->setProperty("IOInterfaceNamePrefix", "en");
    iface->setProperty("IOInterfaceName", "en0");
    iface->setProperty("IOUserClientClass", "BaldurWifiUserClient");
    iface->setProperty("NativeSandboxGrantProcess", "airportd,sharingd,wifivelocityd");
    iface->registerService();
    return true;
}

void wifi_stop(void *self, IOService *provider)
{
    BaldurWifiNetObj *obj = reinterpret_cast<BaldurWifiNetObj *>(self);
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

void baldur_wifi_net_start(void)
{
    if (__atomic_exchange_n(&gNetStartCalled, 1u, __ATOMIC_ACQ_REL)) return;
    thread_t thread = nullptr;
    if (kernel_thread_start(wifiNetWorker, nullptr, &thread) == KERN_SUCCESS) {
        thread_deallocate(thread);
    }
}

void baldur_wifi_net_radio_ready(const uint8_t mac[6])
{
    baldur_wifi_net_start();
    BaldurWifiNetObj *ctrl = gCtrl;
    if (ctrl && mac && memcmp(mac, "\0\0\0\0\0\0", 6) != 0) {
        memcpy(ctrl->mac, mac, 6);
    }
    nw_wifi_set_events(&gNwEvents);
    uint64_t nowNs = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &nowNs);
    lck_mtx_lock(&gAppleLock);
    gSoftPower = 1u;
    gRadioReadyNs = nowNs;
    lck_mtx_unlock(&gAppleLock);
    __atomic_store_n(&gRadioReady, 1u, __ATOMIC_RELEASE);
    nw_wifi_power(1);
    baldur_wifi_runtime_wake();
    postDriverAvailable(true, true);
    postPowerEvent(1u);
    printf("[BALDUR-WIFI] Ath12kWifi radio bound to en0 (softPower=1)\n");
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
