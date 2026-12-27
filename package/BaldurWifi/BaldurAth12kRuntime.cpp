// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * BALDUR (Lenovo Legion Tab Y700 Gen 5 / TB323FU, SM8850P / Kaanapali)
 * Official UniXNU/Ath12kWifi (Linux ath12k + mac80211 + cfg80211) runtime
 * for Qualcomm WCN7860 "Peach v2" (PCIe0 17cb:110e).
 *
 * Bridges:
 *   - BaldurWifiHw.c: verified TB323FU RPMh/TLMM/PCIe0 Gen3 x2/BAR0/SMMU SID 0x1401
 *   - BaldurWifiFirmware.c: direct UFS modem_a/modem_b FAT32 firmware reader
 *   - BaldurWifiNet.cpp: macOS 27.3 en0 IO80211 / Apple80211 interface
 *   - DesignWare PCIe0 iMSI on GIC SPI 141 (INTID 173) with automatic polling fallback
 *   - Official NW_CONTROL_NAME kern_control socket
 */
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <kern/clock.h>
#include <kern/cpu_data.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/c++/OSData.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/kern_control.h>
#include <sys/kern_control_private.h>
#include <sys/kpi_mbuf.h>
#include <stdarg.h>
#include <stdint.h>
#include <string.h>

#include "BaldurWifi.h"
#include "BaldurWifiHw.h"
#include "nw_abi.h"
#include "nw_control_endpoint.h"

extern "C" IOReturn armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context,
                                      uint32_t *readback, uint64_t *router) __attribute__((weak_import));
extern "C" kern_return_t thread_terminate(thread_t);
extern "C" void _disable_preemption(void);
extern "C" void _enable_preemption(void);

namespace {

constexpr uint32_t kMsiAddrLo  = 0x820u;
constexpr uint32_t kMsiAddrHi  = 0x824u;
constexpr uint32_t kMsiEnable0 = 0x828u;
constexpr uint32_t kMsiMask0   = 0x82cu;
constexpr uint32_t kMsiStatus0 = 0x830u;
constexpr uint32_t kMsiSpi     = 141u; /* SM8850 PCIe0 msi0 */

constexpr unsigned kArenaBlocks = 32768u;
struct Arena {
    uint8_t *va = nullptr;
    uint64_t iova = 0;
    size_t bytes = 0;
    struct Block { uint32_t off, size; bool used; } *blocks = nullptr;
    unsigned count = 0;
    size_t used = 0, peak = 0;
    unsigned failures = 0;
} gArena;

volatile uint32_t *gDbi = nullptr;
volatile uint32_t *gNwBar = nullptr;
uint32_t gStarted = 0;
int gBootMode = 0;
int gLastErr = 0;
uint32_t gDiagPhase = 0;
const char *gDiagStep = "init";
bool gNetRadioReady = false;
volatile int gWifiSettled = 0;

volatile uint32_t gMsiPending = 0;
volatile uint32_t gMsiWake = 0;
volatile uint32_t gMsiCount = 0;
volatile uint32_t gMsiBits = 0;
bool gMsiAttached = false;
bool gMsiChecked = false;
uint64_t gMsiAttachedAt = 0;
uint64_t gHealthAt = 0;

uint64_t pNowNs(void)
{
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}

uint64_t pBootNs(void)
{
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_continuous_time(), &ns);
    return ns;
}

uint64_t pNowMs(void) { return pNowNs() / 1000000ull; }
void pBusyDelayUs(unsigned int us) { IODelay(us); }
bool msiTrusted(void) { return gMsiAttached && (gMsiBits != 0u); }

bool hasSubstr(const char *s, const char *w)
{
    if (!s || !w) return false;
    for (; *s; ++s) {
        size_t k = 0;
        while (w[k] && s[k] == w[k]) ++k;
        if (!w[k]) return true;
    }
    return false;
}

void pLog(int level, const char *line)
{
    if (!line) return;
    if (hasSubstr(line, "chan scan list") || hasSubstr(line, "mac channel [")) return;
    if (level >= 7 && (hasSubstr(line, "htc rx completion") || hasSubstr(line, "rx ce pipe") ||
                       hasSubstr(line, "ext irq:") || hasSubstr(line, "event mgmt rx") ||
                       hasSubstr(line, "mgmt rx event") || hasSubstr(line, "chan info vdev_id") ||
                       hasSubstr(line, "scan event foreign channel"))) {
        return;
    }
    static uint32_t recent[16] = {};
    static uint32_t recentAt[16] = {};
    uint32_t h = 2166136261u;
    for (const char *c = line; *c; ++c) h = (h ^ static_cast<uint8_t>(*c)) * 16777619u;
    h ^= static_cast<uint32_t>(level);
    const uint32_t now = static_cast<uint32_t>(pNowMs());
    for (unsigned i = 0; i < 16u; ++i) {
        if (recent[i] == h && (now - recentAt[i]) < 20000u) return;
    }
    memmove(&recent[1], &recent[0], sizeof(recent) - sizeof(recent[0]));
    memmove(&recentAt[1], &recentAt[0], sizeof(recentAt) - sizeof(recentAt[0]));
    recent[0] = h;
    recentAt[0] = now;

    if (level <= 6) {
        printf("[BALDUR-WIFI] nw(%d): %.140s\n", level, line);
    }

    static bool rddmShown = false;
    if (!rddmShown && hasSubstr(line, "MHI_CB_EE_RDDM")) {
        rddmShown = true;
        uint32_t f[10] = {};
        if (baldur_wifi_hw_fault(f)) {
            printf("[BALDUR-WIFI] RDDM smmu gfsr=%08x cb-fsr=%08x far=%08x%08x fsynr0=%08x sctlr=%08x\n",
                   f[0], f[2], f[4], f[3], f[5], f[6]);
        }
    }
}

void msiWait(unsigned ms)
{
    if (__atomic_exchange_n(&gMsiWake, 0u, __ATOMIC_ACQ_REL)) return;
    assert_wait_timeout(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gMsiWake)),
                        THREAD_UNINT, ms, NSEC_PER_MSEC);
    if (__atomic_exchange_n(&gMsiWake, 0u, __ATOMIC_ACQ_REL)) {
        clear_wait(current_thread(), THREAD_AWAKENED);
        return;
    }
    thread_block(THREAD_CONTINUE_NULL);
    __atomic_store_n(&gMsiWake, 0u, __ATOMIC_RELEASE);
}

void pSleepMs(unsigned int ms)
{
    if (gMsiAttached && ms > 0u) msiWait(ms);
    else IOSleep(ms);
}

void boardHealth(void)
{
    const uint64_t now = pNowMs();
    if (now < gHealthAt) return;
    gHealthAt = now + 100ull;
    const int err = baldur_wifi_hw_health();
    if (!err) return;
    gLastErr = err;
    gDiagStep = "hw health fault";
    uint32_t f[10] = {};
    if (baldur_wifi_hw_fault(f)) {
        printf("[BALDUR-WIFI] board stopped (%d): gfsr=%08x cb-fsr=%08x far=%08x%08x fsynr0=%08x sctlr=%08x\n",
               err, f[0], f[2], f[4], f[3], f[5], f[6]);
    } else {
        printf("[BALDUR-WIFI] board stopped (%d)\n", err);
    }
    (void)baldur_wifi_hw_master(0);
    for (;;) IOSleep(1000);
}

void pPoll(void)
{
    nw_wifi_irq_mode(msiTrusted() ? 1 : 0);
    const uint32_t pending = __atomic_exchange_n(&gMsiPending, 0u, __ATOMIC_ACQ_REL);
    if (pending) nw_wifi_irq_pending(pending);
    boardHealth();
    nw_wifi_poll();
}

void pHalt(void)
{
    printf("[BALDUR-WIFI] Ath12kWifi halt requested\n");
    for (;;) IOSleep(1000);
}

void *pAlloc(size_t n)
{
    uint8_t *p = static_cast<uint8_t *>(IOMallocData(n + 16u));
    if (!p) return nullptr;
    *reinterpret_cast<size_t *>(p) = n + 16u;
    return p + 16u;
}

void pFree(void *q)
{
    if (!q) return;
    uint8_t *p = static_cast<uint8_t *>(q) - 16u;
    IOFreeData(p, *reinterpret_cast<size_t *>(p));
}

bool arenaInit(const baldur_wifi_arena &a)
{
    if (!a.va || !a.bytes) return false;
    if (!gArena.blocks) {
        gArena.blocks = static_cast<Arena::Block *>(IOMallocData(kArenaBlocks * sizeof(Arena::Block)));
    }
    if (!gArena.blocks) return false;
    gArena.va = a.va;
    gArena.iova = a.iova;
    gArena.bytes = a.bytes;
    /* Reserve page 0 (4 KiB) as the DesignWare iMSI inbound write sink. */
    gArena.blocks[0] = {4096u, static_cast<uint32_t>(gArena.bytes - 4096u), false};
    gArena.count = 1u;
    gArena.used = gArena.peak = 4096u;
    gArena.failures = 0u;
    bzero(gArena.va, gArena.bytes);
    __asm__ volatile("dsb sy" ::: "memory");
    return true;
}

void *pDmaAlloc(size_t n, uint64_t *bus)
{
    n = (n + 63u) & ~static_cast<size_t>(63u);
    if (n >= 4096u) n = (n + 4095u) & ~static_cast<size_t>(4095u);
    uint32_t align = 64u;
    if (n >= 4096u) {
        align = 4096u;
        while (align < n) align <<= 1;
    }
    for (unsigned i = 0; i < gArena.count; ++i) {
        Arena::Block &b = gArena.blocks[i];
        if (b.used) continue;
        const uint32_t start = (b.off + align - 1u) & ~(align - 1u);
        const uint32_t pad = start - b.off;
        if (b.size < pad + n) continue;
        const bool tail = b.size > pad + n;
        const unsigned extra = (pad ? 1u : 0u) + (tail ? 1u : 0u);
        if (gArena.count + extra > kArenaBlocks) continue;
        const Arena::Block whole = b;
        if (extra) {
            memmove(&gArena.blocks[i + extra], &gArena.blocks[i],
                    (gArena.count - i) * sizeof(Arena::Block));
            gArena.count += extra;
        }
        unsigned at = i;
        if (pad) { gArena.blocks[at] = {whole.off, pad, false}; ++at; }
        gArena.blocks[at] = {start, static_cast<uint32_t>(n), true};
        if (tail) {
            gArena.blocks[at + 1u] = {start + static_cast<uint32_t>(n),
                                      whole.size - pad - static_cast<uint32_t>(n), false};
        }
        uint8_t *p = gArena.va + start;
        gArena.used += n;
        if (gArena.used > gArena.peak) gArena.peak = gArena.used;
        bzero(p, n);
        __asm__ volatile("dsb st" ::: "memory");
        if (bus) *bus = gArena.iova + start;
        return p;
    }
    ++gArena.failures;
    printf("[BALDUR-WIFI] DMA arena full: want %zu used %zu/%zu blocks %u\n",
           n, gArena.used, gArena.bytes, gArena.count);
    return nullptr;
}

void pDmaFree(size_t, void *p, uint64_t)
{
    if (!p || static_cast<uint8_t *>(p) < gArena.va ||
        static_cast<uint8_t *>(p) >= gArena.va + gArena.bytes) {
        return;
    }
    const uint32_t off = static_cast<uint32_t>(static_cast<uint8_t *>(p) - gArena.va);
    for (unsigned i = 0; i < gArena.count; ++i) {
        if (gArena.blocks[i].off != off || !gArena.blocks[i].used) continue;
        gArena.used -= gArena.blocks[i].size;
        gArena.blocks[i].used = false;
        if (i + 1u < gArena.count && !gArena.blocks[i + 1u].used) {
            gArena.blocks[i].size += gArena.blocks[i + 1u].size;
            memmove(&gArena.blocks[i + 1u], &gArena.blocks[i + 2u],
                    (gArena.count - i - 2u) * sizeof(Arena::Block));
            --gArena.count;
        }
        if (i > 0u && !gArena.blocks[i - 1u].used) {
            gArena.blocks[i - 1u].size += gArena.blocks[i].size;
            memmove(&gArena.blocks[i], &gArena.blocks[i + 1u],
                    (gArena.count - i - 1u) * sizeof(Arena::Block));
            --gArena.count;
        }
        return;
    }
}

uint64_t pDmaMap(void *p, size_t, int)
{
    if (!p || static_cast<uint8_t *>(p) < gArena.va ||
        static_cast<uint8_t *>(p) >= gArena.va + gArena.bytes) {
        return 0;
    }
    return gArena.iova + static_cast<uint64_t>(static_cast<uint8_t *>(p) - gArena.va);
}

void pDmaSync(uint64_t, size_t, int)
{
    /* Arena is Normal Non-Cacheable (Write-Combine); drain store buffer before doorbell/read. */
    __asm__ volatile("dsb sy" ::: "memory");
}

/* ---- Direct UFS modem_a/modem_b firmware cache for Ath12kWifi ---- */

struct FwSlot {
    char name[40];
    uint8_t *data;
    size_t size;
    bool tried;
};
FwSlot gFwCache[16] = {};

const char *fwAlias(const char *base)
{
    if (!strcmp(base, "amss.bin")) return "peach/amss20.bin";
    if (!strcmp(base, "m3.bin")) return "peach/phy_ucode20.elf";
    if (!strcmp(base, "aux_ucode.bin") || !strcmp(base, "aux.bin")) return "peach/aux_ucode20.elf";
    if (!strcmp(base, "board.bin")) return "peach/bdwlan.elf";
    if (!strcmp(base, "regdb.bin")) return "peach/regdb.bin";
    if (!strcmp(base, "qdss.cfg") || !strcmp(base, "qdss_trace_config.cfg")) return "peach/qdss_trace_config_v2.cfg";
    if (!strcmp(base, "board-2.bin") || !strcmp(base, "firmware-2.bin")) return nullptr;
    return nullptr;
}

int macFile(const uint8_t **data, size_t *size)
{
    static char text[40] = {};
    static size_t len = 0;
    if (!len) {
        unsigned char m[6] = {};
        baldur_wifi_get_mac(m);
        len = static_cast<size_t>(snprintf(text, sizeof(text),
            "address=%02x%02x%02x%02x%02x%02x\n",
            m[0], m[1], m[2], m[3], m[4], m[5]));
    }
    *data = reinterpret_cast<const uint8_t *>(text);
    *size = len;
    return 0;
}

int pFwGet(const char *path, const uint8_t **data, size_t *size)
{
    if (!path || !data || !size) return -1;
    const char *base = path;
    for (const char *c = path; *c; ++c) {
        if (*c == '/') base = c + 1;
    }
    if (!strcmp(base, "wlan_mac.bin")) return macFile(data, size);

    FwSlot *slot = nullptr;
    for (auto &f : gFwCache) {
        if (f.tried && !strncmp(f.name, base, sizeof(f.name))) {
            slot = &f;
            break;
        }
    }
    if (!slot) {
        for (auto &f : gFwCache) {
            if (!f.tried) {
                slot = &f;
                strlcpy(f.name, base, sizeof(f.name));
                f.tried = true;
                break;
            }
        }
    }
    if (!slot) return -1;

    if (!slot->data && slot->size == 0) {
        const char *mapped = fwAlias(base);
        char fallback[64] = {};
        if (!mapped) {
            if (!strcmp(base, "board-2.bin") || !strcmp(base, "firmware-2.bin")) {
                return -1;
            }
            snprintf(fallback, sizeof(fallback), "peach/%s", base);
            mapped = fallback;
        }
        uint64_t fsize = 0;
        int err = baldur_wifi_fw_pread(mapped, 0, nullptr, 0, &fsize);
        if (err || fsize == 0 || fsize > (32ull << 20)) {
            return -1;
        }
        uint8_t *buf = static_cast<uint8_t *>(IOMallocData(static_cast<size_t>(fsize)));
        if (!buf) return -1;
        err = baldur_wifi_fw_pread(mapped, 0, buf, static_cast<size_t>(fsize), nullptr);
        if (err) {
            IOFreeData(buf, static_cast<size_t>(fsize));
            return -1;
        }
        slot->data = buf;
        slot->size = static_cast<size_t>(fsize);
        printf("[BALDUR-WIFI] fw cached %s -> %s (%zu B)\n", base, mapped, slot->size);
    }
    if (!slot->data) return -1;
    *data = slot->data;
    *size = slot->size;
    return 0;
}

void publishMacToDT(void)
{
    unsigned char m[6] = {};
    baldur_wifi_get_mac(m);
    if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
        if (!chosen->getProperty("mac-address-wifi0")) {
            chosen->setProperty("mac-address-wifi0", m, sizeof(m));
        }
        chosen->release();
    }
    if (IORegistryEntry *wlan = IORegistryEntry::fromPath("/arm-io/wlan", gIODTPlane)) {
        if (!wlan->getProperty("local-mac-address")) {
            wlan->setProperty("local-mac-address", m, sizeof(m));
        }
        wlan->release();
    }
}

int pCfgRead(int off, int size, uint32_t *v) { return -baldur_wifi_hw_cfg_read(off, size, v); }
int pCfgWrite(int off, int size, uint32_t v) { return -baldur_wifi_hw_cfg_write(off, size, v); }
int pMsiTarget(uint32_t *lo, uint32_t *hi, uint32_t *data)
{
    *lo = static_cast<uint32_t>(gArena.iova);
    *hi = static_cast<uint32_t>(gArena.iova >> 32);
    *data = 0u;
    return 0;
}

/* ---- DesignWare PCIe0 iMSI on GIC SPI 141 ---- */

void msiIrq(void *)
{
    if (!gDbi) return;
    const uint32_t status = gDbi[kMsiStatus0 / 4u];
    if (status) gDbi[kMsiStatus0 / 4u] = status;
    gMsiCount = gMsiCount + 1u;
    gMsiBits = gMsiBits | status;
    __atomic_fetch_or(&gMsiPending, status, __ATOMIC_RELEASE);

    static uint32_t empty = 0u;
    empty = status ? 0u : (empty + 1u);
    if (empty > 100000u) {
        gDbi[kMsiEnable0 / 4u] = 0u;
        gMsiAttached = false;
    }
    __atomic_store_n(&gMsiWake, 1u, __ATOMIC_RELEASE);
    thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gMsiWake)));
}

int msiAttach(void)
{
    uint32_t wantMsi = 1u;
    (void)PE_parse_boot_argn("baldur-wifi-msi", &wantMsi, sizeof(wantMsi));
    if (!wantMsi || !armcpu_spi_attach || !gDbi) return -78;
    gDbi[kMsiAddrLo / 4u] = static_cast<uint32_t>(gArena.iova);
    gDbi[kMsiAddrHi / 4u] = static_cast<uint32_t>(gArena.iova >> 32);
    gDbi[kMsiMask0 / 4u] = 0u;
    gDbi[kMsiEnable0 / 4u] = 0xffffffffu;
    __asm__ volatile("dsb sy" ::: "memory");
    uint32_t readback = 0u;
    uint64_t router = 0ull;
    const IOReturn rc = armcpu_spi_attach(32u + kMsiSpi, false, msiIrq, nullptr, &readback, &router);
    gMsiAttached = (rc == kIOReturnSuccess);
    gMsiAttachedAt = pNowMs();
    printf("[BALDUR-WIFI] iMSI SPI %u attach=%d rb=%#x router=%#llx\n",
           kMsiSpi, static_cast<int>(rc), readback, (unsigned long long)router);
    return static_cast<int>(rc);
}

void msiConfirm(void)
{
    if (gMsiChecked || !gMsiAttached) return;
    if (gMsiBits != 0u) {
        gMsiChecked = true;
        printf("[BALDUR-WIFI] MSI confirmed: count=%u vectors=%08x\n", gMsiCount, gMsiBits);
        return;
    }
    if (pNowMs() < gMsiAttachedAt + 10000ull) return;
    gMsiChecked = true;
    const uint32_t status = gDbi ? gDbi[kMsiStatus0 / 4u] : 0u;
    if (gDbi) gDbi[kMsiEnable0 / 4u] = 0u;
    gMsiAttached = false;
    printf("[BALDUR-WIFI] no MSI on SPI %u in 10s (iMSI status=%08x); staying on polling\n",
           kMsiSpi, status);
}

/* ---- Official Ath12kWifi kern_control socket ---- */

struct ControlClient { uint64_t session; uint32_t unit; };
kern_ctl_ref gControlRef = nullptr;
IOLock *gControlLock = nullptr;
ControlClient *gControlClient = nullptr;

errno_t controlError(int status)
{
    switch (status) {
        case NW_CONTROL_OK:          return 0;
        case NW_CONTROL_INVALID:     return EINVAL;
        case NW_CONTROL_BUSY:        return EWOULDBLOCK;
        case NW_CONTROL_NOT_READY:   return ENXIO;
        case NW_CONTROL_AUTH_FAILED: return EACCES;
        case NW_CONTROL_TIMED_OUT:   return ETIMEDOUT;
        case NW_CONTROL_UNSUPPORTED: return EOPNOTSUPP;
        case NW_CONTROL_NO_MEMORY:   return ENOBUFS;
        case NW_CONTROL_NOT_FOUND:   return ENOENT;
        case NW_CONTROL_STALE:       return ESTALE;
        default:                     return EIO;
    }
}

errno_t controlConnect(kern_ctl_ref, sockaddr_ctl *address, void **information)
{
    auto *owner = static_cast<ControlClient *>(IOMallocData(sizeof(ControlClient)));
    if (!owner) return ENOMEM;
    const int status = nw_wifi_control_attach(&owner->session);
    if (status) {
        IOFreeData(owner, sizeof(*owner));
        return controlError(status);
    }
    owner->unit = address->sc_unit;
    IOLockLock(gControlLock);
    gControlClient = owner;
    IOLockUnlock(gControlLock);
    printf("[BALDUR-WIFI] supplicant control attached (unit=%u)\n", owner->unit);
    *information = owner;
    return 0;
}

errno_t controlDisconnect(kern_ctl_ref, uint32_t, void *information)
{
    if (!information) return 0;
    auto *owner = static_cast<ControlClient *>(information);
    printf("[BALDUR-WIFI] supplicant control detached (unit=%u)\n", owner->unit);
    nw_wifi_control_detach(owner->session);
    IOLockLock(gControlLock);
    if (gControlClient == owner) gControlClient = nullptr;
    IOLockUnlock(gControlLock);
    IOFreeData(owner, sizeof(*owner));
    return 0;
}

int controlReadMbuf(void *source, void *destination, size_t length)
{
    return mbuf_copydata(static_cast<mbuf_t>(source), 0, length, destination);
}

errno_t controlReceive(kern_ctl_ref, uint32_t, void *information, mbuf_t packet, int)
{
    auto *owner = static_cast<ControlClient *>(information);
    const int status = nw_wifi_control_receive(owner->session, mbuf_pkthdr_len(packet), controlReadMbuf, packet);
    mbuf_freem(packet);
    return controlError(status);
}

void controlReceived(kern_ctl_ref, uint32_t, void *information, int)
{
    nw_wifi_control_writable(static_cast<ControlClient *>(information)->session);
}

errno_t controlGetOption(kern_ctl_ref, uint32_t, void *information, int option, void *bytes, size_t *length)
{
    if (option != NW_CONTROL_GET_SESSION) return ENOPROTOOPT;
    if (!length) return EINVAL;
    if (!bytes || *length < sizeof(uint64_t)) {
        *length = sizeof(uint64_t);
        return EMSGSIZE;
    }
    const uint64_t session = static_cast<ControlClient *>(information)->session;
    memcpy(bytes, &session, sizeof(session));
    *length = sizeof(session);
    return 0;
}

int controlSend(void *, uint64_t session, const void *bytes, size_t length)
{
    IOLockLock(gControlLock);
    const bool active = gControlClient && gControlClient->session == session;
    const uint32_t unit = active ? gControlClient->unit : 0u;
    IOLockUnlock(gControlLock);
    if (!active) return NW_CONTROL_SEND_CLOSED;
    const errno_t result = ctl_enqueuedata(gControlRef, unit, const_cast<void *>(bytes), length, CTL_DATA_EOR);
    if (!result) return NW_CONTROL_SEND_OK;
    if (result == ENOBUFS || result == EWOULDBLOCK) return NW_CONTROL_SEND_AGAIN;
    return NW_CONTROL_SEND_CLOSED;
}

void controlWake(void *) { baldur_wifi_runtime_wake(); }

int controlStart(void)
{
    if (gControlRef) return 0;
    if (!gControlLock) gControlLock = IOLockAlloc();
    if (!gControlLock) return ENOMEM;
    kern_ctl_reg reg = {};
    strlcpy(reg.ctl_name, NW_CONTROL_NAME, sizeof(reg.ctl_name));
    reg.ctl_flags = CTL_FLAG_PRIVILEGED | CTL_FLAG_REG_EXTENDED;
    reg.ctl_sendsize = 256u * 1024u;
    reg.ctl_recvsize = 512u * 1024u;
    reg.ctl_connect = controlConnect;
    reg.ctl_disconnect = controlDisconnect;
    reg.ctl_send = controlReceive;
    reg.ctl_getopt = controlGetOption;
    reg.ctl_rcvd = controlReceived;
    const errno_t rc = ctl_register(&reg, &gControlRef);
    if (rc) return rc;
    const nw_control_transport transport = {nullptr, controlSend, controlWake};
    const int status = nw_wifi_control_transport_set(&transport);
    if (status) {
        ctl_deregister(gControlRef);
        gControlRef = nullptr;
        return controlError(status);
    }
    return 0;
}

void logDiscoveredBss(void)
{
    const int n = nw_wifi_bss_count();
    if (n <= 0) return;
    const int show = n < 8 ? n : 8;
    for (int i = 0; i < show; ++i) {
        nw_bss_info b = {};
        if (nw_wifi_bss_get(i, &b) != 0) continue;
        char ssid[33] = {};
        const unsigned sl = b.ssid_len <= 32u ? b.ssid_len : 32u;
        for (unsigned k = 0; k < sl; ++k) {
            uint8_t c = b.ssid[k];
            ssid[k] = (c >= 0x20u && c < 0x7fu) ? static_cast<char>(c) : '?';
        }
        printf("[BALDUR-WIFI] BSS[%d] '%s' %02x:%02x:%02x:%02x:%02x:%02x %uMHz %ddBm\n",
               i, ssid, b.bssid[0], b.bssid[1], b.bssid[2], b.bssid[3], b.bssid[4], b.bssid[5],
               b.freq_mhz, static_cast<int>(b.signal_dbm));
    }
}

void wifiWorker(void *, wait_result_t)
{
    thread_set_thread_name(current_thread(), "baldur-ath12k");
    uint32_t delaySec = 5u;
    (void)PE_parse_boot_argn("baldur-wifi-delay", &delaySec, sizeof(delaySec));
    if (delaySec > 60u) delaySec = 60u;
    if (delaySec > 0u) IOSleep(delaySec * 1000u);
    printf("[BALDUR-WIFI] Ath12kWifi worker start (mode=%d delay=%us)\n", gBootMode, delaySec);
    publishMacToDT();

    /* Wait for UFS modem_a/b FAT32 BEFORE powering WCN7860 so PBL BHI never times out. */
    gDiagPhase = 1u;
    gDiagStep = "wait modem_a";
    if (gBootMode == 1) {
        int fwErr = ENODEV;
        for (unsigned tries = 0; tries < 120u; ++tries) {
            fwErr = baldur_wifi_fw_open();
            if (!fwErr) break;
            IOSleep(500);
        }
        if (fwErr) {
            gLastErr = fwErr;
            __atomic_store_n(&gWifiSettled, -1, __ATOMIC_RELEASE);
            printf("[BALDUR-WIFI] modem_a firmware unavailable: %d\n", fwErr);
            thread_terminate(current_thread());
            return;
        }
        const uint8_t *amss = nullptr;
        size_t amssSize = 0;
        if (pFwGet("amss.bin", &amss, &amssSize) != 0 || amssSize == 0) {
            gLastErr = ENOENT;
            __atomic_store_n(&gWifiSettled, -1, __ATOMIC_RELEASE);
            printf("[BALDUR-WIFI] amss.bin (peach/amss20.bin) load failed\n");
            thread_terminate(current_thread());
            return;
        }
    }

    gDiagPhase = 2u;
    gDiagStep = "pcie0 link";
    int err = baldur_wifi_hw_link();
    if (err) {
        gLastErr = err;
        gDiagStep = baldur_wifi_hw_step();
        __atomic_store_n(&gWifiSettled, -1, __ATOMIC_RELEASE);
        printf("[BALDUR-WIFI] hw_link failed in %s: %d\n", gDiagStep, err);
        thread_terminate(current_thread());
        return;
    }

    baldur_wifi_ep ep = {};
    err = baldur_wifi_hw_endpoint(&ep);
    if (err) {
        gLastErr = err;
        gDiagStep = "endpoint";
        __atomic_store_n(&gWifiSettled, -1, __ATOMIC_RELEASE);
        printf("[BALDUR-WIFI] hw_endpoint failed: %d\n", err);
        thread_terminate(current_thread());
        return;
    }
    gDbi = ep.dbi;
    gNwBar = static_cast<volatile uint32_t *>(ep.bar);

    uint32_t mib = BALDUR_WIFI_DMA_MIB_DEF;
    (void)PE_parse_boot_argn("baldur-wifi-dma-mib", &mib, sizeof(mib));
    gDiagPhase = 4u;
    gDiagStep = "smmu arena";
    baldur_wifi_arena arena = {};
    err = baldur_wifi_hw_dma(mib, &arena);
    if (err) {
        gLastErr = err;
        __atomic_store_n(&gWifiSettled, -1, __ATOMIC_RELEASE);
        printf("[BALDUR-WIFI] hw_dma(%u MiB) failed: %d\n", mib, err);
        thread_terminate(current_thread());
        return;
    }

    if (gBootMode == 2) {
        gDiagStep = "probe ok";
        __atomic_store_n(&gWifiSettled, 1, __ATOMIC_RELEASE);
        printf("[BALDUR-WIFI] Phase 1-4 probe PASS (WCN7860 %#x, bank %u slot %u, arena %zu B)\n",
               ep.device_id, arena.bank, arena.slot, arena.bytes);
        thread_terminate(current_thread());
        return;
    }

    if (!arenaInit(arena)) {
        gLastErr = ENOMEM;
        gDiagStep = "arena init";
        __atomic_store_n(&gWifiSettled, -1, __ATOMIC_RELEASE);
        printf("[BALDUR-WIFI] arenaInit failed\n");
        thread_terminate(current_thread());
        return;
    }

    gDiagPhase = 5u;
    gDiagStep = "bus master";
    err = baldur_wifi_hw_master(1);
    if (err) {
        gLastErr = err;
        __atomic_store_n(&gWifiSettled, -1, __ATOMIC_RELEASE);
        printf("[BALDUR-WIFI] hw_master(1) failed: %d\n", err);
        thread_terminate(current_thread());
        return;
    }

    static const struct lx_platform plat = {
        pNowMs, pSleepMs, pPoll, pLog, pHalt, pAlloc, pFree,
        pDmaAlloc, pDmaFree, pDmaMap, pDmaSync, pFwGet,
        pNowNs, pBootNs, pBusyDelayUs, _disable_preemption, _enable_preemption,
    };
    nw_wifi_set_platform(&plat);

    static struct nw_board board = {};
    board.bar = const_cast<void *>(ep.bar);
    board.bar_len = ep.bar_len;
    board.device_id = ep.device_id;
    board.msi_cap = ep.msi_cap;
    board.irq_base = 1000;
    board.cfg_read = pCfgRead;
    board.cfg_write = pCfgWrite;
    board.msi_target = pMsiTarget;
    board.map_phys = nullptr;
    uint32_t diagFlag = 0u;
    (void)PE_parse_boot_argn("log-wifi", &diagFlag, sizeof(diagFlag));
    board.diagnostics = diagFlag;
    uint32_t mrrs = 512u;
    (void)PE_parse_boot_argn("wifi-mrrs", &mrrs, sizeof(mrrs));
    board.pci_mrrs = static_cast<uint16_t>(mrrs);

    const int ctlRc = controlStart();
    if (ctlRc) {
        printf("[BALDUR-WIFI] control socket register failed: %d\n", ctlRc);
    }

    gDiagPhase = 6u;
    gDiagStep = "nw_wifi_start";
    printf("[BALDUR-WIFI] starting official Ath12kWifi (dev=%#x msi_cap=%#x arena=%zu B @ %#llx)\n",
           ep.device_id, ep.msi_cap, arena.bytes, (unsigned long long)arena.iova);

    const int rc = nw_wifi_start(&plat, &board);
    if (rc) {
        gLastErr = rc;
        gDiagStep = "nw_wifi_start failed";
        __atomic_store_n(&gWifiSettled, -1, __ATOMIC_RELEASE);
        printf("[BALDUR-WIFI] nw_wifi_start failed: %d\n", rc);
        (void)baldur_wifi_hw_master(0);
        thread_terminate(current_thread());
        return;
    }

    __atomic_store_n(&gWifiSettled, 1, __ATOMIC_RELEASE);
    gDiagPhase = 7u;
    gDiagStep = "running";
    (void)msiAttach();
    nw_wifi_irq_mode(msiTrusted() ? 1 : 0);

    uint64_t nextReport = pNowMs() + 5000ull;
    uint64_t sliceStarted = pNowNs();
    uint64_t activeAt = pNowMs();
    uint32_t lastBssLogged = 0u;
    uint32_t lastScans = 0u;
    uint32_t autoScan = 0u;
    (void)PE_parse_boot_argn("baldur-wifi-autoscan", &autoScan, sizeof(autoScan));
    bool initialScanKicked = (autoScan == 0u);

    for (;;) {
        const int busy = nw_wifi_step();

        if (!gNetRadioReady && nw_wifi_stats.stage >= 4u) {
            gNetRadioReady = true;
            gDiagPhase = 10u;
            gDiagStep = "ready";
            nw_wifi_status st = {};
            nw_wifi_status_get(&st);
            printf("[BALDUR-WIFI] Ath12kWifi stage=%u READY mac=%02x:%02x:%02x:%02x:%02x:%02x ch=%u\n",
                   nw_wifi_stats.stage,
                   st.mac[0], st.mac[1], st.mac[2], st.mac[3], st.mac[4], st.mac[5],
                   st.channels);
            baldur_wifi_net_radio_ready(st.mac);
        }

        if (gNetRadioReady && !initialScanKicked && !nw_wifi_teardown_pending()) {
            initialScanKicked = true;
            static const uint32_t kInitFreqs[] = {
                2412, 2417, 2422, 2427, 2432, 2437, 2442, 2447, 2452, 2457, 2462, 2467, 2472,
                5180, 5200, 5220, 5240, 5745, 5765, 5785, 5805, 5825,
            };
            const int scRc = nw_wifi_scan_frequencies(
                nullptr, 0, kInitFreqs, sizeof(kInitFreqs) / sizeof(kInitFreqs[0]));
            printf("[BALDUR-WIFI] autoscan (22 dual-band ch) -> %d\n", scRc);
        }

        msiConfirm();

        const uint64_t now = pNowMs();
        if (!busy) {
            if (msiTrusted()) {
                const unsigned wait = nw_wifi_wait_ms(1000u);
                if (wait) msiWait(wait);
            } else {
                unsigned waitMs = 1u;
                if (gNetRadioReady && nw_wifi_stats.scans == lastScans &&
                    (now - activeAt) >= 2000ull && !nw_wifi_teardown_pending()) {
                    nw_wifi_status st = {};
                    nw_wifi_status_get(&st);
                    if (st.state == NW_STA_OFF || st.state == NW_STA_IDLE) {
                        nw_wifi_irq_mode(1);
                        const unsigned maxW = (now - activeAt >= 30000ull) ? 20u : 10u;
                        const unsigned w = nw_wifi_wait_ms(maxW);
                        nw_wifi_irq_mode(0);
                        if (w > 1u) waitMs = w;
                    } else {
                        activeAt = now;
                    }
                } else if (nw_wifi_stats.scans != lastScans) {
                    lastScans = nw_wifi_stats.scans;
                    activeAt = now;
                }
                msiWait(waitMs);
            }
            sliceStarted = pNowNs();
        } else {
            activeAt = now;
            if (pNowNs() - sliceStarted >= 4000000ull) {
                thread_yield_to_preemption();
                sliceStarted = pNowNs();
            }
        }

        if (now >= nextReport) {
            nextReport = now + (lastBssLogged == 0u ? 5000ull : 20000ull);
            nw_wifi_status st = {};
            nw_wifi_status_get(&st);
            const int bss = nw_wifi_bss_count();
            const unsigned ctlUp = (gControlClient != nullptr) ? 1u : 0u;
            printf("[BALDUR-WIFI] ath12k stage=%u sta=%u ctl=%u scans=%u bss=%d beacons=%u frames=%u msi=%u/%08x dma=%zu/%zuM\n",
                   nw_wifi_stats.stage, st.state, ctlUp, nw_wifi_stats.scans, bss,
                   nw_wifi_stats.beacons, nw_wifi_stats.frames,
                   gMsiCount, gMsiBits, gArena.used >> 20, gArena.bytes >> 20);
            if (bss > 0 && static_cast<uint32_t>(bss) != lastBssLogged) {
                lastBssLogged = static_cast<uint32_t>(bss);
                logDiscoveredBss();
            }
        }
    }
}

}  // namespace

extern "C" {

void baldur_wifi_logf(int level, const char *fmt, ...)
{
    char line[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    pLog(level, line);
}

void baldur_wifi_runtime_wake(void)
{
    __atomic_store_n(&gMsiWake, 1u, __ATOMIC_RELEASE);
    thread_wakeup(reinterpret_cast<event_t>(const_cast<uint32_t *>(&gMsiWake)));
}

int baldur_wifi_settle_state(void)
{
    return __atomic_load_n(&gWifiSettled, __ATOMIC_ACQUIRE);
}

void baldur_wifi_diag(uint32_t *outPhase, const char **outStep, int *outErr,
                      uint32_t *outBss, uint32_t *outState)
{
    if (outPhase) *outPhase = gNetRadioReady ? (10u + nw_wifi_stats.stage) : gDiagPhase;
    if (outStep)  *outStep  = gDiagStep;
    if (outErr)   *outErr   = gLastErr ? gLastErr : nw_wifi_stats.last_err;
    if (outBss) {
        const int c = gNetRadioReady ? nw_wifi_bss_count() : 0;
        *outBss = (c > 0) ? static_cast<uint32_t>(c) : nw_wifi_stats.bss_seen;
    }
    if (outState) {
        if (gNetRadioReady) {
            nw_wifi_status st = {};
            nw_wifi_status_get(&st);
            *outState = st.state;
        } else {
            *outState = 0u;
        }
    }
}

void native_baldur_wifi_start(void)
{
    int mode = 0;
    (void)PE_parse_boot_argn("baldur-wifi", &mode, sizeof(mode));
    if (mode <= 0) return;
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    gBootMode = mode;
    if (mode == 1) {
        baldur_wifi_net_start();
    }
    thread_t thread = nullptr;
    if (kernel_thread_start(wifiWorker, nullptr, &thread) == KERN_SUCCESS) {
        thread_deallocate(thread);
    } else {
        gLastErr = ENOMEM;
        gDiagStep = "thread start";
    }
}

}  // extern "C"
