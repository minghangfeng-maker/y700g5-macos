// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * BALDUR (Lenovo Legion Tab Y700 Gen 5 / TB323FU / SM8850P) WCN7860 Brahma 2.0
 * Bluetooth Driver over QUP3 SE5 GENI HS-UART (0x01994000, pure PIO/FIFO).
 *
 * Opt-in via boot-arg:
 *   baldur-bt=0 (default): completely inert
 *   baldur-bt=1: full 3.2 Mbps HS-UART bring-up (with 115200 fallback) + /dev/cu.BLTH
 *   baldur-bt=2: force 115200 baud bring-up + /dev/cu.BLTH
 *   baldur-bt-lerdy=1 (default 1): synthetic LE DLC/PHY stall assist
 *   baldur-bt-lefast=1 (default 1): tighten BLE HID intervals to 7.5-8.75 ms
 *
 * Hardware verified against upstream/tb323fu-linux/kernel/dts/baldur-wifi.dtsi:
 *   - QUP3 SE5 UART18: 0x01994000 (0x4000), QUP3 common: 0x019c0000, GIC SPI 587 (INTID 619)
 *   - GCC vote 0x52018 bits {8,9,10,11,17}, halt 0x233f0/4/8/2340c/a8630, RCG 0xa8640
 *   - TLMM (0x0f100000): GPIO 24 (CTS), 25 (RTS), 26 (TX), 27 (RX) func=1; GPIO 18 sw_ctrl
 *   - Power: shared WCN7860 RPMh rails + pmk8850@0 gpio3 sleep_clk + pmh0104@9 gpio5 bt_en
 *   - Firmware: loaded directly from tablet UFS bluetooth_a/bluetooth_b FAT partition
 *     (image/brhbtfw20.tlv + image/brhbtnv20.bin), zero bytes added to boot_a.img
 *   - Front-end: /dev/cu.BLTH (qbt_tty.c) + /arm-io/bluetooth + IOService("bluetooth")
 */
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/c++/OSData.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include <sys/errno.h>

#include "BaldurBluetooth.h"
#include "qbt_transport.h"

extern "C" {
IOReturn armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context,
                           uint32_t *readback, uint64_t *router) __attribute__((weak_import));
volatile uint32_t baldur_bt_stats[16] = {};
}

namespace {

constexpr uint64_t kGcc      = 0x00100000ULL;
constexpr uint64_t kTlmm     = 0x0f100000ULL;
constexpr uint64_t kUartSe   = 0x01994000ULL;
constexpr uint64_t kQup3Cmn  = 0x019c0000ULL;
constexpr uint32_t kBtIntid  = 619u; // QUP3 SE5 UART18: GIC SPI 587 + 32

constexpr uint32_t kVoteOff    = 0x52018u;
constexpr uint32_t kVoteBits   = (1u << 8) | (1u << 9) | (1u << 10) | (1u << 11) | (1u << 17);
constexpr uint32_t kHaltMAhb   = 0x233f0u;
constexpr uint32_t kHaltSAhb   = 0x233f4u;
constexpr uint32_t kHaltCore   = 0x233f8u;
constexpr uint32_t kHaltCore2x = 0x2340cu;
constexpr uint32_t kHaltS5     = 0xa8630u;
constexpr uint32_t kRcgS5      = 0xa8640u;

constexpr uint32_t kGeniForceDef   = 0x0020u;
constexpr uint32_t kGeniOutput     = 0x0024u;
constexpr uint32_t kGeniCgc        = 0x0028u;
constexpr uint32_t kGeniMClk       = 0x0048u;
constexpr uint32_t kGeniSClk       = 0x004cu;
constexpr uint32_t kGeniFwRev      = 0x0068u;
constexpr uint32_t kGeniClkSel     = 0x007cu;
constexpr uint32_t kGeniLoopback   = 0x022cu;
constexpr uint32_t kGeniDmaMode    = 0x0258u;
constexpr uint32_t kGeniTxCfg      = 0x025cu;
constexpr uint32_t kGeniTxPack0    = 0x0260u;
constexpr uint32_t kGeniTxPack1    = 0x0264u;
constexpr uint32_t kGeniTxWord     = 0x0268u;
constexpr uint32_t kGeniTxStop     = 0x026cu;
constexpr uint32_t kUartTxTransLen = 0x0270u;
constexpr uint32_t kGeniRxCfg      = 0x0280u;
constexpr uint32_t kGeniRxPack0    = 0x0284u;
constexpr uint32_t kGeniRxPack1    = 0x0288u;
constexpr uint32_t kGeniRxWord     = 0x028cu;
constexpr uint32_t kGeniRxStale    = 0x0294u;
constexpr uint32_t kGeniTxParity   = 0x02a4u;
constexpr uint32_t kGeniRxParity   = 0x02a8u;
constexpr uint32_t kGeniManualRfr  = 0x02acu;
constexpr uint32_t kGeniMCmd0      = 0x0600u;
constexpr uint32_t kGeniMIrqSt     = 0x0610u;
constexpr uint32_t kGeniMIrqEn     = 0x0614u;
constexpr uint32_t kGeniMIrqClr    = 0x0618u;
constexpr uint32_t kGeniSCmd0      = 0x0630u;
constexpr uint32_t kGeniSCmdCtrl   = 0x0634u;
constexpr uint32_t kGeniSIrqSt     = 0x0640u;
constexpr uint32_t kGeniSIrqEn     = 0x0644u;
constexpr uint32_t kGeniSIrqClr    = 0x0648u;
constexpr uint32_t kGeniTxFifo     = 0x0700u;
constexpr uint32_t kGeniRxFifo     = 0x0780u;
constexpr uint32_t kGeniTxFifoSt   = 0x0800u;
constexpr uint32_t kGeniRxFifoSt   = 0x0804u;
constexpr uint32_t kGeniRxWm       = 0x0810u;
constexpr uint32_t kGeniRxRfrWm    = 0x0814u;
constexpr uint32_t kGeniIos        = 0x0908u;
constexpr uint32_t kGeniDmaTxClr   = 0x0c44u;
constexpr uint32_t kGeniDmaRxClr   = 0x0d44u;
constexpr uint32_t kGeniSeGsiEn    = 0x0e18u;
constexpr uint32_t kGeniSeIrqEn    = 0x0e1cu;
constexpr uint32_t kGeniSeGsiCfg   = 0x0e30u;

constexpr uint32_t kSeIrqS         = (1u << 3);
constexpr uint32_t kSIrqRxMask     = (1u << 26) | (1u << 27); // S_RX_FIFO_WATERMARK | S_RX_FIFO_LAST
constexpr uint32_t kSIrqErrMask    = (3u << 9) | (3u << 11) | (3u << 24);

constexpr uint8_t kQcaBaud115200   = 0x00u;
constexpr uint8_t kQcaBaud3200000  = 0x11u;

struct Region {
    IOMemoryMap *map;
    uintptr_t va;
};

bool mapRegion(uint64_t phys, uint64_t len, Region &r) {
    IODeviceMemory *m = IODeviceMemory::withRange(phys, len);
    if (!m) return false;
    r.map = m->map(kIOMapAnywhere | kIOMapInhibitCache);
    m->release();
    r.va = r.map ? static_cast<uintptr_t>(r.map->getVirtualAddress()) : 0;
    return r.va != 0;
}

void unmapRegion(Region &r) {
    if (r.map) r.map->release();
    r.map = nullptr;
    r.va = 0;
}

inline uint32_t rd32(uintptr_t b, uint32_t o) {
    return *reinterpret_cast<volatile uint32_t *>(b + o);
}

inline void wr32(uintptr_t b, uint32_t o, uint32_t v) {
    *reinterpret_cast<volatile uint32_t *>(b + o) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

uint64_t nowMs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

struct BtLeLink {
    uint32_t h1;
    uint64_t featMs;
    uint8_t  flags;
    uint8_t  step;
};

struct BtH4Parser {
    uint8_t  state;
    uint8_t  type;
    uint8_t  hdrNeed;
    uint8_t  hdrGot;
    uint8_t  hdr[4];
    uint32_t bodyRem;
    uint32_t bodyGot;
    uint8_t  buf[264];
};

struct BtTxFramer {
    uint8_t  state;
    uint8_t  type;
    uint8_t  hdrNeed;
    uint8_t  hdrGot;
    uint8_t  hdr[4];
    uint32_t bodyRem;
    uint32_t cmdLen;
    uint8_t  cmdBuf[260];
};

struct BtLeAssist {
    static constexpr uint32_t kMaxLinks = 8u;
    bool       enabled;
    bool       fastInterval;
    BtLeLink   links[kMaxLinks];
    BtH4Parser rxH4;
    BtH4Parser txH4;
    BtTxFramer txFramer;
    uint32_t   injLen;
    uint32_t   injPhy;
    uint32_t   fastRewrites;
    uint32_t   logged;
};

struct BtCtx {
    Region gccVote, gccHalt, gccS5, tlmmPins, qup3, se;
    IOService *radio;
    uint8_t bdaddr[6];
    uint32_t activeBaud;
    uint32_t oversampling;
    bool rcgUnlocked;
    uint64_t dfsHz[8];
    bool uartReady;
    bool fwLoaded;
    bool irqAttached;
    volatile uint32_t wakeFlag;
    volatile int powerReq;
    volatile uint64_t irqCount;
    static constexpr uint32_t kRxRingCap = 32768u;
    uint8_t rxRing[kRxRingCap];
    uint32_t rxHead, rxLen, rxMaxLen, rxSynthRem;
    uint64_t rxBackp, lineErrs;
    bool rtsPaused;
    BtLeAssist le;
};

BtCtx *gBt = nullptr;

BtLeLink *btLeFind(BtLeAssist &le, uint32_t h1) {
    for (uint32_t i = 0u; i < BtLeAssist::kMaxLinks; ++i) {
        if (le.links[i].h1 == h1) return &le.links[i];
    }
    return nullptr;
}

void btLeResetLinks(BtLeAssist &le) {
    memset(le.links, 0, sizeof(le.links));
}

void btLeOnRxEvent(BtLeAssist &le, const uint8_t *ev, uint32_t len) {
    if (!le.enabled || len < 2u || (uint32_t)ev[1] + 2u != len) return;
    if (ev[0] == 0x05u && len >= 6u) {
        if (ev[2] == 0u) {
            const uint32_t h1 = (((uint32_t)ev[3] | ((uint32_t)ev[4] << 8)) & 0xfffu) + 1u;
            if (BtLeLink *s = btLeFind(le, h1)) memset(s, 0, sizeof(*s));
        }
        return;
    }
    if (ev[0] != 0x3eu || len < 3u) return;
    const uint8_t sub = ev[2];
    if ((sub == 0x01u || sub == 0x0au || sub == 0x29u) && len >= 6u) {
        if (ev[3] != 0u) return;
        const uint32_t h1 = (((uint32_t)ev[4] | ((uint32_t)ev[5] << 8)) & 0xfffu) + 1u;
        const uint32_t off = (sub == 0x01u) ? 14u : 26u;
        if (len >= off + 6u && le.logged++ < 64u) {
            const uint32_t iv = (uint32_t)ev[off] | ((uint32_t)ev[off + 1u] << 8);
            const uint32_t lat = (uint32_t)ev[off + 2u] | ((uint32_t)ev[off + 3u] << 8);
            const uint32_t to = (uint32_t)ev[off + 4u] | ((uint32_t)ev[off + 5u] << 8);
            const uint32_t ms100 = iv * 125u;
            printf("[BALDUR-BT] le-conn sub=0x%02x h=0x%03x int=%u(%u.%02ums) lat=%u to=%u\n",
                   sub, h1 - 1u, iv, ms100 / 100u, ms100 % 100u, lat, to);
        }
        BtLeLink *s = btLeFind(le, h1);
        if (!s) s = btLeFind(le, 0u);
        if (!s) return;
        memset(s, 0, sizeof(*s));
        s->h1 = h1;
    } else if (sub == 0x03u && len >= 12u) {
        if (ev[3] == 0u && le.logged++ < 64u) {
            const uint32_t h = ((uint32_t)ev[4] | ((uint32_t)ev[5] << 8)) & 0xfffu;
            const uint32_t iv = (uint32_t)ev[6] | ((uint32_t)ev[7] << 8);
            const uint32_t lat = (uint32_t)ev[8] | ((uint32_t)ev[9] << 8);
            const uint32_t to = (uint32_t)ev[10] | ((uint32_t)ev[11] << 8);
            const uint32_t ms100 = iv * 125u;
            printf("[BALDUR-BT] le-upd h=0x%03x int=%u(%u.%02ums) lat=%u to=%u\n",
                   h, iv, ms100 / 100u, ms100 % 100u, lat, to);
        }
    } else if (sub == 0x04u && len >= 14u) {
        if (ev[3] != 0u) return;
        const uint32_t h1 = (((uint32_t)ev[4] | ((uint32_t)ev[5] << 8)) & 0xfffu) + 1u;
        BtLeLink *s = btLeFind(le, h1);
        if (!s || s->featMs != 0ULL) return;
        const uint64_t t = nowMs();
        s->featMs = t ? t : 1ULL;
        s->flags |= ((ev[6] & 0x20u) ? 1u : 0u) | ((ev[7] & 0x01u) ? 2u : 0u);
    } else if (sub == 0x07u && len >= 5u) {
        const uint32_t h1 = (((uint32_t)ev[3] | ((uint32_t)ev[4] << 8)) & 0xfffu) + 1u;
        if (BtLeLink *s = btLeFind(le, h1)) s->flags |= 4u;
    } else if (sub == 0x0cu && len >= 6u) {
        const uint32_t h1 = (((uint32_t)ev[4] | ((uint32_t)ev[5] << 8)) & 0xfffu) + 1u;
        if (BtLeLink *s = btLeFind(le, h1)) s->flags |= 8u;
    }
}

void btLeOnTxAcl(BtLeAssist &le, const uint8_t *acl, uint32_t totalLen) {
    if (!le.enabled || totalLen < 9u) return;
    const uint32_t aclLen = (uint32_t)acl[2] | ((uint32_t)acl[3] << 8);
    const uint32_t l2Len  = (uint32_t)acl[4] | ((uint32_t)acl[5] << 8);
    if (aclLen != totalLen - 4u || l2Len < totalLen - 8u) return;
    const uint32_t hf = (uint32_t)acl[0] | ((uint32_t)acl[1] << 8);
    if (((hf >> 12) & 3u) == 1u) return;
    BtLeLink *s = btLeFind(le, (hf & 0xfffu) + 1u);
    if (!s || (s->flags & 16u)) return;
    const uint32_t cid = (uint32_t)acl[6] | ((uint32_t)acl[7] << 8);
    const uint8_t op = acl[8];
    if ((cid == 4u && op >= 0x02u && op <= 0x12u && !(op & 1u)) || (cid == 6u && op == 0x01u)) {
        s->flags |= 16u;
    }
}

void btH4Feed(BtH4Parser &p, BtLeAssist &le, bool isRx, const uint8_t *data, uint32_t n) {
    for (uint32_t i = 0u; i < n; ++i) {
        const uint8_t ch = data[i];
        if (p.state == 0u) {
            if (ch == 0x01u)      { p.type = ch; p.hdrNeed = 3u; }
            else if (ch == 0x02u) { p.type = ch; p.hdrNeed = 4u; }
            else if (ch == 0x03u) { p.type = ch; p.hdrNeed = 3u; }
            else if (ch == 0x04u) { p.type = ch; p.hdrNeed = 2u; }
            else if (ch == 0x05u) { p.type = ch; p.hdrNeed = 4u; }
            else continue;
            p.hdrGot = 0u;
            p.bodyGot = 0u;
            p.bodyRem = 0u;
            p.state = 1u;
            continue;
        }
        if (p.state == 1u) {
            p.hdr[p.hdrGot++] = ch;
            if (p.hdrGot < p.hdrNeed) continue;
            if (p.type == 0x04u)      p.bodyRem = p.hdr[1];
            else if (p.type == 0x01u) p.bodyRem = p.hdr[2];
            else if (p.type == 0x03u) p.bodyRem = p.hdr[2];
            else if (p.type == 0x02u) p.bodyRem = (uint32_t)p.hdr[2] | ((uint32_t)p.hdr[3] << 8);
            else                      p.bodyRem = (uint32_t)p.hdr[2] | (((uint32_t)p.hdr[3] & 0x3fu) << 8);
            memcpy(p.buf, p.hdr, p.hdrNeed);
            p.bodyGot = 0u;
            if (p.bodyRem == 0u) {
                if (isRx && p.type == 0x04u) {
                    btLeOnRxEvent(le, p.buf, p.hdrNeed);
                } else if (!isRx && p.type == 0x01u && p.hdr[0] == 0x03u && p.hdr[1] == 0x0cu) {
                    btLeResetLinks(le);
                }
                p.state = 0u;
            } else {
                p.state = 2u;
            }
            continue;
        }
        const uint32_t pos = p.hdrNeed + p.bodyGot;
        if (pos < sizeof(p.buf)) p.buf[pos] = ch;
        p.bodyGot++;
        if (p.bodyGot >= p.bodyRem) {
            const uint32_t total = p.hdrNeed + p.bodyGot;
            if (isRx && p.type == 0x04u && total <= sizeof(p.buf)) {
                btLeOnRxEvent(le, p.buf, total);
            } else if (!isRx && p.type == 0x02u) {
                btLeOnTxAcl(le, p.buf, total);
            }
            p.state = 0u;
        }
    }
}

bool btLeTick(BtCtx *b) {
    BtLeAssist &le = b->le;
    if (!le.enabled || b->rxLen != 0u || le.rxH4.state != 0u || !qbt_transport_active()) return false;
    const uint64_t now = nowMs();
    for (uint32_t i = 0u; i < BtLeAssist::kMaxLinks; ++i) {
        BtLeLink &s = le.links[i];
        if (s.h1 == 0u || s.featMs == 0ULL || (s.flags & 16u)) continue;
        const uint32_t h = s.h1 - 1u;
        while (s.step < 3u && now >= s.featMs && (now - s.featMs) >= 750ULL * (uint64_t)(s.step + 1u)) {
            const uint8_t step = ++s.step;
            uint8_t pkt[14];
            uint32_t pktLen = 0u;
            const char *kind = nullptr;
            if ((step == 1u || step == 3u) && (s.flags & 1u) && !(s.flags & 4u)) {
                const uint8_t dlc[14] = {
                    0x04u, 0x3eu, 0x0bu, 0x07u,
                    (uint8_t)h, (uint8_t)(h >> 8),
                    27u, 0u, 0x48u, 0x01u, 27u, 0u, 0x48u, 0x01u
                };
                memcpy(pkt, dlc, sizeof(dlc));
                pktLen = sizeof(dlc);
                le.injLen++;
                kind = "DLC";
            } else if (step == 2u && (s.flags & 2u) && !(s.flags & 8u)) {
                const uint8_t phy[9] = {
                    0x04u, 0x3eu, 0x06u, 0x0cu, 0x00u,
                    (uint8_t)h, (uint8_t)(h >> 8), 0x01u, 0x01u
                };
                memcpy(pkt, phy, sizeof(phy));
                pktLen = sizeof(phy);
                le.injPhy++;
                kind = "PHY";
            } else {
                continue;
            }
            b->rxHead = 0u;
            memcpy(b->rxRing, pkt, pktLen);
            b->rxLen = pktLen;
            b->rxSynthRem = pktLen;
            if (le.logged++ < 32u) {
                printf("[BALDUR-BT] lerdy %s h=0x%03x s=%u\n", kind, h, step);
            }
            return true;
        }
    }
    return false;
}

void btOnWake(void *ctx) {
    BtCtx *b = static_cast<BtCtx *>(ctx);
    if (b) {
        __atomic_store_n(&b->wakeFlag, 1u, __ATOMIC_RELEASE);
        thread_wakeup(event_t(&b->wakeFlag));
    }
}

void btWaitMs(BtCtx *b, uint32_t ms) {
    if (__atomic_exchange_n(&b->wakeFlag, 0u, __ATOMIC_ACQ_REL)) return;
    assert_wait_timeout(event_t(&b->wakeFlag), THREAD_UNINT, ms, 1000u * NSEC_PER_USEC);
    if (__atomic_exchange_n(&b->wakeFlag, 0u, __ATOMIC_ACQ_REL)) {
        clear_wait(current_thread(), THREAD_AWAKENED);
        return;
    }
    thread_block(THREAD_CONTINUE_NULL);
}

void btUartIrq(void *ctx) {
    BtCtx *b = static_cast<BtCtx *>(ctx);
    if (!b || !b->se.va) return;
    if ((rd32(b->se.va, kGeniSeIrqEn) & kSeIrqS) == 0u) return;
    if ((rd32(b->se.va, kGeniSIrqSt) & rd32(b->se.va, kGeniSIrqEn)) == 0u) return;
    wr32(b->se.va, kGeniSeIrqEn, 0u);
    (void)__atomic_add_fetch(&b->irqCount, 1u, __ATOMIC_RELAXED);
    btOnWake(b);
}

int btOnPower(void *ctx, bool enable) {
    BtCtx *b = static_cast<BtCtx *>(ctx);
    if (!b) return -1;
    printf("[BALDUR-BT] btOnPower(%d) queued\n", enable ? 1 : 0);
    __atomic_store_n(&b->powerReq, enable ? 1 : -1, __ATOMIC_RELEASE);
    btOnWake(b);
    return 0;
}

uint32_t uartRxDrainToRing(BtCtx *b) {
    if (!b || !b->se.va) return 0u;
    const uintptr_t seVa = b->se.va;
    const uint32_t sirq = rd32(seVa, kGeniSIrqSt);
    if (sirq & kSIrqErrMask) b->lineErrs++;
    const uint32_t st = rd32(seVa, kGeniRxFifoSt);
    uint32_t words = st & 0x01ffffffu;
    uint32_t got = 0;
    while (words-- > 0u) {
        if (b->rxLen >= BtCtx::kRxRingCap) {
            if (!b->rtsPaused) {
                wr32(seVa, kGeniManualRfr, 0x80000002u);
                b->rtsPaused = true;
            }
            b->rxBackp++;
            break;
        }
        const uint8_t ch = (uint8_t)(rd32(seVa, kGeniRxFifo) & 0xffu);
        b->rxRing[(b->rxHead + b->rxLen) % BtCtx::kRxRingCap] = ch;
        b->rxLen++;
        got++;
    }
    if (b->rxLen > b->rxMaxLen) b->rxMaxLen = b->rxLen;
    if (b->rxLen >= BtCtx::kRxRingCap / 2u && !b->rtsPaused) {
        wr32(seVa, kGeniManualRfr, 0x80000002u);
        b->rtsPaused = true;
    }
    if (got || sirq) {
        wr32(seVa, kGeniSIrqClr, sirq ? sirq : 0xffffffffu);
        baldur_bt_stats[7] += got;
    }
    return got;
}

bool uartTxBytes(uintptr_t seVa, const uint8_t *buf, uint32_t len, BtCtx *rxDrainCtx = nullptr) {
    if (!len) return true;
    wr32(seVa, kGeniMIrqClr, 0xffffffffu);
    wr32(seVa, kUartTxTransLen, len);
    wr32(seVa, kGeniMCmd0, (1u << 27)); // UART_START_TX
    for (uint32_t i = 0; i < len; ++i) {
        for (unsigned t = 0; t < 100000u; ++t) {
            if (rxDrainCtx && (rd32(seVa, kGeniRxFifoSt) & 0x01ffffffu)) {
                (void)uartRxDrainToRing(rxDrainCtx);
            }
            if ((rd32(seVa, kGeniTxFifoSt) & 0x0fffffffu) < 14u) break;
            IODelay(1);
        }
        wr32(seVa, kGeniTxFifo, buf[i]);
    }
    for (unsigned t = 0; t < 200000u; ++t) {
        if (rxDrainCtx && (rd32(seVa, kGeniRxFifoSt) & 0x01ffffffu)) {
            (void)uartRxDrainToRing(rxDrainCtx);
        }
        if (rd32(seVa, kGeniMIrqSt) & 1u) {
            wr32(seVa, kGeniMIrqClr, 1u);
            baldur_bt_stats[6] += len;
            return true;
        }
        IODelay(1);
    }
    baldur_bt_stats[6] += len;
    return false;
}

void btLeTightenRange(BtLeAssist &le, uint16_t opcode, uint8_t *pMin, uint8_t *pMax, uint8_t *pLat) {
    const uint16_t minInt = (uint16_t)pMin[0] | ((uint16_t)pMin[1] << 8);
    const uint16_t maxInt = (uint16_t)pMax[0] | ((uint16_t)pMax[1] << 8);
    const uint16_t lat    = (uint16_t)pLat[0] | ((uint16_t)pLat[1] << 8);
    if (minInt >= 0x0006u && maxInt >= 0x0008u && minInt <= 0x0028u && maxInt <= 0x0040u) {
        const uint16_t newMin = 0x0006u;
        const uint16_t newMax = 0x0007u;
        const uint16_t newLat = (lat <= 6u) ? 0u : lat;
        pMin[0] = (uint8_t)(newMin & 0xffu); pMin[1] = (uint8_t)(newMin >> 8);
        pMax[0] = (uint8_t)(newMax & 0xffu); pMax[1] = (uint8_t)(newMax >> 8);
        pLat[0] = (uint8_t)(newLat & 0xffu); pLat[1] = (uint8_t)(newLat >> 8);
        le.fastRewrites++;
        if (le.logged++ < 64u) {
            printf("[BALDUR-BT] le-fast op=0x%04x int %u..%u->%u..%u lat %u->%u\n",
                   opcode, minInt, maxInt, newMin, newMax, lat, newLat);
        }
    }
}

void btLeRewriteTxCmd(BtLeAssist &le, uint8_t *cmd, uint32_t totalLen) {
    if (!le.fastInterval || totalLen < 4u || cmd[0] != 0x01u) return;
    const uint16_t opcode = (uint16_t)cmd[1] | ((uint16_t)cmd[2] << 8);
    const uint8_t plen = cmd[3];
    if (totalLen != 4u + (uint32_t)plen) return;
    uint8_t *p = cmd + 4u;
    if (opcode == 0x200du && plen == 25u) {
        btLeTightenRange(le, opcode, p + 13u, p + 15u, p + 17u);
    } else if (opcode == 0x2043u && plen >= 26u) {
        const uint8_t phys = p[9];
        const uint32_t nPhys = ((phys & 1u) ? 1u : 0u) + ((phys & 2u) ? 1u : 0u) + ((phys & 4u) ? 1u : 0u);
        if (nPhys > 0u && (uint32_t)plen == 10u + 16u * nPhys) {
            for (uint32_t k = 0u; k < nPhys; ++k) {
                uint8_t *blk = p + 10u + 16u * k;
                btLeTightenRange(le, opcode, blk + 4u, blk + 6u, blk + 8u);
            }
        }
    } else if ((opcode == 0x2013u || opcode == 0x2020u) && plen == 14u) {
        btLeTightenRange(le, opcode, p + 2u, p + 4u, p + 6u);
    }
}

void btTxSendFramed(BtCtx *b, const uint8_t *data, uint32_t len) {
    if (!b->le.fastInterval) {
        (void)uartTxBytes(b->se.va, data, len, b);
        return;
    }
    BtTxFramer &f = b->le.txFramer;
    uint32_t i = 0u;
    while (i < len) {
        if (f.state == 0u) {
            const uint8_t ch = data[i];
            if (ch == 0x01u) {
                f.type = ch; f.hdrNeed = 3u; f.hdrGot = 0u;
                f.cmdBuf[0] = ch; f.cmdLen = 1u; f.state = 1u;
                i++;
                continue;
            }
            if (ch == 0x02u || ch == 0x05u) {
                f.type = ch; f.hdrNeed = 4u; f.hdrGot = 0u; f.state = 3u;
                (void)uartTxBytes(b->se.va, &data[i], 1u, b);
                i++;
                continue;
            }
            if (ch == 0x03u) {
                f.type = ch; f.hdrNeed = 3u; f.hdrGot = 0u; f.state = 3u;
                (void)uartTxBytes(b->se.va, &data[i], 1u, b);
                i++;
                continue;
            }
            (void)uartTxBytes(b->se.va, &data[i], 1u, b);
            i++;
        } else if (f.state == 1u) {
            const uint8_t ch = data[i++];
            f.hdr[f.hdrGot++] = ch;
            if (f.cmdLen < sizeof(f.cmdBuf)) f.cmdBuf[f.cmdLen++] = ch;
            if (f.hdrGot == f.hdrNeed) {
                f.bodyRem = f.hdr[2];
                if (f.bodyRem == 0u) {
                    btLeRewriteTxCmd(b->le, f.cmdBuf, f.cmdLen);
                    (void)uartTxBytes(b->se.va, f.cmdBuf, f.cmdLen, b);
                    f.state = 0u;
                } else {
                    f.state = 2u;
                }
            }
        } else if (f.state == 2u) {
            uint32_t take = len - i;
            if (take > f.bodyRem) take = f.bodyRem;
            if (f.cmdLen + take <= sizeof(f.cmdBuf)) {
                memcpy(f.cmdBuf + f.cmdLen, data + i, take);
                f.cmdLen += take;
            }
            i += take;
            f.bodyRem -= take;
            if (f.bodyRem == 0u) {
                btLeRewriteTxCmd(b->le, f.cmdBuf, f.cmdLen);
                (void)uartTxBytes(b->se.va, f.cmdBuf, f.cmdLen, b);
                f.state = 0u;
            }
        } else if (f.state == 3u) {
            uint32_t take = len - i;
            const uint32_t need = (uint32_t)f.hdrNeed - (uint32_t)f.hdrGot;
            if (take > need) take = need;
            memcpy(f.hdr + f.hdrGot, data + i, take);
            (void)uartTxBytes(b->se.va, data + i, take, b);
            f.hdrGot += (uint8_t)take;
            i += take;
            if (f.hdrGot == f.hdrNeed) {
                if (f.type == 0x03u) f.bodyRem = f.hdr[2];
                else if (f.type == 0x02u) f.bodyRem = (uint32_t)f.hdr[2] | ((uint32_t)f.hdr[3] << 8);
                else f.bodyRem = (uint32_t)f.hdr[2] | (((uint32_t)f.hdr[3] & 0x3fu) << 8);
                f.state = (f.bodyRem == 0u) ? 0u : 4u;
            }
        } else {
            uint32_t take = len - i;
            if (take > f.bodyRem) take = f.bodyRem;
            (void)uartTxBytes(b->se.va, data + i, take, b);
            i += take;
            f.bodyRem -= take;
            if (f.bodyRem == 0u) f.state = 0u;
        }
    }
}

uint32_t uartRxDrain(uintptr_t seVa, uint8_t *out, uint32_t cap) {
    const uint32_t st = rd32(seVa, kGeniRxFifoSt);
    uint32_t words = st & 0x01ffffffu;
    uint32_t n = 0;
    while (words-- > 0u && n < cap) {
        out[n++] = (uint8_t)(rd32(seVa, kGeniRxFifo) & 0xffu);
    }
    if (n) {
        wr32(seVa, kGeniSIrqClr, 0xffffffffu);
        baldur_bt_stats[7] += n;
    }
    return n;
}

uint32_t uartRxDiscardMs(uintptr_t seVa, uint32_t ms) {
    uint32_t total = 0;
    const uint64_t end = nowMs() + ms;
    while (nowMs() < end) {
        uint32_t words = rd32(seVa, kGeniRxFifoSt) & 0x01ffffffu;
        if (words) {
            while (words-- > 0u) {
                (void)rd32(seVa, kGeniRxFifo);
                total++;
            }
            wr32(seVa, kGeniSIrqClr, 0xffffffffu);
        } else {
            IODelay(200);
        }
    }
    return total;
}

uint32_t waitHciEvent(uintptr_t seVa, uint8_t *buf, uint32_t cap, uint32_t timeoutMs) {
    uint32_t got = 0;
    const uint64_t end = nowMs() + timeoutMs;
    while (nowMs() < end) {
        const uint32_t n = uartRxDrain(seVa, buf + got, cap - got);
        got += n;
        for (uint32_t i = 0; i + 3u <= got; ++i) {
            if (buf[i] == 0x04u) {
                const uint32_t need = 3u + buf[i + 2u];
                if (i + need <= got) {
                    if (i > 0u) memmove(buf, buf + i, got - i);
                    return got - i;
                }
                break;
            }
        }
        if (got >= cap) break;
        IODelay(100);
    }
    return got;
}

int findCmdComplete(const uint8_t *buf, uint32_t len, uint8_t opLo, uint8_t opHi) {
    for (uint32_t i = 0; i + 7u <= len; ++i) {
        if (buf[i] == 0x04u && buf[i + 1u] == 0x0eu && buf[i + 2u] >= 4u &&
            buf[i + 4u] == opLo && buf[i + 5u] == opHi) {
            return (int)i;
        }
    }
    return -1;
}

uint64_t rcgEntryHz(uint32_t cfg, uint32_t m, uint32_t nReg) {
    const uint32_t src  = (cfg >> 8) & 7u;
    const uint32_t hid  = cfg & 0x1fu;
    const uint32_t mode = (cfg >> 12) & 3u;
    uint64_t parent = 0;
    if (src == 0u) parent = 19200000ULL;
    else if (src == 1u) parent = 600000000ULL;
    else if (src == 6u) parent = 300000000ULL;
    else return 0;
    uint64_t hz = hid ? ((parent * 2ULL) / (hid + 1ULL)) : parent;
    if (mode != 0u && m != 0u) {
        const uint32_t n = ((~nReg) & 0xffffu) + m;
        if (n > 0u) hz = (hz * m) / n;
    }
    return hz;
}

bool programRcg(uintptr_t gccS5Va, uint32_t srcSel, uint32_t m, uint32_t n) {
    const uint32_t rcgBase = kRcgS5 & 0xfffu;
    const uint32_t curCfg = rd32(gccS5Va, rcgBase + 0x04u);
    const uint32_t mode = (n != 0u && m != n) ? (2u << 12) : 0u;
    const uint32_t nextCfg = (curCfg & ~(0x1fu | (7u << 8) | (3u << 12))) | mode | ((srcSel & 7u) << 8) | 1u;
    if (n != 0u) {
        uint32_t d = n;
        if (d < m) d = m;
        if (d > 2u * (n - m)) d = 2u * (n - m);
        wr32(gccS5Va, rcgBase + 0x08u, m & 0xffffu);
        wr32(gccS5Va, rcgBase + 0x0cu, (~(n - m)) & 0xffffu);
        wr32(gccS5Va, rcgBase + 0x10u, (~d) & 0xffffu);
    }
    wr32(gccS5Va, rcgBase + 0x04u, nextCfg);
    wr32(gccS5Va, rcgBase + 0x00u, rd32(gccS5Va, rcgBase + 0x00u) | 1u);
    for (unsigned t = 0; t < 1000u; ++t) {
        if ((rd32(gccS5Va, rcgBase + 0x00u) & 1u) == 0u) break;
        IODelay(2);
    }
    const uint32_t cmdAfter = rd32(gccS5Va, rcgBase + 0x00u);
    return (cmdAfter & 1u) == 0u;
}

bool seSetBaud(BtCtx *b, uint32_t baud) {
    const uint64_t want = (uint64_t)baud * b->oversampling;
    if (b->rcgUnlocked) {
        static const struct { uint32_t hz, src, m, n; } kRates[] = {
            {  7372800u, 6u,  384u, 15625u },
            { 14745600u, 6u,  768u, 15625u },
            { 19200000u, 0u,    0u,     0u },
            { 29491200u, 6u, 1536u, 15625u },
            { 32000000u, 6u,    8u,    75u },
            { 48000000u, 6u,    4u,    25u },
            { 51200000u, 6u,   64u,   375u },
            { 64000000u, 6u,   16u,    75u },
            { 96000000u, 6u,    8u,    25u },
        };
        for (unsigned i = 0; i < sizeof(kRates) / sizeof(kRates[0]); ++i) {
            if (kRates[i].hz % want == 0u) {
                const uint32_t div = (uint32_t)(kRates[i].hz / want);
                if (!programRcg(b->gccS5.va, kRates[i].src, kRates[i].m, kRates[i].n)) return false;
                wr32(b->se.va, kGeniClkSel, 0u);
                wr32(b->se.va, kGeniMClk, (div << 4) | 1u);
                wr32(b->se.va, kGeniSClk, (div << 4) | 1u);
                printf("[BALDUR-BT] %u baud -> RCG %u Hz / div=%u / osr=%u\n",
                       baud, kRates[i].hz, div, b->oversampling);
                return true;
            }
        }
        return false;
    }
    for (uint32_t l = 0; l < 8u; ++l) {
        if (b->dfsHz[l] != 0u && (b->dfsHz[l] % want) == 0u) {
            const uint32_t div = (uint32_t)(b->dfsHz[l] / want);
            wr32(b->se.va, kGeniClkSel, l);
            wr32(b->se.va, kGeniMClk, (div << 4) | 1u);
            wr32(b->se.va, kGeniSClk, (div << 4) | 1u);
            printf("[BALDUR-BT] %u baud -> DFS[%u] %llu Hz / div=%u / osr=%u\n",
                   baud, l, (unsigned long long)b->dfsHz[l], div, b->oversampling);
            return true;
        }
    }
    return false;
}

bool switchBaud3200000(BtCtx *b) {
    static const uint8_t kIbsWake[1] = { 0xfdu };
    static const uint8_t kPeri3m2[7] = { 0x31u, 0x00u, 0xf1u, 0xffu, 0x02u, 0x02u, kQcaBaud3200000 };
    static const uint8_t kHci3m2[5]  = { 0x01u, 0x48u, 0xfcu, 0x01u, kQcaBaud3200000 };
    static const uint8_t kQcaVer[5]  = { 0x01u, 0x00u, 0xfcu, 0x01u, 0x19u };
    uint8_t rx[64] = {};

    (void)uartTxBytes(b->se.va, kIbsWake, sizeof(kIbsWake));
    (void)uartRxDiscardMs(b->se.va, 10u);

    (void)uartTxBytes(b->se.va, kPeri3m2, sizeof(kPeri3m2));
    (void)waitHciEvent(b->se.va, rx, sizeof(rx), 100u);

    wr32(b->se.va, kGeniManualRfr, (1u << 31) | (1u << 1));
    if (!uartTxBytes(b->se.va, kHci3m2, sizeof(kHci3m2))) {
        wr32(b->se.va, kGeniManualRfr, 0u);
        return false;
    }
    IOSleep(5);
    if (!seSetBaud(b, 3200000u)) {
        wr32(b->se.va, kGeniManualRfr, 0u);
        return false;
    }
    wr32(b->se.va, kGeniManualRfr, 0u);

    const uint32_t junk = uartRxDiscardMs(b->se.va, 20u);
    const uint32_t ios = rd32(b->se.va, kGeniIos);
    const bool ctsAsserted = (((ios >> 1) & 1u) == 0u);
    if (ctsAsserted) {
        wr32(b->se.va, kGeniTxCfg, 0u);
    }
    printf("[BALDUR-BT] 3.2M switch junk=%uB ios=0x%08x cts=%d\n", junk, ios, ctsAsserted ? 1 : 0);

    memset(rx, 0, sizeof(rx));
    (void)uartTxBytes(b->se.va, kQcaVer, sizeof(kQcaVer));
    const uint32_t vN = waitHciEvent(b->se.va, rx, sizeof(rx), 200u);
    const bool ok = (vN >= 7u && rx[0] == 0x04u && rx[1] == 0x0eu &&
                     rx[4] == 0x00u && rx[5] == 0xfcu && rx[6] == 0x00u);
    printf("[BALDUR-BT] QCA_READ_SOC_VERSION @3.2M ok=%d rx=%u (%02x %02x %02x %02x %02x %02x %02x)\n",
           ok ? 1 : 0, vN, rx[0], rx[1], rx[2], rx[3], rx[4], rx[5], rx[6]);
    return ok;
}

void disableSocLogging(uintptr_t seVa) {
    static const uint8_t kNoLog[6] = { 0x01u, 0x17u, 0xfcu, 0x02u, 0x14u, 0x00u };
    uint8_t buf[256];
    uint32_t drained = 0, scanned = 0, tries = 0;
    int st = -1;

    for (tries = 1u; tries <= 3u; ++tries) {
        if (tries > 1u) drained += uartRxDiscardMs(seVa, 50u);
        if (!uartTxBytes(seVa, kNoLog, sizeof(kNoLog))) {
            st = -2;
        } else {
            uint32_t keep = 0;
            const uint64_t end = nowMs() + 200ULL;
            while (st < 0 && nowMs() < end) {
                const uint32_t got = uartRxDrain(seVa, buf + keep, (uint32_t)sizeof(buf) - keep);
                if (got == 0u) {
                    IODelay(250);
                    continue;
                }
                scanned += got;
                const uint32_t total = keep + got;
                const int at = findCmdComplete(buf, total, 0x17u, 0xfcu);
                if (at >= 0 && (uint32_t)at + 6u < total) {
                    st = (int)buf[at + 6];
                    break;
                }
                keep = (total > 7u) ? 7u : total;
                memmove(buf, buf + total - keep, keep);
            }
        }
        if (st == 0) break;
        st = -1;
    }
    printf("[BALDUR-BT] SoC logging off: %s (st=%d tries=%u scanned=%u drained=%u)\n",
           (st == 0) ? "CONFIRMED" : "NOT confirmed", st, tries, scanned, drained);
}

bool sendTlvBlob(uintptr_t seVa, const uint8_t *data, uint32_t totalLen, bool waitEach,
                 uint32_t &segsOut, uint8_t &lastStatus) {
    constexpr uint32_t kMaxSeg = 243u;
    uint8_t cmd[4u + 2u + kMaxSeg];
    uint8_t rx[64];
    segsOut = 0;
    lastStatus = 0xffu;
    uint32_t off = 0;
    while (off < totalLen) {
        const uint32_t n = (totalLen - off > kMaxSeg) ? kMaxSeg : (totalLen - off);
        const bool isLast = (off + n >= totalLen);
        cmd[0] = 0x01u;
        cmd[1] = 0x00u;
        cmd[2] = 0xfcu;
        cmd[3] = (uint8_t)(n + 2u);
        cmd[4] = 0x1eu; // EDL_PATCH_TLV_REQ_CMD
        cmd[5] = (uint8_t)n;
        memcpy(cmd + 6u, data + off, n);
        if (!uartTxBytes(seVa, cmd, 6u + n)) return false;
        segsOut++;
        if (waitEach || isLast) {
            const uint32_t rN = waitHciEvent(seVa, rx, sizeof(rx), isLast ? 2000u : 500u);
            if (rN >= 6u && rx[0] == 0x04u && rx[1] == 0x0eu && rx[4] == 0x00u && rx[5] == 0xfcu) {
                lastStatus = (rN >= 7u) ? rx[6] : 0xffu;
                if (lastStatus != 0u) return false;
            } else if (rN >= 4u && rx[0] == 0x04u && rx[1] == 0xffu) {
                lastStatus = rx[3];
            } else if (isLast) {
                return false;
            }
        } else {
            uint8_t trash[32];
            (void)uartRxDrain(seVa, trash, sizeof(trash));
        }
        off += n;
    }
    return true;
}

void publishBluetoothService(BtCtx *b, const uint8_t mac[6], uint32_t baud) {
    memcpy(b->bdaddr, mac, 6);
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    if (chosen) {
        chosen->setProperty("mac-address-bluetooth0", b->bdaddr, 6);
        chosen->release();
    }
    IORegistryEntry *node = IORegistryEntry::fromPath("/arm-io/bluetooth", gIODTPlane);
    if (node) {
        node->setProperty("local-mac-address", b->bdaddr, 6);
        node->setProperty("transport-speed", &baud, 4);
        node->release();
    }
    if (!b->radio) {
        IOService *radio = new IOService;
        if (radio && radio->init()) {
            uint32_t enc = 1u;
            radio->setName("bluetooth");
            radio->setProperty("device_type", "bluetooth");
            radio->setProperty("transport-encoding", &enc, 4);
            radio->setProperty("transport-speed", &baud, 4);
            radio->setProperty("local-mac-address", b->bdaddr, 6);
            IOService *plat = IOService::getPlatform();
            if (plat && radio->attach(plat)) {
                b->radio = radio;
                radio->registerService();
            } else {
                radio->release();
            }
        }
    } else {
        b->radio->setProperty("transport-speed", &baud, 4);
        b->radio->setProperty("local-mac-address", b->bdaddr, 6);
    }
}

void btWorker(void *arg, wait_result_t) {
    const unsigned mode = static_cast<unsigned>(reinterpret_cast<uintptr_t>(arg));
    IOSleep(3000);
    printf("[BALDUR-BT] starting SM8850P WCN7860 BT driver (/dev/cu.BLTH, mode=%u)\n", mode);

    BtCtx *b = static_cast<BtCtx *>(IOMallocZeroData(sizeof(BtCtx)));
    if (!b) {
        baldur_bt_stats[0] = 0xffffffffu;
        thread_terminate(current_thread());
        return;
    }
    b->activeBaud = 115200u;
    b->oversampling = 16u;
    unsigned lerdy = 1u;
    (void)PE_parse_boot_argn("baldur-bt-lerdy", &lerdy, sizeof(lerdy));
    b->le.enabled = (lerdy != 0u);
    unsigned leFast = 1u;
    (void)PE_parse_boot_argn("baldur-bt-lefast", &leFast, sizeof(leFast));
    b->le.fastInterval = (leFast != 0u);
    gBt = b;

    if (!mapRegion(kGcc + (kVoteOff & ~0xfffu), 0x1000, b->gccVote) ||
        !mapRegion(kGcc + (kHaltMAhb & ~0xfffu), 0x1000, b->gccHalt) ||
        !mapRegion(kGcc + (kHaltS5 & ~0xfffu), 0x1000, b->gccS5) ||
        !mapRegion(kTlmm + 24ULL * 0x1000ULL, 4ULL * 0x1000ULL, b->tlmmPins) ||
        !mapRegion(kUartSe, 0x4000, b->se)) {
        printf("[BALDUR-BT] MMIO map failed; aborting before transport registration\n");
        unmapRegion(b->gccVote);
        unmapRegion(b->gccHalt);
        unmapRegion(b->gccS5);
        unmapRegion(b->tlmmPins);
        unmapRegion(b->se);
        gBt = nullptr;
        IOFreeData(b, sizeof(BtCtx));
        baldur_bt_stats[0] = 0xfffffffeu;
        thread_terminate(current_thread());
        return;
    }
    (void)mapRegion(kQup3Cmn, 0x1000, b->qup3);

    struct qbt_transport_ops ops = { b, btOnWake, btOnPower };
    const int ttyRc = qbt_transport_init(&ops);
    baldur_bt_stats[0] = 1u;
    baldur_bt_stats[1] = (uint32_t)ttyRc;
    printf("[BALDUR-BT] /dev/cu.BLTH registered rc=%d\n", ttyRc);
    {
        static const uint8_t kEarlyMac[6] = { 0x78u, 0x60u, 0x00u, 0x01u, 0x32u, 0x3fu };
        publishBluetoothService(b, kEarlyMac, (mode == 2u) ? 115200u : 3200000u);
    }

    // If Wi-Fi is active, let WCN7860 PCIe/calibration settle before toggling BT_EN
    int wifiOn = 0;
    if (PE_parse_boot_argn("baldur-wifi", &wifiOn, sizeof(wifiOn)) && wifiOn > 0) {
        uint32_t wDelay = 5u;
        (void)PE_parse_boot_argn("baldur-wifi-delay", &wDelay, sizeof(wDelay));
        if (wDelay > 60u) wDelay = 60u;
        const uint32_t maxWaitMs = (wDelay + 35u) * 1000u;
        const uint64_t t0 = nowMs();
        while (nowMs() - t0 < maxWaitMs) {
            if (baldur_wifi_settle_state() != 0) break;
            IOSleep(100);
        }
        printf("[BALDUR-BT] Wi-Fi settle wait done (state=%d, %llu ms)\n",
               baldur_wifi_settle_state(), (unsigned long long)(nowMs() - t0));
    }

    const int wcnRc = baldur_bt_power_prepare();
    const int rstLoRc = (wcnRc == 0) ? baldur_bt_power_set_reset(false) : wcnRc;
    const bool pwrOk = (wcnRc == 0 && rstLoRc == 0);
    if (!pwrOk) {
        printf("[BALDUR-BT] power/reset init failed (wcn=%d rstLo=%d); skipping UART bring-up\n",
               wcnRc, rstLoRc);
    }
    if (pwrOk) {
        for (unsigned g = 0; g < 4u; ++g) {
            wr32(b->tlmmPins.va, g * 0x1000u, (g >= 2u) ? 3u : 1u);
        }
        /* Never clobber WCN7860 GPIO 18 (sw_ctrl) when Wi-Fi is active or its
         * hardware mux function (FUNC_SEL != 0) is already configured. */
        if (wifiOn <= 0) {
            Region tlmmWcn = {};
            if (mapRegion(kTlmm + 16ULL * 0x1000ULL, 4ULL * 0x1000ULL, tlmmWcn)) {
                const uint32_t g18 = rd32(tlmmWcn.va, 2u * 0x1000u);
                if (((g18 >> 2) & 0xfu) == 0u) {
                    wr32(tlmmWcn.va, 2u * 0x1000u, 1u); // GPIO 18 sw_ctrl input pull-down
                }
                unmapRegion(tlmmWcn);
            }
        }
        IOSleep(100);
    }

    const uint32_t rcgBase = kRcgS5 & 0xfffu;
    const uint32_t rcgCfg0 = rd32(b->gccS5.va, rcgBase + 0x04u);
    const uint32_t dfs0    = rd32(b->gccS5.va, rcgBase + 0x14u);
    for (unsigned l = 0; l < 8u; ++l) {
        const uint32_t pCfg = rd32(b->gccS5.va, rcgBase + 0x1cu + 4u * l);
        const uint32_t pM   = rd32(b->gccS5.va, rcgBase + 0x5cu + 4u * l) & 0xffffu;
        const uint32_t pN   = rd32(b->gccS5.va, rcgBase + 0x9cu + 4u * l);
        b->dfsHz[l] = rcgEntryHz(pCfg, pM, pN);
    }
    b->rcgUnlocked = ((dfs0 & 1u) == 0u);
    printf("[BALDUR-BT] S5 RCG dfs=0x%x cfg=0x%x unlk=%d\n", dfs0, rcgCfg0, b->rcgUnlocked ? 1 : 0);

    bool clkOk = false;
    if (pwrOk) {
        const uint32_t voteBefore = rd32(b->gccVote.va, kVoteOff & 0xfffu);
        baldur_bt_stats[2] = voteBefore;
        wr32(b->gccVote.va, kVoteOff & 0xfffu, voteBefore | kVoteBits);
        for (unsigned t = 0; t < 200u; ++t) {
            const uint32_t h = rd32(b->gccHalt.va, kHaltMAhb & 0xfffu) |
                               rd32(b->gccHalt.va, kHaltSAhb & 0xfffu) |
                               rd32(b->gccHalt.va, kHaltCore & 0xfffu) |
                               rd32(b->gccHalt.va, kHaltCore2x & 0xfffu) |
                               rd32(b->gccS5.va,   kHaltS5 & 0xfffu);
            if ((h & (1u << 31)) == 0u) {
                clkOk = true;
                break;
            }
            IODelay(20);
        }
    }

    if (clkOk) {
        const uint32_t hwVer = b->qup3.va ? rd32(b->qup3.va, 0x04u) : 0x20050000u;
        b->oversampling = (hwVer >= 0x20050000u) ? 16u : 32u;
        const uint32_t fwRev = rd32(b->se.va, kGeniFwRev);
        const uint32_t proto = (fwRev >> 8) & 0xffu;
        baldur_bt_stats[4] = fwRev;
        if (proto == 2u && fwRev != 0u && fwRev != 0xffffffffu) {
            wr32(b->se.va, kGeniSCmdCtrl, (1u << 1));
            IODelay(1000);
            wr32(b->se.va, kGeniSeGsiEn, 0u);
            wr32(b->se.va, kGeniMIrqClr, 0xffffffffu);
            wr32(b->se.va, kGeniSIrqClr, 0xffffffffu);
            wr32(b->se.va, kGeniDmaTxClr, 0xffffffffu);
            wr32(b->se.va, kGeniDmaRxClr, 0xffffffffu);
            wr32(b->se.va, kGeniCgc, rd32(b->se.va, kGeniCgc) | 0x7fu);
            wr32(b->se.va, kGeniSeGsiCfg, rd32(b->se.va, kGeniSeGsiCfg) | 0xfu);
            wr32(b->se.va, kGeniOutput, 0x7fu);
            wr32(b->se.va, kGeniForceDef, 1u);
            wr32(b->se.va, kGeniSeIrqEn, rd32(b->se.va, kGeniSeIrqEn) | 0xfu);
            wr32(b->se.va, kGeniDmaMode, rd32(b->se.va, kGeniDmaMode) & ~1u);
            wr32(b->se.va, kGeniRxWm, 2u);
            wr32(b->se.va, kGeniRxRfrWm, 14u);
            wr32(b->se.va, kGeniMIrqEn, rd32(b->se.va, kGeniMIrqEn) | 0x31u);
            wr32(b->se.va, kGeniSIrqEn, rd32(b->se.va, kGeniSIrqEn) | 0x21u);
            wr32(b->se.va, kGeniTxPack0, 0x0000000fu);
            wr32(b->se.va, kGeniTxPack1, 0u);
            wr32(b->se.va, kGeniRxPack0, 0x0000000fu);
            wr32(b->se.va, kGeniRxPack1, 0u);
            wr32(b->se.va, kGeniTxCfg, 2u);
            wr32(b->se.va, kGeniTxParity, 0u);
            wr32(b->se.va, kGeniRxCfg, 0u);
            wr32(b->se.va, kGeniRxParity, 0u);
            wr32(b->se.va, kGeniTxWord, 8u);
            wr32(b->se.va, kGeniRxWord, 8u);
            wr32(b->se.va, kGeniTxStop, 0u);
            wr32(b->se.va, kGeniRxStale, 160u);
            wr32(b->se.va, kGeniLoopback, 0u);
            wr32(b->se.va, kGeniManualRfr, 0u);
            if (!seSetBaud(b, 115200u)) {
                wr32(b->se.va, kGeniClkSel, 0u);
                wr32(b->se.va, kGeniMClk, (4u << 4) | 1u);
                wr32(b->se.va, kGeniSClk, (4u << 4) | 1u);
            }
            wr32(b->se.va, kGeniSCmd0, (1u << 27)); // UART_START_READ

            const int rstHiRc = baldur_bt_power_set_reset(true);
            if (rstHiRc != 0) {
                printf("[BALDUR-BT] bt_en HIGH failed rc=%d; aborting UART bring-up\n", rstHiRc);
            } else {
            IOSleep(100);
            static const uint32_t kPinPull[4] = { 1u, 1u, 3u, 3u };
            for (unsigned g = 0; g < 4u; ++g) {
                wr32(b->tlmmPins.va, g * 0x1000u, (1u << 2) | kPinPull[g]);
            }
            IOSleep(10);
            uint8_t trash[64];
            (void)uartRxDrain(b->se.va, trash, sizeof(trash));
            b->uartReady = true;

            printf("[BALDUR-BT] UART ready hw=0x%x osr=%u fw=0x%x ios=0x%08x unlk=%d wcn=%d rst=(%d,%d)\n",
                   hwVer, b->oversampling, fwRev, rd32(b->se.va, kGeniIos),
                   b->rcgUnlocked ? 1 : 0, wcnRc, rstLoRc, rstHiRc);

            static const uint8_t kInitReset[4] = { 0x01u, 0x03u, 0x0cu, 0x00u };
            static const uint8_t kIbsWake0[1]  = { 0xfdu };
            static const uint8_t kQcaVer[5]    = { 0x01u, 0x00u, 0xfcu, 0x01u, 0x19u };
            uint8_t rx[64] = {};
            (void)uartTxBytes(b->se.va, kInitReset, sizeof(kInitReset));
            uint32_t r0 = waitHciEvent(b->se.va, rx, sizeof(rx), 200u);
            if (r0 < 7u) {
                (void)uartTxBytes(b->se.va, kIbsWake0, sizeof(kIbsWake0));
                IOSleep(10);
                (void)uartRxDrain(b->se.va, trash, sizeof(trash));
                (void)uartTxBytes(b->se.va, kInitReset, sizeof(kInitReset));
                r0 = waitHciEvent(b->se.va, rx, sizeof(rx), 200u);
            }
            printf("[BALDUR-BT] ROM HCI_Reset @115200 rx=%u (%02x %02x %02x %02x %02x %02x %02x)\n",
                   r0, rx[0], rx[1], rx[2], rx[3], rx[4], rx[5], rx[6]);

            memset(rx, 0, sizeof(rx));
            (void)uartTxBytes(b->se.va, kQcaVer, sizeof(kQcaVer));
            uint32_t vN = waitHciEvent(b->se.va, rx, sizeof(rx), 400u);
            if (vN < 7u) {
                wr32(b->se.va, kGeniMClk, (10u << 4) | 1u);
                wr32(b->se.va, kGeniSClk, (10u << 4) | 1u);
                IOSleep(5);
                memset(rx, 0, sizeof(rx));
                (void)uartTxBytes(b->se.va, kQcaVer, sizeof(kQcaVer));
                vN = waitHciEvent(b->se.va, rx, sizeof(rx), 400u);
            }
            printf("[BALDUR-BT] QCA_READ_SOC_VERSION @115200 rx=%u (%02x %02x %02x %02x %02x %02x %02x | %02x %02x %02x %02x %02x %02x %02x %02x)\n",
                   vN, rx[0], rx[1], rx[2], rx[3], rx[4], rx[5], rx[6],
                   rx[7], rx[8], rx[9], rx[10], rx[11], rx[12], rx[13], rx[14]);

            if (vN >= 7u && rx[0] == 0x04u && rx[1] == 0x0eu &&
                rx[4] == 0x00u && rx[5] == 0xfcu && rx[6] == 0x00u) {
                uint8_t opBaudCode = kQcaBaud115200;
                if (mode != 2u && switchBaud3200000(b)) {
                    b->activeBaud = 3200000u;
                    opBaudCode = kQcaBaud3200000;
                } else {
                    printf("[BALDUR-BT] staying at 115200 baud (mode=%u)\n", mode);
                    (void)seSetBaud(b, 115200u);
                    wr32(b->se.va, kGeniTxCfg, 0u);
                    b->activeBaud = 115200u;
                    opBaudCode = kQcaBaud115200;
                }

                static const char *const kPatchCands[] = {
                    "image/brhbtfw20.tlv", "brhbtfw20.tlv"
                };
                static const char *const kNvmCands[] = {
                    "image/brhbtnv20.bin", "brhbtnv20.bin"
                };
                const uint64_t tDl0 = nowMs();
                uint8_t *patchBuf = nullptr, *nvmBuf = nullptr;
                uint32_t patchLen = 0, nvmLen = 0;
                const char *patchHit = nullptr, *nvmHit = nullptr;
                int pRc = ENOENT, nRc = ENOENT;
                for (unsigned tries = 0; tries < 60u; ++tries) {
                    pRc = baldur_bt_fw_load(kPatchCands, 2u, &patchBuf, &patchLen, &patchHit);
                    if (pRc == 0) break;
                    IOSleep(250);
                }
                if (pRc == 0) {
                    nRc = baldur_bt_fw_load(kNvmCands, 2u, &nvmBuf, &nvmLen, &nvmHit);
                }
                printf("[BALDUR-BT] UFS fw load patch=(rc=%d,%u B,%s) nvm=(rc=%d,%u B,%s)\n",
                       pRc, patchLen, patchHit ? patchHit : "none",
                       nRc, nvmLen, nvmHit ? nvmHit : "none");

                uint32_t patchSegs = 0, nvmSegs = 0;
                uint8_t patchSt = 0xffu, nvmSt = 0xffu;
                bool patchOk = false, nvmOk = false;
                if (pRc == 0 && patchBuf && patchLen > 4u) {
                    patchOk = sendTlvBlob(b->se.va, patchBuf, patchLen, false, patchSegs, patchSt);
                    printf("[BALDUR-BT] TLV patch ok=%d segs=%u st=0x%02x ms=%llu\n",
                           patchOk ? 1 : 0, patchSegs, patchSt, (unsigned long long)(nowMs() - tDl0));
                }
                if (patchOk && nRc == 0 && nvmBuf && nvmLen > 4u) {
                    IOSleep(10);
                    uint32_t off = 4u;
                    bool patched17 = false, patched27 = false;
                    while (off + 12u <= nvmLen) {
                        uint16_t tid = 0, tlen = 0;
                        memcpy(&tid, nvmBuf + off, 2u);
                        memcpy(&tlen, nvmBuf + off + 2u, 2u);
                        if (off + 12u + tlen > nvmLen) break;
                        if (tid == 17u && tlen >= 2u) {
                            nvmBuf[off + 12u + 0u] &= (uint8_t)~0x80u;
                            nvmBuf[off + 12u + 1u] = opBaudCode;
                            patched17 = true;
                        } else if (tid == 27u && tlen >= 1u) {
                            nvmBuf[off + 12u + 0u] &= (uint8_t)~0x01u;
                            patched27 = true;
                        }
                        off += 12u + tlen;
                    }
                    nvmOk = sendTlvBlob(b->se.va, nvmBuf, nvmLen, true, nvmSegs, nvmSt);
                    printf("[BALDUR-BT] TLV nvm ok=%d segs=%u st=0x%02x p17=%d p27=%d totalMs=%llu\n",
                           nvmOk ? 1 : 0, nvmSegs, nvmSt, patched17 ? 1 : 0, patched27 ? 1 : 0,
                           (unsigned long long)(nowMs() - tDl0));
                }
                baldur_bt_fw_free(patchBuf, patchLen);
                baldur_bt_fw_free(nvmBuf, nvmLen);

                if (patchOk && nvmOk) {
                    IOSleep(100);
                    disableSocLogging(b->se.va);
                    (void)uartRxDiscardMs(b->se.va, 80u);

                    static const uint8_t kHciReset[4]   = { 0x01u, 0x03u, 0x0cu, 0x00u };
                    static const uint8_t kReadLocalV[4] = { 0x01u, 0x01u, 0x10u, 0x00u };
                    static const uint8_t kReadBdAddr[4] = { 0x01u, 0x09u, 0x10u, 0x00u };
                    bool resetOk = false;
                    for (unsigned attempt = 0; attempt < 8u && !resetOk; ++attempt) {
                        while (uartRxDrain(b->se.va, trash, sizeof(trash)) > 0u) {}
                        (void)uartTxBytes(b->se.va, kHciReset, sizeof(kHciReset));
                        for (unsigned ev = 0; ev < 20u; ++ev) {
                            memset(rx, 0, sizeof(rx));
                            const uint32_t rN = waitHciEvent(b->se.va, rx, sizeof(rx), 600u);
                            if (rN >= 7u && rx[0] == 0x04u && rx[1] == 0x0eu &&
                                rx[4] == 0x03u && rx[5] == 0x0cu && rx[6] == 0x00u) {
                                resetOk = true;
                                break;
                            }
                            if (rN == 0u) break;
                        }
                        if (!resetOk) IOSleep(100);
                    }
                    if (resetOk) {
                        b->fwLoaded = true;
                        baldur_bt_stats[0] = 3u;
                        IOSleep(40);
                        while (uartRxDrain(b->se.va, trash, sizeof(trash)) > 0u) {}
                        auto waitCmdComplete = [&](uint8_t opLo, uint8_t opHi, uint8_t *out, uint32_t cap, uint32_t ms) -> uint32_t {
                            for (unsigned ev = 0; ev < 20u; ++ev) {
                                memset(out, 0, cap);
                                const uint32_t n = waitHciEvent(b->se.va, out, cap, ms);
                                if (n >= 7u && out[0] == 0x04u && out[1] == 0x0eu &&
                                    out[4] == opLo && out[5] == opHi) {
                                    return n;
                                }
                                if (n == 0u) break;
                            }
                            return 0u;
                        };
                        (void)uartTxBytes(b->se.va, kReadLocalV, sizeof(kReadLocalV));
                        const uint32_t lvN = waitCmdComplete(0x01u, 0x10u, rx, sizeof(rx), 800u);
                        printf("[BALDUR-BT] LIVE BT LocalVersion rx=%u hci=0x%02x lmp=0x%02x mfg=0x%02x%02x\n",
                               lvN, rx[7], rx[10], rx[12], rx[11]);

                        uint8_t mac[6] = { 0x78u, 0x60u, 0x00u, 0x01u, 0x32u, 0x3fu };
                        (void)uartRxDrain(b->se.va, trash, sizeof(trash));
                        (void)uartTxBytes(b->se.va, kReadBdAddr, sizeof(kReadBdAddr));
                        const uint32_t bdN = waitCmdComplete(0x09u, 0x10u, rx, sizeof(rx), 800u);
                        if (bdN >= 13u && rx[6] == 0x00u) {
                            for (unsigned i = 0; i < 6u; ++i) mac[i] = rx[12u - i];
                        }
                        printf("[BALDUR-BT] LIVE WCN7860 BT READY! baud=%u bdaddr=%02x:%02x:%02x:%02x:%02x:%02x\n",
                               b->activeBaud, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
                        publishBluetoothService(b, mac, b->activeBaud);
                    }
                }
            }
            }
        }
    } else if (pwrOk) {
        printf("[BALDUR-BT] QUP3 SE5 clock vote timed out\n");
    }

    if (b->uartReady) {
        wr32(b->se.va, kGeniRxWm, 1u);
        wr32(b->se.va, kGeniRxStale, 32u);
        wr32(b->se.va, kGeniRxRfrWm, 8u);
        wr32(b->se.va, kGeniTxCfg, 0u);
        wr32(b->se.va, kGeniManualRfr, 0u);
        b->rtsPaused = false;

        wr32(b->se.va, kGeniSeIrqEn, 0u);
        const uint32_t sEn = rd32(b->se.va, kGeniSIrqEn) | kSIrqRxMask;
        wr32(b->se.va, kGeniSIrqEn, sEn);
        uint32_t spiRb = 0;
        uint64_t spiRouter = 0;
        if (rd32(b->se.va, kGeniSeIrqEn) == 0u &&
            (rd32(b->se.va, kGeniSIrqEn) & kSIrqRxMask) == kSIrqRxMask &&
            armcpu_spi_attach &&
            armcpu_spi_attach(kBtIntid, false, btUartIrq, b, &spiRb, &spiRouter) == kIOReturnSuccess) {
            b->irqAttached = true;
            printf("[BALDUR-BT] UART18 IRQ attached (INTID %u, rb=0x%x, S_IRQ_EN=0x%08x)\n",
                   kBtIntid, spiRb, sEn);
        } else {
            printf("[BALDUR-BT] UART18 IRQ not attached (polling fallback)\n");
        }
    }

    qbt_transport_boot_result(b->fwLoaded ? 0 : EIO, "wcn7860-brhbtfw20", b->activeBaud);

    uint8_t txBuf[1024];
    uint64_t txTotal = 0, rxTotal = 0, lastStatMs = nowMs();
    for (;;) {
        const int pr = __atomic_exchange_n(&b->powerReq, 0, __ATOMIC_ACQ_REL);
        if (pr != 0) {
            printf("[BALDUR-BT] BlueTool powerReq=%d fwLoaded=%d baud=%u\n",
                   pr, b->fwLoaded ? 1 : 0, b->activeBaud);
            btLeResetLinks(b->le);
            qbt_transport_power_result(pr > 0, b->fwLoaded ? 0 : EIO, "wcn7860-brhbtfw20", b->activeBaud);
        }
        bool activeWork = false;
        if (b->uartReady) {
            if (uartRxDrainToRing(b) > 0u) activeWork = true;
            if (b->rxLen == 0u && btLeTick(b)) activeWork = true;
            while (b->rxLen > 0u) {
                uint32_t contig = BtCtx::kRxRingCap - b->rxHead;
                if (contig > b->rxLen) contig = b->rxLen;
                const uint32_t taken = qbt_transport_receive(b->rxRing + b->rxHead, contig);
                if (taken == 0u) {
                    b->rxBackp++;
                    break;
                }
                if (b->rxSynthRem >= taken) {
                    b->rxSynthRem -= taken;
                } else {
                    const uint32_t realOff = b->rxSynthRem;
                    b->rxSynthRem = 0u;
                    btH4Feed(b->le.rxH4, b->le, true, b->rxRing + b->rxHead + realOff, taken - realOff);
                }
                b->rxHead = (b->rxHead + taken) % BtCtx::kRxRingCap;
                b->rxLen -= taken;
                rxTotal += taken;
                activeWork = true;
            }
            if (b->rtsPaused && b->rxLen <= BtCtx::kRxRingCap / 4u) {
                wr32(b->se.va, kGeniManualRfr, 0u);
                b->rtsPaused = false;
            }
            const uint32_t txN = qbt_transport_tx_take(txBuf, sizeof(txBuf));
            if (txN > 0u) {
                btH4Feed(b->le.txH4, b->le, false, txBuf, txN);
                btTxSendFramed(b, txBuf, txN);
                txTotal += txN;
                activeWork = true;
            }
        }
        if (nowMs() - lastStatMs >= 30000ULL) {
            lastStatMs = nowMs();
            printf("[BALDUR-BT] H4 active=%d fw=%d baud=%u irq=%d(%llu) tx=%llu rx=%llu rxQ=%u(max=%u) bp=%llu err=%llu lerdy=(%u/%u) lefast=%u\n",
                   qbt_transport_active() ? 1 : 0, b->fwLoaded ? 1 : 0, b->activeBaud,
                   b->irqAttached ? 1 : 0, (unsigned long long)__atomic_load_n(&b->irqCount, __ATOMIC_RELAXED),
                   (unsigned long long)txTotal, (unsigned long long)rxTotal,
                   b->rxLen, b->rxMaxLen, (unsigned long long)b->rxBackp, (unsigned long long)b->lineErrs,
                   b->le.injLen, b->le.injPhy, b->le.fastRewrites);
        }
        if (!activeWork) {
            if (b->uartReady && b->irqAttached && !b->rtsPaused && b->rxLen == 0u) {
                const uint32_t st = rd32(b->se.va, kGeniSIrqSt) & rd32(b->se.va, kGeniSIrqEn);
                if (st & ~kSIrqErrMask) {
                    wr32(b->se.va, kGeniSIrqClr, st & ~kSIrqErrMask);
                }
                if ((st & kSIrqErrMask) != 0u ||
                    (rd32(b->se.va, kGeniRxFifoSt) & 0x01ffffffu) != 0u ||
                    qbt_transport_tx_pending() != 0u) {
                    continue;
                }
                wr32(b->se.va, kGeniSeIrqEn, kSeIrqS);
                if ((rd32(b->se.va, kGeniRxFifoSt) & 0x01ffffffu) == 0u &&
                    qbt_transport_tx_pending() == 0u) {
                    btWaitMs(b, 50u);
                }
                wr32(b->se.va, kGeniSeIrqEn, 0u);
            } else {
                btWaitMs(b, 1u);
            }
        }
    }
}

} // namespace

extern "C" void baldur_bluetooth_probe(void) {
    unsigned mode = 0;
    if (!PE_parse_boot_argn("baldur-bt", &mode, sizeof(mode)) || mode == 0u) {
        return;
    }
    thread_t th = nullptr;
    if (kernel_thread_start(btWorker, reinterpret_cast<void *>(static_cast<uintptr_t>(mode)), &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    }
}
