// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * BALDUR (TB323FU / SM8850P) PMIC SDAM2 One-Shot Next-Boot Switch.
 *
 * Target peripheral: pmk8850@0/sdam@7100 (SPMI bus 0, SID 0, PPID = 0x071).
 *
 * Safe unused SDAM2 register layout (outside all Qualcomm/Lenovo Canoe DT
 * reservations: 0x48 restart, 0x50 bob1-off-mode-enable, 0x59 xo_calib-data,
 * 0x76..0x7B alarm-log, 0x9A..0xA2 fmd-*):
 *   - 0x68 : next-boot target byte
 *            0x00 = clear/default, 0x01 = Android, 0x02 = macOS, 0x04 = UEFI Menu
 *   - 0x69 : bitwise complement (~target), or 0x00 when cleared
 *            Written BEFORE 0x68 on arm (0x69=~target, then 0x68=target), and
 *            cleared AFTER 0x68 on disarm (0x68=0x00, then 0x69=0x00), so any
 *            power loss mid-write leaves a non-matching pair ignored by Stage 0.
 *   - 0x70..0x71 : Stage 0 stage marker (read-only telemetry).
 *
 * All writes are strictly allowlisted to offsets 0x68..0x69, serialized by a
 * dedicated IOLock (sleepable sysctl context only; never invoked from atomic or
 * quiesce paths), and gated by SPMI v8 version, EE 0 HLOS owner, dual-window
 * (OBS + CHNLS) PERPH_TYPE == 0x2E, and SDAM_SIZE validation
 * (SDAM_SIZE at 0x44 encodes payload size in 32-byte blocks starting at reg
 * 0x40, so mem_end = 0x40 + size_reg * 32; size_reg >= 2 covers 0x40..0x7F,
 * mem_end = 0x80 >= 0x72).
 */
#ifdef BALDUR_SDAM_HOST_TEST
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define BALDUR_SDAM_DSB() __sync_synchronize()
struct sysctl_oid {};
struct sysctl_req {
    void *oldptr;
    size_t oldlen;
    size_t oldidx;
    const void *newptr;
    size_t newlen;
};
static inline int SYSCTL_OUT(struct sysctl_req *req, const void *src, size_t len) {
    if (!req->oldptr) {
        req->oldidx = len;
        return 0;
    }
    if (req->oldlen < len) return ENOMEM;
    memcpy(req->oldptr, src, len);
    req->oldidx = len;
    return 0;
}
static inline int SYSCTL_IN(struct sysctl_req *req, void *dst, size_t len) {
    if (!req->newptr || req->newlen < len) return EINVAL;
    memcpy(dst, req->newptr, len);
    return 0;
}
extern bool baldur_sdam_host_is_root(void);
extern bool baldur_sdam_host_map(uint64_t base, uint64_t size, volatile uint32_t **outVa);
extern void baldur_sdam_host_unmap(volatile uint32_t *va);
extern void baldur_sdam_host_on_spmi_cmd(volatile uint32_t *ch, bool isObs);
static inline void *kauth_cred_get(void) { return nullptr; }
static inline bool kauth_cred_issuser(void *) { return baldur_sdam_host_is_root(); }
#else
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <sys/errno.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#define BALDUR_SDAM_DSB() __asm__ volatile("dsb sy" ::: "memory")
SYSCTL_DECL(_kern);
#endif

namespace {

constexpr uint64_t kSpmiCore       = 0x0C400000ULL;
constexpr uint64_t kSpmiChnlMap    = 0x0C403000ULL;
constexpr uint64_t kSpmiChnlOwner0 = 0x0C42A000ULL;
constexpr uint64_t kSpmiObs        = 0x0C4C0000ULL;
constexpr uint64_t kSpmiChnls      = 0x0C900000ULL;

constexpr uint32_t kSpmiV8Min      = 0x80000000u;
constexpr uint32_t kMaxBus0Apids   = 8192u;
constexpr uint32_t kObsStride      = 0x20u;
constexpr uint32_t kChnlStride     = 0x200u;

constexpr uint32_t kSdamPpid       = 0x071u;  // pmk8850@0/sdam@7100 (bus 0, SID 0)
constexpr uint8_t  kRegPerphType   = 0x04u;
constexpr uint8_t  kRegPerphSub    = 0x05u;
constexpr uint8_t  kRegSdamSize    = 0x44u;
constexpr uint8_t  kSdamPerphType  = 0x2Eu;

constexpr uint8_t  kSdamMemStart    = 0x40u;  // SDAM RAM payload starts at register 0x40
constexpr uint8_t  kSdamNextOff     = 0x68u;
constexpr uint8_t  kSdamCompOff     = 0x69u;
constexpr uint8_t  kSdamStageLo     = 0x70u;
constexpr uint8_t  kSdamStageHi     = 0x71u;
// SDAM_SIZE (0x44) encodes RAM payload size in 32-byte blocks starting at reg 0x40
// (mem_end = 0x40 + size_reg * 32). size_reg >= 2 gives 64 B (0x40..0x7F, mem_end = 0x80 >= 0x72).
constexpr uint32_t kSdamRequiredEnd = (uint32_t)kSdamStageHi + 1u;  // 0x72

constexpr bool isCanoeDtReservedSdamOffset(uint8_t off) {
    // Complete TB323FU / Canoe vendor_boot DTB sdam@7100 reserved nvmem offsets:
    //   0x48       : restart
    //   0x50       : bob1-off-mode-enable
    //   0x59       : xo_calib-data
    //   0x76..0x7B : alarm-log (6 bytes)
    //   0x9A..0xA2 : fmd-set (0x9A), fmd_cont_after_pon (0x9C),
    //                fmd-chg-pon (0x9F), fmd-cnt2-stop (0xA2)
    return off == 0x48u || off == 0x50u || off == 0x59u ||
           (off >= 0x76u && off <= 0x7Bu) ||
           (off >= 0x9Au && off <= 0xA2u);
}
static_assert(!isCanoeDtReservedSdamOffset(kSdamNextOff), "kSdamNextOff collides with Canoe DT");
static_assert(!isCanoeDtReservedSdamOffset(kSdamCompOff), "kSdamCompOff collides with Canoe DT");
static_assert(!isCanoeDtReservedSdamOffset(kSdamStageLo), "kSdamStageLo collides with Canoe DT");
static_assert(!isCanoeDtReservedSdamOffset(kSdamStageHi), "kSdamStageHi collides with Canoe DT");

constexpr int kBootNone    = 0;
constexpr int kBootAndroid = 1;
constexpr int kBootMacos   = 2;
constexpr int kBootMenu    = 4;

#ifndef BALDUR_SDAM_HOST_TEST
struct Win {
    IOMemoryMap *map = nullptr;
    volatile uint32_t *va = nullptr;
};

bool mapWin(Win &w, uint64_t base, uint64_t size) {
    IODeviceMemory *m = IODeviceMemory::withRange(base, size);
    w.map = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (m) m->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

void unmapWin(Win &w) {
    if (w.map) w.map->release();
    w.map = nullptr;
    w.va = nullptr;
}
#else
struct Win {
    volatile uint32_t *va = nullptr;
};

bool mapWin(Win &w, uint64_t base, uint64_t size) {
    w.va = nullptr;
    return baldur_sdam_host_map(base, size, &w.va) && w.va != nullptr;
}

void unmapWin(Win &w) {
    if (w.va) baldur_sdam_host_unmap(w.va);
    w.va = nullptr;
}
#endif

struct SdamState {
    bool ready = false;
    uint32_t ver = 0;
    uint32_t apid = 0;
    uint32_t owner = 0xFFu;
    uint8_t perphType = 0;
    uint8_t perphSub = 0;
    uint32_t sizeBytes = 0;
    Win obsWin;
    Win chnWin;
    volatile uint32_t *obsCh = nullptr;
    volatile uint32_t *chnCh = nullptr;
};

SdamState gSdam;
#ifndef BALDUR_SDAM_HOST_TEST
IOLock *gSdamLock = nullptr;
struct sysctl_oid gNextBootOid;
struct sysctl_oid gSdamInfoOid;
volatile uint32_t gSdamProbed = 0;
#endif

int spmiWait(volatile uint32_t *ch) {
    for (unsigned i = 0; i < 50000u; ++i) {
        const uint32_t st = ch[0x08u / 4u];
        if (st & 1u) {
            return (st & 0x0Eu) ? -2 : 0;
        }
    }
    return -1;
}

int spmiRead8(volatile uint32_t *ch, bool isObs, uint8_t reg, uint8_t *out) {
    (void)isObs;
    if (!ch || !out) return -EINVAL;
    ch[0x00u / 4u] = (1u << 27) | ((uint32_t)reg << 4);  // EXT_READL, bc=0 (1 byte)
    BALDUR_SDAM_DSB();
#ifdef BALDUR_SDAM_HOST_TEST
    baldur_sdam_host_on_spmi_cmd(ch, isObs);
#endif
    const int rc = spmiWait(ch);
    if (rc == 0) {
        *out = (uint8_t)(ch[0x18u / 4u] & 0xFFu);
    }
    return rc;
}

int spmiWrite8Allowlisted(volatile uint32_t *ch, uint8_t reg, uint8_t val) {
    if (!ch) return -EINVAL;
    // Hard structural guard: NEVER allow writes outside safe unused bytes 0x68..0x69.
    if (reg != kSdamNextOff && reg != kSdamCompOff) {
        return -EPERM;
    }
    ch[0x10u / 4u] = val;
    ch[0x00u / 4u] = (0u << 27) | ((uint32_t)reg << 4);  // EXT_WRITEL, bc=0 (1 byte)
    BALDUR_SDAM_DSB();
#ifdef BALDUR_SDAM_HOST_TEST
    baldur_sdam_host_on_spmi_cmd(ch, false);
#endif
    return spmiWait(ch);
}

bool isValidNextBoot(int val) {
    return val == kBootNone || val == kBootAndroid || val == kBootMacos || val == kBootMenu;
}

int decodeNextBoot(uint8_t b68, uint8_t b69) {
    if ((b68 == (uint8_t)kBootAndroid ||
         b68 == (uint8_t)kBootMacos ||
         b68 == (uint8_t)kBootMenu) &&
        b69 == (uint8_t)(~b68)) {
        return (int)b68;
    }
    // Both 0x00/0x00 and unpaired/foreign bytes are ignored by Stage 0 and
    // decoded as STAGE0_ID_NONE (0), matching firmware/Stage0/handoff.h.
    // Raw bytes remain visible via kern.baldur_sdam_info (raw68=%02x%02x).
    return kBootNone;
}

void sdamLock() {
#ifndef BALDUR_SDAM_HOST_TEST
    if (gSdamLock) IOLockLock(gSdamLock);
#endif
}

void sdamUnlock() {
#ifndef BALDUR_SDAM_HOST_TEST
    if (gSdamLock) IOLockUnlock(gSdamLock);
#endif
}

int sdamReadNextBootUnlocked(int *outVal, uint8_t *out68, uint8_t *out69) {
    if (!gSdam.ready || !gSdam.chnCh) return ENXIO;
    uint8_t b68 = 0, b69 = 0;
    if (spmiRead8(gSdam.chnCh, false, kSdamNextOff, &b68) != 0) return EIO;
    if (spmiRead8(gSdam.chnCh, false, kSdamCompOff, &b69) != 0) return EIO;
    if (out68) *out68 = b68;
    if (out69) *out69 = b69;
    if (outVal) *outVal = decodeNextBoot(b68, b69);
    return 0;
}

int sdamGetNextBoot(int *outVal) {
    if (!outVal) return EINVAL;
    sdamLock();
    const int err = sdamReadNextBootUnlocked(outVal, nullptr, nullptr);
    sdamUnlock();
    return err;
}

int sdamSetNextBoot(int val) {
    if (!isValidNextBoot(val)) return EINVAL;
    if (!gSdam.ready || !gSdam.chnCh) return ENXIO;

    sdamLock();
    int err = 0;
    uint8_t rb68 = 0xFFu, rb69 = 0xFFu;
    if (val == kBootNone) {
        // Clear target byte 0x68 FIRST, then complement 0x69.
        int w1 = spmiWrite8Allowlisted(gSdam.chnCh, kSdamNextOff, 0x00u);
        int w2 = (w1 == 0) ? spmiWrite8Allowlisted(gSdam.chnCh, kSdamCompOff, 0x00u) : w1;
        int r1 = (w2 == 0) ? spmiRead8(gSdam.chnCh, false, kSdamNextOff, &rb68) : -1;
        int r2 = (r1 == 0) ? spmiRead8(gSdam.chnCh, false, kSdamCompOff, &rb69) : -1;
        if (w1 != 0 || w2 != 0 || r1 != 0 || r2 != 0 || rb68 != 0x00u || rb69 != 0x00u) {
            (void)spmiWrite8Allowlisted(gSdam.chnCh, kSdamNextOff, 0x00u);
            (void)spmiWrite8Allowlisted(gSdam.chnCh, kSdamCompOff, 0x00u);
            err = EIO;
        }
    } else {
        // Torn-write immune arm: write complement 0x69 FIRST, then target 0x68.
        const uint8_t target = (uint8_t)val;
        const uint8_t comp = (uint8_t)(~target);
        int w1 = spmiWrite8Allowlisted(gSdam.chnCh, kSdamCompOff, comp);
        int w2 = (w1 == 0) ? spmiWrite8Allowlisted(gSdam.chnCh, kSdamNextOff, target) : w1;
        int r1 = (w2 == 0) ? spmiRead8(gSdam.chnCh, false, kSdamNextOff, &rb68) : -1;
        int r2 = (r1 == 0) ? spmiRead8(gSdam.chnCh, false, kSdamCompOff, &rb69) : -1;
        if (w1 != 0 || w2 != 0 || r1 != 0 || r2 != 0 || rb68 != target || rb69 != comp) {
            (void)spmiWrite8Allowlisted(gSdam.chnCh, kSdamNextOff, 0x00u);
            (void)spmiWrite8Allowlisted(gSdam.chnCh, kSdamCompOff, 0x00u);
            err = EIO;
        }
    }
    sdamUnlock();
    return err;
}

size_t sdamFormatInfo(char *buf, size_t cap) {
    if (!buf || cap == 0) return 0;
    uint8_t raw68 = 0, raw69 = 0, st70 = 0, st71 = 0;
    int next = -1;
    if (gSdam.ready && gSdam.chnCh) {
        sdamLock();
        int decoded = kBootNone;
        if (sdamReadNextBootUnlocked(&decoded, &raw68, &raw69) == 0) {
            next = decoded;
        }
        (void)spmiRead8(gSdam.chnCh, false, kSdamStageLo, &st70);
        (void)spmiRead8(gSdam.chnCh, false, kSdamStageHi, &st71);
        sdamUnlock();
    }
    const int n = snprintf(
        buf, cap,
        "ready=%u ver=0x%x apid=%u owner=%u type=0x%02x size=%u next=%d raw68=%02x%02x stage70=%02x%02x",
        gSdam.ready ? 1u : 0u,
        gSdam.ver,
        gSdam.apid,
        gSdam.owner,
        gSdam.perphType,
        gSdam.sizeBytes,
        next,
        raw68, raw69,
        st70, st71);
    if (n < 0) {
        buf[0] = '\0';
        return 1;
    }
    return ((size_t)n < cap) ? (size_t)n + 1u : cap;
}

void sdamResetState() {
    unmapWin(gSdam.obsWin);
    unmapWin(gSdam.chnWin);
    gSdam.obsCh = nullptr;
    gSdam.chnCh = nullptr;
    gSdam.ready = false;
    gSdam.ver = 0;
    gSdam.apid = 0;
    gSdam.owner = 0xFFu;
    gSdam.perphType = 0;
    gSdam.perphSub = 0;
    gSdam.sizeBytes = 0;
}

bool sdamProbeHardware() {
    sdamResetState();

    Win core, chnlMap, chnlOwner0;
    if (!mapWin(core, kSpmiCore, 0x1000ULL) ||
        !mapWin(chnlMap, kSpmiChnlMap, 4ULL * kMaxBus0Apids) ||
        !mapWin(chnlOwner0, kSpmiChnlOwner0, 4ULL * kMaxBus0Apids)) {
        unmapWin(core);
        unmapWin(chnlMap);
        unmapWin(chnlOwner0);
        printf("[BALDUR-SDAM] probe: MMIO map failed\n");
        return false;
    }

    const uint32_t ver = core.va[0];
    const uint32_t feat0 = core.va[1];
    gSdam.ver = ver;

    if (ver < kSpmiV8Min) {
        unmapWin(core);
        unmapWin(chnlMap);
        unmapWin(chnlOwner0);
        printf("[BALDUR-SDAM] probe: unsupported SPMI ver=0x%x\n", ver);
        return false;
    }

    uint32_t bus0Count = feat0 & 0x1FFFu;
    if (bus0Count > kMaxBus0Apids) {
        bus0Count = kMaxBus0Apids;
    }
    if (bus0Count == 0u) {
        unmapWin(core);
        unmapWin(chnlMap);
        unmapWin(chnlOwner0);
        printf("[BALDUR-SDAM] probe: bus0_count=0\n");
        return false;
    }

    int foundApid = -1;
    uint32_t foundOwner = 0xFFu;
    for (uint32_t i = 0; i < bus0Count; ++i) {
        const uint32_t e = chnlMap.va[i];
        if (!e || (e & 0x1FFFu) != kSdamPpid) continue;
        const uint32_t ow = chnlOwner0.va[i] & 7u;
        if (foundApid < 0 || ow == 0u) {
            foundApid = (int)i;
            foundOwner = ow;
        }
    }

    unmapWin(core);
    unmapWin(chnlMap);
    unmapWin(chnlOwner0);

    if (foundApid < 0 || foundOwner != 0u) {
        gSdam.apid = (foundApid >= 0) ? (uint32_t)foundApid : 0u;
        gSdam.owner = foundOwner;
        printf("[BALDUR-SDAM] probe: PPID 0x%03x unavailable or not EE0 (apid=%d owner=%u)\n",
               kSdamPpid, foundApid, foundOwner);
        return false;
    }

    gSdam.apid = (uint32_t)foundApid;
    gSdam.owner = foundOwner;

    // Map only the single 4 KiB page containing the target APID's OBS and CHNLS registers.
    const uint64_t obsPhys = kSpmiObs + (uint64_t)gSdam.apid * kObsStride;
    const uint64_t obsPage = obsPhys & ~0xFFFULL;
    const uint32_t obsOff  = (uint32_t)(obsPhys & 0xFFFULL);

    const uint64_t chnPhys = kSpmiChnls + (uint64_t)gSdam.apid * kChnlStride;
    const uint64_t chnPage = chnPhys & ~0xFFFULL;
    const uint32_t chnOff  = (uint32_t)(chnPhys & 0xFFFULL);

    if (!mapWin(gSdam.obsWin, obsPage, 0x1000ULL) ||
        !mapWin(gSdam.chnWin, chnPage, 0x1000ULL)) {
        unmapWin(gSdam.obsWin);
        unmapWin(gSdam.chnWin);
        printf("[BALDUR-SDAM] probe: channel MMIO map failed (apid=%u)\n", gSdam.apid);
        return false;
    }

    gSdam.obsCh = gSdam.obsWin.va + (obsOff / 4u);
    gSdam.chnCh = gSdam.chnWin.va + (chnOff / 4u);

    uint8_t obsType = 0, obsSub = 0, chnType = 0, chnSub = 0;
    const int obsRc1 = spmiRead8(gSdam.obsCh, true, kRegPerphType, &obsType);
    const int obsRc2 = (obsRc1 == 0) ? spmiRead8(gSdam.obsCh, true, kRegPerphSub, &obsSub) : obsRc1;
    const int chnRc1 = spmiRead8(gSdam.chnCh, false, kRegPerphType, &chnType);
    const int chnRc2 = (chnRc1 == 0) ? spmiRead8(gSdam.chnCh, false, kRegPerphSub, &chnSub) : chnRc1;

    gSdam.perphType = chnType;
    gSdam.perphSub = chnSub;

    if (obsRc2 != 0 || chnRc2 != 0 ||
        obsType != kSdamPerphType || chnType != kSdamPerphType ||
        obsSub != chnSub) {
        printf("[BALDUR-SDAM] probe: SAFETY ABORT apid=%u obs(%d,0x%02x/0x%02x) chn(%d,0x%02x/0x%02x)\n",
               gSdam.apid, obsRc2, obsType, obsSub, chnRc2, chnType, chnSub);
        unmapWin(gSdam.obsWin);
        unmapWin(gSdam.chnWin);
        gSdam.obsCh = nullptr;
        gSdam.chnCh = nullptr;
        return false;
    }

    uint8_t obsSizeReg = 0, chnSizeReg = 0;
    const int obsSzRc = spmiRead8(gSdam.obsCh, true, kRegSdamSize, &obsSizeReg);
    const int chnSzRc = spmiRead8(gSdam.chnCh, false, kRegSdamSize, &chnSizeReg);
    // SDAM_SIZE (0x44) encodes payload size in 32-byte blocks starting at register 0x40
    // (mem_end = 0x40 + size_reg * 32). size_reg >= 2 covers 0x40..0x7F (mem_end = 0x80 >= 0x72).
    const uint32_t sizeBytes = (uint32_t)chnSizeReg * 32u;
    const uint32_t memEnd = (uint32_t)kSdamMemStart + sizeBytes;
    gSdam.sizeBytes = sizeBytes;

    if (obsSzRc != 0 || chnSzRc != 0 || obsSizeReg != chnSizeReg ||
        chnSizeReg < 2u || memEnd < kSdamRequiredEnd) {
        printf("[BALDUR-SDAM] probe: SDAM_SIZE invalid obs(%d,%u) chn(%d,%u -> %u B, mem_end=0x%x)\n",
               obsSzRc, obsSizeReg, chnSzRc, chnSizeReg, sizeBytes, memEnd);
        unmapWin(gSdam.obsWin);
        unmapWin(gSdam.chnWin);
        gSdam.obsCh = nullptr;
        gSdam.chnCh = nullptr;
        return false;
    }

    gSdam.ready = true;

    char info[192];
    (void)sdamFormatInfo(info, sizeof(info));
    printf("[BALDUR-SDAM] %s\n", info);
    return true;
}

int baldur_next_boot_sysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (!gSdam.ready || !gSdam.chnCh) return ENXIO;
    int val = kBootNone;
    const int rdErr = sdamGetNextBoot(&val);
    if (rdErr) return rdErr;
    const int err = SYSCTL_OUT(req, &val, sizeof(val));
    if (err || !req->newptr) return err;
    if (!kauth_cred_issuser(kauth_cred_get())) return EPERM;
    if (req->newlen != sizeof(val)) return EINVAL;
    int newVal = 0;
    const int inErr = SYSCTL_IN(req, &newVal, sizeof(newVal));
    if (inErr) return inErr;
    return sdamSetNextBoot(newVal);
}

int baldur_sdam_info_sysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    if (req->newptr) return EPERM;
    char text[192];
    const size_t n = sdamFormatInfo(text, sizeof(text));
    return SYSCTL_OUT(req, text, n);
}

}  // namespace

#ifndef BALDUR_SDAM_HOST_TEST
extern "C" void baldur_sdam_probe(void) {
    if (__atomic_exchange_n(&gSdamProbed, 1u, __ATOMIC_ACQ_REL)) {
        return;
    }
    if (!gSdamLock) {
        gSdamLock = IOLockAlloc();
    }
    if (!gSdamLock) {
        printf("[BALDUR-SDAM] probe: IOLockAlloc failed\n");
    } else {
        (void)sdamProbeHardware();
    }

    gNextBootOid.oid_parent = &sysctl__kern_children;
    gNextBootOid.oid_number = OID_AUTO;
    gNextBootOid.oid_kind = (int)(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gNextBootOid.oid_name = "baldur_next_boot";
    gNextBootOid.oid_handler = baldur_next_boot_sysctl;
    gNextBootOid.oid_fmt = "I";
    gNextBootOid.oid_descr = "PMIC SDAM2 one-shot next-boot target (0=clear, 1=Android, 2=macOS, 4=Menu)";
    gNextBootOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gNextBootOid);

    gSdamInfoOid.oid_parent = &sysctl__kern_children;
    gSdamInfoOid.oid_number = OID_AUTO;
    gSdamInfoOid.oid_kind = (int)(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gSdamInfoOid.oid_name = "baldur_sdam_info";
    gSdamInfoOid.oid_handler = baldur_sdam_info_sysctl;
    gSdamInfoOid.oid_fmt = "A";
    gSdamInfoOid.oid_descr = "PMIC SDAM2 one-shot boot switch telemetry";
    gSdamInfoOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gSdamInfoOid);
}
#endif
