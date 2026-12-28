// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur, SM8850P) Awinic AW99706A
// 12-bit Backlight Driver (AppleARMBacklight).
//
// Hardware facts (verified from baldur-backlight.dtsi & SM8850 DTB):
//   - Awinic AW99706A @ I2C 0x76 on i2c12 (QUP2 SE4 @ 0x00890000)
//   - TLMM pins: SDA = GPIO 208 (qup2_se4_l0), SCL = GPIO 209 (qup2_se4_l1)
//     TLMM base 0x0f100000 + 208 * 0x1000 = 0x0f1d0000 (size 0x2000 covers 208..209)
//   - HWEN (pmh0110_f_e0_gpios 9) and CFG0/1/2/6/0x0c/0x07 are left untouched as
//     the bootloader configured them (28 mA, DC dim, 750 kHz, 3 A limit).
//   - Registers written:
//       0x04 CFG4 = (cfg4_upper & 0xf0) | ((level >> 8) & 0x0f)  (12-bit MSB)
//       0x05 CFG5 = level & 0xff                                 (12-bit LSB)
//       0x0d      = str_en_on (0xf8) when level > 0, 0x00 when level == 0
//   - Range: 0..4095 (default 2047).
//
// Bus transport & macOS CoreBrightness integration modeled directly on
// UniXNU-iceland/package/power/IcelandBacklight.cpp (open-drain TLMM bit-bang
// I2C ~100 kHz + AppleARMBacklight metaclass impersonation).
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOWorkLoop.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
void baldur_backlight_static_init(void) __asm__("__GLOBAL__sub_I_BaldurBacklight.cpp");
void baldur_backlight_probe(void);
void baldur_backlight_sleep(bool dark);
void baldur_backlight_diag(int32_t *outStage, uint32_t *outLevel,
                           uint32_t *outWrites, uint32_t *outErrs);
}

namespace {
constexpr uint64_t kTlmmBase        = 0x0f1d0000ULL;  // GPIO 208..209
constexpr uint64_t kTlmmSize        = 0x2000ULL;
constexpr uint32_t kPinStride       = 0x1000u;
constexpr uint32_t kPinCtlOff       = 0x0u;
constexpr uint32_t kPinIoOff        = 0x4u;
constexpr uint32_t kCtlOe           = 1u << 9;
constexpr uint32_t kCtlEgpioPresent = 1u << 11;
constexpr uint32_t kCtlEgpioEnable  = 1u << 12;
constexpr uint32_t kPullUp          = 3u;
constexpr uint32_t kPinSda          = 0u;  // GPIO 208
constexpr uint32_t kPinScl          = 1u;  // GPIO 209

constexpr uint8_t  kAwAddr          = 0x76u;
constexpr uint8_t  kRegCfg0         = 0x00u;
constexpr uint8_t  kRegBrtMsb       = 0x04u;
constexpr uint8_t  kRegBrtLsb       = 0x05u;
constexpr uint8_t  kRegStrEn        = 0x0du;

constexpr uint32_t kMaxLevel        = 4095u;
constexpr uint32_t kDefaultLevel    = 2047u;
constexpr uint32_t kMinNits         = 2u;
constexpr uint32_t kMidNits         = 180u;
constexpr uint32_t kMaxNits         = 600u;
constexpr uint32_t kStepMs          = 16u;

IOMemoryMap *gTlmmMap = nullptr;
volatile uint8_t *gTlmmVa = nullptr;
IOLock *gBusLock = nullptr;
uint64_t gQuarterTicks = 0;
uint64_t gStretchLimitTicks = 0;
uint8_t gCfg4Upper = 0;
uint8_t gStrEnOn = 0xf8u;
bool gStrIsOn = true;
int32_t gInitLevel = -1;
int32_t gLastShown = -1;
volatile int32_t gStage = 0;
volatile uint32_t gWriteCount = 0;
volatile uint32_t gWriteErrors = 0;
volatile uint64_t gRequest = 0;
volatile uint32_t gCurrentLevel = kDefaultLevel;
volatile uint32_t gPowerStateReq = 0;  // 0=none, 1=OFF, 2=ON
volatile uint32_t gPowerReqGen = 0;    // monotonic request generation (prevents stale retries overwriting newer requests)
IOTimerEventSource *gReqTimer = nullptr;

inline volatile uint32_t *pinCtl(uint32_t pin) {
    return reinterpret_cast<volatile uint32_t *>(gTlmmVa + (uintptr_t)pin * kPinStride + kPinCtlOff);
}
inline volatile uint32_t *pinIo(uint32_t pin) {
    return reinterpret_cast<volatile uint32_t *>(gTlmmVa + (uintptr_t)pin * kPinStride + kPinIoOff);
}
inline void barrier() { __asm__ volatile("dsb sy" ::: "memory"); }

inline void quarterWait() {
    const uint64_t until = mach_absolute_time() + gQuarterTicks;
    while (mach_absolute_time() < until) {
        __asm__ volatile("yield" ::: "memory");
    }
}

inline void driveLine(uint32_t pin, bool high) {
    volatile uint32_t *ctl = pinCtl(pin);
    uint32_t v = *ctl;
    *ctl = high ? (v & ~kCtlOe) : (v | kCtlOe);
    (void)*ctl;
}

inline bool readLine(uint32_t pin) {
    return (*pinIo(pin) & 1u) != 0;
}

bool sclHigh() {
    const uint64_t start = mach_absolute_time();
    driveLine(kPinScl, true);
    while (!readLine(kPinScl)) {
        if (mach_absolute_time() - start > gStretchLimitTicks) return false;
    }
    quarterWait();
    return true;
}

void setupBusPins() {
    const uint32_t pins[2] = { kPinSda, kPinScl };
    for (uint32_t pin : pins) {
        uint32_t saved = *pinCtl(pin);
        *pinIo(pin) = 0u;  // Output value stays 0; open-drain toggles OE only
        uint32_t v = (saved & ~0x3ffu) | kPullUp;  // func=0 (GPIO), drv=0 (2 mA), pull-up, input
        if (v & kCtlEgpioPresent) v |= kCtlEgpioEnable;
        *pinCtl(pin) = v;
    }
    barrier();
}

void i2cStart() {
    driveLine(kPinSda, true);
    (void)sclHigh();
    driveLine(kPinSda, false);
    quarterWait();
    driveLine(kPinScl, false);
    quarterWait();
}

void i2cStop() {
    driveLine(kPinSda, false);
    quarterWait();
    (void)sclHigh();
    driveLine(kPinSda, true);
    quarterWait();
}

bool i2cOut(uint8_t byte) {
    for (int bit = 7; bit >= 0; --bit) {
        driveLine(kPinSda, ((byte >> bit) & 1u) != 0);
        quarterWait();
        if (!sclHigh()) return false;
        driveLine(kPinScl, false);
        quarterWait();
    }
    driveLine(kPinSda, true);
    quarterWait();
    if (!sclHigh()) return false;
    const bool ack = !readLine(kPinSda);
    driveLine(kPinScl, false);
    quarterWait();
    return ack;
}

uint8_t i2cIn(bool ack) {
    uint8_t byte = 0;
    driveLine(kPinSda, true);
    for (int bit = 7; bit >= 0; --bit) {
        quarterWait();
        (void)sclHigh();
        byte = (uint8_t)((byte << 1) | (readLine(kPinSda) ? 1u : 0u));
        driveLine(kPinScl, false);
        quarterWait();
    }
    driveLine(kPinSda, !ack);
    quarterWait();
    (void)sclHigh();
    driveLine(kPinScl, false);
    quarterWait();
    driveLine(kPinSda, true);
    return byte;
}

bool awWriteReg(uint8_t reg, uint8_t val) {
    i2cStart();
    const bool ok = i2cOut((uint8_t)(kAwAddr << 1)) && i2cOut(reg) && i2cOut(val);
    i2cStop();
    return ok;
}

bool awWrite2(uint8_t reg, uint8_t v0, uint8_t v1) {
    i2cStart();
    const bool ok = i2cOut((uint8_t)(kAwAddr << 1)) && i2cOut(reg) && i2cOut(v0) && i2cOut(v1);
    i2cStop();
    return ok;
}

bool awReadReg(uint8_t reg, uint8_t *val) {
    i2cStart();
    bool ok = i2cOut((uint8_t)(kAwAddr << 1)) && i2cOut(reg);
    if (ok) {
        i2cStart();
        ok = i2cOut((uint8_t)((kAwAddr << 1) | 1u));
        if (ok) *val = i2cIn(false);
    }
    i2cStop();
    return ok;
}

bool awReadState(uint8_t *cfg0, uint8_t *cfg4, uint8_t *cfg5, uint8_t *strEn, uint32_t *lvl) {
    const bool ok = awReadReg(kRegCfg0, cfg0) &&
                    awReadReg(kRegBrtMsb, cfg4) &&
                    awReadReg(kRegBrtLsb, cfg5) &&
                    awReadReg(kRegStrEn, strEn);
    *lvl = (((uint32_t)(*cfg4) & 0x0fu) << 8) | (uint32_t)(*cfg5);
    return ok;
}

bool applyHardwareLevel(uint32_t requested, bool force, bool allowCutStr = false) {
    if (!gTlmmVa || !gBusLock) return false;
    if (requested > kMaxLevel) requested = kMaxLevel;

    IOLockLock(gBusLock);
    if (!force && gLastShown == (int32_t)requested) {
        IOLockUnlock(gBusLock);
        return true;
    }

    const uint8_t msb = (uint8_t)(gCfg4Upper | ((requested >> 8) & 0x0fu));
    const uint8_t lsb = (uint8_t)(requested & 0xffu);
    const bool wantOn = (requested > 0u) || !allowCutStr;
    /* Single atomic 2-byte I2C burst write (0x04 MSB + 0x05 LSB) prevents
     * AW99706A transient 0/2x flashes when crossing 256-step boundaries. */
    bool ok = awWrite2(kRegBrtMsb, msb, lsb);
    if (ok && wantOn != gStrIsOn) {
        ok = awWriteReg(kRegStrEn, wantOn ? gStrEnOn : 0x00u);
        if (ok) gStrIsOn = wantOn;
    }
    if (ok && gWriteCount < 4u) {
        uint8_t rbMsb = 0, rbLsb = 0;
        bool rbOk = awReadReg(kRegBrtMsb, &rbMsb) && awReadReg(kRegBrtLsb, &rbLsb);
        uint32_t rbLvl = (((uint32_t)rbMsb & 0x0fu) << 8) | rbLsb;
        if (!rbOk || rbLvl != requested) {
            ok = awWrite2(kRegBrtMsb, msb, lsb);
            if (ok && wantOn) {
                ok = awWriteReg(kRegStrEn, gStrEnOn);
                if (ok) gStrIsOn = true;
            }
        }
    }
    __atomic_fetch_add(&gWriteCount, 1u, __ATOMIC_RELAXED);
    if (ok) gLastShown = (int32_t)requested;
    else __atomic_fetch_add(&gWriteErrors, 1u, __ATOMIC_RELAXED);
    IOLockUnlock(gBusLock);
    return ok;
}
}  // namespace

class BaldurBacklight : public IOService {
    OSDeclareDefaultStructors(BaldurBacklight)
    IOWorkLoop *loop = nullptr;
    IOTimerEventSource *fade = nullptr, *reqTimer = nullptr;
    uint32_t level = kDefaultLevel, from = kDefaultLevel, to = kDefaultLevel;
    uint64_t startAbs = 0, periodAbs = 0;
    uint32_t setCount = 0;
    uint32_t powerRetryCount = 0;
    uint32_t lastPowerGen = 0;
    bool displayOn = true;

    static constexpr uint32_t kMaxPowerRetries = 5u;

    static inline const OSMetaClass *gAppleClass = nullptr;
    static inline bool gImpersonating = false;

    static uint64_t nowAbs() { return mach_absolute_time(); }

    bool applyCurrent(bool force = false) {
        __atomic_store_n(&gCurrentLevel, level, __ATOMIC_RELEASE);
        if (!displayOn) return true;
        /* Cut STR_EN when macOS Display Sleep explicitly requests brightness == 0. */
        return applyHardwareLevel(level, force, level == 0u);
    }

    void schedulePowerRetry(uint32_t reqCode, uint32_t reqGen) {
        /* Only retry if no newer power transition arrived and retry budget remains. */
        if (__atomic_load_n(&gPowerReqGen, __ATOMIC_ACQUIRE) != reqGen) return;
        if (powerRetryCount >= kMaxPowerRetries) {
            printf("BALDUR Backlight: power req=%u gen=%u failed after %u retries; giving up\n",
                   reqCode, reqGen, powerRetryCount);
            return;
        }
        powerRetryCount++;
        uint32_t expected = 0u;
        if (__atomic_compare_exchange_n(&gPowerStateReq, &expected, reqCode,
                                        false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            if (reqTimer) reqTimer->setTimeoutMS(20u * powerRetryCount);
        }
    }

    void handlePower(bool on, uint32_t reqGen) {
        fade->cancelTimeout();
        if (reqGen != lastPowerGen) {
            lastPowerGen = reqGen;
            powerRetryCount = 0u;
        }
        if (!on) {
            displayOn = false;
            if (!applyHardwareLevel(0u, true, true)) {
                schedulePowerRetry(1u, reqGen);
            } else {
                powerRetryCount = 0u;
            }
            return;
        }
        displayOn = true;
        const uint32_t target = (level > 0u) ? level : (gInitLevel > 0 ? (uint32_t)gInitLevel : kDefaultLevel);
        level = from = to = target;
        if (!applyCurrent(true)) {
            schedulePowerRetry(2u, reqGen);
        } else {
            powerRetryCount = 0u;
        }
    }

    static void reqFired(OSObject *owner, IOTimerEventSource *) {
        BaldurBacklight *self = static_cast<BaldurBacklight *>(owner);
        if (!self) return;
        const uint32_t gen = __atomic_load_n(&gPowerReqGen, __ATOMIC_ACQUIRE);
        const uint32_t p = __atomic_exchange_n(&gPowerStateReq, 0u, __ATOMIC_ACQ_REL);
        if (p == 1u) {
            self->handlePower(false, gen);
        } else if (p == 2u) {
            self->handlePower(true, gen);
        }
        uint64_t r = __atomic_exchange_n(&gRequest, 0ULL, __ATOMIC_ACQ_REL);
        if (r >> 63) self->beginFade((uint32_t)((r >> 16) & 0xffffu), (uint32_t)(r & 0xffffu));
    }

    static void fadeStep(OSObject *owner, IOTimerEventSource *sender) {
        BaldurBacklight *self = static_cast<BaldurBacklight *>(owner);
        if (!self || !self->displayOn) return;
        const uint64_t elapsed = nowAbs() - self->startAbs;
        uint32_t next = self->to;
        if (elapsed < self->periodAbs) {
            next = (uint32_t)((int64_t)self->from +
                              ((int64_t)self->to - (int64_t)self->from) * (int64_t)elapsed / (int64_t)self->periodAbs);
        }
        if (next != self->level) {
            self->level = next;
            (void)self->applyCurrent(false);
        }
        if (next != self->to) sender->setTimeoutMS(kStepMs);
    }

    void beginFade(uint32_t goal, uint32_t ms) {
        fade->cancelTimeout();
        if (!displayOn) {
            /* Display is OFF: remember latest requested target without lighting STR_EN. */
            level = from = to = goal;
            __atomic_store_n(&gCurrentLevel, level, __ATOMIC_RELEASE);
            return;
        }
        if (ms == 0u) {
            level = from = to = goal;
            (void)applyCurrent(false);
            return;
        }
        from = level;
        to = goal;
        startAbs = nowAbs();
        nanoseconds_to_absolutetime((uint64_t)ms * NSEC_PER_MSEC, &periodAbs);
        fadeStep(this, fade);
    }

    void publishParams(uint32_t val) {
        OSDictionary *brt = OSDictionary::withCapacity(3);
        OSDictionary *mn = OSDictionary::withCapacity(3);
        OSDictionary *params = OSDictionary::withCapacity(2);
        OSNumber *nMin = OSNumber::withNumber(0ULL, 32);
        OSNumber *nMax = OSNumber::withNumber(kMaxLevel, 32);
        OSNumber *nCur = OSNumber::withNumber(val, 32);
        OSNumber *mMin = OSNumber::withNumber(kMinNits * 1000ULL, 32);
        OSNumber *mMax = OSNumber::withNumber(kMaxNits * 1000ULL, 32);
        OSNumber *mCur = OSNumber::withNumber((uint64_t)val * kMaxNits * 1000ULL / kMaxLevel, 32);
        if (brt && mn && params && nMin && nMax && nCur && mMin && mMax && mCur) {
            brt->setObject("min", nMin); brt->setObject("max", nMax); brt->setObject("value", nCur);
            mn->setObject("min", mMin); mn->setObject("max", mMax); mn->setObject("value", mCur);
            params->setObject("brightness", brt);
            params->setObject("BrightnessMilliNits", mn);
            setProperty("IODisplayParameters", params);
        }
        OSSafeReleaseNULL(nMin); OSSafeReleaseNULL(nMax); OSSafeReleaseNULL(nCur);
        OSSafeReleaseNULL(mMin); OSSafeReleaseNULL(mMax); OSSafeReleaseNULL(mCur);
        OSSafeReleaseNULL(brt); OSSafeReleaseNULL(mn); OSSafeReleaseNULL(params);
    }

    void publishCalibration() {
        const int32_t table[3] = { (int32_t)(kMinNits << 16), (int32_t)(kMidNits << 16), (int32_t)(kMaxNits << 16) };
        if (OSData *d = OSData::withBytes(table, sizeof(table))) { setProperty("backlight-marketing-table", d); d->release(); }
        if (OSData *d = OSData::withBytes(&table[2], sizeof(table[2]))) { setProperty("LmaxProduct", d); d->release(); }
        if (OSNumber *n = OSNumber::withNumber(kMinNits, 32)) { setProperty("LminProduct", n); n->release(); }
        if (OSNumber *n = OSNumber::withNumber(kMidNits, 32)) { setProperty("LmidProduct", n); n->release(); }
        OSDictionary *cal = OSDictionary::withCapacity(6);
        if (cal) {
            const struct { const char *k; uint32_t v; } f[] = {
                {"lMinProduct", kMinNits}, {"lMidProduct", kMidNits}, {"lMaxProduct", kMaxNits},
                {"lMinPanel",   kMinNits}, {"lMidPanel",   kMidNits}, {"lMaxPanel",   kMaxNits},
            };
            for (const auto &it : f) {
                if (OSNumber *n = OSNumber::withNumber((uint64_t)it.v << 16, 32)) {
                    cal->setObject(it.k, n);
                    n->release();
                }
            }
            setProperty("backlight-calibration-parameters", cal);
            cal->release();
        }
    }

    bool impersonateAppleBacklight() {
        const OSSymbol *sym = OSSymbol::withCString("AppleARMBacklight");
        gAppleClass = sym ? OSMetaClass::getMetaClassWithName(sym) : nullptr;
        OSSafeReleaseNULL(sym);
        if (!gAppleClass) return false;
        __atomic_store_n(&gImpersonating, true, __ATOMIC_RELEASE);
        return true;
    }

    void publishService() {
        int32_t rd = gInitLevel;
        if (rd > (int32_t)kMaxLevel) rd = (int32_t)kMaxLevel;
        level = from = to = (rd > 0) ? (uint32_t)rd : kDefaultLevel;
        __atomic_store_n(&gCurrentLevel, level, __ATOMIC_RELEASE);
        gLastShown = (int32_t)level;

        uint32_t control = 1u;
        (void)PE_parse_boot_argn("backlight-control", &control, sizeof(control));
        bool imp = (control == 1u) && impersonateAppleBacklight();
        if (imp) {
            setProperty("NativeSandboxGrantProcess", "backboardd,WindowServer,corebrightnessd");
            setProperty("backlight-control", true);
            const uint8_t force = 1;
            if (OSData *d = OSData::withBytes(&force, sizeof(force))) {
                setProperty("force-brightness-control", d);
                d->release();
            }
        }
        publishCalibration();
        publishParams(level);
        registerService();
        __atomic_store_n(&gStage, imp ? 4 : 3, __ATOMIC_RELEASE);
        printf("BALDUR Backlight: AW99706A published as %s (ctrl=%u init=%u max=%u)\n",
               imp ? "AppleARMBacklight" : "BaldurBacklight", control, level, kMaxLevel);
    }

public:
    bool startBacklight() {
        setupBusPins();
        uint8_t cfg0 = 0, cfg4 = 0, cfg5 = 0, strEn = 0;
        uint32_t lvl = 0;
        if (!awReadState(&cfg0, &cfg4, &cfg5, &strEn, &lvl)) {
            printf("BALDUR Backlight: AW99706A no ACK at 0x%02x on GPIO 208/209\n", kAwAddr);
            __atomic_store_n(&gStage, -3, __ATOMIC_RELEASE);
            return false;
        }
        gCfg4Upper = cfg4 & 0xf0u;
        if (strEn != 0u) gStrEnOn = strEn;
        gStrIsOn = (strEn != 0u);
        gInitLevel = (int32_t)lvl;
        printf("BALDUR Backlight: AW99706A probe ok: cfg0=0x%02x cfg4=0x%02x cfg5=0x%02x str=0x%02x lvl=%u\n",
               cfg0, cfg4, cfg5, strEn, lvl);

        loop = IOWorkLoop::workLoop();
        fade = IOTimerEventSource::timerEventSource(this, &BaldurBacklight::fadeStep);
        reqTimer = IOTimerEventSource::timerEventSource(this, &BaldurBacklight::reqFired);
        if (!loop || !fade || !reqTimer ||
            loop->addEventSource(fade) != kIOReturnSuccess ||
            loop->addEventSource(reqTimer) != kIOReturnSuccess) {
            if (loop && fade) loop->removeEventSource(fade);
            if (loop && reqTimer) loop->removeEventSource(reqTimer);
            OSSafeReleaseNULL(fade);
            OSSafeReleaseNULL(reqTimer);
            OSSafeReleaseNULL(loop);
            __atomic_store_n(&gStage, -2, __ATOMIC_RELEASE);
            return false;
        }
        __atomic_store_n(&gReqTimer, reqTimer, __ATOMIC_RELEASE);
        __atomic_store_n(&gStage, 2, __ATOMIC_RELEASE);
        publishService();
        return true;
    }

    IOReturn setProperties(OSObject *properties) override {
        OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
        if (!dict) return kIOReturnBadArgument;
        uint32_t goal = __atomic_load_n(&gCurrentLevel, __ATOMIC_ACQUIRE);
        uint32_t ms = 0;
        /* Prefer explicit "brightness" over "brightness-nits" so dummy
         * brightness-nits=0 metadata updates from CoreBrightness on the lock
         * screen never blank or strobe the AW99706A backlight. */
        if (OSNumber *brt = OSDynamicCast(OSNumber, dict->getObject("brightness"))) {
            int32_t v = (int32_t)brt->unsigned32BitValue();
            goal = v < 0 ? 0u : ((uint32_t)v > kMaxLevel ? kMaxLevel : (uint32_t)v);
            if (OSNumber *fp = OSDynamicCast(OSNumber, dict->getObject("FadePeriod"))) {
                ms = (uint32_t)(((uint64_t)fp->unsigned32BitValue() * 1000ULL) >> 16);
                if (ms > 5000u) ms = 5000u;
            }
        } else if (OSNumber *nits = OSDynamicCast(OSNumber, dict->getObject("brightness-nits"))) {
            int32_t fixed = (int32_t)nits->unsigned32BitValue();
            if (fixed <= 0) {
                /* Ignore uncalibrated zero brightness-nits metadata probes. */
                return kIOReturnSuccess;
            }
            uint64_t scale = (uint64_t)kMaxNits << 16;
            uint64_t sc = ((uint64_t)fixed * kMaxLevel + scale / 2ULL) / scale;
            goal = sc < 1 ? 1u : (sc > kMaxLevel ? kMaxLevel : (uint32_t)sc);
        } else {
            return kIOReturnSuccess;
        }
        setCount++;
        if (goal == 0u) {
            printf("BALDUR Backlight: display sleep goal=0 ms=%u (writes=%u errs=%u)\n",
                   ms,
                   __atomic_load_n(&gWriteCount, __ATOMIC_RELAXED),
                   __atomic_load_n(&gWriteErrors, __ATOMIC_RELAXED));
        } else if (setCount <= 12u || (setCount % 100u) == 0u) {
            printf("BALDUR Backlight: set #%u goal=%u ms=%u (writes=%u errs=%u)\n",
                   setCount, goal, ms,
                   __atomic_load_n(&gWriteCount, __ATOMIC_RELAXED),
                   __atomic_load_n(&gWriteErrors, __ATOMIC_RELAXED));
        }
        __atomic_store_n(&gRequest, (1ULL << 63) | ((uint64_t)goal << 16) | ms, __ATOMIC_RELEASE);
        reqTimer->setTimeoutUS(1);
        publishParams(goal);
        return kIOReturnSuccess;
    }
};

BaldurBacklight::MetaClass BaldurBacklight::gMetaClass;
const OSMetaClass *const BaldurBacklight::metaClass = &BaldurBacklight::gMetaClass;
const OSMetaClass *const BaldurBacklight::superClass = &IOService::gMetaClass;
BaldurBacklight::BaldurBacklight(const OSMetaClass *meta) : IOService(meta) {}
BaldurBacklight::~BaldurBacklight() {}
const OSMetaClass *BaldurBacklight::getMetaClass() const {
    return __atomic_load_n(&gImpersonating, __ATOMIC_ACQUIRE) && gAppleClass ? gAppleClass : &gMetaClass;
}
OSMetaClassConstructorInit(BaldurBacklight, IOService, )
OSDefineDefaultStructors(BaldurBacklight, IOService)

extern "C" void baldur_backlight_sleep(bool dark) {
    if (!gTlmmVa || !gBusLock) return;
    IOTimerEventSource *timer = __atomic_load_n(&gReqTimer, __ATOMIC_ACQUIRE);
    if (timer) {
        __atomic_add_fetch(&gPowerReqGen, 1u, __ATOMIC_ACQ_REL);
        __atomic_store_n(&gPowerStateReq, dark ? 1u : 2u, __ATOMIC_RELEASE);
        timer->setTimeoutUS(1);
        return;
    }
    (void)applyHardwareLevel(dark ? 0u : (gInitLevel > 0 ? (uint32_t)gInitLevel : kDefaultLevel),
                             true, dark);
}

extern "C" bool baldur_backlight_power(bool on) {
    baldur_backlight_sleep(!on);
    return gTlmmVa != nullptr;
}

extern "C" void baldur_backlight_diag(int32_t *outStage, uint32_t *outLevel,
                                      uint32_t *outWrites, uint32_t *outErrs) {
    if (outStage) *outStage = __atomic_load_n(&gStage, __ATOMIC_ACQUIRE);
    if (outLevel) *outLevel = __atomic_load_n(&gCurrentLevel, __ATOMIC_ACQUIRE);
    if (outWrites) *outWrites = __atomic_load_n(&gWriteCount, __ATOMIC_RELAXED);
    if (outErrs) *outErrs = __atomic_load_n(&gWriteErrors, __ATOMIC_RELAXED);
}

extern "C" void baldur_backlight_probe(void) {
    static volatile uint32_t gStarted = 0;
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_ACQ_REL)) return;

    unsigned enabled = 1u;
    (void)PE_parse_boot_argn("baldur-backlight", &enabled, sizeof(enabled));
    if (enabled == 0u) return;

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        printf("BALDUR Backlight: preModLoad failed\n");
        __atomic_store_n(&gStage, -1, __ATOMIC_RELEASE);
        return;
    }
    baldur_backlight_static_init();
    if (OSMetaClass::postModLoad(handle) != 0) {
        printf("BALDUR Backlight: postModLoad failed\n");
        __atomic_store_n(&gStage, -1, __ATOMIC_RELEASE);
        return;
    }

    IODeviceMemory *m = IODeviceMemory::withRange(kTlmmBase, kTlmmSize);
    gTlmmMap = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (m) m->release();
    gTlmmVa = gTlmmMap ? reinterpret_cast<volatile uint8_t *>(gTlmmMap->getVirtualAddress()) : nullptr;
    gBusLock = IOLockAlloc();
    if (!gTlmmVa || !gBusLock) {
        printf("BALDUR Backlight: TLMM map or lock alloc failed\n");
        __atomic_store_n(&gStage, -1, __ATOMIC_RELEASE);
        return;
    }
    __atomic_store_n(&gStage, 1, __ATOMIC_RELEASE);
    nanoseconds_to_absolutetime(2500ULL, &gQuarterTicks);  // ~100 kHz
    if (gQuarterTicks == 0) gQuarterTicks = 1;
    nanoseconds_to_absolutetime(2ULL * NSEC_PER_MSEC, &gStretchLimitTicks);

    BaldurBacklight *bl = OSTypeAlloc(BaldurBacklight);
    if (!bl || !bl->init() || !bl->attach(IOService::getPlatform()) || !bl->startBacklight()) {
        printf("BALDUR Backlight: startBacklight failed (stage=%d)\n",
               __atomic_load_n(&gStage, __ATOMIC_ACQUIRE));
        if (bl) {
            bl->detach(IOService::getPlatform());
            bl->release();
        }
        return;
    }
    bl->release();
}
