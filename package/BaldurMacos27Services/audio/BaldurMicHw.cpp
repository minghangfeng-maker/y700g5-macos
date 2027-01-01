// SPDX-License-Identifier: BSD-2-Clause-Patent
// Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur, SM8850P) WCD9395 + SoundWire swr2 +
// LPASS TX/VA Macro Microphone Hardware Driver.
//
// Hardware path verified against upstream/tb323fu-linux/kernel/dts/baldur-audio.dtsi:
//   - WCD9395 reset: TLMM GPIO 161 (active-low -> high to release reset)
//   - Supplies: L15B_E0 (1.8 V, vdd-buck/rxtx/io), B1B_E0 (bob1, vdd-mic-bias), L1G_E0 (1.2 V, vdd-px)
//   - Mic routing: AMIC1 -> MICBIAS1 (1.8 V) -> ADC1 (+21 dB) -> WCD TX DP1 ->
//     swr2 (0x07630000) master port 3 lane 1 -> TX SWR_INPUT4 (SWR_MIC4 = mux 5) ->
//     LPASS TX macro (0x06ae0000) DEC0 (+14 dB, 48 kHz, dec-tuning-reg-values) ->
//     TX_CODEC_DMA_TX_3 -> ADSP AudioReach capture graph.
//
// Based on UniXNU-iceland/package/audio/IcelandMicHw.cpp adapted for TB323FU swr2 port 3 /
// lane 1 / SWR_MIC4 / 1.8 V MICBIAS1 and Sm8850Rpmh.
#include "BaldurMicHw.h"
#include "Sm8850Platform/Sm8850Rpmh.h"
#include "WujiLog.h"

#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <stdint.h>

namespace {
constexpr uint64_t kTxMacroPhys = 0x06ae0000ULL;
constexpr uint64_t kVaMacroPhys = 0x07660000ULL;
constexpr uint64_t kSwr2Phys    = 0x07630000ULL;
constexpr uint64_t kLpiTlmmPhys = 0x07760000ULL;
constexpr uint64_t kTlmmPhys    = 0x0f100000ULL;
constexpr uint32_t kWcdRstGpio  = 161u;

constexpr uint32_t kCtlOe           = 1u << 9;
constexpr uint32_t kCtlEgpioPresent = 1u << 11;
constexpr uint32_t kCtlEgpioEnable  = 1u << 12;

// TX / VA macro registers
constexpr uint32_t kTxmMclkCtl      = 0x000u;
constexpr uint32_t kTxmFsCntCtl     = 0x004u;
constexpr uint32_t kTxmSwrCtl       = 0x008u;
constexpr uint32_t kTxmTopCfg0      = 0x080u;
constexpr uint32_t kTxmFreqMclk     = 0x090u;
constexpr uint32_t kTxmSwrAmic0Ctl  = 0x0d0u;
constexpr uint32_t kTxmSwrAmic1Ctl  = 0x0d4u;
constexpr uint32_t kTxmAdcMux0Cfg0  = 0x100u;
constexpr uint32_t kTxmAdcMux0Cfg1  = 0x104u;
constexpr uint32_t kTxmTx0PathCtl   = 0x400u;
constexpr uint32_t kTxmTx0PathCfg0  = 0x404u;
constexpr uint32_t kTxmTx0VolCtl    = 0x40cu;
constexpr uint32_t kTxmTx0PathSec2  = 0x418u;
constexpr uint32_t kTxmTx0PathSec7  = 0x42cu;

// SoundWire v2 master (swr2) registers
constexpr uint32_t kSwrHwVersion      = 0x0000u;
constexpr uint32_t kSwrCompCfg        = 0x0004u;
constexpr uint32_t kSwrLinkMgrEe      = 0x0018u;
constexpr uint32_t kSwrCmdFifoCfg     = 0x0314u;
constexpr uint32_t kSwrEnumCfg        = 0x0500u;
constexpr uint32_t kSwrFrameCtrl0     = 0x101cu;
constexpr uint32_t kSwrDpBlkCtrl1Num0 = 0x102cu;
constexpr uint32_t kSwrMcpCfg         = 0x1048u;
constexpr uint32_t kSwrMcpStatus      = 0x104cu;
constexpr uint32_t kSwrMcpSlvStatus   = 0x1090u;
constexpr uint32_t kSwrIntStatus      = 0x5000u;
constexpr uint32_t kSwrIntClear       = 0x5008u;
constexpr uint32_t kSwrCmdFifoWrCmd   = 0x5020u;
constexpr uint32_t kSwrCmdFifoRdCmd   = 0x5024u;
constexpr uint32_t kSwrCmdFifoRdFifo  = 0x5040u;
constexpr uint32_t kSwrCmdFifoStatus  = 0x5050u;
constexpr uint32_t kSwrClkCtrl        = 0x5060u;
constexpr uint32_t kSwrLinkStatus     = 0x5064u;
constexpr uint32_t kSwrIntSpecCmdDone = 1u << 10;

// TB323FU defaults from baldur-audio.dtsi:
//   qcom,tx-port-mapping = <3 4 3 4>;
//   qcom,ports-lane-control = /bits/ 8 <0x01 0x02 0x01 0x02>;  (port 3 -> lane 1)
//   "TX SWR_INPUT4", "ADC1_OUTPUT" -> TX_SMIC_MUX0 = 5 (SWR_MIC4)
constexpr uint32_t kDefaultMasterPort = 3u;
constexpr uint32_t kDefaultLane       = 1u;
constexpr uint32_t kDefaultSmicMux    = 5u;
constexpr uint32_t kMicSlavePort      = 1u;
constexpr uint32_t kMicChMask         = 0x1u;
constexpr uint32_t kMicSi             = 1u;
constexpr uint32_t kMicFrameCtrl      = 0x0fu;  // 50 rows x 16 cols
constexpr uint32_t kWcdMfg            = 0x0217u;
constexpr uint32_t kWcdPart           = 0x010eu;
constexpr uint32_t kWcdTxUnique       = 3u;

// Default stock capture gain: ADC1 = 14 (+21.0 dB analog), TX_DEC0 = +14 dB digital
constexpr uint8_t kMicAdcVol = 14u;
constexpr uint8_t kMicDecVol = 14u;

// TB323FU baldur-audio.dtsi lpass_txmacro qcom,dec-tuning-reg-values (offset from 0x800)
constexpr struct { uint16_t off; uint8_t val; } kDecTune[] = {
    { 0x800u, 0x41u }, { 0x810u, 0x4cu }, { 0x814u, 0x1du }, { 0x818u, 0x7cu },
    { 0x81cu, 0x3cu }, { 0x820u, 0x67u }, { 0x824u, 0x16u }, { 0x828u, 0x03u },
    { 0x834u, 0x59u }, { 0x838u, 0x06u },
};

constexpr uint32_t swrDevId1(uint32_t m) { return 0x0530u + 8u * m; }
constexpr uint32_t swrDevId2(uint32_t m) { return 0x0534u + 8u * m; }
constexpr uint32_t swrFrameCtrl(uint32_t b) { return 0x101cu + 0x40u * b; }
constexpr uint32_t swrDpPortCtrl(uint32_t n, uint32_t b) { return 0x1124u + 0x100u * (n - 1u) + 0x40u * b; }
constexpr uint32_t swrDpPortCtrl2(uint32_t n, uint32_t b) { return 0x1128u + 0x100u * (n - 1u) + 0x40u * b; }
constexpr uint32_t swrDpHctrl(uint32_t n, uint32_t b) { return 0x1134u + 0x100u * (n - 1u) + 0x40u * b; }
constexpr uint16_t sdwDp1(uint16_t r) { return static_cast<uint16_t>(0x100u * kMicSlavePort + r); }
constexpr uint16_t sdwScpFrameCtrl(uint32_t b) { return static_cast<uint16_t>(0x60u + 0x10u * b); }
constexpr uint16_t sdwScpHostClkDiv2(uint32_t b) { return static_cast<uint16_t>(0xe0u + 0x10u * b); }

struct RegWin {
    IOMemoryMap *map = nullptr;
    uintptr_t va = 0;
};

bool mapWin(uint64_t pa, uint64_t sz, RegWin &w) {
    if (w.va) return true;
    IODeviceMemory *m = IODeviceMemory::withRange(pa, sz);
    if (!m) return false;
    w.map = m->map(kIOMapAnywhere | kIOMapInhibitCache);
    m->release();
    w.va = w.map ? static_cast<uintptr_t>(w.map->getVirtualAddress()) : 0;
    return w.va != 0;
}

inline uint32_t mmioRd(uintptr_t a) {
    uint32_t v;
    __asm__ volatile("ldr %w0, [%1]" : "=r"(v) : "r"(a) : "memory");
    return v;
}
inline void mmioWr(uintptr_t a, uint32_t v) {
    __asm__ volatile("str %w0, [%1]" :: "r"(v), "r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}
inline uint32_t regRd(const RegWin &w, uint32_t off) { return mmioRd(w.va + off); }
inline void regWr(const RegWin &w, uint32_t off, uint32_t v) { mmioWr(w.va + off, v); }
inline void regUpd(const RegWin &w, uint32_t off, uint32_t mask, uint32_t val) {
    const uint32_t cur = regRd(w, off);
    const uint32_t nxt = (cur & ~mask) | (val & mask);
    if (nxt != cur) regWr(w, off, nxt);
}

uint64_t nowUs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000ULL;
}

struct MicHwState {
    RegWin txm, va, swr, lpi, tlmm161;
    uint32_t masterPort = kDefaultMasterPort;
    uint32_t lane = kDefaultLane;
    uint32_t smicMux = kDefaultSmicMux;
    uint8_t micBias1Reg = 0x10u;  // 1.8 V (baldur-audio.dtsi qcom,micbias1-microvolt = <1800000>)
    uint32_t txDev = 0;
    uint32_t rcmdId = 0;
    uint32_t wcmdId = 0;
    uint32_t curBank = 0;
    uint32_t hpfFound = 2u;
    bool powered = false;
    bool prepared = false;
    bool decStarted = false;
};

MicHwState gMic;

int32_t swrRead(uint16_t reg) {
    gMic.rcmdId = (gMic.rcmdId >= 14u) ? 1u : (gMic.rcmdId + 1u);
    const uint32_t cmd = static_cast<uint32_t>(reg) | (gMic.rcmdId << 16) | (gMic.txDev << 20) | (1u << 24);
    IODelay(100);
    regWr(gMic.swr, kSwrCmdFifoRdCmd, cmd);
    IODelay(250);
    uint32_t st = 0;
    for (int i = 0; i < 20; ++i) {
        st = regRd(gMic.swr, kSwrCmdFifoStatus);
        if ((st >> 16) & 0x1fu) break;
        IODelay(500);
    }
    if (!((st >> 16) & 0x1fu)) return -1;
    const uint32_t data = regRd(gMic.swr, kSwrCmdFifoRdFifo);
    if (((data >> 8) & 0xfu) != (gMic.rcmdId & 0xfu)) return -1;
    return static_cast<int32_t>(data & 0xffu);
}

void swrWrite(uint16_t reg, uint8_t val) {
    gMic.wcmdId = (gMic.wcmdId >= 14u) ? 1u : (gMic.wcmdId + 1u);
    const uint32_t cmd = static_cast<uint32_t>(reg) | (gMic.wcmdId << 16) | (gMic.txDev << 20) |
                         (static_cast<uint32_t>(val) << 24);
    regWr(gMic.swr, kSwrCmdFifoWrCmd, cmd);
    IODelay(100);
}

bool swrWriteCheck(uint16_t reg, uint8_t val, uint8_t checkMask) {
    swrWrite(reg, val);
    const int32_t rd = swrRead(reg);
    return rd >= 0 && ((static_cast<uint32_t>(rd) & checkMask) == (static_cast<uint32_t>(val) & checkMask));
}

bool cdcField(uint16_t reg, uint8_t mask, uint8_t field) {
    const int32_t was = swrRead(reg);
    if (was < 0) return false;
    const unsigned shift = static_cast<unsigned>(__builtin_ctz(mask));
    const uint8_t val = static_cast<uint8_t>((static_cast<uint32_t>(was) & ~mask) |
                                             ((static_cast<uint32_t>(field) << shift) & mask));
    if (val != static_cast<uint8_t>(was)) swrWrite(reg, val);
    const int32_t now = swrRead(reg);
    return now >= 0 && ((static_cast<uint32_t>(now) & mask) == (val & mask));
}

bool swrBankSwitch() {
    const uint32_t next = gMic.curBank ^ 1u;
    const uint32_t v = regRd(gMic.swr, swrFrameCtrl(next));
    regWr(gMic.swr, swrFrameCtrl(next), (v & ~0xffu) | kMicFrameCtrl);
    // Broadcast SCP_FrameCtrl_B(next) to device 15 with command id 15
    regWr(gMic.swr, kSwrCmdFifoWrCmd,
          static_cast<uint32_t>(sdwScpFrameCtrl(next)) | (0xfu << 16) | (15u << 20) | (kMicFrameCtrl << 24));
    for (int i = 0; i < 30 && ((regRd(gMic.swr, kSwrCmdFifoStatus) >> 8) & 0x1fu); ++i) {
        IODelay(500);
    }
    const uint64_t t0 = nowUs();
    uint32_t st = 0, bank = gMic.curBank;
    while (nowUs() - t0 < 100000ULL) {
        st = regRd(gMic.swr, kSwrIntStatus);
        bank = regRd(gMic.swr, kSwrMcpStatus) & 1u;
        if ((st & kSwrIntSpecCmdDone) || bank == next) break;
        IODelay(200);
    }
    IODelay(200);
    st = regRd(gMic.swr, kSwrIntStatus);
    bank = regRd(gMic.swr, kSwrMcpStatus) & 1u;
    if (st & kSwrIntSpecCmdDone) regWr(gMic.swr, kSwrIntClear, kSwrIntSpecCmdDone);
    gMic.curBank = bank;
    return bank == next;
}

bool swrProgramBank(uint32_t b) {
    bool ok = true;
    ok = ok && cdcField(sdwDp1(0x02u), 0x0fu, 0u);
    ok = ok && swrWriteCheck(sdwDp1(0x03u), 0x00u, 0x3fu);
    ok = ok && swrWriteCheck(sdwDp1(b ? 0x32u : 0x22u), kMicSi, 0xffu);
    ok = ok && swrWriteCheck(sdwDp1(b ? 0x34u : 0x24u), 0x00u, 0xffu);
    ok = ok && swrWriteCheck(sdwDp1(b ? 0x38u : 0x28u), static_cast<uint8_t>(gMic.lane), 0x07u);
    regWr(gMic.swr, swrDpPortCtrl(gMic.masterPort, b), kMicSi);
    regWr(gMic.swr, swrDpPortCtrl2(gMic.masterPort, b), gMic.lane);
    regWr(gMic.swr, swrDpHctrl(gMic.masterPort, b), 0xf0u);
    regWr(gMic.swr, kSwrDpBlkCtrl1Num0, 0xffffffffu);
    ok = ok && swrWriteCheck(sdwScpHostClkDiv2(b), 0x01u, 0xffu);
    return ok;
}

bool swrEnablePorts(uint32_t b, bool en) {
    bool ok = swrWriteCheck(sdwDp1(b ? 0x30u : 0x20u), en ? kMicChMask : 0u, 0xffu);
    uint32_t v = regRd(gMic.swr, swrDpPortCtrl(gMic.masterPort, b));
    v = en ? (v | (kMicChMask << 24)) : (v & ~(0xffu << 24));
    regWr(gMic.swr, swrDpPortCtrl(gMic.masterPort, b), v);
    return ok;
}

bool isMicTxDevice(uint32_t m) {
    const uint32_t id1 = regRd(gMic.swr, swrDevId1(m));
    const uint32_t id2 = regRd(gMic.swr, swrDevId2(m));
    const uint64_t addr =
        static_cast<uint64_t>((id2 >> 8) & 0xffu) |
        (static_cast<uint64_t>(id2 & 0xffu) << 8) |
        (static_cast<uint64_t>((id1 >> 24) & 0xffu) << 16) |
        (static_cast<uint64_t>((id1 >> 16) & 0xffu) << 24) |
        (static_cast<uint64_t>((id1 >> 8) & 0xffu) << 32) |
        (static_cast<uint64_t>(id1 & 0xffu) << 40);
    const uint32_t uniq = static_cast<uint32_t>((addr >> 40) & 0xfu);
    const uint32_t mfg  = static_cast<uint32_t>((addr >> 24) & 0xffffu);
    const uint32_t part = static_cast<uint32_t>((addr >> 8) & 0xffffu);
    return mfg == kWcdMfg && part == kWcdPart && uniq == kWcdTxUnique;
}

// The hot path (prepared) must prove the enumerated codec is still the live SoundWire slave.
// Link/MCLK can stay up while the codec alone drops off the bus or stops answering commands.
bool micSlaveOnline() {
    if (gMic.txDev < 1u || gMic.txDev > 11u) return false;
    const uint32_t slv = regRd(gMic.swr, kSwrMcpSlvStatus);
    if (((slv >> (2u * gMic.txDev)) & 3u) == 0u) return false;
    return isMicTxDevice(gMic.txDev) && swrRead(0x3401u) >= 0 && swrRead(0x3402u) >= 0;
}

int enableBob1Rail() {
    // baldur-regulators.dtsi: vreg_bob1 (pmh0101_bob1, B1B_E0): 3.008-4.0 V, RPMH_REGULATOR_MODE_HPM (7).
    // VRM max-aggregates voltage across DRVs, so voting 3008 mV never lowers a higher bootloader vote
    // while guaranteeing >= 3.008 V even if no other DRV voted a voltage for B1B_E0.
    return wuji_rpmh_vrm_on("B1B_E0", 3008u, 7u);
}

bool powerOnWcd9395() {
    if (!mapWin(kTlmmPhys + static_cast<uint64_t>(kWcdRstGpio) * 0x1000ULL, 0x1000ULL, gMic.tlmm161)) {
        return false;
    }
    const uint32_t io0 = regRd(gMic.tlmm161, 4u);
    const bool alreadyHigh = (io0 & 1u) != 0u;
    const uint32_t ctl0 = regRd(gMic.tlmm161, 0u);
    // baldur-audio.dtsi wcd_default: pins="gpio161", function="gpio", drive-strength=<16> (7<<6), bias-disable.
    uint32_t ctl = (ctl0 & ~0x3ffu) | (7u << 6);
    if (ctl & kCtlEgpioPresent) ctl |= kCtlEgpioEnable;

    // Preload LOW before enabling output, including when a pull-up held reset high.
    regWr(gMic.tlmm161, 4u, 0u);
    regWr(gMic.tlmm161, 0u, ctl | kCtlOe);

    // Always vote WCD9395 RPMh rails (even if gpio161 already read high from boot loader/pull-up)
    // so APPS RSC DRV 2 holds active votes for vdd-buck/rxtx/io (L15B), vdd-mic-bias (B1B), vdd-px (L1G).
    int err = wuji_rpmh_vrm_on("L15B_E0", 1800u, 5u);
    if (err == 0) err = enableBob1Rail();
    if (err == 0) err = wuji_rpmh_vrm_on("L1G_E0", 1200u, 5u);
    if (err != 0) {
        WUJI_LOG("baldur-mic: WCD9395 RPMh rail enable failed err=%d\n", err);
        return false;
    }

    // Verify reset was actually asserted while supplies settled.
    IOSleep(1);
    if (!(regRd(gMic.tlmm161, 0u) & kCtlOe) || (regRd(gMic.tlmm161, 4u) & 1u)) {
        WUJI_LOG("baldur-mic: gpio161 failed to assert reset\n");
        return false;
    }
    regWr(gMic.tlmm161, 4u, 2u);
    IOSleep(1);
    const uint32_t ctl1 = regRd(gMic.tlmm161, 0u);
    const uint32_t io1 = regRd(gMic.tlmm161, 4u);
    const bool oe = (ctl1 & kCtlOe) != 0u;
    const bool released = (io1 & 1u) != 0u;
    WUJI_LOG("baldur-mic: WCD9395 powered + reset released (gpio161 pre=%s ctl=0x%x io=0x%x oe=%d high=%d)\n",
             alreadyHigh ? "high" : "low", ctl1, io1, oe ? 1 : 0, released ? 1 : 0);
    return oe && released;
}

bool bringUpWcd9395Codec() {
    struct Step { uint16_t reg; uint8_t mask; uint8_t field; uint8_t delayMs; };
    const Step kUp[] = {
        { 0x3001u, 0x80u, 1u, 0u },
        { 0x3001u, 0x40u, 1u, 10u },
        { 0x3001u, 0x40u, 0u, 0u },
        { 0x3029u, 0xffu, 0xa5u, 0u },
        { 0x3140u, 0x3fu, 0x15u, 0u },
        { 0x3141u, 0x3fu, 0x15u, 0u },
        { 0x345bu, 0x02u, 1u, 0u },
        { 0x31e1u, 0xf0u, 1u, 0u },
        { 0x31e1u, 0x0fu, 4u, 0u },
        { 0x31dfu, 0x1fu, 8u, 0u },
        { 0x306bu, 0xe0u, 7u, 0u },
        { 0x306eu, 0xe0u, 7u, 0u },
        { 0x3071u, 0xe0u, 7u, 0u },
        { 0x3074u, 0xe0u, 7u, 0u },
        { 0x308fu, 0x01u, 0u, 0u },
        { 0x30e2u, 0x80u, 0u, 0u },
        { 0x30e2u, 0x40u, 0u, 0u },
        { 0x30ceu, 0x10u, 1u, 0u },
        { 0x30ceu, 0x02u, 1u, 0u },
        { 0x3581u, 0xffu, 0x05u, 0u },
        // MICBIAS1..4 = 1.8 V (0x10; overridable via baldur-mic-bias)
        { 0x3022u, 0x3fu, gMic.micBias1Reg, 0u },
        { 0x3023u, 0x3fu, 0x10u, 0u },
        { 0x3025u, 0x3fu, 0x10u, 0u },
        { 0x3026u, 0x3fu, 0x10u, 0u },
        // MICBIAS1 enable
        { 0x3409u, 0x80u, 1u, 0u },
        { 0x3409u, 0x40u, 1u, 0u },
        { 0x3409u, 0x20u, 1u, 0u },
        { 0x3409u, 0x10u, 1u, 0u },
        { 0x3408u, 0x10u, 1u, 0u },
        { 0x3417u, 0x01u, 1u, 0u },
        { 0x306cu, 0x07u, 1u, 0u },
        { 0x306fu, 0x07u, 1u, 0u },
        { 0x3072u, 0x07u, 1u, 0u },
        { 0x3075u, 0x07u, 1u, 0u },
        { 0x3022u, 0xc0u, 1u, 1u },
        // ADC1 MUX = CH1_AMIC1 -> ADC1 PRE_PMU -> ADC1 REQ NORMAL
        { 0x3127u, 0x07u, 1u, 0u },
        { 0x3408u, 0x08u, 1u, 0u },
        { 0x3408u, 0x10u, 1u, 0u },
        { 0x3457u, 0x02u, 1u, 0u },
        { 0x3457u, 0x01u, 0u, 0u },
        { 0x300fu, 0x40u, 1u, 0u },
        { 0x3410u, 0x0fu, 3u, 0u },
        { 0x3409u, 0x10u, 1u, 0u },
        { 0x300fu, 0x40u, 0u, 0u },
    };
    const int32_t id1 = swrRead(0x3402u);
    for (unsigned i = 0; i < sizeof(kUp) / sizeof(kUp[0]); ++i) {
        if (kUp[i].reg == 0x3029u) {
            if (id1 > 0) (void)cdcField(kUp[i].reg, kUp[i].mask, kUp[i].field);
            continue;
        }
        if (!cdcField(kUp[i].reg, kUp[i].mask, kUp[i].field)) {
            WUJI_LOG("baldur-mic: WCD9395 step %u reg 0x%x failed\n", i, kUp[i].reg);
            return false;
        }
        if (kUp[i].delayMs) IOSleep(kUp[i].delayMs);
    }
    return true;
}
}  // namespace

extern "C" int baldur_mic_hw_power_and_map(void) {
    if (gMic.powered) return 0;

    unsigned v = 0;
    if (PE_parse_boot_argn("baldur-mic-port", &v, sizeof(v)) && v >= 1u && v <= 4u) {
        gMic.masterPort = v;
    }
    if (PE_parse_boot_argn("baldur-mic-lane", &v, sizeof(v)) && v <= 3u) {
        gMic.lane = v;
    }
    if (PE_parse_boot_argn("baldur-mic-smic", &v, sizeof(v)) && v >= 1u && v <= 8u) {
        gMic.smicMux = v;
    }
    if (PE_parse_boot_argn("baldur-mic-bias", &v, sizeof(v)) && v <= 0x3fu) {
        gMic.micBias1Reg = static_cast<uint8_t>(v);
    }

    if (!powerOnWcd9395()) return -1;
    if (!mapWin(kTxMacroPhys, 0x4000ULL, gMic.txm) ||
        !mapWin(kVaMacroPhys, 0x4000ULL, gMic.va) ||
        !mapWin(kSwr2Phys, 0x10000ULL, gMic.swr) ||
        !mapWin(kLpiTlmmPhys, 0x10000ULL, gMic.lpi)) {
        WUJI_LOG("baldur-mic: MMIO map failed\n");
        return -2;
    }
    gMic.powered = true;
    return 0;
}

extern "C" int baldur_mic_hw_bringup(void) {
    if (!gMic.powered && baldur_mic_hw_power_and_map() != 0) return -1;
    if (gMic.prepared) {
        // Verify swr2 link, TX macro MCLK and the enumerated TX slave survived PRM clock release.
        const bool linkOk = (regRd(gMic.swr, kSwrLinkStatus) & 1u) != 0u;
        const bool mclkOk = (regRd(gMic.txm, kTxmMclkCtl) & 1u) != 0u;
        const bool slaveOk = linkOk && mclkOk && micSlaveOnline();
        if (linkOk && mclkOk && slaveOk) {
            return 0;
        }
        WUJI_LOG("baldur-mic: warm state lost across idle (link=%d mclk=%d slave=%d); re-running bringup\n",
                 linkOk ? 1 : 0, mclkOk ? 1 : 0, slaveOk ? 1 : 0);
        gMic.prepared = false;
        gMic.decStarted = false;
    }

    // 1. VA macro fsgen + SoundWire mic clock divider init
    regUpd(gMic.va, kTxmMclkCtl, 0x1u, 0x1u);
    const uint32_t vaFs = regRd(gMic.va, kTxmFsCntCtl);
    regWr(gMic.va, kTxmFsCntCtl, (vaFs & ~3u) | 3u);
    regUpd(gMic.va, kTxmFsCntCtl, 0x3u, 0x1u);
    regUpd(gMic.va, kTxmTopCfg0, 0x2u, 0x2u);
    regUpd(gMic.va, kTxmSwrCtl, 0x1u, 0x1u);

    // 2. TX macro clocks & SoundWire clock gate
    regUpd(gMic.txm, kTxmSwrCtl, 0x2u, 0x2u);
    regUpd(gMic.txm, kTxmSwrCtl, 0x1u, 0x1u);
    regUpd(gMic.txm, kTxmSwrCtl, 0x2u, 0x0u);
    regWr(gMic.txm, kTxmFreqMclk, regRd(gMic.txm, kTxmFreqMclk) | 1u);
    regUpd(gMic.txm, kTxmMclkCtl, 0x1u, 0x1u);
    regUpd(gMic.txm, kTxmFsCntCtl, 0x1u, 0x1u);
    regUpd(gMic.txm, kTxmSwrCtl, 0x1u, 0x1u);

    const uint32_t swrVer = regRd(gMic.swr, kSwrHwVersion);
    if ((swrVer >> 24) != 2u) {
        WUJI_LOG("baldur-mic: swr2 unexpected hw_ver=0x%x\n", swrVer);
        return -3;
    }

    // 3. Configure LPI TLMM pins 0,1,2,14 -> swr_tx_clk/data + bring up swr2 if idle
    const uint32_t compCfg = regRd(gMic.swr, kSwrCompCfg);
    const uint32_t linkSt = regRd(gMic.swr, kSwrLinkStatus);
    const uint32_t clkCtl = regRd(gMic.swr, kSwrClkCtrl);
    const bool running = ((compCfg & 1u) || (linkSt & 1u) || (clkCtl & 1u));
    if (!running) {
        static const uint32_t kPins[4] = { 0u, 1u, 2u, 14u };
        static const uint32_t kPull[4] = { 0u, 2u, 2u, 2u };
        for (unsigned i = 0; i < 4u; ++i) {
            const uint32_t off = 0x1000u * kPins[i];
            const uint32_t cur = regRd(gMic.lpi, off);
            const uint32_t fn = (cur >> 2) & 0xfu;
            if (fn == 0u || fn == 1u) {
                const uint32_t v = (cur & ~(0x3ffu | (3u << 11))) | kPull[i] | (1u << 2) | (1u << 11);
                regWr(gMic.lpi, off, v);
            }
        }
        regWr(gMic.swr, kSwrFrameCtrl0, kMicFrameCtrl);
        regWr(gMic.swr, kSwrEnumCfg, 1u);
        regUpd(gMic.swr, kSwrMcpCfg, 0x1fu << 17, 0x1fu << 17);
        regWr(gMic.swr, kSwrLinkMgrEe, 1u);
        regWr(gMic.swr, kSwrClkCtrl, 1u);
        regWr(gMic.swr, kSwrCmdFifoCfg, 7u | (1u << 31));
        regWr(gMic.swr, kSwrCompCfg, 1u);
        regWr(gMic.swr, kSwrCompCfg, 2u);
        regWr(gMic.swr, kSwrIntClear, 0xffffffffu);
        regWr(gMic.swr, kSwrCompCfg, 3u);
        for (unsigned i = 0; i <= 100u && !(regRd(gMic.swr, kSwrLinkStatus) & 1u); ++i) {
            IODelay(500);
        }
    }

    // 4. Enumerate WCD9395 TX SoundWire slave (mfg 0x0217, part 0x010e, unique 3)
    const uint64_t t0 = nowUs();
    gMic.txDev = 0;
    while (nowUs() - t0 < 500000ULL) {
        const uint32_t slv = regRd(gMic.swr, kSwrMcpSlvStatus);
        for (uint32_t m = 1u; m <= 11u; ++m) {
            if (((slv >> (2u * m)) & 3u) == 0u) continue;
            if (isMicTxDevice(m)) {
                gMic.txDev = m;
                break;
            }
        }
        if (gMic.txDev) break;
        IOSleep(5);
    }
    if (!gMic.txDev) {
        WUJI_LOG("baldur-mic: WCD9395 TX not enumerated on swr2 (slv=0x%x link=0x%x)\n",
                 regRd(gMic.swr, kSwrMcpSlvStatus), regRd(gMic.swr, kSwrLinkStatus));
        return -4;
    }
    const int32_t chipId0 = swrRead(0x3401u);
    const int32_t chipId1 = swrRead(0x3402u);
    WUJI_LOG("baldur-mic: WCD9395 TX found dev=%u chipId=(0x%x,0x%x) swr2=0x%x port=%u lane=%u smic=%u\n",
             gMic.txDev, chipId0, chipId1, swrVer, gMic.masterPort, gMic.lane, gMic.smicMux);
    if (chipId0 < 0 || chipId1 < 0) return -5;

    // 5. Bring up WCD9395 analog MICBIAS1 + ADC1 path
    if (!bringUpWcd9395Codec()) return -6;

    // 6. VA & TX macro component defaults + TB323FU dec-tuning + ADC1/DEC0 config
    for (uint32_t i = 0; i < 3u; ++i) {
        regUpd(gMic.va, 0xd0u + 4u * i, 0xeeu, 0xccu);
    }
    regUpd(gMic.txm, kTxmTx0PathSec7, 0x3fu, 0x0au);
    regWr(gMic.txm, kTxmSwrAmic0Ctl, 0u);
    regWr(gMic.txm, kTxmSwrAmic1Ctl, 0u);

    if (!cdcField(0x300eu, 0x1fu, kMicAdcVol)) return -7;
    regUpd(gMic.txm, kTxmAdcMux0Cfg1, 0x03u, 1u);           // TX DEC0 MUX = SWR_MIC
    regUpd(gMic.txm, kTxmTx0PathCfg0, 0x80u, 0u);           // ADC_DMIC_SEL = 0 (AMIC)
    regUpd(gMic.txm, kTxmAdcMux0Cfg0, 0x0fu, gMic.smicMux); // TX SMIC MUX0 = SWR_MIC4 (5)
    for (unsigned i = 0; i < sizeof(kDecTune) / sizeof(kDecTune[0]); ++i) {
        regUpd(gMic.txm, kDecTune[i].off, 0xffu, kDecTune[i].val);
    }
    regUpd(gMic.txm, kTxmTx0VolCtl,   0xffu, kMicDecVol);   // +14 dB digital gain
    regUpd(gMic.txm, kTxmTx0PathCtl,  0x0fu, 4u);           // 48 kHz PCM

    // 7. SoundWire prepare + enable stream (2 bank switches)
    gMic.curBank = regRd(gMic.swr, kSwrMcpStatus) & 1u;
    if (!swrProgramBank(gMic.curBank ^ 1u) || !swrBankSwitch()) {
        WUJI_LOG("baldur-mic: SoundWire prepare bank switch failed\n");
        return -8;
    }
    if (!swrProgramBank(gMic.curBank ^ 1u) || !swrEnablePorts(gMic.curBank ^ 1u, true) || !swrBankSwitch()) {
        WUJI_LOG("baldur-mic: SoundWire enable bank switch failed\n");
        return -9;
    }

    gMic.prepared = true;
    WUJI_LOG("baldur-mic: WCD9395 + swr2 READY (dev=%u bank=%u port=%u lane=%u smic=%u)\n",
             gMic.txDev, gMic.curBank, gMic.masterPort, gMic.lane, gMic.smicMux);
    return 0;
}

extern "C" int baldur_mic_hw_start_dec(void) {
    if (!gMic.prepared) return -1;
    if (!micSlaveOnline()) {
        WUJI_LOG("baldur-mic: WCD9395 TX offline before DEC start; forcing bringup on next start\n");
        gMic.prepared = false;
        gMic.decStarted = false;
        return -1;
    }
    if (gMic.decStarted && (regRd(gMic.txm, kTxmTx0PathCtl) & 0x20u) != 0u) {
        baldur_mic_hw_set_mute(0);
        return 0;
    }
    const uint32_t id0 = regRd(gMic.va, 0xc0u);
    const uint32_t id2 = regRd(gMic.va, 0xc8u);
    const uint32_t maj = id0 & 0xffu;
    const uint32_t min = (id2 >> 4) & 0xfu;

    // Preserve kDecTune (0x800 = 0x41 from baldur-audio.dtsi qcom,dec-tuning-reg-values); do not zero 0x800.
    regUpd(gMic.txm, kTxmTx0PathCfg0, 0x06u, 0u);     // ADC_MODE = 0
    regUpd(gMic.txm, kTxmTx0PathCtl,  0x10u, 0x10u);  // PGA_MUTE = 1
    regUpd(gMic.txm, kTxmTx0PathCtl,  0x20u, 0x20u);  // CLK_EN = 1
    gMic.hpfFound = (regRd(gMic.txm, kTxmTx0PathCfg0) >> 5) & 3u;
    if (gMic.hpfFound != 2u) {
        regUpd(gMic.txm, kTxmTx0PathCfg0, 0x60u, 2u << 5);  // 150 Hz HPF during startup
        // Hold TX_HPF_F_CHANGE (bit 1) high >= 1 ms so the 48 kHz decimator latches the new corner.
        regUpd(gMic.txm, kTxmTx0PathSec2, 0x03u, 0x02u);
        IODelay(1000);
        regUpd(gMic.txm, kTxmTx0PathSec2, 0x03u, 0x01u);
        IOSleep(6);
    }
    regWr(gMic.txm, kTxmTx0VolCtl, regRd(gMic.txm, kTxmTx0VolCtl));
    (void)cdcField(0x3405u, gMic.curBank ? 0xf0u : 0x0fu, 0u);  // SWR_TX_CLK_RATE 9.6 MHz
    (void)cdcField(0x3405u, gMic.curBank ? 0x0fu : 0xf0u, 0u);
    regUpd(gMic.txm, kTxmTx0PathCtl, 0x10u, 0u);  // PGA_MUTE = 0
    gMic.decStarted = true;
    WUJI_LOG("baldur-mic: TX DEC0 live (codec v%u.%u.%u hpf=%u)\n", maj, min, id2 & 0xfu, gMic.hpfFound);
    return 0;
}

extern "C" void baldur_mic_hw_hpf_settle(void) {
    if (!gMic.decStarted || gMic.hpfFound == 2u) return;
    regUpd(gMic.txm, kTxmTx0PathCfg0, 0x60u, gMic.hpfFound << 5);
    regUpd(gMic.txm, kTxmTx0PathSec2, 0x03u, 0x02u);
    IODelay(1000);
    regUpd(gMic.txm, kTxmTx0PathSec2, 0x03u, 0x01u);
    gMic.hpfFound = 2u;
}

extern "C" void baldur_mic_hw_set_mute(int muted) {
    if (!gMic.decStarted) return;
    regUpd(gMic.txm, kTxmTx0PathCtl, 0x10u, muted ? 0x10u : 0u);
}
