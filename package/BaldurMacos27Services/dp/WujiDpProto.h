// SPDX-License-Identifier: BSD-2-Clause-Patent
// DisplayPort over USB-C on the wuji tablet: registers, PLL and level tables, AUX, DPCD and EDID, link and timing sums. No kernel in here, so
// the host test (work/t126/host/dp.cpp) runs the same code as WujiDp.cpp.
//
// Ported from OPPO-Pad-Mini-macOS-Release board/opd2515/package/Opd2515DpProto.h (BSD-2-Clause-Patent). Changed here:
//   - the WAS4783 side switch and its fast charging are gone: this tablet's AUX is switched by a pin (WujiDp.cpp);
//   - of audio only the registers and the packets' headers are left;
//   - the low-rate swing table is this tablet's (device tree qcom,hbr-rbr-voltage-swing and -pre-emphasis): entry 8 is 0x36/0x20, not 0x38/0x22.
#ifndef WUJI_DP_PROTO_H
#define WUJI_DP_PROTO_H

#include <stddef.h>
#include <stdint.h>

namespace wuji_dp_proto {

// ---------------------------------------------------------------------------
// 1. Physical addresses and register offsets (SM8850: the device tree has the same windows)
// ---------------------------------------------------------------------------
constexpr uint64_t kGccPhys            = 0x00100000ULL;
constexpr uint64_t kGccDispAhbCbcr     = 0x00127004ULL; // gcc_disp_ahb_clk
constexpr uint64_t kGccDispHfAxiCbcr   = 0x0012701cULL; // gcc_disp_hf_axi_clk
constexpr uint64_t kGccUsb3AuxCbcr     = 0x00139068ULL; // gcc_usb3_prim_phy_aux_clk
constexpr uint64_t kGccUsb3ComAuxCbcr  = 0x0013906cULL; // gcc_usb3_prim_phy_com_aux_clk
constexpr uint64_t kGccUsb3PipeCbcr    = 0x00139070ULL; // gcc_usb3_prim_phy_pipe_clk
constexpr uint64_t kGccUsb3AuxRcg      = 0x00139078ULL;
constexpr uint64_t kGccUsb3PhyBcr      = 0x00150000ULL;
constexpr uint64_t kGccUsb3GlobBcr     = 0x00150008ULL;
constexpr uint64_t kGccUsb3PhyGdsc     = 0x00150018ULL; // bit 31 = PWR_ON
constexpr uint64_t kTcsrUsb3Clkref     = 0x01fd504cULL; // tcsr_usb3_clkref_en

// DISPCC (`clock-controller@9ba2000`, `qcom,alor-dispcc`)
constexpr uint64_t kDispccPhys         = 0x09ba2000ULL;
constexpr uint32_t kDispccSize         = 0x00010000u;
constexpr uint32_t kCcMdpCbcr          = 0x8010u;
constexpr uint32_t kCcDptx0LinkCbcr    = 0x805cu;
constexpr uint32_t kCcDptx0LinkIntfCbcr= 0x8064u;
constexpr uint32_t kCcDptx0Pixel0Cbcr  = 0x806cu;
constexpr uint32_t kCcDptx0AuxCbcr     = 0x8074u;
constexpr uint32_t kCcAhbCbcr          = 0x80c4u;
constexpr uint32_t kCcDptx0LinkRcg     = 0x81fcu; // CMD=+0x00, CFG=+0x04
constexpr uint32_t kCcDptx0LinkDiv     = 0x8214u;
constexpr uint32_t kCcDptx0Pixel0Rcg   = 0x8218u; // CMD=+0x00, CFG=+0x04, M=+0x08, N=+0x0c, D=+0x10
constexpr uint32_t kCcDptx0AuxRcg      = 0x8248u; // CMD=+0x00, CFG=+0x04
constexpr uint32_t kCcMdssGdsc         = 0x9000u; // PA 0x09bab000, bit 31 = PWR_ON

constexpr uint32_t kCbcrEnableBit      = 1u << 0;
constexpr uint32_t kCbcrClkOffBit      = 1u << 31;
constexpr uint32_t kGdscPwrOnBit       = 1u << 31;
constexpr uint32_t kRcgCmdUpdate       = 1u << 0;
constexpr uint32_t kRcgCmdRootEnable   = 1u << 1;
constexpr uint32_t kRcgCmdRootOff      = 1u << 31;

// QMP Combo PHY v8 (`0x088e8000`, size `0x4000` covers COM + USB3 + DP PLL/TX0/TX1/PHY)
constexpr uint64_t kQmpBasePhys        = 0x088e8000ULL;
constexpr uint32_t kQmpFullSize        = 0x00004000u;
constexpr uint32_t kQmpOffCom          = 0x0000u; // usb3_dp_com @ 0x088e8000
constexpr uint32_t kQmpOffDpPll        = 0x3000u; // dp_pll      @ 0x088eb000 (SERDES COM)
constexpr uint32_t kQmpOffDpTx0        = 0x3400u; // dp_ln_tx0   @ 0x088eb400
constexpr uint32_t kQmpOffDpTx1        = 0x3800u; // dp_ln_tx1   @ 0x088eb800
constexpr uint32_t kQmpOffDpPhy        = 0x3c00u; // dp_phy      @ 0x088ebc00

// usb3_dp_com offsets (from kQmpOffCom)
constexpr uint32_t kComPhyModeCtrl     = 0x00u; // 0x1=USB3, 0x2=DP, 0x3=USB3|DP
constexpr uint32_t kComSwReset         = 0x04u;
constexpr uint32_t kComPwrDownCtrl     = 0x08u; // 0x1 = power on
constexpr uint32_t kComSwiCtrl         = 0x0cu;
constexpr uint32_t kComTypecCtrl       = 0x10u; // 0x2 = Normal(CC1), 0x3 = Reverse(CC2)
constexpr uint32_t kComResetOvrdCtrl   = 0x1cu; // bit0=DP_OVRD, bit1=DP_RST, bit2=USB3_OVRD, bit3=USB3_RST

// DP_PHY offsets (from kQmpOffDpPhy = 0x3c00)
constexpr uint32_t kPhyCfg             = 0x10u;
constexpr uint32_t kPhyCfg1            = 0x14u;
constexpr uint32_t kPhyPdCtl           = 0x18u; // 0x67 AUX, 0x75 2L-N, 0x6d 2L-R, 0x7d 4L, 0x02 off
constexpr uint32_t kPhyMode            = 0x1cu; // 0x5c Normal, 0x4c Reverse
constexpr uint32_t kPhyAuxCfg0         = 0x20u; // ..0x44 (10 regs)
constexpr uint32_t kPhyAuxIntMask      = 0x54u; // v4/v8 (phy-version 0x800): mask=0x54, clear=0x58
constexpr uint32_t kPhyAuxIntClear     = 0x58u;
constexpr uint32_t kPhyVcoDiv          = 0x70u; // 0=div6(HBR3), 1=div2(RBR/HBR), 2=div4(HBR2)
constexpr uint32_t kPhyTx01LaneCtl     = 0x78u;
constexpr uint32_t kPhyTx23LaneCtl     = 0x9cu;
constexpr uint32_t kPhySpare0          = 0xc8u;
constexpr uint32_t kPhyAuxIntStatus    = 0xe0u; // v6/v8 AUX interrupt status
constexpr uint32_t kPhyStatus          = 0xe4u; // bit0=C_READY, bit1=PHY_READY

// DP SERDES COM offsets (from kQmpOffDpPll = 0x3000)
constexpr uint32_t kSerdesBiasEn       = 0xdcu; // 0x17 (0x1f w/ SSC)
constexpr uint32_t kSerdesResetsmCtrl  = 0x118u;
constexpr uint32_t kSerdesCmnStatus    = 0x2c8u; // bit0=CMN_READY, bit1=PLL_LOCKED
constexpr uint32_t kSerdesCReadyStatus = 0x2f0u; // bit0=C_READY

// DP Controller (`0x09ad2000`, size `0x4000` covers ahb/aux/link/p0/p1)
constexpr uint64_t kDpCtrlPhys         = 0x09ad2000ULL;
constexpr uint32_t kDpCtrlSize         = 0x00004000u;
constexpr uint32_t kDpOffAhb           = 0x0000u; // 0x09ad2000
constexpr uint32_t kDpOffAux           = 0x0200u; // 0x09ad2200
constexpr uint32_t kDpOffLink          = 0x1000u; // 0x09ad3000
constexpr uint32_t kDpOffP0            = 0x2000u; // 0x09ad4000
constexpr uint32_t kDpOffP1            = 0x3000u; // 0x09ad5000

// DP AHB register offsets (from kDpOffAhb)
constexpr uint32_t kDpHwVersion        = 0x0000u; // live: 0x20000000
constexpr uint32_t kDpSwReset          = 0x0010u; // bit0=DP_SW_RESET
constexpr uint32_t kDpPhyCtrl          = 0x0014u; // 0x5 = SW_RESET | PHY_RESET
constexpr uint32_t kDpClkCtrl          = 0x0018u;
constexpr uint32_t kDpClkActive        = 0x001cu;
constexpr uint32_t kDpIntrStatus       = 0x0020u;
constexpr uint32_t kDpIntrStatus2      = 0x0024u; // bit0=READY_FOR_VIDEO, bit3=IDLE_PATTERNS_SENT; ack=(b<<1), en=(b<<2)
constexpr uint32_t kDpIntr2ReadyVideo  = 1u << 0;
constexpr uint32_t kDpIntr2IdleSent    = 1u << 3;
constexpr uint32_t kDpIntr2EnablesMask = 0x249u << 2;

// DP Link register offsets (from kDpOffLink = 0x1000)
constexpr uint32_t kLinkMainlinkCtrl   = 0x000u; // bit0=EN, bit1=RESET, bit23:24=FLUSH_MODE(3), bit25=FB_BOUNDARY_SEL
constexpr uint32_t kLinkStateCtrl      = 0x004u; // 0x1=TPS1, 0x2=TPS2, 0x4=TPS3, 0x8=TPS4, 0x80=SEND_VIDEO, 0x100=PUSH_IDLE
constexpr uint32_t kLinkConfigCtrl     = 0x008u;
constexpr uint32_t kLinkMvid           = 0x010u;
constexpr uint32_t kLinkNvid           = 0x018u;
constexpr uint32_t kLinkTotalHorVer    = 0x01cu;
constexpr uint32_t kLinkStartHorVer    = 0x020u;
constexpr uint32_t kLinkSyncWidthPol   = 0x024u;
constexpr uint32_t kLinkActiveHorVer   = 0x028u;
constexpr uint32_t kLinkMisc0          = 0x02cu;
constexpr uint32_t kLinkValidBoundary  = 0x030u;
constexpr uint32_t kLinkValidBoundary2 = 0x034u;
constexpr uint32_t kLinkLaneMap        = 0x038u; // 0xe4 = <0 1 2 3>
constexpr uint32_t kLinkMainlinkReady  = 0x040u; // bit0=READY_FOR_VIDEO, bit3=TPS1, bit4=TPS2, bit5=TPS3, bit6=TPS4
constexpr uint32_t kLinkMainlinkLevels = 0x044u; // 0xa08 (safe_to_exit=8)
constexpr uint32_t kLinkTu             = 0x04cu;
constexpr uint32_t kLinkDsc            = 0x180u; // bit0=EN, bit3=bytes of a slice's line % 3, bit5=slices - 1, bit10=10, bit16=bytes of a slice's line
constexpr uint32_t kLinkPps            = 0x184u; // the parameter set's packet: its header (2), parity from +0x08 (6), data from +0x24 (22)
constexpr uint32_t kLinkSdpFlush       = 0x2f8u; // bit0=send the packet, bit2=another one's
constexpr uint32_t kLinkAudioCfg       = 0x200u; // bit0=DP_AUDIO_ENGINE_EN
constexpr uint32_t kLinkAudioStatus    = 0x204u;
constexpr uint32_t kLinkAudioAcr       = 0x210u; // 0x80004100 | (sel << 4)
constexpr uint32_t kLinkAudioSdp       = 0x228u; // SDP_CFG
constexpr uint32_t kLinkAudioSdp2      = 0x22cu; // SDP_CFG2
constexpr uint32_t kLinkAudioTs0       = 0x230u; // AUDIO_TIMESTAMP_0 (+4 = _1)
constexpr uint32_t kLinkAudioSt0       = 0x240u; // AUDIO_STREAM_0 (+4 = _1)
constexpr uint32_t kLinkAudioCm0       = 0x278u; // AUDIO_COPYMANAGEMENT_0 (+4 = _1)
constexpr uint32_t kLinkAudioIsrc0     = 0x290u; // AUDIO_ISRC_0 (+4 = _1)
constexpr uint32_t kLinkAudioIf0       = 0x2a8u; // AUDIO_INFOFRAME_0 (+4 = _1)
constexpr uint32_t kMdssAudioSelect    = 0x1408u; // of the display controller, not of DP: 1 = the DP controller's audio

// The headers of the audio packets with their parity bytes: 2 channels, nothing in the ISRC
constexpr uint32_t kDpAudioHdrSt0    = 0xce020000u; // HB 00 02 00 01 (2ch audio stream) + parity
constexpr uint32_t kDpAudioHdrSt1    = 0x67010000u;
constexpr uint32_t kDpAudioHdrTs0    = 0x67010000u; // HB 00 01 17 44 (audio timestamp) + parity
constexpr uint32_t kDpAudioHdrTs1    = 0x33443517u;
constexpr uint32_t kDpAudioHdrIf0    = 0x84840000u; // HB 00 84 1b 44 (audio infoframe) + parity
constexpr uint32_t kDpAudioHdrIf1    = 0x3344d71bu;
constexpr uint32_t kDpAudioHdrCm0    = 0xd8050000u; // HB 00 05 0f 00 (copy management) + parity
constexpr uint32_t kDpAudioHdrCm1    = 0x00004b0fu;
constexpr uint32_t kDpAudioHdrIsrc0  = 0x71060000u; // HB 00 06 0f 00 (ISRC_1, HB3=0) + parity
constexpr uint32_t kDpAudioHdrIsrc1  = 0x00004b0fu;
constexpr uint32_t dpAudioAcr(int rate) { return 0x80004100u | static_cast<uint32_t>(rate) << 4; } // rate: 0 (1.62 Gbit/s) to 3 (8.1)
constexpr uint32_t dpAudioSafeToExit(uint8_t lanes) { return lanes >= 4 ? 5 : lanes == 2 ? 8 : 14; }

// DP P0 (stream 0 / TPG) register offsets (from kDpOffP0 = 0x2000)
constexpr uint32_t kP0BistEn           = 0x000u;
constexpr uint32_t kP0TimingEngineEn   = 0x010u;
constexpr uint32_t kP0IntfConfig       = 0x014u; // bit4=DATABUS_WIDEN
constexpr uint32_t kP0HsyncCtl         = 0x018u;
constexpr uint32_t kP0VsyncPeriodF0    = 0x01cu;
constexpr uint32_t kP0VsyncPeriodF1    = 0x020u;
constexpr uint32_t kP0VsyncPulseF0     = 0x024u;
constexpr uint32_t kP0VsyncPulseF1     = 0x028u;
constexpr uint32_t kP0DisplayVStartF0  = 0x02cu;
constexpr uint32_t kP0DisplayVEndF0    = 0x034u;
constexpr uint32_t kP0DisplayHctl      = 0x04cu;
constexpr uint32_t kP0ActiveHctl       = 0x050u;
constexpr uint32_t kP0HsyncSkew        = 0x058u;
constexpr uint32_t kP0TpgMainCtrl      = 0x060u; // 0x100 = CHECKERED_RECT_PATTERN
constexpr uint32_t kP0TpgCfgCtrl       = 0x064u; // 0x5 = 8bpc RGB
constexpr uint32_t kP0CompressionDto   = 0x07cu;
constexpr uint32_t kP0DscBeats         = 0x084u; // of a line less one, kBeat bytes each; +4: the link's multi-stream bit
constexpr uint32_t kBeat               = 6u;

// QMP TX0 / TX1 register offsets (from kQmpOffDpTx0 = 0x3400 / kQmpOffDpTx1 = 0x3800)
constexpr uint32_t kTxEmpPost1Lvl      = 0x00cu;
constexpr uint32_t kTxDrvLvl           = 0x014u;
constexpr uint32_t kTxTransceiverBias  = 0x054u;
constexpr uint32_t kTxHighzDrvrEn      = 0x058u;
constexpr uint32_t kTxLanePol          = 0x05cu;
// Exact msm dp_reg.h bit positions for DP_INTR_STATUS (0x0020):
//   [3]=AUX_I2C_DONE [6]=WRONG_ADDR [9]=TIMEOUT [12]=NACK_DEFER
//   [15]=WRONG_DATA_CNT [18]=I2C_NACK [21]=I2C_DEFER [24]=PLL_UNLOCK [27]=AUX_ERROR
//   For each status bit b, ACK is (b << 1), MASK is (b << 2).
constexpr uint32_t kDpIntrAuxDone      = 1u << 3;
constexpr uint32_t kDpIntrWrongAddr    = 1u << 6;
constexpr uint32_t kDpIntrTimeout      = 1u << 9;
constexpr uint32_t kDpIntrNackDefer    = 1u << 12;
constexpr uint32_t kDpIntrWrongCnt     = 1u << 15;
constexpr uint32_t kDpIntrI2cNack      = 1u << 18;
constexpr uint32_t kDpIntrI2cDefer     = 1u << 21;
constexpr uint32_t kDpIntrPllUnlock    = 1u << 24;
constexpr uint32_t kDpIntrAuxError     = 1u << 27;
constexpr uint32_t kDpIntrStatus1Mask  = kDpIntrAuxDone | kDpIntrWrongAddr | kDpIntrTimeout |
                                         kDpIntrNackDefer | kDpIntrWrongCnt | kDpIntrI2cNack |
                                         kDpIntrI2cDefer | kDpIntrPllUnlock | kDpIntrAuxError;
constexpr uint32_t kDpIntrEnables1Mask = kDpIntrStatus1Mask << 2;
constexpr uint32_t kDpIntrRetryMask    = kDpIntrTimeout | kDpIntrNackDefer | kDpIntrI2cDefer | kDpIntrAuxError;

// DP AUX register offsets (from kDpOffAux = 0x0200)
constexpr uint32_t kAuxCtrl            = 0x030u; // bit0=ENABLE, bit1=RESET
constexpr uint32_t kAuxData            = 0x034u; // bit0=READ, [15:8]=DATA, [23:16]=INDEX, bit31=INDEX_WRITE
constexpr uint32_t kAuxTransCtrl       = 0x038u; // bit8=I2C, bit9=GO, bit10=NO_SEND_STOP(MOT), bit11=NO_SEND_ADDR
constexpr uint32_t kAuxTimeoutCount    = 0x03cu; // 0xffff
constexpr uint32_t kAuxLimits          = 0x040u; // 0xffff
constexpr uint32_t kAuxStatus          = 0x044u;
constexpr uint32_t kAuxPhyIntClear     = 0x04cu; // 0x1f -> 0x9f -> 0x00
constexpr uint32_t kAuxPhyIntStatus    = 0x0bcu;

constexpr uint32_t kAuxCtrlEnable      = 1u << 0;
constexpr uint32_t kAuxCtrlReset       = 1u << 1;
constexpr uint32_t kAuxTransI2c        = 1u << 8;
constexpr uint32_t kAuxTransGo         = 1u << 9;
constexpr uint32_t kAuxTransNoStop     = 1u << 10;
constexpr uint32_t kAuxTransNoAddr     = 1u << 11;

static inline uint32_t buildDpAuxTransCtrl(bool native, bool read, bool noStop) {
    uint32_t v = kAuxTransGo;
    if (!native) {
        v |= kAuxTransI2c;
        if (noStop) v |= kAuxTransNoStop;
        if (!read) v |= kAuxTransNoAddr; // matches Qualcomm DP controller I2C-over-AUX write
    }
    return v;
}

// qcom,aux-cfg0..9-settings, the same in this tablet's device tree
constexpr uint8_t kAuxCfgSettings[10] = {
    0x00u, 0x13u, 0xa4u, 0x00u, 0x0au,
    0x26u, 0x0au, 0x03u, 0xb7u, 0x03u,
};

// ---------------------------------------------------------------------------
// 2. QMP Combo PHY `usb3_dp_com` Coexistence Planner
// ---------------------------------------------------------------------------
struct QmpComPlan {
    bool    needComReset; // ONLY true when DP-only 4-lane and USB3 Host is NOT active
    uint32_t modeCtrl;    // +0x00: 0x02 (DP-only 4L) or 0x03 (USB3+DP 2L combo)
    uint32_t typecCtrl;   // +0x10: 0x02 (Normal) or 0x03 (Reverse)
    uint32_t resetOvrdMaskClear; // bits to clear in +0x1c (never touch USB3 bits [3:2] in combo!)
};

static inline QmpComPlan planQmpComForDp(uint32_t curModeCtrl, bool comboTwoLane,
                                         bool reverseOrient, bool usb3HostActive) {
    QmpComPlan p = {};
    p.typecCtrl = reverseOrient ? 0x03u : 0x02u;
    if (comboTwoLane || usb3HostActive) {
        p.needComReset       = false;
        p.modeCtrl           = (curModeCtrl & 0x03u) | 0x02u; // preserves USB3 bit0 -> 0x03
        if ((p.modeCtrl & 0x01u) == 0u && comboTwoLane) p.modeCtrl = 0x03u;
        p.resetOvrdMaskClear = 0x03u; // clear DP_OVRD|DP_RST only; preserve USB3 bits [3:2]
    } else {
        p.needComReset       = true;
        p.modeCtrl           = 0x02u;
        p.resetOvrdMaskClear = 0x03u;
    }
    return p;
}

// ---------------------------------------------------------------------------
// 3. 3nm DP PLL 4-Rate Table & Voltage Swing / Pre-Emphasis Tables
// ---------------------------------------------------------------------------
enum DpLinkRate : uint8_t {
    kRateRbr  = 0x06u, // 1.62 Gbps (162000 kHz symbol)
    kRateHbr  = 0x0au, // 2.70 Gbps (270000 kHz)
    kRateHbr2 = 0x14u, // 5.40 Gbps (540000 kHz)
    kRateHbr3 = 0x1eu, // 8.10 Gbps (810000 kHz)
};

struct DpPllRateCfg {
    uint8_t  bwCode;
    uint32_t linkKhz;
    uint32_t vcoDivKhz;
    uint8_t  hsclkSel1;   // SERDES +0x3c
    uint8_t  decStart;    // SERDES +0x88
    uint8_t  frac1;       // SERDES +0x90
    uint8_t  frac2;       // SERDES +0x94
    uint8_t  frac3;       // SERDES +0x98
    uint8_t  lockCmp1;    // SERDES +0x80
    uint8_t  lockCmp2;    // SERDES +0x84
    uint8_t  lockCmpEn;   // SERDES +0x120
    uint8_t  vcocal1;     // SERDES +0x58
    uint8_t  vcocal2;     // SERDES +0x5c
    uint8_t  phyVcoDiv;   // DP_PHY +0x70
    uint8_t  nvidMult;    // 1 (RBR/HBR), 2 (HBR2), 3 (HBR3)
};

// Verified from msm_drm.ko `.rodata+0xa8ea8` + live HBR3 `ipc_drm_dp.txt`
constexpr DpPllRateCfg kDpPllRates[4] = {
    { kRateRbr,  162000u,  810000u, 0x05u, 0x34u, 0x00u, 0xc0u, 0x0bu, 0x37u, 0x04u, 0x04u, 0x71u, 0x0cu, 0x01u, 1u },
    { kRateHbr,  270000u, 1350000u, 0x03u, 0x34u, 0x00u, 0xc0u, 0x0bu, 0x07u, 0x07u, 0x08u, 0x71u, 0x0cu, 0x01u, 1u },
    { kRateHbr2, 540000u, 1350000u, 0x01u, 0x46u, 0x00u, 0x00u, 0x05u, 0x0fu, 0x0eu, 0x08u, 0x97u, 0x10u, 0x02u, 2u },
    { kRateHbr3, 810000u, 1350000u, 0x00u, 0x34u, 0x00u, 0xc0u, 0x0bu, 0x17u, 0x15u, 0x08u, 0x71u, 0x0cu, 0x00u, 3u },
};

struct RegVal8 {
    uint16_t off;
    uint8_t  val;
};

// QMP 3nm/v6 DP SERDES COM common table (`qmp_v6_n4_dp_serdes_tbl`, verified on SM8845P / SM8850)
constexpr RegVal8 kSerdesComCommon[22] = {
    { 0x17cu, 0x15u }, { 0x110u, 0x3bu }, { 0x0e4u, 0x02u }, { 0x0e0u, 0x0cu },
    { 0x0e8u, 0x06u }, { 0x164u, 0x30u }, { 0x0f4u, 0x07u }, { 0x078u, 0x36u },
    { 0x074u, 0x16u }, { 0x070u, 0x06u }, { 0x088u, 0x34u }, { 0x090u, 0x00u },
    { 0x094u, 0xc0u }, { 0x174u, 0x12u }, { 0x0a0u, 0x3fu }, { 0x0a4u, 0x00u },
    { 0x140u, 0x00u }, { 0x0bcu, 0x0au }, { 0x07cu, 0x14u }, { 0x13cu, 0x00u },
    { 0x0dcu, 0x17u }, { 0x170u, 0x0fu },
};

// QMP DP TX0/TX1 init table (`qmp_v6_dp_tx_tbl`)
constexpr RegVal8 kDpTxInitTbl[11] = {
    { 0x0c8u, 0x40u }, { 0x020u, 0x30u }, { 0x02cu, 0x3bu }, { 0x008u, 0x0fu },
    { 0x01cu, 0x03u }, { 0x0c0u, 0x0fu }, { 0x060u, 0x00u }, { 0x0c4u, 0x00u },
    { 0x03cu, 0x0cu }, { 0x040u, 0x0cu }, { 0x024u, 0x04u },
};

static inline int findDpPllRateIndex(uint8_t bwCode) {
    for (int i = 0; i < 4; ++i) {
        if (kDpPllRates[i].bwCode == bwCode) return i;
    }
    return -1;
}

static inline const DpPllRateCfg *findDpPllRate(uint8_t bwCode) {
    const int idx = findDpPllRateIndex(bwCode);
    return (idx >= 0) ? &kDpPllRates[idx] : nullptr;
}

static inline void dpTxLaneBiasAndDrvr(uint8_t lanes, bool reverseOrient,
                                       uint8_t *b0, uint8_t *b1,
                                       uint8_t *d0, uint8_t *d1) {
    if (b0) *b0 = (lanes >= 4u) ? 0x3fu : (reverseOrient ? ((lanes == 2u) ? 0x3fu : 0x3eu) : 0x15u);
    if (b1) *b1 = (lanes >= 4u) ? 0x3fu : (reverseOrient ? 0x15u : ((lanes == 2u) ? 0x3fu : 0x3eu));
    if (d0) *d0 = (lanes == 1u) ? (reverseOrient ? 0x13u : 0x10u) : 0x10u;
    if (d1) *d1 = (lanes == 1u) ? (reverseOrient ? 0x10u : 0x13u) : 0x10u;
}

// Swing and pre-emphasis of this tablet's device tree, qcom,dp_display@9ad2000 (index = (swing<<2)|pre)
constexpr uint8_t kSwingLow[16]  = { 0x27u,0x2fu,0x36u,0x3fu, 0x31u,0x3eu,0x3fu,0xffu, 0x36u,0x3fu,0xffu,0xffu, 0x3fu,0xffu,0xffu,0xffu };
constexpr uint8_t kPreLow[16]    = { 0x20u,0x2du,0x34u,0x3au, 0x20u,0x2eu,0x35u,0xffu, 0x20u,0x2eu,0xffu,0xffu, 0x22u,0xffu,0xffu,0xffu };
constexpr uint8_t kSwingHigh[16] = { 0x22u,0x32u,0x36u,0x3au, 0x29u,0x39u,0x3fu,0xffu, 0x30u,0x3fu,0xffu,0xffu, 0x3fu,0xffu,0xffu,0xffu };
constexpr uint8_t kPreHigh[16]   = { 0x20u,0x2cu,0x35u,0x3bu, 0x22u,0x2eu,0x36u,0xffu, 0x22u,0x31u,0xffu,0xffu, 0x24u,0xffu,0xffu,0xffu };

static inline bool lookupTxSwingPre(uint8_t bwCode, uint8_t swing, uint8_t pre,
                                    uint8_t *outVx, uint8_t *outPx) {
    if (swing > 3u || pre > 3u) return false;
    const bool high = (bwCode >= kRateHbr2);
    const uint8_t idx = static_cast<uint8_t>((swing << 2) | pre);
    const uint8_t v = high ? kSwingHigh[idx] : kSwingLow[idx];
    const uint8_t p = high ? kPreHigh[idx]   : kPreLow[idx];
    if (v == 0xffu || p == 0xffu) return false;
    if (outVx) *outVx = static_cast<uint8_t>(v | 0x20u);
    if (outPx) *outPx = static_cast<uint8_t>(p | 0x20u);
    return true;
}

// DP_PHY_PD_CTL (+0x18) & DP_PHY_MODE (+0x1c) verified in `ipc_drm_dp.txt` + `msm_drm.ko`
static inline uint8_t dpPhyPdCtl(uint8_t lanes, bool reverseOrient) {
    if (lanes >= 4u) return 0x7du;
    return reverseOrient ? 0x6du : 0x75u;
}

static inline uint8_t dpPhyModeReg(bool reverseOrient) {
    return reverseOrient ? 0x4cu : 0x5cu;
}

static inline uint8_t dpPhySpare0(uint8_t lanes, bool reverseOrient) {
    return static_cast<uint8_t>((reverseOrient ? 0x20u : 0x10u) | (lanes & 0x0fu));
}

// ---------------------------------------------------------------------------
// 4. DP AUX Packet Framing (Native DPCD & I2C-over-AUX)
// ---------------------------------------------------------------------------
constexpr uint8_t kAuxNativeWrite = 0x08u;
constexpr uint8_t kAuxNativeRead  = 0x09u;
constexpr uint8_t kAuxI2cWrite    = 0x00u;
constexpr uint8_t kAuxI2cRead     = 0x01u;
constexpr uint8_t kAuxI2cMot      = 0x04u;

constexpr uint8_t kAuxReplyAck    = 0x00u;
constexpr uint8_t kAuxReplyNack   = 0x01u;
constexpr uint8_t kAuxReplyDefer  = 0x02u;

// Builds a 3..20 byte AUX wire request packet:
//   hdr[0] = (cmd << 4) | ((addr >> 16) & 0x0f)
//   hdr[1] = (addr >> 8) & 0xff
//   hdr[2] = addr & 0xff
//   hdr[3] = (len - 1)   [only when len > 0; address-only MOT=0 stop has 3 bytes]
//   hdr[4..] = payload   [for write when len > 0]
static inline uint32_t buildAuxRequest(uint8_t cmd, uint32_t addr,
                                       const uint8_t *txData, uint32_t len,
                                       uint8_t out[20]) {
    if (!out || len > 16u) return 0u;
    out[0] = static_cast<uint8_t>(((cmd & 0x0fu) << 4) | ((addr >> 16) & 0x0fu));
    out[1] = static_cast<uint8_t>((addr >> 8) & 0xffu);
    out[2] = static_cast<uint8_t>(addr & 0xffu);
    if (len == 0u) return 3u;
    out[3] = static_cast<uint8_t>(len - 1u);
    const bool isWrite = (cmd == kAuxNativeWrite) || ((cmd & 0x03u) == kAuxI2cWrite);
    if (isWrite) {
        if (!txData) return 0u;
        for (uint32_t i = 0; i < len; ++i) out[4u + i] = txData[i];
        return 4u + len;
    }
    return 4u;
}

static inline uint8_t decodeAuxReplyCmd(uint8_t replyByte, bool isI2c) {
    // Reply header byte: bits[7:4] = reply status:
    //   Native: [5:4] = 0=ACK, 1=NACK, 2=DEFER
    //   I2C:    [7:6] = 0=I2C_ACK, 1=I2C_NACK, 2=I2C_DEFER; if native [5:4] != 0 that takes precedence
    const uint8_t nat = (replyByte >> 4) & 0x03u;
    if (nat != 0u) return nat;
    if (isI2c) return (replyByte >> 6) & 0x03u;
    return kAuxReplyAck;
}

// ---------------------------------------------------------------------------
// 5. DPCD & EDID 1.4 / CTA-861 Parser
// ---------------------------------------------------------------------------
struct DpcdCaps {
    bool     valid;
    uint8_t  rev;            // 0x11=1.1, 0x12=1.2, 0x14=1.4
    uint8_t  maxBwCode;      // 0x06/0x0a/0x14/0x1e
    uint8_t  maxLanes;       // 1, 2, 4
    bool     enhancedFrame;
    bool     tps3Supported;
    bool     tps4Supported;
    bool     downspread;
    bool     extCapsPresent;
    uint8_t  raw[16];
};

static inline DpcdCaps parseDpcdCaps(const uint8_t raw[16]) {
    DpcdCaps c = {};
    if (!raw) return c;
    for (int i = 0; i < 16; ++i) c.raw[i] = raw[i];
    const uint8_t rev   = raw[0];
    const uint8_t bw    = raw[1];
    const uint8_t lanes = raw[2] & 0x1fu;
    if (rev < 0x10u || rev > 0x20u || bw == 0u || (lanes != 1u && lanes != 2u && lanes != 4u)) {
        return c;
    }
    c.valid          = true;
    c.rev            = rev;
    c.maxBwCode      = bw;
    c.maxLanes       = lanes;
    c.enhancedFrame  = (raw[2] & 0x80u) != 0u;
    c.tps3Supported  = (raw[2] & 0x40u) != 0u;
    c.tps4Supported  = (raw[3] & 0x80u) != 0u;
    c.downspread     = (raw[3] & 0x01u) != 0u;
    c.extCapsPresent = (raw[14] & 0x80u) != 0u;
    return c;
}

constexpr uint32_t kMaxParsedModes = 64u;   // half of it without EdidSummary::all

struct DpTimingMode {
    uint32_t pclkKhz;
    uint32_t vrefreshMhz;
    uint16_t hdisplay, hfp, hsync, hbp;
    uint16_t vdisplay, vfp, vsync, vbp;
    uint8_t  hsyncNeg, vsyncNeg, preferred, interlaced;
    uint8_t  block;        // of the EDID, where it was found first
};

struct EdidSummary {
    bool     valid;
    uint8_t  extCount;
    bool     extValid;
    bool     placeholder;
    char     mfg[4];       // 3-letter PNP ID + NUL
    uint16_t productCode;
    uint16_t widthMm;
    uint16_t heightMm;
    char     name[16];     // Monitor name descriptor (0xfc)
    bool     basicAudio;   // CTA-861 byte 3 bit 6
    uint16_t rangeVmin, rangeVmax, rangeHminKhz, rangeHmaxKhz;
    uint32_t rangePclkKhz;
    bool     all;          // every timing is kept, also those of one size and rate: which of them will do is seen once the link is known (Out::chosen)
    uint32_t modeCount;
    DpTimingMode modes[kMaxParsedModes];
    uint8_t  block, strangers;       // the block that is being looked at; how many of:
    uint16_t stranger[8];            // a block, and in the low byte the type of what nothing here can read in it: only for the log
};

// Built-in VESA DMT & CTA-861 VIC timings for standard/established timings and CTA SVDs
struct BuiltinTiming {
    uint16_t w, h, htot, vtot, hfp;
    uint8_t  hsw, vfp, vsw, flags, vic; // flags: bit0=hneg, bit1=vneg
    uint32_t pclkKhz;
};

constexpr BuiltinTiming kBuiltinTimings[34] = {
    {  640,  480,  800,  525,  16,  96, 10,  2, 3,  1,  25175u },
    {  640,  480,  840,  500,  16,  64,  1,  3, 3,  0,  31500u }, // 75 Hz DMT
    {  720,  400,  900,  449,  18, 108, 12,  2, 1,  0,  28322u },
    {  720,  480,  858,  525,  16,  62,  9,  6, 3,  2,  27000u },
    {  720,  576,  864,  625,  12,  64,  5,  5, 3, 17,  27000u },
    {  800,  600, 1056,  628,  40, 128,  1,  4, 0,  0,  40000u },
    {  800,  600, 1056,  625,  16,  80,  1,  3, 0,  0,  49500u }, // 75 Hz DMT
    { 1024,  768, 1344,  806,  24, 136,  3,  6, 3,  0,  65000u },
    { 1024,  768, 1312,  800,  16,  96,  1,  3, 0,  0,  78750u }, // 75 Hz DMT
    { 1152,  864, 1600,  900,  64, 128,  1,  3, 0,  0, 108000u }, // 75 Hz DMT
    { 1280,  720, 1650,  750, 110,  40,  5,  5, 0,  4,  74250u },
    { 1280,  720, 1980,  750, 440,  40,  5,  5, 0, 19,  74250u },
    { 1280,  800, 1680,  831,  72, 128,  3,  6, 1,  0,  83500u },
    { 1280, 1024, 1688, 1066,  48, 112,  1,  3, 0,  0, 108000u },
    { 1280, 1024, 1688, 1066,  16, 144,  1,  3, 0,  0, 135000u }, // 75 Hz DMT
    { 1360,  768, 1792,  795,  64, 112,  3,  6, 0,  0,  85500u },
    { 1366,  768, 1792,  798,  70, 143,  3,  3, 0,  0,  85500u },
    { 1440,  900, 1904,  934,  80, 152,  3,  6, 1,  0, 106500u },
    { 1600,  900, 1800, 1000,  24,  80,  1,  3, 0,  0, 108000u },
    { 1680, 1050, 2240, 1089, 104, 176,  3,  6, 1,  0, 146250u },
    { 1920, 1080, 2200, 1125,  88,  44,  4,  5, 0, 16, 148500u },
    { 1920, 1080, 2640, 1125, 528,  44,  4,  5, 0, 31, 148500u },
    { 1920, 1080, 2200, 1125,  88,  44,  4,  5, 0, 34,  74250u },
    { 1920, 1080, 2080, 1119,  48,  32,  3,  5, 2,  0, 174500u }, // 75 Hz CVT-RB
    { 1920, 1080, 2200, 1125,  88,  44,  4,  5, 0, 63, 297000u }, // 120 Hz VIC 63
    { 1920, 1080, 2080, 1144,  48,  32,  3,  5, 2,  0, 342500u }, // 144 Hz CVT-RB
    { 1920, 1200, 2080, 1235,  48,  32,  3,  6, 2,  0, 154000u },
    { 2560, 1440, 2720, 1481,  48,  32,  3,  5, 2,  0, 241500u },
    { 2560, 1440, 2720, 1491,  48,  32,  3,  5, 2,  0, 304250u }, // 75 Hz CVT-RB
    { 2560, 1440, 2720, 1525,  48,  32,  3,  5, 2,  0, 497750u }, // 120 Hz CVT-RB
    { 2560, 1440, 2640, 1539,   8,  32, 25,  8, 2,  0, 585000u }, // 144 Hz CVT-RBv2
    { 3840, 2160, 4400, 2250, 176,  88,  8, 10, 0, 95, 297000u },
    { 3840, 2160, 5280, 2250,1056,  88,  8, 10, 0, 96, 594000u }, // 4K50 VIC 96
    { 3840, 2160, 4400, 2250, 176,  88,  8, 10, 0, 97, 594000u }, // 4K60 VIC 97
};

static inline void appendEdidModeUnique(EdidSummary *s, const DpTimingMode &m);

static inline void appendBuiltinTiming(EdidSummary *s, const BuiltinTiming &b) {
    DpTimingMode m = {};
    const uint64_t denom = static_cast<uint64_t>(b.htot) * static_cast<uint64_t>(b.vtot);
    m.pclkKhz     = b.pclkKhz;
    m.vrefreshMhz = denom ? static_cast<uint32_t>((static_cast<uint64_t>(b.pclkKhz) * 1000000ULL + denom / 2ULL) / denom) : 0u;
    m.hdisplay    = b.w;
    m.hfp         = b.hfp;
    m.hsync       = b.hsw;
    m.hbp         = static_cast<uint16_t>(b.htot - b.w - b.hfp - b.hsw);
    m.vdisplay    = b.h;
    m.vfp         = b.vfp;
    m.vsync       = b.vsw;
    m.vbp         = static_cast<uint16_t>(b.vtot - b.h - b.vfp - b.vsw);
    m.hsyncNeg    = (b.flags & 1u) ? 1u : 0u;
    m.vsyncNeg    = (b.flags & 2u) ? 1u : 0u;
    appendEdidModeUnique(s, m);
}

static inline void findAndAppendBuiltin(EdidSummary *s, uint32_t w, uint32_t h, uint32_t hz, uint32_t vic) {
    const uint32_t tv = (vic == 3u) ? 2u : (vic == 18u) ? 17u : vic;
    for (size_t i = 0; i < sizeof(kBuiltinTimings) / sizeof(kBuiltinTimings[0]); ++i) {
        const BuiltinTiming &b = kBuiltinTimings[i];
        const uint32_t r = static_cast<uint32_t>((static_cast<uint64_t>(b.pclkKhz) * 1000ULL +
                            static_cast<uint64_t>(b.htot) * b.vtot / 2ULL) /
                           (static_cast<uint64_t>(b.htot) * b.vtot));
        if (vic ? (b.vic == tv) : (b.w == w && b.h == h && r + 1u >= hz && r <= hz + 1u)) {
            appendBuiltinTiming(s, b);
            return;
        }
    }
}

static inline void parseStdTimingPair(EdidSummary *s, uint8_t a, uint8_t b) {
    if (a <= 1u) return;
    const uint32_t w = (static_cast<uint32_t>(a) + 31u) * 8u;
    const uint32_t ar = (b >> 6) & 3u;
    const uint32_t h = (ar == 0u) ? (w * 10u / 16u) : (ar == 1u) ? (w * 3u / 4u) :
                       (ar == 2u) ? (w * 4u / 5u)   : (w * 9u / 16u);
    findAndAppendBuiltin(s, w, h, (b & 0x3fu) + 60u, 0u);
}

static inline bool edidBlockChecksumOk(const uint8_t blk[128]) {
    uint8_t sum = 0u;
    for (int i = 0; i < 128; ++i) sum = static_cast<uint8_t>(sum + blk[i]);
    return sum == 0u;
}

static inline bool parseEdidDtd(const uint8_t d[18], bool preferred, DpTimingMode *out) {
    const uint32_t pclk10k = static_cast<uint32_t>(d[0]) | (static_cast<uint32_t>(d[1]) << 8);
    if (pclk10k == 0u) return false;
    const uint16_t ha  = static_cast<uint16_t>(d[2] | ((d[4] & 0xf0u) << 4));
    const uint16_t hbl = static_cast<uint16_t>(d[3] | ((d[4] & 0x0fu) << 8));
    const uint16_t va  = static_cast<uint16_t>(d[5] | ((d[7] & 0xf0u) << 4));
    const uint16_t vbl = static_cast<uint16_t>(d[6] | ((d[7] & 0x0fu) << 8));
    const uint16_t hfp = static_cast<uint16_t>(d[8] | ((d[11] & 0xc0u) << 2));
    const uint16_t hsw = static_cast<uint16_t>(d[9] | ((d[11] & 0x30u) << 4));
    const uint16_t vfp = static_cast<uint16_t>(((d[10] >> 4) & 0x0fu) | ((d[11] & 0x0cu) << 2));
    const uint16_t vsw = static_cast<uint16_t>((d[10] & 0x0fu) | ((d[11] & 0x03u) << 4));
    if (ha < 320u || va < 240u || hbl <= hfp + hsw || vbl <= vfp + vsw) return false;
    const uint32_t htot = static_cast<uint32_t>(ha) + hbl;
    const uint32_t vtot = static_cast<uint32_t>(va) + vbl;
    const uint64_t pclkHz = static_cast<uint64_t>(pclk10k) * 10000ULL;
    const uint64_t denom  = static_cast<uint64_t>(htot) * static_cast<uint64_t>(vtot);
    if (denom == 0ULL) return false;

    out->pclkKhz     = pclk10k * 10u;
    out->vrefreshMhz = static_cast<uint32_t>((pclkHz * 1000ULL + denom / 2ULL) / denom);
    out->hdisplay    = ha;
    out->hfp         = hfp;
    out->hsync       = hsw;
    out->hbp         = static_cast<uint16_t>(hbl - hfp - hsw);
    out->vdisplay    = va;
    out->vfp         = vfp;
    out->vsync       = vsw;
    out->vbp         = static_cast<uint16_t>(vbl - vfp - vsw);
    out->interlaced  = (d[17] & 0x80u) ? 1u : 0u;
    // Digital separate sync (bits [4:3] == 0b11): bit2 = vsync pos, bit1 = hsync pos
    const bool digSep = ((d[17] & 0x18u) == 0x18u);
    out->hsyncNeg    = digSep ? ((d[17] & 0x02u) ? 0u : 1u) : 0u;
    out->vsyncNeg    = digSep ? ((d[17] & 0x04u) ? 0u : 1u) : 0u;
    out->preferred   = preferred ? 1u : 0u;
    return true;
}

static inline bool sameSizeAndRate(const DpTimingMode &a, const DpTimingMode &b) {
    return a.hdisplay == b.hdisplay && a.vdisplay == b.vdisplay && a.vrefreshMhz < b.vrefreshMhz + 500u && b.vrefreshMhz < a.vrefreshMhz + 500u;
}

static inline void appendEdidModeUnique(EdidSummary *s, const DpTimingMode &from) {
    if (!s || from.interlaced) return;
    DpTimingMode m = from;
    m.block = s->block;
    for (uint32_t i = 0; s->all && i < s->modeCount; ++i) {
        DpTimingMode &e = s->modes[i];
        if (__builtin_memcmp(&e, &m, offsetof(DpTimingMode, preferred))) continue;
        e.preferred |= m.preferred;
        return;
    }
    if (s->all) {
        if (s->modeCount < kMaxParsedModes) s->modes[s->modeCount++] = m;
        return;
    }
    if (s->modeCount >= kMaxParsedModes / 2u) return;
    for (uint32_t i = 0; i < s->modeCount; ++i) {
        const DpTimingMode &e = s->modes[i];
        const uint32_t dr = (e.vrefreshMhz > m.vrefreshMhz)
            ? (e.vrefreshMhz - m.vrefreshMhz)
            : (m.vrefreshMhz - e.vrefreshMhz);
        if (e.hdisplay == m.hdisplay && e.vdisplay == m.vdisplay && dr < 500u) {
            return;
        }
    }
    s->modes[s->modeCount++] = m;
}

static inline void edidStranger(EdidSummary *s, uint8_t type) {
    const uint16_t is = static_cast<uint16_t>(s->block << 8 | type);
    if (s->strangers < 8u && (!s->strangers || s->stranger[s->strangers - 1u] != is)) s->stranger[s->strangers++] = is;
}

static inline void parseEdidInto(const uint8_t *buf, uint32_t len, EdidSummary *out, bool all = false) {
    if (!out) return;
    *out = {};
    out->all = all;
    if (!buf || len < 128u) return;
    static constexpr uint8_t kHdr[8] = { 0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00 };
    for (int i = 0; i < 8; ++i) {
        if (buf[i] != kHdr[i]) return;
    }
    if (!edidBlockChecksumOk(buf)) return;

    out->valid = true;
    const uint16_t mfgRaw = static_cast<uint16_t>((static_cast<uint16_t>(buf[8]) << 8) | buf[9]);
    out->mfg[0] = static_cast<char>(((mfgRaw >> 10) & 0x1fu) + '@');
    out->mfg[1] = static_cast<char>(((mfgRaw >> 5) & 0x1fu) + '@');
    out->mfg[2] = static_cast<char>((mfgRaw & 0x1fu) + '@');
    out->mfg[3] = '\0';
    out->productCode = static_cast<uint16_t>(buf[10] | (static_cast<uint16_t>(buf[11]) << 8));
    out->widthMm     = static_cast<uint16_t>(buf[21]) * 10u;
    out->heightMm    = static_cast<uint16_t>(buf[22]) * 10u;
    out->extCount    = buf[126];

    // 4 descriptor blocks at 54, 72, 90, 108
    for (int i = 0; i < 4; ++i) {
        const uint8_t *d = buf + 54 + i * 18;
        if (d[0] == 0u && d[1] == 0u && d[2] == 0u) {
            if (d[3] == 0xfcu) {
                int n = 0;
                for (int j = 5; j < 18 && n < 15; ++j) {
                    const uint8_t ch = d[j];
                    if (ch == '\n' || ch == '\r' || ch == 0u) break;
                    out->name[n++] = (ch >= 0x20u && ch <= 0x7eu) ? static_cast<char>(ch) : ' ';
                }
                while (n > 0 && out->name[n - 1] == ' ') --n;
                out->name[n] = '\0';
            } else if (d[3] == 0xfdu) {
                out->rangeVmin    = d[5];
                out->rangeVmax    = d[6];
                out->rangeHminKhz = d[7];
                out->rangeHmaxKhz = d[8];
                out->rangePclkKhz = static_cast<uint32_t>(d[9]) * 10000u;
            } else if (d[3] == 0xfau) {
                for (int k = 5; k < 17; k += 2) parseStdTimingPair(out, d[k], d[k + 1]);
            }
        } else {
            DpTimingMode m = {};
            if (parseEdidDtd(d, i == 0, &m)) {
                appendEdidModeUnique(out, m);
            }
        }
    }

    // Standard timings (bytes 38..53) & established timings (bytes 35..36)
    for (int k = 38; k < 54; k += 2) parseStdTimingPair(out, buf[k], buf[k + 1]);
    if (buf[35] & 0x80u) findAndAppendBuiltin(out,  720u,  400u, 70u, 0u);
    if (buf[35] & 0x20u) findAndAppendBuiltin(out,  640u,  480u, 60u, 0u);
    if (buf[35] & 0x04u) findAndAppendBuiltin(out,  640u,  480u, 75u, 0u);
    if (buf[35] & 0x01u) findAndAppendBuiltin(out,  800u,  600u, 60u, 0u);
    if (buf[36] & 0x40u) findAndAppendBuiltin(out,  800u,  600u, 75u, 0u);
    if (buf[36] & 0x08u) findAndAppendBuiltin(out, 1024u,  768u, 60u, 0u);
    if (buf[36] & 0x02u) findAndAppendBuiltin(out, 1024u,  768u, 75u, 0u);
    if (buf[36] & 0x01u) findAndAppendBuiltin(out, 1280u, 1024u, 75u, 0u);

    // Optional CTA-861 extension block 1 (SVDs + DTDs)
    out->block = 1;
    if (len >= 256u && out->extCount >= 1u && buf[128] == 0x02u && edidBlockChecksumOk(buf + 128)) {
        out->extValid   = true;
        out->basicAudio = (buf[131] & 0x40u) != 0u;
        const uint8_t dtdOff = buf[130];
        const uint32_t end = (dtdOff >= 4u && dtdOff <= 127u) ? dtdOff : 4u;
        for (uint32_t i = 4u; i < end; ) {
            const uint8_t hdr = buf[128u + i];
            const uint32_t tag = hdr >> 5;
            const uint32_t cnt = hdr & 0x1fu;
            if (tag == 7u && cnt && (buf[129u + i] == 0x22u || buf[129u + i] == 0x23u || buf[129u + i] == 0x2au)) edidStranger(out, buf[129u + i]);   // DisplayID's timings in here
            if (tag == 2u) {
                for (uint32_t k = 1u; k <= cnt && i + k < end; ++k) {
                    const uint8_t v = buf[128u + i + k];
                    const uint32_t vic = (v >= 129u && v <= 192u) ? (v & 0x7fu) : v;
                    if (vic) findAndAppendBuiltin(out, 0u, 0u, 0u, vic);
                    if (vic >= 117u) edidStranger(out, 2u);   // 4K at 100 Hz, and what is more
                }
            }
            i += cnt + 1u;
        }
        if (dtdOff >= 4u && dtdOff <= 110u) {
            for (uint32_t off = dtdOff; off + 18u <= 127u; off += 18u) {
                const uint8_t *d = buf + 128u + off;
                if (d[0] == 0u && d[1] == 0u) break;
                DpTimingMode m = {};
                if (parseEdidDtd(d, false, &m)) {
                    appendEdidModeUnique(out, m);
                }
            }
        }
    }
    out->placeholder = (buf[8] == 0x63u && buf[9] == 0x18u) ||
                       ((buf[10] | buf[11]) == 0u && (buf[21] | buf[22]) == 0u);
}

// A detailed timing of DisplayID, type I or VII: every number less one, the clock in units of `khz`.
static inline bool parseDisplayIdTiming(const uint8_t d[20], uint32_t khz, DpTimingMode *out) {
    const auto at = [d](uint32_t i, uint32_t mask) { return ((d[i] | static_cast<uint32_t>(d[i + 1u]) << 8) & mask) + 1u; };
    const uint32_t ha = at(4u, 0xffffu), hbl = at(6u, 0xffffu), hfp = at(8u, 0x7fffu), hsw = at(10u, 0xffffu);
    const uint32_t va = at(12u, 0xffffu), vbl = at(14u, 0xffffu), vfp = at(16u, 0x7fffu), vsw = at(18u, 0xffffu);
    if (ha < 320u || va < 240u || ((ha | hbl | va | vbl) >> 15) || hbl <= hfp + hsw || vbl <= vfp + vsw) return false;
    const uint64_t denom = static_cast<uint64_t>(ha + hbl) * (va + vbl);
    *out = {};
    out->pclkKhz     = ((d[0] | static_cast<uint32_t>(d[1]) << 8 | static_cast<uint32_t>(d[2]) << 16) + 1u) * khz;
    out->vrefreshMhz = static_cast<uint32_t>((out->pclkKhz * 1000000ULL + denom / 2ULL) / denom);
    out->hdisplay    = static_cast<uint16_t>(ha);
    out->hfp         = static_cast<uint16_t>(hfp);
    out->hsync       = static_cast<uint16_t>(hsw);
    out->hbp         = static_cast<uint16_t>(hbl - hfp - hsw);
    out->vdisplay    = static_cast<uint16_t>(va);
    out->vfp         = static_cast<uint16_t>(vfp);
    out->vsync       = static_cast<uint16_t>(vsw);
    out->vbp         = static_cast<uint16_t>(vbl - vfp - vsw);
    out->hsyncNeg    = !(d[9] & 0x80u);
    out->vsyncNeg    = !(d[17] & 0x80u);
    out->interlaced  = (d[3] >> 4) & 1u;
    out->preferred   = d[3] >> 7;
    return true;
}

// An extension block with a DisplayID section: its detailed timings, type I (tag 0x03, by 10 kHz) and VII (0x22, by 1 kHz), which say what is too large for
// those of EDID. Nothing else is looked at: some of it is a serial number.
static inline void parseDisplayIdInto(const uint8_t blk[128], EdidSummary *out) {
    const uint32_t end = 5u + blk[2];            // where the section's own checksum is
    if (blk[0] != 0x70u || end > 126u || !edidBlockChecksumOk(blk)) return;
    uint8_t sum = 0u;
    for (uint32_t i = 1u; i <= end; ++i) sum = static_cast<uint8_t>(sum + blk[i]);
    if (sum) return;
    for (uint32_t at = 5u, next; at + 3u <= end; at = next) {
        const uint8_t tag = blk[at], bytes = blk[at + 2u];
        next = at + 3u + bytes;
        if (next > end || (!tag && !bytes)) return;   // beyond the section, or its padding
        if ((tag != 0x03u && tag != 0x22u) || bytes % 20u) { edidStranger(out, tag); continue; }
        for (uint32_t i = at + 3u; i < next; i += 20u) {
            DpTimingMode m = {};
            if (parseDisplayIdTiming(blk + i, tag == 0x03u ? 10u : 1u, &m)) appendEdidModeUnique(out, m);
        }
    }
}

static inline EdidSummary parseEdid(const uint8_t *buf, uint32_t len) {
    EdidSummary s = {};
    parseEdidInto(buf, len, &s);
    return s;
}

// ---------------------------------------------------------------------------
// 6. MSA MVID/NVID Formula (msm_drm.ko `dp_catalog_panel_config_msa_v500`)
// ---------------------------------------------------------------------------
static inline void computeDpMvidNvid(uint32_t pixelM, uint32_t pixelN,
                                     uint8_t bwCode, bool widebus,
                                     uint32_t *outMvid, uint32_t *outNvid) {
    if (pixelN == 0u) {
        if (outMvid) *outMvid = 0u;
        if (outNvid) *outNvid = 0x8000u;
        return;
    }
    uint64_t mvid = static_cast<uint64_t>(pixelM) * 5ULL;
    uint64_t nvid = static_cast<uint64_t>(pixelN);
    if (nvid < 0x8000ULL) {
        const uint64_t factor = 0x8000ULL / nvid;
        mvid *= factor;
        nvid *= factor;
    }
    if (widebus) mvid *= 2ULL;
    const DpPllRateCfg *rc = findDpPllRate(bwCode);
    const uint64_t mult = rc ? static_cast<uint64_t>(rc->nvidMult) : 1ULL;
    nvid *= mult;
    if (outMvid) *outMvid = static_cast<uint32_t>(mvid);
    if (outNvid) *outNvid = static_cast<uint32_t>(nvid);
}

static inline bool dpModeFitsLink(uint32_t pclkKhz, uint8_t bwCode, uint8_t lanes, uint8_t bpp) {
    const DpPllRateCfg *rc = findDpPllRate(bwCode);
    if (!rc || lanes == 0u || lanes > 4u || bpp == 0u) return false;
    // Pixel bandwidth (kbps) = pclkKhz * bpp; available link payload = linkKhz * lanes * 8 * 0.994
    const uint64_t req   = static_cast<uint64_t>(pclkKhz) * static_cast<uint64_t>(bpp) * 1000ULL;
    const uint64_t avail = static_cast<uint64_t>(rc->linkKhz) * static_cast<uint64_t>(lanes) * 8ULL * 994ULL;
    return req <= avail;
}

// ---------------------------------------------------------------------------
// 7. DISPCC `dptx0_pixel0_clk` M/N/D Rational Solver (`clk_rcg2_dp_set_rate`)
// ---------------------------------------------------------------------------
struct Pixel0Mnd {
    uint32_t m;
    uint32_t n;
    uint32_t d;
    uint32_t mReg;
    uint32_t nReg;
    uint32_t dReg;
    bool     useMnd;
};

static inline Pixel0Mnd solvePixel0Mnd(uint32_t targetKhz, uint32_t parentKhz) {
    Pixel0Mnd r = {};
    if (targetKhz == 0u || parentKhz == 0u) {
        r.m = 1u; r.n = 1u; r.d = 1u;
        return r;
    }
    if (targetKhz >= parentKhz) {
        r.m = 1u; r.n = 1u; r.d = 1u;
        return r;
    }
    uint32_t a = targetKhz, b = parentKhz;
    while (b != 0u) {
        const uint32_t g = a % b;
        a = b;
        b = g;
    }
    if (targetKhz / a <= 0xffffu && parentKhz / a <= 0xffffu) {
        r.m = targetKhz / a;
        r.n = parentKhz / a;
    } else {
        uint64_t bestErr = ~0ULL;
        uint64_t bestQ = 1ULL;
        r.m = 1u;
        r.n = 2u;
        for (uint64_t q = 1ULL; q <= 0xffffULL; ++q) {
            const uint64_t p = (q * targetKhz + parentKhz / 2ULL) / parentKhz;
            if (p == 0ULL || p > 0xffffULL) continue;
            const uint64_t lhs = p * parentKhz;
            const uint64_t rhs = q * targetKhz;
            const uint64_t err = (lhs > rhs) ? (lhs - rhs) : (rhs - lhs);
            if (err * bestQ < bestErr * q) {
                bestErr = err;
                bestQ = q;
                r.m = static_cast<uint32_t>(p);
                r.n = static_cast<uint32_t>(q);
            }
        }
    }
    r.useMnd = (r.m != r.n);
    if (r.useMnd) {
        const uint32_t twoDiff = 2u * (r.n - r.m);
        r.d    = (r.n < r.m) ? r.m : ((r.n > twoDiff) ? twoDiff : r.n);
        r.mReg = r.m & 0xffffu;
        r.nReg = (~(r.n - r.m)) & 0xffffu;
        r.dReg = (~r.d) & 0xffffu;
    }
    return r;
}

// ---------------------------------------------------------------------------
// 8. DP Transfer Unit (TU) Calculator (Linux Moderated Rows + Stock HBR3 + Q32.32)
// ---------------------------------------------------------------------------
struct DpTuResult {
    uint32_t tuReg;
    uint32_t validBoundary;
    uint32_t validBoundary2;
    bool     fromTable;
};

struct DpTuRow {
    uint32_t pclkKhz;
    uint16_t w, htot, delay;
    uint8_t  bwCode, lanes, tu, vb, lo, up, dn;
};

// Verified rows: stock Android OPD2515 HBR3 2L (`ipc_drm_dp.txt` TU: 11 43 0 0 0 0 31)
// + Linux `_dp_ctrl_calc_tu` boundary-moderated rows for common DMT/CTA modes.
constexpr DpTuRow kDpTuRows[] = {
    { 148500u, 1920u, 2200u,  43u, kRateHbr3, 2u, 31u, 11u,  0u,  0u,  0u },
    { 148500u, 1920u, 2200u,  31u, kRateHbr,  4u, 31u, 14u, 13u,  1u,  4u },
    { 148500u, 1920u, 2200u,  38u, kRateHbr2, 2u, 31u, 14u, 13u,  1u,  4u },
    { 148500u, 1920u, 2200u,  55u, kRateHbr2, 4u, 39u,  9u,  8u,  1u,  3u },
    { 148500u, 1920u, 2640u,  31u, kRateHbr,  4u, 31u, 14u, 13u,  1u,  4u },
    { 148500u, 1920u, 2640u,  38u, kRateHbr2, 2u, 31u, 14u, 13u,  1u,  4u },
    { 148500u, 1920u, 2640u,  55u, kRateHbr2, 4u, 39u,  9u,  8u,  1u,  3u },
    {  74250u, 1920u, 2200u,  38u, kRateHbr,  2u, 31u, 14u, 13u,  1u,  4u },
    {  74250u, 1920u, 2200u,  55u, kRateHbr,  4u, 39u,  9u,  8u,  1u,  3u },
    {  74250u, 1920u, 2200u,  70u, kRateHbr2, 2u, 39u,  9u,  8u,  1u,  3u },
    {  74250u, 1280u, 1650u,  76u, kRateHbr2, 1u, 51u, 22u, 21u,  9u, 11u },
    {  74250u, 1280u, 1650u, 108u, kRateHbr2, 4u, 61u,  7u,  6u,  2u,  3u },
    { 154000u, 1920u, 2080u,  19u, kRateHbr,  2u, 32u, 29u, 28u,  4u, 13u },
    { 154000u, 1920u, 2080u,  42u, kRateHbr2, 2u, 32u, 15u, 14u,  2u, 15u },
    { 106500u, 1440u, 1904u,  40u, kRateHbr,  2u, 49u, 30u, 29u,  7u,  5u },
    { 106500u, 1440u, 1904u,  61u, kRateHbr2, 2u, 40u, 13u, 12u,  2u, 13u },
    {  85500u, 1360u, 1792u,  74u, kRateHbr2, 2u, 36u,  9u,  8u, 15u,  4u },
    {  83500u, 1280u, 1680u,  49u, kRateHbr,  2u, 46u, 22u, 21u,  9u,  2u },
    {  83500u, 1280u, 1680u,  84u, kRateHbr2, 2u, 31u,  8u,  7u, 11u, 15u },
    {  65000u, 1024u, 1344u,  43u, kRateRbr,  2u, 43u, 27u, 26u, 14u, 15u },
    {  65000u, 1024u, 1344u,  80u, kRateHbr2, 2u, 44u,  9u,  8u,  1u,  7u },
    {  25175u,  640u,  800u,  77u, kRateRbr,  2u, 48u, 12u, 11u,  3u,  4u },
    {  25175u,  640u,  800u, 108u, kRateHbr,  2u, 48u,  7u,  6u,  6u,  1u },
    {  25175u,  640u,  800u, 208u, kRateHbr2, 2u, 60u,  5u,  4u,  4u, 11u },
    { 297000u, 3840u, 4400u,  31u, kRateHbr2, 4u, 31u, 14u, 13u,  1u,  4u },
};

static inline uint64_t dpQ32Div(uint64_t n, uint64_t d) {
    if (d == 0ULL) return 0ULL;
    const uint64_t q = n / d;
    uint64_t r = n % d;
    while (r >> 32) {
        r >>= 1;
        d >>= 1;
    }
    return (q << 32) | ((r << 32) / d);
}

static inline uint32_t dpQ32Ceil(uint64_t x) {
    return static_cast<uint32_t>((x + 0xffffffffULL) >> 32);
}

static inline DpTuResult calcDpTu(const DpTimingMode &m, uint8_t bwCode, uint8_t lanes) {
    DpTuResult res = {};
    const DpPllRateCfg *rc = findDpPllRate(bwCode);
    if (!rc || lanes == 0u || m.pclkKhz == 0u || m.hdisplay == 0u) return res;
    const uint32_t htot = static_cast<uint32_t>(m.hdisplay) + m.hfp + m.hsync + m.hbp;

    for (size_t i = 0; i < sizeof(kDpTuRows) / sizeof(kDpTuRows[0]); ++i) {
        const DpTuRow &f = kDpTuRows[i];
        if (f.pclkKhz == m.pclkKhz && f.w == m.hdisplay && f.htot == htot &&
            f.bwCode == bwCode && f.lanes == lanes) {
            res.tuReg          = f.tu;
            res.validBoundary  = static_cast<uint32_t>(f.vb) | (static_cast<uint32_t>(f.delay) << 16);
            res.validBoundary2 = (f.lo || f.up || f.dn)
                ? (1u | (static_cast<uint32_t>(f.lo) << 1) |
                   (static_cast<uint32_t>(f.up) << 16) |
                   (static_cast<uint32_t>(f.dn) << 20))
                : 0u;
            res.fromTable = true;
            return res;
        }
    }

    const uint32_t rate = rc->linkKhz;
    const uint32_t pk   = m.pclkKhz;
    const uint64_t r0   = dpQ32Div(static_cast<uint64_t>(pk) * 24ULL,
                                   static_cast<uint64_t>(rate) * static_cast<uint64_t>(lanes) * 8ULL);
    uint64_t r = r0;
    if ((m.hdisplay % lanes) != 0u && r < (1ULL << 32)) {
        r = (r / 1000ULL) * 1001ULL;
        if (r > (1ULL << 32)) r = (1ULL << 32);
    }
    uint32_t best = 64u;
    uint64_t bestErr = ~0ULL;
    for (uint32_t t = 32u; t <= 64u; ++t) {
        const uint64_t s = r * t;
        const uint64_t e = (static_cast<uint64_t>(dpQ32Ceil(s)) << 32) - s;
        if (e < bestErr) {
            bestErr = e;
            best = t;
        }
    }
    uint32_t v = dpQ32Ceil(r * best);
    if (v == 0u) v = 1u;
    if (v > best) v = best;
    const uint32_t ntus = static_cast<uint32_t>(m.hdisplay) * 3u / v;
    const uint64_t s0   = r0 * best;
    uint64_t d = ((static_cast<uint64_t>(v) << 32) > s0) ? ((static_cast<uint64_t>(v) << 32) - s0) : 0ULL;
    d *= static_cast<uint64_t>(ntus) + 1ULL;
    const uint32_t xb = (d >= (1ULL << 32)) ? dpQ32Ceil(d) : 0u;
    const uint32_t xp = (xb * 8u + 23u) / 24u;
    const uint32_t xl = xp ? static_cast<uint32_t>((static_cast<uint64_t>(xp) * rate + pk - 1u) / pk) : 0u;
    uint32_t dl = xl + best - v + static_cast<uint32_t>((4ULL * rate + pk - 1u) / pk);
    if (dl > 0xffffu) dl = 0xffffu;

    res.tuReg          = best - 1u;
    res.validBoundary  = v | (dl << 16);
    res.validBoundary2 = 0u;
    res.fromTable      = false;
    return res;
}

// ---------------------------------------------------------------------------
// 9. Link Training State Helpers & Mode Picker
// ---------------------------------------------------------------------------
static inline bool dpCrOk(const uint8_t s[6], uint8_t lanes) {
    for (uint8_t i = 0; i < lanes; ++i) {
        if (((s[i >> 1] >> (4u * (i & 1u))) & 0x01u) == 0u) return false;
    }
    return true;
}

static inline bool dpEqOk(const uint8_t s[6], uint8_t lanes) {
    for (uint8_t i = 0; i < lanes; ++i) {
        if (((s[i >> 1] >> (4u * (i & 1u))) & 0x07u) != 0x07u) return false;
    }
    return (s[2] & 0x01u) != 0u; // DPCD 0x204 INTERLANE_ALIGN_DONE
}

static inline void dpAdjustLevels(const uint8_t s[6], uint8_t lanes,
                                  uint8_t *outSwing, uint8_t *outPre) {
    uint8_t v = 0u, p = 0u;
    for (uint8_t i = 0; i < lanes; ++i) {
        const uint8_t a = (s[4u + (i >> 1)] >> (4u * (i & 1u))) & 0x0fu;
        if ((a & 3u) > v) v = a & 3u;
        if ((a >> 2) > p) p = a >> 2;
    }
    if (p > static_cast<uint8_t>(3u - v)) p = static_cast<uint8_t>(3u - v);
    if (outSwing) *outSwing = v;
    if (outPre)   *outPre   = p;
}

static inline uint8_t dpEncodeTrainLaneByte(uint8_t swing, uint8_t pre) {
    return static_cast<uint8_t>((swing & 3u) | ((pre & 3u) << 3) |
                                ((swing >= 3u) ? 0x04u : 0u) |
                                ((pre >= 3u) ? 0x20u : 0u));
}

// Returns true if another fallback attempt is possible, updating *rateIdx and *lanes.
static inline bool dpTrainFallback(bool eqStage, const uint8_t s[6],
                                   int *rateIdx, int maxRateIdx, uint8_t *lanes) {
    if (!rateIdx || !lanes) return false;
    if (!eqStage) {
        if (*rateIdx > 0) {
            (*rateIdx)--;
            return true;
        }
        if (*lanes > 1u && dpCrOk(s, static_cast<uint8_t>(*lanes / 2u))) {
            *lanes = static_cast<uint8_t>(*lanes / 2u);
            *rateIdx = maxRateIdx;
            return true;
        }
        return false;
    }
    if (!dpCrOk(s, *lanes)) {
        if (*rateIdx > 0) {
            (*rateIdx)--;
            return true;
        }
        return false;
    }
    if (*lanes > 1u) {
        *lanes = static_cast<uint8_t>(*lanes / 2u);
        *rateIdx = maxRateIdx;
        return true;
    }
    return false;
}

static inline bool dpModeFitsAll(const DpTimingMode &m, const EdidSummary &edid,
                                 uint8_t bwCode, uint8_t lanes,
                                 uint32_t maxWidthPx, uint32_t maxTmdsKhz, uint64_t maxBytes = 32ULL << 20) {
    (void)edid;
    // Per VESA EDID 1.4, Monitor Range Limits (0xFD) constrain inferred GTF/CVT timings,
    // NOT explicit DTD / CTA-861 SVD / Established modes (e.g. DELL D2421H advertises
    // rangeVmin=56 Hz alongside explicit 1080p50 / 720p50 CTA-861 SVDs). Filter strictly
    // against real hardware bounds: link bandwidth, DPU single-LM width, TMDS cap, 32 MiB FB.
    if (m.interlaced || m.hdisplay < 640u || m.vdisplay < 480u || m.pclkKhz == 0u) return false;
    if (maxWidthPx && m.hdisplay > maxWidthPx) return false;
    if (static_cast<uint64_t>(m.hdisplay) * static_cast<uint64_t>(m.vdisplay) * 4ULL > maxBytes) return false;
    if (!dpModeFitsLink(m.pclkKhz, bwCode, lanes, 24u)) return false;
    if (maxTmdsKhz && m.pclkKhz > maxTmdsKhz) return false;
    return true;
}

static inline uint64_t dpModeScore(const DpTimingMode &m, bool placeholderEdid) {
    const bool hz60 = (m.vrefreshMhz >= 59000u && m.vrefreshMhz <= 61000u);
    const bool pref = placeholderEdid ? (m.hdisplay == 1920u && m.vdisplay == 1080u && hz60)
                                      : (m.preferred != 0u);
    return (pref ? (1ULL << 63) : 0ULL) |
           (hz60 ? (1ULL << 62) : 0ULL) |
           (static_cast<uint64_t>(m.hdisplay) * static_cast<uint64_t>(m.vdisplay) << 24) |
           (m.vrefreshMhz >> 8);
}

static inline int pickBestDpMode(const EdidSummary &edid, uint8_t bwCode, uint8_t lanes,
                                 uint32_t maxWidthPx, uint32_t maxTmdsKhz) {
    int best = -1;
    uint64_t bestKey = 0ULL;
    for (uint32_t i = 0; i < edid.modeCount; ++i) {
        if (!dpModeFitsAll(edid.modes[i], edid, bwCode, lanes, maxWidthPx, maxTmdsKhz)) continue;
        const uint64_t k = dpModeScore(edid.modes[i], edid.placeholder);
        if (k > bestKey) {
            bestKey = k;
            best = static_cast<int>(i);
        }
    }
    return best;
}

static inline int pickMinRateIdxForMode(uint32_t pclkKhz, int maxRateIdx, uint8_t lanes) {
    if (maxRateIdx < 0) return -1;
    if (maxRateIdx > 3) maxRateIdx = 3;
    for (int ri = 0; ri <= maxRateIdx; ++ri) {
        if (dpModeFitsLink(pclkKhz, kDpPllRates[ri].bwCode, lanes, 24u)) return ri;
    }
    return maxRateIdx;
}

// ---------------------------------------------------------------------------
// 10. DPU 13.0 INTF_0 Video Timing Builder (`dpu_hw_intf.c` + DP widebus)
// ---------------------------------------------------------------------------
struct DpoIntfTiming {
    uint32_t hsync;
    uint32_t vper;
    uint32_t vpw;
    uint32_t dhctl;
    uint32_t dvs;
    uint32_t dve;
    uint32_t avs;
    uint32_t ave;
    uint32_t pol;
    uint32_t cfg2;
    uint32_t ddhctl;
    uint32_t fetch;
};

static inline DpoIntfTiming computeDpoIntfTiming(uint16_t hdisplay, uint16_t hfpIn, uint16_t hsyncIn, uint16_t hbpIn,
                                                 uint16_t vdisplay, uint16_t vfpIn, uint16_t vsyncIn, uint16_t vbpIn,
                                                 uint8_t hsyncNeg, uint8_t vsyncNeg, bool wideBus) {
    DpoIntfTiming t = {};
    uint32_t w = hdisplay, hfp = hfpIn, hsw = hsyncIn, hbp = hbpIn;
    uint32_t h = vdisplay, vfp = vfpIn, vsw = vsyncIn, vbp = vbpIn;
    if (wideBus) {
        hbp += hfp;
        hfp = 0u;
        vbp += vfp;
        vfp = 0u;
        w   >>= 1;
        hbp >>= 1;
        hsw >>= 1;
    }
    const uint32_t hper = hsw + hbp + w + hfp;
    const uint32_t vper = vsw + vbp + h + vfp;
    const uint32_t hs   = hbp + hsw;
    const uint32_t dvs  = (vsw + vbp) * hper + hsw + hbp;
    const uint32_t dve  = (vper - vfp) * hper - 1u - hfp;

    t.hsync  = (hper << 16) | hsw;
    t.vper   = vper * hper;
    t.vpw    = vsw * hper;
    t.dhctl  = ((hs + w - 1u) << 16) | hs;
    t.dvs    = dvs;
    t.avs    = dvs;
    t.dve    = dve;
    t.ave    = dvs + h * hper - 1u;
    t.pol    = (static_cast<uint32_t>(vsyncNeg ? 1u : 0u) << 1) | static_cast<uint32_t>(hsyncNeg ? 1u : 0u);
    t.cfg2   = (1u << 4) | (wideBus ? 1u : 0u); // DATA_HCTL_EN | DATABUS_WIDEN
    t.ddhctl = t.dhctl;
    t.fetch  = 0u;
    if (vbp + vsw < 24u) {
        const uint32_t need  = 24u - (vbp + vsw);
        const uint32_t lines = (vfp < need) ? vfp : need;
        t.fetch = lines ? ((vper - lines) * hper + 1u) : 0u;
    }
    return t;
}

// ---------------------------------------------------------------------------
// 11. Compressed (DSC 1.2a) with error correction: 3840 x 2160, 8 bits a component in and a pixel out, slices of 960 x 108 or 480 x 108 over four lanes
// ---------------------------------------------------------------------------
// The parameter set is what VESA's algorithm gives (Linux' drm_dsc_helper.c works it out, the test compares), with 15 bits more for a slice's first line, as Android has it.
constexpr uint32_t kDscPps[22] = {0x89000012u, 0x70088030u, 0x6c00000fu, 0xc003c003u, 0x58030002u, 0xaf0b2000u, 0x0f000d00u, 0x88002001u, 0xf0100018u, 0x00200c03u, 0x330b0b06u,
                                  0x382a1c0eu, 0x69625446u, 0x7b797770u, 0x02017e7du, 0x40090001u, 0xfc19be09u, 0xf819fa19u, 0x781a381au, 0xb62ab61au, 0xf42af42au, 0x7463344bu};
constexpr uint32_t kDscPpsHeader[2] = {0x007f1000u, 0x00a22300u}, kDscPpsParity[6] = {0xaac9c8dfu, 0xa9130ca6u, 0x99db58bcu, 0xe24427c4u, 0x74408aadu, 0x0000b500u};
// One of the two encoders of a pair, whose line is two of the slices: offset, value.
constexpr uint32_t kDscEncoder[][2] = {
    {0x00u, 0x095c0203u}, {0x30u, 0x20120258u}, {0x34u, 0x08700f00u}, {0x38u, 0x006c03c0u}, {0x3cu, 0x000003c0u}, {0x40u, 0x03580200u}, {0x44u, 0x00000020u}, {0x48u, 0x000d0bafu}, {0x4cu, 0x0000000fu},
    {0x50u, 0x00880120u}, {0x54u, 0x10f01800u}, {0x58u, 0x00000000u}, {0x5cu, 0x00000983u}, {0x60u, 0x00002000u}, {0x64u, 0x03316b06u}, {0x68u, 0x382a1c0eu}, {0x6cu, 0x69625446u}, {0x70u, 0x7b797770u},
    {0x74u, 0x00007e7du}, {0x78u, 0x00308400u}, {0x7cu, 0x00318c63u}, {0x80u, 0x00c494a5u}, {0x84u, 0x00731484u}, {0x88u, 0x00a4a0e7u}, {0x8cu, 0x00d62d6au}, {0x90u, 0x3cf80002u}, {0x94u, 0x36e38e3au},
    {0x98u, 0x34d34d36u}};
// Eight slices of 480 have these instead, in the set from its fourth word on; and an encoder of four, each with two of the eight or with one of four: offset, value for four, for eight.
constexpr uint32_t kDscPps8[5] = {0xe001e001u, 0x2c020002u, 0xd9082000u, 0x0f000600u, 0x10012001u}, kDscPpsParity8[2] = {0x33c9c8dfu, 0x305cd32cu};
constexpr uint32_t kDscQuad[][3] = {{0x00u, 0x12bc0202u, 0x095c0204u}, {0x34u, 0x08700780u, 0x08700780u}, {0x38u, 0x006c03c0u, 0x006c01e0u}, {0x3cu, 0x000003c0u, 0x000001e0u},
                                    {0x40u, 0x03580200u, 0x022c0200u}, {0x48u, 0x000d0bafu, 0x000608d9u}, {0x50u, 0x00880120u, 0x01100120u}};
constexpr struct { uint32_t from, to; uint16_t htot, vtot; DpTuResult tu; } kDscTu[] = {   // Android's own function gives these for these clocks (kHz), this line and link, error correction included: no others are known to be good
    {533250u, 533280u, 4000u, 2222u, {0x1fu, 0x00300009u, 0x00d20011u, true}},   // CVT with reduced blanking; QSN-CBB
    {594000u, 594000u, 4400u, 2250u, {0x34u, 0x0034000fu, 0u, true}},            // CTA's 97
    {522610u, 522620u, 3920u, 2222u, {0x1fu, 0x00380008u, 0u, true}},            // CVT, reduced blanking version 2
    {529190u, 529200u, 3920u, 2250u, {0x3eu, 0x00590010u, 0u, true}},            // as RV100 Max has it, which does not take it compressed
};
constexpr int kDscRate = 2;                      // of kDpPllRates

static inline const DpTuResult *dpDscTu(const DpTimingMode &m) {   // nullptr: none is known; and four pixels go in one beat
    const uint32_t porches = static_cast<uint32_t>(m.hfp) + m.hbp;
    for (const auto &r : kDscTu)
        if (m.pclkKhz >= r.from && m.pclkKhz <= r.to && m.hdisplay == 3840u && m.vdisplay == 2160u && m.hdisplay + porches + m.hsync == r.htot && m.vdisplay + m.vfp + m.vsync + m.vbp == r.vtot && !((porches | m.hsync) & 3u)) return &r.tu;
    return nullptr;
}
// For any timing, worked out: the unit of 32 to 64 symbols whose whole number of valid ones is the least above what the stream takes, error correction's 2.4 % included, and the delay Android's
// function has with it. That one gives the same units (468 timings of 4K at 100 to 240 Hz compared, work/t441/tu); for some it changes between two lengths besides, here never. tuReg 0: the
// link does not carry it.
static inline DpTuResult calcDscTu(const DpTimingMode &m, int rate, uint32_t slices) {
    const uint64_t khz = kDpPllRates[rate].linkKhz, num = (m.hdisplay / 4u + slices) * 1000ull * m.pclkKhz, den = m.hdisplay * 976ull * khz;   // each slice's line ends with a symbol more in each lane
    uint64_t unit = 0, valid = 0, over = ~0ull;
    if (num * 100u > den * 95u) return {};
    for (uint64_t t = 32; t <= 64; ++t) {
        const uint64_t v = (t * num + den - 1u) / den, more = v * den - t * num;
        if (more < over) { unit = t; valid = v; over = more; }
    }
    const uint64_t behind = 4096u + over * (m.hdisplay / 4u / valid) * 1024u / den, delay = unit - valid + ((behind * 4u * khz / m.pclkKhz + 512u) >> 10);   // symbols, by 1024
    return {static_cast<uint32_t>(unit - 1u), static_cast<uint32_t>(valid | delay << 16), 0u, false};
}
// d: DPCD 0x60 to 0x6f, fec: 0x90. In this order: it decompresses, takes corrected streams, version 1.2, so many slices a line, a line buffer of 9 bits, block prediction, RGB, 8 bits a
// component, 340 Mpixel/s a slice (15: only 170), slices so wide, and a buffer for one of a slice's 1368 bytes, which one half as wide does not fill.
static inline bool dpDscSink(const uint8_t d[16], uint8_t fec, uint32_t slices = 4, uint32_t pclkKhz = 0) {
    return (d[0] & 1u) && (fec & 1u) && d[1] == 0x21u && (d[4] & (slices == 8u ? 0x20u : 8u)) && (d[5] & 15u) <= 7u && (d[6] & 1u) && (d[9] & 1u) && (d[10] & 2u) && (d[11] & 15u) &&
           ((d[11] & 15u) < 15u || pclkKhz <= slices * 170000u) && d[12] * 320u >= 3840u / slices && (d[3] + 1u) * (1024u << 2u * (d[2] & 3u)) >= 1368u;
}

} // namespace wuji_dp_proto

#endif // WUJI_DP_PROTO_H
