// SPDX-License-Identifier: BSD-2-Clause-Patent
// The DisplayPort output's registers without the kernel: clocks, the combo PHY's DP half, AUX, EDID, link training, the video stream, and the
// display controller's second pipeline (CTL_1, DMA_0, LM_4, PP_4, INTF_0; for a picture in two halves DMA_1, LM_5, PP_5 and 3D merge 2 too; for one in four, always
// compressed, DMA_0 to 3, LM_2 to 5, PP_2 to 5 and DSC_2 to 5).
// WujiDp.cpp and work/t126/host include it as it is, each with its own registers underneath.
//
// Port of Opd2515Dp.cpp and of the DPO part of Opd2515DpuProbe.cpp (OPPO-Pad-Mini-macOS-Release, board/opd2515, BSD-2-Clause-Patent).
// Order, times and values are theirs. What is not (work/t126/progress.md says why): everything is undone from a journal, back to what was
// there; a clock's source is only changed once the PLL has locked, and nothing downstream is touched before the clock is seen to run; a
// video stream that is not ready, a flip and a stop that cannot be seen are errors. No WAS4783, no page tables.
//
// Never written: a DP interrupt enable (MDSS interrupt 12 shares its line with the built-in display's and has no handler), and anything of the
// built-in display (CTL_0, VIG_0 and 1, INTF_1).
//
// What an access needs, and what happens without it: the machine stops. GCC, then DISPCC, the MDSS domain, the DP controller behind its AUX
// clock, the PHY behind its domain and AUX clocks; P0 and INTF_0 only behind the pixel clock.
#ifndef WUJI_DP_HW_H
#define WUJI_DP_HW_H
#include <string.h>
#include "WujiDpProto.h"
#include "WujiPmicGlinkCore.h"

namespace wuji_dp {
using namespace wuji_dp_proto;

enum Win : uint8_t {GccUsb, GccPhy, GccDisp, Tcsr, Dispcc, Qmp, Dp, Mdss, Wins};
enum Mark : uint8_t {MarkPhy, MarkDp, MarkPll, MarkIntf, MarkSound, MarkClock, Marks};   // the first of its kind in a run, and each could stop the machine
// The includer's.
uint32_t rd(Win w, uint32_t off);
void wr(Win w, uint32_t off, uint32_t value);
void pause(uint32_t us);
bool stay(void);                                 // false: another connection than the one begun with, or somebody wants the output off
bool mark(Mark m);                               // the log line that says what comes next is on the disk
struct Out;
void untrained(const Out &o, const char *stage); // a try at training the link has failed: for the log

// What was there before, in the order it was changed. Stages: undo() takes the last one back. A field changed twice in a stage has one entry.
struct Undo {
    enum Kind : uint8_t {Field, Clock, Rcg};
    Win win;
    Kind kind;
    bool ratio;                                  // Rcg: with an M, N and D
    uint32_t off, mask, old, mnd[3];
};

struct Out {
    static constexpr unsigned kEntries = 512, kStages = 6, kSameRate = 3;   // tries at training before it goes on slower
    static uint32_t &phyBcrGen() { static uint32_t gen = 0u; return gen; }
    Undo entry[kEntries];
    uint32_t entries, from[kStages], stages;
    bool full;                                   // a change was not made, there was no room to remember it
    bool stuck;                                  // something could not be taken back or be seen to stop: nothing is touched from here on
    uint32_t wrong, wrongAt, wrongWas, wrongIs;  // read back after an undo, and not what it was
    const char *why;                             // the first error of this run
    uint32_t detail[3];

    bool reverse, four;
    bool releasedUsb3Bcr, releasedDpBcr;         // explicit BCR ownership (never blindly undo USB3_PHY_PRIM_BCR)
    uint32_t usb3BcrGen;
    DpcdCaps dpcd;
    EdidSummary edid;
    uint8_t dpcdRaw[16], edidRaw[256], status[8], mstCap;   // DPCD 0x21, bit 0: a dock that can split one link between screens
    uint32_t edidLen, tmdsMaxKhz, auxCtrl, auxXfers, auxError, auxIntr;
    int rate;                                    // index of kDpPllRates, of the link as trained
    uint8_t lanes, swing, pre, tps, tries;
    bool controller, linkClocks, pixelClock, ready;
    DpTimingMode mode;
    uint32_t lineNs;                             // of the mode
    bool twin;                                   // the stream comes in two halves, each from a pipe and a mixer of its own, two pixels at a time
    bool quad;                                   // with twin: in four, two for each half
    uint8_t slices;                              // of a line in the compressed stream, as many in each half; 0: it is not compressed
    uint8_t after;                               // 1: one pipe, just after two halves were tried (46); 2: and CTL_1 has something of the compressors' still to take (47)
    uint8_t big;                                 // the modes that only two halves show are the monitor's too. 1: up to 4K at 60 Hz, 2: what is more(), 4: and what is dense()
    uint32_t most;                               // kHz: more than that the MDP clock does not run at, for them; 0: that has not shown
    bool pipe, statusBit;                        // statusBit: INTF_0's status word is known to tell that it runs
    bool counted;                                // INTF_0 has been seen to count frames since it was started
    uint8_t bytes;                               // a pixel
    uint32_t frame, flips, next;                 // the frame counter at the last flip, and the page it asked for
    bool sounds;                                 // the link carries the DSP's sound: its clock must not go while the DSP's port is open
    bool selects;                                // and the display controller's audio source was asked for with it
    uint8_t takes[16], corrects[2];              // DPCD 0x60 and 0x90, what the monitor decompresses and corrects: only read for 47
    uint8_t stale[2];                            // and its DPCD 0x20f and 0x280 as that stream began: what is told there does not go
    uint32_t unflushed;                          // what CTL_1 had not taken yet of the last stop, as the pipeline came up

    bool fail(const char *what, uint32_t a = 0, uint32_t b = 0, uint32_t c = 0) {
        if (!why) { why = what; detail[0] = a; detail[1] = b; detail[2] = c; }
        return false;
    }

    // ---- the journal ----
    bool begin() {
        if (stages == kStages) return fail("journal");
        from[stages++] = entries;
        return true;
    }
    Undo *note(Win w, uint32_t off, uint32_t mask, uint32_t old, Undo::Kind kind = Undo::Field) {
        for (uint32_t i = stages ? from[stages - 1] : 0; i < entries; ++i) {
            Undo &u = entry[i];
            if (u.win != w || u.off != off) continue;
            u.old |= old & mask & ~u.mask;       // bits this entry did not have are still as they were
            u.mask |= mask;
            return &u;
        }
        if (entries == kEntries || !stages) { full = true; return nullptr; }
        entry[entries] = {w, kind, false, off, mask, old & mask, {}};
        return &entry[entries++];
    }
    void set(Win w, uint32_t off, uint32_t mask, uint32_t value) {
        const uint32_t was = rd(w, off);
        if (note(w, off, mask, was)) wr(w, off, (was & ~mask) | (value & mask));
    }
    void put(Win w, uint32_t off, uint32_t value) { set(w, off, ~0u, value); }
    static bool wait(Win w, uint32_t off, uint32_t mask, uint32_t want, uint32_t us, uint32_t step) {
        for (uint32_t t = 0;; t += step) {
            if ((rd(w, off) & mask) == want) return true;
            if (t >= us) return false;
            pause(step);
        }
    }
    bool clockOn(Win w, uint32_t cbcr) {
        const uint32_t was = rd(w, cbcr);
        if (!note(w, cbcr, kCbcrEnableBit, was, Undo::Clock)) return false;
        wr(w, cbcr, was | kCbcrEnableBit);
        return wait(w, cbcr, kCbcrClkOffBit, 0, 4000, 20);
    }
    static bool runs(uint32_t cbcr) { return pmic::clockRuns(rd(Dispcc, cbcr)); }
    // Source and dividers. The update can wait for the branch to be on, so whether it has happened is rcgTook()'s to say.
    bool rcg(uint32_t cmd, uint32_t mask, uint32_t cfg, const Pixel0Mnd *mnd) {
        const uint32_t was = rd(Dispcc, cmd + 4);
        Undo *u = note(Dispcc, cmd, ~0u, was, Undo::Rcg);   // once in a stage
        if (!u) return false;
        u->ratio = mnd;
        if (mnd) for (unsigned i = 0; i < 3; ++i) u->mnd[i] = rd(Dispcc, cmd + 8 + 4 * i);
        if (mnd && mnd->useMnd) {
            const uint32_t v[3] = {mnd->mReg, mnd->nReg, mnd->dReg};
            for (unsigned i = 0; i < 3; ++i) wr(Dispcc, cmd + 8 + 4 * i, (rd(Dispcc, cmd + 8 + 4 * i) & ~0xffffu) | v[i]);
        }
        wr(Dispcc, cmd + 4, (was & ~mask) | cfg);
        wr(Dispcc, cmd, rd(Dispcc, cmd) | kRcgCmdUpdate);
        (void)wait(Dispcc, cmd, kRcgCmdUpdate, 0, 1000, 10);
        return true;
    }
    static bool rcgTook(uint32_t cmd, uint32_t mask, uint32_t cfg) {
        return wait(Dispcc, cmd, kRcgCmdUpdate, 0, 2000, 10) && (rd(Dispcc, cmd + 4) & mask) == cfg;
    }
    void undoOne(const Undo &u) {
        uint32_t is;
        if (u.kind == Undo::Rcg) {
            if (u.ratio) for (unsigned i = 0; i < 3; ++i) wr(Dispcc, u.off + 8 + 4 * i, u.mnd[i]);
            // The branches are off by now, and an update waits for something to run: the root itself, as Linux' clk_rcg2_shared_disable has it. The
            // source of until now still runs.
            wr(Dispcc, u.off, rd(Dispcc, u.off) | kRcgCmdRootEnable);
            (void)wait(Dispcc, u.off, kRcgCmdRootOff, 0, 500, 1);
            wr(Dispcc, u.off + 4, u.old);
            wr(Dispcc, u.off, rd(Dispcc, u.off) | kRcgCmdUpdate);
            const bool took = wait(Dispcc, u.off, kRcgCmdUpdate, 0, 2000, 10);
            wr(Dispcc, u.off, rd(Dispcc, u.off) & ~kRcgCmdRootEnable);
            if (!took) { stuck = true; fail("a clock source does not go back", u.off); return; }
            is = rd(Dispcc, u.off + 4);
        } else {
            const uint32_t mask = u.mask;
            is = rd(u.win, u.off);
            if ((is & mask) != u.old) wr(u.win, u.off, (is & ~mask) | u.old);
            if (u.kind == Undo::Clock && !(u.old & kCbcrEnableBit) && !wait(u.win, u.off, kCbcrClkOffBit, kCbcrClkOffBit, 2000, 10)) {
                stuck = true;
                fail("a clock does not stop", u.off);
                return;
            }
            is = rd(u.win, u.off) & mask;
        }
        if (is == u.old || wrong++) return;
        wrongAt = static_cast<uint32_t>(u.win) << 24 | u.off;
        wrongWas = u.old;
        wrongIs = is;
    }
    // Back to where `stage` began. Consumers were changed after what feeds them, so they go first.
    void undo(uint32_t stage) {
        while (stages > stage && !stuck) {
            while (entries > from[stages - 1] && !stuck) undoOne(entry[--entries]);
            if (!stuck) --stages;
        }
    }

    // ---- power and clocks ----
    // The display must be on, which the caller sees to; here it is read again from the top.
    bool displayOn() {
        const uint32_t ahb = rd(GccDisp, kGccDispAhbCbcr & 0xfff);
        if (!pmic::clockRuns(ahb)) return fail("GCC display AHB clock off", ahb);
        const uint32_t gdscr = rd(Dispcc, kCcMdssGdsc), cfg = rd(Dispcc, kCcMdssGdsc + 4);
        if (pmic::domain(gdscr, cfg) || (gdscr & 1)) return fail("MDSS domain off", gdscr, cfg);   // bit 0: still on, but asked to go off
        const uint32_t cc = rd(Dispcc, kCcAhbCbcr);
        if (!pmic::clockRuns(cc)) return fail("DISPCC AHB clock off", cc);
        return runs(kCcMdpCbcr) || fail("MDP clock off", rd(Dispcc, kCcMdpCbcr));
    }
    // What the display controller's own clock runs at, read only: its source, the divider, and the PLL behind it. khz 0: these do not tell.
    struct MdpClock {uint32_t cmd, cfg, mode, opmode, l, alpha, user, khz;};
    enum : uint32_t {MdpRcg = 0x8164, Pll0 = 0, Pll1 = 0x1000, kMdpMostKhz = 650000};
    static MdpClock mdpClockNow() {
        MdpClock c = {};
        c.cmd = rd(Dispcc, MdpRcg);
        c.cfg = rd(Dispcc, MdpRcg + 4);
        const uint32_t from = c.cfg >> 8 & 7, div = c.cfg & 0x1f;
        uint64_t khz = from ? 0 : 19200;         // the crystal
        if (from == 1 || from == 4) {            // the main output of PLL0 or PLL1; another one's own divider is not known here
            const uint32_t pll = from == 1 ? Pll0 : Pll1;
            c.mode = rd(Dispcc, pll);
            c.opmode = rd(Dispcc, pll + 0x04);
            c.l = rd(Dispcc, pll + 0x10) & 0xffff;
            c.alpha = rd(Dispcc, pll + 0x14) & 0xffff;
            c.user = rd(Dispcc, pll + 0x18);
            // Locked, let out, not in reset, runs; and not all ones, which is no answer.
            if (c.mode != ~0u && c.user != ~0u && c.mode >> 31 && (c.mode & 5) == 5 && (c.opmode & 7) == 1 && (c.user & 1) && c.l) khz = 19200ull * c.l + (19200ull * c.alpha >> 16);
        }
        if (div > 1) khz = khz * 2 / (div + 1);
        // The source is off, a change is asked for or written and not asked for, or there is an M and N.
        if (!(c.cmd & (1u << 31 | 1u << 4 | 1)) && !(c.cfg & 3u << 12) && khz <= kMdpMostKhz) c.khz = static_cast<uint32_t>(khz);
        return c;
    }
    bool mdpClock(MdpClock &c) {                 // three times the same, a frame apart
        for (unsigned i = 0; i < 3; ++i) {
            if (i) pause(17000);
            if (!displayOn()) return false;
            const MdpClock was = c;
            c = mdpClockNow();
            if (i && memcmp(&was, &c, sizeof c)) return fail("the MDP clock is not the same twice", was.khz, c.khz, c.cfg);
        }
        return c.khz || fail("the MDP clock cannot be told", c.cmd, c.cfg, c.mode);
    }
    // Stage 1, first half: the AUX clock, the PHY's domain and clocks, and the lanes' shape. two lanes: the PHY's common part is not reset.
    bool phyOn(bool fourLanes, bool reversed) {
        reverse = reversed;
        four = fourLanes;
        if (!begin() || !displayOn()) return false;
        const uint32_t link = rd(Dispcc, kCcDptx0LinkCbcr), intf = rd(Dispcc, kCcDptx0LinkIntfCbcr), pixel = rd(Dispcc, kCcDptx0Pixel0Cbcr);
        if (!(link & intf & pixel & kCbcrClkOffBit)) return fail("the DP clocks are somebody else's", link, intf, pixel);
        const uint32_t linkCfg = rd(Dispcc, kCcDptx0LinkRcg + 4), pixelCfg = rd(Dispcc, kCcDptx0Pixel0Rcg + 4);
        if ((linkCfg | pixelCfg) & 0x700u) return fail("the DP clocks have a source already", linkCfg, pixelCfg);   // it could not be gone back to
        if (rd(Dispcc, kCcDptx0AuxRcg + 4) & 0x700u) {
            if (!rcg(kCcDptx0AuxRcg, ~0u, 0, nullptr) || !rcgTook(kCcDptx0AuxRcg, 0x371fu, 0)) return fail("AUX clock source");
        }
        if (!clockOn(Dispcc, kCcDptx0AuxCbcr)) return fail("AUX clock", rd(Dispcc, kCcDptx0AuxCbcr));

        /* Power on GCC_USB3_PHY_GDSC BEFORE releasing QMP combo PHY resets (matches Linux phy-qcom-qmp-combo). */
        const uint32_t at = kGccUsb3PhyGdsc & 0xfff, gdscr = rd(GccPhy, at), cfg = rd(GccPhy, at + 4);
        const pmic::Block domain = pmic::domain(gdscr, cfg);
        if ((domain && domain != pmic::BlockDomain) || (gdscr & 2)) return fail("PHY domain is not ours to hold", gdscr, cfg);
        if (domain || (gdscr & 1)) {             // OPPO's gives up here: its boot loader leaves the domain on
            set(GccPhy, at, 1, 0);
            if (!wait(GccPhy, at + 4, 1u << 16, 1u << 16, 2000, 10) || !wait(GccPhy, at, kGdscPwrOnBit, kGdscPwrOnBit, 2000, 10))
                return fail("PHY domain", rd(GccPhy, at), rd(GccPhy, at + 4));
        }
        /* TB323FU bootloader leaves GCC_USB3_PHY_PRIM_BCR (0x0) asserted when USB3 is unused.
         * Track BCR release explicitly with a generation counter rather than in the blind undo
         * journal so phyOff() NEVER re-asserts reset on an active or shared USB3 PHY. */
        releasedUsb3Bcr = false;
        releasedDpBcr = false;
        usb3BcrGen = 0u;
        const uint32_t resets[3] = {rd(GccPhy, 0x0), rd(GccPhy, 0x4), rd(GccPhy, 0x8)};   // USB3_PHY, USB3PHY_PHY, USB3_DP_PHY
        if (resets[1] & 1u) return fail("USB3PHY_PHY is held in reset", resets[0], resets[1], resets[2]);
        if (resets[0] & 1u) {
            wr(GccPhy, 0x0, resets[0] & ~1u);
            releasedUsb3Bcr = true;
            usb3BcrGen = __atomic_add_fetch(&phyBcrGen(), 1u, __ATOMIC_ACQ_REL);
        }
        if (resets[2] & 1u) {
            wr(GccPhy, 0x8, resets[2] & ~1u);
            releasedDpBcr = true;
        }
        if ((resets[0] | resets[2]) & 1u) {
            pause(20);
            const uint32_t after0 = rd(GccPhy, 0x0), after2 = rd(GccPhy, 0x8);
            if ((after0 | after2) & 1u) return fail("PHY reset did not release", after0, resets[1], after2);
        }
        set(Tcsr, kTcsrUsb3Clkref & 0xfff, 1, 1);
        if (!clockOn(GccUsb, kGccUsb3AuxCbcr & 0xfff)) return fail("PHY AUX clock", rd(GccUsb, kGccUsb3AuxCbcr & 0xfff));
        if (!clockOn(GccUsb, kGccUsb3ComAuxCbcr & 0xfff)) return fail("PHY common AUX clock", rd(GccUsb, kGccUsb3ComAuxCbcr & 0xfff));

        if (!mark(MarkPhy)) return fail("log");
        /* Observe live QMP USB3 mode bit (bit 0) directly: never reset common block if combo 2-lane OR USB3 is active. */
        const uint32_t curModeCtrl = rd(Qmp, kComPhyModeCtrl);
        const bool usb3Live = (curModeCtrl & 0x01u) != 0u;
        const QmpComPlan plan = planQmpComForDp(curModeCtrl, !four, reverse, usb3Live);
        put(Qmp, kComPwrDownCtrl, 0x01);
        if (plan.needComReset) {
            put(Qmp, kComResetOvrdCtrl, 0x0a);
            put(Qmp, kComPhyModeCtrl, plan.modeCtrl);
            wr(Qmp, kComSwReset, 0x01);
            put(Qmp, kComTypecCtrl, plan.typecCtrl);
            put(Qmp, kComSwiCtrl, 0x00);
            wr(Qmp, kComSwReset, 0x00);
            put(Qmp, kComResetOvrdCtrl, 0x00);
        } else {
            put(Qmp, kComTypecCtrl, plan.typecCtrl);
            put(Qmp, kComPhyModeCtrl, plan.modeCtrl);
            set(Qmp, kComResetOvrdCtrl, plan.resetOvrdMaskClear, 0);
        }
        return !full || fail("journal");
    }
    static void phyAuxAck() {
        wr(Qmp, kQmpOffDpPhy + kPhyAuxIntClear, 0x1f);
        wr(Qmp, kQmpOffDpPhy + kPhyAuxIntClear, 0x9f);
        wr(Qmp, kQmpOffDpPhy + kPhyAuxIntClear, 0x00);
    }
    void auxInit() {
        wr(Dp, kDpOffAux + kAuxTimeoutCount, 0xffff);
        wr(Dp, kDpOffAux + kAuxLimits, 0xffff);
        wr(Dp, kDpOffAux + kAuxCtrl, (auxCtrl & ~kAuxCtrlReset) | kAuxCtrlEnable);
    }
    // Stage 1, second half: the controller out of reset with AUX on, the PHY's AUX part powered.
    bool controllerOn() {
        if (!mark(MarkDp)) return fail("log");
        const uint32_t version = rd(Dp, kDpHwVersion), enables = (rd(Dp, kDpIntrStatus) & kDpIntrEnables1Mask) | (rd(Dp, kDpIntrStatus2) & kDpIntr2EnablesMask);
        if (!version || version == ~0u) return fail("DP controller does not answer", version);
        if (enables) return fail("DP interrupts are enabled", enables);
        auxCtrl = rd(Dp, kDpOffAux + kAuxCtrl);
        note(Dp, kDpOffAux + kAuxCtrl, ~0u, auxCtrl);
        note(Dp, kDpOffAux + kAuxTimeoutCount, ~0u, rd(Dp, kDpOffAux + kAuxTimeoutCount));
        note(Dp, kDpOffAux + kAuxLimits, ~0u, rd(Dp, kDpOffAux + kAuxLimits));
        controller = true;
        wr(Dp, kDpSwReset, 1);
        pause(1000);
        wr(Dp, kDpSwReset, 0);
        auxInit();
        wr(Dp, kDpPhyCtrl, 0x05);
        pause(1000);
        wr(Dp, kDpPhyCtrl, 0x00);

        put(Qmp, kQmpOffDpPhy + kPhyPdCtl, 0x67);
        put(Qmp, kQmpOffDpPll + kSerdesBiasEn, 0x17);
        for (uint32_t i = 0; i < 10; ++i) put(Qmp, kQmpOffDpPhy + kPhyAuxCfg0 + i * 4, kAuxCfgSettings[i]);
        put(Qmp, kQmpOffDpPhy + kPhyAuxIntMask, 0x1f);   // of the PHY towards the controller; the controller's own stay off
        phyAuxAck();
        pause(2000);
        return !full || fail("journal");
    }

    // ---- AUX ----
    static bool intr2(uint32_t bit, uint32_t ms) {
        for (uint32_t t = 0; t <= ms; ++t) {
            const uint32_t v = rd(Dp, kDpIntrStatus2);
            if (v & bit) { wr(Dp, kDpIntrStatus2, (bit << 1) | (v & kDpIntr2EnablesMask)); return true; }
            pause(1000);
        }
        return false;
    }
    static void auxAck() {
        (void)rd(Dp, kDpOffAux + kAuxPhyIntStatus);
        wr(Dp, kDpOffAux + kAuxPhyIntClear, 0x1f);
        wr(Dp, kDpOffAux + kAuxPhyIntClear, 0x9f);
        wr(Dp, kDpOffAux + kAuxPhyIntClear, 0x00);
        phyAuxAck();
    }
    // 0, or the interrupt status that says what went wrong (bit 31: no answer, bit 30: bytes out of order).
    uint32_t auxOnce(bool native, bool read, bool more, uint32_t addr, uint8_t *buf, uint32_t len) {
        uint32_t st = rd(Dp, kDpIntrStatus);
        if (st & kDpIntrStatus1Mask) wr(Dp, kDpIntrStatus, ((st & kDpIntrStatus1Mask) << 1) | (st & kDpIntrEnables1Mask));
        ++auxXfers;
        const uint8_t head[4] = {static_cast<uint8_t>(((addr >> 16) & 0x0f) | (read ? 0x10 : 0)), static_cast<uint8_t>(addr >> 8), static_cast<uint8_t>(addr),
                                 static_cast<uint8_t>(len - 1)};
        for (uint32_t i = 0; i < 4 + (read ? 0 : len); ++i)
            wr(Dp, kDpOffAux + kAuxData, static_cast<uint32_t>(i < 4 ? head[i] : buf[i - 4]) << 8 | (i ? 0 : 0x80000000u));
        wr(Dp, kDpOffAux + kAuxTransCtrl, 0);
        auxAck();
        wr(Dp, kDpOffAux + kAuxTransCtrl, buildDpAuxTransCtrl(native, read, more));
        uint32_t raw = 0;
        st = 0;
        for (uint32_t t = 0; t < 5000 && !st; ++t) {   // 50 ms
            raw = rd(Dp, kDpIntrStatus);
            st = raw & kDpIntrStatus1Mask;
            if (!st) pause(10);
        }
        auxIntr = raw;
        if (st) wr(Dp, kDpIntrStatus, (st << 1) | (raw & kDpIntrEnables1Mask));
        if (st & kDpIntrAuxError) auxAck();
        if (!st) return 1u << 31;
        if (st & ~kDpIntrAuxDone) return st;
        if (!read) return 0;
        wr(Dp, kDpOffAux + kAuxTransCtrl, rd(Dp, kDpOffAux + kAuxTransCtrl) & ~kAuxTransGo);
        wr(Dp, kDpOffAux + kAuxData, 0x80000001u);
        (void)rd(Dp, kDpOffAux + kAuxData);      // the reply command
        for (uint32_t i = 0; i < len; ++i) {
            const uint32_t v = rd(Dp, kDpOffAux + kAuxData);
            buf[i] = static_cast<uint8_t>(v >> 8);
            if (((v >> 16) & 0xff) != i) return 1u << 30;
        }
        return 0;
    }
    uint32_t aux(bool native, bool read, bool more, uint32_t addr, uint8_t *buf, uint32_t len, uint32_t tries) {
        uint32_t error = 1u << 31;
        for (uint32_t i = 0; i < tries && stay(); ++i) {
            error = auxOnce(native, read, more, addr, buf, len);
            if (!error || !(error & (kDpIntrRetryMask | 1u << 31))) break;
            pause(600);
        }
        auxError = error;
        return error;
    }
    uint32_t dpcdRead(uint32_t addr, uint8_t *to, uint32_t len, uint32_t tries = 8) { return aux(true, true, false, addr, to, len, tries); }
    uint32_t dpcdWrite(uint32_t addr, const uint8_t *data, uint32_t len) {
        uint8_t copy[16];
        memcpy(copy, data, len);
        return aux(true, false, false, addr, copy, len, 8);
    }
    uint32_t dpcdWrite(uint32_t addr, uint8_t value) { return dpcdWrite(addr, &value, 1); }
    bool edidBlock(uint8_t offset, uint8_t *to) {
        bool good = !aux(false, false, true, 0x50, &offset, 1, 8);
        for (uint32_t i = 0; good && i < 8; ++i) good = !aux(false, true, i < 7, 0x50, to + i * 16, 16, 8);
        return good;
    }
    // The first block of the second pair. This controller may end the transfer after any read, and with it the segment is 0 again: each read has its own.
    bool edidThird(uint8_t *to, uint8_t from) {   // 128: the second
        for (uint8_t i = 0, segment = 1; i < 128; i = static_cast<uint8_t>(i + 16)) {
            uint8_t at = from + i;
            if (aux(false, false, true, 0x30, &segment, 1, 8) || aux(false, false, true, 0x50, &at, 1, 8) || aux(false, true, false, 0x50, to + i, 16, 8)) return false;
        }
        return true;
    }
    // Who is there: DPCD and EDID.
    bool identify(bool two = false, bool compressed = false) {   // two: for two halves, also without `big`
        dpcd = {};
        edid = {};
        edidLen = tmdsMaxKhz = 0;
        uint8_t first = 0, branch[4] = {}, extended[16] = {};
        (void)dpcdRead(0x00102, &first, 1, 16);
        if (dpcdRead(0x00000, dpcdRaw, 16, 16)) return fail("DPCD", auxError, auxIntr);
        dpcd = parseDpcdCaps(dpcdRaw);
        if (dpcd.extCapsPresent && !dpcdRead(0x02200, extended, 16)) {
            const DpcdCaps e = parseDpcdCaps(extended);
            if (e.valid) dpcd = e;
        }
        if (!dpcd.valid) return fail("DPCD makes no sense", dpcdRaw[0], dpcdRaw[1], dpcdRaw[2]);
        (void)dpcdRead(0x00200, status, 8);
        if (dpcdRead(0x00021, &mstCap, 1, 2)) mstCap = 0xff;
        // An HDMI or DVI adapter says how fast its TMDS side can go.
        if ((dpcd.raw[5] & 1) && !dpcdRead(0x00080, branch, 4, 6) && (dpcd.raw[5] & 0x10) && ((branch[0] & 7) == 2 || (branch[0] & 7) == 3))
            tmdsMaxKhz = branch[1] * 2500u;
        if (!edidBlock(0, edidRaw)) return fail("EDID", auxError, auxIntr);
        edidLen = 128;
        for (unsigned i = 0; edidRaw[126] && edidLen == 128 && i < (big ? 3u : 1u); ++i)   // read badly once, the larger modes would be missing until the next light
            if (edidBlock(0x80, edidRaw + 128) && edidBlockChecksumOk(edidRaw + 128)) edidLen = 256;
        parseEdidInto(edidRaw, edidLen, &edid, two || big);
        uint8_t third[128];
        compressed = compressed || (big & 4);
        if (compressed && (dpcdRead(0x00060, takes, 16) || dpcdRead(0x00090, corrects, 2))) memset(takes, 0, 16);   // what does not say so does not do it
        if ((big & 2) || compressed) {           // what is more() says so in DisplayID, often in the third block
            if (edidLen == 256) parseDisplayIdInto(edidRaw + 128, &edid);
            for (edid.block = 2; edid.block <= edidRaw[126] && edid.block < 4; ++edid.block) {   // the fourth only for 47 and what is dense(), which may light what they find there
                bool read = false;
                for (unsigned i = 0; (edid.block == 2 || compressed) && !read && i < 3; ++i) read = edidThird(third, edid.block == 2 ? 0 : 128) && edidBlockChecksumOk(third);
                if (read) parseDisplayIdInto(third, &edid);
                else edidStranger(&edid, 0xff);
            }
        }
        // Four pixels go at a time, and not every blanking is a multiple of that: up to three less behind the picture, 0.08 % faster, as macOS is told, too.
        for (uint32_t i = 0; (big & 4) && i < edid.modeCount; ++i)
            if (DpTimingMode &m = edid.modes[i]; dense(m) && m.hbp > 3) m.hbp = static_cast<uint16_t>(m.hbp - ((m.hfp + m.hbp) & 3));
        const uint8_t unread = static_cast<uint8_t>(edidRaw[126] + 1 - edidLen / 128);   // macOS is given what was read, and told of no more
        edidRaw[126] = static_cast<uint8_t>(edidRaw[126] - unread);
        edidRaw[127] = static_cast<uint8_t>(edidRaw[127] + unread);
        return (edid.valid && edid.modeCount) || fail("EDID makes no sense", edid.valid, edid.modeCount);
    }

    // ---- the link ----
    void levels(uint8_t bw, uint8_t s, uint8_t p) {
        uint8_t v = 0, x = 0;
        if (!lookupTxSwingPre(bw, s, p, &v, &x)) return;
        for (uint32_t tx = kQmpOffDpTx0; tx <= kQmpOffDpTx1; tx += kQmpOffDpTx1 - kQmpOffDpTx0) {
            put(Qmp, tx + kTxDrvLvl, v);
            put(Qmp, tx + kTxEmpPost1Lvl, x);
        }
    }
    // The PLL and the transmitters. In the stage the caller has begun; again and again in the same one.
    bool pllOn(int index, uint8_t n) {
        const DpPllRateCfg &r = kDpPllRates[index];
        const uint32_t pll = kQmpOffDpPll, phy = kQmpOffDpPhy;
        for (const RegVal8 &v : kSerdesComCommon) put(Qmp, pll + v.off, v.val);
        put(Qmp, pll + 0x03c, r.hsclkSel1);
        put(Qmp, pll + 0x088, r.decStart);
        put(Qmp, pll + 0x090, r.frac1);
        put(Qmp, pll + 0x094, r.frac2);
        put(Qmp, pll + 0x098, r.frac3);
        put(Qmp, pll + 0x080, r.lockCmp1);
        put(Qmp, pll + 0x084, r.lockCmp2);
        put(Qmp, pll + 0x120, r.lockCmpEn);
        put(Qmp, pll + 0x058, r.vcocal1);
        put(Qmp, pll + 0x05c, r.vcocal2);
        for (uint32_t tx = kQmpOffDpTx0; tx <= kQmpOffDpTx1; tx += kQmpOffDpTx1 - kQmpOffDpTx0) {
            for (const RegVal8 &v : kDpTxInitTbl) put(Qmp, tx + v.off, v.val);
            put(Qmp, tx + kTxDrvLvl, 0x2a);
            put(Qmp, tx + kTxEmpPost1Lvl, 0x20);
        }
        levels(r.bwCode, 0, 0);

        put(Qmp, phy + kPhyCfg1, 0x0f);
        put(Qmp, phy + kPhyPdCtl, dpPhyPdCtl(n, reverse));
        put(Qmp, phy + kPhyMode, dpPhyModeReg(reverse));
        put(Qmp, phy + kPhyAuxCfg0 + 4, 0x13);
        put(Qmp, phy + kPhyAuxCfg0 + 8, 0xa4);
        put(Qmp, phy + kPhyTx01LaneCtl, 0x05);
        put(Qmp, phy + kPhyTx23LaneCtl, 0x05);
        put(Qmp, phy + kPhyVcoDiv, r.phyVcoDiv);
        put(Qmp, phy + kPhySpare0, dpPhySpare0(n, reverse));
        put(Qmp, phy + kPhyCfg, 0x01);
        if (full) return fail("journal");
        wr(Qmp, phy + kPhyCfg, 0x05);
        wr(Qmp, phy + kPhyCfg, 0x01);
        wr(Qmp, phy + kPhyCfg, 0x09);
        wr(Qmp, pll + kSerdesResetsmCtrl, 0x20);
        const bool ready0 = wait(Qmp, pll + kSerdesCReadyStatus, 1, 1, 10000, 200);
        const bool locked = wait(Qmp, pll + kSerdesCmnStatus, 3, 3, 10000, 200);
        wr(Qmp, phy + kPhyCfg, 0x19);
        const bool ready1 = wait(Qmp, phy + kPhyStatus, 3, 3, 10000, 200);

        uint8_t b0 = 0, b1 = 0, d0 = 0, d1 = 0;
        dpTxLaneBiasAndDrvr(n, reverse, &b0, &b1, &d0, &d1);
        put(Qmp, kQmpOffDpTx0 + kTxHighzDrvrEn, d0);
        put(Qmp, kQmpOffDpTx0 + kTxTransceiverBias, b0);
        put(Qmp, kQmpOffDpTx1 + kTxHighzDrvrEn, d1);
        put(Qmp, kQmpOffDpTx1 + kTxTransceiverBias, b1);
        wr(Qmp, phy + kPhyCfg, 0x18);
        pause(2000);
        wr(Qmp, phy + kPhyCfg, 0x19);
        const bool ready2 = wait(Qmp, phy + kPhyStatus, 2, 2, 10000, 200);
        put(Qmp, kQmpOffDpTx0 + kTxLanePol, 0x0a);
        put(Qmp, kQmpOffDpTx1 + kTxLanePol, 0x0a);
        levels(r.bwCode, 0, 0);
        if (ready0 && locked && ready1 && ready2) return true;
        return fail("PLL does not lock", static_cast<uint32_t>(index) << 8 | n, rd(Qmp, pll + kSerdesCReadyStatus) << 16 | rd(Qmp, pll + kSerdesCmnStatus),
                    rd(Qmp, phy + kPhyStatus));
    }
    void pllOff() { wr(Qmp, kQmpOffDpPhy + kPhyPdCtl, 0x02); pause(20000); }
    // A stage of its own, on a PLL that has locked. Off with undo().
    bool linkClocksOn() {
        if (!mark(MarkPll)) return fail("log");
        if (!begin()) return false;
        if (!rcg(kCcDptx0LinkRcg, 0x371f, 1u << 8 | 1, nullptr)) return fail("journal");
        const bool a = clockOn(Dispcc, kCcDptx0LinkCbcr), b = clockOn(Dispcc, kCcDptx0LinkIntfCbcr);
        if (a && b && rcgTook(kCcDptx0LinkRcg, 0x371f, 1u << 8 | 1)) return linkClocks = true;
        return fail("link clock", rd(Dispcc, kCcDptx0LinkRcg), rd(Dispcc, kCcDptx0LinkCbcr), rd(Dispcc, kCcDptx0LinkIntfCbcr));
    }
    static bool pattern(uint32_t n) {            // 1 to 4: TPS
        wr(Dp, kDpOffLink + kLinkStateCtrl, 0);
        wr(Dp, kDpOffLink + kLinkStateCtrl, 1u << (n - 1));
        return wait(Dp, kDpOffLink + kLinkMainlinkReady, 1u << (n + 2), 1u << (n + 2), 10000, 200);
    }
    void applyLevels() {
        levels(kDpPllRates[rate].bwCode, swing, pre);
        uint8_t b[4];
        memset(b, dpEncodeTrainLaneByte(swing, pre), sizeof b);
        (void)dpcdWrite(0x00103, b, lanes);
    }
    // 0, 1: clock recovery failed, 2: equalization failed.
    int trainOnce(uint8_t st[6]) {
        const uint8_t interval = dpcd.raw[14] & 0x7f;
        const uint32_t equalizeMs = interval ? interval < 4 ? interval * 4u : 16u : 1u;
        if (!pattern(1)) return 1;
        (void)dpcdWrite(0x00102, 0x21);
        swing = pre = 0;
        applyLevels();
        uint8_t last = 0;
        bool locked = false;
        for (uint32_t i = 0, same = 0; i < 16 && !locked; ++i) {
            pause(100);
            if (dpcdRead(0x00202, st, 6)) return 1;
            if ((locked = dpCrOk(st, lanes))) break;
            if (swing >= 3) return 1;
            dpAdjustLevels(st, lanes, &swing, &pre);
            if (swing != last) { last = swing; same = 0; }
            else if (++same >= 4) return 1;
            applyLevels();
        }
        if (!locked) return 1;
        tps = dpcd.tps4Supported ? 4 : dpcd.tps3Supported ? 3 : 2;
        if (!pattern(tps)) return 2;
        (void)dpcdWrite(0x00102, tps == 4 ? 0x07 : tps == 3 ? 0x23 : 0x22);
        for (uint32_t i = 0; i < 6; ++i) {
            pause(equalizeMs * 1000);
            if (dpcdRead(0x00202, st, 6)) return 2;
            if (dpEqOk(st, lanes)) return 0;
            dpAdjustLevels(st, lanes, &swing, &pre);
            applyLevels();
        }
        return 2;
    }
    // Stage 2 (PLL) and 3 (link clocks): the link at the lowest rate that carries the mode, down from there when it does not train three times.
    // The same rate again first, after a pause that grows: a dock that has just been left does not take the first training (T126h), and less than
    // this rate does not carry the mode. As amdgpu does (link_dp_training.c, perform_link_training_with_retries: 50 ms, 50 more each time); i915
    // has a second try at the same rate too (intel_dp_link_training.c, seq_train_failures).
    bool train(int start, int most, uint8_t n, bool compressed = false) {   // compressed: with error correction, and at this rate with so many lanes or not at all
        rate = start;
        lanes = n;
        (void)dpcdWrite(0x00600, 0x01);          // the sink awake
        if (compressed && dpcdWrite(0x00120, 0x01)) return fail("the monitor does not take error correction", auxError);
        if (compressed) (void)dpcdWrite(0x00280, 0x03);   // what it has seen before: it stays until the source takes it away, and i915 does that here, not right before the correction begins (intel_dp_sink_set_fec_ready)
        if (!begin()) return false;
        const uint32_t stage = stages;
        unsigned same = 0;                       // failed at this rate, with so many lanes
        for (tries = 1; tries <= 4 * kSameRate; ++tries) {
            if (tries > 1) {
                wr(Dp, kDpOffLink + kLinkMainlinkCtrl, rd(Dp, kDpOffLink + kLinkMainlinkCtrl) & ~1u);
                undo(stage);
                linkClocks = false;
                if (stuck) return false;
                pllOff();
            }
            if (!stay()) return fail("gone");
            if (!pllOn(rate, lanes) || !linkClocksOn()) return false;
            wr(Dp, kDpOffLink + kLinkStateCtrl, 0);
            wr(Dp, kDpOffLink + kLinkMainlinkCtrl, 0);
            wr(Dp, kDpOffLink + kLinkMainlinkCtrl, 2);
            pause(100);
            wr(Dp, kDpOffLink + kLinkMainlinkCtrl, 0);
            wr(Dp, kDpOffLink + kLinkMainlinkCtrl, 1u | 0x02000000u);
            wr(Dp, kDpOffLink + kLinkMainlinkLevels, compressed ? 0x0a05 : 0x0a08);
            const bool alternate = dpcd.raw[13] & 1;   // eDP's scrambler seed
            wr(Dp, kDpOffLink + kLinkConfigCtrl, 2u << 13 | (lanes - 1u) << 4 | 0x107u | (dpcd.enhancedFrame ? 0x40u : 0) | (alternate ? 0x400u : 0));
            wr(Dp, kDpOffLink + kLinkLaneMap, 0xe4);
            (void)dpcdWrite(0x00101, static_cast<uint8_t>(lanes | (dpcd.enhancedFrame ? 0x80 : 0)));
            (void)dpcdWrite(0x00100, kDpPllRates[rate].bwCode);
            const uint8_t spread[2] = {static_cast<uint8_t>(dpcd.downspread ? 0x10 : 0), 0x01};
            (void)dpcdWrite(0x00107, spread, 2);
            if (alternate) (void)dpcdWrite(0x0010a, 0x01);
            uint8_t st[6] = {};
            const int stopped = trainOnce(st);
            const uint32_t heard = auxError;   // of reading the status, not of what follows
            wr(Dp, kDpOffLink + kLinkStateCtrl, 0);
            (void)dpcdWrite(0x00102, 0x00);
            memcpy(status + 2, st, 6);
            if (!stopped) return true;
            const char *at = stopped == 1 ? "clock recovery" : "equalization";
            if (!stay()) return fail("gone");
            auxError = heard;
            untrained(*this, at);
            if (++same < kSameRate) { pause(same * 50000); continue; }
            same = 0;
            if (compressed || !dpTrainFallback(stopped == 2, st, &rate, most, &lanes))
                return fail(at, st[0] | st[1] * 0x100u | st[2] * 0x10000u, static_cast<uint32_t>(rate) << 8 | lanes);
            pause(2000);
        }
        return fail("training", static_cast<uint32_t>(rate) << 8 | lanes);
    }
    // What the sink says of the link now; also after an HPD interrupt, which it answers.
    bool linkGood() {
        uint8_t st[8] = {};
        if (dpcdRead(0x00200, st, 8)) return fail("link status", auxError);
        memcpy(status, st, 8);
        if (st[1]) (void)dpcdWrite(0x00201, st[1]);
        return dpEqOk(st + 2, lanes) || fail("link lost", st[2] | st[3] * 0x100u | st[4] * 0x10000u);
    }

    // ---- the stream ----
    static uint32_t htotal(const DpTimingMode &m) { return static_cast<uint32_t>(m.hdisplay) + m.hfp + m.hsync + m.hbp; }
    static uint32_t vtotal(const DpTimingMode &m) { return static_cast<uint32_t>(m.vdisplay) + m.vfp + m.vsync + m.vbp; }
    void testPattern(bool on) {
        wr(Dp, kDpOffP0 + kP0TpgMainCtrl, on ? 0x100 : 0);
        if (on) wr(Dp, kDpOffP0 + kP0TpgCfgCtrl, 0x05);
        wr(Dp, kDpOffP0 + kP0BistEn, on);
        wr(Dp, kDpOffP0 + kP0TimingEngineEn, on);
    }
    bool readies(uint32_t ms) {
        const bool seen = intr2(kDpIntr2ReadyVideo, ms), is = wait(Dp, kDpOffLink + kLinkMainlinkReady, 1, 1, 10000, 200);
        return ready = seen || is;
    }
    bool video(uint32_t ms) {
        if (!slices) wr(Dp, kDpOffLink + kLinkStateCtrl, 0x80);   // compress() has
        return readies(ms) || fail("the video is not ready", rd(Dp, kDpOffLink + kLinkMainlinkReady));
    }
    // Stage 4: the pixel clock, the mode's numbers, and the controller's own test pattern. Two pipes, or four: the clock carries `pack` pixels, two or, compressed in so
    // many slices, four; the numbers the monitor gets stay the mode's own; and no test pattern, whose blanking the controller does not halve: the first
    // picture is pipeOn()'s.
    bool stream(const DpTimingMode &m, bool) = delete;   // which would be one pipe
    bool stream(const DpTimingMode &m, unsigned pipes = 1, unsigned pack = 1, unsigned inSlices = 0) {
        const bool two = pipes > 1;
        if (two && ((m.hdisplay & (2 * pack - 1)) || (m.hsync & (pack - 1)) || ((m.hfp + m.hbp) & (pack - 1)))) return fail("a line that cannot be halved", m.hdisplay, m.hsync, m.hfp + m.hbp);
        const DpPllRateCfg &r = kDpPllRates[rate];
        const Pixel0Mnd mnd = solvePixel0Mnd(m.pclkKhz / pack, r.vcoDivKhz);
        const uint32_t cfg = 2u << 8 | (mnd.useMnd ? 0x2000u : 0);
        if (!begin()) return false;
        // The divider too (OPPO's leaves what it finds): any but 0 and 1 would halve the clock and worse.
        if (!rcg(kCcDptx0Pixel0Rcg, 0x371f, cfg, &mnd)) return fail("journal");
        if (!clockOn(Dispcc, kCcDptx0Pixel0Cbcr) || !rcgTook(kCcDptx0Pixel0Rcg, 0x371f, cfg))
            return fail("pixel clock", rd(Dispcc, kCcDptx0Pixel0Rcg), rd(Dispcc, kCcDptx0Pixel0Cbcr));
        pixelClock = true;
        mode = m;
        twin = two;
        quad = pipes == 4;
        slices = static_cast<uint8_t>(inSlices);
        const DpTuResult tu = quad ? calcDscTu(m, rate, slices) : slices ? *dpDscTu(m) : calcDpTu(m, r.bwCode, lanes);
        uint32_t mvid = 0, nvid = 0;
        computeDpMvidNvid(mnd.m, mnd.n, r.bwCode, two, &mvid, &nvid);
        if (pack == 4) mvid *= 2;                // that was for two
        const uint32_t ht = htotal(m), vt = vtotal(m), hss = static_cast<uint32_t>(m.hdisplay) + m.hfp, vss = static_cast<uint32_t>(m.vdisplay) + m.vfp;
        lineNs = static_cast<uint32_t>(ht * 1000000ull / m.pclkKhz);
        const uint32_t l = kDpOffLink, p = kDpOffP0;
        wr(Dp, l + kLinkMainlinkCtrl, rd(Dp, l + kLinkMainlinkCtrl) | 3u << 23);
        wr(Dp, l + kLinkMisc0, (rd(Dp, l + kLinkMisc0) & ~0xe0u) | 0x21);
        wr(Dp, l + kLinkTotalHorVer, vt << 16 | ht);
        wr(Dp, l + kLinkStartHorVer, (vt - vss) << 16 | (ht - hss));
        wr(Dp, l + kLinkSyncWidthPol, (m.vsyncNeg ? 1u << 31 : 0) | static_cast<uint32_t>(m.vsync) << 16 | (m.hsyncNeg ? 1u << 15 : 0) | m.hsync);
        wr(Dp, l + kLinkActiveHorVer, static_cast<uint32_t>(m.vdisplay) << 16 | m.hdisplay);
        wr(Dp, p + kP0IntfConfig, (rd(Dp, p + kP0IntfConfig) & ~0x10u) | (two ? 0x10 : 0));
        wr(Dp, l + kLinkMvid, mvid);
        wr(Dp, l + kLinkNvid, nvid);
        wr(Dp, p + kP0CompressionDto, slices ? 0x00030209 : 0);   // a third of the bits, two thirds of the beats
        if (slices) {                            // the parameter set and what announces it: sent by compress()
            wr(Dp, p + kP0DscBeats, m.hdisplay / kBeat - 1);
            wr(Dp, p + kP0DscBeats + 4, 0);      // one stream
            for (uint32_t i = 0; i < 2; ++i) wr(Dp, l + kLinkPps + 4 * i, kDscPpsHeader[i]);
            for (uint32_t i = 0; i < 6; ++i) wr(Dp, l + kLinkPps + 0x08 + 4 * i, slices == 8 && i < 2 ? kDscPpsParity8[i] : kDscPpsParity[i]);
            for (uint32_t i = 0; i < 22; ++i) wr(Dp, l + kLinkPps + 0x24 + 4 * i, slices == 8 && i - 3 < 5 ? kDscPps8[i - 3] : kDscPps[i]);
            wr(Dp, l + kLinkDsc, static_cast<uint32_t>(m.hdisplay / slices) << 16 | 10u << 10 | (slices - 1u) << 5 | 1);   // bytes of a slice's line, which three divides
        }
        wr(Dp, l + kLinkValidBoundary, tu.validBoundary);
        wr(Dp, l + kLinkTu, tu.tuReg);
        wr(Dp, l + kLinkValidBoundary2, tu.validBoundary2);

        const uint32_t vstart = (vt - vss) * ht + (ht - hss), vend = (vt - (vss - m.vdisplay)) * ht - 1 - (hss - m.hdisplay);
        wr(Dp, p + kP0HsyncCtl, ht << 16 | m.hsync);
        wr(Dp, p + kP0VsyncPeriodF0, vt * ht);
        wr(Dp, p + kP0VsyncPulseF0, static_cast<uint32_t>(m.vsync) * ht);
        wr(Dp, p + kP0VsyncPeriodF1, 0);
        wr(Dp, p + kP0VsyncPulseF1, 0);
        wr(Dp, p + kP0DisplayHctl, (ht - (hss - m.hdisplay) - 1) << 16 | (ht - hss));
        wr(Dp, p + kP0ActiveHctl, 0);
        wr(Dp, p + kP0DisplayVStartF0, vstart);
        wr(Dp, p + kP0DisplayVEndF0, vend);
        for (uint32_t o = 0x30; o <= 0x48; o += 4) if (o != kP0DisplayVEndF0) wr(Dp, p + o, 0);
        wr(Dp, p + kP0HsyncSkew, 0);
        if (two) return true;
        testPattern(true);
        return video(200);
    }
    // On a stream that is set up, before INTF_0 gives it anything, in the order of Android's driver: the link says that video comes, error correction, as the
    // monitor sees it or not (that is for whoever looks at the picture), decompression, and the parameter set only once the monitor has said yes to that:
    // before, it takes none. READY may not come without INTF_0, so it is asked for again after that.
    bool compress() {
        const uint32_t l = kDpOffLink;
        wr(Dp, l + kLinkStateCtrl, 0x80);
        (void)readies(100);
        (void)dpcdWrite(0x0020f, 0x07);          // what there was before counts for nothing: written back it goes
        for (uint32_t i = 0; i < 2; ++i) {
            if (dpcdRead(i ? 0x00280 : 0x0020f, stale + i, 1)) stale[i] = 0xff;
        }
        uint8_t seen = 0;
        for (uint32_t i = 0; i < 3 && !(seen & ~stale[1] & 1); ++i) {
            wr(Dp, l + kLinkMainlinkCtrl, rd(Dp, l + kLinkMainlinkCtrl) | 0x03c01000);
            pause(950);
            if (dpcdRead(0x00280, &seen, 1, 1)) seen = 0;
        }
        if (dpcdWrite(0x00160, 0x01)) return fail("the monitor does not take a compressed stream", auxError);
        wr(Dp, l + kLinkSdpFlush, (rd(Dp, l + kLinkSdpFlush) & ~4u) | 1);
        testPattern(false);
        wr(Dp, kDpOffP0 + kP0TimingEngineEn, 0x100);   // of a compressed stream: testPattern() has it 0 again on the way down
        return true;
    }
    // Read without its clock, the display controller or INTF_0 may stop the machine: asked before each reading of a compressed picture and before its way down. Of any
    // other nothing more is read than ever.
    bool readable() { return !slices || (displayOn() && (runs(kCcDptx0Pixel0Cbcr) || fail("pixel clock off", rd(Dispcc, kCcDptx0Pixel0Cbcr)))); }
    // Without them a write to the controller's link part may stop the machine: asked anew before the way down.
    bool linkRuns() const { return linkClocks && runs(kCcDptx0LinkCbcr) && runs(kCcDptx0LinkIntfCbcr); }
    // Back to where stage 1 left it: the link quiet, the pixel and link clocks at their old source, then the PLL. Also halfway up.
    void linkOff() {
        if (stuck || !controller || stages < 2) return;
        if (linkClocks) {
            if (pixelClock && runs(kCcDptx0Pixel0Cbcr)) testPattern(false);
            if (linkRuns()) {
                const uint32_t l = kDpOffLink;
                wr(Dp, l + kLinkStateCtrl, 0x100);
                (void)intr2(kDpIntr2IdleSent, 30);
                wr(Dp, l + kLinkStateCtrl, 0);
                wr(Dp, l + kLinkMainlinkCtrl, 0);
                wr(Dp, l + kLinkMainlinkCtrl, 2);
                pause(200);
                wr(Dp, l + kLinkMainlinkCtrl, 0);
            }
            wr(Dp, kDpSwReset, 1);
            pause(1000);
            wr(Dp, kDpSwReset, 0);
            auxInit();
        }
        undo(1);
        if (!stuck) linkClocks = pixelClock = ready = false;
    }
    // Everything back as it was found. The last part is the PHY's.
    void quietOff() {
        if (stages > 4 && !readable()) stuck = true;   // nobody can tell whether INTF_0 stops, and the pipeline cannot be given back
        if (pipe) pipeOff();
        linkOff();
    }
    void phyOff() {
        /* Observe USB3 mode bit BEFORE undo(0) turns off QMP AUX clocks; default conservative (true). */
        bool usb3ActiveNow = true;
        if (!stuck && stages > 0 &&
            pmic::clockRuns(rd(GccUsb, kGccUsb3AuxCbcr & 0xfff)) &&
            pmic::clockRuns(rd(GccUsb, kGccUsb3ComAuxCbcr & 0xfff))) {
            usb3ActiveNow = (rd(Qmp, kComPhyModeCtrl) & 0x01u) != 0u;
        }
        undo(0);
        if (releasedDpBcr) {
            const uint32_t v = rd(GccPhy, 0x8);
            if (!(v & 1u)) wr(GccPhy, 0x8, v | 1u);
            releasedDpBcr = false;
        }
        /* Re-assert GCC_USB3_PHY_PRIM_BCR ONLY when we released it in 4-lane DP-only mode,
         * USB3 is confirmed inactive, and ownership generation still matches. */
        if (releasedUsb3Bcr) {
            const bool genMatch = (usb3BcrGen != 0u) &&
                                  (usb3BcrGen == __atomic_load_n(&phyBcrGen(), __ATOMIC_ACQUIRE));
            if (four && !usb3ActiveNow && genMatch) {
                const uint32_t v = rd(GccPhy, 0x0);
                if (!(v & 1u)) wr(GccPhy, 0x0, v | 1u);
            }
            releasedUsb3Bcr = false;
            usb3BcrGen = 0u;
        }
        if (!stuck) controller = false;
    }
    void off() { quietOff(); phyOff(); }

    // ---- the second pipeline ----
    enum : uint32_t {Top = 0x1014, TopClear = 0x1018, Underrun = 1u << 24, Ctl0 = 0x20000, Ctl1 = 0x21000, Vig0 = 0x2c000, Dma0 = 0x98000, Rec0 = 0x99000,
                     Lm4 = 0x124000, Intf0 = 0x18e000, IntfFrame = 0xac, IntfLine = 0xb0, IntfStatus = 0x26c, Flush = 0x18, Address = 0x4c, Fetched = 0x64,
                     FlushDma0 = 1u << 11, FlushDma1 = 1u << 12, FlushAll = 1u << 11 | 1u << 10 | 1u << 17 | 1u << 31, Dpu = 0xd0000000,
                     // The right half's: DMA_1 and LM_5, the same registers so much further on; and what puts the halves side by side, 3D merge 2.
                     NextPipe = 0x9000, NextLm = 0x8000, Merge = 0x166000, FlushTwin = FlushAll | FlushDma1 | 1u << 20 | 1u << 23, kTwinKhz = 278000,
                     // Compressed, in place of the merge: DSC_4 and 5, a common part, two encoders and what binds each of them to its ping-pong, PP_4 or 5.
                     Dsc = 0x186000, Pp4 = 0x129000, FlushDsc = (FlushTwin & ~(1u << 23)) | 1u << 22,
                     // In four: DMA_2 and 3, LM_2 and 3 as well, and DSC_2 and 3 so far before the others; they come first in the line.
                     NextDsc = 0x2000, FlushDma23 = 3u << 24, FlushQuad = FlushDsc | FlushDma23 | 3u << 8, FlushAny = FlushTwin | FlushQuad};
    unsigned pipes() const { return quad ? 4 : twin ? 2 : 1; }
    uint32_t flushAll() const { return quad ? FlushQuad : slices ? FlushDsc : twin ? FlushTwin : FlushAll; }
    // What the MDP clock has to be for two halves of the mode: half its pixels and 5 % more, as Android's driver has it, and never less than for the first
    // monitor this was worked out for. For four pipes a quarter.
    static uint32_t twinKhz(const DpTimingMode &m) { const uint32_t khz = static_cast<uint32_t>(m.pclkKhz * 105ull / (dense(m) ? 400 : 200)); return khz > kTwinKhz ? khz : kTwinKhz; }
    // What the MDP clock has to be for any one mode: for one mixer its own pixel clock and 5 % more, as each half of two; two halves and four pipes keep
    // twinKhz()'s numbers and floor. A single mixer under 337000 kHz (1440p at 75 Hz asks 319462) keeps the boot loader's rate; anything above it
    // (1080p at 144 Hz asks 359625) goes through the same raise-and-verify path as two halves in clocked().
    static uint32_t mdpKhz(const DpTimingMode &m) { return halved(m) ? twinKhz(m) : static_cast<uint32_t>(static_cast<uint64_t>(m.pclkKhz) * 105ull / 100ull); }
    // Whether the second pipeline is free. INTF_0 is not read here, its clock may be off.
    bool pipeFree() {
        const uint32_t version = rd(Mdss, 0);
        if (version != Dpu) return fail("display controller version", version);
        for (uint32_t c = 0; c < 6; ++c) {
            const uint32_t at = Ctl0 + c * 0x1000, intf = rd(Mdss, at + 0xf4), layer = rd(Mdss, at + 0x130), used = rd(Mdss, at + 0x12c) | rd(Mdss, at + 0xfc);
            if (intf == ~0u || (intf & 1) || (layer & 1u << 4) || (used & 1) || (c == 1 && (intf | layer | used))) return fail("second pipeline in use", c, intf, layer);
            if (twin && ((layer & (quad ? 0x3cu : 0x20u)) || (used & (quad ? 0xf : 2)) || (rd(Mdss, at + 0xe4) & (quad ? 6 : 4)))) return fail("the right half's pipeline in use", c, used, layer);
            if (!slices) continue;
            const uint32_t dsc = rd(Mdss, at + 0xe8);
            if ((dsc & (quad ? 0x3c : 0x30)) || (c == 1 && (dsc | rd(Mdss, at + 0xe4)))) return fail("the compressors in use", c, dsc);
        }
        return true;
    }
    // RGB888 of three bytes is Linux's setup_format() worked out by hand (dpu_hw_sspp.c, field by field): not seen on this hardware.
    static uint32_t format(uint8_t n) { return n == 4 ? 0x000236ff : 0x0002243f; }
    static uint32_t unpack(uint8_t n) { return n == 4 ? 0x03020001 : 0x00020001; }
    // Stage 5, on a running stream: from the test pattern to the picture at `address`, of so many pixels a line; a twin's right half begins at pixel `right`.
    // The two pipes stand in both mixers, and each at its place in the whole line: a mixer takes its own half of that. So the boot loader has the
    // built-in display (usb-165.txt, VIG_1 at 800), Linux (dpu_plane.c, dpu_crtc.c) and Android's _sde_crtc_blend_setup, one table for a pair of mixers.
    // In four the same twice: the first pair of pipes and mixers has the left half of the line, and each pipe begins `right` pixels further on.
    bool pipeOn(uint32_t address, uint8_t n, uint32_t line = 0, uint32_t right = 0) {
        const DpTimingMode &m = mode;
        if (stages != 4 || !(ready || twin) || !pipeFree() || !begin()) return fail("no stream");
        unflushed = rd(Mdss, Ctl1 + Flush);      // told, not refused: it may wait for frames of INTF_0, and then for the ones that come now
        // One pipe: nothing may join two halves any more. It is asked after two were tried, and when something of the right half's still waits, which the first
        // frame is to take too (below); that two halves have left it there has not been seen on this hardware. On any other day nothing more is read than ever.
        if (!twin && (after || (unflushed & FlushTwin & ~FlushAll)) && rd(Mdss, Ctl1 + 0xe4)) return fail("the right half's pipeline in use", 1, unflushed);
        if (unflushed & FlushDsc & ~FlushTwin) after = 2;
        if (!slices && after == 2 && rd(Mdss, Ctl1 + 0xe8)) return fail("the compressors in use", 1, unflushed);
        if (!mark(MarkIntf)) return fail("log");
        if (rd(Mdss, Intf0) & 1) return fail("INTF_0 runs already");
        DpoIntfTiming t = computeDpoIntfTiming(m.hdisplay, m.hfp, m.hsync, m.hbp, m.vdisplay, m.vfp, m.vsync, m.vbp, m.hsyncNeg, m.vsyncNeg, twin);
        if (slices) {                            // four pixels a beat are two of half the line; and the bytes come in fewer beats than the pixels
            t = computeDpoIntfTiming(m.hdisplay / 2, 0, m.hsync / 2, static_cast<uint16_t>((m.hfp + m.hbp) / 2), m.vdisplay, m.vfp, m.vsync, m.vbp, m.hsyncNeg, m.vsyncNeg, true);
            t.cfg2 |= 1u << 12;
            t.ddhctl = (t.dhctl & 0xffff) * 0x10001u + ((m.hdisplay / kBeat - 1u) << 16);
        }
        const uint32_t width = m.hdisplay / pipes(), size = static_cast<uint32_t>(m.vdisplay) << 16 | width, stride = (line ? line : m.hdisplay) * n;
        bytes = n;
        const uint32_t from = quad ? 2 : 0;      // so many mixers before the fourth
        for (uint32_t k = 0; k < pipes(); ++k) {
            const uint32_t half = k & 1, dma = Dma0 + k * NextPipe, first = Rec0 + k * NextPipe, lm = Lm4 + (k - from) * NextLm;
            put(Mdss, dma + 0x10, 0);
            // What a pipe asks the memory with is the built-in display's, as long as that one fetches with it.
            if (rd(Mdss, Ctl0 + 0xfc) & 1u << 16) {
                for (uint32_t q = 0x28; q <= 0x38; q += 4) put(Mdss, dma + q, rd(Mdss, Vig0 + q));
                put(Mdss, first + 0x78, rd(Mdss, Vig0 + 0x1078));
            }
            const uint32_t rec[][2] = {{0x00, format(n)}, {0x04, unpack(n)}, {0x08, 0x80000000u}, {0x14, size}, {0x18, k * right}, {0x1c, size}, {0x20, half * width}, {0x24, 0}, {0x28, 0},
                                       {0x40, 0}, {0x44, 0}, {Address, address}, {0x50, 0}, {0x54, 0}, {0x58, 0}, {0x5c, stride}, {0x60, 0}};
            for (const auto &r : rec) put(Mdss, first + r[0], r[1]);

            put(Mdss, lm, (rd(Mdss, lm) & ~(1u << 31)) | half << 31);
            const uint32_t mixer[][2] = {{0x04, size}, {0x14, 0xc0c0}, {0x1c, 0}, {0x20, 0}, {0x40, 0x100}, {0x44, twin ? 0x0100u + (k >> 1) * 0x0202u : 0xc000u}, {0x48, 0x03ff0000}};
            for (const auto &r : mixer) put(Mdss, lm + r[0], r[1]);
            for (uint32_t s = 1; s <= 10; ++s) if (rd(Mdss, lm + 0x44 + s * 0x30) != 0xc0c0) put(Mdss, lm + 0x44 + s * 0x30, 0xc0c0);
        }
        if (twin && !slices) put(Mdss, Merge + 4, 3);   // side by side in every line
        for (uint32_t k = 0; slices && k < pipes(); ++k) {
            const uint32_t half = k & 1, dsc = Dsc + ((k >> 1) - from / 2) * NextDsc, control = dsc + 0xf00 + half * 0x80, pp = Pp4 + (k - from) * NextLm;
            if (!half) put(Mdss, dsc, slices / pipes() << 7 | 3);
            for (const auto &v : kDscEncoder) {
                uint32_t value = v[1];
                for (const auto &q : kDscQuad) if (quad && q[0] == v[0]) value = q[slices == 8 ? 2 : 1];
                put(Mdss, dsc + 0x100 + half * 0x100 + v[0], value);
            }
            put(Mdss, control + 0x04, 0x3801);
            put(Mdss, control + 0x10, quad);     // four streams become one
            put(Mdss, control + 0x14, quad);
            set(Mdss, pp + 0xc8, 1u << 18, 1u << 18);
            put(Mdss, control, 4 - from + k);
            put(Mdss, pp + 0xa0, 1);
        }

        const uint32_t timing[][2] = {{0x08, t.hsync}, {0x0c, t.vper}, {0x14, t.vpw}, {0x3c, t.dhctl}, {0x1c, t.dvs}, {0x24, t.dve}, {0x40, t.dhctl}, {0x2c, t.avs},
                                      {0x34, t.ave}, {0x44, 0}, {0x48, 0xff}, {0x4c, 0}, {0x50, t.pol}, {0xa8, 3}};
        for (const auto &r : timing) put(Mdss, Intf0 + r[0], r[1]);
        if (t.fetch) put(Mdss, Intf0 + 0x170, t.fetch);
        put(Mdss, Intf0 + 0x04, (rd(Mdss, Intf0 + 0x04) & ~(1u << 31)) | 3u << 29 | (t.fetch ? 1u << 31 : 0));
        put(Mdss, Intf0 + 0x90, 0x213f);
        put(Mdss, Intf0 + 0x60, t.cfg2);
        put(Mdss, Intf0 + 0x64, t.ddhctl);
        put(Mdss, Intf0 + 0x68, slices ? t.ddhctl : 0);
        put(Mdss, Intf0 + 0x25c, (rd(Mdss, Intf0 + 0x25c) & ~0xfu) | 4);

        const uint32_t all = (1u << pipes()) - 1, control[][2] = {{0x14, 0xfu << 28}, {0xf4, 1}, {0xfc, all}, {0x12c, all}, {0x130, all << (4 - from)}};
        for (const auto &r : control) put(Mdss, Ctl1 + r[0], r[1]);
        if (twin) put(Mdss, Ctl1 + (slices ? 0xe8 : 0xe4), slices ? all << (4 - from) : 4);
        if (full) return fail("journal");
        if (slices && !compress()) return false;
        flush();
        frame = rd(Mdss, Intf0 + IntfFrame);
        flips = 0;
        counted = false;
        pipe = true;
        wr(Mdss, Intf0, 1);
        if (!slices) testPattern(false);
        if (!video(100)) return false;
        if (!wait(Mdss, Ctl1 + Flush, flushAll() | (unflushed & FlushAny), 0, 100000, 1000)) {
            const uint32_t left = rd(Mdss, Ctl1 + Flush);
            // Where the compressors have a part in it: a bit of ours was there before, and does not go. That is not as it was, also if this start has asked for it, too.
            if ((slices || after == 2) && (left & unflushed & FlushAny) && !wrong++) { wrongAt = static_cast<uint32_t>(Mdss) << 24 | (Ctl1 + Flush); wrongIs = left; }
            return fail("the first frame is not taken", left);
        }
        // Two pipes, and either may still be at an address of before: the other page is written as soon as this one is on show. Not asked of one pipe.
        for (uint32_t ms = 0; twin && !fetches(address); ++ms, pause(1000))
            if (ms == 100) return fail("a pipe does not begin with the picture", rd(Mdss, Rec0 + Fetched), rd(Mdss, Rec0 + NextPipe + Fetched));
        const uint32_t f = rd(Mdss, Intf0 + IntfFrame);
        for (uint32_t ms = 0; ms < 60 && rd(Mdss, Intf0 + IntfFrame) == f; ++ms) pause(1000);
        if (rd(Mdss, Intf0 + IntfFrame) == f) return fail("no frames", f);
        counted = true;
        statusBit = rd(Mdss, Intf0 + IntfStatus) & 1;
        return true;
    }
    void flush() {
        if (twin) wr(Mdss, Ctl1 + (slices ? 0x104 : 0x100), quad ? 0x3c : slices ? 0x30 : 4);
        wr(Mdss, Ctl1 + 0x110, 1);
        wr(Mdss, Ctl1 + Flush, flushAll());
    }
    // The page the next frame is fetched from, by all its pipes. The one before is fetched until flipped(): there each pipe says so too.
    uint32_t flushPage() const { return quad ? FlushDma0 | FlushDma1 | FlushDma23 : twin ? FlushDma0 | FlushDma1 : FlushDma0; }
    void flip(uint32_t address) {
        frame = rd(Mdss, Intf0 + IntfFrame);
        for (unsigned i = 0; i < pipes(); ++i) wr(Mdss, Rec0 + i * NextPipe + Address, address);
        wr(Mdss, Ctl1 + Flush, flushPage());
        next = address;
        ++flips;
    }
    bool fetches(uint32_t address) const {       // all its pipes
        for (unsigned i = 0; i < pipes(); ++i) if (rd(Mdss, Rec0 + i * NextPipe + Fetched) != address) return false;
        return true;
    }
    bool flipped() const {
        return !(rd(Mdss, Ctl1 + Flush) & flushPage()) && rd(Mdss, Intf0 + IntfFrame) != frame && (!twin || fetches(next));
    }
    bool underrun() {
        if (!(rd(Mdss, Top) & Underrun)) return false;
        wr(Mdss, TopClear, Underrun);
        return true;
    }
    // Until the end of a frame the display controller goes on fetching. It has stopped once neither frames nor lines are counted, for more than
    // two frames, and its status says so if it ever said the opposite. Else the memory stays its own: stuck.
    // Of two halves the status is asked all the while, one answer may be wrong; and what has neither counted a frame nor ever said that it runs does not tell
    // that it has stopped either. That INTF_0 has stopped is what tells of both pipes: Android's driver (this tablet's msm_drm.ko, sde_encoder_phys_vid_disable)
    // waits for no more than one more vsync, and another one if the status still says that it runs, before it takes the mixers and pipes back. It halts a pipe at
    // the VBIF, and waits for that, only to change over to secure pictures, for the limits of outstanding requests, and to recover from a hang.
    void pipeOff() {
        if (!pipe || stuck) return;
        if (linkRuns()) {
            wr(Dp, kDpOffLink + kLinkStateCtrl, 0x100);
            (void)intr2(kDpIntr2IdleSent, 30);
        }
        const uint32_t was = rd(Mdss, Intf0 + IntfFrame);
        statusBit = statusBit || (rd(Mdss, Intf0 + IntfStatus) & 1);   // a start that failed has not asked, or it was 0 then
        wr(Mdss, Intf0, 0);
        for (uint32_t i = 0; i < 60 && rd(Mdss, Intf0 + IntfFrame) == was; ++i) pause(1000);
        uint32_t still = 0, f = rd(Mdss, Intf0 + IntfFrame), l = rd(Mdss, Intf0 + IntfLine);
        for (uint32_t ms = 0; still < 40 && ms < 250; ++ms) {
            pause(1000);
            const uint32_t nf = rd(Mdss, Intf0 + IntfFrame), nl = rd(Mdss, Intf0 + IntfLine);
            const bool stands = nf == f && nl == l, runs = (twin || (stands && statusBit)) && (rd(Mdss, Intf0 + IntfStatus) & 1);   // of one pipe as ever
            statusBit = statusBit || runs;
            still = stands && !runs ? still + 1 : 0;
            f = nf;
            l = nl;
        }
        if (still < 40) { stuck = true; fail("INTF_0 does not stop", f, l); return; }
        if (twin && !statusBit && !counted && f == frame) { stuck = true; fail("INTF_0 does not tell whether it runs", f, l); return; }
        undo(4);
        flush();
        pause(2000);
        pipe = false;
    }

    // ---- sound ----
    // Stage 6, on a running picture (Opd2515Dp.cpp, s2AudioOnLocked): the packets' headers, the link's rate, and the engine last. What is sent then is
    // the DSP's (WujiDpAudio.c). select: the display controller's source for it too, which Android and Linux set and OPPO's does not. The picture stays
    // as it is if this fails.
    bool soundOn(bool select) {
        if (stages != 5 || !pipe || rate < 0 || rate > 3 || !linkRuns() || !pixelClock || !runs(kCcDptx0Pixel0Cbcr)) return fail("no picture for the sound");
        if (!mark(MarkSound)) return fail("log");
        if (!begin()) return false;
        const uint32_t l = kDpOffLink;
        const bool isrc = !(rd(Dp, l + kLinkAudioIsrc0 + 4) & 0xff0000);   // else it is somebody's: neither it nor its packet is touched
        set(Dp, l + kLinkAudioSdp, isrc ? 0x100066 : 0x100026, ~0u);
        set(Dp, l + kLinkAudioSdp2, 3, 0);
        const uint32_t header[][2] = {{kLinkAudioSt0, kDpAudioHdrSt0}, {kLinkAudioSt0 + 4, kDpAudioHdrSt1}, {kLinkAudioTs0, kDpAudioHdrTs0}, {kLinkAudioTs0 + 4, kDpAudioHdrTs1},
                                      {kLinkAudioIf0, kDpAudioHdrIf0}, {kLinkAudioIf0 + 4, kDpAudioHdrIf1}, {kLinkAudioCm0, kDpAudioHdrCm0}, {kLinkAudioCm0 + 4, kDpAudioHdrCm1},
                                      {kLinkAudioIsrc0, kDpAudioHdrIsrc0}, {kLinkAudioIsrc0 + 4, kDpAudioHdrIsrc1}};
        for (unsigned i = 0; i < (isrc ? 10 : 8); ++i) put(Dp, l + header[i][0], header[i][1]);
        put(Dp, l + kLinkAudioAcr, dpAudioAcr(rate));
        set(Dp, l + kLinkMainlinkLevels, ~0xfe0u, dpAudioSafeToExit(lanes));
        bool good = true;
        if (select) {
            const uint32_t is = rd(Mdss, kMdssAudioSelect);
            if (!is) put(Mdss, kMdssAudioSelect, 1);
            good = is <= 1 && rd(Mdss, kMdssAudioSelect) == 1;
            if (!good) fail("the display controller's audio source", is, rd(Mdss, kMdssAudioSelect));
        }
        if (good) set(Dp, l + kLinkAudioCfg, 1, 1);
        if (full) good = fail("journal");
        if (good && !(rd(Dp, l + kLinkAudioCfg) & 1)) good = fail("the audio engine does not go on", rd(Dp, l + kLinkAudioCfg));
        if (!good) { undo(5); full = false; return false; }   // full: the next journal entry is one of the picture's
        sounds = true;
        selects = select;
        return true;
    }
    // Only once the DSP has let go of its port.
    void soundOff() {
        if (!sounds || stuck) return;
        if (!linkRuns()) { stuck = true; fail("the link clock has stopped under the sound"); return; }
        undo(5);
        sounds = false;
    }

    // ---- modes ----
    // room: of both pages together.
    static uint8_t pixelBytes(const DpTimingMode &m, uint64_t room) {
        for (uint8_t n = 4; n >= 3; --n) if (2 * ((static_cast<uint64_t>(m.hdisplay) * m.vdisplay * n + 4095) & ~4095ull) <= room) return n;
        return 0;
    }
    static bool halved(const DpTimingMode &m) { return m.hdisplay > 2560; }   // wider than a mixer
    static bool more(const DpTimingMode &m) { return m.pclkKhz > 594000 || m.vrefreshMhz > 61000; }   // than 4K at 60 Hz: 5K at 60, 4K at 100
    // Four pipes and a compressed stream: 4K at more than that. In slices of no more than 340 Mpixel/s.
    static bool dense(const DpTimingMode &m) { return m.hdisplay == 3840 && m.vdisplay == 2160 && m.vrefreshMhz > 101000; }
    static unsigned slicesOf(const DpTimingMode &m) { return m.pclkKhz > 1360000 ? 8 : 4; }
    static int denseRate(const DpTimingMode &m, uint8_t bw) {   // the lowest that carries it; -1: none up to that one
        for (int r = kDscRate; r < 4 && kDpPllRates[r].bwCode <= bw; ++r) if (calcDscTu(m, r, slicesOf(m)).tuReg) return r;
        return -1;
    }
    static bool halves(const DpTimingMode &m) { return !(m.hdisplay & 15) && !(m.hsync & 1) && !((m.hfp + m.hbp) & 1); }   // it can be cut in two
    // Non-dense modes carry 50 Hz to 145 Hz, on one mixer and in two halves alike. Two halves (> 2560) still need what more() asks for (big & 2 for a
    // mode above 4K60), an MDP clock (twinKhz(), most or kMdpMostKhz) and the link. A single mixer that stays under the boot rate of 337000
    // (1440p at 75 Hz asks 319462) needs neither big nor most; one that asks above it (1080p at 144 Hz asks 359625) is gated by most as two halves are.
    // What is dense() (4K above 101 Hz, four pipes and compressed) is decided before this and keeps its own rules. 4K at 100 Hz in two halves stays
    // inside the range, as the old 100 Hz exception did.
    static bool refreshOk(const DpTimingMode &m) { return m.vrefreshMhz >= 50000u && m.vrefreshMhz <= 145000u; }
    bool usable(const DpTimingMode &m, uint8_t bw, uint8_t n, uint64_t room) const {
        const bool two = halved(m);
        const uint32_t mostKhz = most ? most : kMdpMostKhz;   // what the MDP clock has shown it does not run at; before that, its ceiling
        if (dense(m)) return (big & 4) && n == 4 && !m.interlaced && !tmdsMaxKhz && !((m.hsync | (m.hfp + m.hbp)) & 3) && twinKhz(m) <= mostKhz && pixelBytes(m, room) == 4 &&
                             denseRate(m, bw) >= 0 && dpDscSink(takes, corrects[0], slicesOf(m), m.pclkKhz);
        if (two && (!(big & (more(m) ? 2 : 1)) || twinKhz(m) > mostKhz || !halves(m))) return false;
        if (!refreshOk(m)) return false;
        if (!two && mdpKhz(m) > 337000u && mdpKhz(m) > mostKhz) return false;   // a single mixer above the boot rate needs the MDP clock raised
        return !(m.hdisplay & 7) && pixelBytes(m, room) && dpModeFitsAll(m, edid, bw, n, 5120, tmdsMaxKhz, two ? room / 2 : 32ull << 20);
    }
    // The first is where the display begins: 1080p60, then 1440p60 when it can be shown (the stable fall-back for a faster preferred one), then what the
    // monitor prefers, or the largest it has if that is too much for us, as 4K and 5K are. The last one is what light() begins with; when 1080p60 itself
    // is the preference it comes last, after 1440p60. out: room for three.
    unsigned modes(DpTimingMode *out, uint8_t bw, uint8_t n, uint64_t room) const {
        int fhd = -1, qhd = -1, wish = -1, best = -1;
        for (uint32_t i = 0; i < edid.modeCount; ++i) {
            const DpTimingMode &m = edid.modes[i];
            if (!usable(m, bw, n, room)) continue;
            const bool hz60 = m.vrefreshMhz >= 59000 && m.vrefreshMhz <= 61000;
            if (fhd < 0 && hz60 && m.hdisplay == 1920 && m.vdisplay == 1080) fhd = static_cast<int>(i);
            if (qhd < 0 && hz60 && m.hdisplay == 2560 && m.vdisplay == 1440) qhd = static_cast<int>(i);
            if (wish < 0 && m.preferred) wish = static_cast<int>(i);
            if (best < 0 || dpModeScore(m, false) > dpModeScore(edid.modes[best], false)) best = static_cast<int>(i);
        }
        if (wish < 0) wish = best;
        unsigned count = 0;
        if (fhd >= 0 && wish != fhd) out[count++] = edid.modes[fhd];
        if (qhd >= 0 && qhd != fhd && qhd != wish) out[count++] = edid.modes[qhd];
        if (wish >= 0) out[count++] = edid.modes[wish];
        return count;
    }
    // With `big` the EDID's timings are all here. Whether that one is the one to take of its size and rate: of those that can be shown the first, and for two
    // halves the one with the slowest clock, which asks the least of the link and of the MDP clock.
    bool chosen(uint32_t i, uint8_t bw, uint8_t n, uint64_t room) const {
        const DpTimingMode &m = edid.modes[i];
        if (!usable(m, bw, n, room)) return false;
        for (uint32_t k = 0; k < edid.modeCount; ++k) {
            const DpTimingMode &o = edid.modes[k];
            if (k != i && sameSizeAndRate(m, o) && (halved(m) && o.pclkKhz != m.pclkKhz ? o.pclkKhz < m.pclkKhz : k < i) && usable(o, bw, n, room)) return false;
        }
        return true;
    }
    DpTimingMode wished(uint32_t i) const {      // it is preferred if any of its size and rate is, also one that cannot be shown
        DpTimingMode m = edid.modes[i];
        for (uint32_t k = 0; k < edid.modeCount; ++k) if (sameSizeAndRate(m, edid.modes[k])) m.preferred |= edid.modes[k].preferred;
        return m;
    }
    static uint64_t area(const DpTimingMode &m) { return (static_cast<uint64_t>(m.hdisplay) * m.vdisplay << 32) + m.vrefreshMhz; }
    // What it is to begin with: what it prefers, or the largest at 60 Hz; with what is dense() the largest, and of those the fastest, but only of those no larger than
    // what it prefers: more than its panel has only looks worse.
    __attribute__((noinline, minsize)) uint64_t score(const DpTimingMode &m) const {
        if (!(big & 4)) return dpModeScore(m, false);
        uint32_t wish = 0;
        for (uint32_t i = 0; i < edid.modeCount; ++i) if (const DpTimingMode &e = edid.modes[i]; e.preferred && area(e) >> 32 > wish) wish = area(e) >> 32;
        return wish && area(m) >> 32 > wish ? ~0u - (area(m) >> 32) : area(m);
    }
    // With `big`: all it can show, the smaller ones first and none below 1920; at the end the one with the best score. out: room for `size`.
    unsigned every(DpTimingMode *out, unsigned size, uint8_t bw, uint8_t n, uint64_t room) const {
        int wish = -1;
        for (uint32_t i = 0; i < edid.modeCount; ++i)
            if (chosen(i, bw, n, room) && (wish < 0 || score(wished(i)) > score(wished(static_cast<uint32_t>(wish))))) wish = static_cast<int>(i);
        if (wish < 0) return 0;
        unsigned count = 0;
        for (uint32_t i = 0; i < edid.modeCount; ++i) {
            const DpTimingMode m = wished(i);
            if (static_cast<int>(i) == wish || m.hdisplay < 1920 || !chosen(i, bw, n, room)) continue;
            unsigned at = count;
            while (at && area(out[at - 1]) > area(m)) --at;
            if (count + 1 < size) {
                memmove(out + at + 1, out + at, (count++ - at) * sizeof *out);
            } else {                             // the smallest one goes
                if (!at--) continue;
                memmove(out, out + 1, at * sizeof *out);
            }
            out[at] = m;
        }
        out[count] = wished(static_cast<uint32_t>(wish));
        return count + 1;
    }
    // For two halves: 3840 x 2160 at 60 Hz, the one with the least blanking. nullptr: it has none that so many lanes carry.
    const DpTimingMode *uhd(uint8_t bw, uint8_t n, bool compressed = false) const {   // compressed: only those there are numbers for
        const DpTimingMode *best = nullptr;
        for (uint32_t i = 0; i < edid.modeCount; ++i) {
            const DpTimingMode &m = edid.modes[i];
            if (m.hdisplay == 3840 && m.vdisplay == 2160 && m.vrefreshMhz >= 59000 && m.vrefreshMhz <= 61000 && halves(m) && (!compressed || dpDscTu(m)) && dpModeFitsAll(m, edid, bw, n, 3840, tmdsMaxKhz) &&
                (!best || m.pclkKhz < best->pclkKhz)) best = &m;
        }
        return best;
    }
    // And what is more() than that: the one with the most pixels a second, in two halves. A single-mixer mode that is more() (2K at 75 Hz) is not what 56
    // lights in halves, so it is not a candidate here.
    const DpTimingMode *top(uint8_t bw, uint8_t n, uint64_t room) const {
        const auto pixels = [](const DpTimingMode &m) { return static_cast<uint64_t>(m.hdisplay) * m.vdisplay * m.vrefreshMhz; };
        const DpTimingMode *best = nullptr;
        for (uint32_t i = 0; i < edid.modeCount; ++i) if (halved(edid.modes[i]) && more(edid.modes[i]) && chosen(i, bw, n, room) && (!best || pixels(edid.modes[i]) > pixels(*best))) best = &edid.modes[i];
        return best;
    }
    int fastest() const { const int i = findDpPllRateIndex(dpcd.maxBwCode); return i < 0 ? 1 : i; }
    uint8_t mostLanes() const { return four || dpcd.maxLanes < 2 ? dpcd.maxLanes : 2; }
};
}  // namespace wuji_dp
#endif
