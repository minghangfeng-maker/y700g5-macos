// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test for the external DisplayPort mode selection in WujiDpHw.h (usable/modes/chosen/every/score/top),
// built around a representative HWV XSN-27Q EDID (1920x1080@60, 2560x1440@60, 2560x1440@75, 2560x1440@120,
// 3840x2160@60, 3840x2160@100 and 3840x2160@120) and the MDP/link limits of the Y700 Gen 5.
//
/* Build (from the repository root):
 *   g++ -std=c++17 -O1 -g -no-pie -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all
 *       -I package/BaldurMacos27Services/dp/tests/stub -I package/BaldurMacos27Services/dp
 *       -o /tmp/test_wuji_dp_modes package/BaldurMacos27Services/dp/tests/test_wuji_dp_modes.cpp
 *   /tmp/test_wuji_dp_modes
 */
//
// The stub directory only supplies WujiPmicGlinkCore.h; WujiDpHw.h and WujiDpProto.h are the production headers,
// and rd/wr/pause/stay/mark/untrained are stubbed below because the mode helpers never touch hardware.
#include <cstdio>
#include <cstring>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wattributes"   // noinline+minsize is clang/arm64-only; g++ ignores minsize on x86
#include "WujiDpHw.h"
#pragma GCC diagnostic pop

namespace wuji_dp {
uint32_t rd(Win, uint32_t) { return 0; }
void wr(Win, uint32_t, uint32_t) {}
void pause(uint32_t) {}
bool stay(void) { return true; }
bool mark(Mark) { return true; }
void untrained(const Out &, const char *) {}
}  // namespace wuji_dp

namespace proto = wuji_dp_proto;
using wuji_dp::Out;
using wuji_dp_proto::DpTimingMode;

static int g_failures;
#define CHECK(cond) do { if (!(cond)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); ++g_failures; } } while (0)

static const uint64_t kLowRoom = 2ull * 5120ull * 2880ull * 4ull;   // room() with wuji-dp-low=1: two kLow pages
static const uint64_t kTailRoom = 0x14e0000ull;                     // kTailBytes without wuji-dp-low

static DpTimingMode makeMode(uint32_t pclkKhz, uint16_t hd, uint16_t hfp, uint16_t hs, uint16_t hbp,
                             uint16_t vd, uint16_t vfp, uint16_t vs, uint16_t vbp,
                             uint8_t hneg, uint8_t vneg, bool preferred) {
    DpTimingMode m = {};
    const uint64_t htotal = static_cast<uint64_t>(hd) + hfp + hs + hbp;
    const uint64_t vtotal = static_cast<uint64_t>(vd) + vfp + vs + vbp;
    m.pclkKhz = pclkKhz;
    m.vrefreshMhz = static_cast<uint32_t>((static_cast<uint64_t>(pclkKhz) * 1000000ull + (htotal * vtotal) / 2ull) / (htotal * vtotal));
    m.hdisplay = hd; m.hfp = hfp; m.hsync = hs; m.hbp = hbp;
    m.vdisplay = vd; m.vfp = vfp; m.vsync = vs; m.vbp = vbp;
    m.hsyncNeg = hneg; m.vsyncNeg = vneg; m.preferred = preferred ? 1u : 0u;
    m.interlaced = 0u; m.block = 0u;
    return m;
}

static DpTimingMode m1080p60() { return makeMode(148500u, 1920u, 88u, 44u, 148u, 1080u, 4u, 5u, 36u, 0u, 0u, false); }
static DpTimingMode m2k60()    { return makeMode(241500u, 2560u, 48u, 32u, 80u, 1440u, 3u, 5u, 33u, 0u, 1u, false); }
static DpTimingMode m2k75()    { return makeMode(304250u, 2560u, 48u, 32u, 80u, 1440u, 3u, 5u, 43u, 0u, 1u, true); }
static DpTimingMode m2k120()   { return makeMode(497750u, 2560u, 48u, 32u, 80u, 1440u, 3u, 5u, 77u, 0u, 1u, false); }
static DpTimingMode m4k60()    { return makeMode(594000u, 3840u, 176u, 88u, 296u, 2160u, 8u, 10u, 72u, 0u, 0u, false); }
static DpTimingMode m4k100()   { return makeMode(990000u, 3840u, 176u, 88u, 296u, 2160u, 8u, 10u, 72u, 0u, 0u, false); }
static DpTimingMode m4k100b()  { return makeMode(991000u, 3840u, 176u, 88u, 296u, 2160u, 8u, 10u, 72u, 0u, 0u, false); }
static DpTimingMode m4k120()   { return makeMode(1188000u, 3840u, 176u, 88u, 296u, 2160u, 8u, 10u, 72u, 0u, 0u, false); }
static DpTimingMode m5k60()    { return makeMode(936000u, 5120u, 8u, 32u, 40u, 2880u, 106u, 8u, 6u, 0u, 1u, false); }
static DpTimingMode m1080p144(){ return makeMode(342500u, 1920u, 48u, 32u, 80u, 1080u, 3u, 5u, 56u, 0u, 1u, false); }
static DpTimingMode m1080p240(){ return makeMode(600000u, 1920u, 88u, 44u, 148u, 1080u, 4u, 5u, 36u, 0u, 0u, false); }

static void putDtd(uint8_t *d, const DpTimingMode &m) {
    const uint32_t pclk10k = m.pclkKhz / 10u;
    const uint32_t hbl = static_cast<uint32_t>(m.hfp) + m.hsync + m.hbp;
    const uint32_t vbl = static_cast<uint32_t>(m.vfp) + m.vsync + m.vbp;
    std::memset(d, 0, 18);
    d[0] = static_cast<uint8_t>(pclk10k); d[1] = static_cast<uint8_t>(pclk10k >> 8);
    d[2] = static_cast<uint8_t>(m.hdisplay); d[3] = static_cast<uint8_t>(hbl);
    d[4] = static_cast<uint8_t>(((m.hdisplay >> 8) << 4) | ((hbl >> 8) & 0x0fu));
    d[5] = static_cast<uint8_t>(m.vdisplay); d[6] = static_cast<uint8_t>(vbl);
    d[7] = static_cast<uint8_t>(((m.vdisplay >> 8) << 4) | ((vbl >> 8) & 0x0fu));
    d[8] = static_cast<uint8_t>(m.hfp); d[9] = static_cast<uint8_t>(m.hsync);
    d[10] = static_cast<uint8_t>(((m.vfp & 0x0fu) << 4) | (m.vsync & 0x0fu));
    d[11] = static_cast<uint8_t>((((m.hfp >> 8) & 3u) << 6) | (((m.hsync >> 8) & 3u) << 4) |
                                 (((m.vfp >> 8) & 3u) << 2) | ((m.vsync >> 8) & 3u));
    d[12] = 60u; d[13] = 34u;
    d[17] = static_cast<uint8_t>(0x18u | (m.hsyncNeg ? 0u : 0x02u) | (m.vsyncNeg ? 0u : 0x04u));
}

// 256-byte EDID for the HWV XSN-27Q: base DTD = 2560x1440@75 (preferred, native); CTA DTDs = 1080p60,
// 1440p60, 1440p120, 4K60. 4K100 / 4K120 (pclk > 655.35 MHz, cannot be a 18-byte DTD) and the optional
// 5K60 are appended as DisplayID-style modes by initRig().
static void buildHwvEdid(uint8_t *buf, size_t len) {
    std::memset(buf, 0, len);
    buf[0] = 0x00; std::memset(buf + 1, 0xff, 6); buf[7] = 0x00;
    buf[8] = 0x22; buf[9] = 0xf6;                       // "HWV"
    buf[10] = 0x51; buf[11] = 0x4e;                     // product code 0x4e51
    buf[16] = 1; buf[17] = 37;                          // week 1, 2027
    buf[18] = 1; buf[19] = 4;                           // EDID 1.4
    buf[20] = 0xa5;                                     // digital, 8 bpc, DisplayPort
    buf[21] = 60; buf[22] = 34; buf[23] = 120;
    buf[24] = 0x06;                                     // RGB 4:4:4, sRGB, preferred timing in the first DTD
    static const uint8_t srgb[10] = {0xee, 0x91, 0xa3, 0x54, 0x4c, 0x99, 0x26, 0x0f, 0x50, 0x54};
    std::memcpy(buf + 25, srgb, sizeof srgb);
    std::memset(buf + 38, 0x01, 16);                    // no standard timings
    putDtd(buf + 54, m2k75());
    buf[72 + 3] = 0xfc; std::memcpy(buf + 72 + 5, "HWV XSN-27Q", 11);
    buf[90 + 3] = 0xfd; buf[90 + 5] = 50; buf[90 + 6] = 145; buf[90 + 7] = 30; buf[90 + 8] = 160; buf[90 + 9] = 120;
    buf[108 + 3] = 0x10;
    buf[126] = 1;                                       // one CTA-861 extension
    uint8_t sum = 0;
    for (int i = 0; i < 127; ++i) sum = static_cast<uint8_t>(sum + buf[i]);
    buf[127] = static_cast<uint8_t>(0u - sum);

    uint8_t *ext = buf + 128;
    ext[0] = 0x02; ext[1] = 0x03; ext[2] = 4;           // CTA tag, rev 3, DTDs begin at byte 4
    putDtd(ext + 4, m1080p60());
    putDtd(ext + 22, m2k60());
    putDtd(ext + 40, m2k120());
    putDtd(ext + 58, m4k60());
    uint8_t esum = 0;
    for (int i = 0; i < 127; ++i) esum = static_cast<uint8_t>(esum + ext[i]);
    ext[127] = static_cast<uint8_t>(0u - esum);
}

static void appendMode(Out &o, const DpTimingMode &m) {
    o.edid.block = 2;
    proto::appendEdidModeUnique(&o.edid, m);
}

// dsc: DPCD 0x60/0x90 caps for a sink that decompresses four slices (DPCD 0x60 = {01 21 00 01 0a 00 01 00 00 01 02 01 08 ...}).
static void initRig(Out &o, uint8_t bwCode, uint8_t lanes, bool four, uint8_t big, uint32_t most, bool dsc, bool with5k) {
    o = Out{};
    o.edidLen = 256;
    buildHwvEdid(o.edidRaw, sizeof o.edidRaw);
    proto::parseEdidInto(o.edidRaw, 256, &o.edid, true);
    appendMode(o, m4k100());
    appendMode(o, m4k120());
    if (with5k) appendMode(o, m5k60());
    o.dpcd.valid = true;
    o.dpcd.rev = 0x14;
    o.dpcd.maxBwCode = bwCode;
    o.dpcd.maxLanes = lanes;
    o.dpcd.tps3Supported = true;
    o.dpcd.tps4Supported = true;
    o.four = four;
    o.big = big;
    o.most = most;
    o.tmdsMaxKhz = 0;
    if (dsc) {
        static const uint8_t caps[16] = {0x01, 0x21, 0x00, 0x01, 0x0a, 0x00, 0x01, 0x00, 0x00, 0x01, 0x02, 0x01, 0x08, 0x00, 0x00, 0x00};
        std::memcpy(o.takes, caps, sizeof caps);
        o.corrects[0] = 0x01;
    }
}

static uint8_t bwOf(const Out &o) { return proto::kDpPllRates[o.fastest()].bwCode; }

static int findIndex(const Out &o, uint16_t w, uint16_t h, uint32_t lo, uint32_t hi) {
    for (uint32_t i = 0; i < o.edid.modeCount; ++i) {
        const DpTimingMode &m = o.edid.modes[i];
        if (m.hdisplay == w && m.vdisplay == h && m.vrefreshMhz >= lo && m.vrefreshMhz <= hi) return static_cast<int>(i);
    }
    return -1;
}

static bool isMode(const DpTimingMode &m, uint16_t w, uint16_t h, uint32_t lo, uint32_t hi) {
    return m.hdisplay == w && m.vdisplay == h && m.vrefreshMhz >= lo && m.vrefreshMhz <= hi;
}

static void clearPreferred(Out &o) {
    for (uint32_t i = 0; i < o.edid.modeCount; ++i) o.edid.modes[i].preferred = 0;
}

static void removeMode(Out &o, uint32_t at) {
    for (uint32_t i = at + 1u; i < o.edid.modeCount; ++i) o.edid.modes[i - 1u] = o.edid.modes[i];
    o.edid.modeCount--;
}

static void testClassification() {
    const DpTimingMode fhd = m1080p60(), q60 = m2k60(), q75 = m2k75(), q120 = m2k120();
    const DpTimingMode u60 = m4k60(), u100 = m4k100(), u120 = m4k120();

    CHECK(fhd.vrefreshMhz == 60000u);
    CHECK(q60.vrefreshMhz == 59951u);
    CHECK(q75.vrefreshMhz == 75021u);
    CHECK(q120.vrefreshMhz == 119998u);
    CHECK(u100.vrefreshMhz == 100000u);
    CHECK(u120.vrefreshMhz == 120000u);

    CHECK(!Out::halved(q60));
    CHECK(!Out::halved(q75));          // 2560 is the mixer width, not wider than it: one mixer
    CHECK(!Out::halved(q120));
    CHECK(Out::halved(u60));
    CHECK(Out::halved(u100));
    CHECK(Out::halved(u120));
    CHECK(!Out::more(fhd));
    CHECK(!Out::more(q60));
    CHECK(Out::more(q75));             // vrefreshMhz > 61000
    CHECK(Out::more(q120));
    CHECK(!Out::more(u60));            // pclk == 594000 is not > 594000 and 60 Hz is not > 61 Hz
    CHECK(Out::more(u100));
    CHECK(Out::more(u120));
    CHECK(!Out::dense(q120));
    CHECK(!Out::dense(u100));
    CHECK(Out::dense(u120));
    CHECK(Out::slicesOf(u120) == 4u);

    // MDP requirement: per-pipe pixel rate + 5 %, floor for two halves a quarter for four pipes.
    CHECK(Out::mdpKhz(fhd) == 155925u);
    CHECK(Out::mdpKhz(q60) == 253575u);
    CHECK(Out::mdpKhz(q75) == 319462u);
    CHECK(Out::mdpKhz(m1080p144()) == 359625u);
    CHECK(Out::mdpKhz(u60) == 311850u);
    CHECK(Out::mdpKhz(u100) == 519750u);
    CHECK(Out::mdpKhz(u120) == 311850u);
    CHECK(Out::mdpKhz(m5k60()) == 491400u);

    // 50..145 Hz is the non-dense range; dense 4K>101 Hz never reaches it.
    DpTimingMode x = q75;
    CHECK(Out::refreshOk(x));
    x.vrefreshMhz = 50000u; CHECK(Out::refreshOk(x));
    x.vrefreshMhz = 49999u; CHECK(!Out::refreshOk(x));
    x.vrefreshMhz = 145000u; CHECK(Out::refreshOk(x));
    x.vrefreshMhz = 145001u; CHECK(!Out::refreshOk(x));

    // Pixel memory: two pages of 4 bpc fit the low reservation; 3 bpc fit exactly 22,118,400 bytes; without it 1440p is refused.
    CHECK(Out::pixelBytes(q75, kLowRoom) == 4u);
    CHECK(Out::pixelBytes(q75, 29491200ull) == 4u);
    CHECK(Out::pixelBytes(q75, 29491199ull) == 3u);
    CHECK(Out::pixelBytes(q75, 22118400ull) == 3u);
    CHECK(Out::pixelBytes(q75, 22118399ull) == 0u);
    CHECK(Out::pixelBytes(q75, kTailRoom) == 0u);
    CHECK(Out::pixelBytes(fhd, kTailRoom) == 4u);
}

static void testHwvTwoLaneHbr2() {
    Out o;
    initRig(o, proto::kRateHbr2, 2, false, 7, 0, false, false);
    CHECK(o.edid.valid);
    CHECK(o.edid.modeCount == 7u);
    CHECK(std::strcmp(o.edid.mfg, "HWV") == 0);
    CHECK(std::strcmp(o.edid.name, "HWV XSN-27Q") == 0);
    const int iFhd = findIndex(o, 1920u, 1080u, 59000u, 61000u);
    const int i60 = findIndex(o, 2560u, 1440u, 59000u, 61000u);
    const int i75 = findIndex(o, 2560u, 1440u, 74000u, 76000u);
    const int i120 = findIndex(o, 2560u, 1440u, 119000u, 121000u);
    const int i4k60 = findIndex(o, 3840u, 2160u, 59000u, 61000u);
    const int i4k100 = findIndex(o, 3840u, 2160u, 99000u, 101000u);
    CHECK(iFhd >= 0 && i60 >= 0 && i75 >= 0 && i120 >= 0 && i4k60 >= 0 && i4k100 >= 0);
    CHECK(o.edid.modes[i75].preferred == 1u);
    const uint8_t bw = bwOf(o), n = o.mostLanes();
    CHECK(o.fastest() == 2);
    CHECK(bw == proto::kRateHbr2);
    CHECK(n == 2u);

    // The HWV link carries 1440p75 (7.302 Gbps of 8.588 Gbps on 2-lane HBR2) and 1440p60; 1440p120 and 4K are over it.
    CHECK(o.usable(o.edid.modes[i75], bw, n, kLowRoom));
    CHECK(o.usable(o.edid.modes[i60], bw, n, kLowRoom));
    CHECK(o.usable(o.edid.modes[iFhd], bw, n, kLowRoom));
    CHECK(!o.usable(o.edid.modes[i120], bw, n, kLowRoom));
    CHECK(!o.usable(o.edid.modes[i4k60], bw, n, kLowRoom));
    CHECK(!o.usable(o.edid.modes[i4k100], bw, n, kLowRoom));
    CHECK(!proto::dpModeFitsAll(o.edid.modes[i120], o.edid, bw, n, 5120u, 0u, 32ull << 20));
    CHECK(!proto::dpModeFitsAll(o.edid.modes[i4k60], o.edid, bw, n, 5120u, 0u, kLowRoom / 2ull));
    CHECK(o.chosen(static_cast<uint32_t>(i75), bw, n, kLowRoom));
    CHECK(o.chosen(static_cast<uint32_t>(i60), bw, n, kLowRoom));
    CHECK(o.chosen(static_cast<uint32_t>(iFhd), bw, n, kLowRoom));
    CHECK(!o.chosen(static_cast<uint32_t>(i120), bw, n, kLowRoom));
    CHECK(!o.chosen(static_cast<uint32_t>(i4k60), bw, n, kLowRoom));

    // big (wuji-dp-big / wuji-dp-low) does not gate a single-mixer mode: usable(1440p75) for every big 0..7.
    for (uint8_t b = 0; b <= 7; ++b) {
        Out t = o;
        t.big = b;
        CHECK(t.usable(t.edid.modes[i75], bw, n, kLowRoom));
    }

    // modes() (big == 0): 1080p60 first, 1440p60 in the list, the preferred 1440p75 last (the default).
    Out plain = o;
    plain.big = 0;
    DpTimingMode list[8] = {};
    unsigned count = plain.modes(list, bw, n, kLowRoom);
    CHECK(count == 3u);
    CHECK(isMode(list[0], 1920u, 1080u, 59000u, 61000u));
    CHECK(isMode(list[1], 2560u, 1440u, 59000u, 61000u));
    CHECK(isMode(list[2], 2560u, 1440u, 74000u, 76000u));

    // every() (big == 7): ascending area, preferred/best 1440p75 at the end.
    count = o.every(list, 8u, bw, n, kLowRoom);
    CHECK(count == 3u);
    CHECK(isMode(list[0], 1920u, 1080u, 59000u, 61000u));
    CHECK(isMode(list[1], 2560u, 1440u, 59000u, 61000u));
    CHECK(isMode(list[2], 2560u, 1440u, 74000u, 76000u));

    // Even with big & 2 absent (big == 1), the single-mixer 2K75 is still usable and the default of every().
    Out noBig2 = o;
    noBig2.big = 1;
    count = noBig2.every(list, 8u, bw, n, kLowRoom);
    CHECK(count == 3u);
    CHECK(isMode(list[0], 1920u, 1080u, 59000u, 61000u));
    CHECK(isMode(list[1], 2560u, 1440u, 59000u, 61000u));
    CHECK(isMode(list[2], 2560u, 1440u, 74000u, 76000u));

    // 1440p75 beats 1440p60 and 1080p60 in score() and dpModeScore when it is the preferred timing.
    CHECK(o.score(o.edid.modes[i75]) > o.score(o.edid.modes[i60]));
    CHECK(o.score(o.edid.modes[i60]) > o.score(o.edid.modes[iFhd]));
    Out scored = o;
    scored.big = 0;
    CHECK(scored.score(scored.edid.modes[i75]) > scored.score(scored.edid.modes[i60]));
    scored.edid.modes[i75].preferred = 0;
    CHECK(scored.score(scored.edid.modes[i60]) > scored.score(scored.edid.modes[i75]));

    // top() is for two-halves modes only: 1440p75 is more() but a single mixer, so nothing beyond 4K60 is returned.
    CHECK(o.top(bw, n, kLowRoom) == nullptr);
}

static void testBandwidthGates() {
    DpTimingMode list[8] = {};

    // 2-lane HBR (4.294 Gbps): 1440p75 (7.302) and 1440p60 (5.796) are over the link; 1080p60 (3.564) stays.
    Out hbr;
    initRig(hbr, proto::kRateHbr, 2, false, 7, 0, false, false);
    const int i75 = findIndex(hbr, 2560u, 1440u, 74000u, 76000u);
    const int iFhd = findIndex(hbr, 1920u, 1080u, 59000u, 61000u);
    const int i60 = findIndex(hbr, 2560u, 1440u, 59000u, 61000u);
    const int i120 = findIndex(hbr, 2560u, 1440u, 119000u, 121000u);
    const int i4k60 = findIndex(hbr, 3840u, 2160u, 59000u, 61000u);
    const int i4k100 = findIndex(hbr, 3840u, 2160u, 99000u, 101000u);
    CHECK(i75 >= 0 && iFhd >= 0 && i60 >= 0 && i120 >= 0 && i4k60 >= 0 && i4k100 >= 0);
    CHECK(bwOf(hbr) == proto::kRateHbr);
    CHECK(hbr.mostLanes() == 2u);
    CHECK(hbr.usable(hbr.edid.modes[iFhd], bwOf(hbr), hbr.mostLanes(), kLowRoom));
    CHECK(!hbr.usable(hbr.edid.modes[i60], bwOf(hbr), hbr.mostLanes(), kLowRoom));
    CHECK(!hbr.usable(hbr.edid.modes[i75], bwOf(hbr), hbr.mostLanes(), kLowRoom));
    CHECK(!hbr.usable(hbr.edid.modes[i120], bwOf(hbr), hbr.mostLanes(), kLowRoom));
    unsigned count = hbr.every(list, 8u, bwOf(hbr), hbr.mostLanes(), kLowRoom);
    CHECK(count == 1u && isMode(list[0], 1920u, 1080u, 59000u, 61000u));
    count = hbr.modes(list, bwOf(hbr), hbr.mostLanes(), kLowRoom);
    CHECK(count == 1u && isMode(list[0], 1920u, 1080u, 59000u, 61000u));
    CHECK(hbr.top(bwOf(hbr), hbr.mostLanes(), kLowRoom) == nullptr);

    // 2-lane RBR (2.576 Gbps): not even 1080p60.
    Out rbr;
    initRig(rbr, proto::kRateRbr, 2, false, 7, 0, false, false);
    CHECK(!rbr.usable(rbr.edid.modes[iFhd], bwOf(rbr), rbr.mostLanes(), kLowRoom));
    CHECK(!rbr.usable(rbr.edid.modes[i60], bwOf(rbr), rbr.mostLanes(), kLowRoom));
    CHECK(!rbr.usable(rbr.edid.modes[i75], bwOf(rbr), rbr.mostLanes(), kLowRoom));
    CHECK(rbr.every(list, 8u, bwOf(rbr), rbr.mostLanes(), kLowRoom) == 0u);
    CHECK(rbr.modes(list, bwOf(rbr), rbr.mostLanes(), kLowRoom) == 0u);

    // 1-lane HBR3 (6.441 Gbps): 1440p60 fits, 1440p75 (7.302) does not; 1440p60 becomes the fallback default.
    Out one;
    initRig(one, proto::kRateHbr3, 1, false, 7, 0, false, false);
    CHECK(bwOf(one) == proto::kRateHbr3);
    CHECK(one.mostLanes() == 1u);
    CHECK(!one.usable(one.edid.modes[i75], bwOf(one), one.mostLanes(), kLowRoom));
    CHECK(one.usable(one.edid.modes[i60], bwOf(one), one.mostLanes(), kLowRoom));
    CHECK(one.usable(one.edid.modes[iFhd], bwOf(one), one.mostLanes(), kLowRoom));
    CHECK(!one.usable(one.edid.modes[i120], bwOf(one), one.mostLanes(), kLowRoom));
    count = one.every(list, 8u, bwOf(one), one.mostLanes(), kLowRoom);
    CHECK(count == 2u);
    CHECK(isMode(list[0], 1920u, 1080u, 59000u, 61000u));
    CHECK(isMode(list[1], 2560u, 1440u, 59000u, 61000u));
    count = one.modes(list, bwOf(one), one.mostLanes(), kLowRoom);
    CHECK(count == 2u);
    CHECK(isMode(list[0], 1920u, 1080u, 59000u, 61000u));
    CHECK(isMode(list[1], 2560u, 1440u, 59000u, 61000u));
    CHECK(one.top(bwOf(one), one.mostLanes(), kLowRoom) == nullptr);

    // 4-lane HBR2 keeps 4K60 but not 4K100 (23.76 Gbps > 17.18 Gbps).
    Out fourHbr2;
    initRig(fourHbr2, proto::kRateHbr2, 4, true, 7, 0, false, false);
    CHECK(fourHbr2.mostLanes() == 4u);
    CHECK(fourHbr2.usable(fourHbr2.edid.modes[i4k60], bwOf(fourHbr2), fourHbr2.mostLanes(), kLowRoom));
    CHECK(!fourHbr2.usable(fourHbr2.edid.modes[i4k100], bwOf(fourHbr2), fourHbr2.mostLanes(), kLowRoom));
    CHECK(fourHbr2.top(bwOf(fourHbr2), fourHbr2.mostLanes(), kLowRoom) == nullptr);
}

static void testSingleMixerClockGate() {
    Out o;
    initRig(o, proto::kRateHbr2, 2, false, 7, 0, false, false);
    const int i75 = findIndex(o, 2560u, 1440u, 74000u, 76000u);
    const int i60 = findIndex(o, 2560u, 1440u, 59000u, 61000u);
    const uint8_t bw = bwOf(o), n = o.mostLanes();
    CHECK(i75 >= 0 && i60 >= 0);

    // 1440p75 needs 319462 kHz and 1440p60 253575 kHz, both under the 337000 kHz boot rate: neither big nor most gates them, even
    // if most was learned low by another mode's failure (the boot rate itself is still there).
    Out t = o;
    const uint32_t mosts[] = {0u, 253574u, 300000u, 319461u, 337000u, 650000u};
    for (uint32_t most : mosts) {
        t.most = most;
        CHECK(t.usable(t.edid.modes[i75], bw, n, kLowRoom));
        CHECK(t.usable(t.edid.modes[i60], bw, n, kLowRoom));
    }

    // 1080p144 (342.5 MHz, 8.220 Gbps fits 2-lane HBR2) needs 359625 kHz: over the 337 MHz boot rate, gated by most.
    const DpTimingMode f144 = m1080p144();
    CHECK(Out::refreshOk(f144));
    CHECK(Out::mdpKhz(f144) == 359625u);
    t = o; t.most = 359624u; CHECK(!t.usable(f144, bw, n, kLowRoom));
    t.most = 359625u; CHECK(t.usable(f144, bw, n, kLowRoom));
    t.most = 0u;      CHECK(t.usable(f144, bw, n, kLowRoom));   // usable, then clocked() raises the MDP clock to 404400
    t.most = 337000u; CHECK(!t.usable(f144, bw, n, kLowRoom));

    // 1080p240 (~242 Hz) is outside the 50..145 Hz range even with a 4-lane HBR3 link and MDP headroom.
    Out fast;
    initRig(fast, proto::kRateHbr3, 4, true, 7, 0, false, false);
    const DpTimingMode f240 = m1080p240();
    CHECK(!Out::refreshOk(f240));
    CHECK(!fast.usable(f240, bwOf(fast), fast.mostLanes(), kLowRoom));

    // A single-mixer mode inside 50..145 Hz whose MDP need is above kMdpMostKhz (650000): rejected while most is unprobed.
    const DpTimingMode m140 = makeMode(660000u, 2560u, 48u, 32u, 80u, 1440u, 3u, 5u, 285u, 0u, 1u, false);
    CHECK(Out::refreshOk(m140));
    CHECK(Out::mdpKhz(m140) > 650000u);
    CHECK(!fast.usable(m140, bwOf(fast), fast.mostLanes(), kLowRoom));
}

static void testDualMixerGates() {
    Out o;
    initRig(o, proto::kRateHbr3, 4, true, 7, 600000, false, false);
    const uint8_t bw = bwOf(o), n = o.mostLanes();
    const int i4k60 = findIndex(o, 3840u, 2160u, 59000u, 61000u);
    const int i4k100 = findIndex(o, 3840u, 2160u, 99000u, 101000u);
    CHECK(bw == proto::kRateHbr3 && n == 4u);
    CHECK(i4k60 >= 0 && i4k100 >= 0);

    // 4K100: two halves, more() true, needs big & 2, twinKhz <= most (519750), 4-lane HBR3 bandwidth.
    CHECK(o.usable(o.edid.modes[i4k100], bw, n, kLowRoom));
    CHECK(o.chosen(static_cast<uint32_t>(i4k100), bw, n, kLowRoom));
    Out t = o;
    t.most = 519750u; CHECK(t.usable(t.edid.modes[i4k100], bw, n, kLowRoom));
    t.most = 519749u; CHECK(!t.usable(t.edid.modes[i4k100], bw, n, kLowRoom));
    t.most = 0u;      CHECK(t.usable(t.edid.modes[i4k100], bw, n, kLowRoom));   // kMdpMostKhz fallback: 650000
    t.most = 300000u; CHECK(!t.usable(t.edid.modes[i4k100], bw, n, kLowRoom));
    for (uint8_t b = 0; b <= 7; ++b) {
        Out u = o;
        u.big = b;
        const bool ok = u.usable(u.edid.modes[i4k100], bw, n, kLowRoom);
        CHECK(ok == ((b & 2u) != 0u));
    }

    // 4K60: more() false, needs big & 1; 4K100 needs big & 2 and is not let in by big & 1 alone.
    CHECK(o.usable(o.edid.modes[i4k60], bw, n, kLowRoom));
    for (uint8_t b = 0; b <= 7; ++b) {
        Out u = o;
        u.big = b;
        const bool ok = u.usable(u.edid.modes[i4k60], bw, n, kLowRoom);
        CHECK(ok == ((b & 1u) != 0u));
    }

    // 2-lane HBR2 and 2-lane HBR3 cannot carry 4K100; 4-lane HBR2 can carry 4K60 but not 4K100.
    Out two;
    initRig(two, proto::kRateHbr2, 2, false, 7, 0, false, false);
    CHECK(!two.usable(two.edid.modes[i4k100], bwOf(two), two.mostLanes(), kLowRoom));
    Out twoHbr3;
    initRig(twoHbr3, proto::kRateHbr3, 2, false, 7, 0, false, false);
    CHECK(twoHbr3.mostLanes() == 2u);
    CHECK(!twoHbr3.usable(twoHbr3.edid.modes[i4k100], bwOf(twoHbr3), twoHbr3.mostLanes(), kLowRoom));
    Out fourHbr2;
    initRig(fourHbr2, proto::kRateHbr2, 4, true, 7, 0, false, false);
    CHECK(fourHbr2.usable(fourHbr2.edid.modes[i4k60], bwOf(fourHbr2), fourHbr2.mostLanes(), kLowRoom));
    CHECK(!fourHbr2.usable(fourHbr2.edid.modes[i4k100], bwOf(fourHbr2), fourHbr2.mostLanes(), kLowRoom));

    // top(): 4K100 is the only halved more() mode on this link; 2K120/2K75 (more() but single mixer) must not win it.
    CHECK(o.top(bw, n, kLowRoom) == &o.edid.modes[i4k100]);
    CHECK(o.uhd(bw, n) == &o.edid.modes[i4k60]);          // 46/47's 3840x2160@60 still found on 4-lane HBR3
    t = o;
    t.most = 500000u;
    CHECK(!t.usable(t.edid.modes[i4k100], bw, n, kLowRoom));
    CHECK(t.top(bw, n, kLowRoom) == nullptr);

    // 2-lane HBR2 carries neither 4K60 nor 4K100, so uhd() finds nothing there either.
    Out twoHbr2;
    initRig(twoHbr2, proto::kRateHbr2, 2, false, 7, 0, false, false);
    CHECK(twoHbr2.uhd(bwOf(twoHbr2), twoHbr2.mostLanes()) == nullptr);
}

static void testDenseRules() {
    Out o;
    initRig(o, proto::kRateHbr3, 4, true, 7, 0, true, false);
    const uint8_t bw = bwOf(o), n = o.mostLanes();
    const int i4k100 = findIndex(o, 3840u, 2160u, 99000u, 101000u);
    const int i4k120 = findIndex(o, 3840u, 2160u, 119000u, 121000u);
    CHECK(i4k100 >= 0 && i4k120 >= 0);

    // 4K120 is dense(): four pipes, big & 4, 4 lanes, twinKhz <= most, DSC sink and TU.
    CHECK(Out::dense(o.edid.modes[i4k120]));
    CHECK(Out::denseRate(o.edid.modes[i4k120], proto::kRateHbr3) == proto::kDscRate);
    CHECK(Out::denseRate(o.edid.modes[i4k120], proto::kRateHbr2) == proto::kDscRate);
    CHECK(Out::denseRate(o.edid.modes[i4k120], proto::kRateHbr) == -1);
    CHECK(o.usable(o.edid.modes[i4k120], bw, n, kLowRoom));
    CHECK(o.chosen(static_cast<uint32_t>(i4k120), bw, n, kLowRoom));

    // No DSC caps: dense() rejects directly; it never falls through to the two-halves path.
    Out noDsc;
    initRig(noDsc, proto::kRateHbr3, 4, true, 7, 0, false, false);
    CHECK(!noDsc.usable(noDsc.edid.modes[i4k120], bw, n, kLowRoom));

    Out t = o;
    t.big = 3;                                   // big & 4 missing
    CHECK(!t.usable(t.edid.modes[i4k120], bw, n, kLowRoom));
    t = o;
    t.most = 311849u;                            // twinKhz(4K120) == 311850
    CHECK(!t.usable(t.edid.modes[i4k120], bw, n, kLowRoom));
    t.most = 311850u;
    CHECK(t.usable(t.edid.modes[i4k120], bw, n, kLowRoom));
    t.most = 0u;
    CHECK(t.usable(t.edid.modes[i4k120], bw, n, kLowRoom));   // kMdpMostKhz fallback

    Out two;
    initRig(two, proto::kRateHbr3, 2, false, 7, 0, true, false);
    CHECK(!two.usable(two.edid.modes[i4k120], bwOf(two), two.mostLanes(), kLowRoom));   // dense needs 4 lanes/4 pipes
}

static void testTopAndScoring() {
    DpTimingMode list[8] = {};

    // 4-lane HBR3, most 500000: 4K100 (519750) and 2K120 (522637) are over the MDP ceiling, 4K60 and 2K75 fit.
    Out capped;
    initRig(capped, proto::kRateHbr3, 4, true, 7, 500000, false, false);
    const int i75 = findIndex(capped, 2560u, 1440u, 74000u, 76000u);
    const int i120 = findIndex(capped, 2560u, 1440u, 119000u, 121000u);
    const int i4k60 = findIndex(capped, 3840u, 2160u, 59000u, 61000u);
    const int i4k100 = findIndex(capped, 3840u, 2160u, 99000u, 101000u);
    CHECK(i75 >= 0 && i120 >= 0 && i4k60 >= 0 && i4k100 >= 0);
    CHECK(!capped.usable(capped.edid.modes[i4k100], bwOf(capped), capped.mostLanes(), kLowRoom));
    CHECK(capped.usable(capped.edid.modes[i4k60], bwOf(capped), capped.mostLanes(), kLowRoom));
    CHECK(!capped.usable(capped.edid.modes[i120], bwOf(capped), capped.mostLanes(), kLowRoom));
    CHECK(capped.usable(capped.edid.modes[i75], bwOf(capped), capped.mostLanes(), kLowRoom));
    unsigned count = capped.every(list, 8u, bwOf(capped), capped.mostLanes(), kLowRoom);
    CHECK(count == 4u);
    CHECK(isMode(list[0], 1920u, 1080u, 59000u, 61000u));
    CHECK(isMode(list[1], 2560u, 1440u, 59000u, 61000u));
    CHECK(isMode(list[2], 3840u, 2160u, 59000u, 61000u));
    CHECK(isMode(list[3], 2560u, 1440u, 74000u, 76000u));   // preferred 2K75 stays the default ahead of larger 4K60
    CHECK(capped.top(bwOf(capped), capped.mostLanes(), kLowRoom) == nullptr);

    // 4-lane HBR3, most 600000, no DSC: 4K100 usable, 4K120 not; 2K120 is usable and, same panel area as the preferred 2K75, is
    // the faster of the two, so score() puts it last. 4K100 remains in the list and top() picks it.
    Out full;
    initRig(full, proto::kRateHbr3, 4, true, 7, 600000, false, false);
    count = full.every(list, 8u, bwOf(full), full.mostLanes(), kLowRoom);
    CHECK(count == 6u);
    CHECK(isMode(list[0], 1920u, 1080u, 59000u, 61000u));
    CHECK(isMode(list[1], 2560u, 1440u, 59000u, 61000u));
    CHECK(isMode(list[2], 2560u, 1440u, 74000u, 76000u));
    CHECK(isMode(list[3], 3840u, 2160u, 59000u, 61000u));
    CHECK(isMode(list[4], 3840u, 2160u, 99000u, 101000u));
    CHECK(isMode(list[5], 2560u, 1440u, 119000u, 121000u));
    CHECK(full.top(bwOf(full), full.mostLanes(), kLowRoom) == &full.edid.modes[i4k100]);
    CHECK(full.score(full.edid.modes[i4k100]) < full.score(full.edid.modes[i75]));   // larger than what it prefers
    CHECK(full.score(full.edid.modes[i120]) > full.score(full.edid.modes[i75]));    // same area, faster

    // No preferred timing: the largest area wins (4K100 over 4K60 / 2K120 / 2K75); 2K75 does not skew 4K scoring.
    Out unpref = full;
    clearPreferred(unpref);
    CHECK(unpref.score(unpref.edid.modes[i4k100]) > unpref.score(unpref.edid.modes[i75]));
    CHECK(unpref.score(unpref.edid.modes[i4k100]) > unpref.score(unpref.edid.modes[i4k60]));
    CHECK(unpref.score(unpref.edid.modes[i4k100]) > unpref.score(unpref.edid.modes[i120]));
    count = unpref.every(list, 8u, bwOf(unpref), unpref.mostLanes(), kLowRoom);
    CHECK(count == 6u);
    CHECK(isMode(list[count - 1u], 3840u, 2160u, 99000u, 101000u));
    CHECK(unpref.top(bwOf(unpref), unpref.mostLanes(), kLowRoom) == &unpref.edid.modes[i4k100]);

    // Preferred 4K100: it is the default, 2K75/2K60/1080p60 remain available, and 2K75 scores below it.
    Out four = full;
    clearPreferred(four);
    four.edid.modes[i4k100].preferred = 1u;
    CHECK(four.score(four.edid.modes[i4k100]) > four.score(four.edid.modes[i75]));
    count = four.every(list, 8u, bwOf(four), four.mostLanes(), kLowRoom);
    CHECK(count == 6u);
    CHECK(isMode(list[count - 1u], 3840u, 2160u, 99000u, 101000u));
    CHECK(four.top(bwOf(four), four.mostLanes(), kLowRoom) == &four.edid.modes[i4k100]);

    // 5K60 in the monitor's table: over 2-lane HBR2, carried by 4-lane HBR3. With most 500000, 5K60 and 4K60 are available,
    // 4K100 is over the ceiling, and the preferred 2K75 remains the default.
    Out with5k;
    initRig(with5k, proto::kRateHbr2, 2, false, 7, 0, false, true);
    const int i5k = findIndex(with5k, 5120u, 2880u, 59000u, 61000u);
    CHECK(i5k >= 0);
    CHECK(!with5k.usable(with5k.edid.modes[i5k], bwOf(with5k), with5k.mostLanes(), kLowRoom));
    Out five;
    initRig(five, proto::kRateHbr3, 4, true, 7, 500000, false, true);
    CHECK(five.usable(five.edid.modes[i5k], bwOf(five), five.mostLanes(), kLowRoom));
    count = five.every(list, 8u, bwOf(five), five.mostLanes(), kLowRoom);
    CHECK(count == 5u);
    CHECK(isMode(list[0], 1920u, 1080u, 59000u, 61000u));
    CHECK(isMode(list[1], 2560u, 1440u, 59000u, 61000u));
    CHECK(isMode(list[2], 3840u, 2160u, 59000u, 61000u));
    CHECK(isMode(list[3], 5120u, 2880u, 59000u, 61000u));
    CHECK(isMode(list[4], 2560u, 1440u, 74000u, 76000u));
    CHECK(five.top(bwOf(five), five.mostLanes(), kLowRoom) == &five.edid.modes[i5k]);

    // No preferred timing + 5K60: 5K60 wins over 4K100 / 2K120 / 2K75, and top() picks it.
    Out big5k;
    initRig(big5k, proto::kRateHbr3, 4, true, 7, 0, false, true);
    clearPreferred(big5k);
    CHECK(big5k.score(big5k.edid.modes[i5k]) > big5k.score(big5k.edid.modes[i4k100]));
    CHECK(big5k.score(big5k.edid.modes[i5k]) > big5k.score(big5k.edid.modes[i75]));
    count = big5k.every(list, 8u, bwOf(big5k), big5k.mostLanes(), kLowRoom);
    CHECK(count == 7u);
    CHECK(isMode(list[count - 1u], 5120u, 2880u, 59000u, 61000u));
    CHECK(big5k.top(bwOf(big5k), big5k.mostLanes(), kLowRoom) == &big5k.edid.modes[i5k]);
}

static void testModesFallback() {
    DpTimingMode list[8] = {};
    Out o;
    initRig(o, proto::kRateHbr2, 2, false, 7, 0, false, false);
    const uint8_t bw = bwOf(o), n = o.mostLanes();
    const int iFhd = findIndex(o, 1920u, 1080u, 59000u, 61000u);
    const int i60 = findIndex(o, 2560u, 1440u, 59000u, 61000u);
    const int i75 = findIndex(o, 2560u, 1440u, 74000u, 76000u);
    CHECK(iFhd >= 0 && i60 >= 0 && i75 >= 0);

    Out plain = o;
    plain.big = 0;
    unsigned count = plain.modes(list, bw, n, kLowRoom);
    CHECK(count == 3u);
    CHECK(isMode(list[0], 1920u, 1080u, 59000u, 61000u));
    CHECK(isMode(list[1], 2560u, 1440u, 59000u, 61000u));
    CHECK(isMode(list[2], 2560u, 1440u, 74000u, 76000u));

    // If the monitor prefers 1080p60, it stays the default and 2K60 is offered before it.
    Out fhdPref = o;
    fhdPref.big = 0;
    clearPreferred(fhdPref);
    fhdPref.edid.modes[iFhd].preferred = 1u;
    count = fhdPref.modes(list, bw, n, kLowRoom);
    CHECK(count == 2u);
    CHECK(isMode(list[0], 2560u, 1440u, 59000u, 61000u));
    CHECK(isMode(list[1], 1920u, 1080u, 59000u, 61000u));
    count = fhdPref.every(list, 8u, bw, n, kLowRoom);
    CHECK(count == 3u);
    CHECK(isMode(list[0], 2560u, 1440u, 59000u, 61000u));
    CHECK(isMode(list[1], 2560u, 1440u, 74000u, 76000u));
    CHECK(isMode(list[2], 1920u, 1080u, 59000u, 61000u));   // preferred 1080p60 is the default, last

    // If the EDID marks 2K60 preferred while 2K75 is offered, big=7 score() still puts 2K75 first: same area, faster.
    Out pref60 = o;
    clearPreferred(pref60);
    pref60.edid.modes[i60].preferred = 1u;
    count = pref60.every(list, 8u, bw, n, kLowRoom);
    CHECK(count == 3u);
    CHECK(isMode(list[0], 1920u, 1080u, 59000u, 61000u));
    CHECK(isMode(list[1], 2560u, 1440u, 59000u, 61000u));
    CHECK(isMode(list[2], 2560u, 1440u, 74000u, 76000u));

    // Monitor EDID without 2K75: 1080p60 first, 2K60 last; 2K60 is the stable default.
    Out no75 = o;
    const int pos75 = findIndex(no75, 2560u, 1440u, 74000u, 76000u);
    CHECK(pos75 == 0);
    removeMode(no75, static_cast<uint32_t>(pos75));
    clearPreferred(no75);
    const int pos60 = findIndex(no75, 2560u, 1440u, 59000u, 61000u);
    CHECK(pos60 >= 0);
    no75.edid.modes[pos60].preferred = 1u;
    count = no75.every(list, 8u, bw, n, kLowRoom);
    CHECK(count == 2u);
    CHECK(isMode(list[0], 1920u, 1080u, 59000u, 61000u));
    CHECK(isMode(list[1], 2560u, 1440u, 59000u, 61000u));
    no75.big = 0;
    count = no75.modes(list, bw, n, kLowRoom);
    CHECK(count == 2u);
    CHECK(isMode(list[0], 1920u, 1080u, 59000u, 61000u));
    CHECK(isMode(list[1], 2560u, 1440u, 59000u, 61000u));
}

static void testPixelMemoryGates() {
    DpTimingMode list[8] = {};
    Out o;
    initRig(o, proto::kRateHbr2, 2, false, 0, 0, false, false);
    const uint8_t bw = bwOf(o), n = o.mostLanes();
    const int iFhd = findIndex(o, 1920u, 1080u, 59000u, 61000u);
    const int i60 = findIndex(o, 2560u, 1440u, 59000u, 61000u);
    const int i75 = findIndex(o, 2560u, 1440u, 74000u, 76000u);
    CHECK(iFhd >= 0 && i60 >= 0 && i75 >= 0);
    CHECK(Out::pixelBytes(o.edid.modes[i75], kTailRoom) == 0u);
    CHECK(!o.usable(o.edid.modes[i75], bw, n, kTailRoom));
    CHECK(!o.usable(o.edid.modes[i60], bw, n, kTailRoom));
    CHECK(o.usable(o.edid.modes[iFhd], bw, n, kTailRoom));
    unsigned count = o.modes(list, bw, n, kTailRoom);
    CHECK(count == 1u && isMode(list[0], 1920u, 1080u, 59000u, 61000u));
    count = o.every(list, 8u, bw, n, kTailRoom);
    CHECK(count == 1u && isMode(list[0], 1920u, 1080u, 59000u, 61000u));
}

static void testChosenSlowest() {
    Out o;
    initRig(o, proto::kRateHbr3, 4, true, 7, 600000, false, false);
    const int i4k100 = findIndex(o, 3840u, 2160u, 99000u, 101000u);
    CHECK(i4k100 >= 0);
    appendMode(o, m4k100b());                   // same size and rate, 1 MHz slower pixels? no: 991000 kHz -> ~100.1 Hz, within 0.5 Hz
    const int i4k100b = static_cast<int>(o.edid.modeCount) - 1;
    const uint8_t bw = bwOf(o), n = o.mostLanes();
    CHECK(i4k100b != i4k100);
    CHECK(o.usable(o.edid.modes[i4k100b], bw, n, kLowRoom));
    CHECK(o.chosen(static_cast<uint32_t>(i4k100), bw, n, kLowRoom));     // lower pixel clock wins for two halves
    CHECK(!o.chosen(static_cast<uint32_t>(i4k100b), bw, n, kLowRoom));
}

int main() {
    testClassification();
    testHwvTwoLaneHbr2();
    testBandwidthGates();
    testSingleMixerClockGate();
    testDualMixerGates();
    testDenseRules();
    testTopAndScoring();
    testModesFallback();
    testPixelMemoryGates();
    testChosenSlowest();
    if (g_failures) {
        std::printf("%d check(s) FAILED\n", g_failures);
        return 1;
    }
    std::printf("all WujiDpHw mode-selection checks passed\n");
    return 0;
}
