// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host ASan+UBSan unit tests for BALDUR (SM8850P / Kaanapali) Iris VPU 4.0:
//   - BaldurVideoCaps.h (kNumVppPipes == 2, 4 codecs, vtIds)
//   - BaldurVideoGeometry.h (VPU 4.0 persist & line formulas: patches 0085, 0087, 0111)
//   - BaldurVideoBuffers.h (16 KiB guard gaps, BUF_PARTIAL in scratch sets)
//   - BaldurVideoLoad.h (2-pipe cycles, budget admission, session table)
//   - BaldurVideoSession.h (HFI_PROP_PIPE == 2 in prepareInput & Reconfigure, patch 0094 EBD immunity)
//   - BaldurVideoSmmuPool.h & BaldurVideoZeroCopy.h (non-contiguous pool, guard gaps, LRU cache)
#include <assert.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <memory>
#include <vector>

#include "../BaldurVideoHw.h"
#include "../BaldurVideoCaps.h"
#include "../BaldurVideoOps.h"
#include "../BaldurVideoLoad.h"
#include "../BaldurVideoHfi.h"
#include "../BaldurVideoGeometry.h"
#include "../BaldurVideoBuffers.h"
#include "../BaldurVideoSmmuPool.h"
#include "../BaldurVideoZeroCopy.h"
#include "../BaldurVideoStreamState.h"
#include "../BaldurVideoDiagnostics.h"
#include "../BaldurVideoSession.h"

using namespace baldurvideo;

static void testCaps() {
  static_assert(caps::kNumVppPipes == 2u, "VPU 4.0 must use 2 VPP pipes");
  assert(caps::kNumVppPipes == 2u);
  assert(caps::kCodecCount == 4u);

  const auto *avc = caps::findById(caps::CodecId::Avc);
  const auto *hevc = caps::findById(caps::CodecId::Hevc);
  const auto *vp9 = caps::findById(caps::CodecId::Vp9);
  const auto *av1 = caps::findById(caps::CodecId::Av1);
  assert(avc && hevc && vp9 && av1);
  assert(strcmp(avc->vtId, "org.unixnu.baldur.video.decoder.avc") == 0);
  assert(strcmp(hevc->vtId, "org.unixnu.baldur.video.decoder.hevc") == 0);
  assert(strcmp(vp9->vtId, "org.unixnu.baldur.video.decoder.vp9") == 0);
  assert(strcmp(av1->vtId, "org.unixnu.baldur.video.decoder.av1") == 0);
  assert(caps::findDecoder(0x61766331u) == avc);
  assert(caps::findDecoder(0x68766331u) == hevc);
  assert(caps::findDecoder(0x76703039u) == vp9);
  assert(caps::findDecoder(0x61763031u) == av1);

  assert(!caps::is10BitPixelFormatSupported(caps::CodecId::Avc, 10u));
  assert(caps::is10BitPixelFormatSupported(caps::CodecId::Avc, 8u));
  assert(caps::is10BitPixelFormatSupported(caps::CodecId::Hevc, 10u));
  assert(caps::is10BitPixelFormatSupported(caps::CodecId::Vp9, 10u));
  assert(caps::is10BitPixelFormatSupported(caps::CodecId::Av1, 10u));
  assert(caps::dimensionsSupported(3840u, 2160u));
  assert(caps::dimensionsSupported(1920u, 1080u));
  assert(!caps::dimensionsSupported(64u, 64u));
  printf("[PASS] BaldurVideoCaps\n");
}

static void testVpu4Geometry() {
  using session::CodecGeometry;
  static_assert(CodecGeometry::kNumVppPipes == 2u, "CodecGeometry pipes must be 2");

  // 1. H.264 1080p 8-bit: hfi_buffer_persist_h264d() == 0x79a00 (498,176 B)
  CodecGeometry avc1080;
  assert(avc1080.configure(caps::CodecId::Avc, 1920u, 1088u, 8u));
  assert(avc1080.persist == 0x79a00u);
  assert(avc1080.persist == 498176u);
  assert(avc1080.line > 0u && avc1080.bin > 0u && avc1080.partial > 0u);
  CodecGeometry avc10;
  assert(!avc10.configure(caps::CodecId::Avc, 1920u, 1088u, 10u));

  // 2. HEVC 1920x1088 8-bit & Main10 (patches 0087 + 0111)
  CodecGeometry hevc8, hevc10;
  assert(hevc8.configure(caps::CodecId::Hevc, 1920u, 1088u, 8u));
  assert(hevc10.configure(caps::CodecId::Hevc, 1920u, 1088u, 10u));
  assert(hevc8.persist >= 0xb3100u && hevc8.persist == 0xb3100u);
  assert(hevc10.persist == 0xb3100u);
  // Patch 0111 commit message: at 1920x1088 with 2 VPP pipes, 8-bit allocates 0x1a1a00,
  // and 10-bit P010 must allocate >= 0x1d7800 (exact doubled size_dpb_opb gives 0x26f200).
  assert(hevc8.line == 0x1a1a00u);
  assert(hevc10.line >= 0x1d7800u);
  assert(hevc10.line == 0x26f200u);
  assert(hevc10.line > hevc8.line);
  assert(hevc10.partial > 0u);

  // HEVC 4K Main10
  CodecGeometry hevc4k8, hevc4k10;
  assert(hevc4k8.configure(caps::CodecId::Hevc, 3840u, 2160u, 8u));
  assert(hevc4k10.configure(caps::CodecId::Hevc, 3840u, 2160u, 10u));
  assert(hevc4k10.line > hevc4k8.line);

  // 3. VP9 1920x1088 8-bit & 10-bit (mainline vpu4x + patch 0111)
  CodecGeometry vp9_8, vp9_10;
  assert(vp9_8.configure(caps::CodecId::Vp9, 1920u, 1088u, 8u));
  assert(vp9_10.configure(caps::CodecId::Vp9, 1920u, 1088u, 10u));
  assert(vp9_8.persist == 18190080u);
  assert(vp9_10.persist == 18190080u);
  assert(vp9_10.line > vp9_8.line);
  assert(vp9_10.partial > 0u);

  // 4. AV1 1920x1088 & 3840x2160 8-bit & 10-bit (patch 0085: SIZE_AV1D_ARP=9728 + BUF_PARTIAL)
  CodecGeometry av1_8, av1_10, av1_4k;
  assert(av1_8.configure(caps::CodecId::Av1, 1920u, 1088u, 8u));
  assert(av1_10.configure(caps::CodecId::Av1, 1920u, 1088u, 10u));
  assert(av1_4k.configure(caps::CodecId::Av1, 3840u, 2160u, 10u));
  // Verify AV1 persist includes SIZE_AV1D_ARP (9728) + SIZE_AV1D_METADATA (512) * 16 pics:
  // Without ARP it was 1,865,728; with ARP (16 * 9728 = 155,648) it is 2,021,376 (0x1ed800).
  assert(av1_8.persist == 2021376u);
  assert(av1_10.persist == 0x1ed800u);
  assert(av1_8.persist - 1865728u == 16u * 9728u);
  assert(av1_8.partial > 0u && av1_10.partial > 0u && av1_4k.partial > 0u);
  assert(av1_8.line > 0u && av1_4k.line > av1_8.line);

  printf("[PASS] BaldurVideoGeometry VPU 4.0 (avc persist=%#x, hevc8 line=%#x, hevc10 line=%#x, vp9 persist=%u, av1 persist=%#x)\n",
         avc1080.persist, hevc8.line, hevc10.line, vp9_8.persist, av1_8.persist);
}

static void testBuffersAndLoad() {
  static_assert(vload::kPipes == 2ull, "vload must use 2 pipes");
  assert(vload::kPipes == 2ull);

  // Verify layout guard gaps & BUF_PARTIAL presence for all 4 codecs.
  const struct { caps::CodecId id; uint32_t w, h, depth; } cases[] = {
    {caps::CodecId::Avc,  1920u, 1088u, 8u},
    {caps::CodecId::Hevc, 1920u, 1088u, 10u},
    {caps::CodecId::Vp9,  1920u, 1088u, 10u},
    {caps::CodecId::Av1,  3840u, 2160u, 10u},
  };
  for (const auto &c : cases) {
    session::Layout layout;
    assert(layout.initCodec(c.id, c.w, c.h, c.depth, 6u));
    assert(layout.arenaBytes() > 0u);
    assert(layout.arenaBytes() <= session::kArenaBytes);
    assert(layout.find(session::Partial, 0u) != nullptr);
    assert(layout.find(session::Partial, 1u) != nullptr);
    // Check 16 KiB unmapped guard gap after every buffer!
    for (unsigned i = 0u; i < layout.used; ++i) {
      const auto &b = layout.buf[i];
      const uint32_t mappedEnd = (b.off + ((b.capacity + 4095u) & ~4095u));
      const uint32_t guardStartPage = ((b.off + ((b.capacity + 16383u) & ~16383u)) / 4096u);
      assert(mappedEnd / 4096u <= guardStartPage);
      for (unsigned gp = 0u; gp < 4u; ++gp) {
        assert(!layout.mapped(guardStartPage + gp));
      }
      if (i + 1u < layout.used) {
        assert(layout.buf[i + 1u].off >= (guardStartPage + 4u) * 4096u);
      }
    }
  }

  // Test vload::Budget & Sessions
  vload::Budget b;
  vload::Demand d1;
  d1.kind = 0x68766331u;
  d1.kindLimit = 2u;
  d1.mbpf = vload::mbpf(3840u, 2160u);
  d1.fps = 60u;
  d1.decoder = true;
  d1.measured = true;
  assert(d1.cycles() > 0ull);
  assert(b.admit(d1) == vload::Admit::Ok && b.add(&d1));
  assert(b.admit(d1) == vload::Admit::Ok && b.add(&d1));
  assert(b.admit(d1) == vload::Admit::Kind);
  b.remove(&d1);
  b.remove(&d1);
  assert(b.count == 0u);

  vload::Sessions s;
  uint32_t sid1 = 0u;
  assert(s.acquire(&sid1) == 0 && sid1 != 0u);
  assert(s.start(sid1));
  assert(s.closing(sid1, true) == -16);
  assert(s.closing(sid1, false) == 0);
  s.closed(sid1, true); // poisoned stays occupied
  assert(s.index(sid1) < 0);
  printf("[PASS] BaldurVideoBuffers & BaldurVideoLoad\n");
}

/* ---- Mock HFI Firmware Owner for BaldurVideoSession.h ---- */
struct MockHw {
  uint64_t timeUs = 1000000ull;
  uint64_t nowUs() const { return timeUs; }
  void sleepMs(uint32_t ms) { timeUs += uint64_t(ms) * 1000ull; }
  void barrier() const {}
  void stage(int, const char *) const {}
  void note(const char *, ...) const {}
};

struct MockOwner {
  MockHw hw;
  hfi::Mem mem;
  hfi::Ids ids;
  hfi::Router router;
  struct { uint32_t fsr = 0u; } rep;
  uint32_t tx[hfi::kBufferWords] = {};
  uint32_t rx[hfi::kBufferWords] = {};
  unsigned rxEvents = 0u;
  unsigned watchdogSamples = 0u;
  uint32_t watchdogSeen = 0u;
  std::vector<uint32_t> ucBuf;

  // Recorded HFI_PROP_PIPE values observed in TX commands
  std::vector<uint32_t> observedPipes;
  // Stale flags to echo on Bitstream EBD (Patch 0094 test!)
  uint32_t ebdEchoFlags = 0u;
  uint32_t rawFbdFlags = 0u;
  uint32_t sessionId = 0u;
  uint32_t pscW = 1920u, pscH = 1088u, pscDepth = 10u, pscN = 4u;
  bool pscSent = false;
  uint32_t lastQueuedRawIova = 0u, lastQueuedRawIdx = 0u, lastQueuedRawSize = 0u;
  bool haveQueuedRaw = false;
  uint64_t pendingFrameTok = 0ull;
  bool havePendingFrame = false;

  MockOwner() : ucBuf(BALDUR_HFI_UC_BACKED_BYTES / 4u, 0u) {
    mem.uc = ucBuf.data();
    mem.iova = BALDUR_VIDEO_IOVA_BASE;
    hfi::initQueues(mem);
  }

  void pushMsg(const uint32_t *pkt, uint32_t bytes) {
    const int rc = hfi::write(mem, hfi::kMsgq, pkt, bytes, [] {});
    assert(rc == 0);
  }

  void replyPsc(uint32_t sid) {
    uint32_t m[hfi::kBufferWords] = {};
    hfi::Ids fwIds{100u, 100u};
    hfi::begin(m, sid, fwIds);
    const uint32_t res = (pscW << 16) | pscH;
    const uint32_t crop[2] = {0u, 8u}; // 1920x1080 active inside 1920x1088 coded
    const uint32_t depth = (pscDepth << 16) | pscDepth;
    const uint32_t n = pscN;
    hfi::add(m, 0x03000103u, 0u, 1u, &res, 1u, fwIds, 1u);
    hfi::add(m, 0x03000105u, 0u, 13u, crop, 2u, fwIds, 1u);
    hfi::add(m, 0x0300010fu, 0u, 1u, &depth, 1u, fwIds, 1u);
    hfi::add(m, 0x03000124u, 0u, 1u, &n, 1u, fwIds, 1u);
    hfi::add(m, session::Settings, 1u, 0u, nullptr, 0u, fwIds, 1u);
    pushMsg(m, m[0]);
  }

  void replyBuffer(uint32_t sid, uint32_t port, const uint32_t vIn[16], uint32_t flags,
                   uint32_t dataSize, uint32_t pictureType = 0u) {
    uint32_t m[hfi::kBufferWords] = {};
    hfi::Ids fwIds{200u, 200u};
    hfi::begin(m, sid, fwIds);
    if (pictureType) {
      hfi::add(m, 0x03000162u, 0u, 1u, &pictureType, 1u, fwIds, 2u);
    }
    uint32_t v[16];
    memcpy(v, vIn, sizeof(v));
    v[7] = dataSize;
    v[10] = flags;
    hfi::add(m, session::Buffers, 1u, 5u, v, 16u, fwIds, port);
    pushMsg(m, m[0]);
  }

  void replySimple(uint32_t sid, uint32_t type, uint32_t port, uint32_t flags = 1u) {
    uint32_t m[hfi::kBufferWords] = {};
    hfi::Ids fwIds{300u, 300u};
    hfi::begin(m, sid, fwIds);
    hfi::add(m, type, flags, 0u, nullptr, 0u, fwIds, port);
    pushMsg(m, m[0]);
  }

  int send(uint32_t bytes, const char *) {
    const int rc = hfi::write(mem, hfi::kCmdq, tx, bytes, [] {});
    assert(rc == 0);
    // Simulate firmware consuming command queue immediately.
    uint32_t cmd[hfi::kBufferWords] = {};
    uint32_t got = 0u;
    assert(hfi::read(mem, hfi::kCmdq, cmd, sizeof(cmd), &got, [] {}) == 0);
    const uint32_t sid = cmd[1];
    uint32_t at = 32u;
    for (unsigned i = 0u; i < cmd[7]; ++i) {
      const uint32_t *p = cmd + at / 4u;
      const uint32_t type = p[1], port = p[4];
      if (type == session::Open) {
        sessionId = p[8];
      } else if (type == hfi::kHfiPropPipe) {
        observedPipes.push_back(p[8]);
      } else if (type == session::Buffers) {
        const uint32_t *v = p + 8;
        const bool isRelease = (v[10] & 1u) != 0u;
        if (isRelease) {
          // For Bitstream release, also test stale 0x10 bit tolerance; for others send clean 0x1.
          const uint32_t relFlags = (v[0] == session::Bitstream) ? (1u | 0x10u) : 1u;
          replyBuffer(sid, port, v, relFlags, 0u);
        } else if (v[0] == session::Bitstream) {
          if (!pscSent) {
            pscSent = true;
            replyPsc(sid);
          }
          // Echo Patch 0094 stale flags on returned Bitstream EBD!
          replyBuffer(sid, port, v, ebdEchoFlags, 0u);
          pendingFrameTok = uint64_t(v[8]) | (uint64_t(v[9]) << 32);
          havePendingFrame = true;
          if (haveQueuedRaw) {
            uint32_t rv[16] = {session::Raw, lastQueuedRawIdx, lastQueuedRawIova, 0u, 0u, lastQueuedRawSize,
                               0u, lastQueuedRawSize, uint32_t(pendingFrameTok), uint32_t(pendingFrameTok >> 32),
                               rawFbdFlags, 0u, 0u, 0u, 0u, 0u};
            replyBuffer(sid, 2u, rv, rawFbdFlags, lastQueuedRawSize, 1u /* I-frame */);
            haveQueuedRaw = false;
            havePendingFrame = false;
          }
        } else if (v[0] == session::Raw) {
          if (havePendingFrame) {
            uint32_t rv[16];
            memcpy(rv, v, sizeof(rv));
            rv[8] = uint32_t(pendingFrameTok);
            rv[9] = uint32_t(pendingFrameTok >> 32);
            replyBuffer(sid, 2u, rv, rawFbdFlags, v[5], 1u);
            havePendingFrame = false;
          } else {
            lastQueuedRawIdx = v[1];
            lastQueuedRawIova = v[2];
            lastQueuedRawSize = v[5];
            haveQueuedRaw = true;
          }
        }
      } else if (type == session::Drain) {
        replySimple(sid, session::Drain, 1u, 1u);
        uint32_t m[hfi::kBufferWords] = {};
        hfi::Ids fwIds{400u, 400u};
        hfi::begin(m, sid, fwIds);
        hfi::add(m, 0x06000006u, 0u, 0u, nullptr, 0u, fwIds, 2u); // LAST info
        pushMsg(m, m[0]);
      } else if (type == session::Stop) {
        replySimple(sid, session::Stop, port, 1u);
      } else if (type == session::Close) {
        replySimple(sid, session::Close, 0u, 1u);
      }
      at += p[0];
    }
    return kOk;
  }

  void drainDebug() {}
  void packetTrace(const char *, unsigned, const uint32_t *, uint32_t) {}
  uint32_t readWrapperIntrStatus() const { return 0u; }
  uint32_t checkSmmuFault() const { return 0u; }
};

static void testSessionVpu4AndPatch0094() {
  // 1. Happy path: HEVC Main10 1920x1080 (coded 1920x1088) with Patch 0094 stale EBD flags!
  {
    MockOwner owner;
    // VPU 4.0 echoes stale error (0x20000000) + readonly (0x10) + picture bits (0xc0) on Bitstream EBD!
    owner.ebdEchoFlags = 0x200000d0u;

    session::Layout layout;
    assert(layout.initCodec(caps::CodecId::Hevc, 1920u, 1088u, 10u, 4u));
    std::vector<uint8_t> arena(layout.arenaBytes(), 0u);
    layout.place(BALDUR_VIDEO_ARENA_BASE, arena.data());

    session::Session<MockOwner> sess(owner, layout);
    sess.sessionId = 0x56340001u;
    sess.streaming = true;
    sess.initialRawCount = 2u;
    sess.activeWidth = 1920u;
    sess.activeHeight = 1080u;
    sess.expectedDepth = 10u;
    sess.expectedProfile = 2u;
    sess.expectedLevel = 123u;
    sess.psc.depth = (10u << 16) | 10u;
    sess.psc.resolution = (1920u << 16) | 1088u;
    sess.psc.n = 4u;
    sess.initialPsc = sess.psc;

    assert(sess.prepareInput() == 0);
    assert(owner.observedPipes.size() == 1u);
    assert(owner.observedPipes[0] == 2u); // HFI_PROP_PIPE == 2 in prepareInput()!

    const uint8_t au1[64] = {0, 0, 0, 1, 0x26, 0x01};
    assert(sess.nativeInput(0x56340001u, au1, sizeof(au1), 1111ull));
    assert(sess.transaction() == 0);
    assert(owner.observedPipes.size() == 2u);
    assert(owner.observedPipes[0] == 2u);
    assert(owner.observedPipes[1] == 2u); // HFI_PROP_PIPE == 2 in Reconfigure!

    // Pump EBD (with stale 0x200000d0 flags!) + FBD
    assert(sess.pump() == 0);
    assert(sess.r.error == 0);
    assert(sess.r.ebd == 1u);
    assert(!layout.find(session::Bitstream, 0u)->readonly);
    session::Session<MockOwner>::OutputFrame out;
    assert(sess.popOutput(out));
    assert(out.token == 1111ull);
    assert(sess.releaseOutput(out.index, out.token) == 0);

    // Submit a second AU -> verify Patch 0094 EBD immunity again on streaming submit
    assert(sess.streamSubmit(au1, sizeof(au1), 2222ull) == 0);
    assert(sess.pump() == 0);
    assert(sess.r.error == 0);
    assert(sess.r.ebd == 2u);
    assert(sess.popOutput(out));
    assert(out.token == 2222ull);
    assert(sess.releaseOutput(out.index, out.token) == 0);

    // Drain + clean shutdown
    assert(sess.beginDrain() == 0);
    assert(sess.pump() == 0);
    assert(sess.drainStatus() == 1);
    assert(sess.shutdown(true) == 0);
    assert(sess.r.stopRaw && sess.r.stopInput && sess.r.closed);
  }

  // 2. Verify Bitstream EBD STILL rejects unexpected v[10] & 1 (release-done bit when not releasing)!
  {
    MockOwner owner;
    owner.ebdEchoFlags = 0x1u; // unexpected release-done bit!
    session::Layout layout;
    assert(layout.initCodec(caps::CodecId::Hevc, 1920u, 1088u, 10u, 4u));
    std::vector<uint8_t> arena(layout.arenaBytes(), 0u);
    layout.place(BALDUR_VIDEO_ARENA_BASE, arena.data());

    session::Session<MockOwner> sess(owner, layout);
    sess.sessionId = 0x56340002u;
    sess.initialRawCount = 2u;
    sess.activeWidth = 1920u;
    sess.activeHeight = 1080u;
    sess.expectedDepth = 10u;
    sess.psc.depth = (10u << 16) | 10u;
    sess.psc.resolution = (1920u << 16) | 1088u;
    sess.psc.n = 4u;
    sess.initialPsc = sess.psc;

    assert(sess.prepareInput() == 0);
    const uint8_t au1[32] = {0, 0, 0, 1, 0x26, 0x01};
    assert(sess.nativeInput(0x56340002u, au1, sizeof(au1), 3333ull));
    const int rc = sess.transaction();
    assert(rc == kErrHfi || sess.pump() == kErrHfi);
    assert(sess.r.error == kErrHfi);
  }

  // 3. Verify Raw FBD STILL rejects error flag 0x20000000 (Patch 0094 only exempts Bitstream!)
  {
    MockOwner owner;
    owner.ebdEchoFlags = 0x20000010u; // ignored on Bitstream
    owner.rawFbdFlags = 0x20000000u;  // MUST fail on Raw!
    session::Layout layout;
    assert(layout.initCodec(caps::CodecId::Hevc, 1920u, 1088u, 10u, 4u));
    std::vector<uint8_t> arena(layout.arenaBytes(), 0u);
    layout.place(BALDUR_VIDEO_ARENA_BASE, arena.data());

    session::Session<MockOwner> sess(owner, layout);
    sess.sessionId = 0x56340003u;
    sess.initialRawCount = 2u;
    sess.activeWidth = 1920u;
    sess.activeHeight = 1080u;
    sess.expectedDepth = 10u;
    sess.psc.depth = (10u << 16) | 10u;
    sess.psc.resolution = (1920u << 16) | 1088u;
    sess.psc.n = 4u;
    sess.initialPsc = sess.psc;

    assert(sess.prepareInput() == 0);
    const uint8_t au1[32] = {0, 0, 0, 1, 0x26, 0x01};
    assert(sess.nativeInput(0x56340003u, au1, sizeof(au1), 4444ull));
    assert(sess.transaction() == 0);
    assert(sess.pump() == kErrHfi);
    assert(sess.r.error == kErrHfi);
  }

  printf("[PASS] BaldurVideoSession (HFI_PROP_PIPE==2 x2, Patch 0094 EBD immunity + Raw/release-bit enforcement)\n");
}

static void testSmmuPoolAndZeroCopy() {
  // 1. Non-contiguous 4 KiB page-table pool covering [0x40000000, 0xe0000000)
  auto pool = std::make_unique<vsmmu::Pool>();
  const unsigned totalPages = vsmmu::kMaxPoolTablePages; // 1284
  std::vector<uint64_t> ptBacking(size_t(totalPages) * 512u, 0ull);
  std::vector<uint64_t *> ptVas(totalPages);
  std::vector<uint64_t> ptPas(totalPages);
  // Deliberately non-contiguous physical addresses (reverse stride + gaps)!
  for (unsigned i = 0u; i < totalPages; ++i) {
    ptVas[i] = ptBacking.data() + size_t(i) * 512u;
    ptPas[i] = 0x100000000ull + uint64_t(totalPages - 1u - i) * 8192ull;
  }
  assert(pool->initPages(ptVas.data(), ptPas.data(), totalPages, 1ull << 40));
  assert(pool->rootPa() == ptPas[0]);

  // Map UC region + verify walk
  std::vector<uint64_t> ucPas(vsmmu::kUcPages);
  for (unsigned i = 0u; i < vsmmu::kUcPages; ++i)
    ucPas[i] = 0x200000000ull + uint64_t(i) * 4096ull;
  const uint64_t scratchPa = 0x200f00000ull;
  assert(pool->mapUcRegion(ucPas.data(), vsmmu::kUcPages, scratchPa, [](const void *, size_t) {}));
  assert(pool->walk(BALDUR_VIDEO_IOVA_BASE + 0x123u) == ucPas[0] + 0x123u);
  assert(pool->walk(BALDUR_VIDEO_IOVA_BASE + BALDUR_HFI_UC_BACKED_BYTES) == scratchPa);
  assert(pool->walk(BALDUR_VIDEO_IOVA_BASE + BALDUR_HFI_UC_DECLARED_BYTES - 4096u) == scratchPa);

  // Map HEVC 1080p 10-bit session arena & verify every mapped page AND every 16 KiB guard page!
  session::Layout layout;
  assert(layout.initCodec(caps::CodecId::Hevc, 1920u, 1088u, 10u, 4u));
  vsmmu::IovaSpace<BALDUR_VIDEO_ARENA_BASE, BALDUR_VIDEO_IOVA_LIMIT> arenaSpace;
  const uint32_t span = layout.arenaBytes();
  const uint32_t arenaIova = arenaSpace.take(span);
  assert(arenaIova == BALDUR_VIDEO_ARENA_BASE);
  layout.place(arenaIova, nullptr);

  const unsigned arenaPages = span / 4096u;
  std::vector<uint64_t> arenaPas(arenaPages);
  for (unsigned i = 0u; i < arenaPages; ++i)
    arenaPas[i] = 0x300000000ull + uint64_t(i) * 4096ull;
  assert(pool->buildArena(layout, arenaPas.data(), span));

  unsigned mappedCnt = 0u, guardCnt = 0u;
  for (unsigned i = 0u; i < arenaPages; ++i) {
    const uint64_t walked = pool->walk(arenaIova + 4096u * i);
    if (layout.mapped(i)) {
      assert(walked == arenaPas[i]);
      ++mappedCnt;
    } else {
      assert(walked == 0ull);
      ++guardCnt;
    }
  }
  assert(mappedCnt > 0u && guardCnt > 0u);

  // Clear arena and verify every page faults (0)
  pool->clearArena(layout, span);
  for (unsigned i = 0u; i < arenaPages; ++i)
    assert(pool->walk(arenaIova + 4096u * i) == 0ull);
  arenaSpace.give(arenaIova, span);
  assert(arenaSpace.take(span) == BALDUR_VIDEO_ARENA_BASE);

  // 2. Zero-copy L1[1] cache + SMMU map/unmap + LRU eviction
  vsmmu::IovaSpace<BALDUR_VIDEO_ZEROCOPY_BASE, BALDUR_VIDEO_ZEROCOPY_END> zcSpace;
  const uint32_t frameBytes = 3u * 4096u; // 12 KiB test frame
  const uint32_t zcBase = zcSpace.take(2u * frameBytes);
  assert(zcBase == BALDUR_VIDEO_ZEROCOPY_BASE);

  zerocopy::Slots slots;
  assert(slots.configure(frameBytes, zcBase, 2u * frameBytes));
  assert(slots.window.count == 2u);

  int mdA = 1, mdB = 2, mdC = 3;
  uint32_t iova = 0u;
  assert(slots.tryHit(&mdA, 0u, frameBytes, &iova) == -1);
  auto rA = slots.planBind(&mdA, frameBytes);
  assert(rA.status == zerocopy::ReserveStatus::Free && rA.slot == 0);
  const uint32_t iovaA = slots.window.slotIova(0u);
  for (unsigned p = 0u; p < 3u; ++p)
    assert(pool->map(iovaA + p * 4096u, 0x400000000ull + p * 4096ull));
  slots.commit(0u, &mdA, 0u, frameBytes, 3u, &mdA);

  // In-flight hit must return -2 (busy)
  assert(slots.tryHit(&mdA, 0u, frameBytes, &iova) == -2);
  assert(!slots.canUnbind(0u));
  assert(slots.releaseInFlight(0u));
  assert(slots.canUnbind(0u));
  // Now hit succeeds and marks in-flight again
  assert(slots.tryHit(&mdA, 0u, frameBytes, &iova) == 0 && iova == iovaA);
  assert(slots.releaseInFlight(0u));

  // Bind mdB into slot 1, keep slot 1 in-flight
  auto rB = slots.planBind(&mdB, frameBytes);
  assert(rB.status == zerocopy::ReserveStatus::Free && rB.slot == 1);
  slots.commit(1u, &mdB, 0u, frameBytes, 3u, &mdB);

  // Bind mdC must evict idle slot 0 (mdA), NEVER in-flight slot 1 (mdB)!
  auto rC = slots.planBind(&mdC, frameBytes);
  assert(rC.status == zerocopy::ReserveStatus::Evict && rC.slot == 0 && rC.evictedHandle == &mdA);
  pool->unmap(rC.evictedIova, rC.evictedPages);
  assert(pool->walk(iovaA) == 0ull);
  slots.clearSlot(0u);

  // DirectAttributes check for NV12 & P010
  const auto a8 = zerocopy::directAttributes(1920u, 1080u, 1920u, 1088u, 8u);
  assert(a8.bytesPerRowAlignment == 128u && a8.planeAlignment == 4096u && a8.extendedPixelsBottom == 8u);
  const auto a10 = zerocopy::directAttributes(1920u, 1080u, 1920u, 1088u, 10u);
  assert(a10.bytesPerRowAlignment == 256u && a10.planeAlignment == 4096u && a10.extendedPixelsBottom == 8u);

  printf("[PASS] BaldurVideoSmmuPool & BaldurVideoZeroCopy (mapped=%u guard=%u poolUsed=%u/%u)\n",
         mappedCnt, guardCnt, pool->usedPages, pool->pageCount);
}

int main() {
  testCaps();
  testVpu4Geometry();
  testBuffersAndLoad();
  testSessionVpu4AndPatch0094();
  testSmmuPoolAndZeroCopy();
  printf("ALL BALDUR VPU 4.0 HOST TESTS PASSED!\n");
  return 0;
}
