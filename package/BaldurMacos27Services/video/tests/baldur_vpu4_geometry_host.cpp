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
#include "../BaldurVideoStreamState.h"
#include "../BaldurVideoSmmuPool.h"
#include "../BaldurVideoZeroCopy.h"
#include "../BaldurVideoStreamState.h"
#include "../BaldurVideoDiagnostics.h"
#include "../BaldurVideoSession.h"
#include "../vt/BaldurVideoVTContract.h"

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

static void testChunkedArenaMappingAndRollback() {
  constexpr uint32_t kMaxDmaChunkBytes = 16u << 20;
  constexpr unsigned kMaxArenaChunks = 256u;
  constexpr uint64_t kRamBasePa = 0x880000000ull; // SM8850P 16 GiB RAM starts above 32 GiB (requires >=36-bit OAS)
  constexpr uint64_t kOas36Limit = 1ull << 36;    // 64 GiB

  auto pool = std::make_unique<vsmmu::Pool>();
  const unsigned totalPages = vsmmu::kMaxPoolTablePages; // 1284
  std::vector<uint64_t> ptBacking(size_t(totalPages) * 512u, 0ull);
  std::vector<uint64_t *> ptVas(totalPages);
  std::vector<uint64_t> ptPas(totalPages);
  for (unsigned i = 0u; i < totalPages; ++i) {
    ptVas[i] = ptBacking.data() + size_t(i) * 512u;
    ptPas[i] = kRamBasePa + uint64_t(i) * 4096ull;
  }
  assert(pool->initPages(ptVas.data(), ptPas.data(), totalPages, kOas36Limit));
  // Verify OAS=36 admits 16 GiB RAM [0x8_8000_0000, 0xC_8000_0000), last valid page,
  // and rejects 0, unaligned, >= 64 GiB, and wraparound addresses near UINT64_MAX (P2-3).
  assert(pool->validPa(0x880000000ull));
  assert(pool->validPa(0xc7ffff000ull));
  assert(pool->validPa(kOas36Limit - 4096ull));
  assert(!pool->validPa(0ull));
  assert(!pool->validPa(4095ull));
  assert(!pool->validPa(4097ull));
  assert(!pool->validPa(kOas36Limit - 4095ull));
  assert(!pool->validPa(kOas36Limit));
  assert(!pool->validPa(kOas36Limit + 4096ull));
  assert(!pool->validPa(UINT64_MAX - 4095ull));
  assert(!pool->validPa(UINT64_MAX));
  // Direct static validPa(pa, paLimit) edge cases including high limits and small limits.
  static_assert(vsmmu::Pool::validPa(kOas36Limit - 4096ull, kOas36Limit), "last valid page");
  static_assert(!vsmmu::Pool::validPa(kOas36Limit, kOas36Limit), "exact limit rejected");
  static_assert(!vsmmu::Pool::validPa(UINT64_MAX - 4095ull, kOas36Limit), "wraparound PA rejected");
  static_assert(!vsmmu::Pool::validPa(UINT64_MAX - 4095ull, UINT64_MAX), "highest aligned page wraps 64-bit end");
  static_assert(vsmmu::Pool::validPa(UINT64_MAX - 4095ull - 4096ull, UINT64_MAX), "last full page below UINT64_MAX");
  static_assert(!vsmmu::Pool::validPa(4096ull, 4096ull), "pa == limit rejected");
  static_assert(!vsmmu::Pool::validPa(4096ull, 0ull), "zero limit rejected");

  vsmmu::IovaSpace<BALDUR_VIDEO_ARENA_BASE, BALDUR_VIDEO_IOVA_LIMIT> arenaSpace;

  const struct {
    const char *label;
    caps::CodecId id;
    uint32_t w, h, depth, minDpb;
  } matrix[] = {
    {"4K AV1 8-bit",   caps::CodecId::Av1,  3840u, 2160u,  8u, 11u},
    {"4K AV1 10-bit",  caps::CodecId::Av1,  3840u, 2160u, 10u, 11u},
    {"4K HEVC 8-bit",  caps::CodecId::Hevc, 3840u, 2176u,  8u, 16u},
    {"4K HEVC 10-bit", caps::CodecId::Hevc, 3840u, 2176u, 10u, 16u},
    {"1080p AVC 8b",   caps::CodecId::Avc,  1920u, 1088u,  8u, 16u},
    {"1080p HEVC 10b", caps::CodecId::Hevc, 1920u, 1088u, 10u,  6u},
    {"8K HEVC 8-bit",  caps::CodecId::Hevc, 7680u, 4320u,  8u,  6u},
    {"8K AV1 8-bit",   caps::CodecId::Av1,  7680u, 4320u,  8u, 11u},
  };

  for (const auto &tc : matrix) {
    session::Layout layout;
    assert(layout.initCodec(tc.id, tc.w, tc.h, tc.depth, tc.minDpb));
    const uint32_t span = layout.arenaBytes();
    assert(span > 0u && span <= session::kArenaBytes);
    const uint32_t iova = arenaSpace.take(span);
    assert(iova == BALDUR_VIDEO_ARENA_BASE);
    layout.place(iova, nullptr); // Chunked kernel path: no single contiguous arena VA!
    pool->unmap(iova, span / 4096u);

    std::vector<std::vector<uint8_t>> cpuBufs;
    std::vector<uint64_t> expectedPa(span / 4096u, 0ull);
    uint64_t nextPa = kRamBasePa + 0x10000000ull; // 0x8_9000_0000
    unsigned chunks = 0u;
    uint32_t backed = 0u;
    uint32_t maxChunk = 0u;
    uint32_t maxDmaChunk = 0u;

    for (unsigned bi = 0u; bi < layout.used; ++bi) {
      auto &b = layout.buf[bi];
      const uint32_t alignedCap = session::Layout::bufferMappedBytes(b);
      const bool needsCpu = session::Layout::bufferNeedsCpu(b.type);
      const uint32_t maxStep = needsCpu ? alignedCap : kMaxDmaChunkBytes;

      if (needsCpu) {
        cpuBufs.emplace_back(alignedCap, 0u);
        b.va = cpuBufs.back().data();
        // Exercise CPU read/write at head & tail of every Bitstream and Raw buffer.
        const uint8_t tag = uint8_t((bi + 1u) & 0xffu);
        uint8_t *va = const_cast<uint8_t *>(layout.bufferCpu(b));
        assert(va == b.va);
        va[0] = tag;
        va[b.capacity - 1u] = uint8_t(~tag);
        assert(va[0] == tag && va[b.capacity - 1u] == uint8_t(~tag));
      } else {
        assert(b.va == nullptr && layout.bufferCpu(b) == nullptr);
      }

      for (uint32_t done = 0u; done < alignedCap;) {
        uint32_t chunkBytes = alignedCap - done;
        if (chunkBytes > maxStep) chunkBytes = maxStep;
        assert(chunks < kMaxArenaChunks);
        ++chunks;
        backed += chunkBytes;
        if (chunkBytes > maxChunk) maxChunk = chunkBytes;
        if (!needsCpu && chunkBytes > maxDmaChunk) maxDmaChunk = chunkBytes;

        const unsigned chunkPages = chunkBytes / 4096u;
        std::vector<uint64_t> slicePas(chunkPages);
        const unsigned basePage = (b.off + done) / 4096u;
        for (unsigned p = 0u; p < chunkPages; ++p) {
          slicePas[p] = nextPa;
          expectedPa[basePage + p] = nextPa;
          nextPa += 4096ull;
        }
        assert(pool->mapArenaSlice(iova + b.off + done, slicePas.data(), chunkPages));
        done += chunkBytes;
      }
    }

    assert(chunks <= kMaxArenaChunks);
    assert(maxDmaChunk <= kMaxDmaChunkBytes);
    assert(backed == layout.mappedBytes());
    assert(backed < span); // Physical pages saved on 16 KiB guard gaps & 2 MiB rounding
    assert(pool->verifyArenaGuards(layout, span));

    // Independently verify every single mapped page and every unmapped guard gap page!
    const unsigned totalArenaPages = span / 4096u;
    unsigned mappedCount = 0u, guardCount = 0u;
    for (unsigned p = 0u; p < totalArenaPages; ++p) {
      const uint64_t got = pool->walk(iova + 4096u * p);
      assert(got == expectedPa[p]);
      if (expectedPa[p]) ++mappedCount;
      else ++guardCount;
    }
    assert(mappedCount == backed / 4096u && guardCount > 0u);

    printf("  [METRIC] %-14s: span=%6.2f MiB -> backed=%6.2f MiB (saved=%4.2f MiB) chunks=%3u maxChunk=%5.2f MiB (maxDma=%5.2f MiB)\n",
           tc.label, double(span) / 1048576.0, double(backed) / 1048576.0,
           double(span - backed) / 1048576.0, chunks,
           double(maxChunk) / 1048576.0, double(maxDmaChunk) / 1048576.0);

    // Clean teardown and verify complete unmap + IOVA reclamation.
    pool->clearArena(layout, span);
    for (unsigned p = 0u; p < totalArenaPages; ++p)
      assert(pool->walk(iova + 4096u * p) == 0ull);
    arenaSpace.give(iova, span);
    layout.place(BALDUR_VIDEO_ARENA_BASE, nullptr);
    for (unsigned bi = 0u; bi < layout.used; ++bi)
      assert(layout.buf[bi].va == nullptr);
    assert(arenaSpace.take(span) == BALDUR_VIDEO_ARENA_BASE);
    arenaSpace.give(BALDUR_VIDEO_ARENA_BASE, span);
  }

  // Mid-allocation failure rollback test on 4K AV1 10-bit (bad PA >= paLimit).
  {
    session::Layout layout;
    assert(layout.initCodec(caps::CodecId::Av1, 3840u, 2160u, 10u, 11u));
    const uint32_t span = layout.arenaBytes();
    const uint32_t iova = arenaSpace.take(span);
    assert(iova == BALDUR_VIDEO_ARENA_BASE);
    layout.place(iova, nullptr);
    pool->unmap(iova, span / 4096u);

    // Map first 3 buffers cleanly, then attempt a slice with an out-of-range PA.
    uint64_t nextPa = kRamBasePa + 0x20000000ull;
    for (unsigned bi = 0u; bi < 3u; ++bi) {
      const auto &b = layout.buf[bi];
      const unsigned pages = session::Layout::bufferMappedBytes(b) / 4096u;
      std::vector<uint64_t> pas(pages);
      for (unsigned p = 0u; p < pages; ++p) { pas[p] = nextPa; nextPa += 4096ull; }
      assert(pool->mapArenaSlice(iova + b.off, pas.data(), pages));
    }
    const auto &badBuf = layout.buf[3];
    const unsigned badPages = session::Layout::bufferMappedBytes(badBuf) / 4096u;
    std::vector<uint64_t> badPas(badPages, nextPa);
    badPas[badPages - 1u] = kOas36Limit; // Out of range!
    assert(!pool->mapArenaSlice(iova + badBuf.off, badPas.data(), badPages));
    // Partial arena must fail guard verification before rollback.
    assert(!pool->verifyArenaGuards(layout, span));
    // Rollback unmaps every partial PTE and returns IOVA cleanly.
    pool->clearArena(layout, span);
    for (unsigned p = 0u; p < span / 4096u; ++p)
      assert(pool->walk(iova + 4096u * p) == 0ull);
    arenaSpace.give(iova, span);
    layout.place(BALDUR_VIDEO_ARENA_BASE, nullptr);
    assert(arenaSpace.take(span) == BALDUR_VIDEO_ARENA_BASE);
    arenaSpace.give(BALDUR_VIDEO_ARENA_BASE, span);
  }

  // End-to-end 4K AV1 10-bit Session with per-buffer b.va (layout.cpu == nullptr!).
  {
    MockOwner owner;
    owner.ebdEchoFlags = 0x200000d0u;
    owner.pscW = 3840u;
    owner.pscH = 2160u;
    owner.pscDepth = 10u;
    owner.pscN = 11u;

    session::Layout layout;
    assert(layout.initCodec(caps::CodecId::Av1, 3840u, 2160u, 10u, 11u));
    layout.place(BALDUR_VIDEO_ARENA_BASE, nullptr);
    assert(layout.cpu == nullptr);

    // Back ONLY Bitstream and Raw buffers with independent CPU allocations (DMA-only stay va==nullptr).
    std::vector<std::vector<uint8_t>> cpuBacking;
    for (unsigned bi = 0u; bi < layout.used; ++bi) {
      auto &b = layout.buf[bi];
      if (session::Layout::bufferNeedsCpu(b.type)) {
        cpuBacking.emplace_back(session::Layout::bufferMappedBytes(b), 0u);
        b.va = cpuBacking.back().data();
      }
    }

    session::Session<MockOwner> sess(owner, layout);
    sess.sessionId = 0x56340010u;
    sess.streaming = true;
    sess.initialRawCount = 2u;
    sess.activeWidth = 3840u;
    sess.activeHeight = 2152u; // MockOwner replyPsc sets crop[1] = 8 -> 2160 - 8 = 2152
    sess.expectedDepth = 10u;
    sess.expectedProfile = 0u;
    sess.expectedLevel = 13u;
    sess.psc.depth = (10u << 16) | 10u;
    sess.psc.resolution = (3840u << 16) | 2160u;
    sess.psc.n = 11u;
    sess.initialPsc = sess.psc;

    assert(sess.prepareInput() == 0);
    const uint8_t au1[48] = {0x12, 0x00, 0x0a, 0x0c, 0xaa, 0xbb, 0xcc, 0xdd};
    assert(sess.nativeInput(0x56340010u, au1, sizeof(au1), 5001ull));
    assert(sess.transaction() == 0);
    // Verify Bitstream[0] received exact bytes via per-buffer va without layout.cpu!
    assert(memcmp(const_cast<const uint8_t *>(layout.find(session::Bitstream, 0u)->va), au1, sizeof(au1)) == 0);

    assert(sess.pump() == 0);
    session::Session<MockOwner>::OutputFrame out;
    assert(sess.popOutput(out) && out.token == 5001ull);
    assert(sess.releaseOutput(out.index, out.token) == 0);

    const uint8_t au2[32] = {0x32, 0x1e, 0xde, 0xad, 0xbe, 0xef};
    assert(sess.streamSubmit(au2, sizeof(au2), 5002ull) == 0);
    assert(memcmp(const_cast<const uint8_t *>(layout.find(session::Bitstream, 0u)->va), au2, sizeof(au2)) == 0 ||
           memcmp(const_cast<const uint8_t *>(layout.find(session::Bitstream, 1u)->va), au2, sizeof(au2)) == 0);
    assert(sess.pump() == 0);
    assert(sess.popOutput(out) && out.token == 5002ull);
    assert(sess.releaseOutput(out.index, out.token) == 0);

    assert(sess.beginDrain() == 0);
    assert(sess.pump() == 0);
    assert(sess.drainStatus() == 1);
    assert(sess.shutdown(true) == 0);
    assert(sess.r.stopRaw && sess.r.stopInput && sess.r.closed);
  }

  printf("[PASS] Chunked Arena Mapping, Guard Gaps, Rollback & 4K AV1 Per-Buffer VA Session\n");
}

static void testVtWireMessages() {
  using namespace vtwire;
  namespace contract = baldurvideo::vtcontract;

  constexpr uint32_t kReqBytes = contract::kTdsrMaxBytes;
  constexpr uint32_t kQueueBytes = contract::kHostQueueBytes;
  constexpr uint32_t kCapturePayloadBytes = contract::kCapturePayloadBytes;
  static_assert(kReqBytes == kCapturePayloadBytes, "TDsr capacity must match diagnostic capture net payload");
  static_assert(kReqBytes == contract::kCaptureSlotBytes - contract::kCaptureHeaderBytes, "capture header accounting");
  const uint8_t uuid[16] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};

  // 1. Test dsts TDsr (,cba + ,tdr) for ALL 4 codecs x 8-bit & 10-bit pixel formats!
  auto plist = std::make_unique<Plist>();
  uint32_t maxTdsrSize = 0u;
  uint32_t maxSharedPlistTdsrSize = 0u;
  for (uint32_t i = 0u; i < caps::kCodecCount; ++i) {
    const auto &c = caps::kCodecs[i];
    const uint32_t depths[2] = {8u, 10u};
    for (uint32_t depth : depths) {
      if (!caps::is10BitPixelFormatSupported(c.id, depth)) continue;
      const uint32_t pixFmt = (depth == 10u) ? cc("x420") : cc("420v");

      // Separate Plist serialization (via p->reset(), matching BaldurVideoVTHost.cpp fix)
      std::vector<uint8_t> buf(kReqBytes, 0u);
      Writer w(buf.data(), kReqBytes);
      w.header(cc("TDsr"), 0u, uuid, 0u);
      plist->reset();
      const int cba = contract::canvasAttributes(*plist, pixFmt);
      assert(plist->ok() && cba >= 0);
      w.plist(cc(",cba"), *plist, cba);
      plist->reset();
      const int tdr = contract::tileRequirements(*plist, c);
      assert(plist->ok() && tdr >= 0);
      w.plist(cc(",tdr"), *plist, tdr);

      assert(w.ok());
      assert(w.size() > HeaderBytes && w.size() <= kReqBytes);
      assert(w.size() <= kCapturePayloadBytes && w.size() < kQueueBytes);
      assert(contract::message(buf.data(), w.size()));
      Param pCba, pTdr;
      assert(param(buf.data(), w.size(), cc(",cba"), pCba) && pCba.type == cc("=pls") &&
             pCba.size >= 40u && memcmp(pCba.value, "bplist00", 8) == 0);
      assert(param(buf.data(), w.size(), cc(",tdr"), pTdr) && pTdr.type == cc("=pls") &&
             pTdr.size >= 40u && memcmp(pTdr.value, "bplist00", 8) == 0);
      if (w.size() > maxTdsrSize) maxTdsrSize = w.size();
      printf("  [VT TDsr] %-4s %2u-bit (%08x): total=%u B (cba=%u B, tdr=%u B) <= kReqBytes=%u\n",
             c.fourccStr, depth, pixFmt, w.size(), pCba.size, pTdr.size, kReqBytes);

      // Confirm why the legacy 1024-byte single-Plist buffer overflowed (> 1024 B)
      std::vector<uint8_t> sharedBuf(kReqBytes, 0u);
      Writer ws(sharedBuf.data(), kReqBytes);
      plist->reset();
      const int scba = contract::canvasAttributes(*plist, pixFmt);
      const int stdr = contract::tileRequirements(*plist, c);
      ws.header(cc("TDsr"), 0u, uuid, 0u);
      ws.plist(cc(",cba"), *plist, scba);
      ws.plist(cc(",tdr"), *plist, stdr);
      assert(ws.ok());
      assert(ws.size() > 1024u); // Reproduces the exact -12904 bug under old kReqBytes=1024!
      if (ws.size() > maxSharedPlistTdsrSize) maxSharedPlistTdsrSize = ws.size();
    }
  }

  // Exact boundary check for shared TDsr / capture net payload capacity (P2-4):
  // kTdsrMaxBytes (8184 B) fits completely; kTdsrMaxBytes + 1 B is rejected by Writer.
  {
    constexpr uint32_t kParaHeaderBytes = 16u;
    constexpr uint32_t kExactPayload = kReqBytes - HeaderBytes - kParaHeaderBytes;
    std::vector<uint8_t> payload(kExactPayload + 1u, 0x5au);
    std::vector<uint8_t> out(kReqBytes, 0u);

    Writer wExact(out.data(), kReqBytes);
    wExact.header(cc("TDsr"), 0u, uuid, 0u);
    wExact.raw(cc(",dat"), cc("=dat"), payload.data(), kExactPayload);
    assert(wExact.ok());
    assert(wExact.size() == kReqBytes);
    assert(wExact.size() == kCapturePayloadBytes);
    assert(contract::message(out.data(), wExact.size()));

    Writer wOver(out.data(), kReqBytes);
    wOver.header(cc("TDsr"), 0u, uuid, 0u);
    wOver.raw(cc(",dat"), cc("=dat"), payload.data(), kExactPayload + 1u);
    assert(!wOver.ok());
  }

  // 2. Audit all other VTHost Plist/Writer buffers (decs, dcap, Dpba) for generous headroom.
  {
    // decs inventory (all 4 codecs) vs kInventoryBytes = 4096
    std::vector<uint8_t> invBuf(4096u, 0u);
    plist->reset();
    int entries[caps::kCodecCount] = {};
    for (uint32_t i = 0u; i < caps::kCodecCount; ++i)
      entries[i] = contract::inventoryEntry(*plist, caps::kCodecs[i]);
    const int list = plist->array(entries, caps::kCodecCount);
    assert(plist->ok() && list >= 0);
    Writer w(invBuf.data(), uint32_t(invBuf.size()));
    w.header(cc("decs"), FlagReply, uuid, 1u);
    w.plist(cc(",dec"), *plist, list);
    w.u32(cc(",ver"), 6u);
    assert(w.ok() && contract::message(invBuf.data(), w.size()));
    printf("  [VT decs] 4-codec inventory: %u B / 4096 B\n", w.size());
  }
  {
    // dcap per codec vs kCapabilitiesBytes = 2048
    uint32_t maxDcap = 0u;
    for (uint32_t i = 0u; i < caps::kCodecCount; ++i) {
      std::vector<uint8_t> capBuf(2048u, 0u);
      plist->reset();
      const int root = contract::capabilities(*plist, caps::kCodecs[i]);
      assert(plist->ok() && root >= 0);
      Writer w(capBuf.data(), uint32_t(capBuf.size()));
      w.header(cc("dcap"), FlagReply, uuid, 2u);
      w.s32(cc(",err"), 0);
      w.u32(cc(",ver"), 6u);
      w.plist(cc(",dca"), *plist, root);
      assert(w.ok() && contract::message(capBuf.data(), w.size()));
      if (w.size() > maxDcap) maxDcap = w.size();
    }
    printf("  [VT dcap] max per-codec:     %u B / 2048 B\n", maxDcap);
  }
  {
    // Dpba (with both ExtendedPixelsBottom and ExtendedPixelsRight) vs stack b[768]
    uint8_t dpbaBuf[768] = {};
    plist->reset();
    const int attrs = contract::pixelBufferAttributes(*plist, 672u, 378u, 688u, 384u, cc("420v"), 8u);
    assert(plist->ok() && attrs >= 0);
    Writer w(dpbaBuf, sizeof(dpbaBuf));
    w.header(cc("Dpba"), 0u, uuid, 0u);
    w.plist(cc(",pba"), *plist, attrs);
    assert(w.ok() && contract::message(dpbaBuf, w.size()));
    printf("  [VT Dpba] max w/ extRight+Bottom: %u B / 768 B\n", w.size());
  }

  printf("[PASS] BaldurVideoVT Wire Messages (TDsr max=%u B [old shared=%u B > 1024], kReqBytes=%u, QueueBytes=%u)\n",
         maxTdsrSize, maxSharedPlistTdsrSize, kReqBytes, kQueueBytes);
}

static void testStreamInvalidateExitEmit() {
  using namespace baldurvideo::stream;
  // 1. Admitted async video frame in flight when dinv (invalidated=true) arrives:
  //    must emit error/dropped Demt exactly once so RemoteVideoDecoder_Invalidate
  //    does not deadlock in FigSemaphoreWaitRelative.
  Record f1{};
  f1.token = 42u;
  f1.flags = 1u;
  f1.phase = Phase::Submitted;
  f1.completion.begin(1u, 100u, 1000u);
  assert(exitEmit(f1, false, true));
  assert(!exitEmit(f1, false, true)); // claimEmit enforces exactly-once

  // 2. Held (un-admitted) async video frame resolved via heldCleanupPlan(invalidated=true):
  //    dfrm itself replies with error and completeHeldReply marks Phase::Emitted -> no duplicate Demt.
  Record f2{};
  f2.token = 43u;
  f2.flags = 1u;
  f2.phase = Phase::Admitting;
  f2.completion.begin(1u, 101u, 1000u);
  const auto plan = heldCleanupPlan(true, -12911);
  assert(!plan.admit && plan.error == -12911);
  completeHeldReply(f2, plan, true);
  assert(f2.phase == Phase::Emitted);
  assert(!exitEmit(f2, false, true));

  // 3. Already-emitted async video frame -> no duplicate Demt.
  Record f3{};
  f3.token = 44u;
  f3.flags = 1u;
  f3.phase = Phase::Emitted;
  f3.completion.begin(1u, 102u, 1000u);
  assert(f3.completion.claimEmit());
  f3.completion.sent(true);
  assert(!exitEmit(f3, false, true));

  // 4. Synchronous frame -> handled by syncReply, never Demt.
  Record f4{};
  f4.token = 45u;
  f4.flags = 0u;
  f4.phase = Phase::SyncQueued;
  f4.completion.begin(0u, 103u, 1000u);
  assert(!exitEmit(f4, false, true));

  printf("[PASS] BaldurVideoStreamState dinv exitEmit (no RemoteVideoDecoder_Invalidate deadlock)\n");
}

int main() {
  testCaps();
  testVpu4Geometry();
  testBuffersAndLoad();
  testSessionVpu4AndPatch0094();
  testSmmuPoolAndZeroCopy();
  testChunkedArenaMappingAndRollback();
  testVtWireMessages();
  testStreamInvalidateExitEmit();
  printf("ALL BALDUR VPU 4.0 HOST TESTS PASSED!\n");
  return 0;
}
