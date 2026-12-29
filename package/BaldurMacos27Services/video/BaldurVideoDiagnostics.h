// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (SM8850P / Kaanapali) Iris VPU 4.0 bounded passive HFI packet trail & queue diagnostics.
// Zero MMIO stores, zero queue consumption, zero IRQ clears, zero waits.
#pragma once
#include "BaldurVideoHfi.h"

namespace baldurvideo {
namespace diagnostic {

struct Packet {
  uint64_t us = 0;
  uint32_t header[8] = {}, words[24] = {}, copied = 0;
};

template <unsigned N>
struct Trail {
  Packet entries[N] = {};
  unsigned total = 0;

  void add(const uint32_t *b, unsigned bytes, uint64_t us) {
    if (bytes < 32u || bytes > hfi::kBufferWords * 4u || (bytes & 3u) || b[0] != bytes) return;
    for (unsigned at = 32u, n = 0u; n < b[7] && at <= bytes && bytes - at >= 32u; ++n) {
      const uint32_t *p = b + at / 4u;
      if (p[0] < 32u || (p[0] & 3u) || p[0] > bytes - at) break;
      Packet &e = entries[total++ % N];
      e = Packet{};
      e.us = us;
      for (unsigned i = 0u; i < 8u; ++i) e.header[i] = b[i];
      e.copied = p[0] / 4u < 24u ? p[0] / 4u : 24u;
      for (unsigned i = 0u; i < e.copied; ++i) e.words[i] = p[i];
      at += p[0];
    }
  }

  template <class Log>
  void print(Log &log, const char *direction) const {
    const unsigned count = total < N ? total : N;
    log.note("VPU4 history %s total %u retained %u", direction, total, count);
    for (unsigned i = total - count; i < total; ++i) {
      const auto &e = entries[i % N];
      const auto *p = e.words;
      log.note("VPU4 %s seq %u us %llu sid %08x hdr %u type %08x flags %08x pinfo %u port %u pkt %u bytes %u",
               direction, i + 1u, (unsigned long long)e.us, e.header[1], e.header[2],
               p[1], p[2], p[3], p[4], p[5], p[0]);
      for (unsigned j = 8u; j < e.copied; j += 4u) {
        log.note("VPU4 %s seq %u payload+%u %08x %08x %08x %08x", direction, i + 1u, j - 8u,
                 p[j],
                 j + 1u < e.copied ? p[j + 1u] : 0u,
                 j + 2u < e.copied ? p[j + 2u] : 0u,
                 j + 3u < e.copied ? p[j + 3u] : 0u);
      }
    }
  }
};

struct History {
  Trail<40> commands;
  Trail<16> messages;
};

struct QueueSnapshot {
  uint64_t startUs = 0, endUs = 0;
  bool queues = false;
  uint32_t queue[3][6] = {};
  uint32_t head[2][16] = {};
  uint32_t headWords[2] = {};

  template <class Barrier>
  void capture(const hfi::Mem &mem, uint64_t nowStart, uint64_t nowEnd, Barrier barrier) {
    startUs = nowStart;
    queues = mem.uc != nullptr;
    if (queues) {
      barrier();
      const uint32_t offsets[6] = {
        hfi::kQRead, hfi::kQWrite, hfi::kQDrop, hfi::kQRxReq, hfi::kQTxReq, hfi::kQSize
      };
      for (unsigned q = 0u; q < 3u; ++q)
        for (unsigned i = 0u; i < 6u; ++i)
          queue[q][i] = mem.ld(hfi::qhdr(q) + offsets[i]);
      for (unsigned q = 0u; q < 2u; ++q) {
        const uint32_t r = queue[q][0], w = queue[q][1], sz = queue[q][5];
        if (sz != hfi::kHfiQueueBytes / 4u || r >= sz || w >= sz) continue;
        const uint32_t pending = (w + sz - r) % sz;
        headWords[q] = pending < 16u ? pending : 16u;
        for (unsigned i = 0u; i < headWords[q]; ++i)
          head[q][i] = mem.ld(hfi::qbase(q) + 4u * ((r + i) % sz));
      }
    }
    endUs = nowEnd;
  }

  template <class Log>
  void print(Log &l) const {
    l.note("VPU4 queues=%u us=%llu/%llu", unsigned(queues),
           (unsigned long long)startUs, (unsigned long long)endUs);
    if (!queues) return;
    for (unsigned q = 0u; q < 3u; ++q) {
      l.note("VPU4 q%u r=%u w=%u drop=%u rxreq=%u txreq=%u sz=%u", q,
             queue[q][0], queue[q][1], queue[q][2], queue[q][3], queue[q][4], queue[q][5]);
    }
  }
};

} // namespace diagnostic
} // namespace baldurvideo
