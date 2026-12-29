// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (SM8850P / Kaanapali) Iris VPU 4.0 private kernel native decode boundary.
// Shared contract between Track A (BaldurVideoBringup.cpp) and Track B (video/vt/*).
// Not a user ABI: IOMemoryDescriptor and cacheable views name the same session arena
// or L1[1] zero-copy IOSurface slot; neither CPU pointer nor IOVA is a physical address.
#pragma once
#include <stdint.h>

class IOMemoryDescriptor;

namespace baldurvideo {
namespace codec { struct Config; }
namespace native {

struct Layout {
  uint32_t width = 320, height = 240, stride = 384, scanlines = 256;
  uint32_t codedWidth = 320, codedHeight = 240, cropLeft = 0, cropTop = 0;
  uint32_t yOffset = 0, uvOffset = 98304, bytes = 147456;
  uint32_t codec = 0x61766331u; // 'avc1', 'hvc1', 'vp09', or 'av01'
  uint32_t format = 0x34323076u, bitdepth = 8, rawCount = 0; // '420v', linear NV12
};

struct Frame {
  IOMemoryDescriptor *memory = nullptr; // retained until frame_release (null on direct zero-copy)
  const volatile uint8_t *cpu = nullptr; // borrowed cacheable view, valid until release
  uint32_t length = 0, iova = 0;
  uint64_t token = 0;
  uint32_t index = ~0u;
  bool noOutput = false; // explicit firmware NOSHOW, still owns its RAW loan
  int zeroCopySlot = -1;
  Layout layout;
  bool hasFrame() const { return memory != nullptr || noOutput || zeroCopySlot >= 0; }
};

} // namespace native
} // namespace baldurvideo

using BaldurVideoNativeLayout = baldurvideo::native::Layout;
using BaldurVideoNativeFrame = baldurvideo::native::Frame;

extern "C" {
bool baldur_video_native_ready(void);
// Reserve a fresh native session slot without powering the core yet.
int baldur_video_native_open(uint32_t *session);
// Metadata-only control path before a successful VT StartSession reply.
// Powers core on-demand if needed, opens HFI session, and starts input port.
int baldur_video_native_prepare(uint32_t session, const baldurvideo::codec::Config *format);
// Worker-only. First submit completes PSC/output setup; subsequent submissions
// return 1 for input back-pressure without mutation.
int baldur_video_native_submit(uint32_t session, const uint8_t *bytes, uint32_t size, uint64_t token,
                               const baldurvideo::codec::Config *format);
// Always pump HFI, including while the guest owes Dbuf/Demt. 0=picture, 1=none, <0=error.
int baldur_video_native_poll(uint32_t session, baldurvideo::native::Frame *frame);
int baldur_video_native_frame_release(uint32_t session, baldurvideo::native::Frame *frame);
bool baldur_video_native_layout(uint32_t session, baldurvideo::native::Layout *out);
bool baldur_video_native_zerocopy_init(uint32_t session);
int baldur_video_native_zerocopy_bind(uint32_t session, IOMemoryDescriptor *md, uint64_t offset,
                                      uint32_t bytes, uint32_t *outIova, int *outSlot);
void baldur_video_native_zerocopy_release_inflight(uint32_t session, int slot);
int baldur_video_native_raw_free_index(uint32_t session);
int baldur_video_native_raw_requeue(uint32_t session, uint32_t index, uint32_t extIova, int extSlot);
int baldur_video_native_frame_release_ext(uint32_t session, baldurvideo::native::Frame *frame,
                                          uint32_t nextExtIova, int nextSlot, bool requeue);
void baldur_video_native_cancel(uint32_t session);
int baldur_video_native_drain(uint32_t session);
// 1=ACK+LAST and inputs returned, 0=pending, 2=explicit no-output token retired, <0=error.
int baldur_video_native_drain_status(uint32_t session, uint64_t *noOutputToken);
// Always attempts STOP/CLOSE and zero-copy/arena SMMU unmap + per-bank TLBSYNC.
// On unconfirmed quiesce, DMA remains retained under quarantine and new opens are refused.
int baldur_video_native_close(uint32_t session);
// Event wait/wake for the VT worker (SPI 174 decoder IRQ, client messages, stop, timeout).
uint32_t baldur_video_native_event_seq(void);
void baldur_video_native_wake(void);
// Blocks until event_seq != seen or deadlineUs (uptime us; UINT64_MAX = bounded 60 s).
// Returns: 0 already signaled, 1 blocked and awakened, 2 blocked and timed out,
//          3 deadline already elapsed without blocking.
int baldur_video_native_wait(uint32_t seen, uint64_t deadlineUs);
// Active HFI progress deadline in uptime us (UINT64_MAX when idle).
uint64_t baldur_video_native_deadline_us(uint32_t session);
// Total decoder interrupts acknowledged by the primary SPI 174 handler since boot.
uint64_t baldur_video_native_irq_count(void);
}
