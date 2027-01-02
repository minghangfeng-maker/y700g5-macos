/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur, SM8850P / DPU v13.0)
 * Zero-copy hardware scanout (ported from UniXNU/wuji WujiDpu.{h,c} + WujiDpuPresent.cpp,
 * extended for TB323FU dual-DSI video mode INTF_1 + INTF_2 and optional split-CTL).
 *
 * Boot-arg: baldur-dpu=<0|1|2|3> (default 1)
 *   0 = disabled
 *   1 = read-only DPU v13.0 survey only (safe default; activate scanout via sysctl kern.baldur_dpu=2)
 *   2 = survey + zero-copy DPU hardware scanout (automatic fallback to CPU copy)
 *   3 = diagnostic: scanout without waiting for GPU fence
 */
#ifndef BALDUR_DPU_H
#define BALDUR_DPU_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Pure DPU v13.0 HW VBlank watchdog / automatic software-timer fallback state machine.
 * Shared between BaldurDpu.c (latch wait), NativeLegacyDisplay.cpp (vsync pacing),
 * and host ASan+UBSan unit tests (define BALDUR_DPU_VB_FSM_ONLY to import only this block). */
#define BALDUR_DPU_VB_WATCHDOG_MS         25u
#define BALDUR_DPU_VB_STALL_MS            50u
#define BALDUR_DPU_VB_MAX_WATCHDOG_MISSES 2u /* 2 * 25 ms = 50 ms stall threshold */

enum baldur_dpu_vb_action {
	BALDUR_VB_USE_HW_WATCHDOG = 0,
	BALDUR_VB_USE_SW_TIMER = 1,
	BALDUR_VB_FALLBACK_DISARM = 2,
};

struct baldur_dpu_vb_fallback_state {
	uint32_t watchdog_misses;
	uint8_t fell_back;
};

struct baldur_dpu_vb_wait_state {
	uint32_t stall_ns;
	uint8_t fell_back;
};

static inline enum baldur_dpu_vb_action
baldur_dpu_vb_on_arm(struct baldur_dpu_vb_fallback_state *st, bool hw_capable, bool healthy)
{
	if (!st || !hw_capable) {
		return BALDUR_VB_USE_SW_TIMER;
	}
	if (st->fell_back || !healthy) {
		return BALDUR_VB_FALLBACK_DISARM;
	}
	st->watchdog_misses = 0u;
	return BALDUR_VB_USE_HW_WATCHDOG;
}

static inline void
baldur_dpu_vb_on_irq(struct baldur_dpu_vb_fallback_state *st)
{
	if (!st) {
		return;
	}
	/* A queued interrupt cannot undo a watchdog fallback. */
	st->watchdog_misses = 0u;
}

static inline enum baldur_dpu_vb_action
baldur_dpu_vb_on_watchdog(struct baldur_dpu_vb_fallback_state *st, bool hw_capable, bool healthy)
{
	if (!st || !hw_capable) {
		return BALDUR_VB_USE_SW_TIMER;
	}
	if (st->fell_back) {
		return BALDUR_VB_USE_SW_TIMER;
	}
	if (!healthy) {
		st->fell_back = 1u;
		return BALDUR_VB_FALLBACK_DISARM;
	}
	if (st->watchdog_misses < BALDUR_DPU_VB_MAX_WATCHDOG_MISSES) {
		st->watchdog_misses++;
	}
	if (st->watchdog_misses >= BALDUR_DPU_VB_MAX_WATCHDOG_MISSES) {
		st->fell_back = 1u;
		return BALDUR_VB_FALLBACK_DISARM;
	}
	return BALDUR_VB_USE_HW_WATCHDOG;
}

static inline void
baldur_dpu_vb_on_display_resume(struct baldur_dpu_vb_fallback_state *st, bool stormed)
{
	if (!st || stormed) {
		return;
	}
	st->watchdog_misses = 0u;
	st->fell_back = 0u;
}

static inline bool
baldur_dpu_vb_wait_step(struct baldur_dpu_vb_wait_state *st, bool irq_advanced,
                        uint64_t step_ns, bool stormed, bool display_off)
{
	if (!st) {
		return false;
	}
	if (stormed) {
		st->fell_back = 1u;
		return false;
	}
	if (display_off || st->fell_back) {
		return false;
	}
	if (irq_advanced) {
		st->stall_ns = 0u;
		return true;
	}
	const uint32_t limit = BALDUR_DPU_VB_STALL_MS * 1000000u;
	if (step_ns >= limit || st->stall_ns >= limit - step_ns) {
		st->stall_ns = limit;
		st->fell_back = 1u;
		return false;
	}
	st->stall_ns += (uint32_t)step_ns;
	return true;
}

#ifndef BALDUR_DPU_VB_FSM_ONLY

uint32_t baldur_dpu_mode(void);
void baldur_dpu_probe(uint64_t fb);
int baldur_dpu_scanout_init(uint64_t fb_pa, uint64_t fb_bytes, uint32_t w, uint32_t h);
uint32_t baldur_dpu_map(const uint64_t *pages, uint32_t npages);
bool baldur_dpu_unmap(uint32_t iova, uint32_t npages);
bool baldur_dpu_show(uint32_t iova, uint32_t stride);
bool baldur_dpu_show_ubwc(uint32_t pixel_iova, uint32_t pixel_stride,
                          uint32_t meta_iova, uint32_t meta_stride);
bool baldur_dpu_panel(void);
bool baldur_dpu_wait(uint32_t iova, uint32_t limit_ms);
bool baldur_dpu_ready(void);
bool baldur_dpu_on_panel(void);
bool baldur_dpu_confirm_panel(void);
bool baldur_dpu_is_active_iova(uint32_t addr);
void baldur_dpu_counts(uint64_t out[8]);
void baldur_dpu_ext_counts(uint64_t *ubwc_flips, uint64_t *cursor_sets, uint64_t *cursor_hides,
                           bool *cursor_capable);
void baldur_dpu_vblank_stats(uint64_t *irqs, uint32_t *armed, uint32_t *stray, uint32_t *storm);
void baldur_dpu_vblank_diag(int32_t *rc, uint32_t *hw_init, uint32_t *hw_post, uint32_t *intf_idx);
bool baldur_dpu_vblank_healthy(void);
bool baldur_dpu_vblank_stormed(void);
uint32_t baldur_dpu_vblank_wait_fallback(void);
void baldur_dpu_vblank_suspend(bool off);
void sheng_dpu_vblank_arm(bool enable);

/* DPU v13.0 hardware cursor plane (DMA4 across source-split LM0+LM1, or DMA4+DMA5 on 2-link). */
bool baldur_dpu_cursor_capable(void);
uint32_t baldur_dpu_cursor_map(const uint64_t *pages, uint32_t npages, uint64_t valid_bytes);
bool baldur_dpu_cursor_unmap(uint32_t npages);
bool baldur_dpu_cursor_set(uint32_t iova, uint32_t stride, uint32_t surf_w, uint32_t surf_h,
                           int32_t panel_x, int32_t panel_y, uint32_t w, uint32_t h);
bool baldur_dpu_cursor_hide(void);

/* DPU v13.0 multi-layer hardware composition (up to 4 layers on DP-disjoint SSPPs:
 * Layer 0 = boot VIG0+VIG1; Overlays/Cursor = VIG2, VIG3, DMA4, DMA5;
 * DMA0..DMA3 + CTL1 + LM2..LM5 + INTF0 remain 100% reserved for WujiDp external DP). */
#define BALDUR_DPU_MAX_LAYERS     4u
#define BALDUR_DPU_ML_SLOT_MASK   0x0f7fu /* 11 slots: 0..6, 8..11; reserves slot 7 (0x8e000000) for SC_CURSOR_IOVA */

extern volatile uint32_t baldur_dpu_ml_state;
uint32_t baldur_dpu_ml_map(unsigned slot, const uint64_t *pages, unsigned count);
uint32_t baldur_dpu_quarantined_slot_mask(void);
bool baldur_dpu_set_direct_mode(bool enable);
bool baldur_dpu_direct_mode_active(void);
void baldur_dpu_direct_disable(void);

struct baldur_dpu_ml_layer {
	bool active;
	bool is_cursor;
	uint32_t iova;
	uint32_t stride;
	uint32_t format;
	uint32_t planes;
	uint16_t sx, sy, sw, sh;
	uint16_t dx, dy, dw, dh;
};

bool baldur_dpu_ml_capable(void);
uint32_t baldur_dpu_ml_max_layers(void);
bool baldur_dpu_ml_can_scanout(const struct baldur_dpu_ml_layer *layers, uint32_t count,
                               uint32_t background_argb, bool allow_cursor);
bool baldur_dpu_ml_present(const struct baldur_dpu_ml_layer *layers, uint32_t count,
                           uint32_t background_argb, bool fast_flip, bool allow_cursor);
bool baldur_dpu_ml_poll_latched(void);
uint32_t baldur_dpu_frame_counter(void);
bool baldur_dpu_slot_valid_iova(uint32_t iova, uint64_t needed_bytes);
void baldur_dpu_ml_counts(uint64_t *ml_flips, uint64_t *ml_fast_flips,
                          uint32_t *hw_max_layers, uint32_t *cur_active_layers);

struct baldur_dpu_frame_meta {
	uint32_t fourcc;
	uint32_t planes;
	uint64_t base_offset;
	uint64_t alloc_bytes;
	uint64_t frame_seq;
	bool valid;
};

void baldur_dpu_early_init(void);
void baldur_dpu_start(void);
bool baldur_dpu_hw_cursor_enabled(void);
uint32_t baldur_dpu_desired_layers(void);
void baldur_dpu_note_prepare(void);
void baldur_dpu_note_skip_notfull(const uint32_t srcRect[4], const uint32_t dstRect[4],
                                  uint64_t surfW, uint64_t surfH,
                                  uint32_t width, uint32_t height,
                                  uint32_t format, uint32_t planes,
                                  bool gpuBypass);
void baldur_dpu_power(bool on);
bool baldur_dpu_scanout_on(void);

#endif /* !BALDUR_DPU_VB_FSM_ONLY */

#ifdef __cplusplus
}
#ifndef BALDUR_DPU_VB_FSM_ONLY
class IOMemoryDescriptor;
extern "C" bool baldur_dpu_offer(void *display, IOMemoryDescriptor *memory, uint64_t stride,
                                 uint32_t width, uint32_t height, uint32_t format,
                                 const struct baldur_dpu_frame_meta *meta);
extern "C" bool baldur_dpu_cursor_offer(IOMemoryDescriptor *memory, uint32_t stride,
                                        uint32_t surf_w, uint32_t surf_h,
                                        int32_t panel_x, int32_t panel_y,
                                        uint32_t w, uint32_t h);
extern "C" void baldur_dpu_cursor_clear(void);
#endif
#endif

#endif /* BALDUR_DPU_H */
