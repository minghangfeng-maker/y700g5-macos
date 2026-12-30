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
void baldur_dpu_vblank_suspend(bool off);
void sheng_dpu_vblank_arm(bool enable);

/* DPU v13.0 hardware cursor plane (DMA4 left + DMA5 right across dual-LM split). */
bool baldur_dpu_cursor_capable(void);
uint32_t baldur_dpu_cursor_map(const uint64_t *pages, uint32_t npages, uint64_t valid_bytes);
bool baldur_dpu_cursor_unmap(uint32_t npages);
bool baldur_dpu_cursor_set(uint32_t iova, uint32_t stride, uint32_t surf_w, uint32_t surf_h,
                           int32_t panel_x, int32_t panel_y, uint32_t w, uint32_t h);
bool baldur_dpu_cursor_hide(void);

struct baldur_dpu_frame_meta {
	uint32_t fourcc;
	uint32_t planes;
	uint64_t base_offset;
	uint64_t alloc_bytes;
	uint64_t frame_seq;
	bool valid;
};

void baldur_dpu_start(void);
void baldur_dpu_note_prepare(void);
void baldur_dpu_note_skip_notfull(const uint32_t srcRect[4], const uint32_t dstRect[4],
                                  uint64_t surfW, uint64_t surfH,
                                  uint32_t width, uint32_t height,
                                  uint32_t format, uint32_t planes,
                                  bool gpuBypass);
void baldur_dpu_power(bool on);
bool baldur_dpu_scanout_on(void);

#ifdef __cplusplus
}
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

#endif /* BALDUR_DPU_H */
