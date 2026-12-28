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
void baldur_dpu_unmap(uint32_t iova, uint32_t npages);
bool baldur_dpu_show(uint32_t iova, uint32_t stride);
bool baldur_dpu_panel(void);
bool baldur_dpu_wait(uint32_t iova, uint32_t limit_ms);
bool baldur_dpu_ready(void);
bool baldur_dpu_on_panel(void);
bool baldur_dpu_confirm_panel(void);
bool baldur_dpu_is_active_iova(uint32_t addr);
void baldur_dpu_counts(uint64_t out[8]);
void baldur_dpu_vblank_stats(uint64_t *irqs, uint32_t *armed, uint32_t *stray, uint32_t *storm);
void sheng_dpu_vblank_arm(bool enable);

void baldur_dpu_start(void);
void baldur_dpu_note_prepare(void);
void baldur_dpu_power(bool on);
bool baldur_dpu_scanout_on(void);

#ifdef __cplusplus
}
class IOMemoryDescriptor;
extern "C" bool baldur_dpu_offer(void *display, IOMemoryDescriptor *memory, uint64_t stride,
                                 uint32_t width, uint32_t height, uint32_t format);
#endif

#endif /* BALDUR_DPU_H */
