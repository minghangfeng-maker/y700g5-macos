/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* BALDUR (SM8850P / Kaanapali) Iris VPU 4.0 register operations interface. */
#ifndef BALDUR_IRIS_VPU_H
#define BALDUR_IRIS_VPU_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct baldur_iris_vpu_io {
	void *ctx;
	uint32_t (*read)(void *ctx, uint32_t off);
	void (*write)(void *ctx, uint32_t off, uint32_t val);
	void (*delay_us)(void *ctx, unsigned us);
};

enum baldur_iris_pc_state {
	BaldurIrisPcBusy    = 0,
	BaldurIrisPcPrepare = 1,
	BaldurIrisPcReady   = 2,
};

void baldur_iris_vpu_preset(const struct baldur_iris_vpu_io *io);
void baldur_iris_vpu_irq_enable(const struct baldur_iris_vpu_io *io, bool enable);
void baldur_iris_vpu_prepare_hwmode(const struct baldur_iris_vpu_io *io);
int  baldur_iris_vpu_boot(const struct baldur_iris_vpu_io *io, uint32_t uc_iova,
                          uint32_t uc_region_size, uint32_t sfr_iova, uint32_t *out_status);
void baldur_iris_vpu_raise(const struct baldur_iris_vpu_io *io);
uint32_t baldur_iris_vpu_clear(const struct baldur_iris_vpu_io *io);
bool baldur_iris_vpu_watchdog(uint32_t intr_status);
enum baldur_iris_pc_state baldur_iris_vpu_pc_state(const struct baldur_iris_vpu_io *io);
bool baldur_iris_vpu_pc_wait(const struct baldur_iris_vpu_io *io);
bool baldur_iris_vpu_power_off_apv(const struct baldur_iris_vpu_io *io);
bool baldur_iris_vpu_power_off_hw(const struct baldur_iris_vpu_io *io);
bool baldur_iris_vpu_power_off_ctrl(const struct baldur_iris_vpu_io *io);

#ifdef __cplusplus
}
#endif

#endif /* BALDUR_IRIS_VPU_H */
