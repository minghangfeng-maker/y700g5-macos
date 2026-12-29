/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* BALDUR (SM8850P / Kaanapali) GCC Video + VIDEO_CC clock/PLL/GDSC interface. */
#ifndef BALDUR_VIDEO_CC_H
#define BALDUR_VIDEO_CC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum baldur_video_cc_window {
	BaldurVideoWinGcc = 0,  /* mapped at 0x00132000 (4 KiB GCC video page) */
	BaldurVideoWinCc  = 1,  /* mapped at 0x020f0000 (64 KiB VIDEO_CC) */
};

struct baldur_video_cc_io {
	void *ctx;
	uint32_t (*read)(void *ctx, enum baldur_video_cc_window win, uint32_t off);
	void (*write)(void *ctx, enum baldur_video_cc_window win, uint32_t off, uint32_t val);
	void (*delay_us)(void *ctx, unsigned us);
};

struct baldur_video_cc_state {
	bool configured;
	bool controller_on;
	bool hardware_on;
	bool apv_on;
	uint8_t pll_owned;   /* bit 0..3: PLL0..3 enabled by us */
	uint8_t rcg_owned;   /* bit 0..3: MVS0C/MVS0/MVS0B/MVS0A switched onto PLL */
	uint32_t efuse;
	uint32_t failed_step;
	uint32_t failed_value;
};

bool baldur_video_cc_configure(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st);
bool baldur_video_cc_unconfigure(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st);
bool baldur_video_cc_controller_on(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st);
bool baldur_video_cc_controller_off(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st);
bool baldur_video_cc_hardware_on(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st, uint32_t efuse);
bool baldur_video_cc_hardware_mode(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st, bool hw_mode);
bool baldur_video_cc_apv_off(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st);
bool baldur_video_cc_hardware_off(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st);

#ifdef __cplusplus
}
#endif

#endif /* BALDUR_VIDEO_CC_H */
