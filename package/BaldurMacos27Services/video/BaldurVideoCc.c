/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BALDUR (TB323FU / SM8850P / Kaanapali) GCC Video + VIDEO_CC Clock,
 * 4x Taycan EKO T PLL & 5-GDSC driver.
 * Register layout verified against Canoe v2 DTB and mainline videocc-kaanapali.c.
 */
#include "BaldurVideoCc.h"
#include "BaldurVideoHw.h"

/* VIDEO_CC one-time quirk registers */
#define VCC_SPARE1            0x9f24u
#define VCC_ACCU_CFG_MASK     (0x1fu << 21)

/* 4x Taycan EKO T PLL bases */
#define VCC_PLL0_BASE         0x0000u  /* MVS0C */
#define VCC_PLL1_BASE         0x1000u  /* MVS0  */
#define VCC_PLL2_BASE         0x2000u  /* MVS0B */
#define VCC_PLL3_BASE         0x3000u  /* MVS0A */

#define PLL_OFF_MODE          0x00u
#define PLL_OFF_OPMODE        0x04u
#define PLL_OFF_L_VAL         0x10u
#define PLL_OFF_ALPHA_VAL     0x14u
#define PLL_OFF_USER_CTL      0x18u
#define PLL_OFF_USER_CTL_U    0x1cu
#define PLL_OFF_CONFIG_CTL    0x20u
#define PLL_OFF_CONFIG_CTL_U  0x24u
#define PLL_OFF_CONFIG_CTL_U1 0x28u

#define PLL_OUTCTRL           (1u << 0)
#define PLL_RESET_N           (1u << 2)
#define PLL_LOCK_DET          (1u << 31)
#define PLL_STANDBY           0x0u
#define PLL_RUN               0x1u
#define PLL_OUT_MASK          0x7u
#define PLL_CAL_L_VAL         0x48u

/* 6x RCG2 CMD offsets (CFG at CMD + 4) */
#define RCG_MVS0A             0x8000u
#define RCG_MVS0B             0x8018u
#define RCG_MVS0              0x8030u
#define RCG_MVS0C             0x8048u
#define RCG_AHB               0x8060u
#define RCG_XO                0x8194u

/* 5x GDSC GDSCR offsets (CFG_GDSCR at GDSCR + 4) */
#define GDSC_MVS0A            0x807cu
#define GDSC_MVS0             0x80a8u
#define GDSC_VPP1             0x80f4u
#define GDSC_VPP0             0x8120u
#define GDSC_MVS0C            0x814cu

#define GDSC_SW_COLLAPSE      (1u << 0)
#define GDSC_HW_CONTROL       (1u << 1)
#define GDSC_SW_OVERRIDE      (1u << 2)
#define GDSC_RETAIN_FF_ENABLE (1u << 11)
#define GDSC_PWR_DN_COMPLETE  (1u << 15)
#define GDSC_PWR_UP_COMPLETE  (1u << 16)

/* VIDEO_CC branch clocks */
#define CBCR_MVS0A            0x8090u
#define CBCR_MVS0B            0x80bcu
#define CBCR_MVS0             0x80d0u
#define CBCR_MVS0_FREERUN     0x80e0u
#define MEM_MVS0_FREERUN      0x80e4u
#define CBCR_VPP1             0x8108u
#define CBCR_VPP0             0x8134u
#define CBCR_MVS0C            0x8164u
#define CBCR_MVS0C_FREERUN    0x8174u
#define CBCR_AHB              0x817cu
#define CBCR_XO               0x81acu
#define CBCR_TS_XO            0x81b0u
#define CBCR_SLEEP            0x81bcu

static inline uint32_t
cc_rd(const struct baldur_video_cc_io *io, uint32_t off)
{
	return io->read(io->ctx, BaldurVideoWinCc, off);
}

static inline void
cc_wr(const struct baldur_video_cc_io *io, uint32_t off, uint32_t val)
{
	io->write(io->ctx, BaldurVideoWinCc, off, val);
}

static bool
cc_fail(struct baldur_video_cc_state *st, uint32_t step, uint32_t val)
{
	st->failed_step = step;
	st->failed_value = val;
	return false;
}

static bool
poll_reg(const struct baldur_video_cc_io *io, enum baldur_video_cc_window w,
         uint32_t reg, uint32_t mask, uint32_t want,
         unsigned step_us, unsigned timeout_us, uint32_t *last)
{
	for (unsigned waited = 0u;; waited += step_us) {
		const uint32_t v = io->read(io->ctx, w, reg);
		if (last) {
			*last = v;
		}
		if ((v & mask) == want) {
			return true;
		}
		if (waited >= timeout_us) {
			return false;
		}
		io->delay_us(io->ctx, step_us);
	}
}

static bool
cbcr_enable(const struct baldur_video_cc_io *io, enum baldur_video_cc_window w,
            uint32_t reg, struct baldur_video_cc_state *st, uint32_t step)
{
	const uint32_t prev = io->read(io->ctx, w, reg);
	io->write(io->ctx, w, reg, prev | 1u);
	uint32_t last = 0u;
	for (unsigned waited = 0u; waited <= 5000u; waited += 20u) {
		last = io->read(io->ctx, w, reg);
		const uint32_t noc_fsm = (last >> 28) & 7u;
		if ((last & (1u << 31)) == 0u || noc_fsm == 2u) {
			return true;
		}
		io->delay_us(io->ctx, 20u);
	}
	if ((prev & 1u) == 0u) {
		io->write(io->ctx, w, reg, prev);
	}
	return cc_fail(st, step, last);
}

static void
cbcr_enable_nohalt(const struct baldur_video_cc_io *io, enum baldur_video_cc_window w, uint32_t reg)
{
	const uint32_t v = io->read(io->ctx, w, reg);
	io->write(io->ctx, w, reg, v | 1u);
	io->delay_us(io->ctx, 10u);
}

static void
cbcr_disable(const struct baldur_video_cc_io *io, enum baldur_video_cc_window w, uint32_t reg)
{
	const uint32_t v = io->read(io->ctx, w, reg);
	io->write(io->ctx, w, reg, v & ~1u);
}

static void
pll_disable(const struct baldur_video_cc_io *io, uint32_t base)
{
	cc_wr(io, base + PLL_OFF_MODE, cc_rd(io, base + PLL_OFF_MODE) & ~PLL_OUTCTRL);
	cc_wr(io, base + PLL_OFF_USER_CTL, cc_rd(io, base + PLL_OFF_USER_CTL) & ~PLL_OUT_MASK);
	cc_wr(io, base + PLL_OFF_OPMODE, PLL_STANDBY);
	cc_wr(io, base + PLL_OFF_MODE, cc_rd(io, base + PLL_OFF_MODE) & ~PLL_RESET_N);
}

static bool
pll_configure_enable(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st,
                     unsigned idx, uint32_t base, uint32_t l_val, uint32_t alpha_val, uint32_t step)
{
	const uint32_t mode = cc_rd(io, base + PLL_OFF_MODE);
	const uint32_t op = cc_rd(io, base + PLL_OFF_OPMODE);
	if ((op & PLL_RUN) && (mode & PLL_OUTCTRL) && (mode & PLL_LOCK_DET)) {
		const uint32_t cur_l = cc_rd(io, base + PLL_OFF_L_VAL) & 0xffffu;
		const uint32_t cur_a = cc_rd(io, base + PLL_OFF_ALPHA_VAL) & 0xffffu;
		if (cur_l != (l_val & 0xffffu) || cur_a != (alpha_val & 0xffffu)) {
			return cc_fail(st, step, (cur_l << 16) | cur_a);
		}
		return true; /* pre-enabled at expected frequency; do not claim teardown ownership */
	}

	cc_wr(io, base + PLL_OFF_L_VAL, (l_val & 0xffffu) | (PLL_CAL_L_VAL << 16));
	cc_wr(io, base + PLL_OFF_ALPHA_VAL, alpha_val & 0xffffu);
	cc_wr(io, base + PLL_OFF_CONFIG_CTL, 0x25c400e7u);
	cc_wr(io, base + PLL_OFF_CONFIG_CTL_U, 0x0a8062e0u);
	cc_wr(io, base + PLL_OFF_CONFIG_CTL_U1, 0xf51dea20u);
	cc_wr(io, base + PLL_OFF_USER_CTL, 0x00000008u);
	cc_wr(io, base + PLL_OFF_USER_CTL_U, 0x00000002u);

	cc_wr(io, base + PLL_OFF_MODE, cc_rd(io, base + PLL_OFF_MODE) & ~PLL_OUTCTRL);
	cc_wr(io, base + PLL_OFF_OPMODE, PLL_STANDBY);
	cc_wr(io, base + PLL_OFF_MODE, cc_rd(io, base + PLL_OFF_MODE) | PLL_RESET_N);
	io->delay_us(io->ctx, 10u);

	cc_wr(io, base + PLL_OFF_OPMODE, PLL_RUN);
	uint32_t last = 0u;
	if (!poll_reg(io, BaldurVideoWinCc, base + PLL_OFF_MODE, PLL_LOCK_DET, PLL_LOCK_DET, 25u, 10000u, &last)) {
		pll_disable(io, base);
		return cc_fail(st, step, last);
	}

	cc_wr(io, base + PLL_OFF_USER_CTL, cc_rd(io, base + PLL_OFF_USER_CTL) | PLL_OUT_MASK);
	cc_wr(io, base + PLL_OFF_MODE, cc_rd(io, base + PLL_OFF_MODE) | PLL_OUTCTRL);
	io->delay_us(io->ctx, 10u);
	st->pll_owned |= (uint8_t)(1u << idx);
	return true;
}

static bool
rcg_set(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st,
        uint32_t cmd_off, uint32_t src_sel, uint32_t hid_div, uint32_t step)
{
	uint32_t cfg = cc_rd(io, cmd_off + 4u);
	cfg &= ~((0x7u << 8) | 0x1fu);
	cfg |= ((src_sel & 0x7u) << 8) | (hid_div & 0x1fu);
	cc_wr(io, cmd_off + 4u, cfg);
	cc_wr(io, cmd_off, cc_rd(io, cmd_off) | 1u);
	uint32_t last = 0u;
	if (!poll_reg(io, BaldurVideoWinCc, cmd_off, 1u, 0u, 10u, 5000u, &last)) {
		return cc_fail(st, step, last);
	}
	return true;
}

static void
gdsc_init_timing(const struct baldur_video_cc_io *io, uint32_t gdscr, uint32_t clk_dis_wait)
{
	uint32_t v = cc_rd(io, gdscr);
	v &= ~((0xfu << 20) | (0xfu << 16) | (0xfu << 12) | GDSC_HW_CONTROL | GDSC_SW_OVERRIDE);
	v |= (0x2u << 20) | (0x2u << 16) | ((clk_dis_wait & 0xfu) << 12);
	cc_wr(io, gdscr, v);
}

static bool
gdsc_enable(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st,
            uint32_t gdscr, uint32_t step)
{
	const uint32_t prev = cc_rd(io, gdscr);
	cc_wr(io, gdscr, prev & ~GDSC_SW_COLLAPSE);
	uint32_t last = 0u;
	if (!poll_reg(io, BaldurVideoWinCc, gdscr + 4u, GDSC_PWR_UP_COMPLETE, GDSC_PWR_UP_COMPLETE, 20u, 10000u, &last)) {
		if (prev & GDSC_SW_COLLAPSE) {
			cc_wr(io, gdscr, prev);
		}
		return cc_fail(st, step, last);
	}
	io->delay_us(io->ctx, 2u);
	cc_wr(io, gdscr, cc_rd(io, gdscr) | GDSC_RETAIN_FF_ENABLE);
	return true;
}

static bool
gdsc_disable(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st,
             uint32_t gdscr, uint32_t step)
{
	uint32_t v = cc_rd(io, gdscr);
	v &= ~GDSC_HW_CONTROL;
	v |= GDSC_SW_COLLAPSE;
	cc_wr(io, gdscr, v);
	uint32_t last = 0u;
	if (!poll_reg(io, BaldurVideoWinCc, gdscr + 4u, GDSC_PWR_DN_COMPLETE, GDSC_PWR_DN_COMPLETE, 20u, 5000u, &last)) {
		return cc_fail(st, step, last);
	}
	return true;
}

static void
gdsc_hwctrl(const struct baldur_video_cc_io *io, uint32_t gdscr, bool en)
{
	uint32_t v = cc_rd(io, gdscr);
	if (en) {
		v |= GDSC_HW_CONTROL;
	} else {
		v &= ~GDSC_HW_CONTROL;
	}
	cc_wr(io, gdscr, v);
}

static void
ares_pulse(const struct baldur_video_cc_io *io, enum baldur_video_cc_window w, uint32_t reg)
{
	uint32_t v = io->read(io->ctx, w, reg);
	io->write(io->ctx, w, reg, v | (1u << 2));
	io->delay_us(io->ctx, 50u);
	io->write(io->ctx, w, reg, v & ~(1u << 2));
}

static bool
rollback_rcgs_and_plls(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st)
{
	static const uint32_t kRcgs[4] = { RCG_MVS0C, RCG_MVS0, RCG_MVS0B, RCG_MVS0A };
	static const uint32_t kPlls[4] = { VCC_PLL0_BASE, VCC_PLL1_BASE, VCC_PLL2_BASE, VCC_PLL3_BASE };
	bool ok = true;
	for (unsigned i = 4u; i-- > 0u;) {
		if (st->rcg_owned & (1u << i)) {
			if (rcg_set(io, st, kRcgs[i], 0u, 1u, 50u + i)) {
				st->rcg_owned &= (uint8_t)~(1u << i);
			} else {
				ok = false;
			}
		}
	}
	/* Only power down PLLs we enabled AND whose RCGs cleanly parked back on XO. */
	if (ok) {
		for (unsigned i = 4u; i-- > 0u;) {
			if (st->pll_owned & (1u << i)) {
				pll_disable(io, kPlls[i]);
				st->pll_owned &= (uint8_t)~(1u << i);
			}
		}
	}
	return ok;
}

bool
baldur_video_cc_configure(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st)
{
	if (!io || !st) {
		return false;
	}
	if (st->configured) {
		return true;
	}

	/* 1. Enable GCC_VIDEO_AHB_CLK and GCC_VIDEO_XO_CLK (critical roots, stay enabled). */
	if (!cbcr_enable(io, BaldurVideoWinGcc, BALDUR_GCC_VIDEO_AHB_OFF, st, 1u)) {
		return false;
	}
	if (!cbcr_enable(io, BaldurVideoWinGcc, BALDUR_GCC_VIDEO_XO_OFF, st, 2u)) {
		return false;
	}

	/* 2. Kaanapali one-time VIDEO_CC quirks (videocc-kaanapali.c). */
	cc_wr(io, VCC_SPARE1, cc_rd(io, VCC_SPARE1) | 1u);
	cc_wr(io, 0x8088u, cc_rd(io, 0x8088u) | VCC_ACCU_CFG_MASK);
	cc_wr(io, 0x80b4u, cc_rd(io, 0x80b4u) | VCC_ACCU_CFG_MASK);
	cc_wr(io, 0x8100u, cc_rd(io, 0x8100u) | VCC_ACCU_CFG_MASK);
	cc_wr(io, 0x812cu, cc_rd(io, 0x812cu) | VCC_ACCU_CFG_MASK);
	cc_wr(io, 0x8158u, cc_rd(io, 0x8158u) | VCC_ACCU_CFG_MASK);

	/* 3. Program GDSC timing wait fields and clear stale HW/SW override bits. */
	gdsc_init_timing(io, GDSC_MVS0C, 0x6u);
	gdsc_init_timing(io, GDSC_MVS0,  0x6u);
	gdsc_init_timing(io, GDSC_VPP0,  0xfu);
	gdsc_init_timing(io, GDSC_VPP1,  0xfu);
	gdsc_init_timing(io, GDSC_MVS0A, 0xfu);

	/* 4. AHB & XO RCGs on BI_TCXO (19.2 MHz) and critical VIDEO_CC branches. */
	if (!rcg_set(io, st, RCG_AHB, 0u, 1u, 3u) ||
	    !rcg_set(io, st, RCG_XO, 0u, 1u, 4u) ||
	    !cbcr_enable(io, BaldurVideoWinCc, CBCR_AHB, st, 5u) ||
	    !cbcr_enable(io, BaldurVideoWinCc, CBCR_XO, st, 6u) ||
	    !cbcr_enable(io, BaldurVideoWinCc, CBCR_TS_XO, st, 7u) ||
	    !cbcr_enable(io, BaldurVideoWinCc, CBCR_SLEEP, st, 8u)) {
		return false;
	}

	/* 5. Lock 4x Taycan EKO T PLLs at NOM-safe rates (666 MHz / 888 MHz). */
	if (!pll_configure_enable(io, st, 0u, VCC_PLL0_BASE, 0x22u, 0xb000u, 10u) ||
	    !pll_configure_enable(io, st, 1u, VCC_PLL1_BASE, 0x2eu, 0x4000u, 11u) ||
	    !pll_configure_enable(io, st, 2u, VCC_PLL2_BASE, 0x2eu, 0x4000u, 12u) ||
	    !pll_configure_enable(io, st, 3u, VCC_PLL3_BASE, 0x2eu, 0x4000u, 13u)) {
		(void)rollback_rcgs_and_plls(io, st);
		return false;
	}

	/* 6. Switch functional RCGs onto their PLLs. */
	if (!rcg_set(io, st, RCG_MVS0C, 1u, 1u, 14u)) { (void)rollback_rcgs_and_plls(io, st); return false; }
	st->rcg_owned |= (1u << 0);
	if (!rcg_set(io, st, RCG_MVS0,  1u, 3u, 15u)) { (void)rollback_rcgs_and_plls(io, st); return false; }
	st->rcg_owned |= (1u << 1);
	if (!rcg_set(io, st, RCG_MVS0B, 1u, 3u, 16u)) { (void)rollback_rcgs_and_plls(io, st); return false; }
	st->rcg_owned |= (1u << 2);
	if (!rcg_set(io, st, RCG_MVS0A, 1u, 3u, 17u)) { (void)rollback_rcgs_and_plls(io, st); return false; }
	st->rcg_owned |= (1u << 3);

	st->configured = true;
	return true;
}

bool
baldur_video_cc_unconfigure(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st)
{
	if (!io || !st) {
		return false;
	}
	if (st->controller_on || st->hardware_on || st->apv_on) {
		return false;
	}
	if (!st->configured && !st->pll_owned && !st->rcg_owned) {
		return true;
	}
	const bool ok = rollback_rcgs_and_plls(io, st);
	if (ok) {
		st->configured = false;
	}
	return ok;
}

bool
baldur_video_cc_controller_on(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st)
{
	if (!io || !st || !st->configured) {
		return false;
	}
	if (st->controller_on) {
		return true;
	}

	if (!gdsc_enable(io, st, GDSC_MVS0C, 20u)) {
		return false;
	}
	cbcr_enable_nohalt(io, BaldurVideoWinGcc, BALDUR_GCC_VIDEO_AXI1_OFF);
	if (!cbcr_enable(io, BaldurVideoWinCc, CBCR_MVS0C_FREERUN, st, 22u)) {
		cbcr_disable(io, BaldurVideoWinGcc, BALDUR_GCC_VIDEO_AXI1_OFF);
		(void)gdsc_disable(io, st, GDSC_MVS0C, 60u);
		return false;
	}
	if (!cbcr_enable(io, BaldurVideoWinCc, CBCR_MVS0C, st, 23u)) {
		cbcr_disable(io, BaldurVideoWinCc, CBCR_MVS0C_FREERUN);
		cbcr_disable(io, BaldurVideoWinGcc, BALDUR_GCC_VIDEO_AXI1_OFF);
		(void)gdsc_disable(io, st, GDSC_MVS0C, 61u);
		return false;
	}
	st->controller_on = true;
	return true;
}

bool
baldur_video_cc_controller_off(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st)
{
	if (!io || !st) {
		return false;
	}
	if (!st->controller_on) {
		return true;
	}

	cbcr_disable(io, BaldurVideoWinCc, CBCR_MVS0C);
	cbcr_disable(io, BaldurVideoWinCc, CBCR_MVS0C_FREERUN);
	cbcr_disable(io, BaldurVideoWinGcc, BALDUR_GCC_VIDEO_AXI1_OFF);
	const bool ok = gdsc_disable(io, st, GDSC_MVS0C, 62u);

	/* Pulse all 4 Kaanapali resets (bus0, bus1, core_freerun_reset, vcodec0_core_freerun_reset). */
	ares_pulse(io, BaldurVideoWinGcc, BALDUR_GCC_VIDEO_AXI0_OFF);
	ares_pulse(io, BaldurVideoWinGcc, BALDUR_GCC_VIDEO_AXI1_OFF);
	ares_pulse(io, BaldurVideoWinCc,  CBCR_MVS0C_FREERUN);
	ares_pulse(io, BaldurVideoWinCc,  CBCR_MVS0_FREERUN);

	if (ok) {
		st->controller_on = false;
	}
	return ok;
}

bool
baldur_video_cc_hardware_on(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st, uint32_t efuse)
{
	if (!io || !st || !st->controller_on) {
		return false;
	}
	if (st->hardware_on) {
		return true;
	}
	st->efuse = efuse;

	if (!gdsc_enable(io, st, GDSC_MVS0, 30u)) {
		return false;
	}
	if (!(efuse & BALDUR_EFUSE_DISABLE_VPP0) && !gdsc_enable(io, st, GDSC_VPP0, 31u)) {
		goto err_vpp0;
	}
	if (!(efuse & BALDUR_EFUSE_DISABLE_VPP1) && !gdsc_enable(io, st, GDSC_VPP1, 32u)) {
		goto err_vpp1;
	}

	cbcr_enable_nohalt(io, BaldurVideoWinGcc, BALDUR_GCC_VIDEO_AXI0_OFF);
	cc_wr(io, MEM_MVS0_FREERUN, cc_rd(io, MEM_MVS0_FREERUN) & ~(1u << 3));
	{
		uint32_t last = 0u;
		if (!poll_reg(io, BaldurVideoWinCc, MEM_MVS0_FREERUN, (3u << 10), (3u << 10), 10u, 2000u, &last)) {
			(void)cc_fail(st, 33u, last);
			goto err_mvs0_fr;
		}
	}
	if (!cbcr_enable(io, BaldurVideoWinCc, CBCR_MVS0_FREERUN, st, 34u)) {
		goto err_mvs0_fr;
	}
	if (!cbcr_enable(io, BaldurVideoWinCc, CBCR_MVS0, st, 35u)) {
		goto err_mvs0;
	}
	if (!cbcr_enable(io, BaldurVideoWinCc, CBCR_MVS0B, st, 36u)) {
		goto err_mvs0b;
	}
	if (!(efuse & BALDUR_EFUSE_DISABLE_VPP0) && !cbcr_enable(io, BaldurVideoWinCc, CBCR_VPP0, st, 37u)) {
		goto err_cvpp0;
	}
	if (!(efuse & BALDUR_EFUSE_DISABLE_VPP1) && !cbcr_enable(io, BaldurVideoWinCc, CBCR_VPP1, st, 38u)) {
		goto err_cvpp1;
	}
	if (!(efuse & BALDUR_EFUSE_DISABLE_APV)) {
		if (!gdsc_enable(io, st, GDSC_MVS0A, 39u)) {
			goto err_apv;
		}
		if (!cbcr_enable(io, BaldurVideoWinCc, CBCR_MVS0A, st, 40u)) {
			(void)gdsc_disable(io, st, GDSC_MVS0A, 63u);
			goto err_apv;
		}
		st->apv_on = true;
	}

	st->hardware_on = true;
	return true;

err_apv:
	if (!(efuse & BALDUR_EFUSE_DISABLE_VPP1)) {
		cbcr_disable(io, BaldurVideoWinCc, CBCR_VPP1);
	}
err_cvpp1:
	if (!(efuse & BALDUR_EFUSE_DISABLE_VPP0)) {
		cbcr_disable(io, BaldurVideoWinCc, CBCR_VPP0);
	}
err_cvpp0:
	cbcr_disable(io, BaldurVideoWinCc, CBCR_MVS0B);
err_mvs0b:
	cbcr_disable(io, BaldurVideoWinCc, CBCR_MVS0);
err_mvs0:
	cbcr_disable(io, BaldurVideoWinCc, CBCR_MVS0_FREERUN);
err_mvs0_fr:
	cc_wr(io, MEM_MVS0_FREERUN, cc_rd(io, MEM_MVS0_FREERUN) | (1u << 3));
	cbcr_disable(io, BaldurVideoWinGcc, BALDUR_GCC_VIDEO_AXI0_OFF);
	if (!(efuse & BALDUR_EFUSE_DISABLE_VPP1)) {
		(void)gdsc_disable(io, st, GDSC_VPP1, 64u);
	}
err_vpp1:
	if (!(efuse & BALDUR_EFUSE_DISABLE_VPP0)) {
		(void)gdsc_disable(io, st, GDSC_VPP0, 65u);
	}
err_vpp0:
	(void)gdsc_disable(io, st, GDSC_MVS0, 66u);
	return false;
}

bool
baldur_video_cc_hardware_mode(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st, bool hw_mode)
{
	if (!io || !st || !st->hardware_on) {
		return false;
	}
	gdsc_hwctrl(io, GDSC_MVS0, hw_mode);
	if (!(st->efuse & BALDUR_EFUSE_DISABLE_VPP0)) {
		gdsc_hwctrl(io, GDSC_VPP0, hw_mode);
	}
	if (!(st->efuse & BALDUR_EFUSE_DISABLE_VPP1)) {
		gdsc_hwctrl(io, GDSC_VPP1, hw_mode);
	}
	if (st->apv_on) {
		gdsc_hwctrl(io, GDSC_MVS0A, hw_mode);
	}
	return true;
}

bool
baldur_video_cc_apv_off(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st)
{
	if (!io || !st) {
		return false;
	}
	if (!st->apv_on) {
		return true;
	}
	gdsc_hwctrl(io, GDSC_MVS0A, false);
	cbcr_disable(io, BaldurVideoWinCc, CBCR_MVS0A);
	const bool ok = gdsc_disable(io, st, GDSC_MVS0A, 67u);
	if (ok) {
		st->apv_on = false;
	}
	return ok;
}

bool
baldur_video_cc_hardware_off(const struct baldur_video_cc_io *io, struct baldur_video_cc_state *st)
{
	if (!io || !st) {
		return false;
	}
	if (!st->hardware_on) {
		return true;
	}
	const uint32_t efuse = st->efuse;
	bool ok = true;
	(void)baldur_video_cc_hardware_mode(io, st, false);
	if (st->apv_on && !baldur_video_cc_apv_off(io, st)) {
		ok = false;
	}
	if (!(efuse & BALDUR_EFUSE_DISABLE_VPP1)) {
		cbcr_disable(io, BaldurVideoWinCc, CBCR_VPP1);
	}
	if (!(efuse & BALDUR_EFUSE_DISABLE_VPP0)) {
		cbcr_disable(io, BaldurVideoWinCc, CBCR_VPP0);
	}
	cbcr_disable(io, BaldurVideoWinCc, CBCR_MVS0B);
	cbcr_disable(io, BaldurVideoWinCc, CBCR_MVS0);
	cbcr_disable(io, BaldurVideoWinCc, CBCR_MVS0_FREERUN);
	cc_wr(io, MEM_MVS0_FREERUN, cc_rd(io, MEM_MVS0_FREERUN) | (1u << 3));
	cbcr_disable(io, BaldurVideoWinGcc, BALDUR_GCC_VIDEO_AXI0_OFF);

	if (!(efuse & BALDUR_EFUSE_DISABLE_VPP1) && !gdsc_disable(io, st, GDSC_VPP1, 68u)) {
		ok = false;
	}
	if (!(efuse & BALDUR_EFUSE_DISABLE_VPP0) && !gdsc_disable(io, st, GDSC_VPP0, 69u)) {
		ok = false;
	}
	if (!gdsc_disable(io, st, GDSC_MVS0, 70u)) {
		ok = false;
	}
	if (ok) {
		st->hardware_on = false;
	}
	return ok;
}
