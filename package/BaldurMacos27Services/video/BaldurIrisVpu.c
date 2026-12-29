/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BALDUR (TB323FU / SM8850P / Kaanapali) Iris VPU 4.0 register sequences.
 * Aligned with Linux v7.3 iris_vpu4x.c / iris_vpu_common.c and tb323fu-linux
 * patch 0088 (always clear AON_WRAPPER_MVP_NOC_LPI_CONTROL back to 0 after
 * handshake so subsequent resumes do not hang firmware).
 */
#include "BaldurIrisVpu.h"
#include "BaldurVideoHw.h"

#define VCODEC_SS_IDLE_STATUSN                    0x00070u
#define AON_MVP_NOC_RESET                         0x1f000u
#define AON_WRAPPER_MVP_NOC_RESET_REQ             (AON_MVP_NOC_RESET + 0x000u)
#define AON_WRAPPER_MVP_NOC_RESET_ACK             (AON_MVP_NOC_RESET + 0x004u)
#define AON_WRAPPER_MVP_NOC_RESET_SYNCRST         (AON_MVP_NOC_RESET + 0x008u)
#define MVP_NOC_RESET_REQ_MASK                    0x70103u
#define MVP_APV_NOC_RESET_MASK                    0x080200u
#define VPU_IDLE_BITS                             0x7103u

#define CPU_CS                                    0xa0000u
#define CPU_CS_A2HSOFTINTCLR                      (CPU_CS + 0x01cu)
#define CTRL_INIT                                 (CPU_CS + 0x048u)
#define CTRL_STATUS                               (CPU_CS + 0x04cu)
#define CTRL_STATUS_INIT_DONE                     (1u << 0)
#define CTRL_ERROR_STATUS_M                       0xfeu
#define CTRL_STATUS_PC_READY                      0x100u
#define CTRL_INIT_IDLE_MSG_BMSK                   (1u << 30)
#define QTBL_INFO                                 (CPU_CS + 0x050u)
#define QTBL_ADDR                                 (CPU_CS + 0x054u)
#define CPU_CS_SCIACMDARG3                        (CPU_CS + 0x058u)
#define SFR_ADDR                                  (CPU_CS + 0x05cu)
#define UC_REGION_ADDR                            (CPU_CS + 0x064u)
#define UC_REGION_SIZE                            (CPU_CS + 0x068u)
#define CPU_CS_H2XSOFTINTEN                       (CPU_CS + 0x148u)
#define CPU_IC_SOFTINT                            (CPU_CS + 0x150u)
#define CPU_CS_AHB_BRIDGE_SYNC_RESET              (CPU_CS + 0x160u)
#define CPU_CS_X2RPMH                             (CPU_CS + 0x168u)
#define CPU_CS_APV_BRIDGE_SYNC_RESET              (CPU_CS + 0x174u)

#define CORE_BRIDGE_SW_RESET                      1u
#define CORE_BRIDGE_HW_RESET_DISABLE              2u
#define MSK_SIGNAL_FROM_TENSILICA                 1u
#define MSK_CORE_POWER_ON                         2u

#define WRAPPER                                   0xb0000u
#define WRAPPER_EFUSE_MONITOR                     (WRAPPER + 0x008u)
#define WRAPPER_INTR_STATUS                       (WRAPPER + 0x00cu)
#define WRAPPER_INTR_STATUS_A2H                   (1u << 2)
#define WRAPPER_INTR_STATUS_A2HWD                 (1u << 3)
#define WRAPPER_INTR_MASK                         (WRAPPER + 0x010u)
#define WRAPPER_INTR_MASK_A2HCPU                  (1u << 2)
#define WRAPPER_INTR_MASK_A2HWD                   (1u << 3)
#define WRAPPER_DEBUG_BRIDGE_LPI_CONTROL          (WRAPPER + 0x054u)
#define WRAPPER_DEBUG_BRIDGE_LPI_STATUS           (WRAPPER + 0x058u)
#define WRAPPER_IRIS_CPU_NOC_LPI_CONTROL          (WRAPPER + 0x05cu)
#define WRAPPER_IRIS_CPU_NOC_LPI_STATUS           (WRAPPER + 0x060u)
#define WRAPPER_IRIS_VCODEC_VPU_WRAPPER_SPARE_0   (WRAPPER + 0x078u)
#define WRAPPER_CORE_POWER_STATUS                 (WRAPPER + 0x080u)
#define WRAPPER_CORE_CLOCK_CONFIG                 (WRAPPER + 0x088u)
#define CORE_CLK_HALT                             (1u << 0)
#define APV_CLK_HALT                              (1u << 1)

#define REQ_POWER_DOWN_PREP                       1u
#define NOC_LPI_STATUS_DONE                       (1u << 0)
#define NOC_LPI_STATUS_DENY                       (1u << 1)
#define NOC_LPI_STATUS_ACTIVE                     (1u << 2)

#define WRAPPER_TZ                                0xc0000u
#define WRAPPER_TZ_CPU_STATUS                     (WRAPPER_TZ + 0x010u)

#define AON                                       0xe0000u
#define AON_WRAPPER_MVP_NOC_LPI_CONTROL           (AON + 0x000u)
#define AON_WRAPPER_MVP_NOC_LPI_STATUS            (AON + 0x004u)
#define AON_WRAPPER_MVP_VIDEO_CTL_NOC_LPI_CONTROL (AON + 0x02cu)
#define AON_WRAPPER_MVP_VIDEO_CTL_NOC_LPI_STATUS  (AON + 0x030u)

#define SFR_ARCH_OFFSET                           1u

static inline uint32_t
vpu_rd(const struct baldur_iris_vpu_io *io, uint32_t off)
{
	return io->read(io->ctx, off);
}

static inline void
vpu_wr(const struct baldur_iris_vpu_io *io, uint32_t off, uint32_t val)
{
	io->write(io->ctx, off, val);
}

static bool
vpu_poll_eq(const struct baldur_iris_vpu_io *io, uint32_t off, uint32_t mask,
            uint32_t want, unsigned step_us, unsigned timeout_us)
{
	for (unsigned waited = 0u;; waited += step_us) {
		if ((vpu_rd(io, off) & mask) == want) {
			return true;
		}
		if (waited >= timeout_us) {
			return false;
		}
		io->delay_us(io->ctx, step_us);
	}
}

static bool
vpu_poll_any(const struct baldur_iris_vpu_io *io, uint32_t off, uint32_t mask,
             unsigned step_us, unsigned timeout_us)
{
	for (unsigned waited = 0u;; waited += step_us) {
		if ((vpu_rd(io, off) & mask) != 0u) {
			return true;
		}
		if (waited >= timeout_us) {
			return false;
		}
		io->delay_us(io->ctx, step_us);
	}
}

static bool
lpi_handshake(const struct baldur_iris_vpu_io *io, uint32_t ctrl_reg, uint32_t stat_reg)
{
	bool ok = false;
	vpu_wr(io, ctrl_reg, REQ_POWER_DOWN_PREP);
	for (unsigned count = 0u; count < 1000u; ++count) {
		const uint32_t val = vpu_rd(io, stat_reg);
		const bool done = (val & NOC_LPI_STATUS_DONE) != 0u;
		const bool busy = (val & (NOC_LPI_STATUS_DENY | NOC_LPI_STATUS_ACTIVE)) != 0u;
		if (done || !busy) {
			ok = true;
			break;
		}
		vpu_wr(io, ctrl_reg, 0u);
		io->delay_us(io->ctx, 15u);
		vpu_wr(io, ctrl_reg, REQ_POWER_DOWN_PREP);
	}
	if (!ok) {
		ok = vpu_poll_eq(io, stat_reg, NOC_LPI_STATUS_DONE, NOC_LPI_STATUS_DONE, 200u, 2000u);
	}
	/* Patch 0088: MUST release LPI power-down request back to 0 after handshake. */
	vpu_wr(io, ctrl_reg, 0u);
	return ok;
}

static void
sync_reset_bridge(const struct baldur_iris_vpu_io *io, uint32_t reg)
{
	vpu_wr(io, reg, CORE_BRIDGE_SW_RESET | CORE_BRIDGE_HW_RESET_DISABLE);
	vpu_wr(io, reg, CORE_BRIDGE_HW_RESET_DISABLE);
	vpu_wr(io, reg, 0u);
}

void
baldur_iris_vpu_preset(const struct baldur_iris_vpu_io *io)
{
	/* Kaanapali QoS/VBIF preset table (matched with SM8850P Iris VPU 4.0 drivers). */
	vpu_wr(io, WRAPPER_CORE_CLOCK_CONFIG, 0x00000000u);
	vpu_wr(io, 0x013030u, 0x33332211u);
	vpu_wr(io, 0x013034u, 0x44444444u);
	vpu_wr(io, 0x013038u, 0x00001001u);
	vpu_wr(io, 0x013040u, 0x00000000u);
	vpu_wr(io, 0x013048u, 0x0000ffffu);
	vpu_wr(io, 0x013430u, 0x33332211u);
	vpu_wr(io, 0x013434u, 0x44444444u);
	vpu_wr(io, 0x013438u, 0x00001001u);
	vpu_wr(io, 0x013440u, 0x00000000u);
	vpu_wr(io, 0x013448u, 0x0000ffffu);
	vpu_wr(io, 0x013830u, 0x33332211u);
	vpu_wr(io, 0x013834u, 0x44444444u);
	vpu_wr(io, 0x013838u, 0x00001010u);
	vpu_wr(io, 0x0a013cu, 0x00000099u);
	/* Keep CPU/watchdog IRQ sources masked until SPI handler is attached. */
	vpu_wr(io, WRAPPER_INTR_MASK,
	       vpu_rd(io, WRAPPER_INTR_MASK) | WRAPPER_INTR_MASK_A2HWD | WRAPPER_INTR_MASK_A2HCPU);
}

void
baldur_iris_vpu_irq_enable(const struct baldur_iris_vpu_io *io, bool enable)
{
	uint32_t mask = vpu_rd(io, WRAPPER_INTR_MASK);
	if (enable) {
		mask &= ~(WRAPPER_INTR_MASK_A2HWD | WRAPPER_INTR_MASK_A2HCPU);
	} else {
		mask |= (WRAPPER_INTR_MASK_A2HWD | WRAPPER_INTR_MASK_A2HCPU);
	}
	vpu_wr(io, WRAPPER_INTR_MASK, mask);
}

void
baldur_iris_vpu_prepare_hwmode(const struct baldur_iris_vpu_io *io)
{
	const uint32_t efuse = vpu_rd(io, WRAPPER_EFUSE_MONITOR);
	if (!(efuse & BALDUR_EFUSE_DISABLE_APV)) {
		sync_reset_bridge(io, CPU_CS_APV_BRIDGE_SYNC_RESET);
	}
	sync_reset_bridge(io, CPU_CS_AHB_BRIDGE_SYNC_RESET);
}

int
baldur_iris_vpu_boot(const struct baldur_iris_vpu_io *io, uint32_t uc_iova,
                     uint32_t uc_region_size, uint32_t sfr_iova, uint32_t *out_status)
{
	vpu_wr(io, UC_REGION_ADDR, uc_iova);
	vpu_wr(io, UC_REGION_SIZE, uc_region_size);
	vpu_wr(io, QTBL_ADDR, uc_iova);
	vpu_wr(io, QTBL_INFO, 1u);
	if (sfr_iova) {
		vpu_wr(io, SFR_ADDR, sfr_iova + SFR_ARCH_OFFSET);
	}
	vpu_wr(io, WRAPPER_IRIS_VCODEC_VPU_WRAPPER_SPARE_0, 1u);
	vpu_wr(io, CTRL_INIT, 1u);
	vpu_wr(io, CPU_CS_SCIACMDARG3, 1u);

	uint32_t s = 0u;
	for (unsigned tries = 0u; !s && tries < 2000u; ++tries) {
		s = vpu_rd(io, CTRL_STATUS);
		if (s != 0u) {
			break;
		}
		io->delay_us(io->ctx, 50u);
	}
	if (out_status) {
		*out_status = s;
	}
	if (!s) {
		return -2;
	}
	if ((s & CTRL_ERROR_STATUS_M) != 0u || (s & CTRL_STATUS_INIT_DONE) == 0u) {
		return -1;
	}
	vpu_wr(io, CPU_CS_H2XSOFTINTEN, 1u);
	vpu_wr(io, CPU_CS_X2RPMH, 0u);
	return 0;
}

void
baldur_iris_vpu_raise(const struct baldur_iris_vpu_io *io)
{
	vpu_wr(io, CPU_IC_SOFTINT, 1u);
}

uint32_t
baldur_iris_vpu_clear(const struct baldur_iris_vpu_io *io)
{
	const uint32_t status = vpu_rd(io, WRAPPER_INTR_STATUS);
	const uint32_t mask = WRAPPER_INTR_STATUS_A2H | WRAPPER_INTR_STATUS_A2HWD | CTRL_INIT_IDLE_MSG_BMSK;
	vpu_wr(io, CPU_CS_A2HSOFTINTCLR, 1u);
	return (status & mask) ? status : 0u;
}

bool
baldur_iris_vpu_watchdog(uint32_t intr_status)
{
	return (intr_status & WRAPPER_INTR_STATUS_A2HWD) != 0u;
}

enum baldur_iris_pc_state
baldur_iris_vpu_pc_state(const struct baldur_iris_vpu_io *io)
{
	const uint32_t ctrl = vpu_rd(io, CTRL_STATUS);
	if (ctrl & CTRL_STATUS_PC_READY) {
		return BaldurIrisPcReady;
	}
	const bool wfi = (vpu_rd(io, WRAPPER_TZ_CPU_STATUS) & 1u) != 0u;
	const bool idle = (ctrl & CTRL_INIT_IDLE_MSG_BMSK) != 0u;
	return (wfi && idle) ? BaldurIrisPcPrepare : BaldurIrisPcBusy;
}

bool
baldur_iris_vpu_pc_wait(const struct baldur_iris_vpu_io *io)
{
	return vpu_poll_eq(io, CTRL_STATUS, CTRL_STATUS_PC_READY, CTRL_STATUS_PC_READY, 250u, 2500u) &&
	       vpu_poll_eq(io, WRAPPER_TZ_CPU_STATUS, 1u, 1u, 250u, 2500u);
}

/* Linux v7.3 iris_vpu4x_power_off_apv + patch 0088. */
bool
baldur_iris_vpu_power_off_apv(const struct baldur_iris_vpu_io *io)
{
	const uint32_t clk_cfg = vpu_rd(io, WRAPPER_CORE_CLOCK_CONFIG);
	if (clk_cfg & APV_CLK_HALT) {
		vpu_wr(io, WRAPPER_CORE_CLOCK_CONFIG, clk_cfg & ~APV_CLK_HALT);
	}
	if (!lpi_handshake(io, AON_WRAPPER_MVP_NOC_LPI_CONTROL, AON_WRAPPER_MVP_NOC_LPI_STATUS)) {
		return false;
	}
	vpu_wr(io, AON_WRAPPER_MVP_NOC_RESET_REQ, MVP_APV_NOC_RESET_MASK);
	io->delay_us(io->ctx, 15u);
	if (!vpu_poll_any(io, AON_WRAPPER_MVP_NOC_RESET_ACK, MVP_APV_NOC_RESET_MASK, 200u, 2000u)) {
		vpu_wr(io, AON_WRAPPER_MVP_NOC_RESET_REQ, 0u);
		return false;
	}
	vpu_wr(io, AON_WRAPPER_MVP_NOC_RESET_SYNCRST, 0u);
	vpu_wr(io, AON_WRAPPER_MVP_NOC_RESET_REQ, 0u);
	if (!vpu_poll_eq(io, AON_WRAPPER_MVP_NOC_RESET_ACK, 0xffffffffu, 0u, 200u, 2000u)) {
		return false;
	}
	sync_reset_bridge(io, CPU_CS_APV_BRIDGE_SYNC_RESET);
	return true;
}

/* Linux v7.3 iris_vpu4x_power_off_hardware + patch 0088. */
bool
baldur_iris_vpu_power_off_hw(const struct baldur_iris_vpu_io *io)
{
	if (!(vpu_rd(io, WRAPPER_CORE_POWER_STATUS) & (1u << 1))) {
		return true;
	}
	if (vpu_rd(io, WRAPPER_CORE_CLOCK_CONFIG) & CORE_CLK_HALT) {
		vpu_wr(io, WRAPPER_CORE_CLOCK_CONFIG, 0u);
	}
	(void)vpu_poll_any(io, VCODEC_SS_IDLE_STATUSN, VPU_IDLE_BITS, 2000u, 20000u);

	if (!lpi_handshake(io, AON_WRAPPER_MVP_NOC_LPI_CONTROL, AON_WRAPPER_MVP_NOC_LPI_STATUS)) {
		return false;
	}
	vpu_wr(io, AON_WRAPPER_MVP_NOC_RESET_REQ, MVP_NOC_RESET_REQ_MASK);
	io->delay_us(io->ctx, 15u);
	if (!vpu_poll_any(io, AON_WRAPPER_MVP_NOC_RESET_ACK, MVP_NOC_RESET_REQ_MASK, 200u, 2000u)) {
		vpu_wr(io, AON_WRAPPER_MVP_NOC_RESET_REQ, 0u);
		return false;
	}
	vpu_wr(io, AON_WRAPPER_MVP_NOC_RESET_SYNCRST, 0u);
	vpu_wr(io, AON_WRAPPER_MVP_NOC_RESET_REQ, 0u);
	if (!vpu_poll_eq(io, AON_WRAPPER_MVP_NOC_RESET_ACK, 0xffffffffu, 0u, 200u, 2000u)) {
		return false;
	}
	sync_reset_bridge(io, CPU_CS_AHB_BRIDGE_SYNC_RESET);
	return true;
}

bool
baldur_iris_vpu_power_off_ctrl(const struct baldur_iris_vpu_io *io)
{
	bool ok = true;
	vpu_wr(io, CPU_CS_X2RPMH, MSK_SIGNAL_FROM_TENSILICA | MSK_CORE_POWER_ON);

	if (!lpi_handshake(io, WRAPPER_IRIS_CPU_NOC_LPI_CONTROL, WRAPPER_IRIS_CPU_NOC_LPI_STATUS)) {
		ok = false;
	}
	if (!lpi_handshake(io, AON_WRAPPER_MVP_VIDEO_CTL_NOC_LPI_CONTROL, AON_WRAPPER_MVP_VIDEO_CTL_NOC_LPI_STATUS)) {
		ok = false;
	}

	vpu_wr(io, WRAPPER_DEBUG_BRIDGE_LPI_CONTROL, 0u);
	if (!vpu_poll_eq(io, WRAPPER_DEBUG_BRIDGE_LPI_STATUS, 0xffffffffu, 0u, 200u, 2000u)) {
		ok = false;
	}
	return ok;
}
