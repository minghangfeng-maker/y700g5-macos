/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * wuji audio (wuji-f 0x4): the amplifiers' I2C bus and the TLMM pins the audio path needs.
 *
 * Android's wuji.dts: qupv3_se4_i2c i2c@a90000 (QUPv3 wrapper 1 = qupv3_1 @ac0000, SE4), status "ok", clocks gcc 0x59 (se-clk), no
 * clock-frequency; pins qupv3_se4_i2c: GPIO 36 (SDA) and 37 (SCL), function qup1_se4 = 1 (xlie-linux 0eca928 pinctrl-kaanapali.c:
 * PINGROUP(36/37, qup1_se4, ...)), 2 mA, pull-up. On it: aw882xx_smartpa@34 and @37 (WujiAudioAmp.c).
 *
 * The transfers: UniXNU-sheng package/GeniI2c.c + GeniI2c.h (HEAD 639d6a0, byte-identical, sha256 c4c38f29... / 82dbf343...), the
 * FIFO-mode GENI I2C core sheng's AudioProbe.cpp drives its CS35L43 amplifiers with (asteroids/aston the same core), polled as
 * AudioProbe.cpp transfer() does it: 20 us steps, 1000 per stage, then the core's cancel / abort / give-up ladder (60 ms at most).
 * Why FIFO and not the GPI DMA engine this file used before: SE4 is not FIFO-fused (apfs-111: "SE4 fw 0x301 if_disable 0
 * dma_mode 0 gsi_ev 0"); Linux i2c-qcom-geni takes GPI only when FIFO_IF_DISABLE is set, so Android drives this SE in FIFO / SE-DMA
 * mode. FIFO needs no SMMU stream, no DMA page and no GPII, and the core recovers after an error (apfs-111: after the NACK on 0x34 the
 * GPI channel was left in error and the read of 0x37 timed out). The GPI copy (pudding_gpi.c) had no other wuji user and is gone.
 *
 * The engine's clock and SCL timing: AudioProbe.cpp setupBus (sheng 639d6a0) - the boot loader's CLK_CFG and SCL counters are kept when
 * set; otherwise geni_se_init's writes, CLK_SEL = the SE source's 19.2 MHz level and 400 kHz from 19.2 MHz (CLK_CFG divider 2, SCL
 * counters 5/11/22 = Linux geni_i2c_clk_map_19p2mhz, and the {2, 5, 11, 22} this file's GPI config TRE used). The source: SE4's RCG
 * gcc_qupv3_wrap1_s4_clk_src cmd_rcgr 0x183dc (xlie-linux 0eca928 gcc-kaanapali.c, a DFS RCG; wuji's ClockDxe 0x83dc); with DFS on,
 * the DFS level whose source is TCXO undivided; with DFS off, the RCG itself, switched to XO/1 only if it is not there already (wuji
 * TouchProbe.cpp clocks(), pandora pt_clocks). geni_i2c_prepare refuses an engine without CLK_CFG enable and SCL counters.
 *
 * Kept from wuji's own (the order of every access, each new region announced by a "next:" line and a 1.2 s pause so the disk log
 * names it before a hang; apfs-106 review):
 *   1. TLMM GPIO 36/37 read, muxed to qup1_se4 only if still GPIOs (pandora_amp.c:136-148 pa_gpio's control word).
 *   2. GCC 0x52008: wrapper 1 core 2x / core / m_ahb / s_ahb (18-21) and SE4 (26: gcc-kaanapali.c gcc_qupv3_wrap1_s4_clk enable_mask
 *      BIT(26)) voted through sm8850_gcc_update32 (Sm8850Platform, UniXNU-sm8550-common's locked GCC update, as sheng votes).
 *   3. GCC branch status (CLK_OFF, bit 31) awaited, 10 ms each: the wrapper branches pandora_amp.c pg_vote checks (0x2315c, 0x23148,
 *      0x23140, 0x23144) and SE4's own branch 0x183cc (gcc-kaanapali.c halt_reg); a branch that stays off stops the open (EIO) before
 *      any SE4 access (an unclocked QUP read stalls the bus). Then SE4's RCG read in the same GCC page.
 *   4. SE4 0xa90000: firmware, FIFO state, clock, timing logged; set up as above; geni_i2c_prepare (FIFO, 8-bit packing, M_IRQ enables;
 *      the SE interrupt is never routed: the transfers poll).
 *   5. The first transfer.
 * b5 amp stage 1 (wuji only; GeniI2c.c stays byte-identical to sheng): after a failed transfer the engine's late CMD_FAILURE / CMD_DONE
 * are awaited (1 ms) and cleared, so they cannot fail the next one; SE4's I/O registers and the pads are logged at open. apfs-121: both
 * amplifiers answered on the bus as opened, so b5's id ladder (rungs B-D: SE I/O init, I2C pull, 100 kHz) and its SCL pad sampler are gone.
 *
 * apfs-109 freeze: ml_io_map's entries are KMA_PERMANENT (osfmk/arm/io_map.c), and ml_io_unmap of one panics in vm_map_delete with
 * kernel_map locked. Every window here comes from ml_io_map_unmappable (VM_WIMG_IO), which ml_io_unmap can take back.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <kern/clock.h>
#include <machine/machine_routines.h>
#include "WujiLog.h"
#include "WujiAudio.h"
#include "GeniI2c.h"
#include "Sm8850Platform/Sm8850GeniUart.h"

extern vm_offset_t ml_io_map_unmappable(vm_offset_t, vm_size_t, unsigned int);
extern void ml_io_unmap(vm_offset_t, vm_size_t);
/* Device-nGnRnE windows that ml_io_unmap can free (ml_io_map's are permanent: unmapping one panics; header, apfs-109). */
#define wa_map(pa, len) ml_io_map_unmappable((vm_offset_t)(pa), (vm_size_t)(len), VM_WIMG_IO)

/* After every "next:" line: the disk log flushes about once a second. */
static void
wa_next_pause(void)
{
	IOSleep(1200);
}

/* ---- TLMM (pandora_amp.c:136-148 pa_gpio) ---------------------------------------------------------------------------- */

#define WA_TLMM_PA  0x0f100000u   /* TouchProbe.cpp: pins 0x1000 apart from 0x0f100000; 0x0f0xxxxx hangs the bus */

static uint32_t
io_rd(vm_offset_t b, uint32_t o)
{
	uint32_t v = *(volatile uint32_t *)(b + o);
	__asm__ volatile ("dmb oshld" ::: "memory");
	return v;
}

static void
io_wr(vm_offset_t b, uint32_t o, uint32_t v)
{
	__asm__ volatile ("dmb oshst" ::: "memory");
	*(volatile uint32_t *)(b + o) = v;
	__asm__ volatile ("dsb osh" ::: "memory");
}

uint32_t
wuji_audio_gpio_read(unsigned n, uint32_t *io)
{
	vm_offset_t t = wa_map(WA_TLMM_PA + n * 0x1000u, 0x1000);
	if (!t) {
		return 0xffffffffu;
	}
	const uint32_t ctl = io_rd(t, 0);
	if (io) *io = io_rd(t, 4);
	ml_io_unmap(t, 0x1000);
	return ctl;
}

void
wuji_audio_gpio(unsigned n, unsigned func, unsigned pull, unsigned ma, int out)
{
	vm_offset_t t = wa_map(WA_TLMM_PA + n * 0x1000u, 0x1000);
	if (!t) {
		return;
	}
	const uint32_t old = io_rd(t, 0);
	if (out >= 0) {
		io_wr(t, 4, out ? 2u : 0u);
	}
	uint32_t ctl = old & ~0x3ffu;
	ctl |= pull | (func << 2) | ((ma / 2 - 1) << 6) | (out >= 0 ? 0x200u : 0u);
	if (ctl & (1u << 11)) {
		ctl |= 1u << 12;     /* an eGPIO: claim it for the TLMM, as pinctrl-msm does */
	}
	io_wr(t, 0, ctl);
	WUJI_LOG("audio: GPIO %u control %#x -> %#x (io %#x)\n", n, old, io_rd(t, 0), io_rd(t, 4));
	ml_io_unmap(t, 0x1000);
}

/* ---- the bus ------------------------------------------------------------------------------------------------------- */

#define WA_GCC_VOTE_PA   0x00152000u     /* GCC 0x52000 page: wrapper 1's vote at +0x008 (pudding_battery.c PB_GCC_PA) */
#define WA_GCC_VOTE      0x008u
#define WA_VOTE_BITS     ((0xfu << 18) | (1u << 26))   /* wrapper 1 core 18-19, m_axi 20, s_ahb 21; SE4 26 (SE5 is 27) */
#define WA_GCC_BR_PA     0x00123000u     /* the wrapper 1 branches at GCC 0x23140-0x2315c (pandora_amp.c pg_vote) */
#define WA_GCC_SE_PA     0x00118000u     /* GCC 0x18000 page: the wrapper 1 SE branches and RCGs */
#define WA_GCC_SE4_CBCR  0x3ccu          /* gcc_qupv3_wrap1_s4_clk halt_reg 0x183cc (gcc-kaanapali.c; ClockDxe 0x83cc) */
#define WA_GCC_SE4_RCG   0x3dcu          /* gcc_qupv3_wrap1_s4_clk_src cmd_rcgr 0x183dc (gcc-kaanapali.c; ClockDxe 0x83dc) */
#define WA_RCG_CFG       0x4u
#define WA_RCG_DFSR      0x14u           /* bit 0: DFS enabled (clk-rcg2.c SE_CMD_DFSR_OFFSET) */
#define WA_RCG_PERF(l)   (0x1cu + 4u * (l))
#define WA_SE_PA         0x00a90000u
#define WA_SE_LEN        0x4000u
#define WA_SDA           36u
#define WA_SCL           37u
/* sheng AudioProbe.cpp kClkCfg / kSclCounters: 400 kHz from 19.2 MHz. */
#define WA_CLK_CFG       ((2u << 4) | 1u)
#define WA_SCL_COUNTERS  ((5u << 20) | (11u << 10) | 22u)
#define WA_GENI_STATUS   0x40u
#define WA_CLK_SEL       0x7cu
#define WA_GSI_EVENT_EN  0xe18u
/* geni_se_init's I/O registers (Linux qcom-geni-se.h): FORCE_DEFAULT, OUTPUT_CTRL (default 0x7f), CGC_CTRL (DEFAULT_CGC_EN 0x7f),
 * SE_DMA_GENERAL_CFG, and SE_GENI_IOS (bit 0 SDA / RX, bit 1 SCL / CTS as the SE sees its pads). */
#define WA_FORCE_DEFAULT 0x20u
#define WA_OUTPUT_CTRL   0x24u
#define WA_CGC_CTRL      0x28u
#define WA_DMA_GEN_CFG   0xe30u
#define WA_GENI_IOS      0x908u
typedef struct {
	GeniI2c bus;
	vm_offset_t vote, gcc18, se;   /* kept mapped while the bus is open (vote and gcc18 for good) */
	uint32_t vote_before;
	bool open, announced;
} WaBus;

static WaBus *wa;   /* IOMallocZero at the first open: the kernel's __DATA has one page left */

static uint32_t
wa_se_rd(void *ctx, uint32_t reg)
{
	return io_rd((vm_offset_t)ctx, reg);
}

static void
wa_se_wr(void *ctx, uint32_t reg, uint32_t value)
{
	io_wr((vm_offset_t)ctx, reg, value);
}

/* One branch's CLK_OFF (bit 31) awaited, 10 ms at most. */
static bool
branch_on(vm_offset_t page, uint32_t page_pa, uint32_t off)
{
	for (unsigned t = 0; t < 10000 && (io_rd(page, off) & 0x80000000u); t++) {
		delay(1);
	}
	const uint32_t v = io_rd(page, off);
	if (v & 0x80000000u) {
		WUJI_LOG("audio i2c: GCC branch %#x stays off (%#x): SE4 not touched\n", page_pa - 0x100000u + off, v);
		return false;
	}
	return true;
}

/* The wrapper 1 branches (pandora_amp.c pg_vote: core 2x, core, m_ahb, s_ahb), then SE4's own (pg_vote checks SE5's 0x18508). */
static bool
branches_on(void)
{
	static const uint32_t br[4] __attribute__((section("__DATA_CONST,__const"))) = {0x15c, 0x148, 0x140, 0x144};
	vm_offset_t b = wa_map(WA_GCC_BR_PA, 0x1000);
	if (!b) {
		return false;
	}
	bool on = true;
	for (unsigned i = 0; i < 4 && on; i++) {
		on = branch_on(b, WA_GCC_BR_PA, br[i]);
	}
	ml_io_unmap(b, 0x1000);
	if (!on) {
		return false;
	}
	if (!wa->gcc18 && !(wa->gcc18 = wa_map(WA_GCC_SE_PA, 0x1000))) {
		return false;
	}
	return branch_on(wa->gcc18, WA_GCC_SE_PA, WA_GCC_SE4_CBCR);
}

/* An RCG configuration (CFG or a DFS PERF_CFG) that gives 19.2 MHz: source 10:8 TCXO (gcc_parent_map_0 0), no M/N (13:12), half-integer
 * divider 4:0 bypass or 1 (sheng TouchBoard.h tb_dfs_level_hz == 19200000 for this parent map). */
static bool
rcg_xo(uint32_t cfg)
{
	return (cfg & 0x3700u) == 0 && (cfg & 0x1fu) <= 1u;
}

/* SE4's CLK_SEL for 19.2 MHz (AudioProbe.cpp setupBus's DFS search): with DFS on, the first TCXO level; with DFS off, 0 when the RCG runs
 * at XO/1. -1: none. Reads only. */
static int
se4_xo_level(uint32_t *cfg, uint32_t *dfsr)
{
	const vm_offset_t g = wa->gcc18;
	*cfg = io_rd(g, WA_GCC_SE4_RCG + WA_RCG_CFG);
	*dfsr = io_rd(g, WA_GCC_SE4_RCG + WA_RCG_DFSR);
	if (!(*dfsr & 1u)) {
		return rcg_xo(*cfg) ? 0 : -1;
	}
	for (int l = 0; l < 8; l++) {
		if (rcg_xo(io_rd(g, WA_GCC_SE4_RCG + WA_RCG_PERF((unsigned)l)))) {
			return l;
		}
	}
	return -1;
}

/* DFS off and not at XO: the RCG to XO/1 (wuji TouchProbe.cpp clocks(), pandora pt_clocks): CFG source 0, divider 1, no M/N, HW clock
 * control off, then the update bit, 5 ms at most. */
static bool
se4_rcg_xo(void)
{
	const vm_offset_t g = wa->gcc18;
	const uint32_t r = WA_GCC_SE4_RCG;
	io_wr(g, r + WA_RCG_CFG, (io_rd(g, r + WA_RCG_CFG) & ~(0x371fu | (1u << 20))) | 1u);
	io_wr(g, r, io_rd(g, r) | 1u);
	for (unsigned t = 0; t < 5000 && (io_rd(g, r) & 1u); t++) {
		delay(1);
	}
	const uint32_t cmd = io_rd(g, r), cfg = io_rd(g, r + WA_RCG_CFG);
	WUJI_LOG("audio i2c: SE4 RCG to XO/1: cmd %#x cfg %#x\n", cmd, cfg);
	return !(cmd & 1u) && rcg_xo(cfg);
}

/* geni_se_init's I/O writes (Linux geni_se_io_init; sheng AudioProbe.cpp setupBus): clock gating controls on, default output control,
 * force default. The clock and the SCL timing are not touched. */
static void
se4_io_init(vm_offset_t se)
{
	io_wr(se, WA_CGC_CTRL, io_rd(se, WA_CGC_CTRL) | 0x7fu);         /* GENI_CGC_CTRL: clock gating controls on */
	io_wr(se, WA_DMA_GEN_CFG, io_rd(se, WA_DMA_GEN_CFG) | 0xfu);    /* SE_DMA_GENERAL_CFG: DMA clock gating controls on */
	io_wr(se, WA_OUTPUT_CTRL, 0x7fu);                               /* GENI_OUTPUT_CTRL: default output control */
	io_wr(se, WA_FORCE_DEFAULT, 1u);                                /* GENI_FORCE_DEFAULT_REG */
}

/* sheng AudioProbe.cpp setupBus (639d6a0): the boot loader's clock and timing kept when set, else geni_se_init's writes and 400 kHz. */
static int
se4_setup(vm_offset_t se, int level, uint32_t dfsr)
{
	const uint32_t clk = io_rd(se, GENI_CLK_CFG), scl = io_rd(se, GENI_SCL_COUNTERS);
	if ((clk & 1u) && scl) {
		WUJI_LOG("audio i2c: SE4 keeps the boot loader's clock %#x, SCL counters %#x\n", clk, scl);
	} else {
		if (level < 0 && !(dfsr & 1u) && se4_rcg_xo()) {
			level = 0;
		}
		if (level < 0) {
			WUJI_LOG("audio i2c: SE4: no 19.2 MHz source level (DFS %#x): not set up\n", dfsr);
			return EIO;
		}
		se4_io_init(se);
		io_wr(se, WA_GSI_EVENT_EN, 0);                  /* no GSI events */
		io_wr(se, WA_CLK_SEL, (uint32_t)level);
		io_wr(se, GENI_CLK_CFG, WA_CLK_CFG);
		io_wr(se, GENI_SCL_COUNTERS, WA_SCL_COUNTERS);
		WUJI_LOG("audio i2c: SE4 set up: level %d, clock %#x -> %#x, SCL counters %#x -> %#x (400 kHz)\n", level, clk,
		    io_rd(se, GENI_CLK_CFG), scl, io_rd(se, GENI_SCL_COUNTERS));
	}
	if (io_rd(se, WA_GSI_EVENT_EN) & 0xfu) {
		io_wr(se, WA_GSI_EVENT_EN, 0);                  /* a GSI mode left behind: FIFO events only */
	}
	return 0;
}

int
wuji_audio_i2c_open(void)
{
	if (wa && wa->open) {
		return 0;
	}
	if (!wa && !(wa = IOMallocZero(sizeof(*wa)))) {
		return ENOMEM;
	}
	/* Pins: SDA/SCL to qup1_se4 (function 1) unless already muxed away from GPIO. */
	WUJI_LOG("audio i2c: next: TLMM GPIO %u, %u %#x\n", WA_SDA, WA_SCL, WA_TLMM_PA + WA_SDA * 0x1000u);
	wa_next_pause();
	uint32_t io = 0;
	const uint32_t sda = wuji_audio_gpio_read(WA_SDA, &io), scl = wuji_audio_gpio_read(WA_SCL, NULL);
	WUJI_LOG("audio i2c: pins before: GPIO %u %#x (io %#x), GPIO %u %#x\n", WA_SDA, sda, io, WA_SCL, scl);
	if (((sda >> 2) & 0xfu) == 0) wuji_audio_gpio(WA_SDA, 1, 3, 2, -1);
	if (((scl >> 2) & 0xfu) == 0) wuji_audio_gpio(WA_SCL, 1, 3, 2, -1);
	/* Clocks: our votes added to what is there (taken back by close). */
	WUJI_LOG("audio i2c: next: GCC wrapper 1 vote %#x\n", WA_GCC_VOTE_PA + WA_GCC_VOTE);
	wa_next_pause();
	if (!wa->vote && !(wa->vote = wa_map(WA_GCC_VOTE_PA, 0x1000))) {
		return ENOMEM;
	}
	wa->vote_before = io_rd(wa->vote, WA_GCC_VOTE);
	if (!sm8850_gcc_update32((volatile uint32_t *)(wa->vote + WA_GCC_VOTE), 0, WA_VOTE_BITS)) {
		WUJI_LOG("audio i2c: GCC vote not taken (%#x)\n", io_rd(wa->vote, WA_GCC_VOTE));
		wuji_audio_i2c_close();
		return EIO;
	}
	WUJI_LOG("audio i2c: next: GCC wrapper 1 branches %#x-%#x, SE4 branch %#x, RCG %#x (vote %#x -> %#x)\n", WA_GCC_BR_PA + 0x140u,
	    WA_GCC_BR_PA + 0x15cu, WA_GCC_SE_PA + WA_GCC_SE4_CBCR, WA_GCC_SE_PA + WA_GCC_SE4_RCG, wa->vote_before,
	    io_rd(wa->vote, WA_GCC_VOTE));
	wa_next_pause();
	if (!branches_on()) {
		wuji_audio_i2c_close();
		return EIO;
	}
	uint32_t cfg = 0, dfsr = 0;
	const int level = se4_xo_level(&cfg, &dfsr);
	WUJI_LOG("audio i2c: SE4 RCG cmd %#x cfg %#x dfs %#x: 19.2 MHz level %d\n", io_rd(wa->gcc18, WA_GCC_SE4_RCG), cfg, dfsr, level);
	/* The SE: I2C firmware, idle, FIFO not fused off, then its clock and timing. */
	WUJI_LOG("audio i2c: next: SE4 %#x\n", WA_SE_PA);
	wa_next_pause();
	const vm_offset_t se = wa->se ? wa->se : (wa->se = wa_map(WA_SE_PA, WA_SE_LEN));
	if (!se) {
		wuji_audio_i2c_close();
		return ENOMEM;
	}
	const uint32_t fw = io_rd(se, GENI_FW_REVISION), ifdis = io_rd(se, GENI_IF_DISABLE), status = io_rd(se, WA_GENI_STATUS);
	WUJI_LOG("audio i2c: SE4 fw %#x if_disable %#x status %#x dma_mode %#x gsi_ev %#x m_irq_en %#x clk_sel %#x clk %#x scl %#x "
	    "fifo %#x/%#x\n", fw, ifdis, status, io_rd(se, GENI_DMA_MODE), io_rd(se, WA_GSI_EVENT_EN), io_rd(se, GENI_M_IRQ_EN),
	    io_rd(se, WA_CLK_SEL), io_rd(se, GENI_CLK_CFG), io_rd(se, GENI_SCL_COUNTERS), io_rd(se, GENI_HW_PARAM_0),
	    io_rd(se, GENI_HW_PARAM_1));
	int err = 0;
	if (((fw >> 8) & 0xffu) != GENI_PROTO_I2C) {
		err = ENODEV;           /* no I2C firmware in the SE: loading QUP firmware is not done here */
	} else if (status & 1u) {
		err = EBUSY;            /* a command is running: someone else drives this bus */
	} else if (ifdis & 1u) {
		err = ENOTSUP;          /* FIFO fused off: GPI DMA only (not on wuji's SE4, apfs-111) */
	} else {
		err = se4_setup(se, level, dfsr);
	}
	uint32_t config = 0;
	if (!err) {
		const GeniIo gio = {wa_se_rd, wa_se_wr, (void *)se};
		if (geni_i2c_prepare(&wa->bus, &gio, 0, &config)) {
			err = EIO;
		}
	}
	if (err) {
		WUJI_LOG("audio i2c: SE4 not usable: %d (config %#x)\n", err, config);
		wuji_audio_i2c_close();
		return err;
	}
	wa->open = true;
	wa->announced = false;
	WUJI_LOG("audio i2c: SE4 FIFO mode: config %#x, FIFO %u/%u words\n", config, wa->bus.tx_fifo_words, wa->bus.rx_fifo_words);
	wuji_audio_i2c_state();
	return 0;
}

/* b5 amp critic C2: the SE4 output path as the engine sees it, and the pads as the TLMM sees them. Reads only. */
void
wuji_audio_i2c_state(void)
{
	if (!wa || !wa->open) {
		return;
	}
	const vm_offset_t se = wa->se;
	uint32_t sda = 0, scl = 0;
	const uint32_t csda = wuji_audio_gpio_read(WA_SDA, &sda), cscl = wuji_audio_gpio_read(WA_SCL, &scl);
	WUJI_LOG("audio i2c: SE4 force_default %#x output_ctrl %#x cgc %#x ios %#x clk_sel %#x clk %#x scl %#x; GPIO %u %#x io %#x, "
	    "GPIO %u %#x io %#x\n", io_rd(se, WA_FORCE_DEFAULT), io_rd(se, WA_OUTPUT_CTRL), io_rd(se, WA_CGC_CTRL), io_rd(se, WA_GENI_IOS),
	    io_rd(se, WA_CLK_SEL), io_rd(se, GENI_CLK_CFG), io_rd(se, GENI_SCL_COUNTERS), WA_SDA, csda, sda, WA_SCL, cscl, scl);
}

/* Write nw (1..8) bytes; or write nw (1..4) bytes holding the stop condition, then read nr (1..4) bytes. AudioProbe.cpp transfer(). */
int
wuji_audio_i2c(uint8_t addr, const uint8_t *w, unsigned nw, uint8_t *r, unsigned nr)
{
	if (!wa || !wa->open) {
		return ENXIO;
	}
	if (!w || !nw || nw > (nr ? 4u : 8u) || nr > 4u || (nr && !r)) {
		return EINVAL;
	}
	if (!wa->announced) {
		wa->announced = true;
		WUJI_LOG("audio i2c: next: first transfer (FIFO, address %#x)\n", addr);
		wa_next_pause();
	}
	GeniI2c *g = &wa->bus;
	g->address = addr;
	if (nr ? geni_i2c_start_read_bytes(g, w, nw, nr) : geni_i2c_start_write_bytes(g, w, nw)) {
		return EBUSY;
	}
	int res = GeniPending;
	for (unsigned stage = 0; stage < 3 && res == GeniPending; stage++) {
		for (unsigned i = 0; i < 1000 && res == GeniPending; i++) {
			res = geni_i2c_poll(g);
			if (res == GeniPending) {
				delay(20);
			}
		}
		if (res == GeniPending) {
			res = geni_i2c_timeout(g);   /* cancel, then abort, then give up: the third call always ends the transfer */
		}
	}
	if (res == GeniDone) {
		for (unsigned i = 0; i < nr; i++) {
			r[i] = (uint8_t)(g->rx >> (8 * i));
		}
		return 0;
	}
	/* b5 amp critic C1 (wuji only; GeniI2c.c stays sheng's): the core finishes on the first error bit, so CMD_FAILURE / CMD_DONE that
	 * land after it stayed latched for the next transfer (apfs-119: 0x37's 0x40000009 was 0x34's tail). CMD_DONE awaited, 1 ms at
	 * most, then every status bit cleared. */
	uint32_t late = io_rd(wa->se, GENI_M_IRQ_STATUS);
	for (unsigned t = 0; t < 50 && !((late | g->error_status) & GENI_M_CMD_DONE); t++) {
		delay(20);
		late |= io_rd(wa->se, GENI_M_IRQ_STATUS);
	}
	io_wr(wa->se, GENI_M_IRQ_CLEAR, 0xffffffffu);
	WUJI_LOG("audio i2c: %#x: failed: error %u, M_IRQ %#x, late %#x (%u done, %u failed, %u timeouts)\n", addr, g->error,
	    g->error_status, late, g->done, g->failed, g->timeouts);
	return g->error == GeniErrTimeout ? ETIMEDOUT : EIO;
}

void
wuji_audio_i2c_close(void)
{
	if (!wa) {
		return;
	}
	if (wa->open) {
		/* The engine's interrupt off again (geni_i2c_prepare enabled it; nothing routes it) and its status cleared. */
		io_wr(wa->se, GENI_SE_IRQ_EN, io_rd(wa->se, GENI_SE_IRQ_EN) & ~GENI_SE_M_IRQ_EN);
		io_wr(wa->se, GENI_M_IRQ_CLEAR, 0xffffffffu);
		wa->open = false;
	}
	if (wa->se) {
		ml_io_unmap(wa->se, WA_SE_LEN);
		wa->se = 0;
	}
	if (wa->vote) {
		(void)sm8850_gcc_update32((volatile uint32_t *)(wa->vote + WA_GCC_VOTE), WA_VOTE_BITS & ~wa->vote_before, 0);
	}
}
