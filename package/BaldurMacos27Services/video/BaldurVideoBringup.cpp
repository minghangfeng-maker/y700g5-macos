// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * BALDUR (TB323FU / SM8850P / Kaanapali) Iris VPU 4.0 Stage-1 Hardware Bring-up.
 *
 * Boot-arg `baldur-video=<level>` (default 0 = completely inert):
 *   0: disabled (zero threads, zero sysctl, zero MMIO / RPMh / SCM / SMMU activity)
 *   1: read-only survey of GCC video CBCRs and APPS SMMU video SIDs (0x1940/1943/1944/1a20)
 *   2: RPMh (mxc.lvl/mmcx.lvl/MM1) + VIDEO_CC 4-PLL/5-GDSC power-on/efuse/power-off cycle
 *   3: + wait for Data volume, load vpu40_2v.mbn via PAS 9 + 2-region MP_VIDEO_VAR + clean teardown
 *   4: + Gunyah-safe 4-SID APPS SMMU Stage-1 domain (NEVER writes SCR0) + SPI 174 (INTID 206) +
 *        HFI Gen2 UC region + VPU boot + HFI_CMD_INIT (UBWC 6.0 HBB=16) + HFI_PROP_IMAGE_VERSION +
 *        power-collapse cycle + telemetry via `sysctl kern.baldur_vpu`.
 */
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <string.h>

#include "BaldurVideoHw.h"
#include "BaldurVideoCc.h"
#include "BaldurIrisVpu.h"
#include "AppsSmmuLock.h"
#include "Sm8850Platform/Sm8850Rpmh.h"
#include "WujiAudio.h"
#include "WujiLog.h"

SYSCTL_DECL(_kern);

/* Strong definitions in BaldurArmCpu/ArmCpu.cpp (matching AppsSmmuLock strong-decl policy). */
extern "C" IOReturn armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context,
                                      uint32_t *readback, uint64_t *router);
extern "C" IOReturn armcpu_spi_mask(uint32_t intid, bool masked);

namespace {

#define BV_STR(id, text) static const char id[] __attribute__((section("__DATA_CONST,__const"))) = text
BV_STR(kBootArg, "baldur-video");
BV_STR(kArcMxc, "mxc.lvl");
BV_STR(kArcMmcx, "mmcx.lvl");
BV_STR(kBcmMm1, "MM1");
BV_STR(kFwDir, "video");
BV_STR(kFwBase, "vpu40_2v");
BV_STR(kFwName, "vpu40_2v.mbn");
BV_STR(kQueueName, "iris-hfi-queues");
BV_STR(kSysctlName, "baldur_vpu");
BV_STR(kSysctlFmt, "level=%u stage=%d err=%d efuse=%#x ctrl=%#x init=%u ver=%u pc=%u irq=%u wd=%u bank=%u cc_fail=%u:%#x fw=%s\n");
BV_STR(kNone, "none");

constexpr uint16_t kVideoSids[BALDUR_VIDEO_SID_COUNT] = {
	BALDUR_VIDEO_SID_0,
	BALDUR_VIDEO_SID_1,
	BALDUR_VIDEO_SID_2,
	BALDUR_VIDEO_SID_3,
};

/* Proven SM8850P APPS SMMU Stage-1 context bank constants (matching BaldurUsbCdc). */
constexpr uint32_t kSmmuCbarS1      = 0x1f300u;
constexpr uint32_t kSmmuTcrS1       = 0x803520u; /* T0SZ=32, IRGN0=1, ORGN0=1, SH0=3, TG0=4K, EPD1=1 */
constexpr uint32_t kSmmuTcr2Crit    = 0x38017u;
constexpr uint32_t kSmmuSctlrS1     = 0x27u;     /* M=1, AFE=1, CFRE=1 */
constexpr uint32_t kSmmuFsrFault    = 0xc00001feu;
constexpr uint64_t kSmmuLeafFlags   = 0x0060000000000f43ULL; /* UXN|PXN|nG|AF|SH=IS|AP=RW|Idx0(WB-RWA)|Page */
constexpr uint32_t kIrqGateClosing  = 1u << 31;

static_assert(BALDUR_VIDEO_IOVA_BASE >= 0x25800000u &&
              BALDUR_VIDEO_IOVA_BASE + BALDUR_HFI_UC_DECLARED_BYTES <= BALDUR_VIDEO_IOVA_LIMIT,
              "UC IOVA window must lie inside Kaanapali non-secure DMA range");

struct MmioWin {
	IOMemoryMap *map;
	volatile uint8_t *va;
	uint64_t size;
};

inline void dsbSy() { __asm__ volatile("dsb sy" ::: "memory"); }

inline uint32_t rd32(const MmioWin &w, uint32_t off) {
	const uint32_t v = *reinterpret_cast<volatile uint32_t *>(w.va + off);
	__asm__ volatile("dmb oshld" ::: "memory");
	return v;
}

inline void wr32(const MmioWin &w, uint32_t off, uint32_t val) {
	/* Explicit register store (avoids wzr trapping quirks under Gunyah EL2). */
	volatile uint32_t *dst = reinterpret_cast<volatile uint32_t *>(w.va + off);
	__asm__ volatile("str %w0, [%1]" :: "r"(val), "r"(dst) : "memory");
	dsbSy();
}

inline void wr64(const MmioWin &w, uint32_t off, uint64_t val) {
	volatile uint64_t *dst = reinterpret_cast<volatile uint64_t *>(w.va + off);
	__asm__ volatile("str %0, [%1]" :: "r"(val), "r"(dst) : "memory");
	dsbSy();
}

bool mapWin(MmioWin &w, uint64_t base, uint64_t size) {
	IODeviceMemory *mem = IODeviceMemory::withRange(base, size);
	w.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
	if (mem) {
		mem->release();
	}
	w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
	w.size = w.va ? size : 0;
	return w.va != nullptr;
}

void unmapWin(MmioWin &w) {
	if (w.map) {
		w.map->release();
	}
	w.map = nullptr;
	w.va = nullptr;
	w.size = 0;
}

void cleanToPoc(const volatile void *start, size_t len) {
	uint64_t ctr = 0;
	__asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
	const uintptr_t line = static_cast<uintptr_t>(4u) << ((ctr >> 16) & 15u);
	for (uintptr_t a = reinterpret_cast<uintptr_t>(start) & ~(line - 1u);
	     a < reinterpret_cast<uintptr_t>(start) + len; a += line) {
		__asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
	}
	dsbSy();
}

uint32_t smmuOasBits(uint32_t code) {
	static const uint8_t kBits[6] = { 32, 36, 40, 42, 44, 48 };
	return code < 6u ? kBits[code] : 0u;
}

/* ---- HFI Gen2 queue table & minimal SYS_INIT/VERSION packet helpers ---- */
constexpr uint32_t kTblSize       = 4u;
constexpr uint32_t kTblQhdr0      = 8u;
constexpr uint32_t kTblQhdrSz     = 12u;
constexpr uint32_t kTblNumQ       = 16u;
constexpr uint32_t kTblNumActQ    = 20u;
constexpr uint32_t kTblName       = 32u;
constexpr uint32_t kTblQhdrBase   = 288u;
constexpr uint32_t kQhdrBytes     = 56u;
constexpr uint32_t kQStatus       = 0u;
constexpr uint32_t kQStart        = 4u;
constexpr uint32_t kQType         = 8u;
constexpr uint32_t kQSize         = 12u;
constexpr uint32_t kQRxWm         = 24u;
constexpr uint32_t kQTxWm         = 28u;
constexpr uint32_t kQRxReq        = 32u;
constexpr uint32_t kQTxReq        = 36u;
constexpr uint32_t kQRead         = 48u;
constexpr uint32_t kQWrite        = 52u;
constexpr uint32_t kQueueWords    = BALDUR_HFI_QUEUE_BYTES / 4u;

inline uint32_t qhdrOff(unsigned q) { return kTblQhdrBase + kQhdrBytes * q; }
inline uint32_t qbaseOff(unsigned q) { return BALDUR_HFI_QTBL_BYTES + q * BALDUR_HFI_QUEUE_BYTES; }

struct HfiMem {
	volatile uint32_t *uc;
	uint32_t iova;
	uint32_t ld(uint32_t off) const { return uc[off / 4u]; }
	void st(uint32_t off, uint32_t val) { uc[off / 4u] = val; }
};

void hfiInitQueues(HfiMem &m) {
	m.st(0u, 0u);
	m.st(kTblSize, BALDUR_HFI_QTBL_BYTES);
	m.st(kTblQhdr0, kTblQhdrBase);
	m.st(kTblQhdrSz, kQhdrBytes);
	m.st(kTblNumQ, BALDUR_HFI_QUEUE_COUNT);
	m.st(kTblNumActQ, BALDUR_HFI_QUEUE_COUNT);
	m.st(24u, 0u);
	m.st(28u, 0u);
	for (uint32_t i = 0u; i < 256u; i += 4u) {
		uint32_t w = 0u;
		for (uint32_t b = 0u; b < 4u; ++b) {
			const uint32_t idx = i + b;
			const uint8_t ch = idx < sizeof(kQueueName) ? static_cast<uint8_t>(kQueueName[idx]) : 0u;
			w |= static_cast<uint32_t>(ch) << (8u * b);
		}
		m.st(kTblName + i, w);
	}
	for (unsigned q = 0u; q < BALDUR_HFI_QUEUE_COUNT; ++q) {
		const uint32_t h = qhdrOff(q);
		m.st(h + kQStatus, 1u);
		m.st(h + kQStart, m.iova + qbaseOff(q));
		m.st(h + kQType, q | (BALDUR_HFI_DFLT_QHDR << 16));
		m.st(h + kQSize, kQueueWords);
		m.st(h + 16u, 0u);
		m.st(h + 20u, 0u);
		m.st(h + kQRxWm, 1u);
		m.st(h + kQTxWm, 1u);
		m.st(h + kQRxReq, q == 2u ? 0u : 1u);
		m.st(h + kQTxReq, 0u);
		m.st(h + 40u, 0u);
		m.st(h + 44u, 0u);
		m.st(h + kQRead, 0u);
		m.st(h + kQWrite, 0u);
	}
	m.st(BALDUR_HFI_SFR_OFFSET, BALDUR_HFI_SFR_BYTES);
	dsbSy();
}

int hfiQueueWrite(HfiMem &m, unsigned q, const uint32_t *pkt, uint32_t bytes) {
	const uint32_t h = qhdrOff(q);
	const uint32_t ww = m.ld(h + kQWrite);
	const uint32_t rw = m.ld(h + kQRead);
	if ((bytes & 3u) || !bytes || bytes > BALDUR_HFI_CORE_PKT_BYTES ||
	    ww >= kQueueWords || rw >= kQueueWords) {
		return -2;
	}
	const uint32_t w = ww * 4u;
	const uint32_t r = rw * 4u;
	const uint32_t room = (w < r) ? (r - w) : (BALDUR_HFI_QUEUE_BYTES - (w - r));
	if (room <= bytes) {
		return -1;
	}
	m.st(h + kQTxReq, 0u);
	uint32_t at = w;
	for (uint32_t i = 0u; i < bytes / 4u; ++i) {
		m.st(qbaseOff(q) + at, pkt[i]);
		at = (at + 4u) % BALDUR_HFI_QUEUE_BYTES;
	}
	dsbSy();
	m.st(h + kQWrite, at / 4u);
	dsbSy();
	return 0;
}

/* Returns: 0 = packet read, 1 = queue empty, <0 = protocol/index error. */
int hfiQueueRead(HfiMem &m, unsigned q, uint32_t *out, uint32_t cap, uint32_t *outBytes) {
	const uint32_t h = qhdrOff(q);
	const uint32_t rw = m.ld(h + kQRead);
	uint32_t ww = m.ld(h + kQWrite);
	const uint32_t rxReq = (q == 1u) ? 1u : 0u;
	*outBytes = 0u;
	if (ww >= kQueueWords || rw >= kQueueWords) {
		return -3;
	}
	const uint32_t r = rw * 4u;
	uint32_t w = ww * 4u;
	if (r == w) {
		m.st(h + kQRxReq, rxReq);
		dsbSy();
		if (!rxReq) {
			return 1;
		}
		ww = m.ld(h + kQWrite);
		if (ww >= kQueueWords) {
			return -3;
		}
		w = ww * 4u;
		if (r == w) {
			return 1;
		}
	}
	dsbSy();
	const uint32_t size = m.ld(qbaseOff(q) + r);
	if (!size) {
		return -1;
	}
	const uint32_t avail = (w >= r) ? (w - r) : (BALDUR_HFI_QUEUE_BYTES - r + w);
	int rc = 0;
	uint32_t next = w;
	if (size <= BALDUR_HFI_CORE_PKT_BYTES && size <= cap && size <= avail && !(size & 3u)) {
		uint32_t at = r;
		for (uint32_t i = 0u; i < size / 4u; ++i) {
			out[i] = m.ld(qbaseOff(q) + at);
			at = (at + 4u) % BALDUR_HFI_QUEUE_BYTES;
		}
		next = at;
		*outBytes = size;
	} else {
		rc = -2;
	}
	m.st(h + kQRxReq, rxReq);
	dsbSy();
	m.st(h + kQRead, next / 4u);
	dsbSy();
	return rc;
}

struct HfiIds {
	uint32_t hdr;
	uint32_t pkt;
};

void hfiBegin(uint32_t *buf, uint32_t sid, HfiIds &ids) {
	memset(buf, 0, BALDUR_HFI_HEADER_BYTES);
	buf[0] = BALDUR_HFI_HEADER_BYTES;
	buf[1] = sid;
	buf[2] = ids.hdr++;
}

void hfiAdd(uint32_t *buf, uint32_t type, uint32_t flags, uint32_t pinfo,
            const uint32_t *payload, uint32_t words, HfiIds &ids) {
	uint32_t *p = buf + buf[0] / 4u;
	const uint32_t size = BALDUR_HFI_PACKET_BYTES + 4u * words;
	p[0] = size;
	p[1] = type;
	p[2] = flags;
	p[3] = pinfo;
	p[4] = BALDUR_HFI_PORT_NONE;
	p[5] = ids.pkt++;
	p[6] = 0u;
	p[7] = 0u;
	for (uint32_t i = 0u; i < words; ++i) {
		p[8u + i] = payload[i];
	}
	buf[0] += size;
	buf[7] += 1u;
}

uint32_t hfiBuildSysInit(uint32_t *buf, HfiIds &ids) {
	hfiBegin(buf, 0u, ids);
	const uint32_t arch = BALDUR_HFI_ARCH_LX;
	hfiAdd(buf, BALDUR_HFI_CMD_INIT,
	       BALDUR_HFI_HOST_RESPONSE | BALDUR_HFI_HOST_INTR | BALDUR_HFI_HOST_NON_DISCARD,
	       BALDUR_HFI_PAYLOAD_U32, &arch, 1u, ids);
	static const struct { uint32_t type, val; } kProps[7] = {
		{ BALDUR_HFI_PROP_UBWC_MAX_CH,  BALDUR_UBWC_MAX_CHANNELS },
		{ BALDUR_HFI_PROP_UBWC_MAL,     BALDUR_UBWC_MAL_LENGTH },
		{ BALDUR_HFI_PROP_UBWC_HBB,     BALDUR_UBWC_HBB },
		{ BALDUR_HFI_PROP_UBWC_SWZL1,   BALDUR_UBWC_SWZL1 },
		{ BALDUR_HFI_PROP_UBWC_SWZL2,   BALDUR_UBWC_SWZL2 },
		{ BALDUR_HFI_PROP_UBWC_SWZL3,   BALDUR_UBWC_SWZL3 },
		{ BALDUR_HFI_PROP_UBWC_SPREAD,  BALDUR_UBWC_BANK_SPREAD },
	};
	for (unsigned i = 0u; i < 7u; ++i) {
		hfiAdd(buf, kProps[i].type, 0u, BALDUR_HFI_PAYLOAD_U32, &kProps[i].val, 1u, ids);
	}
	return buf[0];
}

uint32_t hfiBuildImageVersion(uint32_t *buf, HfiIds &ids) {
	hfiBegin(buf, 0u, ids);
	hfiAdd(buf, BALDUR_HFI_PROP_IMAGE_VERSION,
	       BALDUR_HFI_HOST_RESPONSE | BALDUR_HFI_HOST_INTR | BALDUR_HFI_HOST_GET_PROP,
	       BALDUR_HFI_PAYLOAD_NONE, nullptr, 0u, ids);
	return buf[0];
}

uint32_t hfiBuildIntraFramePc(uint32_t *buf, HfiIds &ids) {
	hfiBegin(buf, 0u, ids);
	const uint32_t on = 1u;
	hfiAdd(buf, BALDUR_HFI_PROP_INTRA_FRAME_PC, 0u, BALDUR_HFI_PAYLOAD_U32, &on, 1u, ids);
	return buf[0];
}

uint32_t hfiBuildPcPrep(uint32_t *buf, HfiIds &ids) {
	hfiBegin(buf, 0u, ids);
	hfiAdd(buf, BALDUR_HFI_CMD_POWER_COLLAPSE, 0u, BALDUR_HFI_PAYLOAD_NONE, nullptr, 0u, ids);
	return buf[0];
}

/* Snapshot copied under diagLock for lock-safe sysctl and M45-DIAG reads. */
struct VideoDiagSnap {
	uint32_t reqLevel;
	int32_t stage;
	int32_t err;
	uint32_t efuse;
	uint32_t ctrlStatus;
	uint32_t initOk;
	uint32_t verOk;
	uint32_t pcOk;
	uint32_t irqCount;
	uint32_t wdFault;
	uint32_t smmuBank;
	uint32_t ccFailStep;
	uint32_t ccFailVal;
	char fwVersion[BALDUR_HFI_VERSION_CHARS];
};

/* Heap-allocated driver state (zero-initialized explicitly via IOMallocZeroData). */
struct VideoState {
	IOLock *diagLock;
	MmioWin gcc, videocc, vpu, smmu;
	struct baldur_video_cc_io ccIo;
	struct baldur_video_cc_state cc;
	struct baldur_iris_vpu_io vpuIo;

	IOBufferMemoryDescriptor *ptDesc;
	IOBufferMemoryDescriptor *ucDesc;
	uint64_t ptPa;
	HfiMem hfi;
	HfiIds ids;

	uint32_t smmuBank;
	uint32_t smmuAsid;
	uint32_t smmuSlots[BALDUR_VIDEO_SID_COUNT];
	uint32_t smmuWrittenSmr[BALDUR_VIDEO_SID_COUNT];
	uint32_t smmuWrittenS2cr[BALDUR_VIDEO_SID_COUNT];
	uint32_t smmuWrittenCount;
	uint32_t smmuPages;
	uint32_t smmuShift;
	uint32_t smmuExids;
	bool smmuActive;

	bool votedMxc;
	bool votedMmcx;
	bool votedMm1;
	bool pasLoaded;
	bool irqAttached;

	/* Atomic IRQ gate: bit 31 = closing, bits 30:0 = in-flight ISR count. */
	uint32_t irqGate;
	uint32_t irqCount;
	uint32_t irqPending;
	uint32_t wdFault;
	uint32_t lastIntr;

	uint32_t reqLevel;
	int32_t stage;
	int32_t err;
	uint32_t efuse;
	uint32_t ctrlStatus;
	uint32_t initOk;
	uint32_t verOk;
	uint32_t pcOk;
	uint64_t lastScmX0;
	uint64_t lastScmX1;
	char fwVersion[BALDUR_HFI_VERSION_CHARS];
	char sfr[128];
	VideoDiagSnap snap;
};

VideoState *gVid = nullptr;
uint32_t gProbeStarted = 0u;
struct sysctl_oid gVpuOid = {};
bool gVpuSysctlReg = false;

void publishSnap(VideoState *s) {
	if (!s || !s->diagLock) {
		return;
	}
	IOLockLock(s->diagLock);
	s->snap.reqLevel = s->reqLevel;
	s->snap.stage = s->stage;
	s->snap.err = s->err;
	s->snap.efuse = s->efuse;
	s->snap.ctrlStatus = s->ctrlStatus;
	s->snap.initOk = s->initOk;
	s->snap.verOk = s->verOk;
	s->snap.pcOk = s->pcOk;
	s->snap.irqCount = __atomic_load_n(&s->irqCount, __ATOMIC_RELAXED);
	s->snap.wdFault = __atomic_load_n(&s->wdFault, __ATOMIC_RELAXED);
	s->snap.smmuBank = s->smmuBank;
	s->snap.ccFailStep = s->cc.failed_step;
	s->snap.ccFailVal = s->cc.failed_value;
	memcpy(s->snap.fwVersion, s->fwVersion, sizeof(s->snap.fwVersion));
	IOLockUnlock(s->diagLock);
}

/* CC & VPU I/O callbacks */
uint32_t ccReadCb(void *ctx, enum baldur_video_cc_window w, uint32_t off) {
	auto *s = static_cast<VideoState *>(ctx);
	return rd32(w == BaldurVideoWinGcc ? s->gcc : s->videocc, off);
}
void ccWriteCb(void *ctx, enum baldur_video_cc_window w, uint32_t off, uint32_t val) {
	auto *s = static_cast<VideoState *>(ctx);
	wr32(w == BaldurVideoWinGcc ? s->gcc : s->videocc, off, val);
}
uint32_t vpuReadCb(void *ctx, uint32_t off) {
	return rd32(static_cast<VideoState *>(ctx)->vpu, off);
}
void vpuWriteCb(void *ctx, uint32_t off, uint32_t val) {
	wr32(static_cast<VideoState *>(ctx)->vpu, off, val);
}
void delayUsCb(void *, unsigned us) { IODelay(us); }

void vpuIrqHandler(void *arg) {
	auto *s = static_cast<VideoState *>(arg);
	if (!s) {
		return;
	}
	/* Enter IRQ gate atomically; if closing, mask SPI and touch zero VPU MMIO. */
	uint32_t gate = __atomic_load_n(&s->irqGate, __ATOMIC_ACQUIRE);
	for (;;) {
		if (gate & kIrqGateClosing) {
			(void)armcpu_spi_mask(BALDUR_VIDEO_INTID, true);
			return;
		}
		if (__atomic_compare_exchange_n(&s->irqGate, &gate, gate + 1u, false,
		                                __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
			break;
		}
	}

	(void)armcpu_spi_mask(BALDUR_VIDEO_INTID, true);
	if (s->vpu.va) {
		const uint32_t st = baldur_iris_vpu_clear(&s->vpuIo);
		__atomic_store_n(&s->lastIntr, st, __ATOMIC_RELEASE);
		if (baldur_iris_vpu_watchdog(st)) {
			__atomic_store_n(&s->wdFault, 1u, __ATOMIC_RELEASE);
		}
	}
	__atomic_fetch_add(&s->irqCount, 1u, __ATOMIC_RELAXED);
	__atomic_store_n(&s->irqPending, 1u, __ATOMIC_RELEASE);
	__atomic_fetch_sub(&s->irqGate, 1u, __ATOMIC_RELEASE);
}

bool closeIrqGateAndDrain(VideoState *s) {
	__atomic_fetch_or(&s->irqGate, kIrqGateClosing, __ATOMIC_ACQ_REL);
	if (s->cc.controller_on && s->vpu.va) {
		baldur_iris_vpu_irq_enable(&s->vpuIo, false);
	}
	if (s->irqAttached) {
		(void)armcpu_spi_mask(BALDUR_VIDEO_INTID, true);
	}
	for (unsigned i = 0u; i < 10000u; ++i) {
		if ((__atomic_load_n(&s->irqGate, __ATOMIC_ACQUIRE) & ~kIrqGateClosing) == 0u) {
			return true;
		}
		IODelay(10u);
	}
	return false;
}

int videoScm(VideoState *s, uint32_t svc, uint32_t cmd, unsigned nargs,
             uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3) {
	const uint64_t x[4] = { a0, a1, a2, a3 };
	uint64_t out[2] = { 0, 0 };
	const int rc = wuji_audio_scm(svc, cmd, nargs & 0xfu, x, out);
	s->lastScmX0 = out[0];
	s->lastScmX1 = out[1];
	return rc;
}

int videoRpmhVote(VideoState *s) {
	int rc = wuji_rpmh_vote(RpmhVideo, kArcMxc, BALDUR_VIDEO_MXC_LEVEL);
	if (rc) {
		WUJI_LOG("BALDUR VPU: rpmh mxc.lvl vote failed rc=%d\n", rc);
		return rc;
	}
	s->votedMxc = true;

	rc = wuji_rpmh_vote(RpmhVideo, kArcMmcx, BALDUR_VIDEO_MMCX_LEVEL);
	if (rc) {
		(void)wuji_rpmh_vote(RpmhVideo, kArcMxc, 0u);
		s->votedMxc = false;
		WUJI_LOG("BALDUR VPU: rpmh mmcx.lvl vote failed rc=%d\n", rc);
		return rc;
	}
	s->votedMmcx = true;

	rc = wuji_rpmh_vote(RpmhVideo, kBcmMm1, 1u);
	if (rc) {
		(void)wuji_rpmh_vote(RpmhVideo, kArcMmcx, 0u);
		s->votedMmcx = false;
		(void)wuji_rpmh_vote(RpmhVideo, kArcMxc, 0u);
		s->votedMxc = false;
		WUJI_LOG("BALDUR VPU: rpmh MM1 vote failed rc=%d\n", rc);
		return rc;
	}
	s->votedMm1 = true;
	return 0;
}

bool videoRpmhUnvote(VideoState *s) {
	bool ok = true;
	if (s->votedMm1) {
		if (wuji_rpmh_vote(RpmhVideo, kBcmMm1, 0u) == 0) s->votedMm1 = false;
		else ok = false;
	}
	if (s->votedMmcx) {
		if (wuji_rpmh_vote(RpmhVideo, kArcMmcx, 0u) == 0) s->votedMmcx = false;
		else ok = false;
	}
	if (s->votedMxc) {
		if (wuji_rpmh_vote(RpmhVideo, kArcMxc, 0u) == 0) s->votedMxc = false;
		else ok = false;
	}
	return ok;
}

bool smmuTlbSync(const MmioWin &smmu, uint32_t cb, uint32_t asid) {
	wr32(smmu, cb + 0x610u, asid); /* TLBIASID */
	wr32(smmu, cb + 0x7f0u, 0xffffffffu); /* TLBSYNC */
	for (unsigned i = 0u; i < 5000u; ++i) {
		if ((rd32(smmu, cb + 0x7f4u) & 1u) == 0u) {
			return true;
		}
		IODelay(1u);
	}
	return false;
}

/* Read-only L1 survey of GCC video branches and APPS SMMU video SIDs (zero writes, zero CB reads). */
void surveyL1(VideoState *s) {
	const uint32_t gccAhb = rd32(s->gcc, BALDUR_GCC_VIDEO_AHB_OFF);
	const uint32_t gccAxi0 = rd32(s->gcc, BALDUR_GCC_VIDEO_AXI0_OFF);
	const uint32_t gccAxi1 = rd32(s->gcc, BALDUR_GCC_VIDEO_AXI1_OFF);
	const uint32_t gccXo = rd32(s->gcc, BALDUR_GCC_VIDEO_XO_OFF);
	const uint32_t cr0 = rd32(s->smmu, 0x00u);
	const uint32_t id0 = rd32(s->smmu, 0x20u);
	const uint32_t id1 = rd32(s->smmu, 0x24u);
	const uint32_t id2 = rd32(s->smmu, 0x28u);
	const uint32_t nsmr = id0 & 0xffu;
	const uint32_t exids = (cr0 >> 3) & 1u;
	uint32_t hits[BALDUR_VIDEO_SID_COUNT] = { 0, 0, 0, 0 };
	if (id0 != 0xffffffffu && nsmr <= 128u) {
		for (uint32_t i = 0u; i < nsmr; ++i) {
			const uint32_t smr = rd32(s->smmu, 0x800u + 4u * i);
			const uint32_t s2cr = rd32(s->smmu, 0xc00u + 4u * i);
			const uint32_t valid = exids ? ((s2cr >> 10) & 1u) : ((smr >> 31) & 1u);
			if (!valid) continue;
			const uint32_t mask = (smr >> 16) & (exids ? 0xffffu : 0x7fffu);
			const uint32_t sid = smr & (exids ? 0xffffu : 0x7fffu);
			for (unsigned k = 0u; k < BALDUR_VIDEO_SID_COUNT; ++k) {
				if (((sid ^ kVideoSids[k]) & ~mask) == 0u) {
					hits[k]++;
				}
			}
		}
	}
	WUJI_LOG("BALDUR VPU L1: gcc(ahb=%#x axi0=%#x axi1=%#x xo=%#x) smmu(cr0=%#x id0=%#x id1=%#x id2=%#x) sid_hits=[%u,%u,%u,%u]\n",
	         gccAhb, gccAxi0, gccAxi1, gccXo, cr0, id0, id1, id2, hits[0], hits[1], hits[2], hits[3]);
}

/* Unroute only the SMRs we actually wrote, in EXIDS-safe order, checking ownership first. */
bool unrouteWrittenSmrsLocked(VideoState *s) {
	bool ok = true;
	for (unsigned k = s->smmuWrittenCount; k-- > 0u;) {
		const uint32_t sl = s->smmuSlots[k];
		if (sl < 1u || sl >= 128u) {
			ok = false;
			continue;
		}
		const uint32_t curSmr = rd32(s->smmu, 0x800u + 4u * sl);
		const uint32_t curS2cr = rd32(s->smmu, 0xc00u + 4u * sl);
		if (curSmr != s->smmuWrittenSmr[k] || curS2cr != s->smmuWrittenS2cr[k]) {
			WUJI_LOG("BALDUR VPU: SMR slot %u changed unexpectedly (smr=%#x s2cr=%#x)\n", sl, curSmr, curS2cr);
			ok = false;
			continue;
		}
		if (s->smmuExids) {
			/* EXIDS: clear S2CR valid bit (bit 10) FIRST, then SMR. */
			wr32(s->smmu, 0xc00u + 4u * sl, 0u);
			dsbSy();
			wr32(s->smmu, 0x800u + 4u * sl, 0u);
		} else {
			/* Non-EXIDS: clear SMR valid bit (bit 31) FIRST, then S2CR. */
			wr32(s->smmu, 0x800u + 4u * sl, 0u);
			dsbSy();
			wr32(s->smmu, 0xc00u + 4u * sl, 0u);
		}
		if (rd32(s->smmu, 0x800u + 4u * sl) != 0u || rd32(s->smmu, 0xc00u + 4u * sl) != 0u) {
			ok = false;
		}
	}
	s->smmuWrittenCount = 0u;
	return ok;
}

/* Gunyah-safe SM8850P APPS SMMU Stage-1 setup for the 4 non-secure video SIDs.
 * NEVER writes SCR0; rejects ANY pre-existing match (EBUSY); never touches slot 0 or banks-1. */
int setupVideoSmmu(VideoState *s) {
	AppsSmmuLock lock;
	if (!lock.ready()) {
		return ENOMEM;
	}

	const uint32_t cr0 = rd32(s->smmu, 0x00u);
	const uint32_t id0 = rd32(s->smmu, 0x20u);
	const uint32_t id1 = rd32(s->smmu, 0x24u);
	const uint32_t id2 = rd32(s->smmu, 0x28u);
	if (cr0 == 0xffffffffu || id0 == 0xffffffffu || id1 == 0xffffffffu || id2 == 0xffffffffu) {
		return EIO;
	}

	const uint32_t nsmr = id0 & 0xffu;
	const uint32_t banks = id1 & 0xffu;
	const uint32_t s2 = (id1 >> 16) & 0xffu;
	const uint32_t exids = (cr0 >> 3) & 1u;
	const uint32_t shift = (id1 & 0x80000000u) ? 16u : 12u;
	const uint32_t pages = 2u << ((id1 >> 28) & 7u);
	const uint32_t gr1 = 1u << shift;

	if ((cr0 & 1u) != 0u || (id0 & 0x48000000u) != 0x48000000u || (id2 & 0x1000u) == 0u ||
	    (exids && !(id0 & (1u << 8))) || nsmr < 8u || nsmr > 128u ||
	    banks < 4u || banks > 128u || s2 >= banks ||
	    ((static_cast<uint64_t>(pages) + banks) << shift) > s->smmu.size) {
		WUJI_LOG("BALDUR VPU: smmu geometry invalid cr0=%#x id0=%#x id1=%#x id2=%#x\n", cr0, id0, id1, id2);
		return ENOTSUP;
	}

	const uint32_t iasCode = id2 & 0xfu;
	const uint32_t oasCode = (id2 >> 4) & 0xfu;
	const uint32_t psCode = iasCode < oasCode ? iasCode : oasCode;
	const uint32_t paBits = smmuOasBits(psCode);
	if (!paBits) {
		return ENOTSUP;
	}
	const uint64_t paLimit = 1ULL << paBits;

	/* Record UFS slot 0 sentinel before touching anything. */
	const uint32_t ufsSmr0 = rd32(s->smmu, 0x800u);
	const uint32_t ufsS2cr0 = rd32(s->smmu, 0xc00u);
	if (ufsSmr0 == 0xffffffffu || ufsS2cr0 == 0xffffffffu) {
		return EIO;
	}

	bool usedBank[128] = {};
	bool slotTaken[128] = {};
	slotTaken[0] = true; /* Slot 0 is strictly reserved (UFS). */

	for (uint32_t i = 0u; i < nsmr; ++i) {
		const uint32_t smr = rd32(s->smmu, 0x800u + 4u * i);
		const uint32_t s2cr = rd32(s->smmu, 0xc00u + 4u * i);
		if (smr == 0xffffffffu || s2cr == 0xffffffffu) {
			return EIO;
		}
		const uint32_t valid = exids ? ((s2cr >> 10) & 1u) : ((smr >> 31) & 1u);
		if (!valid) {
			continue;
		}
		slotTaken[i] = true;
		if (((s2cr >> 16) & 3u) == 0u && (s2cr & 0xffu) < banks) {
			usedBank[s2cr & 0xffu] = true;
		}
		const uint32_t mask = (smr >> 16) & (exids ? 0xffffu : 0x7fffu);
		const uint32_t sid = smr & (exids ? 0xffffu : 0x7fffu);
		/* Refuse to hijack ANY pre-existing video SID mapping (including slot 0 or exact matches). */
		for (unsigned k = 0u; k < BALDUR_VIDEO_SID_COUNT; ++k) {
			if (((sid ^ kVideoSids[k]) & ~mask) == 0u) {
				WUJI_LOG("BALDUR VPU: video SID %#x already mapped at slot %u (smr=%#x s2cr=%#x)\n",
				         kVideoSids[k], i, smr, s2cr);
				return EBUSY;
			}
		}
	}

	uint32_t slots[BALDUR_VIDEO_SID_COUNT];
	for (unsigned k = 0u; k < BALDUR_VIDEO_SID_COUNT; ++k) {
		slots[k] = 0xffffffffu;
		for (uint32_t i = nsmr; i-- > 1u;) {
			if (!slotTaken[i]) {
				slots[k] = i;
				slotTaken[i] = true;
				break;
			}
		}
		if (slots[k] == 0xffffffffu) {
			return ENOSPC;
		}
	}

	for (uint32_t i = 0u; i < banks; ++i) {
		if (!usedBank[i]) {
			continue;
		}
		const uint32_t cbar = rd32(s->smmu, gr1 + 4u * i);
		if (((cbar >> 16) & 3u) == 3u && ((cbar >> 8) & 0xffu) < banks) {
			usedBank[(cbar >> 8) & 0xffu] = true;
		}
	}

	/* Pick one unused disabled stage-1 context bank top-down (banks-2 .. max(1, s2)). */
	uint32_t bank = 0xffffffffu;
	if (banks > s2 + 1u) {
		for (uint32_t i = banks - 1u; i-- > s2;) {
			if (i == 0u || usedBank[i]) {
				continue;
			}
			const uint32_t cb = (pages + i) << shift;
			if ((rd32(s->smmu, cb) & 1u) != 0u) {
				continue;
			}
			if ((rd32(s->smmu, cb + 0x58u) & kSmmuFsrFault) == 0u) {
				bank = i;
				break;
			}
		}
	}
	if (bank == 0xffffffffu) {
		return ENOSPC;
	}

	/* Allocate 4 contiguous 4 KiB page-table pages: [0]=L1, [1]=L2, [2]=L3[0], [3]=L3[1]. */
	s->ptDesc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
		kernel_task,
		static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
		4u * 4096u, (paLimit - 1ULL) & ~static_cast<uint64_t>(PAGE_MASK));
	if (!s->ptDesc || s->ptDesc->prepare() != kIOReturnSuccess) {
		if (s->ptDesc) { s->ptDesc->release(); s->ptDesc = nullptr; }
		return ENOMEM;
	}
	IOByteCount ptLen = 0;
	s->ptPa = s->ptDesc->getPhysicalSegment(0, &ptLen, kIOMemoryMapperNone);
	uint64_t *ptVa = static_cast<uint64_t *>(s->ptDesc->getBytesNoCopy());
	if (!s->ptPa || (s->ptPa & 4095u) || ptLen < 4u * 4096u || !ptVa || s->ptPa + 4u * 4096u > paLimit) {
		s->ptDesc->complete();
		s->ptDesc->release();
		s->ptDesc = nullptr;
		return EFAULT;
	}
	memset(ptVa, 0, 4u * 4096u);

	/* Allocate UC region (0x302000 B = 770 pages; scattered PAs mapped contiguously at 0x80000000). */
	s->ucDesc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
		kernel_task, static_cast<IOOptionBits>(kIODirectionInOut),
		BALDUR_HFI_UC_BACKED_BYTES, (paLimit - 1ULL) & ~static_cast<uint64_t>(PAGE_MASK));
	if (!s->ucDesc || s->ucDesc->prepare() != kIOReturnSuccess) {
		if (s->ucDesc) { s->ucDesc->release(); s->ucDesc = nullptr; }
		s->ptDesc->complete(); s->ptDesc->release(); s->ptDesc = nullptr;
		return ENOMEM;
	}
	void *ucVa = s->ucDesc->getBytesNoCopy();
	if (!ucVa) {
		s->ucDesc->complete(); s->ucDesc->release(); s->ucDesc = nullptr;
		s->ptDesc->complete(); s->ptDesc->release(); s->ptDesc = nullptr;
		return EFAULT;
	}
	memset(ucVa, 0, BALDUR_HFI_UC_BACKED_BYTES);

	constexpr uint32_t kL1Idx = (BALDUR_VIDEO_IOVA_BASE >> 30) & 511u;
	constexpr uint32_t kL2Idx0 = (BALDUR_VIDEO_IOVA_BASE >> 21) & 511u;
	ptVa[kL1Idx] = (s->ptPa + 4096ULL) | 3ULL;
	ptVa[512u + kL2Idx0] = (s->ptPa + 2ULL * 4096ULL) | 3ULL;
	ptVa[512u + kL2Idx0 + 1u] = (s->ptPa + 3ULL * 4096ULL) | 3ULL;

	constexpr uint32_t kUcPages = BALDUR_HFI_UC_BACKED_BYTES / 4096u;
	for (uint32_t p = 0u; p < kUcPages; ++p) {
		IOByteCount segLen = 0;
		const addr64_t pa = s->ucDesc->getPhysicalSegment(static_cast<IOByteCount>(p) * 4096u, &segLen, kIOMemoryMapperNone);
		if (!pa || (pa & 4095u) || segLen < 4096u || pa + 4096u > paLimit) {
			s->ucDesc->complete(); s->ucDesc->release(); s->ucDesc = nullptr;
			s->ptDesc->complete(); s->ptDesc->release(); s->ptDesc = nullptr;
			return EFAULT;
		}
		ptVa[1024u + p] = pa | kSmmuLeafFlags;
	}
	cleanToPoc(ptVa, 4u * 4096u);
	cleanToPoc(ucVa, BALDUR_HFI_UC_BACKED_BYTES);

	/* Program the selected inactive Stage-1 bank (distinct high ASID 0xfc00 + bank). */
	const uint32_t asid = 0xfc00u + (bank & 0xffu);
	const uint32_t cb = (pages + bank) << shift;
	wr32(s->smmu, gr1 + 0x800u + 4u * bank, 1u);
	wr32(s->smmu, gr1 + 4u * bank, kSmmuCbarS1);
	const uint32_t tcr2Old = rd32(s->smmu, cb + 0x10u);
	wr32(s->smmu, cb + 0x10u, (tcr2Old & ~kSmmuTcr2Crit) | 0x38010u | (psCode & 7u));
	wr32(s->smmu, cb + 0x30u, kSmmuTcrS1);
	wr64(s->smmu, cb + 0x20u, s->ptPa | (static_cast<uint64_t>(asid) << 48));
	wr64(s->smmu, cb + 0x28u, static_cast<uint64_t>(asid) << 48);
	wr32(s->smmu, cb + 0x38u, 0xffu); /* MAIR0 idx 0 = Normal WB-RWA */
	wr32(s->smmu, cb + 0x3cu, 0u);
	wr32(s->smmu, cb + 0x34u, 0u);
	if (!smmuTlbSync(s->smmu, cb, asid)) {
		s->ucDesc->complete(); s->ucDesc->release(); s->ucDesc = nullptr;
		s->ptDesc->complete(); s->ptDesc->release(); s->ptDesc = nullptr;
		return ETIMEDOUT;
	}
	wr32(s->smmu, cb, kSmmuSctlrS1);
	if ((rd32(s->smmu, cb) & 1u) == 0u) {
		wr32(s->smmu, cb, 0u);
		s->ucDesc->complete(); s->ucDesc->release(); s->ucDesc = nullptr;
		s->ptDesc->complete(); s->ptDesc->release(); s->ptDesc = nullptr;
		return EIO;
	}

	s->smmuBank = bank;
	s->smmuAsid = asid;
	s->smmuPages = pages;
	s->smmuShift = shift;
	s->smmuExids = exids;
	s->smmuWrittenCount = 0u;

	bool routeOk = true;
	for (unsigned k = 0u; k < BALDUR_VIDEO_SID_COUNT; ++k) {
		const uint32_t smrVal = exids ? kVideoSids[k] : (0x80000000u | kVideoSids[k]);
		const uint32_t s2crVal = exids ? (bank | (1u << 10)) : bank;
		if (exids) {
			wr32(s->smmu, 0x800u + 4u * slots[k], smrVal);
			wr32(s->smmu, 0xc00u + 4u * slots[k], s2crVal);
		} else {
			wr32(s->smmu, 0xc00u + 4u * slots[k], s2crVal);
			wr32(s->smmu, 0x800u + 4u * slots[k], smrVal);
		}
		s->smmuSlots[k] = slots[k];
		s->smmuWrittenSmr[k] = smrVal;
		s->smmuWrittenS2cr[k] = s2crVal;
		s->smmuWrittenCount = k + 1u;
		if (rd32(s->smmu, 0x800u + 4u * slots[k]) != smrVal ||
		    rd32(s->smmu, 0xc00u + 4u * slots[k]) != s2crVal) {
			routeOk = false;
			break;
		}
	}
	dsbSy();

	if (!routeOk || rd32(s->smmu, 0x800u) != ufsSmr0 || rd32(s->smmu, 0xc00u) != ufsS2cr0) {
		WUJI_LOG("BALDUR VPU: SMMU route/sentinel verification failed; rolling back\n");
		const bool unrouted = unrouteWrittenSmrsLocked(s);
		wr32(s->smmu, cb, 0u);
		const bool synced = (rd32(s->smmu, cb) & 1u) == 0u && smmuTlbSync(s->smmu, cb, asid);
		if (unrouted && synced) {
			s->ucDesc->complete(); s->ucDesc->release(); s->ucDesc = nullptr;
			s->ptDesc->complete(); s->ptDesc->release(); s->ptDesc = nullptr;
		}
		return EIO;
	}

	s->smmuActive = true;
	s->hfi.uc = static_cast<volatile uint32_t *>(ucVa);
	s->hfi.iova = BALDUR_VIDEO_IOVA_BASE;

	WUJI_LOG("BALDUR VPU: SMMU S1 bank=%u asid=%#x slots=[%u,%u,%u,%u] uc_iova=%#x (%u pages)\n",
	         bank, asid, slots[0], slots[1], slots[2], slots[3], BALDUR_VIDEO_IOVA_BASE, kUcPages);
	return 0;
}

/* Returns true only if DMA isolation (SMR unroute + CB disabled + TLBSYNC) is 100% confirmed.
 * If isolation cannot be proven, DMA descriptors are intentionally retained to prevent UAF. */
bool teardownVideoSmmu(VideoState *s, bool hwStopped) {
	if (!s->smmuActive) {
		return true;
	}
	bool isolated = false;
	if (hwStopped && s->smmu.va) {
		AppsSmmuLock lock;
		if (lock.ready()) {
			const bool unrouted = unrouteWrittenSmrsLocked(s);
			const uint32_t cb = (s->smmuPages + s->smmuBank) << s->smmuShift;
			wr32(s->smmu, cb, 0u);
			const bool cbOff = (rd32(s->smmu, cb) & 1u) == 0u;
			const bool synced = smmuTlbSync(s->smmu, cb, s->smmuAsid);
			isolated = unrouted && cbOff && synced;
		}
	}
	if (!isolated) {
		WUJI_LOG("BALDUR VPU: SMMU isolation not proven (hwStopped=%u); retaining DMA pages safely\n",
		         hwStopped ? 1u : 0u);
		return false;
	}
	s->smmuActive = false;
	if (s->ucDesc) {
		s->ucDesc->complete();
		s->ucDesc->release();
		s->ucDesc = nullptr;
	}
	if (s->ptDesc) {
		s->ptDesc->complete();
		s->ptDesc->release();
		s->ptDesc = nullptr;
	}
	s->hfi.uc = nullptr;
	return true;
}

void drainDebugQueue(VideoState *s, uint32_t *scratch, uint32_t cap) {
	uint32_t bytes = 0u;
	for (unsigned n = 0u; n < 32u; ++n) {
		if (hfiQueueRead(s->hfi, 2u, scratch, cap, &bytes) != 0) {
			break;
		}
		if (bytes >= 17u) {
			const uint8_t *raw = reinterpret_cast<const uint8_t *>(scratch);
			char line[128];
			uint32_t out = 0u;
			for (uint32_t i = 17u; i < bytes && out + 1u < sizeof(line); ++i) {
				const uint8_t c = raw[i];
				if (!c) break;
				if (c == '\r' || c == '\n') continue;
				line[out++] = (c >= 0x20 && c < 0x7f) ? static_cast<char>(c) : '?';
			}
			line[out] = '\0';
			if (out > 0u) {
				WUJI_LOG("BALDUR VPU DBG: %s\n", line);
			}
		}
	}
}

void readSfr(VideoState *s) {
	if (!s->hfi.uc) return;
	uint32_t out = 0u;
	for (uint32_t i = 4u; i < BALDUR_HFI_SFR_BYTES && out + 1u < sizeof(s->sfr); ++i) {
		const uint8_t c = static_cast<uint8_t>(s->hfi.ld(BALDUR_HFI_SFR_OFFSET + (i & ~3u)) >> (8u * (i & 3u)));
		if (!c) break;
		s->sfr[out++] = (c >= 0x20 && c < 0x7f) ? static_cast<char>(c) : '?';
	}
	s->sfr[out] = '\0';
}

bool parseSysReply(VideoState *s, const uint32_t *buf, uint32_t bytes, bool &initDone, bool &verDone) {
	if (bytes < BALDUR_HFI_HEADER_BYTES + BALDUR_HFI_PACKET_BYTES || buf[0] != bytes) {
		return false;
	}
	if (buf[1] != 0u) {
		return false; /* No sessions opened in Stage 1 */
	}
	const uint32_t count = buf[7];
	const uint32_t maxPkts = (bytes - BALDUR_HFI_HEADER_BYTES) / BALDUR_HFI_PACKET_BYTES;
	if (count == 0u || count > maxPkts) {
		return false;
	}
	uint32_t at = BALDUR_HFI_HEADER_BYTES;
	for (uint32_t i = 0u; i < count; ++i) {
		if (BALDUR_HFI_PACKET_BYTES > bytes - at) return false;
		const uint32_t sz = buf[at / 4u];
		if (sz < BALDUR_HFI_PACKET_BYTES || (sz & 3u) || sz > bytes - at) return false;
		const uint32_t *p = buf + at / 4u;
		const uint32_t type = p[1];
		const uint32_t flags = p[2];
		if ((flags & BALDUR_HFI_FW_SYS_ERROR) ||
		    (type > BALDUR_HFI_SYS_ERR_BEGIN && type < BALDUR_HFI_SYS_ERR_END)) {
			WUJI_LOG("BALDUR VPU: HFI SYS_ERROR type=%#x flags=%#x\n", type, flags);
			return false;
		}
		if (type == BALDUR_HFI_CMD_INIT) {
			if (flags & BALDUR_HFI_FW_SUCCESS) {
				initDone = true;
			} else {
				WUJI_LOG("BALDUR VPU: HFI_CMD_INIT failed flags=%#x\n", flags);
				return false;
			}
		} else if (type == BALDUR_HFI_PROP_IMAGE_VERSION) {
			const uint32_t have = sz - BALDUR_HFI_PACKET_BYTES;
			if (have < BALDUR_HFI_VERSION_CHARS - 1u) {
				return false;
			}
			const uint8_t *str = reinterpret_cast<const uint8_t *>(p + 8);
			for (uint32_t c = 0u; c < BALDUR_HFI_VERSION_CHARS - 1u; ++c) {
				s->fwVersion[c] = str[c] ? static_cast<char>(str[c]) : ' ';
			}
			s->fwVersion[BALDUR_HFI_VERSION_CHARS - 1u] = '\0';
			verDone = true;
		}
		at += sz;
	}
	return at == bytes;
}

/* Ordered Linux v7.3 teardown: close IRQ gate -> PAS shutdown (while clocks live) ->
 * APV power-off + APV CC off -> core power-off + HW CC off -> ctrl power-off + CC off ->
 * unconfigure PLLs -> unvote RPMh. Returns true iff every step succeeded cleanly. */
bool powerDownAll(VideoState *s) {
	bool ok = closeIrqGateAndDrain(s);

	if (s->pasLoaded) {
		const int prc = videoScm(s, BALDUR_SCM_SVC_PIL, BALDUR_SCM_PAS_SHUTDOWN, 1u, BALDUR_VIDEO_PAS_ID, 0, 0, 0);
		if (prc != 0) {
			WUJI_LOG("BALDUR VPU: PAS_SHUTDOWN(9) failed rc=%d x0=%#llx x1=%#llx\n",
			         prc, s->lastScmX0, s->lastScmX1);
			ok = false;
		} else {
			s->pasLoaded = false;
		}
	}

	if (s->cc.hardware_on) {
		(void)baldur_video_cc_hardware_mode(&s->ccIo, &s->cc, false);
		if (s->cc.apv_on) {
			if (!baldur_iris_vpu_power_off_apv(&s->vpuIo)) {
				ok = false;
			}
			if (!baldur_video_cc_apv_off(&s->ccIo, &s->cc)) {
				ok = false;
			}
		}
		if (!baldur_iris_vpu_power_off_hw(&s->vpuIo)) {
			ok = false;
		}
		if (!baldur_video_cc_hardware_off(&s->ccIo, &s->cc)) {
			ok = false;
		}
	}

	if (s->cc.controller_on) {
		if (!baldur_iris_vpu_power_off_ctrl(&s->vpuIo)) {
			ok = false;
		}
		if (!baldur_video_cc_controller_off(&s->ccIo, &s->cc)) {
			ok = false;
		}
	}

	if (!baldur_video_cc_unconfigure(&s->ccIo, &s->cc)) {
		ok = false;
	}
	if (!videoRpmhUnvote(s)) {
		ok = false;
	}
	return ok;
}

void unmapAllWindows(VideoState *s) {
	/* Keep vpu window mapped only if an IRQ handler was ever attached to ArmCpu. */
	if (!s->irqAttached) {
		unmapWin(s->vpu);
	}
	unmapWin(s->videocc);
	unmapWin(s->gcc);
	unmapWin(s->smmu);
}

bool checkFirmwarePresent() {
	uint8_t *buf = nullptr;
	size_t sz = 0u;
	const int rc = wuji_audio_file(kFwDir, kFwName, &buf, &sz);
	if (rc == 0 && buf) {
		wuji_audio_file_free(buf, sz);
		return sz >= 52u;
	}
	return false;
}

void videoBringupThread(void *arg) {
	auto *s = static_cast<VideoState *>(arg);
	const uint32_t lvl = s->reqLevel;

	/* Let audio/ADSP settle first so SCM/RPMh traffic does not contend at early boot. */
	IOSleep(4000);
	for (unsigned w = 0u; w < 30u && !wuji_audio_settled(); ++w) {
		IOSleep(500);
	}

	/* Level 1: map ONLY GCC + SMMU, run read-only survey, unmap cleanly. */
	if (!mapWin(s->gcc, BALDUR_GCC_VIDEO_BASE, BALDUR_GCC_VIDEO_SIZE) ||
	    !mapWin(s->smmu, BALDUR_VIDEO_SMMU_BASE, BALDUR_VIDEO_SMMU_SIZE)) {
		s->stage = -1;
		s->err = ENOMEM;
		unmapAllWindows(s);
		publishSnap(s);
		WUJI_LOG("BALDUR VPU: GCC/SMMU MMIO map failed\n");
		IOExitThread();
		return;
	}
	surveyL1(s);
	s->stage = 1;
	publishSnap(s);
	if (lvl == 1u) {
		unmapAllWindows(s);
		IOExitThread();
		return;
	}

	/* For Level >= 3, wait for Data volume & confirm vpu40_2v.mbn exists BEFORE powering clocks/RPMh. */
	if (lvl >= 3u) {
		int readyRc = EAGAIN;
		for (unsigned tries = 0u; tries < 60u; ++tries) {
			if (wuji_audio_files_ready(0u) == 0) {
				readyRc = 0;
				break;
			}
			IOSleep(500);
		}
		if (readyRc != 0 || !checkFirmwarePresent()) {
			s->stage = -3;
			s->err = (readyRc != 0) ? readyRc : ENOENT;
			unmapAllWindows(s);
			publishSnap(s);
			WUJI_LOG("BALDUR VPU L3: firmware %s/%s unavailable (rc=%d); staying powered off\n",
			         kFwDir, kFwName, s->err);
			IOExitThread();
			return;
		}
	}

	/* For Level 4, reserve and configure SMMU BEFORE touching PAS or releasing firmware reset. */
	if (lvl >= 4u) {
		const int smmuRc = setupVideoSmmu(s);
		if (smmuRc != 0) {
			s->stage = -4;
			s->err = smmuRc;
			unmapAllWindows(s);
			publishSnap(s);
			WUJI_LOG("BALDUR VPU L4: pre-boot SMMU setup failed rc=%d\n", smmuRc);
			IOExitThread();
			return;
		}
		hfiInitQueues(s->hfi);
	}

	if (!mapWin(s->videocc, BALDUR_VIDEO_CC_BASE, BALDUR_VIDEO_CC_SIZE) ||
	    !mapWin(s->vpu, BALDUR_VPU_BASE, BALDUR_VPU_SIZE)) {
		s->stage = -2;
		s->err = ENOMEM;
		(void)teardownVideoSmmu(s, true);
		unmapAllWindows(s);
		publishSnap(s);
		WUJI_LOG("BALDUR VPU: VIDEO_CC/VPU MMIO map failed\n");
		IOExitThread();
		return;
	}

	s->ccIo = { s, ccReadCb, ccWriteCb, delayUsCb };
	s->vpuIo = { s, vpuReadCb, vpuWriteCb, delayUsCb };

	/* Level 2: RPMh + VIDEO_CC 4-PLL/5-GDSC + efuse read. */
	int rc = videoRpmhVote(s);
	if (rc) {
		s->stage = -2;
		s->err = rc;
		(void)teardownVideoSmmu(s, true);
		unmapAllWindows(s);
		publishSnap(s);
		IOExitThread();
		return;
	}
	if (!baldur_video_cc_configure(&s->ccIo, &s->cc) ||
	    !baldur_video_cc_controller_on(&s->ccIo, &s->cc)) {
		s->stage = -2;
		s->err = EIO;
		WUJI_LOG("BALDUR VPU L2: cc ctrl failed step=%u val=%#x\n", s->cc.failed_step, s->cc.failed_value);
		const bool hwOff = powerDownAll(s);
		(void)teardownVideoSmmu(s, hwOff);
		unmapAllWindows(s);
		publishSnap(s);
		IOExitThread();
		return;
	}
	s->efuse = rd32(s->vpu, BALDUR_VPU_EFUSE_OFF);
	WUJI_LOG("BALDUR VPU L2: controller_on OK, efuse=%#x (vpp0=%u vpp1=%u apv=%u)\n",
	         s->efuse,
	         (s->efuse & BALDUR_EFUSE_DISABLE_VPP0) ? 0u : 1u,
	         (s->efuse & BALDUR_EFUSE_DISABLE_VPP1) ? 0u : 1u,
	         (s->efuse & BALDUR_EFUSE_DISABLE_APV) ? 0u : 1u);

	if (!baldur_video_cc_hardware_on(&s->ccIo, &s->cc, s->efuse)) {
		s->stage = -2;
		s->err = EIO;
		WUJI_LOG("BALDUR VPU L2: cc hw_on failed step=%u val=%#x\n", s->cc.failed_step, s->cc.failed_value);
		const bool hwOff = powerDownAll(s);
		(void)teardownVideoSmmu(s, hwOff);
		unmapAllWindows(s);
		publishSnap(s);
		IOExitThread();
		return;
	}
	baldur_iris_vpu_preset(&s->vpuIo);
	s->stage = 2;
	publishSnap(s);

	if (lvl == 2u) {
		baldur_iris_vpu_prepare_hwmode(&s->vpuIo);
		(void)baldur_video_cc_hardware_mode(&s->ccIo, &s->cc, true);
		IOSleep(10);
		const bool ok = powerDownAll(s);
		unmapAllWindows(s);
		if (!ok) {
			s->stage = -2;
			s->err = EIO;
		}
		publishSnap(s);
		WUJI_LOG("BALDUR VPU L2: clock/GDSC cycle %s\n", ok ? "PASS" : "FAIL");
		IOExitThread();
		return;
	}

	/* Level 3: PAS 9 load + auth + 2-region MP_VIDEO_VAR. */
	(void)videoScm(s, BALDUR_SCM_SVC_PIL, BALDUR_SCM_PAS_IS_SUPPORTED, 1u, BALDUR_VIDEO_PAS_ID, 0, 0, 0);
	WUJI_LOG("BALDUR VPU L3: pas_is_supported(9) x0=%#llx x1=%#llx\n", s->lastScmX0, s->lastScmX1);

	rc = wuji_audio_pas_load(kFwDir, kFwBase, BALDUR_VIDEO_PAS_ID,
	                         BALDUR_VIDEO_CARVEOUT_PA, BALDUR_VIDEO_CARVEOUT_SIZE);
	if (rc) {
		s->stage = -3;
		s->err = rc;
		WUJI_LOG("BALDUR VPU L3: pas_load(%s/%s) failed rc=%d\n", kFwDir, kFwName, rc);
		const bool hwOff = powerDownAll(s);
		(void)teardownVideoSmmu(s, hwOff);
		unmapAllWindows(s);
		publishSnap(s);
		IOExitThread();
		return;
	}
	s->pasLoaded = true;
	rc = videoScm(s, BALDUR_SCM_SVC_PIL, BALDUR_SCM_PAS_AUTH_AND_RESET, 1u, BALDUR_VIDEO_PAS_ID, 0, 0, 0);
	if (rc) {
		s->stage = -3;
		s->err = rc;
		WUJI_LOG("BALDUR VPU L3: PAS_AUTH_AND_RESET(9) failed rc=%d x0=%#llx x1=%#llx\n",
		         rc, s->lastScmX0, s->lastScmX1);
		const bool hwOff = powerDownAll(s);
		(void)teardownVideoSmmu(s, hwOff);
		unmapAllWindows(s);
		publishSnap(s);
		IOExitThread();
		return;
	}
	rc = videoScm(s, BALDUR_SCM_SVC_MP, BALDUR_SCM_MP_VIDEO_VAR, 4u,
	              BALDUR_CP_REGION1_ID, 0ULL, BALDUR_CP_REGION1_START, BALDUR_CP_REGION1_SIZE);
	if (rc) {
		s->stage = -3;
		s->err = rc;
		WUJI_LOG("BALDUR VPU L3: MP_VIDEO_VAR(1) failed rc=%d x0=%#llx x1=%#llx\n",
		         rc, s->lastScmX0, s->lastScmX1);
		const bool hwOff = powerDownAll(s);
		(void)teardownVideoSmmu(s, hwOff);
		unmapAllWindows(s);
		publishSnap(s);
		IOExitThread();
		return;
	}
	rc = videoScm(s, BALDUR_SCM_SVC_MP, BALDUR_SCM_MP_VIDEO_VAR, 4u,
	              BALDUR_CP_REGION2_ID, 0ULL, BALDUR_CP_REGION2_START, BALDUR_CP_REGION2_SIZE);
	if (rc) {
		s->stage = -3;
		s->err = rc;
		WUJI_LOG("BALDUR VPU L3: MP_VIDEO_VAR(5) failed rc=%d x0=%#llx x1=%#llx\n",
		         rc, s->lastScmX0, s->lastScmX1);
		const bool hwOff = powerDownAll(s);
		(void)teardownVideoSmmu(s, hwOff);
		unmapAllWindows(s);
		publishSnap(s);
		IOExitThread();
		return;
	}
	s->stage = 3;
	publishSnap(s);
	WUJI_LOG("BALDUR VPU L3: PAS 9 + 2-region MP_VIDEO_VAR PASS\n");

	if (lvl == 3u) {
		const bool ok = powerDownAll(s);
		unmapAllWindows(s);
		if (!ok) {
			s->stage = -3;
			s->err = EIO;
		}
		publishSnap(s);
		IOExitThread();
		return;
	}

	/* Level 4: attach SPI 174 (INTID 206), boot VPU, run HFI SYS_INIT + IMAGE_VERSION + PC_PREP. */
	{
		uint32_t rb = 0u;
		uint64_t rtr = 0u;
		const IOReturn irc = armcpu_spi_attach(BALDUR_VIDEO_INTID, false, vpuIrqHandler, s, &rb, &rtr);
		if (irc == kIOReturnSuccess) {
			s->irqAttached = true;
			baldur_iris_vpu_irq_enable(&s->vpuIo, true);
		} else {
			/* Poll fallback: keep VPU IRQ sources masked. */
			baldur_iris_vpu_irq_enable(&s->vpuIo, false);
			WUJI_LOG("BALDUR VPU L4: spi_attach(%u) rc=%#x (polling with IRQ masked)\n",
			         BALDUR_VIDEO_INTID, static_cast<unsigned>(irc));
		}
	}

	const int bootRc = baldur_iris_vpu_boot(&s->vpuIo, BALDUR_VIDEO_IOVA_BASE,
	                                        BALDUR_HFI_UC_DECLARED_BYTES,
	                                        BALDUR_VIDEO_IOVA_BASE + BALDUR_HFI_SFR_OFFSET,
	                                        &s->ctrlStatus);
	if (bootRc != 0) {
		const uint32_t cb = (s->smmuPages + s->smmuBank) << s->smmuShift;
		const uint32_t fsr = rd32(s->smmu, cb + 0x58u);
		readSfr(s);
		s->stage = -4;
		s->err = EIO;
		WUJI_LOG("BALDUR VPU L4: vpu_boot failed rc=%d ctrl=%#x smmu_fsr=%#x sfr=%s\n",
		         bootRc, s->ctrlStatus, fsr, s->sfr[0] ? s->sfr : kNone);
		const bool hwOff = powerDownAll(s);
		(void)teardownVideoSmmu(s, hwOff);
		unmapAllWindows(s);
		publishSnap(s);
		IOExitThread();
		return;
	}

	baldur_iris_vpu_prepare_hwmode(&s->vpuIo);
	(void)baldur_video_cc_hardware_mode(&s->ccIo, &s->cc, true);

	uint32_t *pktBuf = static_cast<uint32_t *>(IOMallocData(BALDUR_HFI_CORE_PKT_BYTES));
	if (!pktBuf) {
		s->stage = -4;
		s->err = ENOMEM;
		const bool hwOff = powerDownAll(s);
		(void)teardownVideoSmmu(s, hwOff);
		unmapAllWindows(s);
		publishSnap(s);
		IOExitThread();
		return;
	}

	const uint32_t initBytes = hfiBuildSysInit(pktBuf, s->ids);
	rc = hfiQueueWrite(s->hfi, 0u, pktBuf, initBytes);
	if (rc == 0) {
		baldur_iris_vpu_raise(&s->vpuIo);
		const uint32_t verBytes = hfiBuildImageVersion(pktBuf, s->ids);
		rc = hfiQueueWrite(s->hfi, 0u, pktBuf, verBytes);
		if (rc == 0) {
			baldur_iris_vpu_raise(&s->vpuIo);
		}
	}

	bool initDone = false, verDone = false, protoErr = (rc != 0);
	for (unsigned ms = 0u; ms < 2000u && !protoErr && !(initDone && verDone); ms += 10u) {
		if (__atomic_load_n(&s->wdFault, __ATOMIC_ACQUIRE)) {
			protoErr = true;
			break;
		}
		const uint32_t hadIrq = __atomic_exchange_n(&s->irqPending, 0u, __ATOMIC_ACQ_REL);
		for (unsigned drained = 0u; drained < 64u; ++drained) {
			uint32_t rxBytes = 0u;
			const int qrc = hfiQueueRead(s->hfi, 1u, pktBuf, BALDUR_HFI_CORE_PKT_BYTES, &rxBytes);
			if (qrc == 1) {
				break; /* empty */
			}
			if (qrc < 0 || !parseSysReply(s, pktBuf, rxBytes, initDone, verDone)) {
				protoErr = true;
				break;
			}
		}
		drainDebugQueue(s, pktBuf, BALDUR_HFI_CORE_PKT_BYTES);
		if (protoErr || __atomic_load_n(&s->wdFault, __ATOMIC_ACQUIRE)) {
			protoErr = true;
			break;
		}
		if (hadIrq && s->irqAttached && !(initDone && verDone)) {
			(void)armcpu_spi_mask(BALDUR_VIDEO_INTID, false);
		}
		if (!(initDone && verDone)) {
			IOSleep(10);
		}
	}

	const uint32_t cb = (s->smmuPages + s->smmuBank) << s->smmuShift;
	const uint32_t fsr = rd32(s->smmu, cb + 0x58u);
	s->initOk = initDone ? 1u : 0u;
	s->verOk = verDone ? 1u : 0u;

	if (protoErr || !initDone || !verDone || (fsr & kSmmuFsrFault) != 0u) {
		readSfr(s);
		s->stage = -4;
		s->err = (protoErr || (fsr & kSmmuFsrFault)) ? EIO : ETIMEDOUT;
		WUJI_LOG("BALDUR VPU L4: HFI handshake FAIL init=%u ver=%u wd=%u irq=%u fsr=%#x sfr=%s\n",
		         s->initOk, s->verOk, __atomic_load_n(&s->wdFault, __ATOMIC_RELAXED),
		         __atomic_load_n(&s->irqCount, __ATOMIC_RELAXED), fsr, s->sfr[0] ? s->sfr : kNone);
		IOFreeData(pktBuf, BALDUR_HFI_CORE_PKT_BYTES);
		const bool hwOff = powerDownAll(s);
		(void)teardownVideoSmmu(s, hwOff);
		unmapAllWindows(s);
		publishSnap(s);
		IOExitThread();
		return;
	}

	WUJI_LOG("BALDUR VPU L4: HFI SYS_INIT+VERSION PASS (irq=%u fsr=%#x fw='%s')\n",
	         __atomic_load_n(&s->irqCount, __ATOMIC_RELAXED), fsr, s->fwVersion);

	/* Exercise interframe PC + PC_PREP per Linux iris_vpu_common.c:136-174. */
	const uint32_t ifpcBytes = hfiBuildIntraFramePc(pktBuf, s->ids);
	if (hfiQueueWrite(s->hfi, 0u, pktBuf, ifpcBytes) == 0) {
		baldur_iris_vpu_raise(&s->vpuIo);
	}
	bool pcReady = false;
	for (unsigned ms = 0u; ms < 500u; ms += 10u) {
		const enum baldur_iris_pc_state st = baldur_iris_vpu_pc_state(&s->vpuIo);
		if (st == BaldurIrisPcReady) {
			pcReady = true;
			break;
		}
		if (st == BaldurIrisPcPrepare) {
			const uint32_t pcBytes = hfiBuildPcPrep(pktBuf, s->ids);
			if (hfiQueueWrite(s->hfi, 0u, pktBuf, pcBytes) == 0) {
				baldur_iris_vpu_raise(&s->vpuIo);
			}
			pcReady = baldur_iris_vpu_pc_wait(&s->vpuIo);
			break;
		}
		IOSleep(10);
	}
	if (pcReady) {
		if (videoScm(s, BALDUR_SCM_SVC_BOOT, BALDUR_SCM_BOOT_SET_REMOTE, 2u, 0ULL, 0ULL, 0ULL, 0ULL) == 0) {
			s->pcOk = 1u;
		}
	}
	drainDebugQueue(s, pktBuf, BALDUR_HFI_CORE_PKT_BYTES);
	IOFreeData(pktBuf, BALDUR_HFI_CORE_PKT_BYTES);

	const uint32_t postFsr = rd32(s->smmu, cb + 0x58u);
	const bool hwOff = powerDownAll(s);
	const bool smmuOff = teardownVideoSmmu(s, hwOff);
	unmapAllWindows(s);

	const bool allOk = hwOff && smmuOff && s->pcOk != 0u &&
	                   __atomic_load_n(&s->wdFault, __ATOMIC_ACQUIRE) == 0u &&
	                   (postFsr & kSmmuFsrFault) == 0u;
	s->stage = allOk ? 4 : -4;
	s->err = allOk ? 0 : EIO;
	publishSnap(s);
	WUJI_LOG("BALDUR VPU L4: %s (init=%u ver=%u pc=%u irq=%u hwOff=%u smmuOff=%u fsr=%#x fw='%s')\n",
	         allOk ? "COMPLETE" : "INCOMPLETE", s->initOk, s->verOk, s->pcOk,
	         __atomic_load_n(&s->irqCount, __ATOMIC_RELAXED),
	         hwOff ? 1u : 0u, smmuOff ? 1u : 0u, postFsr, s->fwVersion);
	IOExitThread();
}

int baldurVpuSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	VideoDiagSnap snap = {};
	if (s && s->diagLock) {
		IOLockLock(s->diagLock);
		snap = s->snap;
		IOLockUnlock(s->diagLock);
	}
	char text[384];
	int n = snprintf(text, sizeof(text), kSysctlFmt,
	                 snap.reqLevel, snap.stage, snap.err, snap.efuse, snap.ctrlStatus,
	                 snap.initOk, snap.verOk, snap.pcOk, snap.irqCount, snap.wdFault,
	                 snap.smmuBank, snap.ccFailStep, snap.ccFailVal,
	                 snap.fwVersion[0] ? snap.fwVersion : kNone);
	if (n < 0) n = 0;
	if (static_cast<size_t>(n) >= sizeof(text)) n = static_cast<int>(sizeof(text) - 1u);
	return SYSCTL_OUT(req, text, static_cast<size_t>(n));
}

void registerVpuSysctl() {
	if (gVpuSysctlReg) return;
	gVpuOid.oid_parent = &sysctl__kern_children;
	gVpuOid.oid_number = OID_AUTO;
	gVpuOid.oid_kind = static_cast<int>(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
	gVpuOid.oid_name = kSysctlName;
	gVpuOid.oid_handler = baldurVpuSysctl;
	gVpuOid.oid_fmt = "A";
	gVpuOid.oid_descr = "";
	gVpuOid.oid_version = SYSCTL_OID_VERSION;
	sysctl_register_oid(&gVpuOid);
	gVpuSysctlReg = true;
}

}  // namespace

extern "C" void baldur_video_probe(void) {
	int32_t rawLevel = 0;
	if (!PE_parse_boot_argn(kBootArg, &rawLevel, sizeof(rawLevel)) || rawLevel < 1 || rawLevel > 4) {
		return;
	}
	if (__atomic_exchange_n(&gProbeStarted, 1u, __ATOMIC_ACQ_REL)) {
		return;
	}

	VideoState *s = static_cast<VideoState *>(IOMallocZeroData(sizeof(VideoState)));
	if (!s) {
		WUJI_LOG("BALDUR VPU: failed to allocate state\n");
		return;
	}
	s->diagLock = IOLockAlloc();
	if (!s->diagLock) {
		IOFreeData(s, sizeof(VideoState));
		WUJI_LOG("BALDUR VPU: failed to allocate diag lock\n");
		return;
	}
	s->reqLevel = static_cast<uint32_t>(rawLevel);
	s->smmuBank = 0xffffffffu;
	for (unsigned k = 0u; k < BALDUR_VIDEO_SID_COUNT; ++k) {
		s->smmuSlots[k] = 0xffffffffu;
	}
	publishSnap(s);
	__atomic_store_n(&gVid, s, __ATOMIC_RELEASE);
	registerVpuSysctl();

	if (!IOCreateThread(videoBringupThread, s)) {
		s->stage = -1;
		s->err = ENOMEM;
		publishSnap(s);
		WUJI_LOG("BALDUR VPU: failed to create bring-up thread\n");
	}
}

extern "C" bool baldur_video_diag(int32_t *outStage, int32_t *outErr, uint32_t *outEfuse, uint32_t *outInit) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	if (!s || !s->diagLock) {
		return false;
	}
	IOLockLock(s->diagLock);
	if (outStage) *outStage = s->snap.stage;
	if (outErr) *outErr = s->snap.err;
	if (outEfuse) *outEfuse = s->snap.efuse;
	if (outInit) *outInit = s->snap.initOk;
	IOLockUnlock(s->diagLock);
	return true;
}
