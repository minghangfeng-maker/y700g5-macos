// SPDX-License-Identifier: BSD-2-Clause-Patent
/*
 * BALDUR (TB323FU / SM8850P / Kaanapali) Iris VPU 4.0 Hardware Bring-up &
 * Native HFI Gen2 VideoToolbox Decode Engine.
 *
 * Boot-args (default 0 = completely inert):
 *   baldur-video=1: read-only survey of GCC video CBCRs and APPS SMMU video SIDs (0x1940/1943/1944/1a20)
 *   baldur-video=2: RPMh (mxc.lvl/mmcx.lvl/MM1) + VIDEO_CC 4-PLL/5-GDSC power-on/efuse/power-off cycle
 *   baldur-video=3: + wait for Data volume, load vpu40_2v.mbn via PAS 9 + 2-region MP_VIDEO_VAR + teardown
 *   baldur-video=4: + Gunyah-safe 4-SID APPS SMMU Stage-1 domain (NEVER writes SCR0) + SPI 174 (INTID 206) +
 *                     HFI Gen2 UC region + VPU boot + HFI_CMD_INIT (UBWC 6.0 HBB=16) + HFI_PROP_IMAGE_VERSION +
 *                     power-collapse cycle + telemetry via `sysctl kern.baldur_vpu`
 *   baldur-video=5 or baldur-video-vt=1:
 *                     persistent on-demand VideoToolbox native decode engine (`baldur_video_native_*` C ABI),
 *                     dynamic 4-SID SMMU pool covering [0x40000000, 0xe0000000), zero-copy IOSurface L1[1]
 *                     IOVA cache with per-bank TLBIASID+TLBSYNC, and event-driven SPI 174 wakeup via
 *                     IOLockSleepDeadline / IOLockWakeup.
 */
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOSubMemoryDescriptor.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <stdarg.h>
#include <string.h>

#include "BaldurVideoHw.h"
#include "BaldurVideoCc.h"
#include "BaldurIrisVpu.h"
#include "BaldurVideoCaps.h"
#include "BaldurVideoNative.h"
#include "BaldurVideoOps.h"
#include "BaldurVideoHfi.h"
#include "BaldurVideoGeometry.h"
#include "BaldurVideoBuffers.h"
#include "BaldurVideoSmmuPool.h"
#include "BaldurVideoZeroCopy.h"
#include "BaldurVideoStreamState.h"
#include "BaldurVideoLoad.h"
#include "BaldurVideoDiagnostics.h"
#include "BaldurVideoSession.h"
#include "vt/BaldurVideoCodec.h"
#include "AppsSmmuLock.h"
#include "Sm8850Platform/Sm8850Rpmh.h"
#include "WujiAudio.h"
#include "WujiLog.h"

SYSCTL_DECL(_kern);

/* Strong definitions in BaldurArmCpu/ArmCpu.cpp and XNU pmap. */
extern "C" IOReturn armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context,
                                      uint32_t *readback, uint64_t *router);
extern "C" IOReturn armcpu_spi_mask(uint32_t intid, bool masked);
extern "C" boolean_t pmap_valid_address(uint64_t physical);

using namespace baldurvideo;

namespace {

#define BV_STR(id, text) static const char id[] __attribute__((section("__DATA_CONST,__const"))) = text
BV_STR(kBootArg, "baldur-video");
BV_STR(kVtBootArg, "baldur-video-vt");
BV_STR(kArcMxc, "mxc.lvl");
BV_STR(kArcMmcx, "mmcx.lvl");
BV_STR(kBcmMm1, "MM1");
BV_STR(kFwDir, "video");
BV_STR(kFwBase, "vpu40_2v");
BV_STR(kFwName, "vpu40_2v.mbn");
BV_STR(kSysctlName, "baldur_vpu");
BV_STR(kSysctlFmt, "level=%u stage=%d err=%d efuse=%#x ctrl=%#x init=%u ver=%u pc=%u irq=%llu wd=%u bank=%u cc_fail=%u:%#x native=%u sessions=%u q=%d fw=%s\n");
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
constexpr uint32_t kSmmuSctlrS1     = 0x27u;     /* M=1, TRE=1, AFE=1, CFRE=1 */
constexpr uint32_t kSmmuFsrFault    = 0xc00001feu;
constexpr uint32_t kIrqGateClosing  = 1u << 31;
constexpr uint32_t kWrapperIntrStat = 0xb000cu;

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

uint64_t nowUs() {
	uint64_t ns = 0;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000ull;
}

bool mapWin(MmioWin &w, uint64_t base, uint64_t size) {
	if (w.va) return true;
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
	if (!start || !len) return;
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

/* Stuck-line IRQ storm detector (mirrors Linux kernel/irq/spurious.c). */
struct IrqStorm {
	uint32_t count;
	uint32_t unhandled;
	uint64_t lastUnhandled;
	bool note(bool handled, uint64_t now, uint64_t ticks100ms) {
		if (!handled) {
			unhandled = (lastUnhandled && now - lastUnhandled > ticks100ms) ? 1u : (unhandled + 1u);
			lastUnhandled = now;
		}
		if (++count < 100000u) return false;
		const bool stuck = unhandled > 99900u;
		count = 0u;
		unhandled = 0u;
		return stuck;
	}
};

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
	uint64_t irqCount;
	uint32_t wdFault;
	uint32_t smmuBank;
	uint32_t ccFailStep;
	uint32_t ccFailVal;
	uint32_t nativeReady;
	uint32_t activeSessions;
	int32_t quarantineReason;
	char fwVersion[BALDUR_HFI_VERSION_CHARS];
};

struct VideoState;

/* Lightweight Hw adapter for baldurvideo::session::Session<CoreBridge>. */
struct BridgeHw {
	uint64_t nowUs() const { return ::nowUs(); }
	void sleepMs(uint32_t ms) const { IOSleep(ms); }
	void barrier() const { dsbSy(); }
	void stage(int, const char *) const {}
	void note(const char *fmt, ...) const __attribute__((format(printf, 2, 3))) {
		char line[256];
		va_list ap;
		va_start(ap, fmt);
		vsnprintf(line, sizeof(line), fmt, ap);
		va_end(ap);
		WUJI_LOG("BALDUR VPU: %s\n", line);
	}
};

struct BridgeReport {
	uint32_t fsr;
};

constexpr uint32_t kMaxDmaChunkBytes = 16u << 20; /* 16 MiB cap per DMA-only chunk */
constexpr unsigned kMaxArenaChunks   = 256u;      /* mathematical upper bound <= kSlots(141) + 1532/16(95) = 236 */
constexpr unsigned kArenaBatchPages  = 4096u;     /* 16 MiB transient PA batch (32 KiB) */

struct ArenaChunk {
	IOBufferMemoryDescriptor *mem;
	IOMemoryMap *map;
	uint32_t bytes;
	bool prepared;
};

struct ArenaBacking {
	ArenaChunk chunks[kMaxArenaChunks];
	IOBufferMemoryDescriptor *bufMem[baldurvideo::session::kSlots]; /* non-owning view for single-chunk CPU buffers */
	unsigned chunkCount;
	uint32_t iovaBytes;
	uint32_t backedBytes;
	bool mapped;

	IOBufferMemoryDescriptor *bufferMem(ptrdiff_t idx) const {
		if (idx < 0 || static_cast<size_t>(idx) >= baldurvideo::session::kSlots) return nullptr;
		return bufMem[idx];
	}
};

struct ZeroCopyPin {
	IOMemoryDescriptor *md;
};

struct SessionLease {
	baldurvideo::session::Layout layout;
	ArenaBacking arena;
	zerocopy::Slots extSlots;
	vload::Demand demand;
	bool admitted;
};

/* CoreBridge adapts VideoState to baldurvideo::session::Session<CoreBridge>. */
struct CoreBridge {
	VideoState *vs;
	BridgeHw hw;
	hfi::Mem mem;
	hfi::Ids ids;
	hfi::Router router;
	BridgeReport rep;
	uint32_t tx[hfi::kBufferWords];
	uint32_t rx[hfi::kBufferWords];
	unsigned rxEvents;
	unsigned watchdogSamples;
	uint32_t watchdogSeen;

	int send(uint32_t bytes, const char *what);
	void drainDebug();
	void packetTrace(const char *, unsigned, const uint32_t *, uint32_t) {}
	uint32_t readWrapperIntrStatus();
	uint32_t checkSmmuFault();
};

/* Per-session native decode owner (heap-allocated via IOMallocZeroData + placement-new). */
struct NativeOwner {
	SessionLease lease;
	baldurvideo::session::Session<CoreBridge> tx;
	IOMemoryDescriptor *loans[stream::Raws];
	bool loanActive[stream::Raws];
	codec::Config config;
	diagnostic::History history;
	int error;
	bool prepared;
	bool attempted;
	bool cleanReject;

	static void *operator new(size_t, void *p) noexcept { return p; }
	static void operator delete(void *, void *) noexcept {}
};

/* Heap-allocated driver state (zero-initialized explicitly via IOMallocZeroData). */
struct VideoState {
	IOLock *diagLock;
	IOLock *coreLock;
	IOLock *eventLock;
	MmioWin gcc, videocc, vpu, smmu;
	struct baldur_video_cc_io ccIo;
	struct baldur_video_cc_state cc;
	struct baldur_iris_vpu_io vpuIo;

	IOBufferMemoryDescriptor *ptDesc;
	IOBufferMemoryDescriptor *ucDesc;
	uint64_t ptRootPa;
	uint64_t smmuPaLimit;
	vsmmu::Pool *smmuPool;
	vsmmu::IovaSpace<BALDUR_VIDEO_ARENA_BASE, BALDUR_VIDEO_IOVA_LIMIT> *arenaIova;
	vsmmu::IovaSpace<BALDUR_VIDEO_ZEROCOPY_BASE, BALDUR_VIDEO_ZEROCOPY_END> *zcIova;
	CoreBridge *bridge;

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
	bool coreUp;
	bool nativeMode;
	uint32_t nativeReady;
	int32_t quarantineReason;

	/* Atomic IRQ gate: bit 31 = closing, bits 30:0 = in-flight ISR count. */
	uint32_t irqGate;
	uint64_t irqCount;
	uint32_t irqPending;
	uint32_t wdFault;
	uint32_t lastIntr;
	uint32_t eventGen;
	uint32_t irqStormed;
	uint32_t irqStormLogged;
	uint64_t ticks100ms;
	IrqStorm storm;

	/* Native multi-session state (serialized by coreLock). */
	vload::Sessions sessions;
	vload::Budget budget;
	NativeOwner *decoders[vload::kMaxSessions];
	uint64_t lastDiagLogUs;
	uint32_t diagLogCount;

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

inline int32_t loadQuarantineReason(const VideoState *s) {
	return __atomic_load_n(&s->quarantineReason, __ATOMIC_ACQUIRE);
}

inline void setQuarantineReason(VideoState *s, int32_t reason) {
	if (!reason) return;
	if (!__atomic_load_n(&s->quarantineReason, __ATOMIC_ACQUIRE)) {
		__atomic_store_n(&s->quarantineReason, reason, __ATOMIC_RELEASE);
	}
}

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
	s->snap.nativeReady = __atomic_load_n(&s->nativeReady, __ATOMIC_RELAXED);
	s->snap.activeSessions = s->budget.count;
	s->snap.quarantineReason = loadQuarantineReason(s);
	memcpy(s->snap.fwVersion, s->fwVersion, sizeof(s->snap.fwVersion));
	IOLockUnlock(s->diagLock);
}

void wakeEventWaitersFromThread(VideoState *s) {
	if (!s || !s->eventLock) return;
	IOLockLock(s->eventLock);
	__atomic_add_fetch(&s->eventGen, 1u, __ATOMIC_SEQ_CST);
	IOLockWakeup(s->eventLock, &s->eventGen, false);
	IOLockUnlock(s->eventLock);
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

/* Primary SPI 174 (INTID 206) handler: clears A2H source and wakes IOLockSleepDeadline waiters. */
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

	uint32_t st = 0u;
	if (s->vpu.va) {
		st = baldur_iris_vpu_clear(&s->vpuIo);
		__atomic_store_n(&s->lastIntr, st, __ATOMIC_RELEASE);
	}
	const bool wd = baldur_iris_vpu_watchdog(st);
	if (wd) {
		__atomic_store_n(&s->wdFault, 1u, __ATOMIC_RELEASE);
		if (s->vpu.va) {
			baldur_iris_vpu_irq_enable(&s->vpuIo, false);
		}
		(void)armcpu_spi_mask(BALDUR_VIDEO_INTID, true);
	} else if (!s->nativeMode) {
		/* Stage 1 polling loop unmasks SPI explicitly on each pass. */
		(void)armcpu_spi_mask(BALDUR_VIDEO_INTID, true);
	} else {
		/* Stage 2 event-driven mode: clear already de-asserted level-high SPI 174.
		 * Guard against stuck-line storms (>99,900/100,000 unhandled in 100 ms). */
		const bool handled = (st & (1u << 2)) != 0u;
		if (s->storm.note(handled, mach_absolute_time(), s->ticks100ms)) {
			__atomic_store_n(&s->irqStormed, 1u, __ATOMIC_RELEASE);
			if (s->vpu.va) {
				baldur_iris_vpu_irq_enable(&s->vpuIo, false);
			}
			(void)armcpu_spi_mask(BALDUR_VIDEO_INTID, true);
		}
	}

	__atomic_fetch_add(&s->irqCount, 1ull, __ATOMIC_RELAXED);
	__atomic_store_n(&s->irqPending, 1u, __ATOMIC_RELEASE);
	__atomic_add_fetch(&s->eventGen, 1u, __ATOMIC_SEQ_CST);
	if (s->eventLock) {
		IOLockWakeup(s->eventLock, &s->eventGen, false);
	}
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

/* Per-bank TLBIASID + TLBSYNC for runtime nG=1 updates (never touches other SMMU banks or global SCR0). */
bool smmuTlbSync(const MmioWin &smmu, uint32_t cb, uint32_t asid) {
	wr32(smmu, cb + 0x610u, asid);        /* TLBIASID */
	wr32(smmu, cb + 0x7f0u, 0xffffffffu); /* TLBSYNC */
	for (unsigned i = 0u; i < 5000u; ++i) {
		if ((rd32(smmu, cb + 0x7f4u) & 1u) == 0u) {
			return true;
		}
		IODelay(1u);
	}
	return false;
}

/* Context-bank TLBIALL + TLBSYNC for setup/teardown (flushes all ASIDs & global entries). */
bool smmuTlbSyncAll(const MmioWin &smmu, uint32_t cb) {
	wr32(smmu, cb + 0x618u, 0xffffffffu); /* TLBIALL (non-zero for Qualcomm trapped MMIO) */
	wr32(smmu, cb + 0x7f0u, 0xffffffffu); /* TLBSYNC */
	for (unsigned i = 0u; i < 10000u; ++i) {
		if ((rd32(smmu, cb + 0x7f4u) & 1u) == 0u) {
			return true;
		}
		IODelay(1u);
	}
	return false;
}

/* Global non-secure TLB invalidation (GR0 TLBIALLNSNH + sTLBGSYNC) after route publication or teardown.
 * Caller MUST hold AppsSmmuLock. */
bool smmuGlobalSync(const MmioWin &smmu) {
	wr32(smmu, 0x68u, 0xffffffffu); /* GR0 TLBIALLNSNH */
	wr32(smmu, 0x70u, 0xffffffffu); /* GR0 sTLBGSYNC */
	for (unsigned i = 0u; i < 10000u; ++i) {
		if ((rd32(smmu, 0x74u) & 1u) == 0u) { /* GR0 sTLBGSTATUS.GSACTIVE */
			return true;
		}
		IODelay(1u);
	}
	return false;
}

bool smmuBankSync(VideoState *s) {
	if (!s || !s->smmuActive || !s->smmu.va) return false;
	const uint32_t cb = (s->smmuPages + s->smmuBank) << s->smmuShift;
	return smmuTlbSync(s->smmu, cb, s->smmuAsid);
}

uint32_t smmuBankFsr(VideoState *s) {
	if (!s || !s->smmuActive || !s->smmu.va) return 0u;
	const uint32_t cb = (s->smmuPages + s->smmuBank) << s->smmuShift;
	return rd32(s->smmu, cb + 0x58u) & kSmmuFsrFault;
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

bool unrouteWrittenSmrsLocked(VideoState *s) {
	bool ok = true;
	bool cleared[BALDUR_VIDEO_SID_COUNT] = {};
	const unsigned count = s->smmuWrittenCount <= BALDUR_VIDEO_SID_COUNT
		? s->smmuWrittenCount : BALDUR_VIDEO_SID_COUNT;
	for (unsigned k = count; k-- > 0u;) {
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
			wr32(s->smmu, 0xc00u + 4u * sl, 0u);
			dsbSy();
			wr32(s->smmu, 0x800u + 4u * sl, 0u);
		} else {
			wr32(s->smmu, 0x800u + 4u * sl, 0u);
			dsbSy();
			wr32(s->smmu, 0xc00u + 4u * sl, 0u);
		}
		if (rd32(s->smmu, 0x800u + 4u * sl) != 0u || rd32(s->smmu, 0xc00u + 4u * sl) != 0u) {
			ok = false;
		} else {
			cleared[k] = true;
		}
	}
	unsigned keep = 0u;
	for (unsigned k = 0u; k < count; ++k) {
		if (!cleared[k]) {
			if (keep != k) {
				s->smmuSlots[keep] = s->smmuSlots[k];
				s->smmuWrittenSmr[keep] = s->smmuWrittenSmr[k];
				s->smmuWrittenS2cr[keep] = s->smmuWrittenS2cr[k];
			}
			++keep;
		}
	}
	s->smmuWrittenCount = keep;
	return ok;
}

bool allowDiagLogLocked(VideoState *s) {
	if (!s) return true;
	const uint64_t now = nowUs();
	if (s->diagLogCount < 20u || now < s->lastDiagLogUs || now - s->lastDiagLogUs >= 2000000ull) {
		s->lastDiagLogUs = now;
		++s->diagLogCount;
		return true;
	}
	return false;
}

bool checkDescriptorPagesWithinLimit(IOBufferMemoryDescriptor *desc, uint64_t bytes, uint64_t paLimit,
                                     uint64_t *outBadPa, bool *outAboveLimit) {
	if (outBadPa) *outBadPa = 0ull;
	if (outAboveLimit) *outAboveLimit = false;
	if (!desc || !bytes || (bytes & 4095ull)) return false;
	for (uint64_t off = 0ull; off < bytes;) {
		IOByteCount seg = 0;
		const addr64_t pa = desc->getPhysicalSegment(static_cast<IOByteCount>(off), &seg, kIOMemoryMapperNone);
		const uint64_t rem = bytes - off;
		const uint64_t seg64 = static_cast<uint64_t>(seg);
		const uint64_t run = (seg64 < rem ? seg64 : rem) & ~4095ull;
		if (!pa || (pa & 4095ull) || run < 4096ull) {
			if (outBadPa) *outBadPa = pa;
			return false;
		}
		if (pa >= paLimit || run > paLimit - pa) {
			if (outBadPa) *outBadPa = pa;
			if (outAboveLimit) *outAboveLimit = true;
			return false;
		}
		off += run;
	}
	return true;
}

/* Allocate a DMA-capable IOBufferMemoryDescriptor whose pages all lie strictly below paLimit.
 * When paLimit >= 64 GiB (1ULL << 36, covering all 16 GiB RAM on SM8850P), prefer
 * inTaskWithOptions() so XNU allocates regular non-contiguous 4 KiB pages instead of routing
 * through IOKernelAllocateWithPhysicalRestrict -> kmem_alloc_contig. Fall back to
 * inTaskWithPhysicalMask() only when paLimit < 64 GiB or a page >= paLimit is observed. */
bool allocDmaBuffer(uint64_t bytes, uint64_t paLimit, IOBufferMemoryDescriptor **outMem,
                    bool *outUsedMask, uint64_t *outBadPa, const char **outFailStep) {
	if (outMem) *outMem = nullptr;
	if (outUsedMask) *outUsedMask = false;
	if (outBadPa) *outBadPa = 0ull;
	if (outFailStep) *outFailStep = "arg";
	if (!bytes || (bytes & 4095ull) || paLimit < (1ULL << 32) || !outMem) return false;

	if (paLimit >= (1ULL << 36)) {
		IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithOptions(
			kernel_task, static_cast<IOOptionBits>(kIODirectionInOut), bytes, 4096u);
		if (!desc) {
			if (outFailStep) *outFailStep = "iobmd_alloc";
			return false;
		}
		if (desc->prepare() != kIOReturnSuccess) {
			desc->release();
			if (outFailStep) *outFailStep = "iobmd_prepare";
			return false;
		}
		if (!desc->getBytesNoCopy()) {
			desc->complete();
			desc->release();
			if (outFailStep) *outFailStep = "iobmd_va";
			return false;
		}
		bool aboveLimit = false;
		if (checkDescriptorPagesWithinLimit(desc, bytes, paLimit, outBadPa, &aboveLimit)) {
			*outMem = desc;
			if (outUsedMask) *outUsedMask = false;
			if (outFailStep) *outFailStep = "ok";
			return true;
		}
		desc->complete();
		desc->release();
		if (!aboveLimit) {
			if (outFailStep) *outFailStep = "valid_pa";
			return false;
		}
	}

	/* Fallback path: paLimit < 64 GiB or a page >= paLimit was encountered. */
	const uint64_t physMask = (paLimit - 1ULL) & ~static_cast<uint64_t>(PAGE_MASK);
	IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
		kernel_task, static_cast<IOOptionBits>(kIODirectionInOut), bytes, physMask);
	if (!desc) {
		if (outFailStep) *outFailStep = "iobmd_mask_alloc";
		return false;
	}
	if (desc->prepare() != kIOReturnSuccess) {
		desc->release();
		if (outFailStep) *outFailStep = "iobmd_mask_prepare";
		return false;
	}
	if (!desc->getBytesNoCopy()) {
		desc->complete();
		desc->release();
		if (outFailStep) *outFailStep = "iobmd_mask_va";
		return false;
	}
	bool aboveLimit = false;
	if (!checkDescriptorPagesWithinLimit(desc, bytes, paLimit, outBadPa, &aboveLimit)) {
		desc->complete();
		desc->release();
		if (outFailStep) *outFailStep = "valid_pa_mask";
		return false;
	}
	*outMem = desc;
	if (outUsedMask) *outUsedMask = true;
	if (outFailStep) *outFailStep = "ok";
	return true;
}

/* Allocate a session-arena chunk backed by pageable VM pages (kIOMemoryPageable) so large
 * 1080p/4K decoder arenas (100-350 MiB) draw directly from all 16 GiB RAM instead of hitting
 * XNU's small wired KHEAP_DATA_BUFFERS soft limit (~100 MiB). Matches GpuMemory::create().
 * DMA-only buffers (!needsCpu) stay completely unmapped in kernel VA (inTask=nullptr); CPU-visible
 * buffers (Bitstream/Raw) map on demand via desc->map() after prepare(). */
bool allocArenaBuffer(uint64_t bytes, uint64_t paLimit, bool needsCpu,
                      IOBufferMemoryDescriptor **outMem, IOMemoryMap **outMap,
                      uint8_t **outVa, bool *outUsedMask, uint64_t *outBadPa,
                      const char **outFailStep) {
	if (outMem) *outMem = nullptr;
	if (outMap) *outMap = nullptr;
	if (outVa) *outVa = nullptr;
	if (outUsedMask) *outUsedMask = false;
	if (outBadPa) *outBadPa = 0ull;
	if (outFailStep) *outFailStep = "arg";
	if (!bytes || (bytes & 4095ull) || paLimit < (1ULL << 32) || !outMem || !outMap || !outVa) return false;

	if (paLimit >= (1ULL << 36)) {
		const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
		                          static_cast<IOOptionBits>(kIOMemoryMapperNone) |
		                          static_cast<IOOptionBits>(kIOMemoryPageable);
		IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithOptions(
			nullptr, opts, bytes, 4096u);
		if (!desc) {
			if (outFailStep) *outFailStep = "iobmd_pageable_alloc";
			return false;
		}
		if (desc->prepare(kIODirectionNone) != kIOReturnSuccess) {
			desc->release();
			if (outFailStep) *outFailStep = "iobmd_pageable_prepare";
			return false;
		}
		bool aboveLimit = false;
		if (checkDescriptorPagesWithinLimit(desc, bytes, paLimit, outBadPa, &aboveLimit)) {
			IOMemoryMap *map = nullptr;
			uint8_t *va = nullptr;
			if (needsCpu) {
				map = desc->map();
				va = map ? reinterpret_cast<uint8_t *>(map->getVirtualAddress()) : nullptr;
				if (!map || !va) {
					if (map) map->release();
					desc->complete(kIODirectionNone);
					desc->release();
					if (outFailStep) *outFailStep = "iobmd_pageable_map";
					return false;
				}
			}
			*outMem = desc;
			*outMap = map;
			*outVa = va;
			if (outUsedMask) *outUsedMask = false;
			if (outFailStep) *outFailStep = "ok";
			return true;
		}
		desc->complete(kIODirectionNone);
		desc->release();
		if (!aboveLimit) {
			if (outFailStep) *outFailStep = "valid_pa_pageable";
			return false;
		}
	}

	/* Fallback for paLimit < 64 GiB or a page >= paLimit. */
	IOBufferMemoryDescriptor *desc = nullptr;
	if (!allocDmaBuffer(bytes, paLimit, &desc, outUsedMask, outBadPa, outFailStep)) {
		return false;
	}
	uint8_t *va = static_cast<uint8_t *>(desc->getBytesNoCopy());
	if (!va) {
		desc->complete();
		desc->release();
		if (outFailStep) *outFailStep = "iobmd_fallback_va";
		return false;
	}
	memset(va, 0, bytes);
	*outMem = desc;
	*outMap = nullptr;
	*outVa = needsCpu ? va : nullptr;
	return true;
}

/* Gunyah-safe SM8850P APPS SMMU Stage-1 setup for the 4 non-secure video SIDs.
 * NEVER writes SCR0; rejects ANY pre-existing match (EBUSY); never touches slot 0 or banks-1.
 * fullPool=false allocates 4 pages (UC-only Stage 1); fullPool=true allocates 1284 non-contiguous
 * 4 KiB table pages covering [0x40000000, 0xe0000000) for zero-copy + per-session arenas. */
int setupVideoSmmu(VideoState *s, bool fullPool) {
	if (s->smmuActive) {
		return 0;
	}
	if (loadQuarantineReason(s) != 0 || s->ptDesc || s->ucDesc) {
		if (s->ptDesc || s->ucDesc) {
			setQuarantineReason(s, kErrSmmu);
		}
		WUJI_LOG("BALDUR VPU: refusing SMMU setup while quarantined or retaining descriptors (q=%d pt=%u uc=%u)\n",
		         loadQuarantineReason(s), s->ptDesc ? 1u : 0u, s->ucDesc ? 1u : 0u);
		return EBUSY;
	}
	if (!s->smmuPool) {
		s->smmuPool = static_cast<vsmmu::Pool *>(IOMallocZeroData(sizeof(vsmmu::Pool)));
		if (!s->smmuPool) return ENOMEM;
	}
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
	const uint32_t iasBits = smmuOasBits(iasCode);
	const uint32_t oasBits = smmuOasBits(oasCode);
	if (!oasBits) {
		WUJI_LOG("BALDUR VPU: smmu unsupported OAS id2=%#x ias=%u(%u) oas=%u(%u)\n",
		         id2, iasCode, iasBits, oasCode, oasBits);
		return ENOTSUP;
	}
	/* Physical address limit and Stage-1 TCR2.PASize are governed by IDR2.OAS, NOT IAS. */
	const uint32_t psCode = oasCode;
	const uint64_t paLimit = 1ULL << oasBits;
	s->smmuPaLimit = paLimit;
	WUJI_LOG("BALDUR VPU: SMMU id2=%#x ias=%u(%u-bit) oas=%u(%u-bit) paLimit=%#llx\n",
	         id2, iasCode, iasBits, oasCode, oasBits, static_cast<unsigned long long>(paLimit));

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
		if (!usedBank[i]) continue;
		const uint32_t cbar = rd32(s->smmu, gr1 + 4u * i);
		if (((cbar >> 16) & 3u) == 3u && ((cbar >> 8) & 0xffu) < banks) {
			usedBank[(cbar >> 8) & 0xffu] = true;
		}
	}

	uint32_t bank = 0xffffffffu;
	if (banks > s2 + 1u) {
		for (uint32_t i = banks - 1u; i-- > s2;) {
			if (i == 0u || usedBank[i]) continue;
			const uint32_t cb = (pages + i) << shift;
			if ((rd32(s->smmu, cb) & 1u) != 0u) continue;
			if ((rd32(s->smmu, cb + 0x58u) & kSmmuFsrFault) == 0u) {
				bank = i;
				break;
			}
		}
	}
	if (bank == 0xffffffffu) {
		return ENOSPC;
	}

	/* Allocate dynamic non-contiguous 4 KiB page-table pages (avoids physical fragmentation). */
	const unsigned poolPages = fullPool ? vsmmu::kMaxPoolTablePages : vsmmu::kMinUcTablePages;
	const uint64_t ptBytes = static_cast<uint64_t>(poolPages) * 4096ull;
	bool ptUsedMask = false;
	uint64_t ptBadPa = 0ull;
	const char *ptStep = nullptr;
	if (!allocDmaBuffer(ptBytes, paLimit, &s->ptDesc, &ptUsedMask, &ptBadPa, &ptStep)) {
		WUJI_LOG("BALDUR VPU: ptDesc alloc failed step=%s bytes=%llu badPa=%#llx paLimit=%#llx\n",
		         ptStep ? ptStep : "?", static_cast<unsigned long long>(ptBytes),
		         static_cast<unsigned long long>(ptBadPa), static_cast<unsigned long long>(paLimit));
		return ENOMEM;
	}
	uint8_t *ptBaseVa = static_cast<uint8_t *>(s->ptDesc->getBytesNoCopy());
	memset(ptBaseVa, 0, ptBytes);

	uint64_t **ptVas = static_cast<uint64_t **>(IOMallocZeroData(poolPages * sizeof(uint64_t *)));
	uint64_t *ptPas = static_cast<uint64_t *>(IOMallocZeroData(poolPages * sizeof(uint64_t)));
	if (!ptVas || !ptPas) {
		if (ptVas) IOFreeData(ptVas, poolPages * sizeof(uint64_t *));
		if (ptPas) IOFreeData(ptPas, poolPages * sizeof(uint64_t));
		s->ptDesc->complete(); s->ptDesc->release(); s->ptDesc = nullptr;
		return ENOMEM;
	}
	bool ptOk = true;
	for (unsigned p = 0u; p < poolPages; ++p) {
		IOByteCount segLen = 0;
		const addr64_t pa = s->ptDesc->getPhysicalSegment(static_cast<IOByteCount>(p) * 4096u, &segLen, kIOMemoryMapperNone);
		if (segLen < 4096u || !vsmmu::Pool::validPa(pa, paLimit)) {
			ptOk = false;
			break;
		}
		ptVas[p] = reinterpret_cast<uint64_t *>(ptBaseVa + static_cast<size_t>(p) * 4096u);
		ptPas[p] = pa;
	}
	const bool poolInitOk = ptOk && s->smmuPool->initPages(ptVas, ptPas, poolPages, paLimit);
	IOFreeData(ptVas, poolPages * sizeof(uint64_t *));
	IOFreeData(ptPas, poolPages * sizeof(uint64_t));
	if (!poolInitOk) {
		s->ptDesc->complete(); s->ptDesc->release(); s->ptDesc = nullptr;
		s->ptRootPa = 0ull;
		return EFAULT;
	}
	s->ptRootPa = s->smmuPool->rootPa();

	/* Allocate UC region + 1 trailing zeroed 4 KiB scratch page for [0x302000, 0x400000). */
	const uint64_t ucAllocBytes = static_cast<uint64_t>(BALDUR_HFI_UC_BACKED_BYTES) + 4096ull;
	bool ucUsedMask = false;
	uint64_t ucBadPa = 0ull;
	const char *ucStep = nullptr;
	if (!allocDmaBuffer(ucAllocBytes, paLimit, &s->ucDesc, &ucUsedMask, &ucBadPa, &ucStep)) {
		WUJI_LOG("BALDUR VPU: ucDesc alloc failed step=%s bytes=%llu badPa=%#llx paLimit=%#llx\n",
		         ucStep ? ucStep : "?", static_cast<unsigned long long>(ucAllocBytes),
		         static_cast<unsigned long long>(ucBadPa), static_cast<unsigned long long>(paLimit));
		s->ptDesc->complete(); s->ptDesc->release(); s->ptDesc = nullptr;
		s->ptRootPa = 0ull;
		return ENOMEM;
	}
	void *ucVa = s->ucDesc->getBytesNoCopy();
	memset(ucVa, 0, ucAllocBytes);

	uint64_t *ucPas = static_cast<uint64_t *>(IOMallocZeroData(vsmmu::kUcPages * sizeof(uint64_t)));
	if (!ucPas) {
		s->ucDesc->complete(); s->ucDesc->release(); s->ucDesc = nullptr;
		s->ptDesc->complete(); s->ptDesc->release(); s->ptDesc = nullptr;
		s->ptRootPa = 0ull;
		return ENOMEM;
	}
	bool ucOk = true;
	for (unsigned p = 0u; p < vsmmu::kUcPages; ++p) {
		IOByteCount segLen = 0;
		const addr64_t pa = s->ucDesc->getPhysicalSegment(static_cast<IOByteCount>(p) * 4096u, &segLen, kIOMemoryMapperNone);
		if (segLen < 4096u || !vsmmu::Pool::validPa(pa, paLimit)) {
			ucOk = false;
			break;
		}
		ucPas[p] = pa;
	}
	IOByteCount scrLen = 0;
	const addr64_t scratchPa = s->ucDesc->getPhysicalSegment(BALDUR_HFI_UC_BACKED_BYTES, &scrLen, kIOMemoryMapperNone);
	if (scrLen < 4096u || !vsmmu::Pool::validPa(scratchPa, paLimit)) {
		ucOk = false;
	}
	const bool mapUcOk = ucOk && s->smmuPool->mapUcRegion(ucPas, vsmmu::kUcPages, scratchPa,
	                                                      [](const void *p, size_t n) { cleanToPoc(p, n); });
	IOFreeData(ucPas, vsmmu::kUcPages * sizeof(uint64_t));
	if (!mapUcOk) {
		s->ucDesc->complete(); s->ucDesc->release(); s->ucDesc = nullptr;
		s->ptDesc->complete(); s->ptDesc->release(); s->ptDesc = nullptr;
		s->ptRootPa = 0ull;
		return EFAULT;
	}
	cleanToPoc(s->smmuPool->rootVa(), 4096u);
	cleanToPoc(ucVa, ucAllocBytes);

	const uint32_t asid = 0xfc00u + (bank & 0xffu);
	const uint32_t cb = (pages + bank) << shift;
	wr32(s->smmu, cb, 0u);
	if ((rd32(s->smmu, cb) & 1u) != 0u) {
		s->ucDesc->complete(); s->ucDesc->release(); s->ucDesc = nullptr;
		s->ptDesc->complete(); s->ptDesc->release(); s->ptDesc = nullptr;
		s->ptRootPa = 0ull;
		return EIO;
	}
	const uint32_t tcr2Old = rd32(s->smmu, cb + 0x10u);
	const uint32_t tcr2Want = (tcr2Old & ~kSmmuTcr2Crit) | 0x38010u | (psCode & 7u);
	const uint64_t ttbr0Want = s->ptRootPa | (static_cast<uint64_t>(asid) << 48);
	const uint64_t ttbr1Want = static_cast<uint64_t>(asid) << 48;

	wr32(s->smmu, gr1 + 0x800u + 4u * bank, 1u);
	wr32(s->smmu, gr1 + 4u * bank, kSmmuCbarS1);
	wr32(s->smmu, cb + 0x10u, tcr2Want);
	wr32(s->smmu, cb + 0x30u, kSmmuTcrS1);
	wr64(s->smmu, cb + 0x20u, ttbr0Want);
	wr64(s->smmu, cb + 0x28u, ttbr1Want);
	wr32(s->smmu, cb + 0x38u, 0xffu); /* MAIR0 idx 0 = Normal WB-RWA */
	wr32(s->smmu, cb + 0x3cu, 0u);
	wr32(s->smmu, cb + 0x34u, 0u);
	if (!smmuTlbSyncAll(s->smmu, cb)) {
		s->ucDesc->complete(); s->ucDesc->release(); s->ucDesc = nullptr;
		s->ptDesc->complete(); s->ptDesc->release(); s->ptDesc = nullptr;
		s->ptRootPa = 0ull;
		return ETIMEDOUT;
	}
	wr32(s->smmu, cb, kSmmuSctlrS1);

	/* Readback verification of every programmed context bank register (catches silent Gunyah traps). */
	const uint32_t rbCba2r = rd32(s->smmu, gr1 + 0x800u + 4u * bank);
	const uint32_t rbCbar = rd32(s->smmu, gr1 + 4u * bank);
	const uint32_t rbTcr2 = rd32(s->smmu, cb + 0x10u);
	const uint32_t rbTcr = rd32(s->smmu, cb + 0x30u);
	const uint32_t rbTtbr0Lo = rd32(s->smmu, cb + 0x20u);
	const uint32_t rbTtbr0Hi = rd32(s->smmu, cb + 0x24u);
	const uint32_t rbTtbr1Lo = rd32(s->smmu, cb + 0x28u);
	const uint32_t rbTtbr1Hi = rd32(s->smmu, cb + 0x2cu);
	const uint32_t rbMair0 = rd32(s->smmu, cb + 0x38u);
	const uint32_t rbMair1 = rd32(s->smmu, cb + 0x3cu);
	const uint32_t rbCtxIdr = rd32(s->smmu, cb + 0x34u);
	const uint32_t rbSctlr = rd32(s->smmu, cb);

	const bool cbVerified =
		(rbCba2r == 1u) &&
		((rbCbar & 0x3ffffu) == kSmmuCbarS1) &&
		((rbTcr2 & kSmmuTcr2Crit) == (tcr2Want & kSmmuTcr2Crit)) &&
		(rbTcr == kSmmuTcrS1) &&
		(rbTtbr0Lo == static_cast<uint32_t>(ttbr0Want)) &&
		(rbTtbr0Hi == static_cast<uint32_t>(ttbr0Want >> 32)) &&
		(rbTtbr1Lo == 0u) &&
		(rbTtbr1Hi == static_cast<uint32_t>(ttbr1Want >> 32)) &&
		(rbMair0 == 0xffu) &&
		(rbMair1 == 0u) &&
		(rbCtxIdr == 0u) &&
		((rbSctlr & kSmmuSctlrS1) == kSmmuSctlrS1);

	if (!cbVerified) {
		WUJI_LOG("BALDUR VPU: SMMU CB %u readback FAIL cba2r=%#x cbar=%#x tcr2=%#x tcr=%#x ttbr0=%#x:%#x ttbr1=%#x:%#x mair=%#x:%#x ctx=%#x sctlr=%#x\n",
		         bank, rbCba2r, rbCbar, rbTcr2, rbTcr, rbTtbr0Hi, rbTtbr0Lo,
		         rbTtbr1Hi, rbTtbr1Lo, rbMair0, rbMair1, rbCtxIdr, rbSctlr);
		wr32(s->smmu, cb, 0u);
		const bool cbOff = (rd32(s->smmu, cb) & 1u) == 0u;
		const bool cbSynced = smmuTlbSyncAll(s->smmu, cb);
		if (cbOff && cbSynced) {
			s->ucDesc->complete(); s->ucDesc->release(); s->ucDesc = nullptr;
			s->ptDesc->complete(); s->ptDesc->release(); s->ptDesc = nullptr;
			s->ptRootPa = 0ull;
		} else {
			s->smmuBank = bank;
			s->smmuAsid = asid;
			s->smmuPages = pages;
			s->smmuShift = shift;
			s->smmuExids = exids;
			s->smmuWrittenCount = 0u;
			setQuarantineReason(s, kErrSmmu);
			WUJI_LOG("BALDUR VPU: SMMU CB %u rollback unconfirmed (cbOff=%u cbSynced=%u); quarantining and retaining PT/UC\n",
			         bank, cbOff ? 1u : 0u, cbSynced ? 1u : 0u);
		}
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

	const bool sentinelOk = (rd32(s->smmu, 0x800u) == ufsSmr0 && rd32(s->smmu, 0xc00u) == ufsS2cr0);
	const bool globalSyncOk = routeOk && sentinelOk && smmuGlobalSync(s->smmu);

	if (!routeOk || !sentinelOk || !globalSyncOk) {
		WUJI_LOG("BALDUR VPU: SMMU route/sentinel/sync failed (route=%u sentinel=%u sync=%u); rolling back\n",
		         routeOk ? 1u : 0u, sentinelOk ? 1u : 0u, globalSyncOk ? 1u : 0u);
		const bool unrouted = unrouteWrittenSmrsLocked(s);
		wr32(s->smmu, cb, 0u);
		const bool cbOff = (rd32(s->smmu, cb) & 1u) == 0u;
		const bool cbSynced = smmuTlbSyncAll(s->smmu, cb);
		const bool rollGlobalOk = smmuGlobalSync(s->smmu);
		if (unrouted && cbOff && cbSynced && rollGlobalOk) {
			s->ucDesc->complete(); s->ucDesc->release(); s->ucDesc = nullptr;
			s->ptDesc->complete(); s->ptDesc->release(); s->ptDesc = nullptr;
			s->ptRootPa = 0ull;
		} else {
			setQuarantineReason(s, kErrSmmu);
			WUJI_LOG("BALDUR VPU: SMMU route rollback unconfirmed (unrouted=%u cbOff=%u cbSynced=%u globSync=%u); quarantining and retaining PT/UC\n",
			         unrouted ? 1u : 0u, cbOff ? 1u : 0u, cbSynced ? 1u : 0u, rollGlobalOk ? 1u : 0u);
		}
		return EIO;
	}

	s->smmuActive = true;
	s->bridge->mem.uc = static_cast<volatile uint32_t *>(ucVa);
	s->bridge->mem.iova = BALDUR_VIDEO_IOVA_BASE;

	WUJI_LOG("BALDUR VPU: SMMU S1 bank=%u asid=%#x slots=[%u,%u,%u,%u] pool=%u pages tcr=%#x tcr2=%#x mask=%u/%u uc_iova=%#x\n",
	         bank, asid, slots[0], slots[1], slots[2], slots[3], poolPages,
	         kSmmuTcrS1, rbTcr2, ptUsedMask ? 1u : 0u, ucUsedMask ? 1u : 0u, BALDUR_VIDEO_IOVA_BASE);
	return 0;
}

bool teardownVideoSmmu(VideoState *s, bool hwStopped) {
	if (!s->smmuActive) {
		return !s->ptDesc && !s->ucDesc;
	}
	bool isolated = false;
	if (hwStopped && s->smmu.va) {
		AppsSmmuLock lock;
		if (lock.ready()) {
			const bool unrouted = unrouteWrittenSmrsLocked(s);
			const uint32_t cb = (s->smmuPages + s->smmuBank) << s->smmuShift;
			wr32(s->smmu, cb, 0u);
			const bool cbOff = (rd32(s->smmu, cb) & 1u) == 0u;
			const bool cbSynced = smmuTlbSyncAll(s->smmu, cb);
			const bool globSynced = smmuGlobalSync(s->smmu);
			isolated = unrouted && cbOff && cbSynced && globSynced;
		}
	}
	if (!isolated) {
		setQuarantineReason(s, kErrSmmu);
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
	s->ptRootPa = 0ull;
	if (s->bridge) {
		s->bridge->mem.uc = nullptr;
	}
	return true;
}

void drainDebugQueue(VideoState *s, uint32_t *scratch, uint32_t cap) {
	if (!s || !s->bridge || !s->bridge->mem.uc) return;
	uint32_t bytes = 0u;
	char line[128];
	for (unsigned n = 0u; n < 32u; ++n) {
		if (hfi::read(s->bridge->mem, hfi::kDbgq, scratch, cap, &bytes, [] { dsbSy(); }) != 0) {
			break;
		}
		if (hfi::debugText(scratch, bytes, line, sizeof(line)) && line[0]) {
			WUJI_LOG("BALDUR VPU DBG: %s\n", line);
		}
	}
}

void readSfr(VideoState *s) {
	if (!s || !s->bridge || !s->bridge->mem.uc) return;
	hfi::sfrText(s->bridge->mem, s->sfr, sizeof(s->sfr));
}

/* CoreBridge method implementations */
int CoreBridge::send(uint32_t bytes, const char *) {
	if (!vs || !mem.uc || !vs->vpu.va) return kErrHfi;
	const int rc = hfi::write(mem, hfi::kCmdq, tx, bytes, [] { dsbSy(); });
	if (rc != 0) return kErrHfi;
	baldur_iris_vpu_raise(&vs->vpuIo);
	return kOk;
}

void CoreBridge::drainDebug() {
	if (vs) drainDebugQueue(vs, rx, sizeof(rx));
}

uint32_t CoreBridge::readWrapperIntrStatus() {
	if (!vs || !vs->vpu.va || !vs->cc.controller_on) return 0u;
	uint32_t st = rd32(vs->vpu, kWrapperIntrStat);
	if (__atomic_load_n(&vs->wdFault, __ATOMIC_ACQUIRE)) st |= (1u << 3);
	return st;
}

uint32_t CoreBridge::checkSmmuFault() {
	return smmuBankFsr(vs);
}

bool powerDownAll(VideoState *s) {
	bool ok = closeIrqGateAndDrain(s);

	if (s->pasLoaded) {
		const int prc = videoScm(s, BALDUR_SCM_SVC_PIL, BALDUR_SCM_PAS_SHUTDOWN, 1u, BALDUR_VIDEO_PAS_ID, 0, 0, 0);
		if (prc != 0) {
			WUJI_LOG("BALDUR VPU: PAS_SHUTDOWN(9) failed rc=%d x0=%#llx x1=%#llx\n",
			         prc, static_cast<unsigned long long>(s->lastScmX0),
			         static_cast<unsigned long long>(s->lastScmX1));
			ok = false;
		} else {
			s->pasLoaded = false;
		}
	}

	if (s->cc.hardware_on) {
		(void)baldur_video_cc_hardware_mode(&s->ccIo, &s->cc, false);
		if (s->cc.apv_on) {
			if (!baldur_iris_vpu_power_off_apv(&s->vpuIo)) ok = false;
			if (!baldur_video_cc_apv_off(&s->ccIo, &s->cc)) ok = false;
		}
		if (!baldur_iris_vpu_power_off_hw(&s->vpuIo)) ok = false;
		if (!baldur_video_cc_hardware_off(&s->ccIo, &s->cc)) ok = false;
	}

	if (s->cc.controller_on) {
		if (!baldur_iris_vpu_power_off_ctrl(&s->vpuIo)) ok = false;
		if (!baldur_video_cc_controller_off(&s->ccIo, &s->cc)) ok = false;
	}

	if (!baldur_video_cc_unconfigure(&s->ccIo, &s->cc)) ok = false;
	if (!videoRpmhUnvote(s)) ok = false;
	s->coreUp = false;
	return ok;
}

void unmapAllWindows(VideoState *s) {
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

/* Bring up VPU 4.0 core through HFI SYS_INIT + IMAGE_VERSION + INTRA_FRAME_PC (used by Stage 2 on-demand).
 * Caller holds s->coreLock. */
int ensureCoreUpLocked(VideoState *s) {
	if (const int32_t q = loadQuarantineReason(s)) return q;
	if (s->coreUp) return kOk;

	if (!mapWin(s->gcc, BALDUR_GCC_VIDEO_BASE, BALDUR_GCC_VIDEO_SIZE) ||
	    !mapWin(s->smmu, BALDUR_VIDEO_SMMU_BASE, BALDUR_VIDEO_SMMU_SIZE) ||
	    !mapWin(s->videocc, BALDUR_VIDEO_CC_BASE, BALDUR_VIDEO_CC_SIZE) ||
	    !mapWin(s->vpu, BALDUR_VPU_BASE, BALDUR_VPU_SIZE)) {
		s->stage = -2;
		s->err = ENOMEM;
		publishSnap(s);
		return kErrNoMemory;
	}
	s->ccIo = { s, ccReadCb, ccWriteCb, delayUsCb };
	s->vpuIo = { s, vpuReadCb, vpuWriteCb, delayUsCb };

	if (wuji_audio_files_ready(10u) != 0 || !checkFirmwarePresent()) {
		s->stage = -3;
		s->err = ENOENT;
		publishSnap(s);
		WUJI_LOG("BALDUR VPU: firmware %s/%s unavailable\n", kFwDir, kFwName);
		return kErrFwFile;
	}

	const int smmuRc = setupVideoSmmu(s, true);
	if (smmuRc != 0) {
		s->stage = -4;
		s->err = smmuRc;
		publishSnap(s);
		WUJI_LOG("BALDUR VPU: full-pool SMMU setup failed rc=%d\n", smmuRc);
		return kErrSmmu;
	}
	hfi::initQueues(s->bridge->mem);
	dsbSy();

	int rc = videoRpmhVote(s);
	if (rc) {
		s->stage = -2;
		s->err = rc;
		if (!teardownVideoSmmu(s, true)) setQuarantineReason(s, kErrSmmu);
		publishSnap(s);
		const int32_t q = loadQuarantineReason(s);
		return q ? q : kErrRpmh;
	}
	if (!baldur_video_cc_configure(&s->ccIo, &s->cc) ||
	    !baldur_video_cc_controller_on(&s->ccIo, &s->cc)) {
		s->stage = -2;
		s->err = EIO;
		const bool hwOff = powerDownAll(s);
		if (!teardownVideoSmmu(s, hwOff)) setQuarantineReason(s, kErrSmmu);
		publishSnap(s);
		const int32_t q = loadQuarantineReason(s);
		return q ? q : kErrGdsc;
	}
	s->efuse = rd32(s->vpu, BALDUR_VPU_EFUSE_OFF);
	if (!baldur_video_cc_hardware_on(&s->ccIo, &s->cc, s->efuse)) {
		s->stage = -2;
		s->err = EIO;
		const bool hwOff = powerDownAll(s);
		if (!teardownVideoSmmu(s, hwOff)) setQuarantineReason(s, kErrSmmu);
		publishSnap(s);
		const int32_t q = loadQuarantineReason(s);
		return q ? q : kErrGdsc;
	}
	baldur_iris_vpu_preset(&s->vpuIo);

	rc = wuji_audio_pas_load(kFwDir, kFwBase, BALDUR_VIDEO_PAS_ID,
	                         BALDUR_VIDEO_CARVEOUT_PA, BALDUR_VIDEO_CARVEOUT_SIZE);
	if (rc) {
		s->stage = -3;
		s->err = rc;
		const bool hwOff = powerDownAll(s);
		if (!teardownVideoSmmu(s, hwOff)) setQuarantineReason(s, kErrSmmu);
		publishSnap(s);
		const int32_t q = loadQuarantineReason(s);
		return q ? q : kErrFwImage;
	}
	s->pasLoaded = true;
	if (videoScm(s, BALDUR_SCM_SVC_PIL, BALDUR_SCM_PAS_AUTH_AND_RESET, 1u, BALDUR_VIDEO_PAS_ID, 0, 0, 0) != 0 ||
	    videoScm(s, BALDUR_SCM_SVC_MP, BALDUR_SCM_MP_VIDEO_VAR, 4u,
	             BALDUR_CP_REGION1_ID, 0ULL, BALDUR_CP_REGION1_START, BALDUR_CP_REGION1_SIZE) != 0 ||
	    videoScm(s, BALDUR_SCM_SVC_MP, BALDUR_SCM_MP_VIDEO_VAR, 4u,
	             BALDUR_CP_REGION2_ID, 0ULL, BALDUR_CP_REGION2_START, BALDUR_CP_REGION2_SIZE) != 0) {
		s->stage = -3;
		s->err = EIO;
		const bool hwOff = powerDownAll(s);
		if (!teardownVideoSmmu(s, hwOff)) setQuarantineReason(s, kErrSmmu);
		publishSnap(s);
		const int32_t q = loadQuarantineReason(s);
		return q ? q : kErrScm;
	}

	/* Clear closing bit on IRQ gate before attaching/unmasking SPI 174. */
	__atomic_store_n(&s->irqGate, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&s->wdFault, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&s->irqStormed, 0u, __ATOMIC_RELEASE);
	__atomic_store_n(&s->irqStormLogged, 0u, __ATOMIC_RELEASE);
	s->storm = IrqStorm{};
	nanoseconds_to_absolutetime(100000000ull, &s->ticks100ms);

	if (!s->irqAttached) {
		uint32_t rb = 0u;
		uint64_t rtr = 0u;
		const IOReturn irc = armcpu_spi_attach(BALDUR_VIDEO_INTID, false, vpuIrqHandler, s, &rb, &rtr);
		if (irc == kIOReturnSuccess) {
			s->irqAttached = true;
			baldur_iris_vpu_irq_enable(&s->vpuIo, true);
		} else {
			baldur_iris_vpu_irq_enable(&s->vpuIo, false);
			WUJI_LOG("BALDUR VPU: spi_attach(%u) rc=%#x (poll fallback)\n",
			         BALDUR_VIDEO_INTID, static_cast<unsigned>(irc));
		}
	} else {
		baldur_iris_vpu_irq_enable(&s->vpuIo, true);
		(void)armcpu_spi_mask(BALDUR_VIDEO_INTID, false);
	}

	const int bootRc = baldur_iris_vpu_boot(&s->vpuIo, BALDUR_VIDEO_IOVA_BASE,
	                                        BALDUR_HFI_UC_DECLARED_BYTES,
	                                        BALDUR_VIDEO_IOVA_BASE + BALDUR_HFI_SFR_OFFSET,
	                                        &s->ctrlStatus);
	if (bootRc != 0) {
		readSfr(s);
		s->stage = -4;
		s->err = EIO;
		setQuarantineReason(s, kErrBoot);
		WUJI_LOG("BALDUR VPU: vpu_boot failed rc=%d ctrl=%#x fsr=%#x sfr=%s\n",
		         bootRc, s->ctrlStatus, smmuBankFsr(s), s->sfr[0] ? s->sfr : kNone);
		const bool hwOff = powerDownAll(s);
		(void)teardownVideoSmmu(s, hwOff);
		publishSnap(s);
		return kErrBoot;
	}

	baldur_iris_vpu_prepare_hwmode(&s->vpuIo);
	(void)baldur_video_cc_hardware_mode(&s->ccIo, &s->cc, true);

	const uint32_t initBytes = hfi::sysInit(s->bridge->tx, s->bridge->ids);
	int sendRc = s->bridge->send(initBytes, "SYS_INIT");
	if (sendRc == kOk) {
		const uint32_t verBytes = hfi::imageVersion(s->bridge->tx, s->bridge->ids);
		sendRc = s->bridge->send(verBytes, "IMAGE_VERSION");
	}
	if (sendRc == kOk) {
		const uint32_t ifpcBytes = hfi::interframePowerCollapse(s->bridge->tx, s->bridge->ids);
		sendRc = s->bridge->send(ifpcBytes, "INTRA_FRAME_PC");
	}

	hfi::Reply rep;
	bool protoErr = (sendRc != kOk);
	for (unsigned ms = 0u; ms < 2000u && !protoErr && !(rep.initDone && rep.version); ms += 5u) {
		if (__atomic_load_n(&s->wdFault, __ATOMIC_ACQUIRE)) {
			protoErr = true;
			break;
		}
		for (unsigned drained = 0u; drained < 64u; ++drained) {
			uint32_t rxBytes = 0u;
			const int qrc = hfi::read(s->bridge->mem, hfi::kMsgq, s->bridge->rx, sizeof(s->bridge->rx),
			                          &rxBytes, [] { dsbSy(); });
			if (qrc == 1) break;
			if (qrc < 0 || !hfi::parse(s->bridge->rx, rxBytes, rep) || rep.sysError || rep.initFailed) {
				protoErr = true;
				break;
			}
		}
		drainDebugQueue(s, s->bridge->rx, sizeof(s->bridge->rx));
		if (protoErr || (rep.initDone && rep.version)) break;
		IOSleep(5);
	}

	const uint32_t fsr = smmuBankFsr(s);
	s->initOk = rep.initDone ? 1u : 0u;
	s->verOk = rep.version ? 1u : 0u;
	if (rep.version) {
		memcpy(s->fwVersion, rep.text, sizeof(s->fwVersion));
	}
	if (protoErr || !rep.initDone || !rep.version || fsr != 0u) {
		readSfr(s);
		s->stage = -5;
		s->err = (protoErr || fsr) ? EIO : ETIMEDOUT;
		const int32_t reason = fsr ? kErrFault : (protoErr ? kErrHfi : kErrHfiTimeout);
		setQuarantineReason(s, reason);
		WUJI_LOG("BALDUR VPU: native HFI init FAIL init=%u ver=%u fsr=%#x sfr=%s\n",
		         s->initOk, s->verOk, fsr, s->sfr[0] ? s->sfr : kNone);
		const bool hwOff = powerDownAll(s);
		(void)teardownVideoSmmu(s, hwOff);
		publishSnap(s);
		return loadQuarantineReason(s);
	}

	s->coreUp = true;
	s->stage = 5;
	s->err = 0;
	publishSnap(s);
	WUJI_LOG("BALDUR VPU: VPU 4.0 native core UP (pipes=%u bank=%u fw='%s')\n",
	         caps::kNumVppPipes, s->smmuBank, s->fwVersion);
	return kOk;
}

/* ---- Session arena & zero-copy helpers (caller holds coreLock) ---- */
void freeArenaBacking(ArenaBacking &a) {
	for (unsigned i = 0u; i < a.chunkCount && i < kMaxArenaChunks; ++i) {
		if (a.chunks[i].map) {
			a.chunks[i].map->release();
		}
		if (a.chunks[i].mem) {
			if (a.chunks[i].prepared) a.chunks[i].mem->complete();
			a.chunks[i].mem->release();
		}
	}
	a = ArenaBacking{};
}

bool allocAndMapArenaLocked(VideoState *s, SessionLease &lease, uint32_t codecFourcc,
                            uint32_t width, uint32_t height) {
	const uint32_t span = lease.layout.arenaBytes();
	if (!span || lease.arena.mapped || !s->arenaIova || !s->smmuPool) {
		if (allowDiagLogLocked(s)) {
			WUJI_LOG("BALDUR VPU: arena fail step=precheck codec=%#x %ux%u span=%u mapped=%u\n",
			         codecFourcc, width, height, span, lease.arena.mapped ? 1u : 0u);
		}
		return false;
	}
	const uint32_t iova = s->arenaIova->take(span);
	if (!iova) {
		if (allowDiagLogLocked(s)) {
			WUJI_LOG("BALDUR VPU: arena fail step=iova_take codec=%#x %ux%u span=%u\n",
			         codecFourcc, width, height, span);
		}
		return false;
	}

	const uint64_t batchBytes = static_cast<uint64_t>(kArenaBatchPages) * sizeof(uint64_t);
	uint64_t *batchPas = static_cast<uint64_t *>(IOMallocZeroData(batchBytes));
	if (!batchPas) {
		s->arenaIova->give(iova, span);
		if (allowDiagLogLocked(s)) {
			WUJI_LOG("BALDUR VPU: arena fail step=batch_alloc codec=%#x %ux%u span=%u\n",
			         codecFourcc, width, height, span);
		}
		return false;
	}

	auto cleanFn = [](const void *p, size_t n) { cleanToPoc(p, n); };
	lease.layout.place(iova, nullptr);
	s->smmuPool->unmap(iova, span / 4096u, cleanFn);

	bool ok = true;
	bool anyPteWritten = false;
	uint32_t backedTotal = 0u;
	uint32_t maxChunkBytes = 0u;
	unsigned maskFallbacks = 0u;

	for (unsigned bi = 0u; ok && bi < lease.layout.used; ++bi) {
		auto &b = lease.layout.buf[bi];
		const uint32_t alignedCap = baldurvideo::session::Layout::bufferMappedBytes(b);
		const bool needsCpu = baldurvideo::session::Layout::bufferNeedsCpu(b.type);
		const uint32_t maxStep = needsCpu ? alignedCap : kMaxDmaChunkBytes;

		for (uint32_t done = 0u; ok && done < alignedCap;) {
			uint32_t chunkBytes = alignedCap - done;
			if (chunkBytes > maxStep) chunkBytes = maxStep;
			const unsigned chunkIdx = lease.arena.chunkCount;
			if (chunkIdx >= kMaxArenaChunks) {
				if (allowDiagLogLocked(s)) {
					WUJI_LOG("BALDUR VPU: arena fail step=chunk_cap codec=%#x %ux%u span=%u buf=%u type=%u chunk=%u\n",
					         codecFourcc, width, height, span, bi, b.type, chunkIdx);
				}
				ok = false;
				break;
			}

			IOBufferMemoryDescriptor *mem = nullptr;
			IOMemoryMap *map = nullptr;
			uint8_t *va = nullptr;
			bool usedMask = false;
			uint64_t badPa = 0ull;
			const char *failStep = nullptr;
			if (!allocArenaBuffer(chunkBytes, s->smmuPaLimit, needsCpu, &mem, &map, &va, &usedMask, &badPa, &failStep)) {
				if (allowDiagLogLocked(s)) {
					WUJI_LOG("BALDUR VPU: arena fail step=%s codec=%#x %ux%u span=%u buf=%u type=%u chunk=%u chunkBytes=%u pa=%#llx paLimit=%#llx\n",
					         failStep ? failStep : "alloc", codecFourcc, width, height, span,
					         bi, b.type, chunkIdx, chunkBytes,
					         static_cast<unsigned long long>(badPa),
					         static_cast<unsigned long long>(s->smmuPaLimit));
				}
				ok = false;
				break;
			}

			lease.arena.chunks[chunkIdx] = { mem, map, chunkBytes, true };
			lease.arena.chunkCount = chunkIdx + 1u;
			if (usedMask) ++maskFallbacks;
			if (chunkBytes > maxChunkBytes) maxChunkBytes = chunkBytes;
			backedTotal += chunkBytes;

			if (needsCpu) {
				memset(va, 0, chunkBytes);
				lease.arena.bufMem[bi] = mem;
				b.va = va;
			}

			const unsigned chunkPages = chunkBytes / 4096u;
			for (unsigned pOff = 0u; ok && pOff < chunkPages;) {
				const unsigned batchPages = (chunkPages - pOff > kArenaBatchPages)
					? kArenaBatchPages : (chunkPages - pOff);
				for (unsigned i = 0u; ok && i < batchPages;) {
					IOByteCount seg = 0;
					const uint64_t pa = mem->getPhysicalSegment(4096ull * (pOff + i), &seg, kIOMemoryMapperNone);
					if (seg < 4096u || (pa & 4095ull)) {
						if (allowDiagLogLocked(s)) {
							WUJI_LOG("BALDUR VPU: arena fail step=phys_seg codec=%#x %ux%u span=%u buf=%u chunk=%u pa=%#llx seg=%llu\n",
							         codecFourcc, width, height, span, bi, chunkIdx,
							         static_cast<unsigned long long>(pa),
							         static_cast<unsigned long long>(seg));
						}
						ok = false;
						break;
					}
					const uint64_t run64 = seg / 4096u;
					const unsigned run = run64 > (batchPages - i) ? (batchPages - i) : static_cast<unsigned>(run64);
					for (unsigned k = 0u; k < run; ++k) {
						const uint64_t offPa = 4096ull * k;
						if (offPa > UINT64_MAX - pa || !s->smmuPool->validPa(pa + offPa)) {
							if (allowDiagLogLocked(s)) {
								WUJI_LOG("BALDUR VPU: arena fail step=valid_pa codec=%#x %ux%u span=%u buf=%u chunk=%u pa=%#llx paLimit=%#llx\n",
								         codecFourcc, width, height, span, bi, chunkIdx,
								         static_cast<unsigned long long>(pa),
								         static_cast<unsigned long long>(s->smmuPaLimit));
							}
							ok = false;
							break;
						}
						batchPas[i + k] = pa + offPa;
					}
					i += run;
				}
				if (!ok) break;
				const uint32_t sliceIova = iova + b.off + done + 4096u * pOff;
				anyPteWritten = true;
				if (!s->smmuPool->mapArenaSlice(sliceIova, batchPas, batchPages, cleanFn)) {
					if (allowDiagLogLocked(s)) {
						WUJI_LOG("BALDUR VPU: arena fail step=map_slice codec=%#x %ux%u span=%u buf=%u chunk=%u iova=%#x pages=%u\n",
						         codecFourcc, width, height, span, bi, chunkIdx, sliceIova, batchPages);
					}
					ok = false;
					break;
				}
				pOff += batchPages;
			}
			done += chunkBytes;
		}
	}

	IOFreeData(batchPas, batchBytes);

	if (ok && !s->smmuPool->verifyArenaGuards(lease.layout, span)) {
		if (allowDiagLogLocked(s)) {
			WUJI_LOG("BALDUR VPU: arena fail step=verify_guards codec=%#x %ux%u span=%u chunks=%u\n",
			         codecFourcc, width, height, span, lease.arena.chunkCount);
		}
		ok = false;
	}

	if (!ok) {
		if (anyPteWritten) {
			s->smmuPool->clearArena(lease.layout, span, cleanFn);
			dsbSy();
			if (!smmuBankSync(s)) {
				if (allowDiagLogLocked(s)) {
					WUJI_LOG("BALDUR VPU: arena fail step=rollback_tlb_sync codec=%#x %ux%u span=%u (quarantined)\n",
					         codecFourcc, width, height, span);
				}
				setQuarantineReason(s, kErrSmmu);
				return false;
			}
		}
		freeArenaBacking(lease.arena);
		s->arenaIova->give(iova, span);
		lease.layout.place(BALDUR_VIDEO_ARENA_BASE, nullptr);
		return false;
	}

	dsbSy();
	if (!smmuBankSync(s)) {
		if (allowDiagLogLocked(s)) {
			WUJI_LOG("BALDUR VPU: arena fail step=tlb_sync codec=%#x %ux%u span=%u (quarantined)\n",
			         codecFourcc, width, height, span);
		}
		setQuarantineReason(s, kErrSmmu);
		return false;
	}

	lease.arena.iovaBytes = span;
	lease.arena.backedBytes = backedTotal;
	lease.arena.mapped = true;
	WUJI_LOG("BALDUR VPU: arena mapped codec=%#x %ux%u iova=%#x span=%u backed=%u chunks=%u maxChunk=%u maskFallback=%u\n",
	         codecFourcc, width, height, iova, span, backedTotal,
	         lease.arena.chunkCount, maxChunkBytes, maskFallbacks);
	return true;
}

int unmapAndFreeArenaLocked(VideoState *s, SessionLease &lease) {
	if (!lease.arena.mapped) return kOk;
	s->smmuPool->clearArena(lease.layout, lease.arena.iovaBytes,
	                        [](const void *p, size_t n) { cleanToPoc(p, n); });
	dsbSy();
	if (!smmuBankSync(s)) {
		setQuarantineReason(s, kErrSmmu);
		return kErrSmmu;
	}
	s->arenaIova->give(lease.layout.iovaBase, lease.arena.iovaBytes);
	freeArenaBacking(lease.arena);
	lease.layout.place(BALDUR_VIDEO_ARENA_BASE, nullptr);
	return kOk;
}

void freeZeroCopyPin(void *h) {
	auto *pin = static_cast<ZeroCopyPin *>(h);
	if (!pin) return;
	if (pin->md) {
		pin->md->complete();
		pin->md->release();
	}
	IOFreeData(pin, sizeof(ZeroCopyPin));
}

/* Collects unmapped zero-copy pin handles into outPins so caller frees them AFTER releasing coreLock. */
int unbindAllExternalBuffersLocked(VideoState *s, SessionLease &lease, bool fwQuiesced,
                                   void **outPins, unsigned *outPinCount) {
	auto &slots = lease.extSlots;
	const unsigned active = slots.activeCount();
	if (!active) return kOk;
	const int32_t q = loadQuarantineReason(s);
	if (q && s->coreUp) {
		slots.leaked += active;
		return q;
	}
	if (!fwQuiesced && slots.anyInFlight()) return kErrArgument;
	if (fwQuiesced) slots.markAllIdle();
	for (unsigned i = 0u; i < slots.window.count && i < zerocopy::kMaxSlots; ++i) {
		const auto &e = slots.entries[i];
		if (e.active) {
			s->smmuPool->unmap(e.iova, e.pages, [](const void *p, size_t n) { cleanToPoc(p, n); });
		}
	}
	dsbSy();
	if (s->coreUp && !smmuBankSync(s)) {
		++slots.tlbFailures;
		slots.leaked += active;
		setQuarantineReason(s, kErrSmmu);
		return kErrSmmu;
	}
	for (unsigned i = 0u; i < slots.window.count && i < zerocopy::kMaxSlots; ++i) {
		void *h = slots.entries[i].active ? slots.entries[i].handle : nullptr;
		if (slots.entries[i].active) slots.clearSlot(i);
		if (h && outPins && outPinCount && *outPinCount < zerocopy::kMaxSlots) {
			outPins[(*outPinCount)++] = h;
		}
	}
	slots.restored += active;
	return kOk;
}

NativeOwner *findDecoderLocked(VideoState *s, uint32_t sid) {
	const int idx = s->sessions.index(sid);
	return idx < 0 ? nullptr : s->decoders[idx];
}

int coreFatalErrorLocked(VideoState *s) {
	if (const int32_t q = loadQuarantineReason(s)) return q;
	if (__atomic_load_n(&s->wdFault, __ATOMIC_ACQUIRE) || (s->bridge && s->bridge->watchdogSeen))
		return kErrWatchdog;
	if (s->bridge && s->bridge->rep.fsr) return kErrFault;
	return kOk;
}

void quarantineCoreLocked(VideoState *s, int rc) {
	setQuarantineReason(s, rc);
	(void)closeIrqGateAndDrain(s);
	publishSnap(s);
	WUJI_LOG("BALDUR VPU: core quarantined rc=%d (DMA retained safely)\n", loadQuarantineReason(s));
}

/* ---- Stage 1 one-shot bring-up thread (baldur-video=1..4) ---- */
void videoBringupThread(void *arg) {
	auto *s = static_cast<VideoState *>(arg);
	const uint32_t lvl = s->reqLevel;

	IOSleep(4000);
	for (unsigned w = 0u; w < 30u && !wuji_audio_settled(); ++w) {
		IOSleep(500);
	}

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

	if (lvl >= 4u) {
		const int smmuRc = setupVideoSmmu(s, false);
		if (smmuRc != 0) {
			s->stage = -4;
			s->err = smmuRc;
			unmapAllWindows(s);
			publishSnap(s);
			WUJI_LOG("BALDUR VPU L4: pre-boot SMMU setup failed rc=%d\n", smmuRc);
			IOExitThread();
			return;
		}
		hfi::initQueues(s->bridge->mem);
		dsbSy();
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

	(void)videoScm(s, BALDUR_SCM_SVC_PIL, BALDUR_SCM_PAS_IS_SUPPORTED, 1u, BALDUR_VIDEO_PAS_ID, 0, 0, 0);
	rc = wuji_audio_pas_load(kFwDir, kFwBase, BALDUR_VIDEO_PAS_ID,
	                         BALDUR_VIDEO_CARVEOUT_PA, BALDUR_VIDEO_CARVEOUT_SIZE);
	if (rc) {
		s->stage = -3;
		s->err = rc;
		const bool hwOff = powerDownAll(s);
		(void)teardownVideoSmmu(s, hwOff);
		unmapAllWindows(s);
		publishSnap(s);
		IOExitThread();
		return;
	}
	s->pasLoaded = true;
	if (videoScm(s, BALDUR_SCM_SVC_PIL, BALDUR_SCM_PAS_AUTH_AND_RESET, 1u, BALDUR_VIDEO_PAS_ID, 0, 0, 0) != 0 ||
	    videoScm(s, BALDUR_SCM_SVC_MP, BALDUR_SCM_MP_VIDEO_VAR, 4u,
	             BALDUR_CP_REGION1_ID, 0ULL, BALDUR_CP_REGION1_START, BALDUR_CP_REGION1_SIZE) != 0 ||
	    videoScm(s, BALDUR_SCM_SVC_MP, BALDUR_SCM_MP_VIDEO_VAR, 4u,
	             BALDUR_CP_REGION2_ID, 0ULL, BALDUR_CP_REGION2_START, BALDUR_CP_REGION2_SIZE) != 0) {
		s->stage = -3;
		s->err = EIO;
		const bool hwOff = powerDownAll(s);
		(void)teardownVideoSmmu(s, hwOff);
		unmapAllWindows(s);
		publishSnap(s);
		IOExitThread();
		return;
	}
	s->stage = 3;
	publishSnap(s);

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

	{
		uint32_t rb = 0u;
		uint64_t rtr = 0u;
		const IOReturn irc = armcpu_spi_attach(BALDUR_VIDEO_INTID, false, vpuIrqHandler, s, &rb, &rtr);
		if (irc == kIOReturnSuccess) {
			s->irqAttached = true;
			baldur_iris_vpu_irq_enable(&s->vpuIo, true);
		} else {
			baldur_iris_vpu_irq_enable(&s->vpuIo, false);
		}
	}

	const int bootRc = baldur_iris_vpu_boot(&s->vpuIo, BALDUR_VIDEO_IOVA_BASE,
	                                        BALDUR_HFI_UC_DECLARED_BYTES,
	                                        BALDUR_VIDEO_IOVA_BASE + BALDUR_HFI_SFR_OFFSET,
	                                        &s->ctrlStatus);
	if (bootRc != 0) {
		readSfr(s);
		s->stage = -4;
		s->err = EIO;
		const bool hwOff = powerDownAll(s);
		(void)teardownVideoSmmu(s, hwOff);
		unmapAllWindows(s);
		publishSnap(s);
		IOExitThread();
		return;
	}

	baldur_iris_vpu_prepare_hwmode(&s->vpuIo);
	(void)baldur_video_cc_hardware_mode(&s->ccIo, &s->cc, true);

	const uint32_t initBytes = hfi::sysInit(s->bridge->tx, s->bridge->ids);
	int sendRc = s->bridge->send(initBytes, "SYS_INIT");
	if (sendRc == kOk) {
		const uint32_t verBytes = hfi::imageVersion(s->bridge->tx, s->bridge->ids);
		sendRc = s->bridge->send(verBytes, "IMAGE_VERSION");
	}

	hfi::Reply rep;
	bool protoErr = (sendRc != kOk);
	for (unsigned ms = 0u; ms < 2000u && !protoErr && !(rep.initDone && rep.version); ms += 10u) {
		if (__atomic_load_n(&s->wdFault, __ATOMIC_ACQUIRE)) {
			protoErr = true;
			break;
		}
		const uint32_t hadIrq = __atomic_exchange_n(&s->irqPending, 0u, __ATOMIC_ACQ_REL);
		for (unsigned drained = 0u; drained < 64u; ++drained) {
			uint32_t rxBytes = 0u;
			const int qrc = hfi::read(s->bridge->mem, hfi::kMsgq, s->bridge->rx, sizeof(s->bridge->rx),
			                          &rxBytes, [] { dsbSy(); });
			if (qrc == 1) break;
			if (qrc < 0 || !hfi::parse(s->bridge->rx, rxBytes, rep) || rep.sysError || rep.initFailed) {
				protoErr = true;
				break;
			}
		}
		drainDebugQueue(s, s->bridge->rx, sizeof(s->bridge->rx));
		if (protoErr || __atomic_load_n(&s->wdFault, __ATOMIC_ACQUIRE)) {
			protoErr = true;
			break;
		}
		if (hadIrq && s->irqAttached && !(rep.initDone && rep.version)) {
			(void)armcpu_spi_mask(BALDUR_VIDEO_INTID, false);
		}
		if (!(rep.initDone && rep.version)) {
			IOSleep(10);
		}
	}

	const uint32_t fsr = smmuBankFsr(s);
	s->initOk = rep.initDone ? 1u : 0u;
	s->verOk = rep.version ? 1u : 0u;
	if (rep.version) memcpy(s->fwVersion, rep.text, sizeof(s->fwVersion));

	if (protoErr || !rep.initDone || !rep.version || fsr != 0u) {
		readSfr(s);
		s->stage = -4;
		s->err = (protoErr || fsr) ? EIO : ETIMEDOUT;
		const bool hwOff = powerDownAll(s);
		(void)teardownVideoSmmu(s, hwOff);
		unmapAllWindows(s);
		publishSnap(s);
		IOExitThread();
		return;
	}

	const uint32_t ifpcBytes = hfi::interframePowerCollapse(s->bridge->tx, s->bridge->ids);
	(void)s->bridge->send(ifpcBytes, "INTRA_FRAME_PC");
	bool pcReady = false;
	for (unsigned ms = 0u; ms < 500u; ms += 10u) {
		const enum baldur_iris_pc_state st = baldur_iris_vpu_pc_state(&s->vpuIo);
		if (st == BaldurIrisPcReady) {
			pcReady = true;
			break;
		}
		if (st == BaldurIrisPcPrepare) {
			const uint32_t pcBytes = hfi::pcPrep(s->bridge->tx, s->bridge->ids);
			(void)s->bridge->send(pcBytes, "PC_PREP");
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
	drainDebugQueue(s, s->bridge->rx, sizeof(s->bridge->rx));

	const uint32_t postFsr = smmuBankFsr(s);
	const bool hwOff = powerDownAll(s);
	const bool smmuOff = teardownVideoSmmu(s, hwOff);
	unmapAllWindows(s);

	const bool allOk = hwOff && smmuOff && s->pcOk != 0u &&
	                   __atomic_load_n(&s->wdFault, __ATOMIC_ACQUIRE) == 0u && postFsr == 0u;
	s->stage = allOk ? 4 : -4;
	s->err = allOk ? 0 : EIO;
	publishSnap(s);
	WUJI_LOG("BALDUR VPU L4: %s (init=%u ver=%u pc=%u irq=%llu hwOff=%u smmuOff=%u fsr=%#x fw='%s')\n",
	         allOk ? "COMPLETE" : "INCOMPLETE", s->initOk, s->verOk, s->pcOk,
	         (unsigned long long)__atomic_load_n(&s->irqCount, __ATOMIC_RELAXED),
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
	char text[448];
	int n = snprintf(text, sizeof(text), kSysctlFmt,
	                 snap.reqLevel, snap.stage, snap.err, snap.efuse, snap.ctrlStatus,
	                 snap.initOk, snap.verOk, snap.pcOk, (unsigned long long)snap.irqCount,
	                 snap.wdFault, snap.smmuBank, snap.ccFailStep, snap.ccFailVal,
	                 snap.nativeReady, snap.activeSessions, snap.quarantineReason,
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

/* ---- Public probe & diagnostics ---- */
extern "C" void baldur_video_probe(void) {
	int32_t rawLevel = 0;
	int32_t vtEnable = 0;
	(void)PE_parse_boot_argn(kBootArg, &rawLevel, sizeof(rawLevel));
	(void)PE_parse_boot_argn(kVtBootArg, &vtEnable, sizeof(vtEnable));
	if (vtEnable != 0 && rawLevel < 5) {
		rawLevel = 5;
	}
	if (rawLevel < 1 || rawLevel > 5) {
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
	s->coreLock = IOLockAlloc();
	s->eventLock = IOLockAlloc();
	s->bridge = static_cast<CoreBridge *>(IOMallocZeroData(sizeof(CoreBridge)));
	if (rawLevel == 5) {
		s->arenaIova = static_cast<vsmmu::IovaSpace<BALDUR_VIDEO_ARENA_BASE, BALDUR_VIDEO_IOVA_LIMIT> *>(
			IOMallocZeroData(sizeof(*s->arenaIova)));
		s->zcIova = static_cast<vsmmu::IovaSpace<BALDUR_VIDEO_ZEROCOPY_BASE, BALDUR_VIDEO_ZEROCOPY_END> *>(
			IOMallocZeroData(sizeof(*s->zcIova)));
	}
	if (!s->diagLock || !s->coreLock || !s->eventLock || !s->bridge ||
	    (rawLevel == 5 && (!s->arenaIova || !s->zcIova))) {
		WUJI_LOG("BALDUR VPU: failed to allocate locks/bridge\n");
		return;
	}
	s->bridge->vs = s;
	s->reqLevel = static_cast<uint32_t>(rawLevel);
	s->smmuBank = 0xffffffffu;
	for (unsigned k = 0u; k < BALDUR_VIDEO_SID_COUNT; ++k) {
		s->smmuSlots[k] = 0xffffffffu;
	}
	if (rawLevel == 5) {
		s->nativeMode = true;
		__atomic_store_n(&s->nativeReady, 1u, __ATOMIC_RELEASE);
	}
	publishSnap(s);
	__atomic_store_n(&gVid, s, __ATOMIC_RELEASE);
	registerVpuSysctl();

	if (rawLevel <= 4) {
		if (!IOCreateThread(videoBringupThread, s)) {
			s->stage = -1;
			s->err = ENOMEM;
			publishSnap(s);
			WUJI_LOG("BALDUR VPU: failed to create bring-up thread\n");
		}
	} else {
		WUJI_LOG("BALDUR VPU: VPU 4.0 native decode engine armed (on-demand core, pipes=%u)\n",
		         caps::kNumVppPipes);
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

/* ---- Native Decode C ABI (BaldurVideoNative.h) ---- */
extern "C" bool baldur_video_native_ready(void) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	return s && s->nativeMode && s->coreLock &&
	       __atomic_load_n(&s->nativeReady, __ATOMIC_ACQUIRE) != 0u &&
	       loadQuarantineReason(s) == 0;
}

extern "C" int baldur_video_native_open(uint32_t *sessionId) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	if (!baldur_video_native_ready() || !s || !sessionId) return -45;
	IOLockLock(s->coreLock);
	const int rc = loadQuarantineReason(s) ? -45 : s->sessions.acquire(sessionId);
	IOLockUnlock(s->coreLock);
	return rc;
}

extern "C" int baldur_video_native_prepare(uint32_t sid, const codec::Config *format) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	if (!baldur_video_native_ready() || !s || !format || !codec::nativeAdmitted(*format)) return -22;

	IOLockLock(s->coreLock);
	if (const int32_t q = loadQuarantineReason(s)) {
		if (allowDiagLogLocked(s)) {
			WUJI_LOG("BALDUR VPU: prepare fail step=quarantined sid=%#x codec=%#x %ux%u q=%d\n",
			         sid, format->format(), format->s.width, format->s.height, q);
		}
		IOLockUnlock(s->coreLock);
		return -45;
	}
	const int index = s->sessions.index(sid);
	if (index < 0 || s->decoders[index]) {
		if (allowDiagLogLocked(s)) {
			WUJI_LOG("BALDUR VPU: prepare fail step=bad_sid sid=%#x idx=%d\n", sid, index);
		}
		IOLockUnlock(s->coreLock);
		return -22;
	}

	auto *owner = static_cast<NativeOwner *>(IOMallocZeroData(sizeof(NativeOwner)));
	if (!owner) {
		if (allowDiagLogLocked(s)) {
			WUJI_LOG("BALDUR VPU: prepare fail step=owner_alloc sid=%#x codec=%#x %ux%u\n",
			         sid, format->format(), format->s.width, format->s.height);
		}
		IOLockUnlock(s->coreLock);
		return kErrNoMemory;
	}
	new (owner) NativeOwner();
	owner->tx.bind(*s->bridge, owner->lease.layout);
	owner->tx.history = &owner->history;
	owner->tx.streaming = true;
	owner->tx.sessionId = sid;
	owner->tx.initialRawCount = 0u;
	owner->config = *format;
	s->decoders[index] = owner;

	const uint32_t align = format->codecAlign();
	const uint32_t codedWidth = caps::codedAlignUp(format->s.codedWidth, align);
	const uint32_t codedHeight = caps::codedAlignUp(format->s.codedHeight, align);
	const auto *ccaps = caps::findById(format->codec());

	auto &d = owner->lease.demand;
	d.kind = format->format();
	d.kindLimit = ccaps ? ccaps->maxSessions : vload::kMaxSessions;
	d.mbpf = vload::mbpf(codedWidth, codedHeight);
	d.fps = vload::kMaximumFps;
	d.decoder = true;

	int rc = owner->lease.layout.initCodec(format->codec(), codedWidth, codedHeight,
	                                       format->depth, format->dpbFrames())
	             ? kOk : kErrNoMemory;
	if (rc != kOk && allowDiagLogLocked(s)) {
		WUJI_LOG("BALDUR VPU: prepare fail step=init_codec sid=%#x codec=%#x %ux%u(coded %ux%u) depth=%u dpb=%u\n",
		         sid, format->format(), format->s.width, format->s.height,
		         codedWidth, codedHeight, format->depth, format->dpbFrames());
	}
	if (rc == kOk) {
		owner->tx.activeWidth = format->s.width;
		owner->tx.activeHeight = format->s.height;
		d.stage = owner->tx.hfiStageValue();
		const vload::Admit admitRes = s->budget.admit(d);
		if (admitRes != vload::Admit::Ok || !s->budget.add(&d)) {
			if (allowDiagLogLocked(s)) {
				WUJI_LOG("BALDUR VPU: prepare fail step=budget_admit sid=%#x codec=%#x %ux%u admit=%u active=%u mbpf=%u\n",
				         sid, format->format(), format->s.width, format->s.height,
				         static_cast<unsigned>(admitRes), s->budget.count, d.mbpf);
			}
			rc = kErrBusy;
		} else {
			owner->lease.admitted = true;
		}
	}
	if (rc == kOk) {
		rc = ensureCoreUpLocked(s);
		if (rc != kOk && allowDiagLogLocked(s)) {
			WUJI_LOG("BALDUR VPU: prepare fail step=core_up sid=%#x codec=%#x %ux%u rc=%d\n",
			         sid, format->format(), format->s.width, format->s.height, rc);
		}
	}
	if (rc == kOk && !allocAndMapArenaLocked(s, owner->lease, format->format(), format->s.width, format->s.height)) {
		const int32_t q = loadQuarantineReason(s);
		rc = q ? q : kErrBusy;
	}

	owner->cleanReject = (!s->coreUp || rc == kErrBusy || rc == kErrNoMemory) && !loadQuarantineReason(s);
	owner->prepared = (rc == kOk);
	if (rc == kOk) {
		owner->tx.psc = baldurvideo::session::Psc{};
		owner->tx.r = baldurvideo::session::Result{};
		owner->tx.expectedPoc = format->s.pocType;
		owner->tx.expectedProfile = format->hfiProfile();
		owner->tx.expectedLevel = format->hfiLevel();
		owner->tx.expectedDepth = format->depth;
		owner->tx.expectedTier = format->hfiTier();
		owner->tx.psc.poc = owner->tx.expectedPoc;
		owner->tx.psc.profile = owner->tx.expectedProfile;
		owner->tx.psc.level = owner->tx.expectedLevel;
		owner->tx.psc.depth = (format->depth << 16) | format->depth;
		owner->tx.psc.tier = owner->tx.expectedTier;
		owner->tx.psc.n = ccaps ? ccaps->defaultMinOutput : 4u;
		owner->tx.psc.resolution = (codedWidth << 16) | codedHeight;
		owner->tx.psc.crop[0] = (format->s.left << 16) | format->s.top;
		owner->tx.psc.crop[1] = ((format->s.right + codedWidth - format->s.codedWidth) << 16) |
		                        (format->s.bottom + codedHeight - format->s.codedHeight);
		owner->tx.psc.color = format->s.color;
		owner->tx.initialPsc = owner->tx.psc;
		owner->attempted = true;
		rc = owner->tx.prepareInput();
		if (rc != kOk && allowDiagLogLocked(s)) {
			WUJI_LOG("BALDUR VPU: prepare fail step=prepare_input sid=%#x codec=%#x %ux%u rc=%d stage=%u\n",
			         sid, format->format(), format->s.width, format->s.height, rc, owner->tx.r.stage);
		}
	}
	if (rc != kOk && !owner->cleanReject) {
		owner->error = rc;
	}
	publishSnap(s);
	IOLockUnlock(s->coreLock);
	return rc == kErrBusy ? -16 : rc;
}

extern "C" int baldur_video_native_submit(uint32_t sid, const uint8_t *bytes, uint32_t size,
                                          uint64_t token, const codec::Config *format) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	codec::Picture pic;
	if (!baldur_video_native_ready() || !s || !format || !codec::nativeAdmitted(*format) ||
	    !codec::normalized(bytes, size, *format, &pic))
		return -22;

	const bool expectNoShow = (format->isAv1() || format->isVp9()) && !pic.showFrame;
	IOLockLock(s->coreLock);
	const int32_t q = loadQuarantineReason(s);
	if (q || !s->coreUp) {
		const int qrc = q ? q : -45;
		IOLockUnlock(s->coreLock);
		return qrc;
	}
	NativeOwner *owner = findDecoderLocked(s, sid);
	if (!owner || !owner->prepared || owner->error || !owner->config.same(*format) ||
	    size > owner->lease.layout.inputBytes()) {
		IOLockUnlock(s->coreLock);
		return -22;
	}
	owner->lease.demand.queued(nowUs(), size);
	int rc = 0;
	if (!owner->tx.r.etb) {
		if (!owner->tx.nativeInput(sid, bytes, size, token, expectNoShow)) {
			IOLockUnlock(s->coreLock);
			return -22;
		}
		rc = owner->tx.transaction();
		if (rc == 0) s->sessions.start(sid);
		else owner->error = rc;
	} else {
		rc = owner->tx.streamSubmit(bytes, size, token, expectNoShow);
	}
	IOLockUnlock(s->coreLock);
	return rc;
}

extern "C" int baldur_video_native_poll(uint32_t sid, native::Frame *frame) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	if (!frame || !s || !s->coreLock) return -22;

	IOLockLock(s->coreLock);
	if (const int32_t qrc = loadQuarantineReason(s)) {
		IOLockUnlock(s->coreLock);
		return qrc;
	}
	NativeOwner *owner = findDecoderLocked(s, sid);
	if (!owner) {
		IOLockUnlock(s->coreLock);
		return -22;
	}
	if (__atomic_load_n(&s->irqStormed, __ATOMIC_ACQUIRE) &&
	    !__atomic_exchange_n(&s->irqStormLogged, 1u, __ATOMIC_ACQ_REL)) {
		WUJI_LOG("BALDUR VPU: SPI %u storm detected (count=%llu); line masked\n",
		         BALDUR_VIDEO_SPI, (unsigned long long)__atomic_load_n(&s->irqCount, __ATOMIC_RELAXED));
	}

	const unsigned deliveredBefore = s->bridge->router.delivered;
	const int rc = owner->tx.pump();
	const bool wakeOthers = (s->bridge->router.delivered != deliveredBefore);
	bool moreMsgs = false;
	if (s->bridge->mem.uc) {
		const uint32_t h = hfi::qhdr(hfi::kMsgq);
		moreMsgs = s->bridge->mem.ld(h + hfi::kQRead) != s->bridge->mem.ld(h + hfi::kQWrite);
	}
	if (rc != 0) {
		IOLockUnlock(s->coreLock);
		if (wakeOthers || moreMsgs) wakeEventWaitersFromThread(s);
		return rc;
	}
	if (frame->hasFrame()) {
		IOLockUnlock(s->coreLock);
		if (wakeOthers || moreMsgs) wakeEventWaitersFromThread(s);
		return 1;
	}

	baldurvideo::session::Session<CoreBridge>::OutputFrame f;
	if (!owner->tx.popOutput(f)) {
		IOLockUnlock(s->coreLock);
		if (wakeOthers || moreMsgs) wakeEventWaitersFromThread(s);
		return 1;
	}
	if (f.index == ~0u) {
		frame->memory = nullptr;
		frame->cpu = nullptr;
		frame->length = 0u;
		frame->iova = 0u;
		frame->token = f.token;
		frame->index = ~0u;
		frame->noOutput = true;
		frame->zeroCopySlot = -1;
		frame->layout = native::Layout{};
		frame->layout.codec = owner->config.format();
		frame->layout.bitdepth = owner->config.depth;
		frame->layout.format = owner->config.pixelFormat();
		IOLockUnlock(s->coreLock);
		if (wakeOthers || moreMsgs) wakeEventWaitersFromThread(s);
		return 0;
	}

	auto *b = owner->lease.layout.find(baldurvideo::session::Raw, f.index);
	if (!b || b->queued || b->pendingRelease || b->readonly || owner->loanActive[f.index]) {
		IOLockUnlock(s->coreLock);
		return kErrHfi;
	}
	IOMemoryDescriptor *loan = nullptr;
	if (f.zeroCopySlot < 0) {
		IOBufferMemoryDescriptor *rawMem = owner->lease.arena.bufferMem(b - owner->lease.layout.buf);
		if (!rawMem || !b->va) {
			IOLockUnlock(s->coreLock);
			return kErrNoMemory;
		}
		loan = IOSubMemoryDescriptor::withSubRange(rawMem, 0u, b->size, kIODirectionInOut);
		if (!loan) {
			IOLockUnlock(s->coreLock);
			return kErrNoMemory;
		}
	}
	owner->loans[f.index] = loan;
	owner->loanActive[f.index] = true;
	frame->memory = loan;
	frame->cpu = loan ? b->va : nullptr;
	frame->length = b->size;
	frame->iova = b->iova();
	frame->token = f.token;
	frame->index = f.index;
	frame->zeroCopySlot = f.zeroCopySlot;
	const auto &l = owner->lease.layout;
	const auto &psc = owner->tx.psc;
	const uint32_t pixelBytes = owner->config.depth == 10u ? 2u : 1u;
	frame->layout.width = owner->config.s.width;
	frame->layout.height = owner->config.s.height;
	frame->layout.codedWidth = l.geo.width;
	frame->layout.codedHeight = l.geo.height;
	frame->layout.cropLeft = psc.crop[0] >> 16;
	frame->layout.cropTop = psc.crop[0] & 65535u;
	frame->layout.stride = l.geo.stride;
	frame->layout.scanlines = l.geo.scanlines;
	frame->layout.yOffset = frame->layout.cropTop * l.geo.stride + frame->layout.cropLeft * pixelBytes;
	frame->layout.uvOffset = l.uvOffset() + (frame->layout.cropTop / 2u) * l.geo.stride + frame->layout.cropLeft * pixelBytes;
	frame->layout.bytes = l.rawBytes();
	frame->layout.codec = owner->config.format();
	frame->layout.bitdepth = owner->config.depth;
	frame->layout.format = owner->config.pixelFormat();
	frame->layout.rawCount = owner->tx.rawQueueCount();
	frame->noOutput = (f.bytes == 0u);
	IOLockUnlock(s->coreLock);
	if (wakeOthers || moreMsgs) wakeEventWaitersFromThread(s);
	return 0;
}

extern "C" bool baldur_video_native_layout(uint32_t sid, native::Layout *out) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	if (!out || !s || !s->coreLock) return false;
	IOLockLock(s->coreLock);
	NativeOwner *owner = findDecoderLocked(s, sid);
	if (!owner || !owner->tx.rawStarted) {
		IOLockUnlock(s->coreLock);
		return false;
	}
	const auto &l = owner->lease.layout;
	const auto &psc = owner->tx.psc;
	const uint32_t pixelBytes = owner->config.depth == 10u ? 2u : 1u;
	out->width = owner->config.s.width;
	out->height = owner->config.s.height;
	out->codedWidth = l.geo.width;
	out->codedHeight = l.geo.height;
	out->cropLeft = psc.crop[0] >> 16;
	out->cropTop = psc.crop[0] & 65535u;
	out->stride = l.geo.stride;
	out->scanlines = l.geo.scanlines;
	out->yOffset = out->cropTop * out->stride + out->cropLeft * pixelBytes;
	out->uvOffset = l.uvOffset() + (out->cropTop / 2u) * out->stride + out->cropLeft * pixelBytes;
	out->bytes = l.rawBytes();
	out->codec = owner->config.format();
	out->bitdepth = owner->config.depth;
	out->format = owner->config.pixelFormat();
	out->rawCount = owner->tx.rawQueueCount();
	IOLockUnlock(s->coreLock);
	return true;
}

extern "C" bool baldur_video_native_zerocopy_init(uint32_t sid) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	if (!s || !s->coreLock || !s->zcIova) return false;
	IOLockLock(s->coreLock);
	NativeOwner *o = findDecoderLocked(s, sid);
	if (!o || !o->tx.rawStarted || !s->coreUp || loadQuarantineReason(s)) {
		IOLockUnlock(s->coreLock);
		return false;
	}
	if (!o->lease.extSlots.window.count) {
		const uint32_t bufBytes = o->lease.layout.rawBytes();
		const uint64_t stride = (static_cast<uint64_t>(bufBytes) + 4095ull) & ~4095ull;
		if (bufBytes && stride) {
			unsigned want = o->tx.rawQueueCount() + stream::Credits;
			if (want > zerocopy::kMaxSlots) want = zerocopy::kMaxSlots;
			constexpr uint64_t kMinFloorBytes = 16ull << 20;
			while (want > 0u) {
				const uint64_t total = stride * want;
				if (total <= vsmmu::kZeroCopyBytes) {
					const uint32_t base = s->zcIova->take(static_cast<uint32_t>(total));
					if (base) {
						if (o->lease.extSlots.configure(bufBytes, base, static_cast<uint32_t>(total))) {
							break;
						}
						s->zcIova->give(base, static_cast<uint32_t>(total));
					}
				}
				if (want <= 1u) break;
				unsigned next = want / 2u;
				if (stride * next < kMinFloorBytes && total > kMinFloorBytes) {
					const unsigned floorSlots = static_cast<unsigned>(kMinFloorBytes / stride);
					if (floorSlots > next && floorSlots < want) next = floorSlots;
				}
				want = next;
			}
		}
	}
	const bool ok = (o->lease.extSlots.window.count > 0u);
	IOLockUnlock(s->coreLock);
	return ok;
}

extern "C" int baldur_video_native_zerocopy_bind(uint32_t sid, IOMemoryDescriptor *md, uint64_t offset,
                                                 uint32_t bytes, uint32_t *outIova, int *outSlot) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	if (!s || !s->coreLock || !md || !bytes || (bytes & 4095u) || (offset & 4095u) || !outIova || !outSlot)
		return -22;

	{
		IOLockLock(s->coreLock);
		NativeOwner *o = findDecoderLocked(s, sid);
		if (!o) {
			IOLockUnlock(s->coreLock);
			return -22;
		}
		const int32_t q = loadQuarantineReason(s);
		if (q || !s->coreUp) {
			const int rc = q ? q : kErrNoMemory;
			IOLockUnlock(s->coreLock);
			return rc;
		}
		uint32_t hitIova = 0u;
		const int slot = o->lease.extSlots.tryHit(md, offset, bytes, &hitIova);
		IOLockUnlock(s->coreLock);
		if (slot >= 0) {
			*outIova = hitIova;
			*outSlot = slot;
			return 0;
		}
		if (slot == -2) return 1;
	}

	if (offset > md->getLength() || bytes > md->getLength() - offset) return -22;
	if (md->prepare() != kIOReturnSuccess) return kErrNoMemory;
	const unsigned pageCount = bytes / 4096u;
	uint64_t *pages = static_cast<uint64_t *>(IOMallocZeroData(static_cast<uint64_t>(pageCount) * sizeof(uint64_t)));
	if (!pages) {
		md->complete();
		return kErrNoMemory;
	}
	bool ok = true;
	for (unsigned i = 0u; ok && i < pageCount;) {
		IOByteCount seg = 0;
		const uint64_t pa = md->getPhysicalSegment(offset + 4096ull * i, &seg, kIOMemoryMapperNone);
		if (seg < 4096u || (pa & 4095ull)) { ok = false; break; }
		unsigned run = static_cast<unsigned>(seg / 4096u);
		if (run > pageCount - i) run = pageCount - i;
		for (unsigned k = 0u; k < run; ++k) {
			const uint64_t offPa = 4096ull * k;
			if (offPa > UINT64_MAX - pa) { ok = false; break; }
			const uint64_t p = pa + offPa;
			if (!pmap_valid_address(p) || !s->smmuPool->validPa(p)) { ok = false; break; }
			pages[i + k] = p;
		}
		i += run;
	}
	auto *pin = ok ? static_cast<ZeroCopyPin *>(IOMallocZeroData(sizeof(ZeroCopyPin))) : nullptr;
	if (!ok || !pin) {
		IOFreeData(pages, static_cast<uint64_t>(pageCount) * sizeof(uint64_t));
		if (pin) IOFreeData(pin, sizeof(ZeroCopyPin));
		md->complete();
		return ok ? kErrNoMemory : -22;
	}
	md->retain();
	pin->md = md;

	void *evictedPin = nullptr;
	bool handleOwned = false;
	int rc = kErrNoMemory;
	IOLockLock(s->coreLock);
	NativeOwner *o = findDecoderLocked(s, sid);
	const int32_t q = loadQuarantineReason(s);
	if (!o) {
		rc = -22;
	} else if (q || !s->coreUp) {
		rc = q ? q : kErrNoMemory;
	} else {
		auto &extSlots = o->lease.extSlots;
		const auto res = extSlots.planBind(md, bytes);
		if (res.status == zerocopy::ReserveStatus::Full) {
			rc = kErrNoMemory;
		} else if (res.status == zerocopy::ReserveStatus::Busy) {
			rc = 1;
		} else if (res.status == zerocopy::ReserveStatus::Invalid || res.slot < 0) {
			rc = kErrArgument;
		} else {
			bool evictOk = true;
			if (res.status == zerocopy::ReserveStatus::Evict) {
				s->smmuPool->unmap(res.evictedIova, res.evictedPages,
				                   [](const void *p, size_t n) { cleanToPoc(p, n); });
				dsbSy();
				if (!smmuBankSync(s)) {
					++extSlots.tlbFailures;
					setQuarantineReason(s, kErrSmmu);
					rc = kErrSmmu;
					evictOk = false;
				} else {
					extSlots.clearSlot(static_cast<unsigned>(res.slot));
					++extSlots.evictions;
					++extSlots.restored;
					evictedPin = res.evictedHandle;
				}
			}
			if (evictOk) {
				const uint32_t slotIova = extSlots.window.slotIova(static_cast<unsigned>(res.slot));
				bool mappedOk = true;
				unsigned mappedCount = 0u;
				for (; mappedCount < pageCount; ++mappedCount) {
					if (!s->smmuPool->map(slotIova + 4096u * mappedCount, pages[mappedCount],
					                      [](const void *p, size_t n) { cleanToPoc(p, n); })) {
						mappedOk = false;
						break;
					}
				}
				if (!mappedOk && !mappedCount) {
					rc = kErrNoMemory;
				} else {
					bool walkOk = mappedOk;
					for (unsigned i = 0u; walkOk && i < pageCount; ++i)
						if (s->smmuPool->walk(slotIova + 4096u * i) != pages[i]) walkOk = false;
					dsbSy();
					if (!mappedOk || !walkOk || !smmuBankSync(s)) {
						if (mappedOk && walkOk) ++extSlots.tlbFailures;
						extSlots.commit(static_cast<unsigned>(res.slot), md, offset, bytes, mappedCount, pin);
						handleOwned = true;
						setQuarantineReason(s, kErrSmmu);
						rc = kErrSmmu;
					} else {
						extSlots.commit(static_cast<unsigned>(res.slot), md, offset, bytes, pageCount, pin);
						handleOwned = true;
						*outIova = slotIova;
						*outSlot = res.slot;
						rc = kOk;
					}
				}
			}
		}
	}
	IOLockUnlock(s->coreLock);
	IOFreeData(pages, static_cast<uint64_t>(pageCount) * sizeof(uint64_t));
	if (evictedPin) {
		freeZeroCopyPin(evictedPin);
	}
	if (rc && !handleOwned) {
		freeZeroCopyPin(pin);
	}
	return rc;
}

extern "C" void baldur_video_native_zerocopy_release_inflight(uint32_t sid, int slot) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	if (!s || !s->coreLock || slot < 0) return;
	IOLockLock(s->coreLock);
	if (NativeOwner *o = findDecoderLocked(s, sid)) {
		(void)o->lease.extSlots.releaseInFlight(static_cast<unsigned>(slot));
	}
	IOLockUnlock(s->coreLock);
}

extern "C" int baldur_video_native_raw_free_index(uint32_t sid) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	if (!s || !s->coreLock) return -22;
	IOLockLock(s->coreLock);
	NativeOwner *o = findDecoderLocked(s, sid);
	const int rc = o ? o->tx.findFreeRaw() : -22;
	IOLockUnlock(s->coreLock);
	return rc;
}

extern "C" int baldur_video_native_raw_requeue(uint32_t sid, uint32_t index, uint32_t extIova, int extSlot) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	if (!s || !s->coreLock || index >= stream::Raws) return -22;
	IOLockLock(s->coreLock);
	NativeOwner *o = findDecoderLocked(s, sid);
	const int rc = o ? o->tx.requeueRaw(index, extIova, extSlot) : -22;
	IOLockUnlock(s->coreLock);
	return rc;
}

extern "C" int baldur_video_native_frame_release_ext(uint32_t sid, native::Frame *frame,
                                                     uint32_t nextExtIova, int nextSlot, bool requeue) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	if (!frame || !s || !s->coreLock) return -22;
	IOLockLock(s->coreLock);
	NativeOwner *o = findDecoderLocked(s, sid);
	if (!o) {
		IOLockUnlock(s->coreLock);
		return -22;
	}
	if (frame->index == ~0u && !frame->memory && frame->noOutput) {
		const uint64_t tok = frame->token;
		*frame = native::Frame{};
		const int rc = o->tx.ledger.retire(tok) ? 0 : -22;
		IOLockUnlock(s->coreLock);
		return rc;
	}
	if (!frame->hasFrame() || frame->index >= stream::Raws ||
	    !o->loanActive[frame->index] || o->loans[frame->index] != frame->memory) {
		IOLockUnlock(s->coreLock);
		return -22;
	}
	const uint32_t index = frame->index;
	const uint64_t tok = frame->token;
	const int oldSlot = frame->zeroCopySlot;
	if (o->loans[index]) {
		o->loans[index]->release();
		o->loans[index] = nullptr;
	}
	o->loanActive[index] = false;
	*frame = native::Frame{};
	if (oldSlot >= 0 && (!requeue || oldSlot != nextSlot)) {
		(void)o->lease.extSlots.releaseInFlight(static_cast<unsigned>(oldSlot));
	}
	const int rc = o->tx.releaseOutput(index, tok, nextExtIova, nextSlot, requeue);
	IOLockUnlock(s->coreLock);
	return rc;
}

extern "C" int baldur_video_native_frame_release(uint32_t sid, native::Frame *frame) {
	return baldur_video_native_frame_release_ext(sid, frame, 0u, -1, true);
}

extern "C" void baldur_video_native_cancel(uint32_t sid) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	if (!s || !s->coreLock) return;
	IOLockLock(s->coreLock);
	if (NativeOwner *o = findDecoderLocked(s, sid)) {
		o->tx.cleanup = true;
	}
	IOLockUnlock(s->coreLock);
}

extern "C" int baldur_video_native_drain(uint32_t sid) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	if (!s || !s->coreLock) return -22;
	IOLockLock(s->coreLock);
	if (s->sessions.index(sid) < 0) {
		IOLockUnlock(s->coreLock);
		return -22;
	}
	NativeOwner *o = findDecoderLocked(s, sid);
	const int rc = o ? o->tx.beginDrain() : 0;
	IOLockUnlock(s->coreLock);
	return rc;
}

extern "C" int baldur_video_native_drain_status(uint32_t sid, uint64_t *noOutputToken) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	if (!s || !s->coreLock) return -22;
	IOLockLock(s->coreLock);
	if (s->sessions.index(sid) < 0) {
		IOLockUnlock(s->coreLock);
		return -22;
	}
	NativeOwner *o = findDecoderLocked(s, sid);
	if (!o) {
		IOLockUnlock(s->coreLock);
		return 1;
	}
	const int status = o->tx.drainStatus();
	if (status != 2) {
		IOLockUnlock(s->coreLock);
		return status;
	}
	if (o->tx.outputCount || !o->tx.ledger.loansEmpty()) {
		IOLockUnlock(s->coreLock);
		return 0;
	}
	for (auto &f : o->tx.ledger.frames) {
		if (f.phase == stream::Phase::Submitted) {
			if (!noOutputToken) {
				IOLockUnlock(s->coreLock);
				return -22;
			}
			*noOutputToken = f.token;
			const int rc = o->tx.retireNoOutput(f.token) ? kErrHfi : 2;
			IOLockUnlock(s->coreLock);
			return rc;
		}
	}
	IOLockUnlock(s->coreLock);
	return 0;
}

extern "C" int baldur_video_native_close(uint32_t sid) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	if (!s || !s->coreLock) return -45;
	IOLockLock(s->coreLock);
	const int index = s->sessions.index(sid);
	NativeOwner *owner = index < 0 ? nullptr : s->decoders[index];
	bool loans = false;
	if (owner) {
		for (unsigned i = 0u; i < stream::Raws; ++i)
			loans |= (owner->loans[i] != nullptr || owner->loanActive[i]);
	}
	const int start = s->sessions.closing(sid, loans);
	if (start) {
		IOLockUnlock(s->coreLock);
		return start;
	}
	int rc = 0;
	void *pinsToFree[zerocopy::kMaxSlots] = {};
	unsigned pinCount = 0u;
	if (owner) {
		const int coreRc = coreFatalErrorLocked(s);
		const int sessRc = owner->error ? owner->error : owner->tx.r.error;
		if (!coreRc && owner->cleanReject && !owner->attempted) {
			rc = 0;
		} else if (!coreRc && !sessRc && owner->attempted) {
			owner->tx.ledger.cancel();
			rc = owner->tx.shutdown(true, false);
		} else if (!coreRc && sessRc && owner->prepared && owner->attempted && owner->tx.sessionRecoverable()) {
			owner->tx.ledger.cancel();
			const int closeRc = owner->tx.shutdown(true, true);
			if (!closeRc && (!owner->tx.openSent || owner->tx.r.closed) && !owner->tx.coreFatal &&
			    !coreFatalErrorLocked(s)) {
				rc = 0;
			} else {
				rc = closeRc ? closeRc : sessRc;
			}
		} else {
			rc = coreRc ? coreRc : sessRc;
		}
		if (rc) {
			quarantineCoreLocked(s, rc);
		}
		const bool fwQuiesced = !s->coreUp || !owner->tx.rawStarted || owner->tx.r.stopRaw || owner->tx.r.closed;
		if (!loadQuarantineReason(s) || !s->coreUp) {
			const int zcRc = unbindAllExternalBuffersLocked(s, owner->lease, fwQuiesced, pinsToFree, &pinCount);
			if (zcRc && !rc) {
				rc = zcRc;
				quarantineCoreLocked(s, rc);
			}
		} else {
			owner->lease.extSlots.leaked += owner->lease.extSlots.activeCount();
		}
		if (!rc) {
			if (owner->lease.admitted) {
				s->budget.remove(&owner->lease.demand);
				owner->lease.admitted = false;
			}
			if (owner->lease.extSlots.window.count) {
				s->zcIova->give(owner->lease.extSlots.window.base, owner->lease.extSlots.window.size);
				owner->lease.extSlots = zerocopy::Slots{};
			}
			rc = unmapAndFreeArenaLocked(s, owner->lease);
			if (rc) quarantineCoreLocked(s, rc);
		}
		if (!rc) {
			owner->tx.detach();
			owner->~NativeOwner();
			IOFreeData(owner, sizeof(NativeOwner));
			s->decoders[index] = nullptr;
		}
	}
	s->sessions.closed(sid, rc != 0);
	publishSnap(s);
	IOLockUnlock(s->coreLock);
	for (unsigned i = 0u; i < pinCount; ++i) {
		freeZeroCopyPin(pinsToFree[i]);
	}
	return rc;
}

extern "C" uint32_t baldur_video_native_event_seq(void) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	return s ? __atomic_load_n(&s->eventGen, __ATOMIC_SEQ_CST) : 0u;
}

extern "C" void baldur_video_native_wake(void) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	if (s) wakeEventWaitersFromThread(s);
}

extern "C" int baldur_video_native_wait(uint32_t seen, uint64_t deadlineUs) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	if (!s || !s->eventLock) return 2;
	if (__atomic_load_n(&s->eventGen, __ATOMIC_SEQ_CST) != seen) return 0;

	const uint64_t startUs = nowUs();
	if (deadlineUs != UINT64_MAX && startUs >= deadlineUs) return 3;
	const uint64_t targetUs = (deadlineUs == UINT64_MAX) ? (startUs + 60000000ull) : deadlineUs;

	IOLockLock(s->eventLock);
	while (__atomic_load_n(&s->eventGen, __ATOMIC_SEQ_CST) == seen) {
		const uint64_t curUs = nowUs();
		if (curUs >= targetUs) break;
		/* Chunk sleep at 5 ms so instantaneous SPI 174 IOLockWakeup wakes immediately
		 * while guaranteeing immunity to lockless ISR edge races. */
		uint64_t stepUs = targetUs - curUs;
		if (stepUs > 5000ull) stepUs = 5000ull;
		uint64_t deltaAbs = 0;
		nanoseconds_to_absolutetime(stepUs * 1000ull, &deltaAbs);
		const AbsoluteTime wakeDeadline = mach_absolute_time() + deltaAbs;
		(void)IOLockSleepDeadline(s->eventLock, &s->eventGen, wakeDeadline, THREAD_UNINT);
	}
	const bool signaled = __atomic_load_n(&s->eventGen, __ATOMIC_SEQ_CST) != seen;
	IOLockUnlock(s->eventLock);
	return signaled ? 1 : 2;
}

extern "C" uint64_t baldur_video_native_deadline_us(uint32_t sid) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	if (!s || !s->coreLock) return UINT64_MAX;
	IOLockLock(s->coreLock);
	NativeOwner *o = findDecoderLocked(s, sid);
	const uint64_t dl = o ? o->tx.deadline : UINT64_MAX;
	IOLockUnlock(s->coreLock);
	return dl;
}

extern "C" uint64_t baldur_video_native_irq_count(void) {
	VideoState *s = __atomic_load_n(&gVid, __ATOMIC_ACQUIRE);
	return s ? __atomic_load_n(&s->irqCount, __ATOMIC_RELAXED) : 0ull;
}
