// SPDX-License-Identifier: MIT
// Golden PM4 word assertions, preemption layout/Record ABI checks, AHB fence
// non-blocking retry test, and shared-descriptor waitSurfaceMemory tests for
// BaldurTurnipGpu (TB323FU / SM8850P Adreno 840v2).
#include "BaldurA840Regs.h"
#include "BaldurA840Rings.h"
#include "BaldurA840Tables.h"
#include "GpuDevice.h"
#include "GpuMachine.h"
#include "GpuRig.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

static void expectWords(const char *label, const uint32_t *got, const std::vector<uint32_t> &want)
{
    for (size_t i = 0; i < want.size(); ++i) {
        if (got[i] != want[i]) {
            std::fprintf(stderr, "FAIL %s word[%zu]: got=%#010x want=%#010x\n",
                         label, i, got[i], want[i]);
            std::abort();
        }
    }
}

namespace {

struct CaptureIo {
    uint32_t ring[A840_RING_DWORDS]{};
    uint32_t memptrs[GpuPageSize / 4u]{};
    uint8_t record[4][4096]{};
    uint32_t smmuInfo[16]{};
    uint32_t postamble[16]{};
    volatile uint64_t clockSlot = 0;
    uint32_t lastWptr = 0;
    uint32_t drops = 0;
    uint32_t droppedMask = 0;
    bool autoCompleteClock = false;

    static int write32(void *c, uint32_t reg, uint32_t val)
    {
        auto *self = static_cast<CaptureIo *>(c);
        if (self->drops) {
            --self->drops;
            self->droppedMask = (reg == A8XX_CP_RB_WPTR)
                ? A8XX_AHB_FENCE_WRITEDROPPED0
                : A8XX_AHB_FENCE_WRITEDROPPED1;
            return 0;
        }
        self->droppedMask = 0;
        if (reg == A8XX_CP_RB_WPTR) {
            self->lastWptr = val;
            if (self->autoCompleteClock) {
                __atomic_store_n(&self->clockSlot, uint64_t(0x123456789abcdef0ull), __ATOMIC_RELEASE);
            }
        }
        return 0;
    }
    static int read32(void *, uint32_t, uint32_t *val)
    {
        *val = 0u;
        return 0;
    }
    static int barrier(void *) { return 0; }
    static int fenceStatus(void *c, uint32_t *st)
    {
        *st = static_cast<CaptureIo *>(c)->droppedMask;
        return 0;
    }
};

void testGoldenBeginPrologueAndPairClocks()
{
    auto *cap = new CaptureIo{};
    const uint64_t ringIova[4] = {0x00400000ull, 0x00410000ull, 0x00420000ull, 0x00430000ull};
    const uint64_t memIova[4] = {0x00500000ull, 0x00510000ull, 0x00520000ull, 0x00530000ull};
    const uint64_t recIova[4] = {
        A840_PREEMPT_RECORD_BASE + 0ull * A840_PREEMPT_RECORD_STRIDE,
        A840_PREEMPT_RECORD_BASE + 1ull * A840_PREEMPT_RECORD_STRIDE,
        A840_PREEMPT_RECORD_BASE + 2ull * A840_PREEMPT_RECORD_STRIDE,
        A840_PREEMPT_RECORD_BASE + 3ull * A840_PREEMPT_RECORD_STRIDE,
    };
    constexpr uint64_t kSmmuInfoIova = 0x00600000ull;
    constexpr uint64_t kPostambleIova = 0x00610000ull;
    constexpr uint64_t kClockSlotIova = 0x00620ff8ull;
    constexpr uint64_t kTtbr0 = (uint64_t(A840_SMMU_GPU_ASID) << 48) | 0x80000000ull;

    /* P0-06 layout invariants */
    for (unsigned r = 0; r < GpuRings::Count; ++r) {
        CHECK(recIova[r] >= A840_GMEM_WINDOW_END);
        CHECK(recIova[r] + A840_PREEMPT_RECORD_BYTES <= (1ull << 32));
        if (r > 0) {
            CHECK(recIova[r] >= recIova[r - 1] + A840_PREEMPT_RECORD_BYTES);
        }
    }

    static uint32_t extraRings[3][A840_RING_DWORDS]{};
    static uint32_t extraMemptrs[3][GpuPageSize / 4u]{};

    BaldurA840RingBuffers bufs{};
    bufs.ring_bytes = A840_RING_BYTES;
    bufs.memptrs_bytes = GpuPageSize;
    bufs.record_bytes = sizeof(cap->record[0]);
    bufs.smmu_info_cpu = cap->smmuInfo;
    bufs.smmu_info_iova = kSmmuInfoIova;
    bufs.postamble_cpu = cap->postamble;
    bufs.postamble_iova = kPostambleIova;
    bufs.ring_cpu[0] = cap->ring;
    bufs.ring_iova[0] = ringIova[0];
    bufs.memptrs_cpu[0] = cap->memptrs;
    bufs.memptrs_iova[0] = memIova[0];
    bufs.record_cpu[0] = cap->record[0];
    bufs.record_iova[0] = recIova[0];
    for (unsigned r = 1; r < GpuRings::Count; ++r) {
        bufs.ring_cpu[r] = extraRings[r - 1];
        bufs.ring_iova[r] = ringIova[r];
        bufs.memptrs_cpu[r] = extraMemptrs[r - 1];
        bufs.memptrs_iova[r] = memIova[r];
        bufs.record_cpu[r] = cap->record[r];
        bufs.record_iova[r] = recIova[r];
    }

    BaldurA840Rings rings;
    const BaldurA840RingIo io = {cap, CaptureIo::write32, CaptureIo::read32, CaptureIo::barrier, CaptureIo::fenceStatus, nullptr};
    CHECK(rings.attach(io, bufs, kTtbr0) == kIOReturnSuccess);
    rings.restart();

    /* Verify SMMU info carries full ASID-encoded TTBR0 (P0-09). */
    const uint64_t storedTtbr0 = uint64_t(cap->smmuInfo[2]) | (uint64_t(cap->smmuInfo[3]) << 32);
    CHECK(cap->smmuInfo[0] == A840_PREEMPT_SMMU_INFO_MAGIC);
    CHECK(storedTtbr0 == kTtbr0);
    CHECK(cap->smmuInfo[4] == A840_PREEMPT_SMMU_INFO_ASID);

    /* 1. Golden word-by-word assertion for begin() (24 dwords). */
    CHECK(rings[GpuRings::Desktop].begin() == kIOReturnSuccess);
    CHECK(rings[GpuRings::Desktop].writeIndex() == 24u);
    const std::vector<uint32_t> goldenBegin = {
        a840Pm4Type7(A8XX_PM4_CP_SET_PROTECTED_MODE, 1u), 0u,
        a840Pm4Type7(A8XX_PM4_CP_SET_PSEUDO_REG, 12u),
        0u, 0u, 0u, /* SMMU_INFO */
        1u, static_cast<uint32_t>(recIova[0]), static_cast<uint32_t>(recIova[0] >> 32), /* NON_SECURE_SAVE_ADDR */
        3u, 0u, 0u, /* NON_PRIV_SAVE_ADDR (P0-05: must be 3, NOT 2) */
        4u, 0u, 0u, /* COUNTER (P0-05: must be 4, NOT 3) */
        a840Pm4Type7(A8XX_PM4_CP_SET_AMBLE, 3u),
        static_cast<uint32_t>(kPostambleIova), static_cast<uint32_t>(kPostambleIova >> 32),
        A8XX_CP_SET_AMBLE_KMD(11u),
        a840Pm4Type7(A8XX_PM4_CP_CONTEXT_SWITCH_YIELD, 4u),
        0u, 0u, 1u, 0u,
    };
    CHECK(goldenBegin.size() == 24u);
    expectWords("begin()", cap->ring, goldenBegin);

    /* 2. Golden word-by-word assertion for cross-context prologue (Desktop ring, reset=true). */
    rings.restart();
    const GpuIb ib = {0x100000000ull, 4u, GpuIbBegins};
    uint32_t seq = 0;
    CHECK(rings.submit(GpuRings::Desktop, 7u, &ib, 1u, &seq) == kIOReturnSuccess);
    const uint64_t fenceAddr = memIova[0] + A840_MEMPTRS_FENCE;
    const std::vector<uint32_t> goldenResetPrologue = {
        a840Pm4Type7(A8XX_PM4_CP_THREAD_CONTROL, 1u), A8XX_CP_THREAD_SYNC | A8XX_CP_THREAD_BR,
        a840Pm4Type7(A8XX_PM4_CP_WAIT_TIMESTAMP, 4u),
        0u, static_cast<uint32_t>(fenceAddr), static_cast<uint32_t>(fenceAddr >> 32), 0u,
        a840Pm4Type7(A8XX_PM4_CP_THREAD_CONTROL, 1u), A8XX_CP_THREAD_SYNC | A8XX_CP_THREAD_BOTH,
        a840Pm4Type7(A8XX_PM4_CP_RESET_CONTEXT_STATE, 1u), 0xFu,
        a840Pm4Type7(A8XX_PM4_CP_THREAD_CONTROL, 1u), A8XX_CP_THREAD_SYNC | A8XX_CP_THREAD_BOTH,
        a840Pm4Type7(A8XX_PM4_CP_EVENT_WRITE7, 1u), A8XX_EVENT_LRZ_CACHE_FLUSH,
        a840Pm4Type7(A8XX_PM4_CP_THREAD_CONTROL, 1u), A8XX_CP_THREAD_SYNC | A8XX_CP_THREAD_BR,
        a840Pm4Type4(A8XX_RBBM_PERFCTR_SRAM_INIT_CMD, 1u), 1u,
        a840Pm4Type4(A8XX_RBBM_SLICE_PERFCTR_SRAM_INIT_CMD, 1u), 1u,
        a840Pm4Type7(A8XX_PM4_CP_EVENT_WRITE7, 1u), A8XX_EVENT_CACHE_CLEAN,
        a840Pm4Type7(A8XX_PM4_CP_WAIT_REG_MEM, 6u),
        3u, A8XX_RBBM_PERFCTR_SRAM_INIT_STATUS, 0u, 1u, 1u, 0u,
        a840Pm4Type7(A8XX_PM4_CP_SET_PSEUDO_REG, 12u),
        0u, 0u, 0u,
        1u, static_cast<uint32_t>(recIova[0]), static_cast<uint32_t>(recIova[0] >> 32),
        3u, 0u, 0u,
        4u, 0u, 0u,
        a840Pm4Type7(A8XX_PM4_CP_SET_AMBLE, 3u),
        static_cast<uint32_t>(kPostambleIova), static_cast<uint32_t>(kPostambleIova >> 32),
        A8XX_CP_SET_AMBLE_KMD(11u),
        a840Pm4Type7(A8XX_PM4_CP_EVENT_WRITE7, 1u), A8XX_EVENT_CACHE_FLUSH7,
        a840Pm4Type7(A8XX_PM4_CP_EVENT_WRITE7, 1u), A8XX_EVENT_CACHE_INVALIDATE7,
        a840Pm4Type7(A8XX_PM4_CP_WAIT_FOR_IDLE, 0u),
        a840Pm4Type7(A8XX_PM4_CP_THREAD_CONTROL, 1u), A8XX_CP_THREAD_BOTH,
        a840Pm4Type7(A8XX_PM4_CP_SET_MARKER, 1u), A8XX_CP_SET_MARKER_IFPC_DISABLE,
    };
    CHECK(goldenResetPrologue.size() == BaldurA840Ring::PrologueWords + BaldurA840Ring::ResetWords);
    expectWords("cross-context prologue", cap->ring, goldenResetPrologue);

    /* 3. Golden word-by-word assertion for pairClocks() (4 samples x 6 words + 7-word rest()). */
    rings.restart();
    cap->autoCompleteClock = true;
    BaldurA840ClockPair pair{};
    CHECK(rings.pairClocks(&cap->clockSlot, kClockSlotIova, GpuNsToAbs(50000000ull), &pair) == kIOReturnSuccess);
    CHECK(pair.gpu == 0x123456789abcdef0ull);
    const std::vector<uint32_t> goldenPairSample = {
        a840Pm4Type7(A8XX_PM4_CP_THREAD_CONTROL, 1u), A8XX_CP_THREAD_BR,
        a840Pm4Type7(0x3Eu, 3u), /* CP_REG_TO_MEM = 0x3e (P0-05: NOT 0x74) */
        A8XX_CP_REG_TO_MEM_64(A8XX_CP_ALWAYS_ON_COUNTER),
        static_cast<uint32_t>(kClockSlotIova),
        static_cast<uint32_t>(kClockSlotIova >> 32),
    };
    for (unsigned s = 0; s < 4u; ++s) {
        expectWords("pairClocks() sample", cap->ring + s * 6u, goldenPairSample);
    }
    const std::vector<uint32_t> goldenRest = {
        a840Pm4Type7(A8XX_PM4_CP_THREAD_CONTROL, 1u), A8XX_CP_THREAD_BOTH,
        a840Pm4Type7(A8XX_PM4_CP_CONTEXT_SWITCH_YIELD, 4u), 0u, 0u, 1u, 0u,
    };
    expectWords("pairClocks() rest()", cap->ring + 24u, goldenRest);

    /* 4. Non-blocking AHB fence retry under GpuSpin (P1-01): drops=3 recovers via alarm. */
    rings.restart();
    cap->autoCompleteClock = false;
    cap->drops = 3u;
    uint32_t wptr = 0;
    const uint32_t nop[2] = {a840Pm4Type7(A8XX_PM4_CP_NOP, 1u), 0u};
    CHECK(rings[GpuRings::Desktop].submitRaw(nop, 2u, &wptr) == kIOReturnSuccess);
    CHECK(!rings.failed());
    const uint64_t deadline = GpuDeadlineAfterNs(200000000ull);
    while (cap->lastWptr != wptr && GpuNow() < deadline) {
        GpuSleepUs(500u);
    }
    CHECK(cap->lastWptr == wptr);
    CHECK(!rings.failed());

    rings.cancelAndDrainAlarm();
    HostShutdown();
    delete cap;
    std::printf("PASS: golden PM4 (begin, cross-context prologue, pairClocks) + layout + AHB retry\n");
}

void testWaitSurfaceMemoryContract()
{
    HostManualCalls(true);
    Rig rig;
    auto untrackedPages = std::make_shared<Pages>(GpuPageSize * 4);
    auto *untracked = new IOMemoryDescriptor(untrackedPages, kIODirectionInOut);
    GpuRun run{};

    /* Null descriptor -> kIOReturnNotReady */
    CHECK(rig.device.waitSurfaceMemory(nullptr, GpuDeadlineAfterNs(1000000ull), &run) == kIOReturnNotReady);
    /* Untracked descriptor -> kIOReturnNotFound (NEVER false success!) */
    CHECK(rig.device.waitSurfaceMemory(untracked, GpuDeadlineAfterNs(1000000ull), &run) == kIOReturnNotFound);

    /* Two IOSurfaces sharing one backing IOMemoryDescriptor written on a non-Desktop ring:
     * waitSurfaceMemory must wait across ALL matching entries using a shared deadline! */
    Client app(rig, "ext-app", false); /* non-Desktop ring! */
    auto sharedPages = std::make_shared<Pages>(GpuPageSize * 4);
    auto *sharedMem = new IOMemoryDescriptor(sharedPages, kIODirectionInOut);
    sharedMem->retain(); /* two IOSurfaces share this descriptor */
    Rig::surfaces()[101] = std::make_unique<IOSurface>(sharedMem, 0, GpuPageSize * 2, std::set<void *>{&app.task});
    Rig::surfaces()[102] = std::make_unique<IOSurface>(sharedMem, GpuPageSize * 2, GpuPageSize * 2, std::set<void *>{&app.task});

    const GpuBoCreated boA = app.import(101);
    const GpuBoCreated boB = app.import(102);
    const GpuQueueCreated q = app.queue();
    rig.settle();

    /* Tracked idle descriptor -> kIOReturnSuccess */
    CHECK(rig.device.waitSurfaceMemory(sharedMem, GpuDeadlineAfterNs(1000000ull), &run) == kIOReturnSuccess);

    /* Submit writes to BOTH surfaces on non-Desktop ring; step one at a time. */
    const uint64_t v1 = app.submit(q.handle, {{app.ib(0)}, {{boA.handle, GpuSurfaceWrite, 0u}}});
    const uint64_t v2 = app.submit(q.handle, {{app.ib(0)}, {{boB.handle, GpuSurfaceWrite, 0u}}});
    CHECK(v1 == 1u && v2 == 2u);
    rig.settle();
    CHECK(rig.onRing() == 2u);

    /* Both writes in flight -> zero-timeout returns kIOReturnTimeout */
    CHECK(rig.device.waitSurfaceMemory(sharedMem, GpuNow(), &run) == kIOReturnTimeout);

    /* Step only the first job (surfA done, surfB still pending): must STILL time out! */
    CHECK(rig.step());
    rig.interrupt();
    CHECK(rig.onRing() == 1u);
    CHECK(rig.device.waitSurfaceMemory(sharedMem, GpuNow(), &run) == kIOReturnTimeout);

    /* Step the second job (both surfA and surfB done): now waitSurfaceMemory succeeds! */
    CHECK(rig.step());
    rig.interrupt();
    CHECK(rig.onRing() == 0u);
    CHECK(rig.device.waitSurfaceMemory(sharedMem, GpuDeadlineAfterNs(50000000ull), &run) == kIOReturnSuccess);

    app.quit();
    rig.settle();
    untracked->release();
    sharedMem->release();
    sharedMem->release();
    std::printf("PASS: waitSurfaceMemory contract (untracked=-1/NotFound, shared descriptor, non-Desktop ring, timeout)\n");
}

void testPwrupTablesAndBuilder()
{
    /* 1. Verify kA840NonCtxt never embeds RB_GC_GMEM_PROTECT (0x08e09) and matches A840 table. */
    bool sawRbp = false, sawDbgEco = false, sawCmpDbgEco = false;
    for (const BaldurA840PipeReg &pr : kA840NonCtxt) {
        CHECK(pr.off != A8XX_RB_GC_GMEM_PROTECT);
        CHECK(pr.off != 0x08E28u); /* A6XX-A7XX RB_CMP_DBG_ECO_CNTL must never appear on A8XX */
        if (pr.off == A8XX_RB_RBP_CNTL) {
            CHECK(pr.val == 0x60u && pr.pipes == 0x06u);
            sawRbp = true;
        }
        if (pr.off == A8XX_RB_DBG_ECO_CNTL) {
            CHECK(pr.val == 0x00020000u && pr.pipes == 0x06u);
            sawDbgEco = true;
        }
        if (pr.off == 0x08F02u) {
            CHECK(pr.val == 0x00004000u && pr.pipes == 0x02u);
            sawCmpDbgEco = true;
        }
    }
    CHECK(sawRbp && sawDbgEco && sawCmpDbgEco);
    bool sawDynCmpDbgEco = false;
    for (const BaldurA840DynReg &dr : kA840DynPwrupRegs) {
        CHECK(dr.off != 0x08E28u);
        if (dr.off == 0x08F02u) {
            CHECK(dr.pipes == 0x02u);
            sawDynCmpDbgEco = true;
        }
    }
    CHECK(sawDynCmpDbgEco);

    /* 2. Verify 68-entry kaanapali_protect_regs bounds and last entry. */
    for (uint32_t p : kA840Protect) {
        const uint32_t len = (p >> 18) & 0x1FFFu;
        CHECK(len <= 0x1FFFu);
    }
    CHECK((kA840Protect[67] & 0x3FFFFu) == 0x27C06u);

    /* 3. Build pwrup_reglist into 4 KiB page with trailing sentinel and verify exact layout & ordering. */
    uint32_t page[1024];
    for (uint32_t &w : page) {
        w = 0xDEAD5A5Au;
    }
    unsigned barrierCalls = 0u;
    uint32_t dw3AtFirstBarrier = 0xFFFFFFFFu;
    size_t outBytes = 0u;
    uint32_t outGmemProt = 0u;
    const bool ok = baldurA840BuildPwrupReglist(
        page, sizeof(page),
        [](uint32_t reg) -> uint32_t { return 0x10000000u | reg; },
        [](uint32_t pipe, uint32_t reg) -> uint32_t {
            if (pipe == A8XX_PIPE_BR && reg == A8XX_RB_GC_GMEM_PROTECT) {
                return A840_RB_GC_GMEM_PROTECT_VALUE;
            }
            return (pipe << 24) | reg;
        },
        [&]() {
            if (barrierCalls == 0u) {
                dw3AtFirstBarrier = page[3];
            }
            ++barrierCalls;
        },
        &outBytes, &outGmemProt);
    CHECK(ok);
    CHECK(barrierCalls == 2u);
    CHECK(dw3AtFirstBarrier == 0u); /* lengths published AFTER data barrier */
    CHECK(outBytes == 2392u);
    CHECK(outGmemProt == A840_RB_GC_GMEM_PROTECT_VALUE);
    CHECK(page[0] == 0u && page[1] == 0u && page[2] == 0u);
    CHECK(page[3] == 0x006E3054u);

    /* Verify last triplet is PIPE_DDE_BV (7 << 12) + CP_INTERRUPT_STATUS_MASK_PIPE (0x8b8). */
    const size_t lastTrip = kA840PwrupTotalDwords - 3u;
    CHECK(page[lastTrip] == (A8XX_PIPE_DDE_BV << 12));
    CHECK(page[lastTrip + 1u] == A8XX_CP_INTERRUPT_MASK_PIPE);
    CHECK(page[lastTrip + 2u] == ((A8XX_PIPE_DDE_BV << 24) | A8XX_CP_INTERRUPT_MASK_PIPE));

    /* Verify trailing sentinel beyond 2392 B is untouched. */
    for (size_t i = kA840PwrupTotalDwords; i < 1024u; ++i) {
        CHECK(page[i] == 0xDEAD5A5Au);
    }
    std::printf("PASS: A840 tables (51 nonctxt, 68 protect) + pwrup_reglist builder (84/48/110 = 2392B, DW3=0x006e3054)\n");
}

void testSingleRingAndSchedulerTickFix()
{
    auto *cap = new CaptureIo{};
    static uint32_t extraRings[3][A840_RING_DWORDS]{};
    static uint32_t extraMemptrs[3][GpuPageSize / 4u]{};
    const uint64_t ringIova[4] = {0x00400000ull, 0x00410000ull, 0x00420000ull, 0x00430000ull};
    const uint64_t memIova[4] = {0x00500000ull, 0x00510000ull, 0x00520000ull, 0x00530000ull};
    const uint64_t recIova[4] = {
        A840_PREEMPT_RECORD_BASE + 0ull * A840_PREEMPT_RECORD_STRIDE,
        A840_PREEMPT_RECORD_BASE + 1ull * A840_PREEMPT_RECORD_STRIDE,
        A840_PREEMPT_RECORD_BASE + 2ull * A840_PREEMPT_RECORD_STRIDE,
        A840_PREEMPT_RECORD_BASE + 3ull * A840_PREEMPT_RECORD_STRIDE,
    };

    BaldurA840RingBuffers bufs{};
    bufs.ring_bytes = A840_RING_BYTES;
    bufs.memptrs_bytes = GpuPageSize;
    bufs.record_bytes = sizeof(cap->record[0]);
    bufs.smmu_info_cpu = cap->smmuInfo;
    bufs.smmu_info_iova = 0x00600000ull;
    bufs.postamble_cpu = cap->postamble;
    bufs.postamble_iova = 0x00610000ull;
    bufs.ring_cpu[0] = cap->ring;
    bufs.ring_iova[0] = ringIova[0];
    bufs.memptrs_cpu[0] = cap->memptrs;
    bufs.memptrs_iova[0] = memIova[0];
    bufs.record_cpu[0] = cap->record[0];
    bufs.record_iova[0] = recIova[0];
    for (unsigned r = 1; r < GpuRings::Count; ++r) {
        bufs.ring_cpu[r] = extraRings[r - 1];
        bufs.ring_iova[r] = ringIova[r];
        bufs.memptrs_cpu[r] = extraMemptrs[r - 1];
        bufs.memptrs_iova[r] = memIova[r];
        bufs.record_cpu[r] = cap->record[r];
        bufs.record_iova[r] = recIova[r];
    }

    BaldurA840Rings rings;
    const BaldurA840RingIo io = {cap, CaptureIo::write32, CaptureIo::read32, CaptureIo::barrier, CaptureIo::fenceStatus, nullptr};
    CHECK(rings.attach(io, bufs, (uint64_t(A840_SMMU_GPU_ASID) << 48) | 0x80000000ull, true) == kIOReturnSuccess);
    CHECK(rings.singleRing());
    rings.restart();

    /* begin() is a no-op in single-ring mode. */
    CHECK(rings[GpuRings::Desktop].begin() == kIOReturnSuccess);
    CHECK(rings[GpuRings::Desktop].writeIndex() == 0u);

    /* Framed submit emits NO CP_SET_PSEUDO_REG / CP_SET_AMBLE / CP_CONTEXT_SWITCH_YIELD. */
    const GpuIb ib = {0x100000000ull, 4u, GpuIbBegins};
    uint32_t seq = 0;
    CHECK(rings.submit(GpuRings::Desktop, 9u, &ib, 1u, &seq) == kIOReturnSuccess);
    const uint32_t endIdx = rings[GpuRings::Desktop].writeIndex();
    CHECK(endIdx == (11u + BaldurA840Ring::ResetWords + 4u + 31u));
    const uint32_t badPseudo = a840Pm4Type7(A8XX_PM4_CP_SET_PSEUDO_REG, 12u);
    const uint32_t badAmble = a840Pm4Type7(A8XX_PM4_CP_SET_AMBLE, 3u);
    const uint32_t badYield = a840Pm4Type7(A8XX_PM4_CP_CONTEXT_SWITCH_YIELD, 4u);
    for (uint32_t i = 0; i < endIdx; ++i) {
        CHECK(cap->ring[i] != badPseudo);
        CHECK(cap->ring[i] != badAmble);
        CHECK(cap->ring[i] != badYield);
    }

    /* pairClocks() ends with 2-word CP_THREAD_CONTROL(BOTH) and NO yield. */
    rings.restart();
    cap->autoCompleteClock = true;
    BaldurA840ClockPair pair{};
    CHECK(rings.pairClocks(&cap->clockSlot, 0x00620ff8ull, GpuNsToAbs(50000000ull), &pair) == kIOReturnSuccess);
    CHECK(rings[GpuRings::Desktop].writeIndex() == 26u);
    CHECK(cap->ring[24] == a840Pm4Type7(A8XX_PM4_CP_THREAD_CONTROL, 1u));
    CHECK(cap->ring[25] == A8XX_CP_THREAD_BOTH);

    rings.cancelAndDrainAlarm();
    HostShutdown();
    delete cap;

    /* Verify GpuScheduler::tick() probe semantics:
     * - multi-ring mode submits empty probe on the OTHER ring (0->1, 1->0) to test preemption yield;
     * - single-ring mode never submits onto ring 1 (returns true, leaving hang detection to fence-stall). */
    struct TickRings final : GpuRings {
        unsigned cur = 0;
        bool single = false;
        int lastSubmitRing = -1;
        uint32_t seqno[Count]{};
        uint32_t done[Count]{};
        GpuTimes sw{};
        IOReturn submit(unsigned ring, uint32_t, const GpuIb *, unsigned, uint32_t *seq) override
        {
            lastSubmitRing = int(ring);
            *seq = ++seqno[ring];
            return kIOReturnSuccess;
        }
        uint32_t completed(unsigned ring) const override { return done[ring]; }
        void look() override {}
        unsigned current() const override { return cur; }
        void enter(unsigned, uint64_t) override {}
        uint64_t used(unsigned) const override { return 0; }
        void stop() override {}
        GpuTimes &switches() override { return sw; }
        bool singleRing() const override { return single; }
    };

    /* 1. Single-ring: non-Desktop client routes to ring 0; tick() never touches ring 1. */
    {
        TickRings tr;
        tr.cur = 0u;
        tr.single = true;
        GpuScheduler sched;
        CHECK(sched.init(&tr));
        GpuConnection conn{};
        GpuTimeline q{};
        GpuJob job{};
        job.owner = &conn;
        job.queue = &q;
        job.value = 1u;
        job.context = 5u;
        job.desktop = false; /* non-Desktop client must still route to ring 0 in single-ring mode */
        sched.add(&job);
        bool placed = false;
        CHECK(sched.place(&placed) == kIOReturnSuccess && placed);
        CHECK(tr.lastSubmitRing == 0);
        tr.lastSubmitRing = -1;
        CHECK(sched.tick());
        CHECK(sched.tick());
        CHECK(tr.lastSubmitRing == -1);
    }
    /* 2. Multi-ring: tick() submits preemption probe on the opposite ring (0->1, 1->0). */
    for (unsigned targetRing : {0u, 1u}) {
        TickRings tr;
        tr.cur = targetRing;
        tr.single = false;
        GpuScheduler sched;
        CHECK(sched.init(&tr));
        GpuConnection conn{};
        GpuTimeline q{};
        GpuJob job{};
        job.owner = &conn;
        job.queue = &q;
        job.value = 1u;
        job.context = 5u;
        job.desktop = (targetRing == 0u);
        sched.add(&job);
        bool placed = false;
        CHECK(sched.place(&placed) == kIOReturnSuccess && placed);
        CHECK(tr.lastSubmitRing == int(targetRing));
        tr.lastSubmitRing = -1;
        CHECK(sched.tick());
        CHECK(tr.lastSubmitRing == -1);
        CHECK(sched.tick());
        CHECK(tr.lastSubmitRing == int(targetRing == 0u ? 1u : 0u));
    }
    std::printf("PASS: single-ring mode (routing + no pseudo/amble/yield + tick guard)\n");
}

} // namespace

int main()
{
    testPwrupTablesAndBuilder();
    testGoldenBeginPrologueAndPairClocks();
    testSingleRingAndSchedulerTickFix();
    testWaitSurfaceMemoryContract();
    HostShutdown();
    if (failures) {
        std::fprintf(stderr, "FAIL: %d checks failed\n", failures);
        return 1;
    }
    return 0;
}
