// SPDX-License-Identifier: MIT
// Golden PM4 word assertions, preemption layout/Record ABI checks, AHB fence
// non-blocking retry test, and shared-descriptor waitSurfaceMemory tests for
// BaldurTurnipGpu (TB323FU / SM8850P Adreno 840v2).
#include "BaldurA840FenceTracker.h"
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
    CHECK(rig.device.waitSurfaceMemory(sharedMem, GpuDeadlineAfterNs(50000000ull), nullptr) == kIOReturnSuccess);

    /* v1.2.0 idle list / purgeable / memory-short transitions:
     * 1. After idle ticks without memory pressure, both surfaces remain wired on idle_[false] and waitSurfaceMemory succeeds.
     * 2. Marking surfA purgeable moves it to idle_[true] and unpins it on tick without breaking waitSurfaceMemory.
     * 3. Under HostMemoryShort(true), surfB unpins to Cold; waitSurfaceMemory still tracks it until handles close and destroy runs. */
    rig.ticks(4);
    CHECK(sharedPages->wired == 2u);
    CHECK(rig.device.waitSurfaceMemory(sharedMem, GpuDeadlineAfterNs(1000000ull), &run) == kIOReturnSuccess);

    Rig::surfaces()[101]->setPurgeable(IOSurface::Volatile);
    rig.ticks(3);
    CHECK(sharedPages->wired == 1u);
    CHECK(rig.device.waitSurfaceMemory(sharedMem, GpuDeadlineAfterNs(1000000ull), &run) == kIOReturnSuccess);

    rig.squeeze();
    CHECK(sharedPages->wired == 0u);
    CHECK(rig.device.waitSurfaceMemory(sharedMem, GpuDeadlineAfterNs(1000000ull), &run) == kIOReturnSuccess);

    /* Re-submitting re-wires from Cold and waitSurfaceMemory blocks until completion again. */
    CHECK(app.submit(q.handle, {{app.ib(0)}, {{boA.handle, GpuSurfaceWrite, 0u}}}) == 3u);
    rig.settle();
    CHECK(sharedPages->wired == 1u);
    CHECK(rig.device.waitSurfaceMemory(sharedMem, GpuNow(), &run) == kIOReturnTimeout);
    CHECK(rig.step());
    rig.interrupt();
    CHECK(rig.device.waitSurfaceMemory(sharedMem, GpuDeadlineAfterNs(50000000ull), &run) == kIOReturnSuccess);

    app.quit();
    rig.settle();
    /* After connection close + sweep destroys both GpuSurface entries, waitSurfaceMemory returns NotFound (no UAF). */
    CHECK(rig.device.waitSurfaceMemory(sharedMem, GpuDeadlineAfterNs(1000000ull), &run) == kIOReturnNotFound);
    untracked->release();
    sharedMem->release();
    sharedMem->release();
    std::printf("PASS: waitSurfaceMemory contract (untracked/NotFound, shared desc, non-Desktop ring, v1.2.0 idle/purgeable/cold/destroy)\n");
}

void testSegmentedSpaceAndMapFromPool()
{
    HostManualCalls(true);
    Rig rig;
    Client app(rig, "seg-space", false);
    /* 6 MiB crosses three 2 MiB L3 table boundaries (512 * 4 KiB pieces). */
    constexpr uint64_t kBytes = UINT64_C(6) << 20;
    GpuBoCreated bo{};
    CHECK(app.create(&bo, {0, kBytes, GpuBoNew, 0}) == kIOReturnSuccess);
    CHECK(bo.bytes == kBytes);

    /* Verify GpuSpace::lookup() sees valid leaf descriptors across every 2 MiB segment. */
    for (uint64_t off = 0; off < kBytes; off += (UINT64_C(1) << 20)) {
        uint64_t desc = 0;
        CHECK(rig.space.lookup(bo.iova + off, &desc) == kIOReturnSuccess);
        CHECK((desc & 3u) == 3u);
    }
    uint64_t lastDesc = 0;
    CHECK(rig.space.lookup(bo.iova + kBytes - GpuPageSize, &lastDesc) == kIOReturnSuccess);
    CHECK((lastDesc & 3u) == 3u);

    CHECK(rig.device.closeHandle(app.c, bo.handle) == kIOReturnSuccess);
    rig.settle();
    /* After segmented unmap, lookup reports cleared/invalid leaf descriptors across all pieces. */
    uint64_t goneDesc = 0xDEADu;
    CHECK(rig.space.lookup(bo.iova, &goneDesc) == kIOReturnSuccess && goneDesc == 0u);
    goneDesc = 0xDEADu;
    CHECK(rig.space.lookup(bo.iova + kBytes - GpuPageSize, &goneDesc) == kIOReturnSuccess && goneDesc == 0u);

    app.quit();
    rig.settle();
    std::printf("PASS: GpuSpace v1.2.0 segmented map/unmap (ArmSmmu4KPagedMapFromPool) + lookup across 6 MiB\n");
}

void testRebindRollbackAndSmmuDoubleFaultQuarantine()
{
    /* 1. dsflash P1-3: GpuSpace::rebind() partial OOM failure rolls back newly mapped
     * prefix + flushes TLB + restores hollow zero-page entries so subsequent rebind/unmap
     * never hits ArmSmmu4KStateMismatch. */
    {
        HostManualCalls(true);
        Rig rig;
        Client app(rig, "rebind-oom", false);
        const GpuQueueCreated q = app.queue();
        const GpuBoCreated sparse = app.bo(64 * Page, GpuBoSparse);
        const GpuBoCreated mem = app.bo(8 * Page, GpuBoCached);
        auto *words = reinterpret_cast<uint32_t *>(mem.cpu);
        words[0] = 0x11112222u;
        words[2 * (Page / 4u)] = 0x33334444u;

        /* Prime TLB on target sparse pages before rebind. */
        CHECK(rig.load(sparse.iova) == 0u);
        CHECK(rig.load(sparse.iova + 4 * Page) == 0u);

        /* Allow piece 0's put() to succeed, then inject OOM on piece 1's put(). */
        rig.space.testFailPutAfter(1);
        CHECK(app.bind(q.handle, {sparse.handle, mem.handle, {{0, 0, 2}, {4, 2, 2}}}) == 1u);
        rig.settle();

        /* Space must remain alive, and BOTH pieces must be rolled back to hollow zeros (no half-map). */
        CHECK(!rig.space.dead());
        CHECK(rig.load(sparse.iova) == 0u);
        CHECK(rig.load(sparse.iova + Page) == 0u);
        CHECK(rig.load(sparse.iova + 4 * Page) == 0u);
        CHECK(rig.load(sparse.iova + 5 * Page) == 0u);

        /* Subsequent valid rebind on the exact same pieces must succeed without StateMismatch. */
        CHECK(app.bind(q.handle, {sparse.handle, mem.handle, {{0, 0, 2}, {4, 2, 2}}}) == 2u);
        rig.settle();
        CHECK(!rig.space.dead());
        CHECK(rig.load(sparse.iova) == 0x11112222u);
        CHECK(rig.load(sparse.iova + 4 * Page) == 0x33334444u);

        app.quit();
        rig.settle();
        CHECK(!rig.space.dead());
    }

    /* 2. GPT P1-6 + rereview P1: SMMU TLBSYNC timeout + S2CR isolation readback double failure
     * must:
     *  - mark space.dead(), dmaQuarantined(), AND trigger device.lost() outside locks;
     *  - keep already-mapped BO / IOSurface physical pages wired & charged against wiredBytes();
     *  - reject submissions on already-existing IBs with onRing() == 0;
     *  - under 16-page budget, reject 8 consecutive 4-page BO allocations with kIOReturnNotReady
     *    and ZERO net resident page leak (ram.resident() delta == 0, wirings delta == 0);
     *  - reject reserveAt() on the previously released IOVA and reserve() on new ranges. */
    {
        HostManualCalls(true);
        Rig rig(16 * Page);
        Client app(rig, "smmu-double-fault", false);
        const GpuQueueCreated q = app.queue();
        const GpuIb existingIb = app.ib(0x42u); /* 1 page BO already mapped & readable */
        const GpuBoCreated bo = app.bo(4 * Page, GpuBoCached);
        const uint64_t boIova = bo.iova;
        Pages *boPages = Pages::newest;
        CHECK(boPages && boPages->wired == 1u);

        auto surfPages = std::make_shared<Pages>(2 * Page);
        auto *surfMem = new IOMemoryDescriptor(surfPages, kIODirectionInOut);
        Rig::surfaces()[201] = std::make_unique<IOSurface>(surfMem, 0, 2 * Page, std::set<void *>{&app.task});
        (void)app.import(201);
        rig.settle();
        CHECK(surfPages->wired == 1u);

        /* Inject double fault: TLBI flush times out AND stream fault verification returns false. */
        rig.fail_flush = true;
        rig.fail_fault_verify = true;

        CHECK(rig.device.closeHandle(app.c, bo.handle) == kIOReturnSuccess);
        rig.settle();

        CHECK(rig.space.dead());
        CHECK(!rig.space.dmaIsolated());
        CHECK(rig.space.dmaQuarantined());
        CHECK(rig.device.lost());
        CHECK(app.page->lost == 1u);
        /* Old mapped BO stays wired and charged in wiredBytes(). */
        CHECK(boPages->wired >= 1u);
        CHECK(rig.device.wiredBytes() >= 4 * Page);

        /* Existing IB submission must be rejected and nothing placed on any ring. */
        uint64_t subVal = 0;
        CHECK(app.submit(q.handle, {{existingIb}}, &subVal) != kIOReturnSuccess);
        rig.settle();
        CHECK(rig.onRing() == 0u);

        /* 8 consecutive 4-page BO allocations under 16-page budget: all NotReady, ZERO new page leak! */
        const size_t residentBefore = ram.resident();
        const size_t wiringsBefore = Pages::wirings.size();
        for (int i = 0; i < 8; ++i) {
            GpuBoCreated created{};
            CHECK(app.create(&created, {0, 4 * Page, GpuBoNew, GpuBoCached}) == kIOReturnNotReady);
            CHECK(created.handle == 0u);
        }
        rig.settle();
        CHECK(ram.resident() == residentBefore);
        CHECK(Pages::wirings.size() == wiringsBefore);

        /* Dead/quarantined space must refuse reserveAt() on released IOVA and reserve(). */
        GpuRange reuseRange{};
        CHECK(rig.space.reserveAt(&reuseRange, boIova, 4 * Page) == kIOReturnNotReady);
        CHECK(rig.space.reserve(&reuseRange, 4 * Page) == kIOReturnNotReady);

        app.quit();
        rig.settle();
        /* Both BO and IOSurface physical pages MUST remain wired (quarantined), never unwired! */
        CHECK(boPages->wired >= 1u);
        CHECK(surfPages->wired >= 1u);
        surfMem->release();
    }

    /* 3. Control case: single fault (TLBSYNC fails, S2CR readback confirms stream fault isolation)
     * marks space dead but NOT quarantined, so physical pages ARE cleanly unwired. */
    {
        HostManualCalls(true);
        Rig rig;
        Client app(rig, "smmu-single-fault", false);
        const GpuBoCreated bo = app.bo(2 * Page, GpuBoCached);
        bool boUnwired = false;
        CHECK(Pages::newest && Pages::newest->wired == 1u);
        Pages::newest->unwired = [&] { boUnwired = true; };

        auto surfPages = std::make_shared<Pages>(2 * Page);
        auto *surfMem = new IOMemoryDescriptor(surfPages, kIODirectionInOut);
        Rig::surfaces()[202] = std::make_unique<IOSurface>(surfMem, 0, 2 * Page, std::set<void *>{&app.task});
        (void)app.import(202);
        rig.settle();
        CHECK(surfPages->wired == 1u);

        rig.fail_flush = true;
        rig.fail_fault_verify = false;

        CHECK(rig.device.closeHandle(app.c, bo.handle) == kIOReturnSuccess);
        app.quit();
        rig.settle();

        CHECK(rig.space.dead());
        CHECK(rig.space.dmaIsolated());
        CHECK(!rig.space.dmaQuarantined());
        CHECK(boUnwired);
        CHECK(surfPages->wired == 0u);
        surfMem->release();
    }

    /* 4. Double fault while an in-flight Desktop IB is still on the ring:
     * watchdog ticks must NOT enqueue any empty switch-probes (onRing stays 1),
     * and repeated setBoState(Empty) on a quarantined BO must be idempotent (no owner->bytes underflow). */
    {
        HostManualCalls(true);
        Rig rig;
        Client desktop(rig, "desktop-inflight", true);
        Client victim(rig, "victim-bo", false);

        const GpuBoCreated ibBo = desktop.bo(Page, GpuBoCached);
        const GpuQueueCreated dq = desktop.queue();
        GpuIb ib = {ibBo.iova, 1u, 0u};
        uint64_t seqVal = 0;
        CHECK(desktop.submit(dq.handle, {{ib}}, &seqVal) == kIOReturnSuccess);
        rig.settle();
        CHECK(rig.onRing() == 1u);

        const GpuBoCreated bo = victim.bo(4 * Page, GpuBoCached);
        rig.fail_flush = true;
        rig.fail_fault_verify = true;

        uint32_t before = 0;
        const GpuBoState reqEmpty = {bo.handle, GpuBoEmpty, 0};
        CHECK(rig.device.setBoState(victim.c, reqEmpty, &before) == kIOReturnSuccess);
        rig.settle();
        CHECK(rig.space.dead());
        CHECK(rig.space.dmaQuarantined());
        CHECK(rig.device.lost());
        CHECK(victim.c->bytes == 0u);
        const uint64_t wiredAfterFirst = rig.device.wiredBytes();
        CHECK(wiredAfterFirst >= 4 * Page);

        /* Watchdog ticks must NOT push empty switch-probes onto rings. */
        for (int t = 0; t < 4; ++t) {
            rig.device.tick();
            rig.settle();
            CHECK(rig.onRing() == 1u);
        }

        /* Second Empty request must NOT underflow victim.c->bytes or double-unback; Keep must fail. */
        CHECK(rig.device.setBoState(victim.c, reqEmpty, &before) == kIOReturnSuccess);
        rig.settle();
        CHECK(victim.c->bytes == 0u);
        CHECK(rig.device.wiredBytes() == wiredAfterFirst);
        const GpuBoState reqKeep = {bo.handle, GpuBoKeep, 0};
        CHECK(rig.device.setBoState(victim.c, reqKeep, &before) == kIOReturnNotReady);

        victim.quit();
        desktop.quit();
        rig.settle();
    }

    /* 5. Unplaced job waiting on an unsignaled event when device loses (single-fault isolated):
     * both clients exit cleanly, pages_done reaches 2, wiredBytes drops to 0, onRing == 0. */
    {
        HostManualCalls(true);
        Rig rig;
        Client waiter(rig, "waiter-unplaced", false);
        Client trigger(rig, "trigger-fault", false);

        const GpuBoCreated ibBo = waiter.bo(Page, GpuBoCached);
        const GpuQueueCreated wq = waiter.queue();
        const GpuEventCreated ev = waiter.event(0);
        GpuIb ib = {ibBo.iova, 1u, 0u};
        uint64_t seqVal = 0;
        CHECK(waiter.submit(wq.handle, {{ib}, {}, {{ev.handle, 1}}, {}}, &seqVal) == kIOReturnSuccess);
        rig.settle();
        CHECK(rig.onRing() == 0u);

        const GpuBoCreated bo = trigger.bo(Page, GpuBoCached);
        rig.fail_flush = true;
        rig.fail_fault_verify = false;
        CHECK(rig.device.closeHandle(trigger.c, bo.handle) == kIOReturnSuccess);
        rig.settle();

        CHECK(rig.space.dead());
        CHECK(rig.device.lost());
        CHECK(rig.onRing() == 0u);

        waiter.quit();
        trigger.quit();
        rig.settle();
        for (int t = 0; t < 3; ++t) {
            rig.device.tick();
            rig.settle();
        }
        CHECK(rig.onRing() == 0u);
        CHECK(rig.pages_done == 2u);
        CHECK(rig.device.wiredBytes() == 0u);
    }

    std::printf("PASS: GpuSpace::rebind OOM rollback + SMMU double-fault physical page quarantine\n");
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
        bool placed = false, ended = false;
        CHECK(sched.place(&placed, &ended) == kIOReturnSuccess && placed && !ended);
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
        bool placed = false, ended = false;
        CHECK(sched.place(&placed, &ended) == kIOReturnSuccess && placed && !ended);
        CHECK(tr.lastSubmitRing == int(targetRing));
        tr.lastSubmitRing = -1;
        CHECK(sched.tick());
        CHECK(tr.lastSubmitRing == -1);
        CHECK(sched.tick());
        CHECK(tr.lastSubmitRing == int(targetRing == 0u ? 1u : 0u));
    }
    std::printf("PASS: single-ring mode (routing + no pseudo/amble/yield + tick guard)\n");
}

void testSharedEventDeviceLossAndCleanup()
{
    /* 1. v1.3.0 IOSurfaceSharedEvent end-to-end on BaldurA840Rings:
     *    wait refuses shared event; external signal unblocks job & signals output shared event. */
    {
        HostManualCalls(true);
        Rig rig;
        Client a(rig, "se-a", false), b(rig, "se-b", true);
        IOSurfaceSharedEvent *inSe = Rig::sharedEvent(301, {&a.task}, 0);
        IOSurfaceSharedEvent *outSe = Rig::sharedEvent(302, {&a.task, &b.task}, 0);
        const GpuEventCreated inEv = a.importEvent(301);
        const GpuEventCreated outEv = a.importEvent(302);
        const GpuQueueCreated qa = a.queue();
        /* GpuMethodWait must refuse IOSurfaceSharedEvent handles. */
        CHECK(a.wait({{inEv.handle, 1}}, GpuNow()) == kIOReturnBadArgument);

        /* Job waits on inSe==2 and signals outSe==5. */
        a.submit(qa.handle, {{a.ib(0x71u)}, {}, {{inEv.handle, 2}}, {{outEv.handle, 5}}});
        rig.settle();
        CHECK(rig.onRing() == 0u);
        CHECK(outSe->completedValue() == 0u);

        /* External signal reaches 2 -> notifies GpuDevice -> job enters ring and completes -> outSe==5. */
        inSe->signal(2);
        rig.settle();
        CHECK(rig.onRing() == 1u);
        rig.run();
        CHECK(rig.ran == std::vector<uint32_t>{0x71u});
        CHECK(outSe->completedValue() == 5u);
        a.quit();
        b.quit();
        rig.settle();
        CHECK(rig.device.wiredBytes() == 0u);
    }

    /* 2. v1.3.0 IOSurfaceSharedEvent held job + BALDUR SMMU fault device loss + client exit:
     *    both clients drain cleanly with zero page/event leaks (Rig destructor checks refs==1). */
    {
        HostManualCalls(true);
        Rig rig;
        Client waiter(rig, "se-waiter", false);
        Client trigger(rig, "se-trigger", false);
        IOSurfaceSharedEvent *se = Rig::sharedEvent(303, {&waiter.task}, 0);
        const GpuEventCreated ev = waiter.importEvent(303);
        const GpuQueueCreated wq = waiter.queue();
        waiter.submit(wq.handle, {{waiter.ib(0x88u)}, {}, {{ev.handle, 9}}, {}});
        rig.settle();
        CHECK(rig.onRing() == 0u);
        CHECK(se->pendingCount() == 1u);

        const GpuBoCreated bo = trigger.bo(Page, GpuBoCached);
        rig.fail_flush = true;
        rig.fail_fault_verify = false;
        CHECK(rig.device.closeHandle(trigger.c, bo.handle) == kIOReturnSuccess);
        rig.settle();
        CHECK(rig.space.dead() && rig.device.lost() && rig.onRing() == 0u);

        waiter.quit();
        trigger.quit();
        rig.settle();
        for (int t = 0; t < 3; ++t) {
            rig.device.tick();
            rig.settle();
        }
        CHECK(rig.onRing() == 0u);
        CHECK(rig.pages_done == 2u);
        CHECK(rig.device.wiredBytes() == 0u);
        se->discardPending();
        CHECK(se->references == 1);
    }

    std::printf("PASS: v1.3.0 IOSurfaceSharedEvent + BALDUR device-loss cleanup\n");
}

void testAbortUnplacedMarkingGuardAndPreLossEventSignal()
{
    /* (a) GpuScheduler::abortUnplacedClosed() MUST skip closed-owner jobs with marking==true
     *     (preventing UAF while mark() runs outside lock_), drain marking==false closed-owner
     *     jobs directly via returned list (NOT done_), leave open-owner jobs untouched, and
     *     never advance timelines. */
    {
        struct NullRings final : GpuRings {
            GpuTimes sw{};
            IOReturn submit(unsigned, uint32_t, const GpuIb *, unsigned, uint32_t *) override { return kIOReturnSuccess; }
            uint32_t completed(unsigned) const override { return 0u; }
            void look() override {}
            unsigned current() const override { return 0u; }
            void enter(unsigned, uint64_t) override {}
            uint64_t used(unsigned) const override { return 0u; }
            void stop() override {}
            GpuTimes &switches() override { return sw; }
            bool singleRing() const override { return false; }
        };

        NullRings nr;
        GpuScheduler sched;
        CHECK(sched.init(&nr));

        GpuConnection closedConn{};
        closedConn.closed = true;
        GpuConnection openConn{};
        openConn.closed = false;
        GpuTimeline qClosed{}, qOpen{};

        GpuJob jPendingDone{};
        jPendingDone.owner = &closedConn;
        jPendingDone.queue = &qClosed;
        jPendingDone.value = 1u;
        jPendingDone.marking = false;

        GpuJob jPendingMarking{};
        jPendingMarking.owner = &closedConn;
        jPendingMarking.queue = &qClosed;
        jPendingMarking.value = 2u;
        jPendingMarking.marking = true;

        GpuJob jPendingOpen{};
        jPendingOpen.owner = &openConn;
        jPendingOpen.queue = &qOpen;
        jPendingOpen.value = 1u;
        jPendingOpen.marking = false;

        GpuJob jBindDone{};
        jBindDone.owner = &closedConn;
        jBindDone.queue = &qClosed;
        jBindDone.value = 3u;
        jBindDone.ranges = 1u;
        jBindDone.marking = false;

        GpuJob jBindMarking{};
        jBindMarking.owner = &closedConn;
        jBindMarking.queue = &qClosed;
        jBindMarking.value = 4u;
        jBindMarking.ranges = 1u;
        jBindMarking.marking = true;

        sched.add(&jPendingDone);
        sched.add(&jPendingMarking);
        sched.add(&jPendingOpen);
        sched.add(&jBindDone);
        sched.add(&jBindMarking);

        /* First abort: drains only marking==false closed-owner jobs from pending_ and binds_. */
        GpuJob *aborted = sched.abortUnplacedClosed();
        CHECK(aborted == &jPendingDone);
        CHECK(aborted->skipped);
        CHECK(aborted->next == &jBindDone);
        CHECK(jBindDone.skipped);
        CHECK(jBindDone.next == nullptr);
        /* Must NOT pollute done_ or advance timelines. */
        CHECK(sched.takeDone() == nullptr);
        CHECK(qClosed.reached() == 0u);
        CHECK(qOpen.reached() == 0u);
        /* marking==true closed-owner jobs and open-owner job must remain queued. */
        CHECK(!jPendingMarking.skipped);
        CHECK(!jBindMarking.skipped);
        CHECK(!jPendingOpen.skipped);
        std::vector<GpuJob *> remainingPending;
        sched.eachPending([&](GpuJob *j) { remainingPending.push_back(j); });
        CHECK(remainingPending.size() == 2u);
        CHECK(remainingPending[0] == &jPendingMarking);
        CHECK(remainingPending[1] == &jPendingOpen);

        /* Once mark() finishes and clears marking with release, second abort drains them. */
        __atomic_store_n(&jPendingMarking.marking, false, __ATOMIC_RELEASE);
        __atomic_store_n(&jBindMarking.marking, false, __ATOMIC_RELEASE);
        GpuJob *aborted2 = sched.abortUnplacedClosed();
        CHECK(aborted2 == &jPendingMarking);
        CHECK(jPendingMarking.skipped);
        CHECK(aborted2->next == &jBindMarking);
        CHECK(jBindMarking.skipped);
        CHECK(jBindMarking.next == nullptr);
        CHECK(sched.takeDone() == nullptr);
        CHECK(qClosed.reached() == 0u);

        /* Open connection's job remains untouched; subsequent abort returns nullptr. */
        CHECK(sched.abortUnplacedClosed() == nullptr);
        remainingPending.clear();
        sched.eachPending([&](GpuJob *j) { remainingPending.push_back(j); });
        CHECK(remainingPending.size() == 1u && remainingPending[0] == &jPendingOpen);
    }

    /* (b) GpuDevice::drainLostUnplaced() MUST preserve event_signal on genuine pre-loss
     *     completed jobs sitting in done_ while NEVER signaling output shared events on
     *     aborted unplaced jobs. */
    {
        HostManualCalls(true);
        Rig rig;
        Client producer(rig, "preloss-prod", false);
        Client waiter(rig, "postloss-waiter", false);

        IOSurfaceSharedEvent *outSeDone = Rig::sharedEvent(310, {&producer.task}, 0);
        IOSurfaceSharedEvent *inSeHold = Rig::sharedEvent(311, {&waiter.task}, 0);
        IOSurfaceSharedEvent *outSeAborted = Rig::sharedEvent(312, {&waiter.task}, 0);

        const GpuEventCreated evDone = producer.importEvent(310);
        const GpuEventCreated evHold = waiter.importEvent(311);
        const GpuEventCreated evAborted = waiter.importEvent(312);
        const GpuQueueCreated qp = producer.queue();
        const GpuQueueCreated qw = waiter.queue();

        /* Producer submits a job signaling outSeDone=7; waiter submits a held job signaling outSeAborted=9. */
        producer.submit(qp.handle, {{producer.ib(0x91u)}, {}, {}, {{evDone.handle, 7}}});
        waiter.submit(qw.handle, {{waiter.ib(0x92u)}, {}, {{evHold.handle, 1}}, {{evAborted.handle, 9}}});
        rig.settle();
        CHECK(rig.onRing() == 1u);

        /* Producer's job genuinely finishes on hardware and fence interrupt pushes it to done_,
         * BEFORE retired() runs! */
        CHECK(rig.step());
        rig.device.completed();
        CHECK(outSeDone->completedValue() == 0u);
        CHECK(outSeAborted->completedValue() == 0u);

        /* Device loss triggers drainLostUnplaced() directly while producer's job is still in done_. */
        rig.device.lose();
        /* Genuine pre-loss hardware completion MUST have signaled outSeDone=7! */
        CHECK(outSeDone->completedValue() == 7u);
        CHECK(outSeAborted->completedValue() == 0u);

        /* Closing waiter drains its unplaced held job via abortUnplacedClosed() WITHOUT signaling outSeAborted. */
        waiter.quit();
        producer.quit();
        rig.settle();
        CHECK(outSeDone->completedValue() == 7u);
        CHECK(outSeAborted->completedValue() == 0u);
        CHECK(rig.onRing() == 0u);
        CHECK(rig.pages_done == 2u);
        CHECK(rig.device.wiredBytes() == 0u);
        inSeHold->discardPending();
        CHECK(outSeDone->references == 1);
        CHECK(inSeHold->references == 1);
        CHECK(outSeAborted->references == 1);
    }

    std::printf("PASS: P0-1 abortUnplacedClosed marking guard + drainLostUnplaced pre-loss event_signal preservation\n");
}

void testPerRingFenceTracker()
{
    static_assert(BaldurPerRingFenceTracker::kRingCount == GpuRings::Count,
                  "fence tracker ring count must match GpuRings::Count");
    auto done = [](uint32_t retired, uint32_t target) -> bool {
        return static_cast<int32_t>(retired - target) >= 0;
    };

    /* 1. Idle rings return retired == issued with zero queue growth. */
    {
        BaldurPerRingFenceTracker tracker;
        tracker.reset();
        const uint32_t sub[4] = {0u, 0x40000000u, 0x80000000u, 0xc0000000u};
        const uint32_t ret[4] = {0u, 0x40000000u, 0x80000000u, 0xc0000000u};
        for (int i = 0; i < 10; ++i) {
            uint32_t issued = 99u, retired = 99u;
            tracker.query(sub, ret, &issued, &retired);
            CHECK(issued == 0u);
            CHECK(retired == 0u);
            CHECK(done(retired, issued));
            CHECK(tracker.pendingCount() == 0u);
        }
    }

    /* 2. Exact Codex P1-5 counterexample: Ring 1 has 1 in-flight job (0/1), display captures
     *    fenceTarget; Ring 0 submits & completes 1/1, 2/2, ..., 50/50 unrelated jobs.
     *    int32_t(retired - fenceTarget) < 0 MUST hold the entire time, and flip true
     *    immediately once Ring 1 completes (even while Ring 0 has a new 50/51 in-flight job!). */
    {
        BaldurPerRingFenceTracker tracker;
        tracker.reset();
        uint32_t sub[4] = {0u, 1u, 0u, 0u};
        uint32_t ret[4] = {0u, 0u, 0u, 0u};
        uint32_t issued = 0u, retired = 0u;
        tracker.query(sub, ret, &issued, &retired);
        const uint32_t fenceTarget = issued;
        CHECK(!done(retired, fenceTarget));
        CHECK(tracker.pendingCount() == 1u);

        /* Repeated polling with unchanged state must reuse tail without growing queue. */
        for (int p = 0; p < 16; ++p) {
            uint32_t pollIssued = 0u, pollRetired = 0u;
            tracker.query(sub, ret, &pollIssued, &pollRetired);
            CHECK(pollIssued == fenceTarget);
            CHECK(!done(pollRetired, fenceTarget));
            CHECK(tracker.pendingCount() == 1u);
        }

        /* Ring 0 completes 1/1 .. 50/50 while Ring 1 stays 0/1: NEVER false-positive! */
        for (uint32_t k = 1u; k <= 50u; ++k) {
            sub[0] = k;
            ret[0] = k;
            tracker.query(sub, ret, &issued, &retired);
            CHECK(!done(retired, fenceTarget));
            CHECK(tracker.pendingCount() <= BaldurPerRingFenceTracker::kCapacity);
        }

        /* Ring 1 completes (1/1) while Ring 0 simultaneously has a brand-new in-flight job (50/51):
         * fenceTarget MUST flip done immediately, while the newly issued barrier remains pending. */
        sub[0] = 51u;
        ret[0] = 50u;
        sub[1] = 1u;
        ret[1] = 1u;
        tracker.query(sub, ret, &issued, &retired);
        CHECK(done(retired, fenceTarget));
        CHECK(!done(retired, issued));
        CHECK(tracker.pendingCount() == 1u);

        /* Ring 0 completes job 51: new barrier retires and queue empties. */
        const uint32_t ring0Target = issued;
        ret[0] = 51u;
        tracker.query(sub, ret, &issued, &retired);
        CHECK(done(retired, ring0Target));
        CHECK(issued == retired);
        CHECK(tracker.pendingCount() == 0u);
    }

    /* 3. Queue-full coalescing with 45 distinct snapshots: never drop unretired head barriers,
     *    never shrink coalesced tail targets, and never false-positive. */
    {
        BaldurPerRingFenceTracker tracker;
        tracker.reset();
        uint32_t sub[4] = {0u, 0u, 0u, 0u};
        uint32_t ret[4] = {0u, 0u, 0u, 0u};
        uint32_t targets[45]{};
        for (uint32_t i = 0u; i < 45u; ++i) {
            sub[0] = i + 1u;
            sub[1] = (i == 0u) ? 1u : (i + 1u);
            sub[2] = (i / 2u) + 1u;
            sub[3] = (i / 3u) + 1u;
            uint32_t issued = 0u, retired = 0u;
            tracker.query(sub, ret, &issued, &retired);
            targets[i] = issued;
            CHECK(!done(retired, targets[0]));
            CHECK(!done(retired, targets[i]));
            CHECK(tracker.pendingCount() <= BaldurPerRingFenceTracker::kCapacity);
            if (i >= BaldurPerRingFenceTracker::kCapacity) {
                CHECK(tracker.pendingCount() == BaldurPerRingFenceTracker::kCapacity);
                CHECK(targets[i] == targets[BaldurPerRingFenceTracker::kCapacity - 1u]);
            }
        }

        /* Complete Ring 0, 2, 3 fully while Ring 1 only reaches 10 (head target[1]=1 is met,
         * so barriers 0..9 retire, while barrier 10 requiring Ring1=11 MUST stay pending!). */
        ret[0] = sub[0];
        ret[1] = 10u;
        ret[2] = sub[2];
        ret[3] = sub[3];
        uint32_t issued = 0u, retired = 0u;
        tracker.query(sub, ret, &issued, &retired);
        for (uint32_t i = 0u; i < 10u; ++i) {
            CHECK(done(retired, targets[i]));
        }
        for (uint32_t i = 10u; i < 45u; ++i) {
            CHECK(!done(retired, targets[i]));
        }

        /* Complete Ring 1 to 44 (one short of coalesced tail target 45): barriers 10..30 retire,
         * coalesced tail barrier (31..44) MUST still remain pending! */
        ret[1] = 44u;
        tracker.query(sub, ret, &issued, &retired);
        for (uint32_t i = 0u; i < 31u; ++i) {
            CHECK(done(retired, targets[i]));
        }
        for (uint32_t i = 31u; i < 45u; ++i) {
            CHECK(!done(retired, targets[i]));
        }
        CHECK(tracker.pendingCount() == 1u);

        /* Finally complete Ring 1 to 45: coalesced tail retires and queue drains to 0. */
        ret[1] = 45u;
        tracker.query(sub, ret, &issued, &retired);
        for (uint32_t i = 0u; i < 45u; ++i) {
            CHECK(done(retired, targets[i]));
        }
        CHECK(issued == retired);
        CHECK(tracker.pendingCount() == 0u);
    }

    /* 4. 32-bit sequence wraparound (0xfffffffe -> 0x00000002) across multiple rings. */
    {
        BaldurPerRingFenceTracker tracker;
        tracker.reset();
        uint32_t sub[4] = {0xfffffffeu, 0xffffffffu, 0xfffffffeu, 0x00000000u};
        uint32_t ret[4] = {0xfffffffeu, 0xfffffffeu, 0xfffffffeu, 0x00000000u};
        uint32_t issued = 0u, retired = 0u;
        tracker.query(sub, ret, &issued, &retired);
        const uint32_t t1 = issued;
        CHECK(!done(retired, t1));

        /* Ring 0 wraps past 0xffffffff -> 0x00000002 while Ring 1 is still stuck at 0xfffffffe. */
        for (uint32_t step = 0u; step < 4u; ++step) {
            sub[0] = 0xffffffffu + step;
            ret[0] = sub[0];
            tracker.query(sub, ret, &issued, &retired);
            CHECK(!done(retired, t1));
        }

        /* Ring 1 advances to 0x00000001 (past 0xffffffff) while Ring 2 wraps to 0x00000002 in flight. */
        sub[1] = 0x00000001u;
        ret[1] = 0x00000001u;
        sub[2] = 0x00000002u;
        ret[2] = 0xfffffffeu;
        tracker.query(sub, ret, &issued, &retired);
        const uint32_t t2 = issued;
        CHECK(done(retired, t1));
        CHECK(!done(retired, t2));

        /* Ring 2 completes 0x00000002: t2 retires cleanly. */
        ret[2] = 0x00000002u;
        tracker.query(sub, ret, &issued, &retired);
        CHECK(done(retired, t2));
        CHECK(issued == retired);
        CHECK(tracker.pendingCount() == 0u);
    }

    std::printf("PASS: P1-5 BaldurPerRingFenceTracker (cross-ring isolation, idle, coalescing, 32-bit wrap)\n");
}

} // namespace

int main()
{
    testPwrupTablesAndBuilder();
    testGoldenBeginPrologueAndPairClocks();
    testSingleRingAndSchedulerTickFix();
    testWaitSurfaceMemoryContract();
    testSegmentedSpaceAndMapFromPool();
    testRebindRollbackAndSmmuDoubleFaultQuarantine();
    testSharedEventDeviceLossAndCleanup();
    testAbortUnplacedMarkingGuardAndPreLossEventSignal();
    testPerRingFenceTracker();
    HostShutdown();
    if (failures) {
        std::fprintf(stderr, "FAIL: %d checks failed\n", failures);
        return 1;
    }
    return 0;
}
