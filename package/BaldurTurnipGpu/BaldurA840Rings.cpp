// SPDX-License-Identifier: MIT
// BALDUR (TB323FU / SM8850P) Adreno 840v2 4-ring CP preemption engine.
#include "BaldurA840Rings.h"

#include <string.h>

namespace {

enum : int {
    KindKernel = 0,
    KindFramed = 1,
    KindRaw = 2,
};

size_t emitPkt7(uint32_t *words, size_t at, uint32_t opcode, const uint32_t *payload, uint32_t count)
{
    words[at] = a840Pm4Type7(opcode, count);
    for (uint32_t i = 0; i < count; ++i) {
        words[at + 1 + i] = payload[i];
    }
    return at + 1 + count;
}

size_t emitPkt4(uint32_t *words, size_t at, uint32_t reg, uint32_t value)
{
    words[at] = a840Pm4Type4(reg, 1u);
    words[at + 1] = value;
    return at + 2;
}

size_t emitYield(uint32_t *words, size_t at)
{
    static const uint32_t none[4] = {0u, 0u, 1u, 0u};
    return emitPkt7(words, at, A8XX_PM4_CP_CONTEXT_SWITCH_YIELD, none, 4u);
}

} // namespace

/* ---- BaldurA840Ring ---------------------------------------------------------------- */

IOReturn BaldurA840Ring::poison()
{
    __atomic_store_n(&poisoned_, true, __ATOMIC_RELEASE);
    return kIOReturnIOError;
}

IOReturn BaldurA840Ring::writeFencedOnce(uint32_t reg_dw, uint64_t value, unsigned words, uint32_t dropped_mask)
{
    for (unsigned i = 0; i < words; ++i) {
        if (io_.write32(io_.cookie, reg_dw + i, static_cast<uint32_t>(value >> (32u * i)))) {
            return poison();
        }
    }
    if (!io_.fence_status) {
        return kIOReturnSuccess;
    }
    uint32_t status = 0;
    if (io_.barrier(io_.cookie) || io_.fence_status(io_.cookie, &status)) {
        return poison();
    }
    return (status & dropped_mask) ? kIOReturnBusy : kIOReturnSuccess;
}

IOReturn BaldurA840Ring::writeFenced(uint32_t reg_dw, uint64_t value, unsigned words, uint32_t dropped_mask)
{
    for (uint32_t tries = 0;; ++tries) {
        const IOReturn st = writeFencedOnce(reg_dw, value, words, dropped_mask);
        if (st != kIOReturnBusy) {
            return st;
        }
        if (tries + 1u >= WptrRetries) {
            __atomic_fetch_add(&wptr_failures_, 1u, __ATOMIC_RELAXED);
            poison();
            return kIOReturnTimeout;
        }
        if (io_.delay_us) {
            io_.delay_us(io_.cookie, WptrDelayUs);
        }
    }
}

IOReturn BaldurA840Ring::catchUp()
{
    const uint32_t to = writeIndex();
    if (to == given_) {
        wptr_retries_ = 0u;
        return kIOReturnSuccess;
    }
    /* Single attempt under GpuSpin (interrupts disabled); caller defers retries to worker alarm. */
    const IOReturn status = writeFencedOnce(A8XX_CP_RB_WPTR, to, 1u, A8XX_AHB_FENCE_WRITEDROPPED0);
    if (status == kIOReturnSuccess) {
        given_ = to;
        wptr_retries_ = 0u;
        return kIOReturnSuccess;
    }
    if (status == kIOReturnBusy) {
        if (++wptr_retries_ >= WptrRetries) {
            __atomic_fetch_add(&wptr_failures_, 1u, __ATOMIC_RELAXED);
            poison();
            return kIOReturnTimeout;
        }
        return kIOReturnBusy;
    }
    return status;
}

size_t BaldurA840Ring::switchWords(uint32_t *words, size_t at) const
{
    const uint32_t save[12] = {
        A8XX_PSEUDO_REG_SMMU_INFO, 0u, 0u,
        A8XX_PSEUDO_REG_NON_SECURE_SAVE_ADDR, static_cast<uint32_t>(sw_.record), static_cast<uint32_t>(sw_.record >> 32),
        A8XX_PSEUDO_REG_NON_PRIV_SAVE_ADDR, 0u, 0u,
        A8XX_PSEUDO_REG_COUNTER, 0u, 0u,
    };
    const uint32_t amble[3] = {
        static_cast<uint32_t>(sw_.postamble),
        static_cast<uint32_t>(sw_.postamble >> 32),
        A8XX_CP_SET_AMBLE_KMD(sw_.postamble_words),
    };
    at = emitPkt7(words, at, A8XX_PM4_CP_SET_PSEUDO_REG, save, 12u);
    return emitPkt7(words, at, A8XX_PM4_CP_SET_AMBLE, amble, 3u);
}

IOReturn BaldurA840Ring::emitPrologue(uint32_t at, bool reset, uint32_t wait_for, uint32_t *end)
{
    const uint32_t mask = static_cast<uint32_t>(ring_bytes_ / 4u - 1u);
    uint32_t words[PrologueWords + ResetWords + MarkerWords] = {};
    const uint32_t br = A8XX_CP_THREAD_SYNC | A8XX_CP_THREAD_BR;
    const uint32_t syncBoth = A8XX_CP_THREAD_SYNC | A8XX_CP_THREAD_BOTH;
    const uint32_t both = A8XX_CP_THREAD_BOTH;
    const uint32_t ifpcOff = A8XX_CP_SET_MARKER_IFPC_DISABLE;
    const uint32_t ibStart = A8XX_CP_SET_MARKER_IB1LIST_START;
    const uint32_t basePrologue = 11u + (sw_.preempt ? uint32_t(SwitchWords) : 0u);
    const uint32_t expect = basePrologue + (reset ? uint32_t(ResetWords) : 0u) +
                            ((sw_.preempt && sw_.anywhere) ? uint32_t(MarkerWords) : 0u);

    size_t n = emitPkt7(words, 0u, A8XX_PM4_CP_THREAD_CONTROL, &br, 1u);
    if (reset) {
        const uint64_t at4 = fence_iova_ + A840_MEMPTRS_FENCE;
        const uint32_t wait[4] = {0u, static_cast<uint32_t>(at4), static_cast<uint32_t>(at4 >> 32), wait_for};
        const uint32_t resetAll = 0xFu;
        const uint32_t lrz = A8XX_EVENT_LRZ_CACHE_FLUSH;
        const uint32_t clean = A8XX_EVENT_CACHE_CLEAN;
        const uint32_t sram[6] = {3u, A8XX_RBBM_PERFCTR_SRAM_INIT_STATUS, 0u, 1u, 1u, 0u};
        n = emitPkt7(words, n, A8XX_PM4_CP_WAIT_TIMESTAMP, wait, 4u);
        n = emitPkt7(words, n, A8XX_PM4_CP_THREAD_CONTROL, &syncBoth, 1u);
        n = emitPkt7(words, n, A8XX_PM4_CP_RESET_CONTEXT_STATE, &resetAll, 1u);
        n = emitPkt7(words, n, A8XX_PM4_CP_THREAD_CONTROL, &syncBoth, 1u);
        n = emitPkt7(words, n, A8XX_PM4_CP_EVENT_WRITE7, &lrz, 1u);
        n = emitPkt7(words, n, A8XX_PM4_CP_THREAD_CONTROL, &br, 1u);
        n = emitPkt4(words, n, A8XX_RBBM_PERFCTR_SRAM_INIT_CMD, 1u);
        n = emitPkt4(words, n, A8XX_RBBM_SLICE_PERFCTR_SRAM_INIT_CMD, 1u);
        n = emitPkt7(words, n, A8XX_PM4_CP_EVENT_WRITE7, &clean, 1u);
        n = emitPkt7(words, n, A8XX_PM4_CP_WAIT_REG_MEM, sram, 6u);
    }
    const uint32_t flush7 = A8XX_EVENT_CACHE_FLUSH7;
    const uint32_t inval7 = A8XX_EVENT_CACHE_INVALIDATE7;
    if (sw_.preempt) {
        n = switchWords(words, n);
    }
    n = emitPkt7(words, n, A8XX_PM4_CP_EVENT_WRITE7, &flush7, 1u);
    n = emitPkt7(words, n, A8XX_PM4_CP_EVENT_WRITE7, &inval7, 1u);
    n = emitPkt7(words, n, A8XX_PM4_CP_WAIT_FOR_IDLE, nullptr, 0u);
    n = emitPkt7(words, n, A8XX_PM4_CP_THREAD_CONTROL, &both, 1u);
    n = emitPkt7(words, n, A8XX_PM4_CP_SET_MARKER, &ifpcOff, 1u);
    if (sw_.preempt && sw_.anywhere) {
        n = emitPkt7(words, n, A8XX_PM4_CP_SET_MARKER, &ibStart, 1u);
    }
    if (n != expect) {
        return poison();
    }
    for (uint32_t i = 0; i < expect; ++i) {
        ring_[(at + i) & mask] = words[i];
    }
    *end = (at + expect) & mask;
    return kIOReturnSuccess;
}

IOReturn BaldurA840Ring::emitKernelFence(uint32_t at, uint32_t seqno, uint32_t *end)
{
    const uint32_t mask = static_cast<uint32_t>(ring_bytes_ / 4u - 1u);
    uint32_t words[KernelFenceWords] = {};
    const uint64_t at4 = fence_iova_ + A840_MEMPTRS_FENCE;
    const uint32_t event[4] = {
        A8XX_EVENT_CACHE_CLEAN | A8XX_CP_EVENT_WRITE7_WRITE_ENABLED | A8XX_CP_EVENT_WRITE7_IRQ,
        static_cast<uint32_t>(at4),
        static_cast<uint32_t>(at4 >> 32),
        seqno,
    };
    size_t n = emitPkt4(words, 0u, A8XX_CP_SCRATCH_GLOBAL(2), seqno);
    n = emitPkt7(words, n, A8XX_PM4_CP_EVENT_WRITE7, event, 4u);
    if (n != KernelFenceWords) {
        return poison();
    }
    for (uint32_t i = 0; i < KernelFenceWords; ++i) {
        ring_[(at + i) & mask] = words[i];
    }
    *end = (at + KernelFenceWords) & mask;
    return kIOReturnSuccess;
}

IOReturn BaldurA840Ring::emitFramedFence(uint32_t at, uint32_t seqno, uint32_t *end)
{
    const uint32_t mask = static_cast<uint32_t>(ring_bytes_ / 4u - 1u);
    uint32_t words[MarkerWords + FramedFenceWords] = {};
    const uint32_t ibEnd = A8XX_CP_SET_MARKER_IB1LIST_END;
    size_t n = (sw_.preempt && sw_.anywhere) ? emitPkt7(words, 0u, A8XX_PM4_CP_SET_MARKER, &ibEnd, 1u) : 0u;
    const uint32_t baseFence = 31u + (sw_.preempt ? uint32_t(YieldWords) : 0u);
    const uint32_t expect = static_cast<uint32_t>(n) + baseFence;

    n = emitPkt4(words, n, A8XX_CP_SCRATCH_GLOBAL(2), seqno);
    const uint64_t at4 = fence_iova_ + A840_MEMPTRS_FENCE;
    const uint64_t bv = fence_iova_ + A840_MEMPTRS_BV_FENCE;
    const uint32_t br = A8XX_CP_THREAD_BR;
    const uint32_t bvThread = A8XX_CP_THREAD_BV;
    const uint32_t both = A8XX_CP_THREAD_BOTH;
    const uint32_t depth = A8XX_EVENT_CCU_INVALIDATE_DEPTH;
    const uint32_t color = A8XX_EVENT_CCU_INVALIDATE_COLOR;
    const uint32_t ifpcOn = A8XX_CP_SET_MARKER_IFPC_ENABLE;
    const uint32_t bvWrite[4] = {
        A8XX_EVENT_CACHE_CLEAN | A8XX_CP_EVENT_WRITE7_WRITE_ENABLED,
        static_cast<uint32_t>(bv),
        static_cast<uint32_t>(bv >> 32),
        seqno,
    };
    const uint32_t bvWait[4] = {
        0u,
        static_cast<uint32_t>(bv),
        static_cast<uint32_t>(bv >> 32),
        seqno,
    };
    const uint32_t fenceEv[4] = {
        A8XX_EVENT_CACHE_CLEAN | A8XX_CP_EVENT_WRITE7_WRITE_ENABLED | A8XX_CP_EVENT_WRITE7_IRQ,
        static_cast<uint32_t>(at4),
        static_cast<uint32_t>(at4 >> 32),
        seqno,
    };
    n = emitPkt7(words, n, A8XX_PM4_CP_THREAD_CONTROL, &br, 1u);
    n = emitPkt7(words, n, A8XX_PM4_CP_EVENT_WRITE7, &depth, 1u);
    n = emitPkt7(words, n, A8XX_PM4_CP_EVENT_WRITE7, &color, 1u);
    n = emitPkt7(words, n, A8XX_PM4_CP_THREAD_CONTROL, &bvThread, 1u);
    n = emitPkt7(words, n, A8XX_PM4_CP_EVENT_WRITE7, bvWrite, 4u);
    n = emitPkt7(words, n, A8XX_PM4_CP_THREAD_CONTROL, &br, 1u);
    n = emitPkt7(words, n, A8XX_PM4_CP_WAIT_TIMESTAMP, bvWait, 4u);
    n = emitPkt7(words, n, A8XX_PM4_CP_EVENT_WRITE7, fenceEv, 4u);
    n = emitPkt7(words, n, A8XX_PM4_CP_THREAD_CONTROL, &both, 1u);
    n = emitPkt7(words, n, A8XX_PM4_CP_SET_MARKER, &ifpcOn, 1u);
    if (sw_.preempt) {
        n = emitYield(words, n);
    }
    if (n != expect) {
        return poison();
    }
    for (uint32_t i = 0; i < expect; ++i) {
        ring_[(at + i) & mask] = words[i];
    }
    *end = (at + expect) & mask;
    return kIOReturnSuccess;
}

IOReturn BaldurA840Ring::attach(const BaldurA840RingIo *io, MoreFn more, void *more_cookie,
                                void *ring, size_t ring_bytes, uint64_t ring_iova,
                                void *memptrs, size_t memptrs_bytes, uint64_t memptrs_iova,
                                const SwitchConfig &sw)
{
    if (attached_) {
        return kIOReturnBusy;
    }
    if (!io || !io->write32 || !io->read32 || !io->barrier || !more || !ring || !memptrs ||
        ring_bytes < 8192u || ring_bytes > (1u << 20) || (ring_bytes & (ring_bytes - 1u)) ||
        (ring_iova & (ring_bytes - 1u)) || memptrs_bytes < 64u || (memptrs_iova & 7u)) {
        return kIOReturnBadArgument;
    }
    io_ = *io;
    more_ = more;
    more_cookie_ = more_cookie;
    sw_ = sw;
    issued_ = sw.first;
    ring_ = static_cast<volatile uint32_t *>(ring);
    ring_bytes_ = ring_bytes;
    ring_iova_ = ring_iova;
    fence_ = static_cast<volatile uint32_t *>(memptrs);
    fence_bytes_ = memptrs_bytes;
    fence_iova_ = memptrs_iova;
    for (size_t i = 0; i < fence_bytes_ / 4u; ++i) {
        fence_[i] = 0u;
    }
    attached_ = true;
    return recover();
}

IOReturn BaldurA840Ring::submitKernel(const uint32_t *words, size_t word_count, uint32_t *fence)
{
    return submitWords(words, word_count, fence, KindKernel);
}

IOReturn BaldurA840Ring::submitFramed(const uint32_t *words, size_t word_count, uint32_t *fence)
{
    return submitWords(words, word_count, fence, KindFramed);
}

IOReturn BaldurA840Ring::submitRaw(const uint32_t *words, size_t word_count, uint32_t *wptr)
{
    return submitWords(words, word_count, wptr, KindRaw);
}

IOReturn BaldurA840Ring::submitWords(const uint32_t *words, size_t word_count, uint32_t *fence, int kind)
{
    if (!fence || !words || !word_count) {
        return kIOReturnBadArgument;
    }
    *fence = 0u;
    if (!attached_ || poisoned()) {
        return kIOReturnNotReady;
    }
    const uint32_t size_words = static_cast<uint32_t>(ring_bytes_ / 4u);
    const uint32_t mask = size_words - 1u;
    const uint32_t seq = (issued_ == UINT32_MAX) ? 1u : (issued_ + 1u);
    const bool framed = (kind == KindFramed);
    const bool reset = framed && reset_pending_;
    const uint32_t basePrologue = 11u + (sw_.preempt ? uint32_t(SwitchWords) : 0u);
    const uint32_t baseFence = 31u + (sw_.preempt ? uint32_t(YieldWords) : 0u);
    const uint32_t extra = (kind == KindRaw)
        ? 0u
        : (!framed
            ? uint32_t(KernelFenceWords)
            : (basePrologue + (reset ? uint32_t(ResetWords) : 0u) + baseFence +
               ((sw_.preempt && sw_.anywhere) ? 2u * uint32_t(MarkerWords) : 0u)));

    if (word_count > size_words - GapWords - extra) {
        return kIOReturnNoResources;
    }
    const uint32_t rptr = __atomic_load_n(&fence_[A840_MEMPTRS_RPTR / 4u], __ATOMIC_ACQUIRE);
    if (rptr >= size_words) {
        return poison();
    }
    const uint32_t used = (next_ - rptr) & mask;
    if (word_count + extra + GapWords > size_words - used) {
        return kIOReturnBusy;
    }

    uint32_t at = next_;
    IOReturn status = framed ? emitPrologue(at, reset, issued_, &at) : kIOReturnSuccess;
    if (status) {
        return status;
    }
    for (size_t i = 0; i < word_count; ++i) {
        ring_[(at + i) & mask] = words[i];
    }
    uint32_t end = (at + static_cast<uint32_t>(word_count)) & mask;
    if (kind == KindKernel) {
        status = emitKernelFence(end, seq, &end);
    } else if (framed) {
        status = emitFramedFence(end, seq, &end);
    }
    if (status) {
        return status;
    }
    if (io_.barrier(io_.cookie)) {
        return poison();
    }
    if (reset) {
        reset_pending_ = false;
    }
    __atomic_store_n(&next_, end, __ATOMIC_RELEASE);
    if (kind != KindRaw) {
        __atomic_store_n(&issued_, seq, __ATOMIC_RELEASE);
    }
    *fence = (kind == KindRaw) ? end : seq;
    return more_(more_cookie_);
}

size_t BaldurA840Ring::between(uint32_t *words) const
{
    if (!sw_.preempt || !sw_.anywhere) {
        return 0u;
    }
    const uint32_t stop = A8XX_CP_SET_MARKER_IB1LIST_END;
    const uint32_t br = A8XX_CP_THREAD_SYNC | A8XX_CP_THREAD_BR;
    const uint32_t both = A8XX_CP_THREAD_BOTH;
    const uint32_t start = A8XX_CP_SET_MARKER_IB1LIST_START;
    size_t n = emitPkt7(words, 0u, A8XX_PM4_CP_SET_MARKER, &stop, 1u);
    n = emitPkt7(words, n, A8XX_PM4_CP_THREAD_CONTROL, &br, 1u);
    n = emitPkt7(words, n, A8XX_PM4_CP_THREAD_CONTROL, &both, 1u);
    return emitPkt7(words, n, A8XX_PM4_CP_SET_MARKER, &start, 1u);
}

IOReturn BaldurA840Ring::begin()
{
    if (!sw_.preempt) {
        return kIOReturnSuccess;
    }
    uint32_t words[2 + SwitchWords + YieldWords] = {};
    uint32_t wptr = 0;
    const uint32_t off = 0u;
    size_t n = emitPkt7(words, 0u, A8XX_PM4_CP_SET_PROTECTED_MODE, &off, 1u);
    n = switchWords(words, n);
    n = emitYield(words, n);
    return submitRaw(words, n, &wptr);
}

IOReturn BaldurA840Ring::rest()
{
    uint32_t words[2 + YieldWords] = {};
    uint32_t wptr = 0;
    const uint32_t both = A8XX_CP_THREAD_BOTH;
    size_t n = emitPkt7(words, 0u, A8XX_PM4_CP_THREAD_CONTROL, &both, 1u);
    if (sw_.preempt) {
        n = emitYield(words, n);
    }
    return submitRaw(words, n, &wptr);
}

IOReturn BaldurA840Ring::recover()
{
    if (!attached_) {
        return kIOReturnNotReady;
    }
    for (size_t i = 0; i < ring_bytes_ / 4u; ++i) {
        ring_[i] = 0u;
    }
    __atomic_store_n(&fence_[A840_MEMPTRS_RPTR / 4u], 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&fence_[A840_MEMPTRS_BV_RPTR / 4u], 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&fence_[A840_MEMPTRS_FENCE / 4u], issued_, __ATOMIC_RELEASE);
    __atomic_store_n(&fence_[A840_MEMPTRS_BV_FENCE / 4u], issued_, __ATOMIC_RELEASE);
    (void)io_.barrier(io_.cookie);
    __atomic_store_n(&next_, 0u, __ATOMIC_RELEASE);
    given_ = 0u;
    context_ = 0u;
    wptr_retries_ = 0u;
    reset_pending_ = true;
    __atomic_store_n(&poisoned_, false, __ATOMIC_RELEASE);
    return kIOReturnSuccess;
}

/* ---- BaldurA840Rings --------------------------------------------------------------- */

IOReturn BaldurA840Rings::onMore(void *self)
{
    auto *rings = static_cast<BaldurA840Rings *>(self);
    rings->look();
    return rings->failed() ? kIOReturnTimeout : kIOReturnSuccess;
}

void BaldurA840Rings::onAlarm(void *self, void *)
{
    auto *rings = static_cast<BaldurA840Rings *>(self);
    __atomic_fetch_add(&rings->alarm_active_, 1u, __ATOMIC_ACQ_REL);
    {
        GpuHeld held(rings->lock_);
        rings->alarm_at_ = 0u;
    }
    rings->look();
    __atomic_fetch_sub(&rings->alarm_active_, 1u, __ATOMIC_ACQ_REL);
}

void BaldurA840Rings::cancelAndDrainAlarm()
{
    {
        GpuHeld held(lock_);
        stopped_ = true;
        alarm_at_ = 0u;
    }
    if (alarm_) {
        (void)GpuCallCancelWait(alarm_);
    }
    while (__atomic_load_n(&alarm_active_, __ATOMIC_ACQUIRE) != 0u) {
        GpuSleepUs(1000u);
    }
}

IOReturn BaldurA840Rings::attach(const BaldurA840RingIo &io, const BaldurA840RingBuffers &buffers,
                                 uint64_t ttbr0, bool singleRing)
{
    if (!lock_.init() || !(alarm_ = GpuCallAllocate(onAlarm, this))) {
        return kIOReturnNoMemory;
    }
    if (!buffers.smmu_info_cpu || !buffers.postamble_cpu || buffers.record_bytes < sizeof(Record)) {
        return kIOReturnBadArgument;
    }
    io_ = io;
    single_ring_ = singleRing;
    least_ = GpuNsToAbs(AheadNs);
    record_bytes_ = buffers.record_bytes;

    const struct {
        uint32_t magic, reserved;
        uint64_t ttbr0;
        uint32_t asid, context_idr, context_bank;
    } smmu = {
        A840_PREEMPT_SMMU_INFO_MAGIC, 0u, ttbr0, A840_PREEMPT_SMMU_INFO_ASID, 0u, 0u,
    };
    memcpy(buffers.smmu_info_cpu, &smmu, sizeof(smmu));
    smmu_iova_ = buffers.smmu_info_iova;

    uint32_t postamble[11] = {
        a840Pm4Type4(A8XX_RBBM_PERFCTR_SRAM_INIT_CMD, 1u), 1u,
        a840Pm4Type4(A8XX_RBBM_SLICE_PERFCTR_SRAM_INIT_CMD, 1u), 1u,
        a840Pm4Type7(A8XX_PM4_CP_WAIT_REG_MEM, 6u),
        3u, A8XX_RBBM_PERFCTR_SRAM_INIT_STATUS, 0u, 1u, 1u, 0u,
    };
    memcpy(buffers.postamble_cpu, postamble, sizeof(postamble));

    for (unsigned r = 0; r < Count; ++r) {
        record_[r] = static_cast<Record *>(buffers.record_cpu[r]);
        record_iova_[r] = buffers.record_iova[r];
        if (!record_[r] || !buffers.ring_cpu[r] || !buffers.memptrs_cpu[r]) {
            return kIOReturnBadArgument;
        }
        const BaldurA840Ring::SwitchConfig sw = {
            record_iova_[r],
            buffers.postamble_iova,
            11u,
            !single_ring_ && (r != Desktop),
            r << 30,
            !single_ring_,
        };
        const IOReturn status = ring_[r].attach(
            &io_, onMore, this,
            buffers.ring_cpu[r], buffers.ring_bytes, buffers.ring_iova[r],
            buffers.memptrs_cpu[r], buffers.memptrs_bytes, buffers.memptrs_iova[r],
            sw);
        if (status) {
            return status;
        }
    }
    return kIOReturnSuccess;
}

void BaldurA840Rings::restart()
{
    for (unsigned r = 0; r < Count; ++r) {
        (void)ring_[r].recover();
        const uint64_t memptrs = ring_[r].memptrsIova();
        *record_[r] = {
            A840_PREEMPT_RECORD_MAGIC, 0u, 0u, 0u, A840_CP_RB_CNTL_VALUE, 0u, 0u, 0u,
            memptrs + A840_MEMPTRS_RPTR,
            ring_[r].ringIova(),
            0u,
            memptrs + A840_MEMPTRS_BV_RPTR,
        };
    }
    (void)io_.write32(io_.cookie, A8XX_GMUCX_PWR_COL_PREEMPTION_KEEPALIVE, 0u);
    GpuHeld held(lock_);
    __atomic_store_n(&current_, uint32_t(Desktop), __ATOMIC_RELEASE);
    __atomic_store_n(&switching_, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&failed_, false, __ATOMIC_RELEASE);
    leave_retries_ = 0u;
    stopped_ = false;
    working_ = false;
    waiting_ = 0u;
    until_ = 0u;
}

void BaldurA840Rings::wipe()
{
    for (Record *record : record_) {
        if (record) {
            memset(static_cast<void *>(record), 0, record_bytes_);
        }
    }
}

IOReturn BaldurA840Rings::submit(unsigned on, uint32_t context, const GpuIb *ibs, unsigned count, uint32_t *seq)
{
    if (on >= Count || count > GpuMaxIbs) {
        return kIOReturnBadArgument;
    }
    BaldurA840Ring &ring = ring_[on];
    size_t words = 0u;
    for (unsigned i = 0; i < count; ++i) {
        if (i && (ibs[i].flags & GpuIbBegins)) {
            words += ring.between(words_ + words);
        }
        words_[words++] = a840Pm4Type7(A8XX_PM4_CP_INDIRECT_BUFFER, 3u);
        words_[words++] = static_cast<uint32_t>(ibs[i].iova);
        words_[words++] = static_cast<uint32_t>(ibs[i].iova >> 32);
        words_[words++] = ibs[i].dwords;
    }
    if (count) {
        ring.useContext(context);
    } else {
        words_[words++] = a840Pm4Type7(A8XX_PM4_CP_NOP, 1u);
        words_[words++] = 0u;
    }
    return ring.submitFramed(words_, words, seq);
}

void BaldurA840Rings::enter(unsigned ring, uint64_t used)
{
    GpuHeld held(lock_);
    if (ring == current_) {
        working_ = false;
    }
    const uint64_t start = least_ - GpuNsToAbs(AheadNs);
    __atomic_store_n(&used_[ring], used > start ? used : start, __ATOMIC_RELAXED);
}

void BaldurA840Rings::look()
{
    GpuHeld held(lock_);
    if (stopped_ || (switching_ && !arrived())) {
        return;
    }
    uint64_t again = 0u;
    IOReturn status = ring_[current_].catchUp();
    if (!single_ring_ && status == kIOReturnSuccess) {
        if (const unsigned to = turn(&again); to != current_) {
            status = leave(to);
        }
    }
    if (status == kIOReturnBusy) {
        /* AHB fence dropped a register write; defer retry to worker alarm outside spinlock. */
        const uint64_t retryAt = GpuNow() + GpuNsToAbs(RetryNs);
        if (!alarm_at_ || retryAt < alarm_at_) {
            alarm_at_ = retryAt;
            GpuCallEnterDelayed(alarm_, retryAt);
        }
        return;
    }
    if (status) {
        stopped_ = true;
        __atomic_store_n(&failed_, true, __ATOMIC_RELEASE);
    } else if (again && (!alarm_at_ || again < alarm_at_)) {
        alarm_at_ = again;
        GpuCallEnterDelayed(alarm_, again);
    }
}

void BaldurA840Rings::charge(uint64_t now)
{
    if (working_) {
        __atomic_store_n(&used_[current_], used_[current_] + (now - charged_), __ATOMIC_RELAXED);
    }
    charged_ = now;
}

unsigned BaldurA840Rings::turn(uint64_t *again)
{
    const uint64_t now = GpuNow();
    const uint64_t ahead = GpuNsToAbs(AheadNs);
    charge(now);
    const bool desktop = busy(Desktop);
    const bool here = busy(current_);
    working_ = (current_ != Desktop) && here;
    unsigned other = current_;
    for (unsigned r = 1u; r < Count; ++r) {
        if (r != current_ && busy(r) && (other == current_ || used_[r] < used_[other])) {
            other = r;
        }
    }
    if (other != current_ || working_) {
        const uint64_t least = (working_ && used_[current_] < used_[other]) ? used_[current_] : used_[other];
        if (least > least_) {
            least_ = least;
        }
    }
    if (current_ == Desktop) {
        if (!here || other == current_) {
            waiting_ = 0u;
            return other;
        }
        if (!waiting_) {
            waiting_ = now;
        }
        *again = waiting_ + GpuNsToAbs(PatienceNs);
        return now >= *again ? other : current_;
    }
    if (!here) {
        return desktop ? unsigned(Desktop) : other;
    }
    if (desktop) {
        *again = until_;
        return now >= until_ ? unsigned(Desktop) : current_;
    }
    if (other == current_) {
        return other;
    }
    if (used_[current_] >= used_[other] + ahead) {
        return other;
    }
    *again = now + (used_[other] + ahead - used_[current_]);
    return current_;
}

IOReturn BaldurA840Rings::leave(unsigned to)
{
    BaldurA840Ring &ring = ring_[current_];
    next_ = to;
    record_[to]->wptr = ring_[to].give();
    if (io_.barrier(io_.cookie) || io_.write32(io_.cookie, A8XX_GMUCX_PWR_COL_PREEMPTION_KEEPALIVE, 1u)) {
        return kIOReturnIOError;
    }
    /* Single attempt per register under GpuSpin; retry via deferred alarm if AHB fence drops a write. */
    IOReturn status = ring.writeFencedOnce(A8XX_CP_CONTEXT_SWITCH_SMMU_INFO, smmu_iova_, 2u, A8XX_AHB_FENCE_WRITEDROPPED1);
    if (status == kIOReturnSuccess) {
        status = ring.writeFencedOnce(A8XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_ADDR,
                                      record_iova_[to], 2u, A8XX_AHB_FENCE_WRITEDROPPED1);
    }
    if (status == kIOReturnSuccess) {
        asked_ = GpuNow();
        __atomic_store_n(&switching_, 1u, __ATOMIC_RELEASE);
        status = ring.writeFencedOnce(A8XX_CP_CONTEXT_SWITCH_CNTL, A840_CP_CONTEXT_SWITCH_CNTL_VALUE,
                                      1u, A8XX_AHB_FENCE_WRITEDROPPED1);
        if (status != kIOReturnSuccess) {
            __atomic_store_n(&switching_, 0u, __ATOMIC_RELEASE);
        }
    }
    if (status == kIOReturnBusy) {
        (void)io_.write32(io_.cookie, A8XX_GMUCX_PWR_COL_PREEMPTION_KEEPALIVE, 0u);
        if (++leave_retries_ >= BaldurA840Ring::WptrRetries) {
            return kIOReturnTimeout;
        }
        return kIOReturnBusy;
    }
    if (status == kIOReturnSuccess) {
        leave_retries_ = 0u;
        __atomic_fetch_add(&switch_requests_, 1u, __ATOMIC_RELAXED);
        __atomic_store_n(&last_from_, current_, __ATOMIC_RELAXED);
        __atomic_store_n(&last_to_, to, __ATOMIC_RELAXED);
        if (working_ && to != Desktop) {
            __atomic_store_n(&used_[to], used_[to] + GpuNsToAbs(InterruptNs), __ATOMIC_RELAXED);
        }
    }
    return status;
}

bool BaldurA840Rings::arrived()
{
    uint32_t cntl = 0u;
    if (io_.read32(io_.cookie, A8XX_CP_CONTEXT_SWITCH_CNTL, &cntl) ||
        (cntl & (A8XX_CP_CONTEXT_SWITCH_CNTL_STOP | A8XX_CP_CONTEXT_SWITCH_CNTL_BUSY))) {
        return false;
    }
    (void)io_.write32(io_.cookie, A8XX_GMUCX_PWR_COL_PREEMPTION_KEEPALIVE, 0u);
    const uint64_t now = GpuNow();
    charge(now);
    working_ = false;
    __atomic_store_n(&current_, next_, __ATOMIC_RELEASE);
    __atomic_store_n(&switching_, 0u, __ATOMIC_RELEASE);
    __atomic_fetch_add(&switch_completed_, 1u, __ATOMIC_RELAXED);
    until_ = waiting_ ? (now + GpuNsToAbs(TurnNs)) : 0u;
    waiting_ = 0u;
    const uint32_t us = static_cast<uint32_t>(GpuAbsToNs(now - asked_) / 1000u);
    if (times_.add(us)) {
        times_.longest = us;
    }
    return true;
}

IOReturn BaldurA840Rings::pairClocks(volatile uint64_t *slot, uint64_t iova, uint64_t patience_abs,
                                     BaldurA840ClockPair *out)
{
    if (!slot || !out) {
        return kIOReturnBadArgument;
    }
    uint32_t words[6] = {
        a840Pm4Type7(A8XX_PM4_CP_THREAD_CONTROL, 1u),
        A8XX_CP_THREAD_BR,
        a840Pm4Type7(A8XX_PM4_CP_REG_TO_MEM, 3u),
        A8XX_CP_REG_TO_MEM_64(A8XX_CP_ALWAYS_ON_COUNTER),
        static_cast<uint32_t>(iova),
        static_cast<uint32_t>(iova >> 32),
    };
    uint64_t quickest = UINT64_MAX;
    for (unsigned i = 0; i < 4u; ++i) {
        __atomic_store_n(slot, uint64_t(0), __ATOMIC_RELEASE);
        uint32_t wptr = 0;
        const uint64_t asked = GpuNow();
        const IOReturn status = ring_[Desktop].submitRaw(words, 6u, &wptr);
        if (status != kIOReturnSuccess) {
            return status;
        }
        uint64_t gpu = 0;
        uint64_t took = 0;
        do {
            gpu = __atomic_load_n(slot, __ATOMIC_ACQUIRE);
            took = GpuNow() - asked;
        } while (!gpu && took < patience_abs);
        if (!gpu) {
            return kIOReturnTimeout;
        }
        if (took < quickest) {
            quickest = took;
            *out = {gpu, asked + took / 2u};
        }
    }
    return ring_[Desktop].rest();
}
