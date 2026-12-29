// SPDX-License-Identifier: MIT
// BALDUR (TB323FU / SM8850P) Adreno 840v2 4-ring CP preemption engine (GpuRings).
// Derived from yzddmr6/onepluspad-2pro-macos A830Rings + NativeAdrenoRing + A830Clock
// and adapted for Adreno 840v2 (0x44050a31, 18 MiB GMEM, 19708 KiB preemption records).
#pragma once

#include "BaldurA840Regs.h"
#include "core/GpuHardware.h"

#include <stddef.h>
#include <stdint.h>

struct BaldurA840RingIo {
    void *cookie;
    /* GPU-space dword register access; return 0 on success. */
    int (*write32)(void *cookie, uint32_t reg_dw, uint32_t value);
    int (*read32)(void *cookie, uint32_t reg_dw, uint32_t *value);
    int (*barrier)(void *cookie);
    /* Optional GMU AHB fence status read (A8XX_GMU_AHB_FENCE_STATUS). */
    int (*fence_status)(void *cookie, uint32_t *status);
    void (*delay_us)(void *cookie, uint32_t us);
};

struct BaldurA840RingBuffers {
    void *ring_cpu[GpuRings::Count];
    uint64_t ring_iova[GpuRings::Count];
    size_t ring_bytes;
    void *memptrs_cpu[GpuRings::Count];
    uint64_t memptrs_iova[GpuRings::Count];
    size_t memptrs_bytes;
    void *record_cpu[GpuRings::Count];
    uint64_t record_iova[GpuRings::Count];
    size_t record_bytes;
    void *smmu_info_cpu;
    uint64_t smmu_info_iova;
    void *postamble_cpu;
    uint64_t postamble_iova;
};

struct BaldurA840ClockPair {
    uint64_t gpu;
    uint64_t cpu;
};

class BaldurA840Ring final {
public:
    enum : uint32_t {
        SwitchWords = 17,
        YieldWords = 5,
        MarkerWords = 2,
        BetweenWords = 8,
        PrologueWords = 11 + SwitchWords,
        ResetWords = 28,
        KernelFenceWords = 7,
        FramedFenceWords = 31 + YieldWords,
        GapWords = 8,
        WptrRetries = 200,
        WptrSlowAfter = 100,
        WptrDelayUs = 10,
    };

    struct SwitchConfig {
        uint64_t record;
        uint64_t postamble;
        uint32_t postamble_words;
        bool anywhere;
        uint32_t first;
        bool preempt = true;
    };

    using MoreFn = IOReturn (*)(void *cookie);

    IOReturn attach(const BaldurA840RingIo *io, MoreFn more, void *more_cookie,
                    void *ring, size_t ring_bytes, uint64_t ring_iova,
                    void *memptrs, size_t memptrs_bytes, uint64_t memptrs_iova,
                    const SwitchConfig &sw);
    IOReturn submitKernel(const uint32_t *words, size_t word_count, uint32_t *fence);
    IOReturn submitFramed(const uint32_t *words, size_t word_count, uint32_t *fence);
    IOReturn submitRaw(const uint32_t *words, size_t word_count, uint32_t *wptr);
    size_t between(uint32_t *words) const;
    IOReturn begin();
    IOReturn rest();
    IOReturn writeFencedOnce(uint32_t reg_dw, uint64_t value, unsigned words, uint32_t dropped_mask);
    IOReturn writeFenced(uint32_t reg_dw, uint64_t value, unsigned words, uint32_t dropped_mask);
    IOReturn catchUp();
    uint32_t give() { return given_ = writeIndex(); }
    void useContext(uint32_t context)
    {
        if (context != context_) {
            context_ = context;
            reset_pending_ = true;
        }
    }
    IOReturn recover();

    bool attached() const { return attached_; }
    bool poisoned() const { return __atomic_load_n(&poisoned_, __ATOMIC_ACQUIRE); }
    uint32_t lastSubmitted() const { return __atomic_load_n(&issued_, __ATOMIC_ACQUIRE); }
    uint32_t completed() const { return __atomic_load_n(&fence_[A840_MEMPTRS_FENCE / 4], __ATOMIC_ACQUIRE); }
    uint32_t writeIndex() const { return __atomic_load_n(&next_, __ATOMIC_ACQUIRE); }
    uint32_t wptrFailures() const { return __atomic_load_n(&wptr_failures_, __ATOMIC_RELAXED); }
    uint64_t ringIova() const { return ring_iova_; }
    uint64_t memptrsIova() const { return fence_iova_; }

private:
    BaldurA840RingIo io_{};
    MoreFn more_ = nullptr;
    void *more_cookie_ = nullptr;
    SwitchConfig sw_{};
    volatile uint32_t *ring_ = nullptr;
    volatile uint32_t *fence_ = nullptr;
    size_t ring_bytes_ = 0;
    size_t fence_bytes_ = 0;
    uint64_t ring_iova_ = 0;
    uint64_t fence_iova_ = 0;
    uint32_t next_ = 0;
    uint32_t given_ = 0;
    uint32_t issued_ = 0;
    uint32_t context_ = 0;
    uint32_t wptr_retries_ = 0;
    uint32_t wptr_failures_ = 0;
    bool attached_ = false;
    bool poisoned_ = false;
    bool reset_pending_ = false;

    IOReturn poison();
    size_t switchWords(uint32_t *words, size_t at) const;
    IOReturn emitPrologue(uint32_t at, bool reset, uint32_t wait_for, uint32_t *end);
    IOReturn emitKernelFence(uint32_t at, uint32_t seqno, uint32_t *end);
    IOReturn emitFramedFence(uint32_t at, uint32_t seqno, uint32_t *end);
    IOReturn submitWords(const uint32_t *words, size_t word_count, uint32_t *fence, int kind);
};

class BaldurA840Rings final : public GpuRings {
public:
    static constexpr uint64_t PatienceNs = 100000000ull;
    static constexpr uint64_t TurnNs = 2000000ull;
    static constexpr uint64_t AheadNs = 4000000ull;
    static constexpr uint64_t InterruptNs = 1000000ull;
    static constexpr uint64_t RetryNs = 100000ull;
    static constexpr uint64_t SwitchNs = 5000000000ull;

    IOReturn attach(const BaldurA840RingIo &io, const BaldurA840RingBuffers &buffers,
                    uint64_t ttbr0, bool singleRing = false);
    void restart();
    void stop() override
    {
        GpuHeld held(lock_);
        stopped_ = true;
    }
    void cancelAndDrainAlarm();
    void wipe();
    void look() override;

    IOReturn submit(unsigned ring, uint32_t context, const GpuIb *ibs, unsigned count, uint32_t *seq) override;
    uint32_t completed(unsigned ring) const override { return ring_[ring].completed(); }
    unsigned current() const override { return __atomic_load_n(&current_, __ATOMIC_ACQUIRE); }
    void enter(unsigned ring, uint64_t used) override;
    uint64_t used(unsigned ring) const override { return __atomic_load_n(&used_[ring], __ATOMIC_RELAXED); }
    GpuTimes &switches() override { return times_; }
    bool singleRing() const override { return single_ring_; }

    uint64_t switchRequests() const { return __atomic_load_n(&switch_requests_, __ATOMIC_RELAXED); }
    uint64_t switchCompleted() const { return __atomic_load_n(&switch_completed_, __ATOMIC_RELAXED); }
    uint32_t lastSwitchFrom() const { return __atomic_load_n(&last_from_, __ATOMIC_RELAXED); }
    uint32_t lastSwitchTo() const { return __atomic_load_n(&last_to_, __ATOMIC_RELAXED); }

    BaldurA840Ring &operator[](unsigned ring) { return ring_[ring]; }
    const BaldurA840Ring &operator[](unsigned ring) const { return ring_[ring]; }

    uint32_t submitted() const
    {
        uint32_t all = 0;
        for (const BaldurA840Ring &r : ring_) {
            all += r.lastSubmitted();
        }
        return all;
    }
    uint32_t retired() const
    {
        uint32_t all = 0;
        for (const BaldurA840Ring &r : ring_) {
            all += r.completed();
        }
        return all - __atomic_load_n(&switching_, __ATOMIC_ACQUIRE);
    }
    uint32_t completedSum() const
    {
        uint32_t all = 0;
        for (const BaldurA840Ring &r : ring_) {
            all += r.completed();
        }
        return all;
    }
    bool failed() const { return __atomic_load_n(&failed_, __ATOMIC_ACQUIRE); }
    bool overdue(uint64_t now) const
    {
        return __atomic_load_n(&switching_, __ATOMIC_ACQUIRE) &&
               static_cast<int64_t>(now - asked_) >= static_cast<int64_t>(GpuNsToAbs(SwitchNs));
    }

    /* Pairs CP_ALWAYS_ON_COUNTER with GpuNow() on an idle Desktop ring. */
    IOReturn pairClocks(volatile uint64_t *slot, uint64_t iova, uint64_t patience_abs, BaldurA840ClockPair *out);

private:
    struct Record {
        uint32_t magic, info, error, data, cntl, rptr, wptr, reserved;
        uint64_t rptr_addr, rbase, counter, bv_rptr_addr;
    };
    static_assert(sizeof(Record) == 64u, "preemption Record header must be 64 bytes");
    static_assert(offsetof(Record, magic) == 0u, "Record::magic offset");
    static_assert(offsetof(Record, cntl) == 16u, "Record::cntl offset");
    static_assert(offsetof(Record, rptr) == 20u, "Record::rptr offset");
    static_assert(offsetof(Record, wptr) == 24u, "Record::wptr offset");
    static_assert(offsetof(Record, rptr_addr) == 32u, "Record::rptr_addr offset");
    static_assert(offsetof(Record, rbase) == 40u, "Record::rbase offset");
    static_assert(offsetof(Record, counter) == 48u, "Record::counter offset");
    static_assert(offsetof(Record, bv_rptr_addr) == 56u, "Record::bv_rptr_addr offset");
    static_assert(A8XX_PM4_CP_REG_TO_MEM == 0x3Eu, "CP_REG_TO_MEM opcode must be 0x3e");
    static_assert(A8XX_PSEUDO_REG_NON_PRIV_SAVE_ADDR == 3u, "NON_PRIV_SAVE_ADDR pseudo-reg must be 3");
    static_assert(A8XX_PSEUDO_REG_COUNTER == 4u, "COUNTER pseudo-reg must be 4");
    static_assert(BaldurA840Ring::SwitchWords == 17u, "SwitchWords count");
    static_assert(BaldurA840Ring::YieldWords == 5u, "YieldWords count");
    static_assert(BaldurA840Ring::BetweenWords == 8u, "BetweenWords count");
    static_assert(BaldurA840Ring::PrologueWords == 28u, "PrologueWords count");
    static_assert(BaldurA840Ring::ResetWords == 28u, "ResetWords count");
    static_assert(BaldurA840Ring::KernelFenceWords == 7u, "KernelFenceWords count");
    static_assert(BaldurA840Ring::FramedFenceWords == 36u, "FramedFenceWords count");

    uint32_t words_[GpuMaxIbs * (4 + BaldurA840Ring::BetweenWords)]{};
    BaldurA840Ring ring_[Count];
    BaldurA840RingIo io_{};
    Record *record_[Count]{};
    uint64_t record_iova_[Count]{};
    size_t record_bytes_ = 0;
    uint64_t smmu_iova_ = 0;
    GpuSpin lock_;
    uint32_t current_ = Desktop;
    uint32_t next_ = Desktop;
    uint32_t switching_ = 0;
    uint32_t leave_retries_ = 0;
    uint32_t alarm_active_ = 0;
    uint64_t switch_requests_ = 0;
    uint64_t switch_completed_ = 0;
    uint32_t last_from_ = 0;
    uint32_t last_to_ = 0;
    bool single_ring_ = false;
    bool stopped_ = false;
    bool failed_ = false;
    uint64_t asked_ = 0;
    uint64_t waiting_ = 0;
    uint64_t until_ = 0;
    uint64_t used_[Count]{};
    uint64_t least_ = 0;
    uint64_t charged_ = 0;
    bool working_ = false;
    GpuCall *alarm_ = nullptr;
    uint64_t alarm_at_ = 0;
    GpuTimes times_;

    bool busy(unsigned ring) const
    {
        return static_cast<int32_t>(ring_[ring].lastSubmitted() - ring_[ring].completed()) > 0;
    }
    void charge(uint64_t now);
    unsigned turn(uint64_t *again);
    IOReturn leave(unsigned to);
    bool arrived();
    static IOReturn onMore(void *self);
    static void onAlarm(void *self, void *);
};
