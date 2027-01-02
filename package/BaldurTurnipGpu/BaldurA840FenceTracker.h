// SPDX-License-Identifier: MIT
// Wrap-safe per-ring barrier fence tracker for BALDUR Adreno 840v2 (4 rings).
//
// Translates per-ring (submitted, completed) sequence snapshots into a single
// monotonic (issued, retired) barrier pair suitable for display scanout sync
// (native_adreno_fences), without ever allowing completions on one ring to
// prematurely satisfy a barrier captured while another ring had in-flight work.
#pragma once

#include <stddef.h>
#include <stdint.h>

class BaldurPerRingFenceTracker final {
public:
    static constexpr size_t kRingCount = 4u;
    static constexpr size_t kCapacity = 32u;

    struct Barrier {
        uint32_t id = 0u;
        uint32_t target[kRingCount]{};
    };

    static constexpr bool seqReached(uint32_t cur, uint32_t target)
    {
        return static_cast<int32_t>(cur - target) >= 0;
    }

    static constexpr bool seqAfter(uint32_t a, uint32_t b)
    {
        return static_cast<int32_t>(a - b) > 0;
    }

    void reset()
    {
        for (size_t i = 0u; i < kCapacity; ++i) {
            queue_[i] = Barrier{};
        }
        head_ = 0u;
        count_ = 0u;
        lastId_ = 0u;
        retiredId_ = 0u;
    }

    void query(const uint32_t curSub[kRingCount], const uint32_t curRet[kRingCount],
               uint32_t *outIssued, uint32_t *outRetired)
    {
        /* 1. Retire pending barriers from head once EVERY ring has reached its target. */
        while (count_ > 0u) {
            const Barrier &front = queue_[head_];
            bool allReached = true;
            for (size_t r = 0u; r < kRingCount; ++r) {
                if (!seqReached(curRet[r], front.target[r])) {
                    allReached = false;
                    break;
                }
            }
            if (!allReached) {
                break;
            }
            retiredId_ = front.id;
            head_ = (head_ + 1u) % kCapacity;
            --count_;
        }

        /* 2. If every ring is currently idle and no barrier remains pending, no barrier is needed. */
        bool allIdle = true;
        for (size_t r = 0u; r < kRingCount; ++r) {
            if (!seqReached(curRet[r], curSub[r])) {
                allIdle = false;
                break;
            }
        }
        if (allIdle && count_ == 0u) {
            if (outIssued) *outIssued = lastId_;
            if (outRetired) *outRetired = retiredId_;
            return;
        }

        /* 3. At least one ring has in-flight work (or an unretired barrier remains). */
        if (count_ > 0u) {
            Barrier &tail = queue_[(head_ + count_ - 1u) % kCapacity];
            bool tailCovers = true;
            for (size_t r = 0u; r < kRingCount; ++r) {
                if (seqAfter(curSub[r], tail.target[r])) {
                    tailCovers = false;
                    break;
                }
            }
            if (tailCovers) {
                /* Reuse tail without pushing a duplicate (polling does not fill the queue). */
                if (outIssued) *outIssued = tail.id;
                if (outRetired) *outRetired = retiredId_;
                return;
            }
            if (count_ >= kCapacity) {
                /* Queue full: conservatively coalesce into tail; NEVER drop head or shrink targets. */
                for (size_t r = 0u; r < kRingCount; ++r) {
                    if (seqAfter(curSub[r], tail.target[r])) {
                        tail.target[r] = curSub[r];
                    }
                }
                if (outIssued) *outIssued = tail.id;
                if (outRetired) *outRetired = retiredId_;
                return;
            }
            const size_t slot = (head_ + count_) % kCapacity;
            ++lastId_;
            queue_[slot].id = lastId_;
            for (size_t r = 0u; r < kRingCount; ++r) {
                queue_[slot].target[r] = seqAfter(curSub[r], tail.target[r]) ? curSub[r] : tail.target[r];
            }
            ++count_;
            if (outIssued) *outIssued = lastId_;
            if (outRetired) *outRetired = retiredId_;
            return;
        }

        const size_t slot = (head_ + count_) % kCapacity;
        ++lastId_;
        queue_[slot].id = lastId_;
        for (size_t r = 0u; r < kRingCount; ++r) {
            queue_[slot].target[r] = curSub[r];
        }
        ++count_;
        if (outIssued) *outIssued = lastId_;
        if (outRetired) *outRetired = retiredId_;
    }

    size_t pendingCount() const { return count_; }
    uint32_t lastId() const { return lastId_; }
    uint32_t retiredId() const { return retiredId_; }

private:
    Barrier queue_[kCapacity]{};
    size_t head_ = 0u;
    size_t count_ = 0u;
    uint32_t lastId_ = 0u;
    uint32_t retiredId_ = 0u;
};
