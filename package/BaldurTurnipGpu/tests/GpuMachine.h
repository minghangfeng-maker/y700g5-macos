// SPDX-License-Identifier: MIT
// Host test model driving BaldurTurnipGpu's real 4-ring CP preemption engine
// (BaldurA840Rings) through TurnipMetal's tests/kernel/{gpu-device,sparse-memory}.cpp.
#ifndef GPU_MACHINE_H
#define GPU_MACHINE_H

#include "BaldurA840Rings.h"
#include "GpuModel.h"

#include <cstdlib>
#include <memory>

class Machine : public GpuModel {
    enum : uint32_t { RingWords = A840_RING_DWORDS };
    enum : uint64_t {
        SmmuInfoIova = 0x10000000ull,
        PostambleIova = 0x10010000ull,
        RingBaseIova = 0x10100000ull,
        MemptrsBaseIova = 0x10200000ull,
        RecordBaseIova = 0x20000000ull,
        RecordStride = 0x02000000ull,
        PoolStart = 0x40000000ull,
    };
    enum : unsigned {
        BufSmmuInfo = 0,
        BufPostamble = 1,
        BufRing = 2,
        BufMemptrs = BufRing + GpuRings::Count,
        BufCount = BufMemptrs + GpuRings::Count,
    };

    GpuMemory memory_[BufCount];
    GpuRange ranges_[BufCount];
    uint64_t iovas_[BufCount]{};
    struct Free {
        void operator()(uint8_t *p) const { std::free(p); }
    };
    std::unique_ptr<uint8_t, Free> records_[GpuRings::Count];
    uint64_t record_iova_[GpuRings::Count]{};

    struct Ring {
        uint32_t at = 0;
        uint32_t wptr = 0;
        uint64_t save = 0;
        bool inside = false;
        uint32_t opcode = 0;
        Progress progress{};
    };
    Ring rings_[GpuRings::Count];
    unsigned loaded_ = 0;
    uint32_t cntl_ = 0;
    uint32_t keepalive_ = 0;
    uint32_t dropped_ = 0;
    uint64_t smmu_info_ = 0;
    uint64_t restore_ = 0;

    /* Head of a preemption record as written/read by CP (a6xx_preempt_record). */
    struct Record {
        uint32_t magic, info, error, data, cntl, rptr, wptr, pad;
        uint64_t rptr_addr, rbase, counter, bv_rptr_addr;
    };

    static Machine *self(void *c) { return static_cast<Machine *>(c); }

    static int barrier(void *) { return 0; }

    static int ringWrite(void *c, uint32_t reg, uint32_t value)
    {
        Machine *r = self(c);
        if (reg == A8XX_GMUCX_PWR_COL_PREEMPTION_KEEPALIVE) {
            r->keepalive_ = value;
            return r->asleep;
        }
        if (r->drops) {
            --r->drops;
            r->dropped_ = (reg == A8XX_CP_RB_WPTR)
                ? A8XX_AHB_FENCE_WRITEDROPPED0
                : A8XX_AHB_FENCE_WRITEDROPPED1;
            return 0;
        }
        r->dropped_ = 0;
        const auto half = [&](uint64_t &to, bool high) {
            to = high ? (uint32_t(to) | (uint64_t(value) << 32))
                      : ((to >> 32 << 32) | value);
        };
        if (reg == A8XX_CP_RB_WPTR) {
            CHECK(!r->leaving() && !r->keepalive_ && value == r->rings[r->loaded_].writeIndex());
            r->rings_[r->loaded_].wptr = value;
        }
        if (reg - A8XX_CP_CONTEXT_SWITCH_SMMU_INFO < 2u) {
            half(r->smmu_info_, reg != A8XX_CP_CONTEXT_SWITCH_SMMU_INFO);
        }
        if (reg - A8XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_ADDR < 2u) {
            half(r->restore_, reg != A8XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_ADDR);
        }
        if (reg == A8XX_CP_CONTEXT_SWITCH_CNTL) {
            CHECK(!r->leaving() && value == A840_CP_CONTEXT_SWITCH_CNTL_VALUE &&
                  r->keepalive_ && r->smmu_info_ == SmmuInfoIova);
            r->cntl_ = value;
        }
        return r->asleep;
    }

    static int ringRead(void *c, uint32_t reg, uint32_t *value)
    {
        *value = (reg == A8XX_CP_CONTEXT_SWITCH_CNTL) ? self(c)->cntl_ : 0u;
        return self(c)->asleep;
    }

    static int fenceStatus(void *c, uint32_t *status)
    {
        *status = self(c)->dropped_;
        return 0;
    }

    uint32_t *memptrs(unsigned ring)
    {
        return static_cast<uint32_t *>(memory_[BufMemptrs + ring].mapping());
    }

    uint8_t &lastByte(unsigned ring)
    {
        return records_[ring].get()[A840_PREEMPT_RECORD_BYTES - 1u];
    }

    bool leaving() const
    {
        return (cntl_ & (A8XX_CP_CONTEXT_SWITCH_CNTL_STOP | A8XX_CP_CONTEXT_SWITCH_CNTL_BUSY)) != 0u;
    }

    /* Within IBs, BR leaves only while BV waits for it on the ring. */
    bool mayLeave(const Ring &r, const uint32_t *words)
    {
        if (r.at == r.wptr || !r.inside) {
            return r.at == r.wptr;
        }
        for (uint32_t at = r.at;;) {
            at = (at + 1u + ((words[at] >> 28 == 4u) ? (words[at] & 0x7fu) : (words[at] & 0x3fffu))) % RingWords;
            const uint32_t opcode = (words[at] >> 28 == 7u) ? ((words[at] >> 16) & 0x7fu) : 0u;
            if (at == r.wptr || opcode == A8XX_PM4_CP_THREAD_CONTROL) {
                return true;
            }
            uint32_t tag = 0;
            if (opcode == A8XX_PM4_CP_INDIRECT_BUFFER) {
                std::memcpy(&tag,
                            cpu(words[(at + 1u) % RingWords] | (uint64_t(words[(at + 2u) % RingWords]) << 32)),
                            4u);
            }
            if (opcode == A8XX_PM4_CP_INDIRECT_BUFFER && !(tag & Continued)) {
                return false;
            }
        }
    }

    /* Execute CP context switch from loaded_ to the ring named by restore_. */
    void change()
    {
        unsigned next = 0;
        while (next < GpuRings::Count - 1u && record_iova_[next] != restore_) {
            ++next;
        }
        Ring &from = rings_[loaded_];
        Ring &to = rings_[next];
        auto *left = reinterpret_cast<Record *>(records_[loaded_].get());
        auto *taken = reinterpret_cast<Record *>(records_[next].get());
        CHECK(next != loaded_ && from.save == record_iova_[loaded_] && restore_ == record_iova_[next]);
        CHECK(left->magic == A840_PREEMPT_RECORD_MAGIC);
        left->rptr = from.at;
        left->wptr = from.wptr;
        lastByte(loaded_) = 1u;
        loaded_ = next;
        to.progress.since = 0;
        CHECK(taken->magic == A840_PREEMPT_RECORD_MAGIC &&
              taken->cntl == A840_CP_RB_CNTL_VALUE &&
              taken->rbase == iovas_[BufRing + loaded_] &&
              taken->rptr_addr == iovas_[BufMemptrs + loaded_] &&
              taken->bv_rptr_addr == taken->rptr_addr + A840_MEMPTRS_BV_RPTR);
        CHECK(taken->rptr == to.at);
        to.wptr = taken->wptr;
        cntl_ = 0x340u;
        ++changes;
        device.completed();
    }

public:
    BaldurA840Rings rings;
    bool slow_switch = false;
    bool fail_flush = false;
    bool fail_fault_verify = false;
    unsigned drops = 0;
    unsigned changes = 0;

    Machine()
    {
        CHECK(!space.prepare({A840_GPU_INPUT_BITS, 36u, UINT64_C(1) << A840_GPU_INPUT_BITS,
                              PoolStart, UINT64_C(1) << A840_GPU_INPUT_BITS}, &root_));
        CHECK(!space.attach({
            this, root_,
            [](void *c, uint64_t iova, uint64_t bytes) {
                Machine *m = self(c);
                if (m->fail_flush) {
                    return kIOReturnTimeout;
                }
                if (m->asleep || m->recovering) {
                    return kIOReturnNotReady;
                }
                ++m->holders;
                const uint64_t pages = bytes / Page;
                if (pages > A840_SMMU_TLBI_PAGE_LIMIT) {
                    m->tlb_.clear();
                } else {
                    for (uint64_t p = iova; p < iova + bytes; p += Page) {
                        m->flushPage(p);
                    }
                }
                --m->holders;
                return kIOReturnSuccess;
            },
            [](void *c) {
                Machine *m = self(c);
                if (m->recovering) {
                    std::exchange(m->recovering, nullptr)();
                }
                return m->asleep;
            },
            [](void *c) {
                Machine *m = self(c);
                if (m->asleep) {
                    return kIOReturnNotReady;
                }
                m->tlb_.clear();
                return kIOReturnSuccess;
            },
            [](void *c) { self(c)->root_ = 0; },
            [](void *c, uint64_t physical) { return self(c)->discard(physical); },
            [](void *c) -> bool {
                Machine *m = self(c);
                if (m->fail_fault_verify) {
                    return false;
                }
                m->root_ = 0;
                return true;
            },
        }));

        struct Made { unsigned idx; uint64_t iova; uint64_t bytes; };
        std::vector<Made> made = {
            {BufSmmuInfo, SmmuInfoIova, Page},
            {BufPostamble, PostambleIova, Page},
        };
        for (unsigned r = 0; r < GpuRings::Count; ++r) {
            made.push_back({BufRing + r, RingBaseIova + uint64_t(r) * A840_RING_BYTES, A840_RING_BYTES});
            made.push_back({BufMemptrs + r, MemptrsBaseIova + uint64_t(r) * Page, Page});
            records_[r].reset(static_cast<uint8_t *>(std::calloc(1u, A840_PREEMPT_RECORD_BYTES)));
            record_iova_[r] = RecordBaseIova + uint64_t(r) * RecordStride;
        }
        for (const auto &m : made) {
            CHECK(!memory_[m.idx].allocate(m.bytes, 36u, true) &&
                  !space.reserveAt(&ranges_[m.idx], m.iova, m.bytes) &&
                  !space.map(&ranges_[m.idx], memory_[m.idx],
                             {ArmSmmu4KRead | ArmSmmu4KWrite | ArmSmmu4KPrivileged, false}));
            iovas_[m.idx] = m.iova;
        }

        BaldurA840RingBuffers bufs{};
        bufs.ring_bytes = A840_RING_BYTES;
        bufs.memptrs_bytes = Page;
        bufs.record_bytes = A840_PREEMPT_RECORD_BYTES;
        bufs.smmu_info_cpu = memory_[BufSmmuInfo].mapping();
        bufs.smmu_info_iova = iovas_[BufSmmuInfo];
        bufs.postamble_cpu = memory_[BufPostamble].mapping();
        bufs.postamble_iova = iovas_[BufPostamble];
        for (unsigned r = 0; r < GpuRings::Count; ++r) {
            bufs.ring_cpu[r] = memory_[BufRing + r].mapping();
            bufs.ring_iova[r] = iovas_[BufRing + r];
            bufs.memptrs_cpu[r] = memory_[BufMemptrs + r].mapping();
            bufs.memptrs_iova[r] = iovas_[BufMemptrs + r];
            bufs.record_cpu[r] = records_[r].get();
            bufs.record_iova[r] = record_iova_[r];
        }

        const uint64_t ttbr0 = root_ | (uint64_t(A840_SMMU_GPU_ASID) << 48);
        const BaldurA840RingIo io = {this, ringWrite, ringRead, barrier, fenceStatus, nullptr};
        CHECK(rings.attach(io, bufs, ttbr0) == kIOReturnSuccess);

        const auto *info = static_cast<const uint32_t *>(memory_[BufSmmuInfo].mapping());
        CHECK(info[0] == A840_PREEMPT_SMMU_INFO_MAGIC &&
              (info[2] | (uint64_t(info[3]) << 32)) == ttbr0);
    }

    uint32_t onRing(unsigned ring) const
    {
        return rings[ring].lastSubmitted() - rings[ring].completed();
    }

    /* Run the next submission up to its fence; false when none or stopped before fence. */
    bool step()
    {
        for (;;) {
            Ring &r = rings_[loaded_];
            uint32_t *const shadow = memptrs(loaded_);
            const auto *words = static_cast<const uint32_t *>(memory_[BufRing + loaded_].mapping());
            __atomic_store_n(&shadow[A840_MEMPTRS_RPTR / 4u], r.at, __ATOMIC_RELEASE);
            if (leaving() && mayLeave(r, words)) {
                cntl_ = 0x350u; /* CP accepted switch request and is saving */
                if (slow_switch) {
                    return false;
                }
                change();
                continue;
            }
            if (r.at == r.wptr) {
                return false;
            }
            uint32_t at = r.at;
            const auto next = [&] {
                const uint32_t w = words[at];
                at = (at + 1u) % RingWords;
                return w;
            };
            const uint32_t header = next();
            const uint32_t opcode = (header >> 16) & 0x7fu;
            if ((header >> 28) == 4u) {
                for (uint32_t n = header & 0x7fu; n; --n) {
                    (void)next();
                }
                r.at = at;
                continue;
            }
            uint32_t payload[12]{};
            const uint32_t n = header & 0x3fffu;
            for (uint32_t i = 0; i < n; ++i) {
                const uint32_t w = next();
                if (i < 12u) {
                    payload[i] = w;
                }
            }
            const auto address = [&](unsigned i) {
                return payload[i] | (uint64_t(payload[i + 1u]) << 32);
            };
            if (opcode == A8XX_PM4_CP_INDIRECT_BUFFER) {
                const size_t before = ran.size();
                const Ran end = runIb(address(0), payload[2], r.progress);
                if (end == Ran::Hung) {
                    r.inside = false;
                }
                if (end != Ran::All) {
                    return false;
                }
                CHECK(!(ran[before] & Continued) || r.opcode == opcode);
            }
            r.at = at;
            r.opcode = opcode;
            if (opcode == A8XX_PM4_CP_RESET_CONTEXT_STATE) {
                r.save = 0;
            }
            if (opcode == A8XX_PM4_CP_SET_PSEUDO_REG) {
                CHECK(n == 12u && payload[3] == A8XX_PSEUDO_REG_NON_SECURE_SAVE_ADDR);
                r.save = address(4);
            }
            if (opcode == A8XX_PM4_CP_SET_AMBLE) {
                CHECK(address(0) == PostambleIova && payload[2] == A8XX_CP_SET_AMBLE_KMD(11u));
            }
            if (opcode == A8XX_PM4_CP_SET_MARKER &&
                (payload[0] == A8XX_CP_SET_MARKER_IB1LIST_START || payload[0] == A8XX_CP_SET_MARKER_IB1LIST_END)) {
                CHECK(loaded_ != BaldurA840Rings::Desktop);
                r.inside = (payload[0] == A8XX_CP_SET_MARKER_IB1LIST_START);
            }
            if (opcode == A8XX_PM4_CP_CONTEXT_SWITCH_YIELD && leaving() && !slow_switch) {
                change();
            }
            if (opcode == A8XX_PM4_CP_REG_TO_MEM) {
                CHECK(payload[0] == A8XX_CP_REG_TO_MEM_64(A8XX_CP_ALWAYS_ON_COUNTER));
                const uint64_t count = counter(GpuNow());
                std::memcpy(cpu(address(1), true), &count, 8u);
            }
            if (opcode == A8XX_PM4_CP_EVENT_WRITE7 && (payload[0] & A8XX_CP_EVENT_WRITE7_IRQ)) {
                CHECK(address(1) == iovas_[BufMemptrs + loaded_] + A840_MEMPTRS_FENCE);
                __atomic_store_n(&shadow[A840_MEMPTRS_RPTR / 4u], at, __ATOMIC_RELEASE);
                __atomic_store_n(&shadow[A840_MEMPTRS_FENCE / 4u], payload[3], __ATOMIC_RELEASE);
                return true;
            }
        }
    }

    void restart()
    {
        for (Ring &r : rings_) {
            r = {};
        }
        loaded_ = 0;
        cntl_ = 0;
        tlb_.clear();
        rings.restart();
        CHECK(!rings[BaldurA840Rings::Desktop].begin() && !step() && !keepalive_);
    }

    void wipe()
    {
        rings.wipe();
        for (unsigned r = 0; r < GpuRings::Count; ++r) {
            CHECK(!lastByte(r));
        }
    }
};

#endif
