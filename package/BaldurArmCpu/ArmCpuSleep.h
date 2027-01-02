// SPDX-License-Identifier: BSD-2-Clause-Patent
// Platform sleep (suspend to idle) for boards without Apple's sleep hardware, the logic ArmCpu.cpp applies while the system sleeps:
// the boot core waits with interrupts masked for one of the board's wake sources, the other cores are off (PSCI CPU_OFF). While it
// waits only the wake sources stay enabled at the distributor; a pending interrupt is a wake when the board says so (should_wake) or
// when it is the wake-after timer. Interrupt numbers are GIC INTIDs (SPI n is INTID 32 + n). Host-tested by tests/armcpu_sleep_host.c.
#ifndef ARMCPU_SLEEP_H
#define ARMCPU_SLEEP_H
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

// GICD_ISENABLER<n> words: word 0 (SGIs and PPIs, banked per core) is left alone, words 1..31 cover INTIDs 32..1023.
#define ARMCPU_SLEEP_SPI_WORDS 32u
#define ARMCPU_SLEEP_NO_TIMER 0xffffffffu

#define ARMCPU_SLEEP_NEVER UINT64_MAX
#define ARMCPU_SLEEP_SPURIOUS 1023u
// A line the board turns down this many times in a row, each within a millisecond of the last, is a storm (armcpu_sleep_storm).
#define ARMCPU_SLEEP_STORM_LIMIT 1000u

// What a board gives ArmCpu (armcpu_sleep_register): prepare and restore run on the boot core with interrupts masked, before and after
// the wait; should_wake is asked about a pending wake source and may clear that source's own status when it answers 0. tick, when set,
// runs every tick_s seconds while the system sleeps (the board's watchdog ping), and the wait goes on.
struct armcpu_sleep_board {
    void (*prepare)(void);
    int (*should_wake)(uint32_t intid);
    void (*restore)(void);
    const uint32_t *wake_spis;
    uint32_t wake_spi_count;
    void (*tick)(void);
    uint32_t tick_s;
};
#define ARMCPU_SLEEP_BOARD_SIZE 56u

// Storm: a line kept firing after the board turned it down, and masking it left nothing to wake the system, so it woke.
enum armcpu_wake_reason {ArmcpuWakeNone, ArmcpuWakeSource, ArmcpuWakeTimer, ArmcpuWakeStorm};

// phase: 1 in the hook, 2 the other cores off, 3 waiting, 4 woken, 5 restored (the last one reached shows where a hang stopped).
// masked: storming lines turned off for the rest of a sleep; ticks: board ticks; unarmed: sleeps that returned at once, nothing armed.
struct armcpu_sleep_stats {
    uint32_t phase, entries, spurious, last_intid, last_reason, cpu_off_failures;
    uint64_t asleep_ticks;
    uint32_t masked, ticks, unarmed;
};
#define ARMCPU_SLEEP_STATS_SIZE 48u

// The distributor enables to keep while asleep: those of the wake sources that were enabled before.
static inline void armcpu_sleep_keep(const uint32_t saved[ARMCPU_SLEEP_SPI_WORDS], const uint32_t *wake_spis, uint32_t count,
                                     uint32_t keep[ARMCPU_SLEEP_SPI_WORDS])
{
    memset(keep, 0, ARMCPU_SLEEP_SPI_WORDS * sizeof *keep);
    for (uint32_t i = 0; i < count; ++i) {
        const uint32_t intid = wake_spis[i];
        if (intid < 32 || intid > 1019) continue;
        const uint32_t bit = 1u << (intid % 32);
        keep[intid / 32] |= saved[intid / 32] & bit;
    }
}

// What a pending interrupt means for the wait: the board's yes first, then the wake-after timer, else keep waiting.
static inline enum armcpu_wake_reason armcpu_sleep_decide(uint32_t intid, int board_says_wake, uint32_t timer_intid)
{
    if (board_says_wake) return ArmcpuWakeSource;
    if (timer_intid != ARMCPU_SLEEP_NO_TIMER && intid == timer_intid) return ArmcpuWakeTimer;
    return ArmcpuWakeNone;
}

// Whether a wake source stays enabled while asleep (word 0 is never kept). With none and no wake-after timer nothing could end the
// wait, so the hook returns at once.
static inline int armcpu_sleep_armed(const uint32_t keep[ARMCPU_SLEEP_SPI_WORDS])
{
    for (uint32_t w = 1; w < ARMCPU_SLEEP_SPI_WORDS; ++w)
        if (keep[w]) return 1;
    return 0;
}

// The counter value `seconds` after start, for CNTV_CVAL (a 64-bit absolute deadline: an hour at 19.2 MHz is past CNTV_TVAL's 31 bits).
static inline uint64_t armcpu_sleep_deadline(uint64_t start, uint32_t seconds, uint64_t hz)
{
    return seconds ? start + (uint64_t)seconds * hz : ARMCPU_SLEEP_NEVER;
}

static inline uint64_t armcpu_sleep_next(uint64_t wake_at, uint64_t tick_at) {return wake_at < tick_at ? wake_at : tick_at;}

// What the virtual timer firing at now means: the wake-after deadline reached (it wins over a tick due at the same time), else a board
// tick due (the next one tick_ticks from now), else nothing (early, or spurious).
enum armcpu_timer_event {ArmcpuTimerNothing, ArmcpuTimerTick, ArmcpuTimerWake};
static inline enum armcpu_timer_event armcpu_sleep_timer(uint64_t now, uint64_t wake_at, uint64_t *tick_at, uint64_t tick_ticks)
{
    if (now >= wake_at) return ArmcpuTimerWake;
    if (*tick_at != ARMCPU_SLEEP_NEVER && now >= *tick_at) {
        *tick_at = now + tick_ticks;
        return ArmcpuTimerTick;
    }
    return ArmcpuTimerNothing;
}

// The lowest kept wake source pending at the distributor (GICD_ISPENDR words), 1023 if none. The timer's PPI outranks device SPIs, so
// when it fires the board is asked about these first: a real wake at the same moment as the timer wins.
static inline uint32_t armcpu_sleep_pending_source(const uint32_t pending[ARMCPU_SLEEP_SPI_WORDS],
                                                   const uint32_t keep[ARMCPU_SLEEP_SPI_WORDS])
{
    for (uint32_t w = 1; w < ARMCPU_SLEEP_SPI_WORDS; ++w) {
        const uint32_t both = pending[w] & keep[w];
        if (both) return w * 32 + (uint32_t)__builtin_ctz(both);
    }
    return ARMCPU_SLEEP_SPURIOUS;
}

// A turned-down line counted towards a storm: the same INTID as the last one, within window ticks of it. Returns 1 at the limit, and
// counts afresh after it.
struct armcpu_sleep_storm {uint32_t intid, count; uint64_t last;};
static inline int armcpu_sleep_storm(struct armcpu_sleep_storm *s, uint32_t intid, uint64_t now, uint64_t window)
{
    if (s->count == 0 || intid != s->intid || now - s->last > window) {
        s->intid = intid;
        s->count = 0;
    }
    s->last = now;
    if (++s->count < ARMCPU_SLEEP_STORM_LIMIT) return 0;
    s->count = 0;
    return 1;
}

// Clears `intid` from both the active sleep `keep` mask and the resume `saved` mask so a board-disarmed
// wake SPI (e.g., stormed DT2W INTID 647) immediately reflects in armcpu_sleep_armed(keep) and is NEVER
// re-enabled when sleepBootWait() restores GICD_ISENABLER on resume.
static inline int armcpu_sleep_mask_spi_in_tables(uint32_t keep[ARMCPU_SLEEP_SPI_WORDS],
                                                  uint32_t saved[ARMCPU_SLEEP_SPI_WORDS],
                                                  uint32_t intid)
{
    if (intid < 32u || intid > 1019u) return 0;
    const uint32_t w = intid / 32u;
    const uint32_t bit = 1u << (intid % 32u);
    const int hadKeep = (keep != NULL) ? ((keep[w] & bit) != 0u) : 0;
    if (keep != NULL) keep[w] &= ~bit;
    if (saved != NULL) saved[w] &= ~bit;
    return hadKeep;
}

// Per-source, time-windowed runaway SPI storm detector for ArmCpu::interrupt().
// Tracks up to ARMCPU_IRQ_STORM_SLOTS independent SPIs simultaneously (so two alternating stuck sources
// cannot cancel each other's counts) and only trips when a single SPI hits ARMCPU_IRQ_STORM_LIMIT within
// `window_ticks` (so cumulative slow legitimate backlog does not falsely trip permanent masking).
#define ARMCPU_IRQ_STORM_SLOTS 8u
#define ARMCPU_IRQ_STORM_LIMIT 16384u

struct armcpu_irq_storm_slot {
    uint32_t intid;
    uint32_t count;
    uint64_t window_start;
    uint64_t last_tick;
};

struct armcpu_irq_storm_tracker {
    struct armcpu_irq_storm_slot slots[ARMCPU_IRQ_STORM_SLOTS];
};

static inline int armcpu_irq_storm_record(struct armcpu_irq_storm_tracker *t,
                                          uint32_t intid,
                                          uint64_t now,
                                          uint64_t window_ticks,
                                          uint32_t *out_count,
                                          uint64_t *out_duration_ticks)
{
    if (t == NULL || intid < 32u || intid >= 1020u) return 0;
    uint32_t idx = ARMCPU_IRQ_STORM_SLOTS;
    uint32_t emptyIdx = ARMCPU_IRQ_STORM_SLOTS;
    uint32_t evictIdx = 0u;
    uint32_t minCount = UINT32_MAX;
    for (uint32_t i = 0u; i < ARMCPU_IRQ_STORM_SLOTS; ++i) {
        if (t->slots[i].intid == intid) {
            idx = i;
            break;
        }
        if (t->slots[i].intid == 0u) {
            if (emptyIdx == ARMCPU_IRQ_STORM_SLOTS) emptyIdx = i;
        } else if (t->slots[i].count < minCount ||
                   (t->slots[i].count == minCount && t->slots[i].last_tick < t->slots[evictIdx].last_tick)) {
            minCount = t->slots[i].count;
            evictIdx = i;
        }
    }
    if (idx == ARMCPU_IRQ_STORM_SLOTS) {
        idx = (emptyIdx != ARMCPU_IRQ_STORM_SLOTS) ? emptyIdx : evictIdx;
        t->slots[idx].intid = intid;
        t->slots[idx].count = 1u;
        t->slots[idx].window_start = now;
        t->slots[idx].last_tick = now;
        return 0;
    }
    struct armcpu_irq_storm_slot *slot = &t->slots[idx];
    if (window_ticks != 0ULL && (now - slot->window_start) > window_ticks) {
        slot->window_start = now;
        slot->count = 1u;
        slot->last_tick = now;
        return 0;
    }
    slot->last_tick = now;
    if (++slot->count >= ARMCPU_IRQ_STORM_LIMIT) {
        if (out_count != NULL) *out_count = slot->count;
        if (out_duration_ticks != NULL) *out_duration_ticks = now - slot->window_start;
        slot->intid = 0u;
        slot->count = 0u;
        slot->window_start = 0ULL;
        slot->last_tick = 0ULL;
        return 1;
    }
    return 0;
}

#ifdef __cplusplus
extern "C" {
#endif
void armcpu_complete_cpu_init_once(void);
int armcpu_sleep_register(const struct armcpu_sleep_board *board);
void armcpu_sleep_unregister(void);
void armcpu_sleep_begin_shutdown(void);
bool armcpu_sleep_shutdown(void);
void armcpu_sleep_mask_wake_spi(uint32_t intid);
extern volatile uint32_t armcpu_sleep_board_ready;
#ifdef __cplusplus
}
#endif

#endif
