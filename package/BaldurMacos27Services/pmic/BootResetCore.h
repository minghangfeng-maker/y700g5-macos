// SPDX-License-Identifier: MIT
// Reboot-into-fastboot control for the sheng board: one byte of the PMIC's SDAM scratch memory (the cell the stock bootloader reads as the
// reboot reason) written through the SPMI PMIC arbiter, then a PSCI SYSTEM_RESET. The register facts are the SM8550 devicetree's
// (arbiter "core" 0xc400000, "chnls" 0xc500000, "obsrvr" 0xc440000, "cnfg" 0xc42d000, EE 0; SDAM at PMIC SID 0 register 0x7100, reboot-reason
// cell at byte 0x48 bits 7:1, bootloader = 2) and the arbiter's version-7 layout as the mainline driver documents it.
// The core is pure register-pointer code so a host test can drive it against a software model of the arbiter.
#ifndef BOOT_RESET_CORE_H
#define BOOT_RESET_CORE_H
#ifndef BOOT_RESET_CORE_TYPES
#include <stdint.h>
#endif

enum {
  BR_VERSION_V7_MIN = 0x70000000u, BR_VERSION_V8_MIN = 0x80000000u,
  BR_FEATURES = 0x04, BR_FEATURES_APIDS_MASK = 0x7ffu,
  BR_APID_MAP = 0x2000,                     // core + 0x2000 + 4*apid: bits 19:8 PPID, bit 24 IRQ owner
  BR_CNFG_OWNER = 0x00,                     // cnfg + 4*apid: bits 2:0 the EE allowed to write the APID
  BR_OBS_EE_STRIDE = 0x8000, BR_OBS_APID_STRIDE = 0x20,   // observer (read) channels: 0x8000*EE + 0x20*APID
  BR_CHNL_APID_STRIDE = 0x1000,             // read/write channels: 0x1000*APID
  BR_CMD = 0x00, BR_STATUS = 0x08, BR_WDATA0 = 0x10, BR_RDATA0 = 0x18,
  BR_OP_EXT_WRITEL = 0, BR_OP_EXT_READL = 1,
  BR_STATUS_DONE = 1u << 0, BR_STATUS_ERRORS = 0xeu,      // bits 1..3: failed, denied, dropped
  BR_SDAM_PPID = 0x071, BR_REBOOT_CELL = 0x48,
  BR_REBOOT_MASK = 0xfe, BR_REBOOT_SHIFT = 1, BR_REBOOT_BOOTLOADER = 2,
  BR_POLLS = 100000,
  BR_WDT_CONTROL = 0x86000005u, BR_WDT_STATUS = 0x86000006u,
  BR_WDT_PING = 0x86000007u, BR_WDT_SET_TIME = 0x86000008u,
  BR_WDT_ENABLE = 3, BR_WDT_DISABLE = 2, BR_WDT_TIMEOUT_MS = 30000
};
// Step guards, counter ticks at which each runs out, 0 for none: a step that may leave the tablet without a console, or stuck in one thread,
// arms its own; once one has run out the watchdog is not pinged any more. The user's is kern.wuji_guard. The deadman's (kern.wuji_deadman) is armed
// from the boot on where wuji-autoreset is far away: launchd's org.unixnu.wuji-deadman gives it another hour as long as macOS is well.
// int boot_reset_guard(unsigned which, uint32_t seconds) (BootReset.c) arms one for so many seconds from now, or disarms it with 0, and returns
//   BR_GUARD_DONE      armed, or disarmed: that guard will not reset the tablet any more;
//   BR_GUARD_NOBODY    ENXIO, arming only: no thread pings the watchdog, so nothing would act on it. Do not begin the step;
//   BR_GUARD_INVALID   EINVAL: no such guard, or more than a day;
//   BR_GUARD_OVER      ETIMEDOUT: a guard, this or another, has run out, or a reset has been asked for (boot_reset_watchdog_stop). It is on its
//                      way and nothing takes it back: begin nothing, and do not report the step as good.
// Every caller has to look at it, at the disarming above all.
enum {BR_GUARD_USER, BR_GUARD_USB, BR_GUARD_DISPLAY, BR_GUARD_SLEEP, BR_GUARD_DPOUT, BR_GUARD_LINK, BR_GUARD_DEADMAN, BR_GUARDS};
enum {BR_GUARD_DONE = 0, BR_GUARD_NOBODY = 6, BR_GUARD_INVALID = 22, BR_GUARD_OVER = 60};
static inline uint64_t br_guard_first(const uint64_t at[BR_GUARDS]) {
  uint64_t first = 0;
  for (unsigned i = 0; i < BR_GUARDS; i++) {
    const uint64_t t = __atomic_load_n(&at[i], __ATOMIC_ACQUIRE);
    if (t && (!first || t < first)) first = t;
  }
  return first;
}
// How long the pinging thread may sleep: to the first guard, 10 s at most, 0 once a guard has run out.
static inline unsigned br_guard_sleep_ms(const uint64_t at[BR_GUARDS], uint64_t now, uint64_t hz) {
  const uint64_t first = br_guard_first(at);
  if (!first) return 10000;
  if (first <= now) return 0;
  const uint64_t ms = (first - now) * 1000 / hz + 1;
  return ms < 10000 ? (unsigned)ms : 10000;
}
// The reset goes one way. *over is 1 for good once a guard has run out or somebody has asked for the reset (boot_reset_watchdog_stop), and
// from then on nobody pings and no guard is armed, moved or disarmed. That a guard has run out is settled in its own word, by one compare and
// swap: either the new value is in before anybody has seen it run out, or BR_GUARD_LATCHED is, a tick that is always past. No lock: these run
// in a panic and with interrupts masked too. clock: read anew for each decision, a time from before it would let a late disarming win.
enum {BR_GUARD_LATCHED = 1};
static inline int br_guard_over(uint64_t guards[BR_GUARDS], unsigned *over, uint64_t (*clock)(void)) {
  for (unsigned i = 0; i < BR_GUARDS && !__atomic_load_n(over, __ATOMIC_ACQUIRE); i++) {
    uint64_t at = __atomic_load_n(&guards[i], __ATOMIC_ACQUIRE);
    while (at && at <= clock())
      if (__atomic_compare_exchange_n(&guards[i], &at, (uint64_t)BR_GUARD_LATCHED, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        __atomic_store_n(over, 1, __ATOMIC_RELEASE);
        break;
      }
  }
  return __atomic_load_n(over, __ATOMIC_ACQUIRE) != 0;
}
// ticks: from now, 0 to disarm. What ran out or was asked for before the new value was in wins, whoever looks first.
static inline int br_guard_set(uint64_t guards[BR_GUARDS], unsigned *over, unsigned which, uint64_t ticks, uint64_t (*clock)(void)) {
  uint64_t old = __atomic_load_n(&guards[which], __ATOMIC_ACQUIRE);
  do {
    if (br_guard_over(guards, over, clock)) return BR_GUARD_OVER;
  } while (!__atomic_compare_exchange_n(&guards[which], &old, ticks ? clock() + ticks : 0, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE));
  if (old && old <= clock()) __atomic_store_n(&guards[which], (uint64_t)BR_GUARD_LATCHED, __ATOMIC_RELEASE);
  return br_guard_over(guards, over, clock) ? BR_GUARD_OVER : BR_GUARD_DONE;
}
// A ping only for a counter that moves: every guard is a tick of it, and with it standing still none would ever run out. after: the counter once
// the thread has slept ms (by another clock) from before. A sleep may be cut short by nothing, so half of it is far below what one takes.
static inline int br_counter_moved(uint64_t before, uint64_t after, unsigned ms, uint64_t hz) {
  return after > before && after - before >= (uint64_t)ms * hz / 2000;
}
struct br_arbiter {
  volatile uint32_t *core;   // 0x3000 bytes
  volatile uint32_t *cnfg;   // 0x4000 bytes
  uint8_t ee;
};
struct br_found {uint32_t version, apids; int apid, owner;};

static inline uint32_t br_cmd(uint8_t op, uint8_t byte_addr, uint8_t bc) {return ((uint32_t)op << 27) | ((uint32_t)byte_addr << 4) | (bc & 7u);}

// Version, APID count and the APID that serves the SDAM peripheral for this EE. 0 on success; every refusal has its own code.
static inline int br_find(const struct br_arbiter *a, struct br_found *f) {
  f->version = a->core[0]; f->apids = a->core[BR_FEATURES / 4] & BR_FEATURES_APIDS_MASK; f->apid = -1; f->owner = -1;
  if (f->version < BR_VERSION_V7_MIN || f->version >= BR_VERSION_V8_MIN) return 1;   // not the layout this code knows
  if (!f->apids || f->apids > 1024) return 2;
  for (uint32_t i = 0; i < f->apids; ++i) {
    uint32_t map = a->core[(BR_APID_MAP + 4 * i) / 4];
    if (!map || ((map >> 8) & 0xfff) != BR_SDAM_PPID) continue;
    int owner = (int)(a->cnfg[(BR_CNFG_OWNER + 4 * i) / 4] & 7u);
    // As the mainline driver picks it: the first mapping, replaced by one this EE owns.
    if (f->apid < 0 || owner == a->ee) {f->apid = (int)i; f->owner = owner;}
  }
  return f->apid < 0 ? 3 : 0;
}
// Until then STATUS can still say "done" of the command before, and a byte read is 0 (wuji: 0 for the second read in a row, and one more
// look first was not enough). A command takes some 3 us on the wire.
#define BR_SETTLE_US 5
extern void IODelay(unsigned microseconds);
static inline int br_wait(volatile uint32_t *base) {
  IODelay(BR_SETTLE_US);
  for (unsigned n = 0; n < BR_POLLS; ++n) {
    uint32_t s = base[BR_STATUS / 4];
    if (s & BR_STATUS_DONE) return (s & BR_STATUS_ERRORS) ? 2 : 0;
  }
  return 1;
}
// One byte of the peripheral through the observer channel of this EE. obs/chn point at the channel bases (not the apid's channel).
static inline int br_read8(volatile uint32_t *obs, const struct br_arbiter *a, int apid, uint8_t byte_addr, uint8_t *value) {
  volatile uint32_t *ch = obs + (BR_OBS_EE_STRIDE * a->ee + BR_OBS_APID_STRIDE * (uint32_t)apid) / 4;
  ch[BR_CMD / 4] = br_cmd(BR_OP_EXT_READL, byte_addr, 0);
  int rc = br_wait(ch);
  if (rc) return rc;
  *value = (uint8_t)ch[BR_RDATA0 / 4];
  return 0;
}
static inline int br_write8(volatile uint32_t *chn, int apid, uint8_t byte_addr, uint8_t value) {
  volatile uint32_t *ch = chn + (BR_CHNL_APID_STRIDE * (uint32_t)apid) / 4;
  ch[BR_WDATA0 / 4] = value;
  ch[BR_CMD / 4] = br_cmd(BR_OP_EXT_WRITEL, byte_addr, 0);
  return br_wait(ch);
}
// Sets the reboot-reason cell to "bootloader", leaving bit 0, and reads it back. 0 = written and verified.
static inline int br_set_bootloader(volatile uint32_t *obs, volatile uint32_t *chn, const struct br_arbiter *a, int apid, uint8_t *before,
                                    uint8_t *after) {
  int rc = br_read8(obs, a, apid, BR_REBOOT_CELL, before);
  if (rc) return 10 + rc;
  uint8_t next = (uint8_t)((*before & ~BR_REBOOT_MASK) | (BR_REBOOT_BOOTLOADER << BR_REBOOT_SHIFT));
  rc = br_write8(chn, apid, BR_REBOOT_CELL, next);
  if (rc) return 20 + rc;
  rc = br_read8(obs, a, apid, BR_REBOOT_CELL, after);
  if (rc) return 30 + rc;
  return *after == next ? 0 : 40;
}
#endif
