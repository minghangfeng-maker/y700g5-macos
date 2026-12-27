/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Baldur USB CDC-ACM early console (Lenovo Legion Tab Y700 Gen 5 / TB323FU).
 *
 * The SM8850P DWC3 controller has already been left clocked and in device
 * role by the bootloader (ABL), so the early XNU kernel can reuse it as a
 * polled USB CDC-ACM serial port for bring-up logs over the active USB-C
 * connector (long-edge full-featured USB 3.2+DP+HS port when TLMM GPIO 30=0,
 * or short-edge USB 2.0 port when GPIO 30=1; no interrupts, no IOKit, no allocation).
 *
 * Hardware (docs/M2-CONTRACT.md section 1 + board.toml):
 *   DWC3 core     0x0A600000 .. 0x0A60E000 (core registers at +0xC000)
 *   QSCRATCH      0x0A6F8800
 *   GCC USB page  0x00139000
 *   APPS SMMU     0x15000000 (0x200000), USB SID 0x40
 *
 * Boot-args:
 *   baldur-usb-cdc=0       disable (default: enabled when the kernel calls init)
 *   baldur-usb-cdc=1       enable
 *
 * Exported (see baldur_usb_cdc.h):
 *   baldur_usb_cdc_init(void)        from arm_init() (XNU_BALDUR_USB_CDC=1)
 *   baldur_usb_cdc_putc(int c)       from serial_console cnputc()
 *   baldur_usb_cdc_write / flush / poll / panic / thread_start
 */

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <kern/clock.h>
#include <kern/cpu_number.h>
#include <kern/processor.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/msgbuf.h>
#include <vm/pmap.h>

#include "Dwc3.h"
#include "baldur_usb_cdc.h"

#define BALDUR_USB_GCC_PHYS        0x00139000ULL
#define BALDUR_USB_GCC_BYTES       0x1000U
#define BALDUR_USB_GDSCR           0x04U
#define BALDUR_USB_CLK_CORE        0x18U
#define BALDUR_USB_CLK_SLEEP       0x28U
#define BALDUR_USB_CLK_MOCK_UTMI   0x2CU
#define BALDUR_USB_CLK_CFG_AXI     0x90U
#define BALDUR_USB_CLK_AGGRE_AXI   0x94U
#define BALDUR_USB_PHY_BCR_PHYS    0x00112000ULL
#define BALDUR_USB_TCSR_PAGE_PHYS  0x01FD5000ULL
#define BALDUR_USB_TCSR_USB2_OFF   0x05CU
#define BALDUR_USB_M31_PHY_PHYS    0x088E3000ULL
#define BALDUR_USB_DWC_PHYS        0x0A600000ULL
#define BALDUR_USB_DWC_BYTES       0xE000U
#define BALDUR_USB_SMMU_PHYS       0x15000000ULL
#define BALDUR_USB_SMMU_BYTES      0x200000U
#define BALDUR_USB_SID             0x40U
#define BALDUR_USB_QSCRATCH_PHYS   0x0A6F8800ULL
#define BALDUR_USB_IOVA            0x90000000ULL

#define BALDUR_USB_RING_BYTES      (256u * 1024u)

#define BALDUR_USB_VID             0x1209
#define BALDUR_USB_PID             0x323F

static uint8_t ring[BALDUR_USB_RING_BYTES];
static uint64_t ring_end, tx_cursor, ring_lost;
static volatile uint32_t ring_lock, dev_lock, panic_once;
static volatile uint32_t capture, active, thread_running;
static volatile uint32_t host_requested;
static uint32_t last_soffn;
static uint32_t soffn_init;
static uint32_t msgbuf_init_done;
static uint32_t msgbuf_cursor;
static uint32_t msgbuf_size_cached;
static uint8_t msgbuf_prev_ch;
static uint64_t freq;

static uintptr_t gcc, regs, smmu, qs, tcsr, m31, phy_bcr;
static uint64_t dma_phys;
static uint64_t pt_phys;
static uint64_t ctx[DWC3_CONTEXT_BYTES / 8];
static uint8_t dma_buf[DWC3_DMA_BYTES] __attribute__((aligned(4096)));
static uint64_t usb_pt[3u * 512u] __attribute__((aligned(4096)));
static const char *hw_err;
static uint32_t trace_ev, trace_a, trace_b;
static uint32_t diag_gcc_bcr, diag_gcc_gdscr, diag_smmu_cr0, diag_smmu_id0, diag_smmu_id1, diag_dwc3_id;
static uint32_t smmu_slot = 0xffffffffu;
static uint32_t smmu_bank = 0xffffffffu;
static uint32_t smmu_pages;
static uint32_t smmu_claim_state;   /* 1 S1 new slot, 2 S1 rebound slot */

static uint64_t
ticks (void)
{
  uint64_t v;
  __asm__ volatile ("isb\n\tmrs %0, cntvct_el0" : "=r" (v));
  return v;
}

static uint32_t
rd (uintptr_t b, uint32_t o)
{
  uint32_t v = *(volatile uint32_t *)(b + o);
  __asm__ volatile ("dmb oshld" ::: "memory");
  return v;
}

static void
wr (uintptr_t b, uint32_t o, uint32_t v)
{
  __asm__ volatile ("str %w0, [%1]\n\tdsb sy" :: "r" (v), "r" (b + o) : "memory");
}

static uint64_t
rd64 (uintptr_t b, uint32_t o)
{
  uint64_t v = *(volatile uint64_t *)(b + o);
  __asm__ volatile ("dmb oshld" ::: "memory");
  return v;
}

static void
wr64 (uintptr_t b, uint32_t o, uint64_t v)
{
  __asm__ volatile ("str %0, [%1]\n\tdsb sy" :: "r" (v), "r" (b + o) : "memory");
}

static void
clean_range (const void *cpu, size_t bytes)
{
  uintptr_t p = (uintptr_t)cpu;
  uintptr_t end = (p + bytes + 63u) & ~(uintptr_t)63u;
  for (p &= ~(uintptr_t)63u; p < end; p += 64u) {
    __asm__ volatile ("dc cvac, %0" :: "r" (p) : "memory");
  }
  __asm__ volatile ("dsb sy" ::: "memory");
}

static int
trylock (volatile uint32_t *l)
{
  uint32_t zero = 0;
  return __atomic_compare_exchange_n (l, &zero, 1u, 0u, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED);
}

static void
unlock (volatile uint32_t *l)
{
  __atomic_store_n (l, 0u, __ATOMIC_RELEASE);
}

static void
spin_us (uint64_t us)
{
  uint64_t start = ticks ();
  uint64_t want = us * freq / 1000000u;
  while (ticks () - start < want) {
    __asm__ volatile ("yield");
  }
}

static void
ring_put (uint8_t b)
{
  if (!trylock (&ring_lock)) {
    __atomic_fetch_add (&ring_lost, 1, __ATOMIC_RELAXED);
    return;
  }
  ring[ring_end % BALDUR_USB_RING_BYTES] = b;
  ring_end++;
  unlock (&ring_lock);
}

static void
ring_puts (const char *s)
{
  while (*s) {
    ring_put ((uint8_t)*s++);
  }
}

static void
ring_hex (uint32_t v)
{
  static const char digits[] = "0123456789abcdef";
  char out[11];
  unsigned i;

  out[0] = '0';
  out[1] = 'x';
  for (i = 0u; i < 8u; i++) {
    out[2u + i] = digits[(v >> (28u - 4u * i)) & 15u];
  }
  out[10] = 0;
  ring_puts (out);
}

/* One compact line with the three IDs the bring-up report needs:
 * GCC BCR/GDSCR, APPS SMMU CR0/IDR0/IDR1 and the DWC3 GSNPSID, plus the
 * stream-match slot and context bank claimed for USB SID 0x40. */
static void
diag_log (void)
{
  ring_puts ("BALDUR_USB: diag gcc bcr=");
  ring_hex (diag_gcc_bcr);
  ring_puts (" gdscr=");
  ring_hex (diag_gcc_gdscr);
  ring_puts (" smmu cr0=");
  ring_hex (diag_smmu_cr0);
  ring_puts (" id0=");
  ring_hex (diag_smmu_id0);
  ring_puts (" id1=");
  ring_hex (diag_smmu_id1);
  ring_puts (" dwc3 id=");
  ring_hex (diag_dwc3_id);
  ring_puts (" sid=0x40 smr=");
  ring_hex (smmu_slot);
  ring_puts (" bank=");
  ring_hex (smmu_bank);
  ring_puts (" pages=");
  ring_hex (smmu_pages);
  ring_puts (" claim=");
  ring_hex (smmu_claim_state);
  ring_puts ("\r\n");
}

static size_t
ring_take (uint8_t *out, size_t cap)
{
  size_t n = 0;
  if (!trylock (&ring_lock)) {
    return 0;
  }
  if (ring_end - tx_cursor > BALDUR_USB_RING_BYTES) {
    ring_lost += ring_end - tx_cursor - BALDUR_USB_RING_BYTES;
    tx_cursor = ring_end - BALDUR_USB_RING_BYTES;
  }
  while (tx_cursor < ring_end && n < cap) {
    out[n++] = ring[tx_cursor++ % BALDUR_USB_RING_BYTES];
  }
  unlock (&ring_lock);
  return n;
}

/* ---- DWC3 platform callbacks --------------------------------------------- */

static uint32_t
io_rd (void *c, uint32_t o)
{
  (void)c;
  return o < BALDUR_USB_DWC_BYTES && !(o & 3) ? rd (regs, o) : 0;
}

static void
io_wr (void *c, uint32_t o, uint32_t v)
{
  (void)c;
  if (o < BALDUR_USB_DWC_BYTES && !(o & 3)) {
    wr (regs, o, v);
  }
}

static void
io_delay (void *c, uint32_t us)
{
  (void)c;
  spin_us (us);
}

static void
io_barrier (void *c)
{
  (void)c;
  __asm__ volatile ("dsb sy" ::: "memory");
}

static void
io_sync (void *c, void *cpu, size_t bytes, enum dwc3_sync_direction d)
{
  uintptr_t p = (uintptr_t)cpu, base = (uintptr_t)dma_buf, end;
  (void)c;
  if (p < base || p > base + DWC3_DMA_BYTES || bytes > base + DWC3_DMA_BYTES - p) {
    return;
  }
  end = (p + bytes + 63) & ~(uintptr_t)63;
  for (p &= ~(uintptr_t)63; p < end; p += 64) {
    if (d == DWC3_TO_DEVICE) {
      __asm__ volatile ("dc cvac, %0" :: "r" (p) : "memory");
    } else {
      __asm__ volatile ("dc civac, %0" :: "r" (p) : "memory");
    }
  }
  __asm__ volatile ("dsb sy" ::: "memory");
}

static void
io_trace (void *c, enum dwc3_trace e, uint32_t a, uint32_t b)
{
  (void)c;
  trace_ev = (uint32_t)e;
  trace_a = a;
  trace_b = b;
}

static struct dwc3 *
dev (void)
{
  return (struct dwc3 *)(void *)ctx;
}

/* ---- APPS SMMU (qsmmu-v500): private Stage-1 AArch64 domain for SID 0x40 ---
 *
 * On SM8850P (baldur), XNU static BSS sits at ~0x8c3xxxxxx (35 GiB) while the
 * DWC3 controller DMA window is 32-bit (0x90000000..0xefffffff).  Install a
 * private 3-page 4 KiB Stage-1 AArch64 page table mapping IOVA 0x90000000 ->
 * dma_phys (8 pages = 32 KiB) on a free inactive APPS SMMU context bank,
 * leaving bank 0 (GPI) and banks-1 (UFS) untouched.  Matches SM8850
 * QcomUsbDmaDomain.c register programming (CBA2R=1, CBAR=0x1f300, TCR=0x803520,
 * MAIR0=0xff, SCTLR=0x27).
 */

#define BALDUR_SMMU_SMR(i)          (0x800u + 4u * (i))
#define BALDUR_SMMU_S2CR(i)         (0xc00u + 4u * (i))
#define BALDUR_SMMU_LEAF_FLAGS      0x0060000000000f43ULL
#define BALDUR_SMMU_SCTLR_S1        0x27u
#define BALDUR_SMMU_CBAR_S1         0x1f300u
#define BALDUR_SMMU_TCR_S1          0x803520u
#define BALDUR_SMMU_TCR2_CRIT       0x38017u
#define BALDUR_SMMU_FSR_FAULT       0xc00001feu

static uint32_t
smmu_addr_bits (uint32_t code)
{
  static const uint8_t bits[] = { 32, 36, 40, 42, 44, 48 };
  return code < 6u ? (uint32_t)bits[code] : 0u;
}

static const char *
smmu_claim_s1 (uint64_t dma, uint64_t bytes, uint64_t pt)
{
  uint32_t cr0 = rd (smmu, 0), id0 = rd (smmu, 0x20), id1 = rd (smmu, 0x24), id2 = rd (smmu, 0x28);
  uint32_t streams = id0 & 255u, banks = id1 & 255u, stage2 = (id1 >> 16) & 255u;
  uint32_t exids = (cr0 >> 3) & 1u;
  uint32_t shift = (id1 & 0x80000000u) ? 16u : 12u;
  uint32_t pages = 2u << ((id1 >> 28) & 7u);
  uint32_t gr1 = 1u << shift;
  uint32_t i, j, slot = 0xffffffffu, free_slot = 0xffffffffu, matches = 0u, match_mask = 0u;
  uint32_t bank = 0xffffffffu, asid = 0u, ps, pa_bits, cb, tcr2_old;
  uint8_t used[128];
  uint16_t used_asid[256];

  if ((cr0 & 1u) != 0u || (id0 & 0x48000000u) != 0x48000000u || (id2 & 0x1000u) == 0u ||
      (exids && !(id0 & (1u << 8))) || streams == 0u || streams > 128u ||
      banks == 0u || banks > 128u || stage2 >= banks ||
      ((uint64_t)(pages + banks) << shift) > BALDUR_USB_SMMU_BYTES) {
    return "smmu-id";
  }
  ps = (id2 & 15u) < ((id2 >> 4) & 15u) ? (id2 & 15u) : ((id2 >> 4) & 15u);
  pa_bits = smmu_addr_bits (ps);
  if (pa_bits == 0u || dma >= (1ULL << pa_bits) || bytes > (1ULL << pa_bits) - dma ||
      pt >= (1ULL << pa_bits) || sizeof (usb_pt) > (1ULL << pa_bits) - pt) {
    return "smmu-width";
  }
  smmu_pages = pages;

  memset (used, 0, sizeof (used));
  memset (used_asid, 0, sizeof (used_asid));

  for (i = 0u; i < streams; i++) {
    uint32_t v = rd (smmu, BALDUR_SMMU_SMR (i));
    uint32_t c = rd (smmu, BALDUR_SMMU_S2CR (i));
    uint32_t valid = exids ? ((c >> 10) & 1u) : ((v >> 31) & 1u);
    uint32_t mask, sid;
    if (!valid) {
      if (free_slot == 0xffffffffu) {
        free_slot = i;
      }
      continue;
    }
    if ((c & 0xffu) < banks) {
      used[c & 0xffu] = 1u;
    }
    mask = (v >> 16) & (exids ? 0xffffu : 0x7fffu);
    sid = v & (exids ? 0xffffu : 0x7fffu);
    if ((BALDUR_USB_SID & ~mask) != (sid & ~mask)) {
      continue;
    }
    matches++;
    slot = i;
    match_mask = mask;
  }
  if (matches > 1u) {
    return "smmu-multi";
  }
  if (matches == 1u && match_mask != 0u) {
    return "smmu-shared";
  }
  if (matches == 0u) {
    if (free_slot == 0xffffffffu) {
      return "smmu-noslot";
    }
    slot = free_slot;
  }

  for (i = 0u; i < banks; i++) {
    uint32_t cbar;
    if (!used[i]) {
      continue;
    }
    cbar = rd (smmu, gr1 + 4u * i);
    if (((cbar >> 16) & 3u) == 3u && ((cbar >> 8) & 0xffu) < banks) {
      used[(cbar >> 8) & 0xffu] = 1u;
    }
    if (((cbar >> 16) & 3u) == 0u) {
      continue;
    }
    cb = (pages + i) << shift;
    used_asid[2u * i] = (uint16_t)(rd64 (smmu, cb + 0x20u) >> 48);
    used_asid[2u * i + 1u] = (uint16_t)(rd64 (smmu, cb + 0x28u) >> 48);
  }

  /* Scan downward from banks-2 (leaving top bank for UFS and bank 0 for GPI). */
  if (banks > stage2 + 1u) {
    for (i = banks - 1u; i-- > stage2;) {
      uint32_t fsr;
      if (i == 0u || used[i]) {
        continue;
      }
      cb = (pages + i) << shift;
      if ((rd (smmu, cb) & 1u) != 0u) {
        continue;
      }
      fsr = rd (smmu, cb + 0x58u);
      if ((fsr & BALDUR_SMMU_FSR_FAULT) == 0u) {
        bank = i;
        break;
      }
    }
  }
  if (bank == 0xffffffffu) {
    return "smmu-nobank";
  }

  for (i = 0xff00u; i > 0xfd00u; i--) {
    for (j = 0u; j < 2u * banks; j++) {
      if (used_asid[j] == i) {
        break;
      }
    }
    if (j == 2u * banks) {
      asid = i;
      break;
    }
  }
  if (asid == 0u) {
    return "smmu-noasid";
  }

  /* Build 3-page 4 KiB Stage-1 LPAE table mapping BALDUR_USB_IOVA -> dma. */
  memset (usb_pt, 0, sizeof (usb_pt));
  usb_pt[(BALDUR_USB_IOVA >> 30) & 511u] = (pt + 4096ULL) | 3ULL;
  usb_pt[512u + ((BALDUR_USB_IOVA >> 21) & 511u)] = (pt + 8192ULL) | 3ULL;
  for (i = 0u; i < bytes / 4096u; i++) {
    usb_pt[1024u + i] = (dma + 4096ULL * i) | BALDUR_SMMU_LEAF_FLAGS;
  }
  clean_range (usb_pt, sizeof (usb_pt));

  cb = (pages + bank) << shift;
  wr (smmu, gr1 + 0x800u + 4u * bank, 1u);
  wr (smmu, gr1 + 4u * bank, BALDUR_SMMU_CBAR_S1);
  tcr2_old = rd (smmu, cb + 0x10u);
  wr (smmu, cb + 0x10u, (tcr2_old & ~BALDUR_SMMU_TCR2_CRIT) | 0x38010u | (id2 & 15u));
  wr (smmu, cb + 0x30u, BALDUR_SMMU_TCR_S1);
  wr64 (smmu, cb + 0x20u, pt | ((uint64_t)asid << 48));
  wr64 (smmu, cb + 0x28u, (uint64_t)asid << 48);
  wr (smmu, cb + 0x38u, 0xffu);
  wr (smmu, cb + 0x3cu, 0u);
  wr (smmu, cb + 0x34u, 0u);
  wr (smmu, cb + 0x610u, asid);
  wr (smmu, cb + 0x7f0u, 0xffffffffu);
  for (i = 0u; i < 1000u; i++) {
    if ((rd (smmu, cb + 0x7f4u) & 1u) == 0u) {
      break;
    }
    spin_us (1u);
  }
  wr (smmu, cb, BALDUR_SMMU_SCTLR_S1);

  if (exids) {
    wr (smmu, BALDUR_SMMU_SMR (slot), BALDUR_USB_SID);
    wr (smmu, BALDUR_SMMU_S2CR (slot), bank | (1u << 10));
  } else {
    wr (smmu, BALDUR_SMMU_S2CR (slot), bank);
    wr (smmu, BALDUR_SMMU_SMR (slot), 0x80000000u | BALDUR_USB_SID);
  }
  __asm__ volatile ("dsb sy" ::: "memory");

  smmu_slot = slot;
  smmu_bank = bank;
  smmu_claim_state = matches == 1u ? 2u : 1u;
  return NULL;
}

/* ---- hardware bring-up --------------------------------------------------- */

static const char *
hw_init (void)
{
  uint64_t ctr;
  uint32_t power, id, ctl, width;

  __asm__ volatile ("mrs %0, ctr_el0" : "=r" (ctr));
  if ((4u << ((ctr >> 16) & 15)) != 64) {
    return "cache-line";
  }
  gcc = ml_io_map (BALDUR_USB_GCC_PHYS, BALDUR_USB_GCC_BYTES);
  if (gcc == 0) {
    return "gcc-map";
  }
  diag_gcc_bcr = rd (gcc, 0);
  power = rd (gcc, BALDUR_USB_GDSCR);
  diag_gcc_gdscr = power;
  if ((power & 0x80000000u) == 0 || (power & 1u) != 0 ||
      (rd (gcc, BALDUR_USB_CLK_CORE) & 0x80000000u) != 0) {
    return "inherited-power";
  }
  regs = ml_io_map (BALDUR_USB_DWC_PHYS, BALDUR_USB_DWC_BYTES);
  smmu = ml_io_map (BALDUR_USB_SMMU_PHYS, BALDUR_USB_SMMU_BYTES);
  if (regs == 0 || smmu == 0) {
    return "dwc3-map";
  }
  diag_smmu_cr0 = rd (smmu, 0);
  diag_smmu_id0 = rd (smmu, 0x20);
  diag_smmu_id1 = rd (smmu, 0x24);
  qs = ml_io_map (BALDUR_USB_QSCRATCH_PHYS & ~0xfffULL, 0x1000) +
       (BALDUR_USB_QSCRATCH_PHYS & 0xfff);

  /* DWC3 core registers sit at +0xC000 (the same Qualcomm wrapper as the
   * previous generation; core register offsets are unchanged). */
  id = rd (regs, 0xc120);
  diag_dwc3_id = id;
  ctl = rd (regs, 0xc110);
  width = rd (regs, 0xc140) >> 24;
  if (((id >> 16) != 0x5533 && (id >> 16) != 0x3331) || ((ctl >> 12) & 3) != 2 ||
      width < 32 || width > 64) {
    return "device-role";
  }
  dma_phys = ml_static_vtop ((vm_offset_t)dma_buf);
  pt_phys = ml_static_vtop ((vm_offset_t)usb_pt);
  if ((dma_phys & 4095u) ||
      ml_static_vtop ((vm_offset_t)dma_buf + DWC3_DMA_BYTES - 1) != dma_phys + DWC3_DMA_BYTES - 1 ||
      (pt_phys & 4095u) ||
      ml_static_vtop ((vm_offset_t)usb_pt + sizeof (usb_pt) - 1) != pt_phys + sizeof (usb_pt) - 1 ||
      (width < 64 && BALDUR_USB_IOVA + DWC3_DMA_BYTES > (1ULL << width))) {
    return "dma-contiguity";
  }
  /* Halt any inherited ABL device activity before installing the Stage-1 SMMU domain. */
  {
    uint32_t dctl = rd (regs, 0xc704) & ~(0xfu << 5);
    if (dctl & (1u << 31)) {
      wr (regs, 0xc704, dctl & ~(1u << 31));
    }
    for (unsigned t = 0; t < 500u; t++) {
      if (rd (regs, 0xc70c) & (1u << 22)) {
        break;
      }
      spin_us (100u);
    }
  }
  {
    const char *m = smmu_claim_s1 (dma_phys, DWC3_DMA_BYTES, pt_phys);
    if (m != NULL) {
      return m;
    }
  }
  if (dwc3_context_bytes () > sizeof (ctx)) {
    return "context";
  }
  static const struct dwc3_platform io = {
    NULL, io_rd, io_wr, io_delay, io_sync, io_barrier, io_trace
  };
  static const struct dwc3_identity ident = {
    BALDUR_USB_VID, BALDUR_USB_PID, "Baldur Lab", "TB323FU XNU Debug", "BALDUR-MACOS"
  };

  /* Ensure all 5 SM8850P (kaanapali) GCC USB30_PRIM branch clocks are enabled. */
  {
    static const uint32_t cbcrs[5] = {
      BALDUR_USB_CLK_CORE, BALDUR_USB_CLK_SLEEP, BALDUR_USB_CLK_MOCK_UTMI,
      BALDUR_USB_CLK_CFG_AXI, BALDUR_USB_CLK_AGGRE_AXI
    };
    for (unsigned c = 0; c < 5u; c++) {
      uint32_t v = rd (gcc, cbcrs[c]);
      if ((v & 1u) == 0u) {
        wr (gcc, cbcrs[c], v | 1u);
      }
      for (unsigned t = 0; t < 200u; t++) {
        if ((rd (gcc, cbcrs[c]) & 0x80000000u) == 0u) {
          break;
        }
        spin_us (10u);
      }
    }
  }

  /* Map SM8850P TCSR USB2 refclk (0x01fd505c), M31 eUSB2 PHY (0x088e3000),
   * and GCC_QUSB2PHY_PRIM_BCR (0x00112000). */
  tcsr = ml_io_map (BALDUR_USB_TCSR_PAGE_PHYS, 0x1000u);
  m31 = ml_io_map (BALDUR_USB_M31_PHY_PHYS, 0x1000u);
  phy_bcr = ml_io_map (BALDUR_USB_PHY_BCR_PHYS, 0x1000u);
  if (tcsr != 0) {
    uint32_t ref = rd (tcsr, BALDUR_USB_TCSR_USB2_OFF);
    if ((ref & 1u) == 0u) {
      wr (tcsr, BALDUR_USB_TCSR_USB2_OFF, ref | 1u);
      spin_us (100u);
    }
  }

  /* Bring up M31 eUSB2 PHY if cold boot left it in POR or disabled
   * (mainline Linux phy-qcom-m31-eusb2.c m31_eusb_v1_data). */
  if (m31 != 0) {
    uint32_t por = rd (m31, 0x50u);
    uint32_t cmn0 = rd (m31, 0x54u);
    uint32_t utmi0 = rd (m31, 0x3cu);
    if ((por & 2u) != 0u || (cmn0 & 1u) == 0u || (utmi0 & 1u) == 0u) {
      if (phy_bcr != 0) {
        wr (phy_bcr, 0u, 1u);
        spin_us (10u);
        wr (phy_bcr, 0u, 0u);
        spin_us (10u);
      }
      wr (m31, 0x94u, rd (m31, 0x94u) | (1u << 1));
      wr (m31, 0x50u, rd (m31, 0x50u) | (1u << 1));
      wr (m31, 0x54u, rd (m31, 0x54u) | (1u << 0));
      wr (m31, 0x154u, rd (m31, 0x154u) & ~(1u << 0));
      wr (m31, 0xb8u, rd (m31, 0xb8u) | (1u << 0));
      wr (m31, 0x54u, (rd (m31, 0x54u) & ~0x70u) | (6u << 4));
      wr (m31, 0x16cu, rd (m31, 0x16cu) & ~0x0cu);
      wr (m31, 0x17cu, (rd (m31, 0x17cu) & ~0x0fu) | 7u);
      wr (m31, 0x168u, rd (m31, 0x168u) & ~0x07u);
      wr (m31, 0x15cu, rd (m31, 0x15cu) & ~0x03u);
      wr (m31, 0x64u, rd (m31, 0x64u) | (1u << 3));
      wr (m31, 0x64u, rd (m31, 0x64u) | (1u << 2));
      wr (m31, 0x3cu, rd (m31, 0x3cu) | (1u << 0));
      wr (m31, 0x54u, rd (m31, 0x54u) | (1u << 1));
      wr (m31, 0x54u, rd (m31, 0x54u) & ~(1u << 2));
      wr (m31, 0x50u, rd (m31, 0x50u) & ~(1u << 1));
      wr (m31, 0x64u, rd (m31, 0x64u) & ~(1u << 3));
      wr (m31, 0x94u, rd (m31, 0x94u) & ~(1u << 1));
      spin_us (100u);
    }
  }

  /* Prepare DWC3 for CSFTRST: disable clock gating, wake BOTH USB2 and USB3
   * PHY interfaces (GUSB3PIPECTL.SUSPHY MUST be 0 during CSFTRST!), select
   * UTMI clock as PIPE clock in QSCRATCH_GENERAL_CFG (0x08), and assert
   * QSCRATCH software VBUS/session-valid. */
  wr (regs, 0xc110, rd (regs, 0xc110) | (1u << 0));
  wr (regs, 0xc200, rd (regs, 0xc200) & ~((1u << 6) | (1u << 8)));
  wr (regs, 0xc2c0, rd (regs, 0xc2c0) & ~(1u << 17));
  wr (qs, 0x08, rd (qs, 0x08) | (1u << 8));
  spin_us (150u);
  wr (qs, 0x08, rd (qs, 0x08) | (1u << 0) | (1u << 3));
  spin_us (150u);
  wr (qs, 0x08, rd (qs, 0x08) & ~(1u << 8));
  spin_us (150u);
  wr (qs, 0x10, rd (qs, 0x10) | (1u << 20) | (1u << 28));
  wr (qs, 0x30, rd (qs, 0x30) | (1u << 24));
  __asm__ volatile ("dsb sy" ::: "memory");

  {
    int rc = dwc3_init (ctx, sizeof (ctx), &io, &ident, dma_buf, BALDUR_USB_IOVA, DWC3_DMA_BYTES);
    if ((rc == -3 || rc == -5) && m31 != 0) {
      /* Attempt 2: unconditional M31 eUSB2 PHY reset + re-init (in case ABL
       * left the PHY registers non-zero but PLL unlocked) and retry CSFTRST. */
      if (phy_bcr != 0) {
        wr (phy_bcr, 0u, 1u);
        spin_us (10u);
        wr (phy_bcr, 0u, 0u);
        spin_us (10u);
      }
      wr (m31, 0x94u, 2u);
      wr (m31, 0x50u, 2u);
      spin_us (10u);
      wr (m31, 0x154u, 1u);
      wr (m31, 0xb8u, 1u);
      wr (m31, 0x54u, 0x69u);
      wr (m31, 0x16cu, 0u);
      wr (m31, 0x17cu, 7u);
      wr (m31, 0x168u, 0u);
      wr (m31, 0x15cu, 0u);
      wr (m31, 0x64u, 0x0fu);
      wr (m31, 0x3cu, 1u);
      wr (m31, 0x54u, 0x6bu);
      wr (m31, 0x50u, 0u);
      wr (m31, 0x64u, 7u);
      wr (m31, 0x94u, 0u);
      spin_us (100u);
      wr (qs, 0x08, rd (qs, 0x08) | (1u << 8));
      spin_us (150u);
      wr (qs, 0x08, rd (qs, 0x08) | (1u << 0) | (1u << 3));
      spin_us (150u);
      wr (qs, 0x08, rd (qs, 0x08) & ~(1u << 8));
      spin_us (150u);
      wr (regs, 0xc200, rd (regs, 0xc200) & ~((1u << 6) | (1u << 8)));
      wr (regs, 0xc2c0, rd (regs, 0xc2c0) & ~(1u << 17));
      __asm__ volatile ("dsb sy" ::: "memory");
      rc = dwc3_init (ctx, sizeof (ctx), &io, &ident, dma_buf, BALDUR_USB_IOVA, DWC3_DMA_BYTES);
    }
    if (rc != 0) {
      if (m31 != 0 && tcsr != 0) {
        trace_ev = 99u;
        trace_a = ((rd (tcsr, BALDUR_USB_TCSR_USB2_OFF) & 0xffu) << 24) |
                  ((rd (m31, 0x50u) & 0xffu) << 16) |
                  ((rd (m31, 0x54u) & 0xffu) << 8) |
                  (rd (m31, 0x3cu) & 0xffu);
        trace_b = rd (regs, 0xc704);
      }
      if (rc == -1) return "dwc3-init-arg";
      if (rc == -2) return "dwc3-init-id";
      if (rc == -3) return "dwc3-init-hlt";
      if (rc == -4) return "dwc3-init-ep";
      if (rc == -5) return "dwc3-init-rst";
      return "dwc3-init";
    }
  }
  /* Ensure software VBUS/session-valid remains asserted after reset. */
  wr (qs, 0x10, rd (qs, 0x10) | (1u << 20) | (1u << 28));
  wr (qs, 0x30, rd (qs, 0x30) | (1u << 24));
  if (dwc3_start (dev ())) {
    return "dwc3-start";
  }
  return NULL;
}

/* ---- polling engine ------------------------------------------------------ */

/* Caller holds dev_lock. */
static void
pump (unsigned budget)
{
  uint8_t buf[512];

  if (!active || dwc3_poll (dev (), budget) < 0) {
    return;
  }
  if (dwc3_ready (dev ())) {
    size_t room = DWC3_TX_BYTES - dwc3_queued (dev ());
    size_t n = room < sizeof (buf) ? room : sizeof (buf);
    n = ring_take (buf, n);
    if (n != 0) {
      (void)dwc3_queue (dev (), buf, n);
    }
  }
}

/* Drain for at most us microseconds; returns after the queue is empty. */
static void
drain (uint64_t us)
{
  uint64_t end = ticks () + us * freq / 1000000u;

  while (active && dwc3_ready (dev ()) && ticks () < end) {
    struct dwc3_snapshot s;
    pump (16);
    dwc3_snapshot (dev (), &s);
    if (!s.queued && !(s.active_endpoints & (1u << 5)) && ring_end == tx_cursor) {
      return;
    }
    spin_us (200);
  }
}

void
baldur_usb_cdc_poll (void)
{
  if (!__atomic_load_n (&capture, __ATOMIC_ACQUIRE) ||
      !__atomic_load_n (&active, __ATOMIC_ACQUIRE) ||
      !trylock (&dev_lock)) {
    return;
  }
  pump (64);
  unlock (&dev_lock);
}

void
baldur_usb_cdc_flush (void)
{
  if (!__atomic_load_n (&capture, __ATOMIC_ACQUIRE) ||
      !__atomic_load_n (&active, __ATOMIC_ACQUIRE)) {
    return;
  }
  if (!trylock (&dev_lock)) {
    return;
  }
  drain (200000u);
  unlock (&dev_lock);
}

/* Driven by the console hook: one small pump per newline on the boot CPU,
 * plus the poll thread when it is running. */
void
baldur_usb_cdc_putc (int c)
{
  if (!__atomic_load_n (&capture, __ATOMIC_ACQUIRE)) {
    return;
  }
  ring_put ((uint8_t)c);
  if (c != '\n' || panic_once || !__atomic_load_n (&active, __ATOMIC_ACQUIRE)) {
    return;
  }
  if (cpu_number () == ml_get_boot_cpu_number () && trylock (&dev_lock)) {
    pump (16);
    unlock (&dev_lock);
  }
}

void
baldur_usb_cdc_write (const char *s, unsigned long len)
{
  unsigned long i;

  if (s == NULL) {
    return;
  }
  for (i = 0; i < len; i++) {
    baldur_usb_cdc_putc ((int)(unsigned char)s[i]);
  }
}

/* ---- init ---------------------------------------------------------------- */

void
baldur_usb_cdc_init (void)
{
  uint32_t on = 1u;
  const char *err;

  if (__atomic_load_n (&capture, __ATOMIC_ACQUIRE) != 0u) {
    return;
  }
  if (PE_parse_boot_argn ("baldur-usb-cdc", &on, sizeof (on)) && on == 0u) {
    return;
  }
  __asm__ volatile ("mrs %0, cntfrq_el0" : "=r" (freq));
  if (freq == 0) {
    return;
  }
  capture = 1u;
  ring_puts ("BALDUR_USB: early CDC console from arm_init\r\n");

  err = hw_init ();
  hw_err = err;
  diag_log ();
  if (err != NULL) {
    ring_puts ("BALDUR_USB: unavailable: ");
    ring_puts (err);
    ring_puts ("\r\n");
    return;
  }
  active = 1u;
  ring_puts ("BALDUR_USB: SM8850P DWC3 CDC-ACM 1209:323f active (polled)\r\n");
}

/* ---- interactive USB CDC command console (edl/reboot/fastboot/diag/host) - */

static char cmd_buf[64];
static unsigned cmd_len;
static uint32_t cmd_rx_gen;

static void __attribute__((noreturn))
psci_reset2 (uint64_t reset_type, uint64_t cookie)
{
  (void)ml_set_interrupts_enabled (FALSE);
  {
    register uint64_t x0 __asm__ ("x0") = 0xc4000012ULL;  /* PSCI_SYSTEM_RESET2 (SMC64) */
    register uint64_t x1 __asm__ ("x1") = reset_type;
    register uint64_t x2 __asm__ ("x2") = cookie;
    register uint64_t x3 __asm__ ("x3") = 0ULL;
    __asm__ volatile ("dsb sy\n\tsmc #0"
                      : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3)
                      :: "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
                         "x12", "x13", "x14", "x15", "x16", "x17", "memory");
  }
  {
    register uint64_t x0 __asm__ ("x0") = 0x84000012ULL;  /* PSCI_SYSTEM_RESET2 (SMC32) */
    register uint64_t x1 __asm__ ("x1") = reset_type;
    register uint64_t x2 __asm__ ("x2") = cookie;
    register uint64_t x3 __asm__ ("x3") = 0ULL;
    __asm__ volatile ("dsb sy\n\tsmc #0"
                      : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3)
                      :: "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
                         "x12", "x13", "x14", "x15", "x16", "x17", "memory");
  }
  {
    register uint64_t x0 __asm__ ("x0") = 0x84000009ULL;  /* PSCI_SYSTEM_RESET fallback */
    register uint64_t x1 __asm__ ("x1") = 0ULL;
    register uint64_t x2 __asm__ ("x2") = 0ULL;
    register uint64_t x3 __asm__ ("x3") = 0ULL;
    __asm__ volatile ("dsb sy\n\tsmc #0"
                      : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3)
                      :: "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
                         "x12", "x13", "x14", "x15", "x16", "x17", "memory");
  }
  for (;;) {
    __asm__ volatile ("wfe" ::: "memory");
  }
}

static void __attribute__((noreturn))
psci_reset_cold (void)
{
  (void)ml_set_interrupts_enabled (FALSE);
  {
    register uint64_t x0 __asm__ ("x0") = 0x84000009ULL;  /* PSCI_SYSTEM_RESET */
    register uint64_t x1 __asm__ ("x1") = 0ULL;
    register uint64_t x2 __asm__ ("x2") = 0ULL;
    register uint64_t x3 __asm__ ("x3") = 0ULL;
    __asm__ volatile ("dsb sy\n\tsmc #0"
                      : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3)
                      :: "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
                         "x12", "x13", "x14", "x15", "x16", "x17", "memory");
  }
  for (;;) {
    __asm__ volatile ("wfe" ::: "memory");
  }
}

static int
cmd_eq (const char *a, const char *b)
{
  while (*a && *b) {
    char ca = (*a >= 'A' && *a <= 'Z') ? (char)(*a + 32) : *a;
    char cb = (*b >= 'A' && *b <= 'Z') ? (char)(*b + 32) : *b;
    if (ca != cb) {
      return 0;
    }
    a++;
    b++;
  }
  return *a == 0 && *b == 0;
}

/* Caller holds dev_lock. */
static void
handle_cmd_line (const char *line)
{
  while (*line == ' ' || *line == '\t') {
    line++;
  }
  if (*line == 0) {
    return;
  }
  if (cmd_eq (line, "ping")) {
    ring_puts ("BALDUR_USB: pong\r\n");
    return;
  }
  if (cmd_eq (line, "help")) {
    ring_puts ("BALDUR_USB: commands: ping diag dmesg edl fastboot reboot host\r\n");
    return;
  }
  if (cmd_eq (line, "dmesg")) {
    if (msgbufp == NULL || msgbufp->msg_size <= 0 || msgbufp->msg_bufc == NULL) {
      ring_puts ("BALDUR_USB: msgbuf unavailable\r\n");
      return;
    }
    uint32_t sz = (uint32_t)msgbufp->msg_size;
    uint32_t w = (uint32_t)msgbufp->msg_bufx % sz;
    uint32_t want = sz < 32768u ? sz : 32768u;
    uint32_t pos = (w + sz - want) % sz;
    uint8_t prev = 0;
    ring_puts ("BALDUR_USB: --- dmesg begin ---\r\n");
    for (uint32_t k = 0; k < want; k++) {
      uint8_t ch = (uint8_t)msgbufp->msg_bufc[(pos + k) % sz];
      if (ch == 0) {
        continue;
      }
      if (ch == '\n' && prev != '\r') {
        ring_put ('\r');
      }
      ring_put (ch);
      prev = ch;
    }
    ring_puts ("\r\nBALDUR_USB: --- dmesg end ---\r\n");
    msgbuf_cursor = w;
    msgbuf_size_cached = sz;
    msgbuf_init_done = 1u;
    return;
  }
  if (cmd_eq (line, "diag")) {
    struct dwc3_snapshot s;
    dwc3_snapshot (dev (), &s);
    diag_log ();
    ring_puts ("BALDUR_USB: snap dctl=");
    ring_hex (s.dctl);
    ring_puts (" dsts=");
    ring_hex (s.dsts);
    ring_puts (" gctl=");
    ring_hex (s.gctl);
    ring_puts (" cfg=");
    ring_hex (s.configured);
    ring_puts (" dtr=");
    ring_hex (s.dtr);
    ring_puts (" ev=");
    ring_hex (s.events);
    ring_puts ("\r\n");
    return;
  }
  if (cmd_eq (line, "host")) {
    ring_puts ("BALDUR_USB: handing off DWC3 to BaldurUsbHost\r\n");
    drain (250000u);
    __atomic_store_n (&host_requested, 1u, __ATOMIC_RELEASE);
    return;
  }
  if (cmd_eq (line, "edl")) {
    ring_puts ("BALDUR_USB: entering 9008 EDL (PSCI_SYSTEM_RESET2 0x80000000 0x1)\r\n");
    drain (500000u);
    /* Drop DWC3 RUN_STOP cleanly so Windows releases COM3 before 9008 reset. */
    if (regs != 0) {
      wr (regs, 0xc704, rd (regs, 0xc704) & ~(1u << 31));
    }
    spin_us (30000u);
    /* SM8850P (kaanapali) psci reboot-mode: mode-edl = <0x80000000 0x1>. */
    psci_reset2 (0x80000000ULL, 0x1ULL);
  }
  if (cmd_eq (line, "fastboot") || cmd_eq (line, "bootloader")) {
    ring_puts ("BALDUR_USB: entering bootloader (PSCI_SYSTEM_RESET2 0x80010001 0x2)\r\n");
    drain (500000u);
    if (regs != 0) {
      wr (regs, 0xc704, rd (regs, 0xc704) & ~(1u << 31));
    }
    spin_us (30000u);
    /* SM8850P (kaanapali) psci reboot-mode: mode-bootloader = <0x80010001 0x2>. */
    psci_reset2 (0x80010001ULL, 0x2ULL);
  }
  if (cmd_eq (line, "reboot")) {
    ring_puts ("BALDUR_USB: cold reboot (PSCI_SYSTEM_RESET)\r\n");
    drain (500000u);
    if (regs != 0) {
      wr (regs, 0xc704, rd (regs, 0xc704) & ~(1u << 31));
    }
    spin_us (30000u);
    psci_reset_cold ();
  }
  ring_puts ("BALDUR_USB: unknown command (try: help ping diag dmesg edl fastboot reboot host)\r\n");
}

/* Live-tail XNU's kernel msgbufp into the USB CDC ring so post-boot printf()/IOLog()
 * stream to COM3 even after XNU sets disableConsoleOutput=TRUE in GUI mode. */
static void
service_msgbuf_tail (void)
{
  if (msgbufp == NULL || msgbufp->msg_size <= 0 || msgbufp->msg_bufc == NULL) {
    return;
  }
  uint32_t sz = (uint32_t)msgbufp->msg_size;
  uint32_t w = (uint32_t)msgbufp->msg_bufx % sz;
  if (!msgbuf_init_done || msgbuf_size_cached != sz) {
    /* Sync to current head; early boot lines were already captured via cnputc(). */
    msgbuf_size_cached = sz;
    msgbuf_cursor = w;
    msgbuf_init_done = 1u;
    return;
  }
  uint32_t avail = (w >= msgbuf_cursor) ? (w - msgbuf_cursor) : (sz - msgbuf_cursor + w);
  if (avail == 0u) {
    return;
  }
  uint32_t take = avail < 512u ? avail : 512u;
  for (uint32_t i = 0u; i < take; i++) {
    uint8_t ch = (uint8_t)msgbufp->msg_bufc[msgbuf_cursor];
    msgbuf_cursor++;
    if (msgbuf_cursor >= sz) {
      msgbuf_cursor = 0u;
    }
    if (ch == 0) {
      continue;
    }
    if (ch == '\n' && msgbuf_prev_ch != '\r') {
      ring_put ('\r');
    }
    ring_put (ch);
    msgbuf_prev_ch = ch;
  }
}

/* Caller holds dev_lock; runs only from poll_worker thread context. */
static void
service_rx_commands (void)
{
  uint8_t rx[64];
  uint32_t gen;
  size_t n, i;

  if (!active || !dwc3_ready (dev ())) {
    return;
  }
  gen = dwc3_rx_generation (dev ());
  if (gen != cmd_rx_gen) {
    cmd_rx_gen = gen;
    cmd_len = 0u;
  }
  n = dwc3_read (dev (), rx, sizeof (rx));
  for (i = 0u; i < n; i++) {
    uint8_t c = rx[i];
    if (c == '\r' || c == '\n') {
      if (cmd_len > 0u) {
        cmd_buf[cmd_len] = 0;
        cmd_len = 0u;
        handle_cmd_line (cmd_buf);
      }
    } else if (c >= 0x20u && c < 0x7fu) {
      if (cmd_len + 1u < sizeof (cmd_buf)) {
        cmd_buf[cmd_len++] = (char)c;
      } else {
        cmd_len = 0u;
      }
    }
  }
}

static void __attribute__((noreturn))
poll_worker (void *arg, wait_result_t wr_)
{
  (void)arg;
  (void)wr_;
  thread_bind (master_processor);
  thread_block (THREAD_CONTINUE_NULL);   /* migrate to the boot CPU */
  thread_running = 1u;
  for (;;) {
    if (__atomic_load_n (&active, __ATOMIC_ACQUIRE) &&
        __atomic_load_n (&capture, __ATOMIC_ACQUIRE)) {
      if (trylock (&dev_lock)) {
        if (__atomic_load_n (&active, __ATOMIC_ACQUIRE)) {
          service_msgbuf_tail ();
          pump (64);
          service_rx_commands ();
        }
        unlock (&dev_lock);
      }
      const uint32_t wait_ms = baldur_usb_cdc_pc_connected () ? 1u : 25u;
      assert_wait_timeout ((event_t)(uintptr_t)&thread_running, THREAD_UNINT, wait_ms, NSEC_PER_MSEC);
    } else {
      assert_wait_timeout ((event_t)(uintptr_t)&thread_running, THREAD_UNINT, 100, NSEC_PER_MSEC);
    }
    thread_block (THREAD_CONTINUE_NULL);
  }
}

void
baldur_usb_cdc_thread_start (void)
{
  thread_t t = THREAD_NULL;

  if (!capture) {
    return;
  }
  if (kernel_thread_start (poll_worker, NULL, &t) == KERN_SUCCESS) {
    thread_deallocate (t);
  } else {
    ring_puts ("BALDUR_USB: poll thread not started\r\n");
  }
}

/* ---- panic drain --------------------------------------------------------- */

/* Called from panic_spin_forever()/kdp_machine_reboot_type(); other CPUs halted. */
void
baldur_usb_cdc_panic (void)
{
  static const char begin[] = "\r\nBALDUR PANIC BEGIN\r\n";
  static const char end[] = "\r\nBALDUR PANIC END\r\n";

  if (__atomic_exchange_n (&panic_once, 1u, __ATOMIC_ACQ_REL) != 0u) {
    return;
  }
  (void)ml_set_interrupts_enabled (FALSE);
  if (!capture) {
    return;
  }
  for (unsigned i = 0; i < 1000 && !trylock (&dev_lock); i++) {
    spin_us (100);                /* a halted CPU may hold it; take over after 100 ms */
  }
  if (!active) {
    return;
  }
  drain (3000000u);
  (void)dwc3_queue (dev (), begin, sizeof (begin) - 1);
  drain (1000000u);
  (void)dwc3_queue (dev (), end, sizeof (end) - 1);
  drain (1000000u);

  /* Give the host time to read the framed panic before the watchdog bites. */
  for (unsigned i = 0; i < 5000u; i++) {
    if (trylock (&dev_lock)) {
      pump (16);
      unlock (&dev_lock);
    }
    spin_us (1000u);
  }
}

/* ---- status for the bring-up report -------------------------------------- */

int
baldur_usb_cdc_ready (void)
{
  return __atomic_load_n (&active, __ATOMIC_ACQUIRE) != 0;
}

const char *
baldur_usb_cdc_error (void)
{
  return hw_err;
}

void
baldur_usb_cdc_diag (unsigned int *out_ev, unsigned int *out_a, unsigned int *out_b)
{
  if (out_ev) *out_ev = trace_ev;
  if (out_a) *out_a = trace_a;
  if (out_b) *out_b = trace_b;
}

int
baldur_usb_cdc_pc_connected (void)
{
  uint32_t dctl, dsts, lnkst, soffn, dsts2, lnkst2, soffn2;

  if (!__atomic_load_n (&active, __ATOMIC_ACQUIRE) || regs == 0) {
    soffn_init = 0u;
    return 0;
  }
  /* Always check live DSTS.USBLNKST==U0 and advancing SOFFN rather than trusting
   * latched dwc3_ready(): QSCRATCH software VBUS override keeps configured/dtr
   * latched even after the PC cable is unplugged. */
  dctl = rd (regs, 0xc704);
  dsts = rd (regs, 0xc70c);
  /* Require RUN_STOP=1, DEVCTRLHLT=0, and USBLNKST==0 (U0/On). */
  if (!(dctl & (1u << 31)) || (dsts & (1u << 22))) {
    soffn_init = 0u;
    return 0;
  }
  lnkst = (dsts >> 18) & 0xfu;
  if (lnkst != 0u) {
    soffn_init = 0u;
    return 0;
  }
  soffn = (dsts >> 3) & 0x3fffu;
  if (soffn_init && soffn != last_soffn) {
    last_soffn = soffn;
    return 1;
  }
  last_soffn = soffn;
  soffn_init = 1u;
  if (freq != 0) {
    spin_us (1500u);
  }
  dsts2 = rd (regs, 0xc70c);
  lnkst2 = (dsts2 >> 18) & 0xfu;
  soffn2 = (dsts2 >> 3) & 0x3fffu;
  last_soffn = soffn2;
  return (lnkst2 == 0u && soffn2 != soffn) ? 1 : 0;
}

int
baldur_usb_cdc_host_requested (void)
{
  return __atomic_load_n (&host_requested, __ATOMIC_ACQUIRE) != 0u;
}

/* ---- M4.5 USB host takeover quiesce & SMMU bypass ------------------------ */

void
baldur_usb_cdc_quiesce (void)
{
  int locked = 0;

  __atomic_store_n (&active, 0u, __ATOMIC_RELEASE);
  __atomic_store_n (&capture, 0u, __ATOMIC_RELEASE);

  if (regs == 0) {
    return;
  }

  for (unsigned i = 0; i < 5000u; i++) {
    if (trylock (&dev_lock)) {
      locked = 1;
      break;
    }
    if (freq != 0) {
      spin_us (10u);
    }
  }

  uint32_t dctl = rd (regs, 0xc704);
  if (dctl & (1u << 31)) {
    wr (regs, 0xc704, dctl & ~(1u << 31));
  }
  for (unsigned t = 0; t < 500u; t++) {
    if (rd (regs, 0xc70c) & (1u << 22)) {
      break;
    }
    if (freq != 0) {
      spin_us (100u);
    }
  }

  if (locked) {
    unlock (&dev_lock);
  }
}

int
baldur_usb_cdc_smmu_bypass (void)
{
  if (smmu == 0 || smmu_claim_state == 0 || smmu_bank == 0xffffffffu) {
    return -1;
  }

  uint32_t id1 = rd (smmu, 0x24);
  uint32_t shift = (id1 & 0x80000000u) ? 16u : 12u;
  uint32_t cb = (smmu_pages + smmu_bank) << shift;

  wr (smmu, cb, 0u);
  wr (smmu, cb + 0x600u, 0u);
  wr (smmu, cb + 0x7f0u, 0xffffffffu);
  for (unsigned i = 0; i < 1000u; i++) {
    if ((rd (smmu, cb + 0x7f4u) & 1u) == 0u) {
      break;
    }
    if (freq != 0) {
      spin_us (1u);
    }
  }
  __asm__ volatile ("dsb sy" ::: "memory");

  return (rd (smmu, cb) == 0u) ? 0 : -1;
}
