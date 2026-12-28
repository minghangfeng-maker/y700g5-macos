/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Baldur early console for Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur).
 *
 * SM8850P / TB323FU has no usable UART for the early XNU console.  The UEFI
 * bootloader leaves the GOP framebuffer scanning out at 0xFC800000:
 *
 *   base   0xFC800000       size 0x2B00000 (43 MiB)
 *   mode   1904 x 3040      stride 7616 bytes (1904 * 4)
 *   format a8r8g8b8 (32-bit XRGB, pixel = 0x00RRGGBB)
 *
 * Writes to a Device-nGnRnE mapping of this 23 MiB surface stall the CPU for
 * tens of milliseconds per line (the same pitfall as the previous port's GOP path).
 * The console therefore maps the whole aperture through
 * ml_io_map_wcomb() (VM_WIMG_WCOMB, write-combined, outer-shareable) and
 * only ever writes 64-bit pixel pairs, ending each update with `dsb sy`.
 *
 * Text is the XNU iso_font 8x16 cell at 2x scale (16x32 pixels).  The text
 * area is a shadow grid in normal cached memory; a full line redraws from
 * the grid, so scrolling never reads the write-combined framebuffer back.
 *
 * Exported (see baldur_early_console.h):
 *   baldur_early_console_init(void)
 *   baldur_early_console_putc(int c)
 *   baldur_early_console_write(const char *, unsigned long)
 *   baldur_early_console_progress(unsigned, unsigned, const char *)
 *   baldur_early_console_panic(const char *)
 *
 * The XNU core patch (patches/xnu/core) calls init() from serial_init() and
 * putc() from cnputc(), guarded by -DXNU_BALDUR_EARLY_CONSOLE=1.
 */

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <pexpert/pexpert.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>

#include "baldur_early_console.h"

/* Hardware baseline, docs/M2-CONTRACT.md section 1. */
#define BALDUR_EC_FB_PHYS       0xFC800000ULL
#define BALDUR_EC_FB_SIZE       0x02B00000ULL
#define BALDUR_EC_FB_WIDTH      1904u
#define BALDUR_EC_FB_HEIGHT     3040u
#define BALDUR_EC_FB_STRIDE     7616u

/* 2x scaled 8x16 iso_font cell. */
#define BALDUR_EC_CELL_W        16u
#define BALDUR_EC_CELL_H        32u
#define BALDUR_EC_MARGIN_X      16u
#define BALDUR_EC_HEADER_H      96u
#define BALDUR_EC_MARGIN_BOTTOM 16u

#define BALDUR_EC_MAX_COLS      128u
#define BALDUR_EC_MAX_ROWS      128u
#define BALDUR_EC_STAGE_BYTES   96u

#define BALDUR_EC_BG            0x00101418u
#define BALDUR_EC_FG            0x00F0F4F8u
#define BALDUR_EC_DIM           0x00688090u
#define BALDUR_EC_BAR_BG        0x00222E38u
#define BALDUR_EC_PANIC_BG      0x00B71C1Cu
#define BALDUR_EC_PANIC_FG      0x00FFFFFFu

#define BALDUR_EC_MODE_DISABLED 1u
#define BALDUR_EC_MODE_BUSY     2u
#define BALDUR_EC_MODE_READY    3u

extern vm_offset_t ml_io_map_wcomb (vm_offset_t pa, vm_size_t size);
extern vm_offset_t ml_io_map_unmappable (vm_offset_t pa, vm_size_t size, unsigned int wimg);
extern unsigned char iso_font[256 * 16];

static volatile uint32_t *g_fb;       /* mapped framebuffer, 32-bit pixels */
static uintptr_t g_fb_base;           /* byte address of g_fb */
static uint32_t g_fb_width;
static uint32_t g_fb_height;
static uint32_t g_fb_stride;          /* bytes */
static uint32_t g_cols;
static uint32_t g_rows;
static uint32_t g_col;
static uint32_t g_row;
static volatile uint32_t g_lock;
static volatile uint32_t g_mode = 0;  /* 0 uninit, 1 disabled, 2 busy, 3 ready */
static volatile uint32_t g_panic;
static char g_grid[BALDUR_EC_MAX_ROWS][BALDUR_EC_MAX_COLS];
static char g_stage[BALDUR_EC_STAGE_BYTES];
static uint32_t g_progress_step;
static uint32_t g_progress_total;

/* One colour per stage band: the bar is "coloured" so the eye can tell the
 * early phases apart (firmware handoff, XNU init, driver probe, ...). */
static const uint32_t g_stage_colors[] = {
  0x00F472B6u, /* pink    */
  0x00FBBF24u, /* amber   */
  0x0034D399u, /* green   */
  0x0022D3EEu, /* cyan    */
  0x00A78BFAu, /* violet  */
  0x00F87171u, /* red     */
};

/* ---- low-level framebuffer access --------------------------------------- */

static inline void
ec_pixel (uint32_t x, uint32_t y, uint32_t color)
{
  if (x >= g_fb_width || y >= g_fb_height) {
    return;
  }
  g_fb[(uintptr_t)y * (g_fb_stride / 4u) + x] = color;
}

/* Two adjacent pixels per 64-bit store: write-combined memory merges these
 * into one full-line burst.  x0 must be even (all our rectangles are). */
static inline void
ec_pixel2 (uint32_t x, uint32_t y, uint32_t color)
{
  volatile uint64_t *p;
  if (x + 1u >= g_fb_width || (x & 1u) != 0u) {
    ec_pixel (x, y, color);
    if (x + 1u < g_fb_width) {
      ec_pixel (x + 1u, y, color);
    }
    return;
  }
  p = (volatile uint64_t *)(g_fb_base + (uintptr_t)y * g_fb_stride + (uintptr_t)x * 4u);
  *p = ((uint64_t)color << 32) | color;
}

static void
ec_fill_rect (uint32_t x0, uint32_t y0, uint32_t w, uint32_t h, uint32_t color)
{
  uint32_t x, y;
  uint32_t x1 = x0 + w;
  uint32_t y1 = y0 + h;

  if (x1 > g_fb_width) {
    x1 = g_fb_width;
  }
  if (y1 > g_fb_height) {
    y1 = g_fb_height;
  }
  if (x0 & 1u) {
    for (y = y0; y < y1; y++) {
      ec_pixel (x0, y, color);
    }
    x0++;
  }
  for (y = y0; y < y1; y++) {
    for (x = x0; x + 1u < x1; x += 2u) {
      ec_pixel2 (x, y, color);
    }
    if (x < x1) {
      ec_pixel (x, y, color);
    }
  }
}

/* Draw one 8x16 glyph (scaled 2x) at pixel position (x0, y0). */
static void
ec_glyph (uint32_t x0, uint32_t y0, unsigned char ch, uint32_t fg, uint32_t bg)
{
  const unsigned char *glyph = &iso_font[(unsigned)ch * 16u];
  uint32_t gy, gx, sy, sx;

  if (x0 + BALDUR_EC_CELL_W > g_fb_width || y0 + BALDUR_EC_CELL_H > g_fb_height) {
    return;
  }
  for (gy = 0; gy < 16u; gy++) {
    unsigned bits = glyph[gy];
    for (sy = 0; sy < 2u; sy++) {
      uint32_t y = y0 + gy * 2u + sy;
      for (gx = 0; gx < 8u; gx++) {
        uint32_t color = (bits & (1u << gx)) ? fg : bg;
        for (sx = 0; sx < 2u; sx++) {
          ec_pixel (x0 + gx * 2u + sx, y, color);
        }
      }
    }
  }
}

/* Draw a 2x-scaled string at (x0, y0), clipped to the framebuffer. */
static void
ec_text (uint32_t x0, uint32_t y0, const char *s, uint32_t fg, uint32_t bg)
{
  uint32_t x = x0;

  if (s == NULL) {
    return;
  }
  while (*s != 0) {
    if (x + BALDUR_EC_CELL_W > g_fb_width) {
      break;
    }
    ec_glyph (x, y0, (unsigned char)*s, fg, bg);
    x += BALDUR_EC_CELL_W;
    s++;
  }
}

static void
ec_dsb (void)
{
  __asm__ volatile ("dsb sy" ::: "memory");
}

/* ---- locking ------------------------------------------------------------- */

static int
ec_trylock (void)
{
  uint32_t zero = 0;
  return __atomic_compare_exchange_n (&g_lock, &zero, 1u, 0u,
                                      __ATOMIC_ACQUIRE, __ATOMIC_RELAXED);
}

static void
ec_unlock (void)
{
  __atomic_store_n (&g_lock, 0u, __ATOMIC_RELEASE);
}

/* ---- text grid ----------------------------------------------------------- */

static void
ec_clear_row (uint32_t row)
{
  if (row >= g_rows) {
    return;
  }
  memset (g_grid[row], ' ', g_cols);
  ec_fill_rect (BALDUR_EC_MARGIN_X,
                BALDUR_EC_HEADER_H + row * BALDUR_EC_CELL_H,
                g_cols * BALDUR_EC_CELL_W, BALDUR_EC_CELL_H, BALDUR_EC_BG);
}

static void
ec_redraw_rows (uint32_t first, uint32_t last)
{
  uint32_t r, c;

  if (last > g_rows) {
    last = g_rows;
  }
  for (r = first; r < last; r++) {
    for (c = 0; c < g_cols; c++) {
      unsigned char ch = (unsigned char)g_grid[r][c];
      if (ch < 32u || ch > 126u) {
        ch = ' ';
      }
      ec_glyph (BALDUR_EC_MARGIN_X + c * BALDUR_EC_CELL_W,
                BALDUR_EC_HEADER_H + r * BALDUR_EC_CELL_H,
                ch, BALDUR_EC_FG, BALDUR_EC_BG);
    }
  }
}

static void
ec_scroll_locked (void)
{
  uint32_t r;

  /* Shift the cached text grid row-by-row and redraw the text area from it.
   * Row-by-row memcpy stays within each g_grid[r] subobject (128 bytes) so
   * XNU _FORTIFY_SOURCE (__builtin_object_size(..., 1)) never traps with
   * BRK #0xbffe on the first scroll.  Never reads the WC framebuffer. */
  for (r = 0; r + 1u < g_rows; r++) {
    memcpy (g_grid[r], g_grid[r + 1u], BALDUR_EC_MAX_COLS);
  }
  memset (g_grid[g_rows - 1u], ' ', g_cols);
  ec_redraw_rows (0, g_rows);
  ec_dsb ();
}

/* Newline: advance, and scroll the text area when the cursor leaves it. */
static void
ec_newline_locked (void)
{
  g_col = 0;
  g_row++;
  if (g_row >= g_rows) {
    ec_scroll_locked ();
    g_row = g_rows - 1u;
  }
  ec_clear_row (g_row);
}

static void
ec_putc_locked (int c)
{
  unsigned char ch = (unsigned char)c;

  if (c == '\r') {
    g_col = 0;
    return;
  }
  if (c == '\n') {
    ec_newline_locked ();
    return;
  }
  if (c == '\t') {
    uint32_t next = (g_col + 8u) & ~7u;
    if (next >= g_cols) {
      ec_newline_locked ();
    } else {
      g_col = next;
    }
    return;
  }
  if (c == '\b') {
    if (g_col > 0u) {
      g_col--;
      g_grid[g_row][g_col] = ' ';
      ec_glyph (BALDUR_EC_MARGIN_X + g_col * BALDUR_EC_CELL_W,
                BALDUR_EC_HEADER_H + g_row * BALDUR_EC_CELL_H,
                ' ', BALDUR_EC_FG, BALDUR_EC_BG);
    }
    return;
  }
  if (c < 32 || c > 126) {
    ch = '.';
  }
  if (g_col >= g_cols) {
    ec_newline_locked ();
  }
  g_grid[g_row][g_col] = (char)ch;
  ec_glyph (BALDUR_EC_MARGIN_X + g_col * BALDUR_EC_CELL_W,
            BALDUR_EC_HEADER_H + g_row * BALDUR_EC_CELL_H,
            ch, BALDUR_EC_FG, BALDUR_EC_BG);
  g_col++;
  if (g_col >= g_cols) {
    ec_newline_locked ();
  }
}

/* ---- header: title, stage label, coloured progress bar ------------------- */

static uint32_t
ec_progress_color (void)
{
  uint32_t n = (uint32_t)(sizeof(g_stage_colors) / sizeof(g_stage_colors[0]));
  uint32_t slot = g_progress_total ? (g_progress_step * n) / g_progress_total : 0u;
  if (slot >= n) {
    slot = n - 1u;
  }
  return g_stage_colors[slot];
}

static void
ec_draw_header_locked (void)
{
  uint32_t bar_x = BALDUR_EC_MARGIN_X;
  uint32_t bar_w = g_fb_width - 2u * BALDUR_EC_MARGIN_X;
  uint32_t bar_y = BALDUR_EC_HEADER_H - 28u;
  uint32_t bar_h = 20u;
  uint32_t fill = 0;
  char count[32];
  uint32_t i = 0;
  uint32_t step = g_progress_step;
  uint32_t total = g_progress_total;

  if (g_panic) {
    return;
  }
  ec_fill_rect (0, 0, g_fb_width, BALDUR_EC_HEADER_H, BALDUR_EC_BG);
  ec_text (BALDUR_EC_MARGIN_X, 4u,
           "BALDUR EARLY CONSOLE  TB323FU / SM8850P", BALDUR_EC_FG, BALDUR_EC_BG);
  if (g_stage[0] != 0) {
    ec_text (BALDUR_EC_MARGIN_X, 36u, g_stage, BALDUR_EC_DIM, BALDUR_EC_BG);
  }

  if (total != 0u) {
    if (step > total) {
      step = total;
    }
    fill = (uint32_t)(((uint64_t)bar_w * step) / total);
    count[i++] = '[';
    if (step >= 100u) {
      count[i++] = (char)('0' + ((step / 100u) % 10u));
    }
    if (step >= 10u) {
      count[i++] = (char)('0' + ((step / 10u) % 10u));
    }
    count[i++] = (char)('0' + (step % 10u));
    count[i++] = '/';
    if (total >= 100u) {
      count[i++] = (char)('0' + ((total / 100u) % 10u));
    }
    if (total >= 10u) {
      count[i++] = (char)('0' + ((total / 10u) % 10u));
    }
    count[i++] = (char)('0' + (total % 10u));
    count[i++] = ']';
    count[i] = 0;
    ec_text (g_fb_width - BALDUR_EC_MARGIN_X - (i * BALDUR_EC_CELL_W), 36u,
             count, BALDUR_EC_DIM, BALDUR_EC_BG);
  }

  ec_fill_rect (bar_x, bar_y, bar_w, bar_h, BALDUR_EC_BAR_BG);
  if (fill != 0u) {
    ec_fill_rect (bar_x, bar_y, fill, bar_h, ec_progress_color ());
  }
}

/* ---- public API ---------------------------------------------------------- */

int
baldur_early_console_ready (void)
{
  return __atomic_load_n (&g_mode, __ATOMIC_ACQUIRE) == BALDUR_EC_MODE_READY;
}

void
baldur_early_console_init (void)
{
  vm_offset_t va;
  uint64_t pa = BALDUR_EC_FB_PHYS;
  uint32_t w = BALDUR_EC_FB_WIDTH;
  uint32_t h = BALDUR_EC_FB_HEIGHT;
  uint32_t stride = BALDUR_EC_FB_STRIDE;
  uint32_t on = 1u;
  uint32_t state;

  state = 0u;
  if (!__atomic_compare_exchange_n (&g_mode, &state, BALDUR_EC_MODE_BUSY,
                                    false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
    return;                         /* already initialized, disabled, or another core won */
  }

  if (PE_parse_boot_argn ("baldur-early-console", &on, sizeof (on)) && on == 0u) {
    __atomic_store_n (&g_mode, BALDUR_EC_MODE_DISABLED, __ATOMIC_RELEASE);
    return;
  }

  /* Prefer the PE video handoff when the bootloader published it, but fall
   * back to the TB323FU contract values (also correct for the M1 GOP path). */
  if (PE_state.video.v_width >= 320u && PE_state.video.v_height >= 200u &&
      PE_state.video.v_rowBytes >= (uint32_t)PE_state.video.v_width * 4u) {
    pa = (uint64_t)PE_state.video.v_baseAddr & ~3ULL;
    w = (uint32_t)PE_state.video.v_width;
    h = (uint32_t)PE_state.video.v_height;
    stride = (uint32_t)PE_state.video.v_rowBytes;
  }
  if (w != BALDUR_EC_FB_WIDTH || h != BALDUR_EC_FB_HEIGHT ||
      stride != BALDUR_EC_FB_STRIDE || pa != BALDUR_EC_FB_PHYS) {
    /* The panel is fixed on TB323FU; anything else is a different mode. */
    __atomic_store_n (&g_mode, BALDUR_EC_MODE_DISABLED, __ATOMIC_RELEASE);
    return;
  }

  /* Explicit write-combine mapping: Device-nGnRnE would stall on every
   * line.  ml_io_map_wcomb applies VM_WIMG_WCOMB; the fallback keeps the
   * same attribute through ml_io_map_unmappable(..., VM_WIMG_WCOMB). */
  va = ml_io_map_wcomb ((vm_offset_t)pa, (vm_size_t)BALDUR_EC_FB_SIZE);
  if (va == 0) {
    va = ml_io_map_unmappable ((vm_offset_t)pa, (vm_size_t)BALDUR_EC_FB_SIZE,
                               VM_WIMG_WCOMB);
  }
  if (va == 0) {
    __atomic_store_n (&g_mode, BALDUR_EC_MODE_DISABLED, __ATOMIC_RELEASE);
    return;
  }

  g_fb = (volatile uint32_t *)va;
  g_fb_base = (uintptr_t)va;
  g_fb_width = w;
  g_fb_height = h;
  g_fb_stride = stride;
  g_cols = (w - 2u * BALDUR_EC_MARGIN_X) / BALDUR_EC_CELL_W;
  g_rows = (h - BALDUR_EC_HEADER_H - BALDUR_EC_MARGIN_BOTTOM) / BALDUR_EC_CELL_H;
  if (g_cols > BALDUR_EC_MAX_COLS) {
    g_cols = BALDUR_EC_MAX_COLS;
  }
  if (g_rows > BALDUR_EC_MAX_ROWS) {
    g_rows = BALDUR_EC_MAX_ROWS;
  }
  g_col = 0u;
  g_row = 0u;
  g_panic = 0u;
  g_stage[0] = 0;
  g_progress_step = 0u;
  g_progress_total = 0u;
  memset (g_grid, ' ', sizeof (g_grid));

  ec_fill_rect (0, 0, g_fb_width, g_fb_height, BALDUR_EC_BG);
  ec_draw_header_locked ();
  ec_dsb ();
  __atomic_store_n (&g_mode, BALDUR_EC_MODE_READY, __ATOMIC_RELEASE);
}

void
baldur_early_console_putc (int c)
{
  if (__atomic_load_n (&g_mode, __ATOMIC_ACQUIRE) != BALDUR_EC_MODE_READY) {
    return;
  }
  if (!ec_trylock ()) {
    return;                         /* never deadlock a console user */
  }
  ec_putc_locked (c);
  ec_dsb ();
  ec_unlock ();
}

void
baldur_early_console_write (const char *s, unsigned long len)
{
  unsigned long i;

  if (s == NULL) {
    return;
  }
  for (i = 0; i < len; i++) {
    baldur_early_console_putc ((int)(unsigned char)s[i]);
  }
}

void
baldur_early_console_puts (const char *s)
{
  if (s == NULL) {
    return;
  }
  while (*s != 0) {
    baldur_early_console_putc ((int)(unsigned char)*s++);
  }
}

void
baldur_early_console_clear (void)
{
  if (__atomic_load_n (&g_mode, __ATOMIC_ACQUIRE) != BALDUR_EC_MODE_READY) {
    return;
  }
  if (!ec_trylock ()) {
    return;
  }
  memset (g_grid, ' ', sizeof (g_grid));
  g_col = 0u;
  g_row = 0u;
  ec_fill_rect (0, BALDUR_EC_HEADER_H, g_fb_width, g_fb_height - BALDUR_EC_HEADER_H,
                BALDUR_EC_BG);
  ec_draw_header_locked ();
  ec_dsb ();
  ec_unlock ();
}

/* Early-stage coloured progress bar in the header band.
 * step/total == 0..total; label is the stage caption (copied, may be NULL). */
void
baldur_early_console_progress (unsigned int step, unsigned int total, const char *label)
{
  uint32_t i;

  if (__atomic_load_n (&g_mode, __ATOMIC_ACQUIRE) != BALDUR_EC_MODE_READY) {
    return;
  }
  if (!ec_trylock ()) {
    return;
  }
  g_progress_step = step;
  g_progress_total = total;
  if (label != NULL) {
    for (i = 0; i + 1u < BALDUR_EC_STAGE_BYTES && label[i] != 0; i++) {
      g_stage[i] = label[i];
    }
    g_stage[i] = 0;
  }
  ec_draw_header_locked ();
  ec_dsb ();
  ec_unlock ();
}

/* Panic: paint the header as a red band and a red border, then keep the
 * normal text path for the panic log itself. */
void
baldur_early_console_panic (const char *message)
{
  if (__atomic_load_n (&g_mode, __ATOMIC_ACQUIRE) != BALDUR_EC_MODE_READY) {
    return;
  }
  if (!ec_trylock ()) {
    return;
  }
  g_panic = 1u;
  ec_fill_rect (0, 0, g_fb_width, BALDUR_EC_HEADER_H, BALDUR_EC_PANIC_BG);
  ec_fill_rect (0, 0, g_fb_width, 4u, BALDUR_EC_PANIC_BG);
  ec_fill_rect (0, g_fb_height - 4u, g_fb_width, 4u, BALDUR_EC_PANIC_BG);
  ec_fill_rect (0, g_fb_height - 56u, g_fb_width, 56u, BALDUR_EC_PANIC_BG);
  ec_text (BALDUR_EC_MARGIN_X, 4u, "*** BALDUR KERNEL PANIC ***",
           BALDUR_EC_PANIC_FG, BALDUR_EC_PANIC_BG);
  if (message != NULL) {
    ec_text (BALDUR_EC_MARGIN_X, 36u, message, BALDUR_EC_PANIC_FG, BALDUR_EC_PANIC_BG);
  }
  ec_text (BALDUR_EC_MARGIN_X, g_fb_height - 48u, "PANIC  see text console above",
           BALDUR_EC_PANIC_FG, BALDUR_EC_PANIC_BG);
  ec_dsb ();
  ec_unlock ();
}
