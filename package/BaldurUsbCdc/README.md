# BaldurUsbCdc

Polled DWC3 USB CDC-ACM early console for the Lenovo Legion Tab Y700 Gen 5
(`TB323FU` / `baldur`, SM8850P).  It gives a PC on the active USB-C port
(long-edge full-featured port when TLMM GPIO 30=0, or short-edge USB 2.0 port
when GPIO 30=1) a `/dev/ttyACM*` with the complete kernel bring-up log, without
depending on IOKit, interrupts or allocation.

Built as `libBaldurUsbCdc.a` by `scripts/build-baldur-usb-cdc.py` at
`{tree}/build/baldur-usb-cdc/libBaldurUsbCdc.a`.

## Hardware (M3 contract section 1)

| Field | Value |
| --- | --- |
| DWC3 core | `0x0A600000`, `0xE000` bytes (core registers at +`0xC000`) |
| QSCRATCH | `0x0A6F8800` |
| GCC USB page | `0x00139000` |
| APPS SMMU | `0x15000000` (`0x200000`), USB SID `0x40` |
| Bootstrap | Bootloader leaves the controller clocked, device role |

USB identity: VID `0x1209`, PID `0x323F`, product `TB323FU XNU Debug`,
manufacturer `Baldur Lab`.

## Model

* `Dwc3.c` / `Dwc3.h` / `Dwc3Regs.h` — DWC3 device-mode core, MIT, derived
  from Asahi Linux m1n1 (see `LICENSE.m1n1`). It owns descriptors, the event
  ring, bulk-IN/OUT endpoints and the 16 KiB TX queue.
* `baldur_usb_cdc.c` — the SM8850P glue: GCC/clock sanity, DWC3 map,
  QSCRATCH VBUS override, the SMMUv2 bypass claim for stream 0x40 (first
  free SMR slot + a free context bank left in S1_TRANS_S2_BYPASS with
  VA64, since ABL hands the SID off unmatched), a 256 KiB console ring,
  and the polling engine.  A one-line GCC/SMMU/DWC3 ID diagnostic is
  printed on every init.
* A 1 ms kernel thread (`baldur_usb_cdc_thread_start`) services events once
  `kernel_bootstrap_thread` runs; before that, `baldur_usb_cdc_putc` pumps a
  small budget on every newline from the boot CPU and on the CNTFRQ-based
  spin. `baldur_usb_cdc_panic` drains the ring with a framed
  `BALDUR PANIC BEGIN/END` block.

## Exported symbols

```c
void baldur_usb_cdc_init(void);          /* arm_init() */
void baldur_usb_cdc_putc(int c);         /* cnputc() */
void baldur_usb_cdc_write(const char *s, unsigned long len);
void baldur_usb_cdc_poll(void);
void baldur_usb_cdc_flush(void);
void baldur_usb_cdc_panic(void);
void baldur_usb_cdc_thread_start(void);
int  baldur_usb_cdc_ready(void);
const char *baldur_usb_cdc_error(void);
```

`baldur-usb-cdc=0` on the kernel command line disables the console.  The XNU
patch in `patches/xnu/core/` is guarded by `-DXNU_BALDUR_USB_CDC=1`.

SPDX-License-Identifier: BSD-2-Clause-Patent for the board glue (see
`LICENSE`); `Dwc3.*` are MIT (see `LICENSE.m1n1`).
