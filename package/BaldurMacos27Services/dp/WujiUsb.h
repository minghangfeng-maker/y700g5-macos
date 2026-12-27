// SPDX-License-Identifier: BSD-2-Clause-Patent
// wuji USB (WujiUsb.cpp): bits of the shared boot argument wuji-f that belong to it, and its entry point.
#ifndef WUJI_USB_H
#define WUJI_USB_H
#include <stddef.h>
#include <stdint.h>

// wuji-f bit 0x1: USB on. Without it nothing below runs and no register is touched.
#define WUJI_F_USB            0x00000001u
// Sub-options, only looked at with WUJI_F_USB set (bits 12-14 are USB's; only these macros name them). Not 0x10000/0x20000/0x40000:
// those are WujiWifi.c WUJI_F_WIFI_SURVEY/_FW and WujiAudio.h WUJI_F_AUDIO_LOOK, so wuji-f=0x10003 would have made Wi-Fi survey-only too.
// Taken elsewhere: 0x100/0x200/0x800 (WujiUsbXdci.h), 0x400 (WujiAudio.h), 0x80000 and up (DPU, GPU, sleep, audio).
#define WUJI_F_USB_AUDIT      0x00001000u   // read-only survey (GCC USB30_PRIM, DWC3, QSCRATCH, SMMU stream 0x40); no write at all
#define WUJI_F_USB_FAST       0x00002000u   // poll every 1 ms always (default: 1 ms while busy, 10 ms idle, 50 ms with no host)
#define WUJI_F_USB_LIVE_ONLY  0x00004000u   // on each port open start at the console ring's end instead of replaying the boot (896 KiB)

#ifdef __cplusplus
extern "C" {
#endif
// Call once from a thread that may block (LegacyDisplayProbe.cpp native_legacy_display_late_probe). Starts its own kernel thread
// and returns at once; does nothing unless wuji-f has WUJI_F_USB.
void wuji_usb_start(void);
// [0] step (negative: failed there), [1] GSNPSID, [2] GCTL, [3] DCTL, [4] DSTS at the survey, [5] link (1 configured, 2 DTR,
// bits 2 and up: how many times the host opened the port), [6] passes, [7] bytes skipped because the console ring lapped the
// reader while the port was open.
extern volatile uint32_t wuji_usb_stats[8];
// kern.wuji_usbhost, the USB host role (macOS), USB 2.0:
//   "host N"  host for N seconds (5 to 600), then the serial port again. On the port that has a device as far as kern.wuji_typec knows, else on
//             the tail port.
//   "auto"    host whenever a device is in either port, serial otherwise; a device before a computer in the other port. The port that is host
//             keeps the role until its device is unplugged; then, and at the start, the middle port first.
//             On from the start (kAutoAtStart). A device that did not work is tried again once it was unplugged, or with another "auto".
//   "off"     no more of that, and back to serial if it is host now. "0" ends only what is running, as a failure of that plug-in.
// The serial port is gone meanwhile. BR_GUARD_USB is armed from before the first step until the port runs again and then taken away, without
// an answer from the computer; what goes wrong on the way back is left to it. No machine sleep meanwhile (wuji_usb_stats[0] is 4).
// The single steps before that, one round each time, once. "stop N #ID" takes the serial port off the bus for N (1 to 30) seconds and starts it again;
// "bank #ID" the same with the controller's SMMU bank switched to the identity map for a second meanwhile; "lane #ID" switches the USB
// lines to the other port for 3 s, right after the host has answered "usbh-ack NUMBER mark" to a line that asks for it, good only if the
// controller saw them go and the host saw the device go within those 3 s; "load #ID" loads AppleUSBXHCI and registers our subclass; "0"
// ends the running one early, by the normal way back. ID: the asker's own eight digits (0-9a-f), in every line about the round.
// kern.wuji_guard has to be armed before, by whoever asks, with 30 s more left than the round's own guard, and only they take it away.
// A round arms a reset (BR_GUARD_USB) before it touches anything. When it is over and the port is there, the log says, every 5 s,
//   wuji usbh: #ID round N: result R, port started S times, answer usbh-ack NUMBER R
// and only the host's line "usbh-ack NUMBER R" takes the reset away. NUMBER is a new one after each disconnect or bus reset, the one
// before is worth nothing then. R: 0, or an errno (ENODEV: not begun, not as the boot loader left it; EAGAIN: not begun, the display is not
// up; EIO: done, not good). Without a guard nothing is begun, and there is no question: EPERM kern.wuji_guard has too little left, ENXIO
// nobody pings the watchdog, or a reset is on its way (ETIMEDOUT too).
// Returns 0, or EINVAL, EBUSY (one is running, or was given up), EEXIST (that ID was the last round's), ENXIO (no serial port), ENOMEM.
// text: the last round, "#ID round N: WORD COUNT: STAGE, result R, T ms", or "no round yet; watchdog status 0, time 0, enable 0", each with
// what the guards rest on: "; pings P taken, F refused, last S s ago", P one more every 10 s, S -1 before the first. Once the host role was
// asked for also "; role host|serial, port ..., auto on|off, middle ..., tail ..., typec E, PORTSC A B, devices N hid H disks D, last error E at
// STAGE, returned: WHY": what kern.wuji_typec knows of each port and said last, the controller's two ports, what macOS has made of it.
int wuji_usbhost_command(const char *text);
/* macOS. For who resets the QMP PHY's common part (the display with four lanes), just before it and with wuji_port0_take held: nobody starts the
 * PHY's USB 3 half again, so the controller takes its PIPE clock from the UTMI side from here on, until the next boot, whatever its role. So it
 * does after the first host role, too. */
void wuji_usb_pipe_utmi(void);
void wuji_usbhost_text(char *out, size_t size);
#ifdef __cplusplus
}
#endif
#endif
