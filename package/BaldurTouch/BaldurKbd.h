// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR Virtual HID Keyboard + Consumer Control + Vendor Control (Feature Report ID 7).
#pragma once

#include <IOKit/IOService.h>
#include <stdint.h>

extern "C" void baldur_kbd_start(IOService *platform);
extern "C" bool baldur_kbd_in_direct_rect(int32_t px, int32_t py);
