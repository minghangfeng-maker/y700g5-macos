/** @file
  BaldurBootBridge protocol: Stage 0 handoff state and verified SM8850P
  PMIC SDAM2 one-shot boot selector helpers.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#ifndef BALDUR_BOOT_BRIDGE_PROTOCOL_H_
#define BALDUR_BOOT_BRIDGE_PROTOCOL_H_

#include <Uefi.h>
#include <Stage0Handoff.h>

#define BALDUR_BOOT_BRIDGE_PROTOCOL_REVISION  1U

typedef struct _BALDUR_BOOT_BRIDGE_PROTOCOL BALDUR_BOOT_BRIDGE_PROTOCOL;

typedef
EFI_STATUS
(EFIAPI *BALDUR_BRIDGE_SDAM_READ8)(
  IN  BALDUR_BOOT_BRIDGE_PROTOCOL  *This,
  IN  UINT8                        Reg,
  OUT UINT8                        *Value
  );

typedef
EFI_STATUS
(EFIAPI *BALDUR_BRIDGE_SDAM_WRITE8)(
  IN  BALDUR_BOOT_BRIDGE_PROTOCOL  *This,
  IN  UINT8                        Reg,
  IN  UINT8                        Value
  );

typedef
EFI_STATUS
(EFIAPI *BALDUR_BRIDGE_REBOOT_TO_TARGET)(
  IN  BALDUR_BOOT_BRIDGE_PROTOCOL  *This,
  IN  UINT32                       Target
  );

typedef
EFI_STATUS
(EFIAPI *BALDUR_BRIDGE_CLEAR_GUARD)(
  IN  BALDUR_BOOT_BRIDGE_PROTOCOL  *This
  );

struct _BALDUR_BOOT_BRIDGE_PROTOCOL {
  UINT32                          Revision;
  BOOLEAN                         HandoffValid;
  BOOLEAN                         ForceMenu;
  BOOLEAN                         SpmiReady;
  struct stage0_record            Handoff;
  BALDUR_BRIDGE_SDAM_READ8        SdamRead8;
  BALDUR_BRIDGE_SDAM_WRITE8       SdamWrite8;
  BALDUR_BRIDGE_REBOOT_TO_TARGET  RebootToTarget;
  BALDUR_BRIDGE_CLEAR_GUARD       ClearGuard;
};

extern EFI_GUID  gBaldurBootBridgeProtocolGuid;

#endif
