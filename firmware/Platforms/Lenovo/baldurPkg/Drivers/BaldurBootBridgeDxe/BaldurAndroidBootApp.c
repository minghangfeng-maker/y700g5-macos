/** @file
  BaldurAndroidBootApp: tiny FV-embedded UEFI application launched by UniXNU
  via `path = "fv:B8D4E2A1-6C39-4F07-9E51-3A8D7F2C6B14"` to write the SDAM2
  one-shot Android target (0x68..0x69) and issue a cold reset.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#include <Uefi.h>
#include <Library/DebugLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Protocol/BaldurBootBridge.h>

EFI_STATUS
EFIAPI
BaldurAndroidBootAppEntry (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  EFI_STATUS                   Status;
  BALDUR_BOOT_BRIDGE_PROTOCOL  *Bridge = NULL;

  (VOID)ImageHandle;
  (VOID)SystemTable;

  Status = gBS->LocateProtocol (&gBaldurBootBridgeProtocolGuid, NULL, (VOID **)&Bridge);
  if (EFI_ERROR (Status) || (Bridge == NULL) || (Bridge->RebootToTarget == NULL)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-ANDROID-APP: BaldurBootBridgeProtocol unavailable: %r\n", Status));
    return EFI_UNSUPPORTED;
  }

  return Bridge->RebootToTarget (Bridge, STAGE0_ID_ANDROID);
}
