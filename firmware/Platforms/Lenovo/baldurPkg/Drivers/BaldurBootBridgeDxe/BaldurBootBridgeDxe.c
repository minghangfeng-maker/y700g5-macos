/** @file
  BaldurBootBridgeDxe: Stage 0 DRAM mailbox consumer, verified SM8850P SPMI v8
  PMIC SDAM2 helper, and UniXNU boot-menu integration (Phase 3).

  - Consumes and magic-clears the 64-byte Stage 0 -> UEFI handoff record at
    0xC68FF040 (uncached Stage0_Mailbox region in MemoryMapLib.c).
  - Exposes BALDUR_BOOT_BRIDGE_PROTOCOL (consumed by BaldurButtonsDxe for
    STAGE0_HF_FORCE_MENU handling and by BaldurAndroidBootApp for top-level
    "Android (ZUXOS)" reboot-via-SDAM entries).
  - Writes STAGE0_BOOT_STAGE_UEFI (0xB2) to PMIC SDAM2 0x70 after verifying
    SPMI v8 (VERSION >= 0x80000000, chnls stride 0x200) and SDAM2
    PERPH_TYPE (0x04) == 0x2E. Never touches offset 0x50.
  - Registers UniXNU Tools menu plugins (gUniXNUMenuPluginProtocolGuid) for
    one-shot Android reboot and Stage 0 telemetry / guard counter reset without
    modifying upstream UniXNU.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#include <Uefi.h>
#include <Library/BaseLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/DebugLib.h>
#include <Library/PrintLib.h>
#include <Library/TimerLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/UefiRuntimeServicesTableLib.h>
#include <Protocol/BaldurBootBridge.h>
#include <Protocol/SimpleTextIn.h>
#include <Protocol/UniXNUMenuPlugin.h>

#define SPMI_V8_VERSION_OFF       0x0000ULL
#define SPMI_V8_FEATURES0_OFF     0x0004ULL
#define SPMI_V8_CMD_OFF           0x00ULL
#define SPMI_V8_STATUS_OFF        0x08ULL
#define SPMI_V8_WDATA0_OFF        0x10ULL
#define SPMI_V8_RDATA0_OFF        0x18ULL
#define SPMI_V8_STATUS_DONE       0x01U
#define SPMI_V8_STATUS_ERR        0x0EU
#define SPMI_V8_CMD_EXT_WRITEL    0U
#define SPMI_V8_CMD_EXT_READL     1U
#define SPMI_V8_TIMEOUT_US        1000U
#define SPMI_NO_APID              0xFFFFU

STATIC BALDUR_BOOT_BRIDGE_PROTOCOL  mBridge;
STATIC UINT16                       mSdamApid = SPMI_NO_APID;

STATIC
UINT32
BridgeMmioRead32 (
  IN UINT64  Addr
  )
{
  return *(volatile UINT32 *)(UINTN)Addr;
}

STATIC
VOID
BridgeMmioWrite32 (
  IN UINT64  Addr,
  IN UINT32  Value
  )
{
  *(volatile UINT32 *)(UINTN)Addr = Value;
  __asm__ volatile ("dsb sy" ::: "memory");
}

STATIC
BOOLEAN
BridgeSpmiWaitDone (
  IN UINT64  ChBase
  )
{
  UINT32  Left = SPMI_V8_TIMEOUT_US;

  for (;;) {
    UINT32  St = BridgeMmioRead32 (ChBase + SPMI_V8_STATUS_OFF);

    if ((St & SPMI_V8_STATUS_DONE) != 0U) {
      return (St & SPMI_V8_STATUS_ERR) == 0U;
    }

    if (Left == 0U) {
      return FALSE;
    }

    Left--;
    MicroSecondDelay (1U);
  }
}

STATIC
BOOLEAN
BridgeSpmiRead8 (
  IN  UINT16  Apid,
  IN  UINT8   Reg,
  OUT UINT8   *Value
  )
{
  UINT64  Ch;

  if ((Apid == SPMI_NO_APID) || (Value == NULL)) {
    return FALSE;
  }

  Ch = BALDUR_SPMI_OBSRVR_BASE + (UINT64)Apid * (UINT64)BALDUR_SPMI_OBSRVR_STRIDE;
  BridgeMmioWrite32 (Ch + SPMI_V8_CMD_OFF, (SPMI_V8_CMD_EXT_READL << 27) | ((UINT32)Reg << 4));
  if (!BridgeSpmiWaitDone (Ch)) {
    return FALSE;
  }

  *Value = (UINT8)BridgeMmioRead32 (Ch + SPMI_V8_RDATA0_OFF);
  return TRUE;
}

STATIC
BOOLEAN
BridgeSpmiChnlRead8 (
  IN  UINT16  Apid,
  IN  UINT8   Reg,
  OUT UINT8   *Value
  )
{
  UINT64  Ch;

  if ((Apid == SPMI_NO_APID) || (Value == NULL)) {
    return FALSE;
  }

  Ch = BALDUR_SPMI_CHNLS_BASE + (UINT64)Apid * (UINT64)BALDUR_SPMI_CHNLS_STRIDE;
  BridgeMmioWrite32 (Ch + SPMI_V8_CMD_OFF, (SPMI_V8_CMD_EXT_READL << 27) | ((UINT32)Reg << 4));
  if (!BridgeSpmiWaitDone (Ch)) {
    return FALSE;
  }

  *Value = (UINT8)BridgeMmioRead32 (Ch + SPMI_V8_RDATA0_OFF);
  return TRUE;
}

STATIC
BOOLEAN
BridgeSpmiWrite8 (
  IN UINT16  Apid,
  IN UINT8   Reg,
  IN UINT8   Value
  )
{
  UINT64  Ch;
  UINT8   ReadBack;

  if (Apid == SPMI_NO_APID) {
    return FALSE;
  }

  //
  // Hard guard: only permit writes inside our verified safe SDAM2 range
  // 0x68..0x71 (8-byte request/guard block + 2-byte stage marker) and never
  // to any reserved Canoe DT SDAM2 cell.
  //
  if ((Reg < BALDUR_SDAM_OFFSET) ||
      (Reg >= (UINT8)(BALDUR_SDAM_STAGE_OFFSET + STAGE0_SDAM_STAGE_BYTES)) ||
      (stage0_sdam_byte_reserved (Reg) != 0))
  {
    DEBUG ((DEBUG_ERROR, "BALDUR-BRIDGE: refused out-of-range/reserved SDAM write reg=0x%02x\n", Reg));
    return FALSE;
  }

  Ch = BALDUR_SPMI_CHNLS_BASE + (UINT64)Apid * (UINT64)BALDUR_SPMI_CHNLS_STRIDE;
  BridgeMmioWrite32 (Ch + SPMI_V8_WDATA0_OFF, (UINT32)Value);
  BridgeMmioWrite32 (Ch + SPMI_V8_CMD_OFF, (SPMI_V8_CMD_EXT_WRITEL << 27) | ((UINT32)Reg << 4));
  if (!BridgeSpmiWaitDone (Ch)) {
    return FALSE;
  }

  ReadBack = (UINT8)~Value;
  if (!BridgeSpmiRead8 (Apid, Reg, &ReadBack) || (ReadBack != Value)) {
    return FALSE;
  }

  return TRUE;
}

STATIC
BOOLEAN
BridgeSpmiInitSdam (
  VOID
  )
{
  UINT32  Version;
  UINT32  Count;
  UINT32  Index;
  UINT8   ObsPerphType;
  UINT8   ChnPerphType;
  UINT8   ObsSizeReg;
  UINT8   ChnSizeReg;

  Version = BridgeMmioRead32 (BALDUR_SPMI_CORE_BASE + SPMI_V8_VERSION_OFF);
  Count   = BridgeMmioRead32 (BALDUR_SPMI_CORE_BASE + SPMI_V8_FEATURES0_OFF) & 0x1FFFU;
  if ((Version < 0x80000000U) || (Count == 0U) || (Count > BALDUR_SPMI_MAX_APIDS)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-BRIDGE: unexpected SPMI v8 ver=0x%x count=%u\n", Version, Count));
    return FALSE;
  }

  for (Index = 0U; Index < Count; Index++) {
    UINT32  Entry = BridgeMmioRead32 (BALDUR_SPMI_CHNL_MAP_BASE + (UINT64)Index * 4ULL);
    UINT32  Owner;

    if ((Entry == 0U) || ((Entry & 0x1FFFU) != BALDUR_SDAM_PPID)) {
      continue;
    }

    Owner = BridgeMmioRead32 (BALDUR_SPMI_CHNL_OWNER_BASE + (UINT64)Index * 4ULL) & 7U;
    if (Owner != 0U) {
      continue;
    }

    //
    // Dual-window SDAM2 check: verify PERPH_TYPE (0x04) == 0x2E and
    // SDAM_SIZE (0x44) >= 2 (>= 64 B payload covering 0x40..0x7F, i.e.
    // 0x40 + size_reg * 32 >= 0x72) on BOTH OBSRVR and CHNLS write windows.
    //
    ObsPerphType = 0U;
    ChnPerphType = 0U;
    ObsSizeReg   = 0U;
    ChnSizeReg   = 0U;
    if (!BridgeSpmiRead8 ((UINT16)Index, BALDUR_SDAM_PERPH_TYPE_REG, &ObsPerphType) ||
        !BridgeSpmiChnlRead8 ((UINT16)Index, BALDUR_SDAM_PERPH_TYPE_REG, &ChnPerphType) ||
        (ObsPerphType != BALDUR_SDAM_PERPH_TYPE_VAL) ||
        (ChnPerphType != BALDUR_SDAM_PERPH_TYPE_VAL))
    {
      DEBUG ((
        DEBUG_ERROR,
        "BALDUR-BRIDGE: APID %u PERPH_TYPE mismatch obs=0x%02x chn=0x%02x (expected 0x%02x)\n",
        Index,
        ObsPerphType,
        ChnPerphType,
        BALDUR_SDAM_PERPH_TYPE_VAL
        ));
      return FALSE;
    }

    if (!BridgeSpmiRead8 ((UINT16)Index, BALDUR_SDAM_SIZE_REG, &ObsSizeReg) ||
        !BridgeSpmiChnlRead8 ((UINT16)Index, BALDUR_SDAM_SIZE_REG, &ChnSizeReg) ||
        (ObsSizeReg != ChnSizeReg) ||
        (ChnSizeReg < BALDUR_SDAM_MIN_SIZE_REG) ||
        ((STAGE0_SDAM_MIN_OFFSET + (UINT32)ChnSizeReg * 32U) <
         (UINT32)(BALDUR_SDAM_STAGE_OFFSET + STAGE0_SDAM_STAGE_BYTES)))
    {
      DEBUG ((
        DEBUG_ERROR,
        "BALDUR-BRIDGE: APID %u SDAM_SIZE invalid obs=%u chn=%u (need >= %u)\n",
        Index,
        ObsSizeReg,
        ChnSizeReg,
        BALDUR_SDAM_MIN_SIZE_REG
        ));
      return FALSE;
    }

    mSdamApid = (UINT16)Index;
    DEBUG ((
      DEBUG_INFO,
      "BALDUR-BRIDGE: verified SM8850P SDAM2 APID=%u (PERPH_TYPE=0x2E, size=%u B, dual-window)\n",
      mSdamApid,
      (UINT32)ChnSizeReg * 32U
      ));
    return TRUE;
  }

  DEBUG ((DEBUG_ERROR, "BALDUR-BRIDGE: EE 0 SDAM2 APID (ppid 0x%x) not found\n", BALDUR_SDAM_PPID));
  return FALSE;
}

STATIC
int
BridgeSdamIoRead (
  void       *Ctx,
  stage0_u8  Reg,
  stage0_u8  *Val
  )
{
  (VOID)Ctx;
  return BridgeSpmiRead8 (mSdamApid, Reg, Val) ? 0 : -1;
}

STATIC
int
BridgeSdamIoWrite (
  void       *Ctx,
  stage0_u8  Reg,
  stage0_u8  Val
  )
{
  (VOID)Ctx;
  return BridgeSpmiWrite8 (mSdamApid, Reg, Val) ? 0 : -1;
}

STATIC
VOID
BridgeMakeSdamIo (
  OUT struct stage0_sdam_io  *Io
  )
{
  Io->read8  = BridgeSdamIoRead;
  Io->write8 = BridgeSdamIoWrite;
  Io->ctx    = NULL;
  Io->base   = BALDUR_SDAM_OFFSET;
}

STATIC
EFI_STATUS
EFIAPI
BaldurBridgeSdamRead8 (
  IN  BALDUR_BOOT_BRIDGE_PROTOCOL  *This,
  IN  UINT8                        Reg,
  OUT UINT8                        *Value
  )
{
  (VOID)This;
  if (!mBridge.SpmiReady || (Value == NULL)) {
    return EFI_NOT_READY;
  }

  return BridgeSpmiRead8 (mSdamApid, Reg, Value) ? EFI_SUCCESS : EFI_DEVICE_ERROR;
}

STATIC
EFI_STATUS
EFIAPI
BaldurBridgeSdamWrite8 (
  IN BALDUR_BOOT_BRIDGE_PROTOCOL  *This,
  IN UINT8                        Reg,
  IN UINT8                        Value
  )
{
  (VOID)This;
  if (!mBridge.SpmiReady) {
    return EFI_NOT_READY;
  }

  return BridgeSpmiWrite8 (mSdamApid, Reg, Value) ? EFI_SUCCESS : EFI_DEVICE_ERROR;
}

STATIC
EFI_STATUS
EFIAPI
BaldurBridgeRebootToTarget (
  IN BALDUR_BOOT_BRIDGE_PROTOCOL  *This,
  IN UINT32                       Target
  )
{
  struct stage0_sdam_io  Io;

  (VOID)This;
  if (!mBridge.SpmiReady) {
    return EFI_NOT_READY;
  }

  if (!stage0_id_is_request_target (Target)) {
    return EFI_INVALID_PARAMETER;
  }

  BridgeMakeSdamIo (&Io);
  if (stage0_sdam_request_write (&Io, Target) != 0) {
    DEBUG ((DEBUG_ERROR, "BALDUR-BRIDGE: failed to write SDAM2 one-shot target=%u\n", Target));
    return EFI_DEVICE_ERROR;
  }

  DEBUG ((DEBUG_INFO, "BALDUR-BRIDGE: SDAM2 one-shot target=%u verified; issuing cold reset\n", Target));
  gRT->ResetSystem (EfiResetCold, EFI_SUCCESS, 0, NULL);
  return EFI_DEVICE_ERROR;
}

STATIC
EFI_STATUS
EFIAPI
BaldurBridgeClearGuard (
  IN BALDUR_BOOT_BRIDGE_PROTOCOL  *This
  )
{
  struct stage0_sdam_io  Io;

  (VOID)This;
  if (!mBridge.SpmiReady) {
    return EFI_NOT_READY;
  }

  BridgeMakeSdamIo (&Io);
  return (stage0_sdam_guard_clear (&Io) == 0) ? EFI_SUCCESS : EFI_DEVICE_ERROR;
}

//
// UniXNU Tools Plugin 1: One-shot reboot to Android (ZUXOS) via PMIC SDAM2 0x68.
//
STATIC
EFI_STATUS
EFIAPI
PluginBootAndroidRun (
  IN UNIXNU_MENU_PLUGIN_PROTOCOL     *This,
  IN EFI_GRAPHICS_OUTPUT_PROTOCOL    *Gop,
  IN CONST UNIXNU_PLUGIN_RECT        *Content,
  IN UNIXNU_MENU_PLUGIN_DRAW_STATUS  DrawStatus
  )
{
  EFI_STATUS     Status;
  EFI_INPUT_KEY  Key;
  UINTN          Index;

  (VOID)Gop;
  (VOID)Content;

  if (DrawStatus != NULL) {
    DrawStatus (This, 0, L"Writing SDAM2 one-shot Android request (0x68)...");
  }

  Status = BaldurBridgeRebootToTarget (&mBridge, STAGE0_ID_ANDROID);
  if (DrawStatus != NULL) {
    DrawStatus (This, 0, L"SDAM2 write or cold reset failed; press any key to return");
  }

  if ((gST != NULL) && (gST->ConIn != NULL) && (gST->ConIn->WaitForKey != NULL)) {
    gBS->WaitForEvent (1, &gST->ConIn->WaitForKey, &Index);
    (VOID)gST->ConIn->ReadKeyStroke (gST->ConIn, &Key);
  }

  return Status;
}

STATIC UNIXNU_MENU_PLUGIN_PROTOCOL  mBootAndroidPlugin = {
  UNIXNU_MENU_PLUGIN_PROTOCOL_SIGNATURE,
  UNIXNU_MENU_PLUGIN_PROTOCOL_VERSION,
  L"Boot Android (ZUXOS)",
  PluginBootAndroidRun
};

//
// UniXNU Tools Plugin 2: Stage 0 handoff telemetry & SDAM2 boot-guard reset.
//
STATIC
EFI_STATUS
EFIAPI
PluginStage0InfoRun (
  IN UNIXNU_MENU_PLUGIN_PROTOCOL     *This,
  IN EFI_GRAPHICS_OUTPUT_PROTOCOL    *Gop,
  IN CONST UNIXNU_PLUGIN_RECT        *Content,
  IN UNIXNU_MENU_PLUGIN_DRAW_STATUS  DrawStatus
  )
{
  CHAR16                 Line0[128];
  CHAR16                 Line1[128];
  struct stage0_sdam_io  Io;
  stage0_u8              CurStage  = 0U;
  stage0_u8              PrevStage = 0U;
  EFI_INPUT_KEY          Key;
  UINTN                  Index;

  (VOID)Gop;
  (VOID)Content;

  if (mBridge.SpmiReady) {
    BridgeMakeSdamIo (&Io);
    (VOID)stage0_sdam_stage_read (&Io, BALDUR_SDAM_STAGE_OFFSET, &CurStage, &PrevStage);
  }

  UnicodeSPrint (
    Line0,
    sizeof (Line0),
    L"Stage0 valid=%u flags=0x%x tgt=%u keys=0x%x stage=0x%02x/0x%02x",
    mBridge.HandoffValid ? 1U : 0U,
    mBridge.Handoff.flags,
    mBridge.Handoff.target,
    mBridge.Handoff.keys,
    CurStage,
    PrevStage
    );
  UnicodeSPrint (
    Line1,
    sizeof (Line1),
    L"Enter: clear SDAM2 boot guard    Any other key: back"
    );

  if (DrawStatus != NULL) {
    DrawStatus (This, 0, Line0);
    DrawStatus (This, 1, Line1);
  }

  if ((gST != NULL) && (gST->ConIn != NULL) && (gST->ConIn->WaitForKey != NULL)) {
    gBS->WaitForEvent (1, &gST->ConIn->WaitForKey, &Index);
    if (!EFI_ERROR (gST->ConIn->ReadKeyStroke (gST->ConIn, &Key)) &&
        ((Key.UnicodeChar == CHAR_CARRIAGE_RETURN) || (Key.UnicodeChar == CHAR_LINEFEED)))
    {
      EFI_STATUS  Status = BaldurBridgeClearGuard (&mBridge);

      if (DrawStatus != NULL) {
        DrawStatus (This, 0, EFI_ERROR (Status) ? L"Guard clear failed" : L"SDAM2 boot guard cleared");
      }

      MicroSecondDelay (800000U);
    }
  }

  return EFI_SUCCESS;
}

STATIC UNIXNU_MENU_PLUGIN_PROTOCOL  mStage0InfoPlugin = {
  UNIXNU_MENU_PLUGIN_PROTOCOL_SIGNATURE,
  UNIXNU_MENU_PLUGIN_PROTOCOL_VERSION,
  L"Stage 0 Info & Reset Guard",
  PluginStage0InfoRun
};

EFI_STATUS
EFIAPI
BaldurBootBridgeDxeEntry (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  EFI_STATUS             Status;
  EFI_HANDLE             BridgeHandle = NULL;
  EFI_HANDLE             Plugin1      = NULL;
  EFI_HANDLE             Plugin2      = NULL;
  struct stage0_sdam_io  Io;

  (VOID)ImageHandle;
  (VOID)SystemTable;

  ZeroMem (&mBridge, sizeof (mBridge));
  mBridge.Revision       = BALDUR_BOOT_BRIDGE_PROTOCOL_REVISION;
  mBridge.SdamRead8      = BaldurBridgeSdamRead8;
  mBridge.SdamWrite8     = BaldurBridgeSdamWrite8;
  mBridge.RebootToTarget = BaldurBridgeRebootToTarget;
  mBridge.ClearGuard     = BaldurBridgeClearGuard;

  //
  // Consume and magic-clear the 64-byte Stage 0 -> UEFI record at 0xC68FF040.
  //
  if (stage0_handoff_consume ((volatile void *)(UINTN)BALDUR_STAGE0_MAILBOX_BASE, &mBridge.Handoff) != 0) {
    mBridge.HandoffValid = TRUE;
    mBridge.ForceMenu    = ((mBridge.Handoff.flags & STAGE0_HF_FORCE_MENU) != 0U) ||
                           (mBridge.Handoff.target == STAGE0_ID_MENU);
    DEBUG ((
      DEBUG_INFO,
      "BALDUR-BRIDGE: Stage 0 handoff consumed: flags=0x%x req=%u target=%u keys=0x%x mode=%u force_menu=%d\n",
      mBridge.Handoff.flags,
      mBridge.Handoff.request_target,
      mBridge.Handoff.target,
      mBridge.Handoff.keys,
      mBridge.Handoff.boot_mode,
      mBridge.ForceMenu ? 1 : 0
      ));
  } else {
    DEBUG ((DEBUG_INFO, "BALDUR-BRIDGE: no valid Stage 0 handoff at 0x%lx\n",
            BALDUR_STAGE0_MAILBOX_BASE + STAGE0_HANDOFF_OFFSET));
  }

  //
  // Probe verified SM8850P SPMI v8 SDAM2 and mark UEFI stage (0xB2) at 0x70.
  //
  mBridge.SpmiReady = BridgeSpmiInitSdam ();
  if (mBridge.SpmiReady) {
    BridgeMakeSdamIo (&Io);
    if (stage0_sdam_stage_write (&Io, BALDUR_SDAM_STAGE_OFFSET, STAGE0_BOOT_STAGE_UEFI) == 0) {
      DEBUG ((DEBUG_INFO, "BALDUR-BRIDGE: SDAM2 stage marker updated -> UEFI (0xB2)\n"));
    }
  }

  Status = gBS->InstallProtocolInterface (
                  &BridgeHandle,
                  &gBaldurBootBridgeProtocolGuid,
                  EFI_NATIVE_INTERFACE,
                  &mBridge
                  );
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-BRIDGE: protocol install failed: %r\n", Status));
    return Status;
  }

  (VOID)gBS->InstallProtocolInterface (
               &Plugin1,
               &gUniXNUMenuPluginProtocolGuid,
               EFI_NATIVE_INTERFACE,
               &mBootAndroidPlugin
               );
  (VOID)gBS->InstallProtocolInterface (
               &Plugin2,
               &gUniXNUMenuPluginProtocolGuid,
               EFI_NATIVE_INTERFACE,
               &mStage0InfoPlugin
               );

  return EFI_SUCCESS;
}
