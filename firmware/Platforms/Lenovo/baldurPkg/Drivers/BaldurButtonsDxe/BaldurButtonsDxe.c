/** @file
  BaldurButtonsDxe: pure open-source hardware button input driver for the
  Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur, SM8850P).

  No Qualcomm closed-source DXE is involved (no ClockDxe / PmicDxeLa /
  HALIOMMU): the driver only touches the TLMM GPIO block that MemoryMapLib
  already maps (TLMM 0x0F000000, 0x01000000) and, best effort, read-only
  SPMI PON status from PMK8850.

  Volume Up   : TLMM GPIO 101, active low  (0x0F100000 + 101 * 0x1000 + 0x04,
                bit 0 == 0 means pressed).
  Volume Down : PMK8850 PON RESIN  (SPMI PON RT_STS bit 6), when readable.
  Power       : PMK8850 PON KPDPWR (SPMI PON RT_STS bit 7), when readable.

  Single-key fallback (SPMI not available / not trusted):
    short press  (< 1.2 s) -> SCAN_DOWN          ("next menu item")
    long press  (>= 1.2 s) -> CHAR_CARRIAGE_RETURN ("confirm")

  The driver installs EFI_SIMPLE_TEXT_INPUT_PROTOCOL and
  EFI_SIMPLE_TEXT_INPUT_EX_PROTOCOL on a handle with the canonical Qualcomm
  keypad vendor device path (gQcomKeypadDeviceGuid), which is exactly the
  KeypadDevicePath that PlatformBootManagerLib puts into ConIn.  ConPlatform
  then installs gEfiConsoleInDeviceGuid, ConSplitterDxe adds the device to the
  virtual ConIn, and the "[Bds] Connect ConIn failed" warning disappears.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#include <Uefi.h>
#include <Library/BaseLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/DebugLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Protocol/BaldurBootBridge.h>
#include <Protocol/DevicePath.h>
#include <Protocol/SimpleTextIn.h>
#include <Protocol/SimpleTextInEx.h>

//
// TLMM GPIO 101 (Volume Up) -- see docs/M2-CONTRACT.md section 1.
//   GPIO_CFG  at base + 101 * 0x1000 + 0x00
//   GPIO_IN_OUT at base + 101 * 0x1000 + 0x04  (bit 0 = pad level, active low)
//
#define BALDUR_TLMM_BASE          0x0F100000ULL
#define BALDUR_TLMM_STRIDE        0x1000ULL
#define BALDUR_VOLUP_GPIO         101U
#define BALDUR_VOLUP_CFG          (BALDUR_TLMM_BASE + (UINT64)BALDUR_VOLUP_GPIO * BALDUR_TLMM_STRIDE)
#define BALDUR_VOLUP_IO           (BALDUR_VOLUP_CFG + 0x04ULL)

//
// PMK8850 PON over the SM8850 SPMI arbiter (read-only observer EXT_READL
// commands only; no PMIC register is written).  Layout verified against
// upstream/UniXNU-pudding/scripts/pudding_keys.c.
//
#define BALDUR_SPMI_CORE          0x0C400000ULL
#define BALDUR_SPMI_MAP           0x0C403000ULL
#define BALDUR_SPMI_OWNER         0x0C42A000ULL
#define BALDUR_SPMI_OBSERVER      0x0C4C0000ULL   /* EE 0 */
#ifndef BALDUR_SPMI_MAX_APIDS
#define BALDUR_SPMI_MAX_APIDS     8192U
#endif
#define BALDUR_SPMI_PON_PPID      0x013U
#define BALDUR_SPMI_PON_RT        0x10U
#define BALDUR_SPMI_PON_PWR       0x80U
#define BALDUR_SPMI_PON_RESIN     0x40U
#define BALDUR_SPMI_NO_APID       0xFFFFU

//
// Set to 0 to never touch the SPMI arbiter (TLMM GPIO 101 single-key mode
// only).  The probe is defensive: any unexpected value simply falls back.
//
#ifndef BALDUR_BUTTONS_SPMI_PROBE
#define BALDUR_BUTTONS_SPMI_PROBE 1
#endif

//
// Polling / debounce timing (20 ms timer tick).
//
#define BALDUR_TICK_100NS         200000ULL        /* 20 ms */
#define BALDUR_DEBOUNCE_SAMPLES   3U               /* 60 ms of stable level */
#define BALDUR_LONG_PRESS_TICKS   60U              /* 60 * 20 ms = 1.2 s */
#define BALDUR_SPMI_DIVIDER       4U               /* SPMI sampled every 80 ms */

#define BALDUR_KEY_QUEUE_SIZE     32U
#define BALDUR_MAX_KEY_NOTIFY     16U

#pragma pack(1)
typedef struct {
  VENDOR_DEVICE_PATH        Vendor;
  EFI_DEVICE_PATH_PROTOCOL  End;
} BALDUR_KEYPAD_DEVICE_PATH;
#pragma pack()

STATIC BALDUR_KEYPAD_DEVICE_PATH  mKeypadDevicePath = {
  {
    {
      HARDWARE_DEVICE_PATH,
      HW_VENDOR_DP,
      {
        (UINT8)sizeof (VENDOR_DEVICE_PATH),
        (UINT8)(sizeof (VENDOR_DEVICE_PATH) >> 8)
      }
    },
    { 0 }
  },
  {
    END_DEVICE_PATH_TYPE,
    END_ENTIRE_DEVICE_PATH_SUBTYPE,
    { (UINT8)sizeof (EFI_DEVICE_PATH_PROTOCOL), 0 }
  }
};

typedef struct {
  EFI_KEY_DATA             KeyData;
  EFI_KEY_NOTIFY_FUNCTION  NotifyFunction;
  BOOLEAN                  InUse;
} BALDUR_KEY_NOTIFY_ENTRY;

STATIC EFI_SIMPLE_TEXT_INPUT_PROTOCOL     mSimpleTextIn;
STATIC EFI_SIMPLE_TEXT_INPUT_EX_PROTOCOL  mSimpleTextInEx;
STATIC EFI_EVENT                          mTimerEvent;
STATIC EFI_EVENT                          mWaitForKeyEvent;
STATIC EFI_EVENT                          mWaitForKeyExEvent;

STATIC EFI_KEY_DATA         mKeyQueue[BALDUR_KEY_QUEUE_SIZE];
STATIC UINT32               mKeyHead;
STATIC UINT32               mKeyTail;
STATIC UINT32               mKeyCount;
STATIC BALDUR_KEY_NOTIFY_ENTRY  mNotify[BALDUR_MAX_KEY_NOTIFY];

STATIC UINT32   mTickCount;
STATIC BOOLEAN  mStablePressed;
STATIC UINT32   mDebounceCount;
STATIC UINT32   mPressTick;
STATIC BOOLEAN  mLongFired;
STATIC BOOLEAN  mSingleKeyMode = TRUE;

STATIC BOOLEAN  mSpmiReady;
STATIC UINT16   mPonApid = BALDUR_SPMI_NO_APID;
STATIC BOOLEAN  mPrevResin;
STATIC BOOLEAN  mPrevPwr;
STATIC BOOLEAN  mPendingForceMenuEsc;

STATIC
UINT32
BaldurMmioRead32 (
  IN UINT64  Address
  )
{
  return *(volatile UINT32 *)(UINTN)Address;
}

STATIC
VOID
BaldurMmioWrite32 (
  IN UINT64  Address,
  IN UINT32  Value
  )
{
  *(volatile UINT32 *)(UINTN)Address = Value;
  __asm__ volatile ("dsb sy" ::: "memory");
}

//
// Single byte SPMI observer EXT_READL read (command register only, never a
// PMIC data write).  Returns TRUE when the value was decoded.
//
STATIC
BOOLEAN
BaldurSpmiRead (
  IN  UINT16  Apid,
  IN  UINT8   Reg,
  OUT UINT8   *Value
  )
{
  UINT64  Observer = BALDUR_SPMI_OBSERVER + (UINT64)Apid * 0x20ULL;
  UINT32  Status;
  UINTN   Index;

  if (Apid == BALDUR_SPMI_NO_APID) {
    return FALSE;
  }

  BaldurMmioWrite32 (Observer, (1U << 27) | ((UINT32)Reg << 4));

  for (Index = 0; Index < 20000; Index++) {
    Status = BaldurMmioRead32 (Observer + 0x08);
    if ((Status & 1) != 0) {
      if ((Status & 0x0E) != 0) {
        return FALSE;
      }

      *Value = (UINT8)BaldurMmioRead32 (Observer + 0x18);
      return TRUE;
    }
  }

  return FALSE;
}

STATIC
BOOLEAN
BaldurSpmiInit (
  VOID
  )
{
  UINT32  Version;
  UINT32  Count;
  UINT32  Index;
  UINT32  Map;
  UINT32  Owner;
  UINT16  Found = BALDUR_SPMI_NO_APID;
  UINT8   Rt;

  Version = BaldurMmioRead32 (BALDUR_SPMI_CORE);
  Count   = BaldurMmioRead32 (BALDUR_SPMI_CORE + 4) & 0x1FFFU;

  DEBUG ((DEBUG_INFO, "BALDUR-BUTTONS: SPMI ver=0x%x apids=%u\n", Version, Count));

  if ((Version < 0x70000000U) || (Count == 0) || (Count > BALDUR_SPMI_MAX_APIDS)) {
    return FALSE;
  }

  for (Index = 0; Index < Count; Index++) {
    Map = BaldurMmioRead32 (BALDUR_SPMI_MAP + (UINT64)Index * 4);
    if ((Map == 0) || ((Map & 0x1FFFU) != BALDUR_SPMI_PON_PPID)) {
      continue;
    }

    Owner = BaldurMmioRead32 (BALDUR_SPMI_OWNER + (UINT64)Index * 4) & 7U;
    if ((Found == BALDUR_SPMI_NO_APID) || (Owner == 0)) {
      Found = (UINT16)Index;
    }
  }

  if (Found == BALDUR_SPMI_NO_APID) {
    DEBUG ((DEBUG_INFO, "BALDUR-BUTTONS: no PON APID (ppid 0x%x)\n", BALDUR_SPMI_PON_PPID));
    return FALSE;
  }

  if (!BaldurSpmiRead (Found, BALDUR_SPMI_PON_RT, &Rt)) {
    DEBUG ((DEBUG_INFO, "BALDUR-BUTTONS: PON APID %u not readable\n", Found));
    return FALSE;
  }

  mPonApid = Found;
  DEBUG ((DEBUG_INFO, "BALDUR-BUTTONS: PON APID %u RT_STS=0x%02x\n", Found, Rt));
  return TRUE;
}

//
// Best effort: make sure GPIO 101 is a plain GPIO input with pull-up.  The
// pad is the Volume Up key; a stray write here cannot hurt anything else.
//
STATIC
VOID
BaldurVolUpGpioInit (
  VOID
  )
{
  UINT32  Cfg;
  UINT32  Io;

  Cfg = BaldurMmioRead32 (BALDUR_VOLUP_CFG);
  Io  = BaldurMmioRead32 (BALDUR_VOLUP_IO);
  DEBUG ((DEBUG_INFO, "BALDUR-BUTTONS: gpio101 cfg=0x%08x io=0x%08x\n", Cfg, Io));

  if (((Cfg & 0x3CU) != 0) || ((Cfg & 0x200U) != 0)) {
    //
    // FUNC_SEL != 0 or output enable set: switch to GPIO function, input
    // enable (bit 6), pull-up (bits 1:0 = 3), no output.
    //
    Cfg &= ~(0x3CU | 0x200U | (1U << 7));
    Cfg |= (1U << 6) | 0x3U;
    BaldurMmioWrite32 (BALDUR_VOLUP_CFG, Cfg);
    DEBUG ((DEBUG_INFO, "BALDUR-BUTTONS: gpio101 reconfigured cfg=0x%08x\n", Cfg));
  }
}

STATIC
VOID
BaldurNotifyKey (
  IN EFI_KEY_DATA  *KeyData
  )
{
  UINT32  Index;

  for (Index = 0; Index < BALDUR_MAX_KEY_NOTIFY; Index++) {
    if (!mNotify[Index].InUse) {
      continue;
    }

    if ((mNotify[Index].KeyData.Key.ScanCode == KeyData->Key.ScanCode) &&
        (mNotify[Index].KeyData.Key.UnicodeChar == KeyData->Key.UnicodeChar))
    {
      mNotify[Index].NotifyFunction (KeyData);
    }
  }
}

STATIC
VOID
BaldurEnqueueKey (
  IN UINT16  ScanCode,
  IN CHAR16  UnicodeChar
  )
{
  EFI_KEY_DATA  KeyData;

  if (mKeyCount >= BALDUR_KEY_QUEUE_SIZE) {
    return;  /* queue full: drop the newest keystroke */
  }

  ZeroMem (&KeyData, sizeof (KeyData));
  KeyData.Key.ScanCode            = ScanCode;
  KeyData.Key.UnicodeChar         = UnicodeChar;
  KeyData.KeyState.KeyShiftState  = EFI_SHIFT_STATE_VALID;
  KeyData.KeyState.KeyToggleState = 0;

  mKeyQueue[mKeyTail] = KeyData;
  mKeyTail            = (mKeyTail + 1) % BALDUR_KEY_QUEUE_SIZE;
  mKeyCount++;

  BaldurNotifyKey (&KeyData);

  if (mWaitForKeyEvent != NULL) {
    gBS->SignalEvent (mWaitForKeyEvent);
  }

  if (mWaitForKeyExEvent != NULL) {
    gBS->SignalEvent (mWaitForKeyExEvent);
  }
}

STATIC
VOID
EFIAPI
BaldurWaitForKey (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  if ((mKeyCount != 0) || mPendingForceMenuEsc) {
    gBS->SignalEvent (Event);
  }
}

STATIC
VOID
EFIAPI
BaldurWaitForKeyEx (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  if ((mKeyCount != 0) || mPendingForceMenuEsc) {
    gBS->SignalEvent (Event);
  }
}

STATIC
VOID
EFIAPI
BaldurButtonsTick (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  UINT32   Io;
  BOOLEAN  Raw;

  mTickCount++;

  //
  // Volume Up on TLMM GPIO 101, active low.
  //
  Io  = BaldurMmioRead32 (BALDUR_VOLUP_IO);
  Raw = ((Io & 1U) == 0);

  if (Raw != mStablePressed) {
    mDebounceCount++;
    if (mDebounceCount >= BALDUR_DEBOUNCE_SAMPLES) {
      mDebounceCount = 0;

      if (Raw) {
        /* Debounced press edge */
        mStablePressed = TRUE;
        mPressTick     = mTickCount;
        mLongFired     = FALSE;

        if (!mSingleKeyMode) {
          BaldurEnqueueKey (SCAN_UP, 0);
        }
      } else {
        /* Debounced release edge */
        mStablePressed = FALSE;

        if (mSingleKeyMode && !mLongFired) {
          BaldurEnqueueKey (SCAN_DOWN, 0);
        }
      }
    }
  } else {
    mDebounceCount = 0;
  }

  //
  // Single-key long press: confirm (CHAR_CARRIAGE_RETURN) once 1.2 s passed.
  //
  if (mSingleKeyMode && mStablePressed && !mLongFired) {
    if ((mTickCount - mPressTick) >= BALDUR_LONG_PRESS_TICKS) {
      mLongFired = TRUE;
      BaldurEnqueueKey (0, CHAR_CARRIAGE_RETURN);
    }
  }

  //
  // Optional PMK8850 PON: RESIN = Volume Down, KPDPWR = Power.
  //
  if (mSpmiReady && ((mTickCount % BALDUR_SPMI_DIVIDER) == 0)) {
    UINT8    Rt;
    BOOLEAN  Pwr;
    BOOLEAN  Resin;

    if (BaldurSpmiRead (mPonApid, BALDUR_SPMI_PON_RT, &Rt)) {
      Pwr   = ((Rt & BALDUR_SPMI_PON_PWR) != 0);
      Resin = ((Rt & BALDUR_SPMI_PON_RESIN) != 0);

      if (!mSingleKeyMode) {
        if (Pwr && !mPrevPwr) {
          BaldurEnqueueKey (0, CHAR_CARRIAGE_RETURN);
        }

        if (Resin && !mPrevResin) {
          BaldurEnqueueKey (SCAN_DOWN, 0);
        }
      }

      mPrevPwr   = Pwr;
      mPrevResin = Resin;
    }
  }
}

STATIC
EFI_STATUS
EFIAPI
BaldurTextInReset (
  IN EFI_SIMPLE_TEXT_INPUT_PROTOCOL  *This,
  IN BOOLEAN                         ExtendedVerification
  )
{
  mKeyHead       = 0;
  mKeyTail       = 0;
  mKeyCount      = 0;
  mStablePressed = FALSE;
  mDebounceCount = 0;
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
BaldurTextInReadKeyStroke (
  IN  EFI_SIMPLE_TEXT_INPUT_PROTOCOL  *This,
  OUT EFI_INPUT_KEY                   *Key
  )
{
  if (Key == NULL) {
    return EFI_INVALID_PARAMETER;
  }

  if (mPendingForceMenuEsc) {
    mPendingForceMenuEsc = FALSE;
    Key->ScanCode        = SCAN_ESC;
    Key->UnicodeChar     = 0;
    return EFI_SUCCESS;
  }

  if (mKeyCount == 0) {
    return EFI_NOT_READY;
  }

  Key->ScanCode    = mKeyQueue[mKeyHead].Key.ScanCode;
  Key->UnicodeChar = mKeyQueue[mKeyHead].Key.UnicodeChar;

  mKeyHead  = (mKeyHead + 1) % BALDUR_KEY_QUEUE_SIZE;
  mKeyCount--;

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
BaldurTextInResetEx (
  IN EFI_SIMPLE_TEXT_INPUT_EX_PROTOCOL  *This,
  IN BOOLEAN                            ExtendedVerification
  )
{
  mKeyHead       = 0;
  mKeyTail       = 0;
  mKeyCount      = 0;
  mStablePressed = FALSE;
  mDebounceCount = 0;
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
BaldurTextInReadKeyStrokeEx (
  IN  EFI_SIMPLE_TEXT_INPUT_EX_PROTOCOL  *This,
  OUT EFI_KEY_DATA                       *KeyData
  )
{
  if (KeyData == NULL) {
    return EFI_INVALID_PARAMETER;
  }

  if (mPendingForceMenuEsc) {
    mPendingForceMenuEsc = FALSE;
    ZeroMem (KeyData, sizeof (EFI_KEY_DATA));
    KeyData->Key.ScanCode            = SCAN_ESC;
    KeyData->Key.UnicodeChar         = 0;
    KeyData->KeyState.KeyShiftState  = EFI_SHIFT_STATE_VALID;
    KeyData->KeyState.KeyToggleState = 0;
    return EFI_SUCCESS;
  }

  if (mKeyCount == 0) {
    return EFI_NOT_READY;
  }

  CopyMem (KeyData, &mKeyQueue[mKeyHead], sizeof (EFI_KEY_DATA));

  mKeyHead  = (mKeyHead + 1) % BALDUR_KEY_QUEUE_SIZE;
  mKeyCount--;

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
BaldurTextInSetState (
  IN EFI_SIMPLE_TEXT_INPUT_EX_PROTOCOL  *This,
  IN UINT8                              *KeyToggleState
  )
{
  if (KeyToggleState == NULL) {
    return EFI_INVALID_PARAMETER;
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
BaldurTextInRegisterKeyNotify (
  IN  EFI_SIMPLE_TEXT_INPUT_EX_PROTOCOL  *This,
  IN  EFI_KEY_DATA                       *KeyData,
  IN  EFI_KEY_NOTIFY_FUNCTION             KeyNotificationFunction,
  OUT VOID                               **NotifyHandle
  )
{
  UINT32  Index;

  if ((KeyData == NULL) || (KeyNotificationFunction == NULL) || (NotifyHandle == NULL)) {
    return EFI_INVALID_PARAMETER;
  }

  for (Index = 0; Index < BALDUR_MAX_KEY_NOTIFY; Index++) {
    if (!mNotify[Index].InUse) {
      CopyMem (&mNotify[Index].KeyData, KeyData, sizeof (EFI_KEY_DATA));
      mNotify[Index].NotifyFunction = KeyNotificationFunction;
      mNotify[Index].InUse          = TRUE;
      *NotifyHandle                 = &mNotify[Index];
      return EFI_SUCCESS;
    }
  }

  return EFI_OUT_OF_RESOURCES;
}

STATIC
EFI_STATUS
EFIAPI
BaldurTextInUnregisterKeyNotify (
  IN EFI_SIMPLE_TEXT_INPUT_EX_PROTOCOL  *This,
  IN VOID                               *NotificationHandle
  )
{
  UINT32  Index;

  for (Index = 0; Index < BALDUR_MAX_KEY_NOTIFY; Index++) {
    if (mNotify[Index].InUse && (&mNotify[Index] == NotificationHandle)) {
      ZeroMem (&mNotify[Index], sizeof (mNotify[Index]));
      return EFI_SUCCESS;
    }
  }

  return EFI_INVALID_PARAMETER;
}

EFI_STATUS
EFIAPI
BaldurButtonsDxeEntry (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  EFI_STATUS  Status;
  EFI_HANDLE  Handle;

  Handle = NULL;

  //
  // Device path: the canonical Qualcomm keypad vendor device path that
  // PlatformBootManagerLib writes into ConIn (BootDevices.h KeypadDevicePath).
  //
  CopyMem (&mKeypadDevicePath.Vendor.Guid, &gQcomKeypadDeviceGuid, sizeof (EFI_GUID));

  ZeroMem (&mSimpleTextIn, sizeof (mSimpleTextIn));
  mSimpleTextIn.Reset         = BaldurTextInReset;
  mSimpleTextIn.ReadKeyStroke = BaldurTextInReadKeyStroke;

  ZeroMem (&mSimpleTextInEx, sizeof (mSimpleTextInEx));
  mSimpleTextInEx.Reset               = BaldurTextInResetEx;
  mSimpleTextInEx.ReadKeyStrokeEx     = BaldurTextInReadKeyStrokeEx;
  mSimpleTextInEx.SetState            = BaldurTextInSetState;
  mSimpleTextInEx.RegisterKeyNotify   = BaldurTextInRegisterKeyNotify;
  mSimpleTextInEx.UnregisterKeyNotify = BaldurTextInUnregisterKeyNotify;

  Status = gBS->CreateEvent (EVT_NOTIFY_WAIT, TPL_NOTIFY, BaldurWaitForKey, NULL, &mWaitForKeyEvent);
  if (EFI_ERROR (Status)) {
    mWaitForKeyEvent = NULL;
    return Status;
  }

  mSimpleTextIn.WaitForKey = mWaitForKeyEvent;

  Status = gBS->CreateEvent (EVT_NOTIFY_WAIT, TPL_NOTIFY, BaldurWaitForKeyEx, NULL, &mWaitForKeyExEvent);
  if (EFI_ERROR (Status)) {
    mWaitForKeyExEvent = NULL;
    return Status;
  }

  mSimpleTextInEx.WaitForKeyEx = mWaitForKeyExEvent;

  BaldurVolUpGpioInit ();

#if BALDUR_BUTTONS_SPMI_PROBE
  mSpmiReady = BaldurSpmiInit ();
#endif

  mSingleKeyMode = !mSpmiReady;
  DEBUG ((DEBUG_INFO, "BALDUR-BUTTONS: ready, %s mode\n",
          mSingleKeyMode ? "single-key (GPIO101 short=DOWN long=ENTER)" : "3-key (Vol+/Vol-/Power)"));

  {
    BALDUR_BOOT_BRIDGE_PROTOCOL  *Bridge = NULL;

    if (!EFI_ERROR (gBS->LocateProtocol (&gBaldurBootBridgeProtocolGuid, NULL, (VOID **)&Bridge)) &&
        (Bridge != NULL) &&
        Bridge->ForceMenu)
    {
      mPendingForceMenuEsc = TRUE;
      DEBUG ((DEBUG_INFO, "BALDUR-BUTTONS: Stage 0 ForceMenu active; arming synthetic SCAN_ESC\n"));
    }
  }

  Status = gBS->CreateEvent (EVT_TIMER | EVT_NOTIFY_SIGNAL, TPL_CALLBACK, BaldurButtonsTick, NULL, &mTimerEvent);
  if (EFI_ERROR (Status)) {
    mTimerEvent = NULL;
    return Status;
  }

  Status = gBS->SetTimer (mTimerEvent, TimerPeriodic, BALDUR_TICK_100NS);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Status = gBS->InstallMultipleProtocolInterfaces (
                  &Handle,
                  &gEfiSimpleTextInProtocolGuid,
                  &mSimpleTextIn,
                  &gEfiSimpleTextInputExProtocolGuid,
                  &mSimpleTextInEx,
                  &gEfiDevicePathProtocolGuid,
                  &mKeypadDevicePath,
                  NULL
                  );
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-BUTTONS: InstallMultipleProtocolInterfaces failed: %r\n", Status));
    return Status;
  }

  DEBUG ((DEBUG_INFO, "BALDUR-BUTTONS: simple text input protocols installed\n"));
  return EFI_SUCCESS;
}
