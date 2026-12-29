/** @file
  Pure open-source, read-only UFSHCI legacy UTRL transport for TB323FU (SM8850P).

  - Read-only GCC clock verification (zero GCC writes).
  - Read-only SMMUv2/v500 SID 0x60 identity DMA verification ported from
    package/BaldurUfs/BaldurUfsIdentity.h (zero SMMU writes).
  - Legacy UTRL takeover (refuses MCQ), SM8850P Hibern8 exit, NOP OUT,
    bCurrentPowerMode check + START STOP UNIT wake on LU 0xD0, LUN 0 readiness
    + READ CAPACITY, and strictly read-only SCSI READ(10).
  - Clean ExitBootServices quiesce leaving UTRLRSR=0, UTRLDBR=0, UTMRLDBR=0,
    HCE=1, HCS[3:0]=0xF for macOS BaldurUfs kext handoff.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#include <Uefi.h>
#include <Library/BaseLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/CacheMaintenanceLib.h>
#include <Library/DebugLib.h>
#include <Library/TimerLib.h>
#include <Library/UefiBootServicesTableLib.h>

#include "UfsHw.h"

#define UFS_BUSY_RETRIES       20U
#define UFS_TUR_RETRIES        20U
#define UFS_CMD_TIMEOUT_US     5000000U   /* 5 s for SCSI READ(10) */
#define UFS_CTRL_TIMEOUT_US    200000U    /* 200 ms for NOP / Query / TUR */
#define UFS_WAKE_TIMEOUT_US    500000U    /* 500 ms for START STOP UNIT */

STATIC
UINT32
UfsMmioRead32 (
  IN UINT64  Base,
  IN UINT32  Offset
  )
{
  UINT32  Value;
  UINT64  Addr = Base + (UINT64)Offset;

  //
  // Explicit fixed-address LDR (matching NativeUfs.cpp: prevents post-index
  // addressing aborts on SM8850P SMMU configuration space).
  //
  __asm__ volatile ("ldr %w0, [%1]" : "=r" (Value) : "r" (Addr) : "memory");
  return Value;
}

STATIC
VOID
UfsMmioWrite32 (
  IN UINT64  Base,
  IN UINT32  Offset,
  IN UINT32  Value
  )
{
  *(volatile UINT32 *)(UINTN)(Base + (UINT64)Offset) = Value;
  __asm__ volatile ("dsb sy" ::: "memory");
}

STATIC
VOID
PutBe32 (
  OUT UINT8   *Dst,
  IN  UINT32  Value
  )
{
  Dst[0] = (UINT8)(Value >> 24);
  Dst[1] = (UINT8)(Value >> 16);
  Dst[2] = (UINT8)(Value >> 8);
  Dst[3] = (UINT8)Value;
}

STATIC
UINT32
GetBe32 (
  IN CONST UINT8  *Src
  )
{
  return ((UINT32)Src[0] << 24) |
         ((UINT32)Src[1] << 16) |
         ((UINT32)Src[2] << 8)  |
         (UINT32)Src[3];
}

STATIC
UINT64
GetBe64 (
  IN CONST UINT8  *Src
  )
{
  return ((UINT64)GetBe32 (Src) << 32) | (UINT64)GetBe32 (Src + 4);
}

STATIC
BOOLEAN
UfsBranchOn (
  IN UINT32  Value
  )
{
  //
  // HW-controlled branches (bit 1) can report CLK_OFF (bit 31) while idle and
  // wake automatically on access (verified on TB323FU SM8850P GCC).
  //
  return ((Value & 3U) != 0U) && (((Value & 0x80000000U) == 0U) || ((Value & 2U) != 0U));
}

STATIC
EFI_STATUS
UfsVerifyGccClocks (
  VOID
  )
{
  UINT32  Gdsc;
  UINT32  Axi;
  UINT32  Ahb;
  UINT32  Aggre;

  Gdsc  = UfsMmioRead32 (BALDUR_GCC_BASE, BALDUR_GCC_UFS_PHY_GDSCR);
  Axi   = UfsMmioRead32 (BALDUR_GCC_BASE, BALDUR_GCC_UFS_PHY_AXI_ENABLE);
  Ahb   = UfsMmioRead32 (BALDUR_GCC_BASE, BALDUR_GCC_UFS_PHY_AHB_ENABLE);
  Aggre = UfsMmioRead32 (BALDUR_GCC_BASE, BALDUR_GCC_AGGRE_UFS_AXI_ENABLE);

  DEBUG ((
    DEBUG_INFO,
    "BALDUR-UFS: GCC gdsc=0x%08x axi=0x%08x ahb=0x%08x aggre=0x%08x\n",
    Gdsc,
    Axi,
    Ahb,
    Aggre
    ));

  if (((Gdsc & 0x80000000U) == 0U) || !UfsBranchOn (Axi) || !UfsBranchOn (Ahb) || !UfsBranchOn (Aggre)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: UFS bus clocks or GDSC are off\n"));
    return EFI_NOT_READY;
  }

  return EFI_SUCCESS;
}

//
// Read-only validation of inherited SMMUv2/v500 identity DMA for SID 0x60.
// Ported directly from package/BaldurUfs/BaldurUfsIdentity.h. ZERO SMMU writes.
//
STATIC
EFI_STATUS
UfsVerifySmmuIdentity (
  IN UINT16  Sid,
  IN UINT64  DmaBase,
  IN UINT64  DmaBytes
  )
{
  STATIC CONST UINT32  Widths[6] = { 32U, 36U, 40U, 42U, 44U, 48U };
  UINT32               Cr0;
  UINT32               Id0;
  UINT32               Id1;
  UINT32               Id2;
  UINT32               Streams;
  UINT32               Banks;
  UINT32               Stage2;
  UINT32               Pages;
  UINT32               Ias;
  UINT32               Oas;
  UINT32               Matches;
  UINT32               Slot;
  UINT32               SmrMatch;
  UINT32               Index;
  UINT32               S2cr;
  UINT32               Type;
  UINT32               Bank;
  UINT32               Cbar;
  UINT32               Cba2r;
  UINT32               Sctlr;

  Cr0 = UfsMmioRead32 (BALDUR_SMMU_BASE, 0x00U);
  Id0 = UfsMmioRead32 (BALDUR_SMMU_BASE, 0x20U);
  Id1 = UfsMmioRead32 (BALDUR_SMMU_BASE, 0x24U);
  Id2 = UfsMmioRead32 (BALDUR_SMMU_BASE, 0x28U);

  Streams = Id0 & 0xFFU;
  Banks   = Id1 & 0xFFU;
  Stage2  = (Id1 >> 16) & 0xFFU;
  Pages   = 1U << (((Id1 >> 28) & 7U) + 1U);

  if (((Cr0 & 9U) != 0U) ||
      ((Id0 & 0x48000000U) != 0x48000000U) ||
      ((Id2 & 0x1000U) == 0U) ||
      ((Id1 & 0x80000000U) != 0U) ||
      (Streams == 0U) || (Streams > 255U) ||
      (Banks == 0U) || (Banks > Pages) || (Stage2 > Banks) ||
      (Pages * 8192U > BALDUR_SMMU_SIZE) ||
      ((Pages + Banks) * 4096U > BALDUR_SMMU_SIZE))
  {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: SMMU global check failed cr0=0x%x id0=0x%x id1=0x%x id2=0x%x\n", Cr0, Id0, Id1, Id2));
    return EFI_ACCESS_DENIED;
  }

  Ias = Id2 & 15U;
  Oas = (Id2 >> 4) & 15U;
  if ((Ias > 5U) || (Oas > 5U) ||
      (DmaBase == 0ULL) || (DmaBytes == 0ULL) ||
      (DmaBase + DmaBytes < DmaBase) ||
      ((DmaBase + DmaBytes) > (1ULL << Widths[Ias])) ||
      ((DmaBase + DmaBytes) > (1ULL << Widths[Oas])))
  {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: DMA range 0x%lx+0x%lx outside SMMU IAS/OAS\n", DmaBase, DmaBytes));
    return EFI_ACCESS_DENIED;
  }

  Matches  = 0U;
  Slot     = 0U;
  SmrMatch = 0U;
  for (Index = 0U; Index < Streams; Index++) {
    UINT32  Smr  = UfsMmioRead32 (BALDUR_SMMU_BASE, 0x800U + 4U * Index);
    UINT32  Mask;

    if ((Smr & 0x80000000U) == 0U) {
      continue;
    }

    Mask = (Smr >> 16) & 0x7FFFU;
    if ((((Smr ^ (UINT32)Sid) & 0xFFFFU) & ~Mask) != 0U) {
      continue;
    }

    Matches++;
    Slot     = Index;
    SmrMatch = Smr;
  }

  if ((Matches != 1U) || ((SmrMatch & 0xFFFFU) != (UINT32)Sid) || (((SmrMatch >> 16) & 0x7FFFU) != 0U)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: SMMU SID 0x%x match invalid (matches=%u smr=0x%x)\n", Sid, Matches, SmrMatch));
    return EFI_ACCESS_DENIED;
  }

  S2cr = UfsMmioRead32 (BALDUR_SMMU_BASE, 0xC00U + 4U * Slot);
  Type = (S2cr >> 16) & 3U;
  if (Type == 1U) {
    DEBUG ((DEBUG_INFO, "BALDUR-UFS: SMMU SID 0x%x slot=%u S2CR bypass verified\n", Sid, Slot));
    return EFI_SUCCESS;
  }

  if (Type != 0U) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: SMMU SID 0x%x unexpected S2CR type=%u\n", Sid, Type));
    return EFI_ACCESS_DENIED;
  }

  Bank = S2cr & 0xFFU;
  if ((Bank >= Banks) || (Bank < Stage2)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: SMMU SID 0x%x invalid bank=%u\n", Sid, Bank));
    return EFI_ACCESS_DENIED;
  }

  Cbar  = UfsMmioRead32 (BALDUR_SMMU_BASE, 0x1000U + 4U * Bank);
  Cba2r = UfsMmioRead32 (BALDUR_SMMU_BASE, 0x1800U + 4U * Bank);
  Sctlr = UfsMmioRead32 (BALDUR_SMMU_BASE, (Pages + Bank) * 4096U);

  if ((((Cbar >> 16) & 3U) != 1U) || ((Cba2r & 1U) == 0U) || ((Sctlr & 1U) != 0U)) {
    DEBUG ((
      DEBUG_ERROR,
      "BALDUR-UFS: SMMU SID 0x%x bank=%u not VA64 identity bypass (cbar=0x%x cba2r=0x%x sctlr=0x%x)\n",
      Sid,
      Bank,
      Cbar,
      Cba2r,
      Sctlr
      ));
    return EFI_ACCESS_DENIED;
  }

  DEBUG ((
    DEBUG_INFO,
    "BALDUR-UFS: SMMU SID 0x%x slot=%u bank=%u VA64 identity bypass verified\n",
    Sid,
    Slot,
    Bank
    ));
  return EFI_SUCCESS;
}

STATIC
BOOLEAN
UfsWaitReg (
  IN UINT32  Offset,
  IN UINT32  Mask,
  IN UINT32  Expected,
  IN UINT32  TimeoutUs
  )
{
  UINT32  Elapsed = 0U;

  for (;;) {
    if ((UfsMmioRead32 (BALDUR_UFS_HC_BASE, Offset) & Mask) == Expected) {
      return TRUE;
    }

    if (Elapsed >= TimeoutUs) {
      return FALSE;
    }

    MicroSecondDelay (10U);
    Elapsed += 10U;
  }
}

STATIC
EFI_STATUS
UfsUicCommand (
  IN  UINT32  Command,
  IN  UINT32  Arg1,
  OUT UINT32  *Arg3Out OPTIONAL
  )
{
  UINT32  CompletionMask;
  UINT32  Result;
  UINT32  Status;

  if (!UfsWaitReg (UFS_REG_HCS, UFS_HCS_UCRDY, UFS_HCS_UCRDY, 100000U)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: UIC not ready for cmd 0x%x\n", Command));
    return EFI_TIMEOUT;
  }

  CompletionMask = (Command == UFS_UIC_DME_HIBERNATE_EXIT) ? (UFS_IS_UCCS | UFS_IS_UHXS) : UFS_IS_UCCS;
  UfsMmioWrite32 (BALDUR_UFS_HC_BASE, UFS_REG_IS, CompletionMask);
  UfsMmioWrite32 (BALDUR_UFS_HC_BASE, UFS_REG_UICCMDARG1, Arg1);
  UfsMmioWrite32 (BALDUR_UFS_HC_BASE, UFS_REG_UICCMDARG2, 0U);
  UfsMmioWrite32 (BALDUR_UFS_HC_BASE, UFS_REG_UICCMDARG3, 0U);
  UfsMmioWrite32 (BALDUR_UFS_HC_BASE, UFS_REG_UICCMD, Command);

  if (!UfsWaitReg (UFS_REG_IS, UFS_IS_UCCS, UFS_IS_UCCS, 100000U)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: UIC cmd 0x%x UCCS timeout\n", Command));
    return EFI_TIMEOUT;
  }

  Result = UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_UICCMDARG2) & 0xFFU;
  if ((Result == 0U) && (Command == UFS_UIC_DME_HIBERNATE_EXIT)) {
    Status = UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_IS);
    if ((Status & (UFS_IS_FATAL_MASK | UFS_IS_UE)) == 0U) {
      if (!UfsWaitReg (UFS_REG_IS, UFS_IS_UHXS, UFS_IS_UHXS, 500000U)) {
        DEBUG ((DEBUG_ERROR, "BALDUR-UFS: Hibern8 exit UHXS timeout\n"));
        return EFI_TIMEOUT;
      }
    }
  }

  Status = UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_IS);
  if ((Result != 0U) ||
      ((Status & (UFS_IS_FATAL_MASK | UFS_IS_UE)) != 0U) ||
      ((Command == UFS_UIC_DME_HIBERNATE_EXIT) && (((UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_HCS) >> 8) & 7U) != 1U)))
  {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: UIC cmd 0x%x failed res=0x%x is=0x%x hcs=0x%x\n",
            Command, Result, Status, UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_HCS)));
    return EFI_DEVICE_ERROR;
  }

  if (Arg3Out != NULL) {
    *Arg3Out = UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_UICCMDARG3);
  }

  UfsMmioWrite32 (BALDUR_UFS_HC_BASE, UFS_REG_IS, CompletionMask);
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
UfsWakeLink (
  VOID
  )
{
  EFI_STATUS  Status;
  UINT32      Ahit;
  UINT32      TxState;

  Ahit = UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_AHIT);
  if (Ahit != 0U) {
    UfsMmioWrite32 (BALDUR_UFS_HC_BASE, UFS_REG_AHIT, 0U);
  }

  if (UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_AHIT) != 0U) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: failed to clear AHIT\n"));
    return EFI_DEVICE_ERROR;
  }

  Status = UfsUicCommand (UFS_UIC_DME_GET, UFS_MPHY_TX_FSM_STATE_LANE0, &TxState);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  if (TxState != 1U) {
    DEBUG ((DEBUG_INFO, "BALDUR-UFS: link already awake (TX_FSM=0x%x)\n", TxState));
    return EFI_SUCCESS;
  }

  DEBUG ((DEBUG_INFO, "BALDUR-UFS: link in Hibern8; issuing DME_HIBERNATE_EXIT\n"));
  Status = UfsUicCommand (UFS_UIC_DME_HIBERNATE_EXIT, 0U, NULL);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Status = UfsUicCommand (UFS_UIC_DME_GET, UFS_MPHY_TX_FSM_STATE_LANE0, &TxState);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  if (TxState == 1U) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: link remained in Hibern8\n"));
    return EFI_NOT_READY;
  }

  DEBUG ((DEBUG_INFO, "BALDUR-UFS: Hibern8 exited (TX_FSM=0x%x)\n", TxState));
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
UfsSubmitSlot0 (
  IN OUT BALDUR_UFS_TRANSPORT  *Transport,
  IN     UINT32                Direction,
  IN     UINT32                DataBytes,
  IN     UINT32                TimeoutUs,
  OUT    UINT32                *OcsOut
  )
{
  volatile UINT32  *Utrd;
  UINT8            *Ucd;
  UINT64           UcdPhys;
  UINT64           DataPhys;
  UINT32           *Prdt;
  UINT32           Elapsed;
  UINT32           IsVal;
  UINT32           DbVal;
  UINT32           Ocs;
  UINT32           Index;

  *OcsOut = 0x0FU;

  if (Transport->Poisoned || Transport->Quiesced) {
    return EFI_NOT_READY;
  }

  //
  // Strictly read-only: direction 0 (no data) or 2 (device -> host) only.
  //
  if ((DataBytes > UFS_DMA_DATA_MAX) || ((DataBytes & 3U) != 0U) ||
      ((DataBytes != 0U) ? (Direction != 2U) : (Direction != 0U)))
  {
    return EFI_INVALID_PARAMETER;
  }

  if ((UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_UTRLDBR) & 1U) != 0U) {
    Transport->Poisoned = TRUE;
    return EFI_DEVICE_ERROR;
  }

  if ((UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_IS) & UFS_IS_FATAL_MASK) != 0U) {
    Transport->Poisoned = TRUE;
    return EFI_DEVICE_ERROR;
  }

  Utrd     = (volatile UINT32 *)(Transport->DmaVirt + UFS_DMA_UTRD_OFFSET);
  Ucd      = Transport->DmaVirt + UFS_DMA_UCD_OFFSET;
  UcdPhys  = Transport->DmaPhys + UFS_DMA_UCD_OFFSET;
  DataPhys = Transport->DmaPhys + UFS_DMA_DATA_OFFSET;

  for (Index = 0U; Index < 8U; Index++) {
    Utrd[Index] = 0U;
  }

  //
  // UTRD dword 0: UFS Storage (CT=1 << 28) | DD (direction << 25) | I (BIT24).
  //
  Utrd[0] = 0x10000000U | (Direction << 25) | BIT24;
  Utrd[2] = 0x0FU; /* invalid OCS sentinel */
  Utrd[4] = (UINT32)UcdPhys;
  Utrd[5] = (UINT32)(UcdPhys >> 32);
  Utrd[6] = (512U >> 2) | ((UFS_DMA_RSP_OFFSET >> 2) << 16);
  Utrd[7] = ((DataBytes != 0U) ? 1U : 0U) | ((UFS_DMA_PRDT_OFFSET >> 2) << 16);

  if (DataBytes != 0U) {
    Prdt    = (UINT32 *)(Ucd + UFS_DMA_PRDT_OFFSET);
    Prdt[0] = (UINT32)DataPhys;
    Prdt[1] = (UINT32)(DataPhys >> 32);
    Prdt[2] = 0U;
    Prdt[3] = DataBytes - 1U;
  }

  WriteBackInvalidateDataCacheRange (Transport->DmaVirt + UFS_DMA_UTRD_OFFSET, 64U);
  WriteBackInvalidateDataCacheRange (Ucd, UFS_DMA_PRDT_OFFSET + 64U);
  if (DataBytes != 0U) {
    WriteBackInvalidateDataCacheRange (Transport->DmaVirt + UFS_DMA_DATA_OFFSET, DataBytes);
  }

  UfsMmioWrite32 (BALDUR_UFS_HC_BASE, UFS_REG_IS, UFS_IS_UTRCS);
  UfsMmioWrite32 (BALDUR_UFS_HC_BASE, UFS_REG_UTRLDBR, 1U);

  Elapsed = 0U;
  for (;;) {
    IsVal = UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_IS);
    if ((IsVal & UFS_IS_FATAL_MASK) != 0U) {
      Transport->Poisoned = TRUE;
      DEBUG ((DEBUG_ERROR, "BALDUR-UFS: fatal IS=0x%08x\n", IsVal));
      return EFI_DEVICE_ERROR;
    }

    DbVal = UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_UTRLDBR);
    if ((DbVal & 1U) == 0U) {
      InvalidateDataCacheRange (Transport->DmaVirt + UFS_DMA_UTRD_OFFSET, 64U);
      Ocs = Utrd[2] & 0xFFU;
      if (Ocs != 0x0FU) {
        break;
      }
    }

    if (Elapsed >= TimeoutUs) {
      Transport->Poisoned = TRUE;
      DEBUG ((DEBUG_ERROR, "BALDUR-UFS: command timeout db=0x%x is=0x%x\n", DbVal, IsVal));
      return EFI_TIMEOUT;
    }

    MicroSecondDelay (5U);
    Elapsed += 5U;
  }

  *OcsOut = Ocs;
  InvalidateDataCacheRange (Ucd + UFS_DMA_RSP_OFFSET, 512U);
  if (DataBytes != 0U) {
    InvalidateDataCacheRange (Transport->DmaVirt + UFS_DMA_DATA_OFFSET, DataBytes);
  }

  return (Ocs == 0U) ? EFI_SUCCESS : EFI_DEVICE_ERROR;
}

STATIC
EFI_STATUS
UfsPrepareUcd (
  IN OUT BALDUR_UFS_TRANSPORT  *Transport,
  OUT    UINT8                 **UcdOut,
  OUT    UINT8                 **RspOut
  )
{
  UINT8  *Ucd;

  if ((Transport == NULL) || (Transport->DmaVirt == NULL) ||
      Transport->Poisoned || Transport->Quiesced)
  {
    return EFI_NOT_READY;
  }

  if ((UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_UTRLDBR) & 1U) != 0U) {
    Transport->Poisoned = TRUE;
    return EFI_DEVICE_ERROR;
  }

  if ((UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_IS) & UFS_IS_FATAL_MASK) != 0U) {
    Transport->Poisoned = TRUE;
    return EFI_DEVICE_ERROR;
  }

  Ucd = Transport->DmaVirt + UFS_DMA_UCD_OFFSET;
  ZeroMem (Ucd, UFS_DMA_PRDT_OFFSET + 16U);
  *UcdOut = Ucd;
  *RspOut = Ucd + UFS_DMA_RSP_OFFSET;
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
UfsNopOut (
  IN OUT BALDUR_UFS_TRANSPORT  *Transport
  )
{
  UINT8       *Ucd;
  UINT8       *Rsp;
  UINT32      Ocs;
  EFI_STATUS  Status;

  Status = UfsPrepareUcd (Transport, &Ucd, &Rsp);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Ucd[0] = 0x00U; /* NOP OUT */
  Ucd[3] = 0x01U; /* task tag */

  Status = UfsSubmitSlot0 (Transport, 0U, 0U, UFS_CTRL_TIMEOUT_US, &Ocs);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  if ((Rsp[0] != 0x20U) || (Rsp[3] != 0x01U) || (Rsp[6] != 0U) || (Rsp[7] != 0U)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: NOP IN mismatch type=0x%02x tag=0x%02x resp=0x%02x sts=0x%02x\n",
            Rsp[0], Rsp[3], Rsp[6], Rsp[7]));
    return EFI_DEVICE_ERROR;
  }

  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
UfsReadAttribute (
  IN OUT BALDUR_UFS_TRANSPORT  *Transport,
  IN     UINT8                 Idn,
  OUT    UINT32                *ValueOut
  )
{
  UINT8       *Ucd;
  UINT8       *Rsp;
  UINT32      Ocs;
  EFI_STATUS  Status;

  Status = UfsPrepareUcd (Transport, &Ucd, &Rsp);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Ucd[0]  = 0x16U; /* QUERY REQUEST */
  Ucd[3]  = 0x01U; /* task tag */
  Ucd[5]  = 0x01U; /* standard read request */
  Ucd[12] = 0x03U; /* READ ATTRIBUTE */
  Ucd[13] = Idn;

  Status = UfsSubmitSlot0 (Transport, 0U, 0U, UFS_CTRL_TIMEOUT_US, &Ocs);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  if ((Rsp[0] != 0x36U) || (Rsp[3] != 0x01U) || (Rsp[6] != 0U) ||
      (Rsp[12] != 0x03U) || (Rsp[13] != Idn))
  {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: READ ATTRIBUTE(0x%02x) failed type=0x%02x resp=0x%02x\n",
            Idn, Rsp[0], Rsp[6]));
    return EFI_DEVICE_ERROR;
  }

  *ValueOut = GetBe32 (Rsp + 20);
  return EFI_SUCCESS;
}

STATIC
EFI_STATUS
UfsScsiReadOnly (
  IN OUT BALDUR_UFS_TRANSPORT  *Transport,
  IN     UINT8                 Lun,
  IN     CONST UINT8           *Cdb,
  IN     UINTN                 CdbLen,
  IN     UINT32                DataBytes,
  IN     UINT32                TimeoutUs,
  OUT    UINT16                *ScsiStatusOut
  )
{
  UINT8       *Ucd;
  UINT8       *Rsp;
  UINT32      Ocs;
  UINT16      ScsiStatus;
  EFI_STATUS  Status;
  BOOLEAN     Allowed;

  *ScsiStatusOut = 0xFFFFU;
  if ((Cdb == NULL) || (CdbLen == 0U) || (CdbLen > 16U)) {
    return EFI_INVALID_PARAMETER;
  }

  //
  // Strict read-only opcode whitelist: TUR (0x00), READ CAPACITY(10) (0x25),
  // READ CAPACITY(16) (0x9E/0x10), READ(10) (0x28), and START STOP UNIT
  // power-condition ACTIVE (0x1B, byte4=0x10) to WLU 0xD0.
  //
  Allowed = (Cdb[0] == 0x00U) ||
            (Cdb[0] == 0x25U) ||
            (Cdb[0] == 0x28U) ||
            ((CdbLen == 16U) && (Cdb[0] == 0x9EU) && ((Cdb[1] & 0x1FU) == 0x10U)) ||
            ((Lun == UFS_WLU_DEVICE) && (CdbLen == 6U) && (Cdb[0] == 0x1BU) &&
             (Cdb[1] == 0U) && (Cdb[2] == 0U) && (Cdb[3] == 0U) && (Cdb[4] == 0x10U) && (Cdb[5] == 0U));
  if (!Allowed) {
    return EFI_WRITE_PROTECTED;
  }

  Status = UfsPrepareUcd (Transport, &Ucd, &Rsp);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  Ucd[0] = 0x01U; /* COMMAND UPIU */
  Ucd[1] = (DataBytes != 0U) ? 0x40U : 0x00U; /* R flag for data-in */
  Ucd[2] = Lun;
  Ucd[3] = 0x01U; /* task tag */
  PutBe32 (Ucd + 12, DataBytes);
  CopyMem (Ucd + 16, Cdb, CdbLen);

  Status = UfsSubmitSlot0 (Transport, (DataBytes != 0U) ? 2U : 0U, DataBytes, TimeoutUs, &Ocs);
  if (EFI_ERROR (Status)) {
    return Status;
  }

  if ((Rsp[0] != 0x21U) || (Rsp[2] != Lun) || (Rsp[3] != 0x01U)) {
    Transport->Poisoned = TRUE;
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: SCSI response header mismatch type=0x%02x lun=0x%02x tag=0x%02x\n",
            Rsp[0], Rsp[2], Rsp[3]));
    return EFI_DEVICE_ERROR;
  }

  ScsiStatus     = (UINT16)(((UINT16)Rsp[6] << 8) | Rsp[7]);
  *ScsiStatusOut = ScsiStatus;
  if (ScsiStatus != 0U) {
    return EFI_NOT_READY;
  }

  if (((Rsp[1] & 0x60U) != 0U) || (GetBe32 (Rsp + 12) != 0U)) {
    Transport->Poisoned = TRUE;
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: SCSI residual/overrun flags=0x%02x res=0x%x\n", Rsp[1], GetBe32 (Rsp + 12)));
    return EFI_DEVICE_ERROR;
  }

  return EFI_SUCCESS;
}

EFI_STATUS
BaldurUfsInit (
  OUT BALDUR_UFS_TRANSPORT  *Transport
  )
{
  EFI_STATUS            Status;
  EFI_PHYSICAL_ADDRESS  DmaAddr;
  UINT32                Cap;
  UINT32                Hce;
  UINT32                Hcs;
  UINT32                IsVal;
  UINT32                PowerMode;
  UINT16                ScsiStatus;
  UINT32                Attempt;
  UINT8                 Cdb10[10];
  UINT8                 Cdb16[16];
  UINT8                 Ssu[6] = { 0x1BU, 0U, 0U, 0U, 0x10U, 0U };
  UINT8                 Tur[6] = { 0U, 0U, 0U, 0U, 0U, 0U };
  UINT32                LastLba32;
  UINT32                BlockSize;
  BOOLEAN               QuiesceOk = TRUE;

  ZeroMem (Transport, sizeof (*Transport));

  Status = UfsVerifyGccClocks ();
  if (EFI_ERROR (Status)) {
    return Status;
  }

  //
  // Refuse MCQ active controllers (legacy UTRL takeover only).
  //
  Cap = UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_CAP);
  if (((Cap & UFS_CAP_MCQS) != 0U) && ((UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_MEMCFG) & 1U) != 0U)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: MCQ active; refusing legacy UTRL takeover\n"));
    return EFI_UNSUPPORTED;
  }

  Hce   = UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_HCE);
  Hcs   = UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_HCS);
  IsVal = UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_IS);
  if (((Hce & 1U) == 0U) || ((Hcs & UFS_HCS_READY_MASK) != UFS_HCS_READY_MASK)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: controller not ready (hce=0x%x hcs=0x%x)\n", Hce, Hcs));
    return EFI_NOT_READY;
  }

  if ((UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_UTRLDBR) != 0U) ||
      (UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_UTMRLDBR) != 0U))
  {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: firmware request outstanding\n"));
    return EFI_DEVICE_ERROR;
  }

  if ((IsVal & UFS_IS_FATAL_MASK) != 0U) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: controller fatal status IS=0x%08x\n", IsVal));
    return EFI_DEVICE_ERROR;
  }

  //
  // Allocate reserved DMA buffer below 4 GiB (never reclaimed as OS RAM if
  // quarantined on a controller fault) and validate SMMU SID 0x60 identity bypass.
  //
  DmaAddr = 0xFFFFFFFFULL;
  Status  = gBS->AllocatePages (
                   AllocateMaxAddress,
                   EfiReservedMemoryType,
                   EFI_SIZE_TO_PAGES (UFS_DMA_TOTAL_BYTES),
                   &DmaAddr
                   );
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: DMA page allocation failed: %r\n", Status));
    return Status;
  }

  Transport->DmaPhys = (UINT64)DmaAddr;
  Transport->DmaVirt = (UINT8 *)(UINTN)DmaAddr;
  ZeroMem (Transport->DmaVirt, UFS_DMA_TOTAL_BYTES);
  WriteBackInvalidateDataCacheRange (Transport->DmaVirt, UFS_DMA_TOTAL_BYTES);

  Status = UfsVerifySmmuIdentity (BALDUR_UFS_SMMU_SID, Transport->DmaPhys, UFS_DMA_TOTAL_BYTES);
  if (EFI_ERROR (Status)) {
    gBS->FreePages (DmaAddr, EFI_SIZE_TO_PAGES (UFS_DMA_TOTAL_BYTES));
    ZeroMem (Transport, sizeof (*Transport));
    return Status;
  }

  //
  // Stop ABL's transfer request list, exit Hibern8, disable aggregation, start ours.
  //
  UfsMmioWrite32 (BALDUR_UFS_HC_BASE, UFS_REG_IE, 0U);
  UfsMmioWrite32 (BALDUR_UFS_HC_BASE, UFS_REG_UTRLRSR, 0U);
  if (!UfsWaitReg (UFS_REG_UTRLRSR, 1U, 0U, 100000U)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: timeout stopping firmware UTRL\n"));
    Status = EFI_TIMEOUT;
    goto FailFree;
  }

  Status = UfsWakeLink ();
  if (EFI_ERROR (Status)) {
    goto FailFree;
  }

  UfsMmioWrite32 (BALDUR_UFS_HC_BASE, UFS_REG_UTRIACR, 0U);
  if ((UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_UTRIACR) & BIT31) != 0U) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: failed to disable interrupt aggregation\n"));
    Status = EFI_DEVICE_ERROR;
    goto FailFree;
  }

  UfsMmioWrite32 (BALDUR_UFS_HC_BASE, UFS_REG_UTRLBA, (UINT32)Transport->DmaPhys);
  UfsMmioWrite32 (BALDUR_UFS_HC_BASE, UFS_REG_UTRLBAU, (UINT32)(Transport->DmaPhys >> 32));
  if ((UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_UTRLBA) != (UINT32)Transport->DmaPhys) ||
      (UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_UTRLBAU) != (UINT32)(Transport->DmaPhys >> 32)))
  {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: UTRLBA readback mismatch\n"));
    Status = EFI_DEVICE_ERROR;
    goto FailFree;
  }

  UfsMmioWrite32 (BALDUR_UFS_HC_BASE, UFS_REG_IS, UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_IS));
  Transport->QueueOwned = TRUE;
  UfsMmioWrite32 (BALDUR_UFS_HC_BASE, UFS_REG_UTRLRSR, 1U);
  if (!UfsWaitReg (UFS_REG_UTRLRSR, 1U, 1U, 100000U) ||
      !UfsWaitReg (UFS_REG_HCS, UFS_HCS_DP | UFS_HCS_UTRLRDY, UFS_HCS_DP | UFS_HCS_UTRLRDY, 100000U))
  {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: timeout starting UTRL\n"));
    Status = EFI_TIMEOUT;
    goto FailQuiesce;
  }

  //
  // Prove transport with NOP OUT.
  //
  Status = UfsNopOut (Transport);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: NOP OUT failed: %r\n", Status));
    goto FailQuiesce;
  }

  //
  // Query bCurrentPowerMode (0x02). Wake UFS device if in Sleep (0x22) / PowerDown (0x33) / non-Active.
  //
  PowerMode = 0U;
  Status    = UfsReadAttribute (Transport, 0x02U, &PowerMode);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: bCurrentPowerMode query failed: %r\n", Status));
    goto FailQuiesce;
  }

  DEBUG ((DEBUG_INFO, "BALDUR-UFS: bCurrentPowerMode=0x%02x\n", PowerMode & 0xFFU));
  if (((PowerMode & 0xFFU) == 0x22U) || ((PowerMode & 0xFFU) == 0x33U) || ((PowerMode & 0xFFU) != 0x11U)) {
    Status = UfsScsiReadOnly (Transport, UFS_WLU_DEVICE, Ssu, sizeof (Ssu), 0U, UFS_WAKE_TIMEOUT_US, &ScsiStatus);
    if (EFI_ERROR (Status)) {
      DEBUG ((DEBUG_ERROR, "BALDUR-UFS: START STOP UNIT wake failed: %r scsi=0x%04x\n", Status, ScsiStatus));
      goto FailQuiesce;
    }

    MicroSecondDelay (50000U);
    (VOID)UfsReadAttribute (Transport, 0x02U, &PowerMode);
    DEBUG ((DEBUG_INFO, "BALDUR-UFS: bCurrentPowerMode after wake=0x%02x\n", PowerMode & 0xFFU));
  }

  //
  // Wait for LUN 0 readiness (clears initial Unit Attention after reset/wake).
  //
  Status = EFI_NOT_READY;
  for (Attempt = 0U; Attempt < UFS_TUR_RETRIES; Attempt++) {
    Status = UfsScsiReadOnly (Transport, UFS_LUN0, Tur, sizeof (Tur), 0U, UFS_CTRL_TIMEOUT_US, &ScsiStatus);
    if (!EFI_ERROR (Status)) {
      break;
    }

    if (Transport->Poisoned) {
      goto FailQuiesce;
    }

    MicroSecondDelay (10000U);
  }

  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: LUN 0 TEST UNIT READY failed: %r scsi=0x%04x\n", Status, ScsiStatus));
    goto FailQuiesce;
  }

  //
  // READ CAPACITY(10) on LUN 0; fall back to READ CAPACITY(16) if > 32-bit LBA.
  //
  ZeroMem (Cdb10, sizeof (Cdb10));
  Cdb10[0] = 0x25U;
  Status   = UfsScsiReadOnly (Transport, UFS_LUN0, Cdb10, sizeof (Cdb10), 8U, UFS_CTRL_TIMEOUT_US, &ScsiStatus);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: READ CAPACITY(10) failed: %r scsi=0x%04x\n", Status, ScsiStatus));
    goto FailQuiesce;
  }

  LastLba32 = GetBe32 (Transport->DmaVirt + UFS_DMA_DATA_OFFSET);
  BlockSize = GetBe32 (Transport->DmaVirt + UFS_DMA_DATA_OFFSET + 4U);

  if (LastLba32 == 0xFFFFFFFFU) {
    ZeroMem (Cdb16, sizeof (Cdb16));
    Cdb16[0]  = 0x9EU;
    Cdb16[1]  = 0x10U;
    Cdb16[13] = 32U;
    Status    = UfsScsiReadOnly (Transport, UFS_LUN0, Cdb16, sizeof (Cdb16), 32U, UFS_CTRL_TIMEOUT_US, &ScsiStatus);
    if (EFI_ERROR (Status)) {
      DEBUG ((DEBUG_ERROR, "BALDUR-UFS: READ CAPACITY(16) failed: %r scsi=0x%04x\n", Status, ScsiStatus));
      goto FailQuiesce;
    }

    Transport->Lun0LastLba = GetBe64 (Transport->DmaVirt + UFS_DMA_DATA_OFFSET);
    BlockSize              = GetBe32 (Transport->DmaVirt + UFS_DMA_DATA_OFFSET + 8U);
  } else {
    Transport->Lun0LastLba = (UINT64)LastLba32;
  }

  if ((BlockSize != UFS_BLOCK_SIZE) || (Transport->Lun0LastLba < 4ULL)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: unexpected LUN 0 geometry block=%u last_lba=%lu\n",
            BlockSize, Transport->Lun0LastLba));
    Status = EFI_UNSUPPORTED;
    goto FailQuiesce;
  }

  Transport->BlockSize   = BlockSize;
  Transport->Initialized = TRUE;
  DEBUG ((DEBUG_INFO, "BALDUR-UFS: LUN 0 ready, block=%u last_lba=%lu\n",
          Transport->BlockSize, Transport->Lun0LastLba));
  return EFI_SUCCESS;

FailQuiesce:
  QuiesceOk = BaldurUfsQuiesce (Transport);
FailFree:
  if (Transport->DmaPhys != 0ULL) {
    if (!Transport->Poisoned && QuiesceOk) {
      gBS->FreePages (Transport->DmaPhys, EFI_SIZE_TO_PAGES (UFS_DMA_TOTAL_BYTES));
    } else {
      DEBUG ((
        DEBUG_ERROR,
        "BALDUR-UFS: quarantining 136 KiB reserved DMA buffer at 0x%lx (poisoned=%d quiesce_ok=%d)\n",
        Transport->DmaPhys,
        Transport->Poisoned ? 1 : 0,
        QuiesceOk ? 1 : 0
        ));
    }

    Transport->DmaPhys = 0ULL;
    Transport->DmaVirt = NULL;
  }

  return Status;
}

EFI_STATUS
BaldurUfsReadBlocks (
  IN OUT BALDUR_UFS_TRANSPORT  *Transport,
  IN     UINT64                Lba,
  IN     UINT32                BlockCount,
  OUT    VOID                  *Buffer
  )
{
  UINT32      MaxBlocksPerCmd = UFS_DMA_DATA_MAX / UFS_BLOCK_SIZE;
  UINT32      Remaining       = BlockCount;
  UINT64      CurLba          = Lba;
  UINT8       *Dst            = (UINT8 *)Buffer;
  UINT8       Cdb[10];
  UINT16      ScsiStatus;
  UINT32      Attempt;
  EFI_STATUS  Status;

  if ((Transport == NULL) || (Buffer == NULL) || !Transport->Initialized ||
      Transport->Poisoned || Transport->Quiesced)
  {
    return EFI_NOT_READY;
  }

  if (BlockCount == 0U) {
    return EFI_SUCCESS;
  }

  if ((Lba > Transport->Lun0LastLba) ||
      ((UINT64)BlockCount > (Transport->Lun0LastLba - Lba + 1ULL)) ||
      (Lba + (UINT64)(BlockCount - 1U) > 0xFFFFFFFFULL))
  {
    return EFI_INVALID_PARAMETER;
  }

  while (Remaining > 0U) {
    UINT32  Chunk = (Remaining > MaxBlocksPerCmd) ? MaxBlocksPerCmd : Remaining;
    UINT32  Bytes = Chunk * UFS_BLOCK_SIZE;

    Cdb[0] = 0x28U; /* SCSI READ(10) */
    Cdb[1] = 0U;
    Cdb[2] = (UINT8)(CurLba >> 24);
    Cdb[3] = (UINT8)(CurLba >> 16);
    Cdb[4] = (UINT8)(CurLba >> 8);
    Cdb[5] = (UINT8)CurLba;
    Cdb[6] = 0U;
    Cdb[7] = (UINT8)(Chunk >> 8);
    Cdb[8] = (UINT8)Chunk;
    Cdb[9] = 0U;

    Status = EFI_DEVICE_ERROR;
    for (Attempt = 0U; Attempt <= UFS_BUSY_RETRIES; Attempt++) {
      Status = UfsScsiReadOnly (Transport, UFS_LUN0, Cdb, sizeof (Cdb), Bytes, UFS_CMD_TIMEOUT_US, &ScsiStatus);
      if (!EFI_ERROR (Status)) {
        break;
      }

      if (Transport->Poisoned || ((ScsiStatus != 0x08U) && (ScsiStatus != 0x28U))) {
        return Status;
      }

      MicroSecondDelay (1000U);
    }

    if (EFI_ERROR (Status)) {
      return Status;
    }

    CopyMem (Dst, Transport->DmaVirt + UFS_DMA_DATA_OFFSET, Bytes);
    Dst       += Bytes;
    CurLba    += Chunk;
    Remaining -= Chunk;
  }

  return EFI_SUCCESS;
}

BOOLEAN
BaldurUfsQuiesce (
  IN OUT BALDUR_UFS_TRANSPORT  *Transport
  )
{
  BOOLEAN  Stopped;
  UINT32   Dbr;
  UINT32   TmrDbr;
  UINT32   Hce;
  UINT32   Hcs;
  UINT32   IsVal;
  UINT32   Fatal;
  BOOLEAN  Clean;

  if (Transport == NULL) {
    return FALSE;
  }

  if (Transport->Quiesced) {
    return Transport->QuiesceOk;
  }

  Transport->Quiesced  = TRUE;
  Transport->QuiesceOk = FALSE;
  if (!Transport->QueueOwned) {
    Transport->QuiesceOk = TRUE;
    return TRUE;
  }

  UfsMmioWrite32 (BALDUR_UFS_HC_BASE, UFS_REG_IE, 0U);
  UfsMmioWrite32 (BALDUR_UFS_HC_BASE, UFS_REG_UTRLRSR, 0U);

  Stopped = UfsWaitReg (UFS_REG_UTRLRSR, 1U, 0U, 100000U);
  (VOID)UfsWaitReg (UFS_REG_UTRLDBR, 0xFFFFFFFFU, 0U, 100000U);
  (VOID)UfsWaitReg (UFS_REG_UTMRLDBR, 0xFFFFFFFFU, 0U, 100000U);

  Stopped = Stopped && ((UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_UTRLRSR) & 1U) == 0U);
  Dbr     = UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_UTRLDBR);
  TmrDbr  = UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_UTMRLDBR);
  Hce     = UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_HCE);
  Hcs     = UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_HCS);
  IsVal   = UfsMmioRead32 (BALDUR_UFS_HC_BASE, UFS_REG_IS);
  Fatal   = IsVal & UFS_IS_FATAL_MASK;

  Clean = Stopped && (Dbr == 0U) && (TmrDbr == 0U) && (Fatal == 0U);
  if (Clean) {
    UfsMmioWrite32 (BALDUR_UFS_HC_BASE, UFS_REG_IS, UFS_IS_UTRCS);
  }

  DEBUG ((
    DEBUG_INFO,
    "BALDUR-UFS: quiesce clean=%d stopped=%d utrl_db=0x%x utmrl_db=0x%x is=0x%x hce=0x%x hcs=0x%x\n",
    Clean ? 1 : 0,
    Stopped ? 1 : 0,
    Dbr,
    TmrDbr,
    IsVal,
    Hce,
    Hcs
    ));

  if (!Clean || ((Hce & 1U) == 0U) || ((Hcs & UFS_HCS_READY_MASK) != UFS_HCS_READY_MASK)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: quiesce postcondition warning!\n"));
  }

  Transport->QuiesceOk = Clean;
  return Clean;
}
