/** @file
  Primary + backup GPT verification and unique `baldur_esp` lookup on LUN 0
  (4 KiB logical blocks).

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#include <Uefi.h>
#include <Library/BaseLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/DebugLib.h>
#include <Library/MemoryAllocationLib.h>

#include "UfsHw.h"

#define BALDUR_GPT_MAX_ENTRIES   1024U
#define BALDUR_GPT_MAX_ARRAY     (512U * 1024U)

//
// EFI System Partition GUID: C12A7328-F81F-11D2-BA4B-00A0C93EC93B.
//
STATIC CONST EFI_GUID  mEfiSystemPartGuid = {
  0xC12A7328, 0xF81F, 0x11D2, { 0xBA, 0x4B, 0x00, 0xA0, 0xC9, 0x3E, 0xC9, 0x3B }
};

STATIC CONST CHAR16  mBaldurEspName[] = L"baldur_esp";

STATIC
UINT32
GptCrc32 (
  IN CONST VOID  *Data,
  IN UINTN       Length
  )
{
  CONST UINT8  *Bytes = (CONST UINT8 *)Data;
  UINT32       Crc    = 0xFFFFFFFFU;
  UINTN        Index;
  UINTN        Bit;

  for (Index = 0; Index < Length; Index++) {
    Crc ^= (UINT32)Bytes[Index];
    for (Bit = 0; Bit < 8U; Bit++) {
      Crc = (Crc >> 1) ^ (0xEDB88320U & (0U - (Crc & 1U)));
    }
  }

  return ~Crc;
}

STATIC
BOOLEAN
ValidateGptHeader (
  IN CONST EFI_PARTITION_TABLE_HEADER  *Hdr,
  IN UINT64                            ExpectedMyLba,
  IN UINT64                            Lun0LastLba
  )
{
  EFI_PARTITION_TABLE_HEADER  Copy;
  UINT32                      Computed;

  if ((Hdr->Header.Signature != EFI_PTAB_HEADER_ID) ||
      (Hdr->Header.HeaderSize < sizeof (EFI_PARTITION_TABLE_HEADER)) ||
      (Hdr->Header.HeaderSize > UFS_BLOCK_SIZE))
  {
    return FALSE;
  }

  if ((Hdr->MyLBA != ExpectedMyLba) ||
      (Hdr->AlternateLBA > Lun0LastLba) ||
      (Hdr->FirstUsableLBA > Hdr->LastUsableLBA) ||
      (Hdr->LastUsableLBA > Lun0LastLba))
  {
    return FALSE;
  }

  if ((Hdr->NumberOfPartitionEntries == 0U) ||
      (Hdr->NumberOfPartitionEntries > BALDUR_GPT_MAX_ENTRIES) ||
      (Hdr->SizeOfPartitionEntry < sizeof (EFI_PARTITION_ENTRY)) ||
      ((Hdr->SizeOfPartitionEntry % 8U) != 0U) ||
      ((UINT64)Hdr->NumberOfPartitionEntries * Hdr->SizeOfPartitionEntry > BALDUR_GPT_MAX_ARRAY))
  {
    return FALSE;
  }

  //
  // Header CRC-32 covers HeaderSize bytes with Header.CRC32 zeroed.
  //
  if (Hdr->Header.HeaderSize == sizeof (EFI_PARTITION_TABLE_HEADER)) {
    CopyMem (&Copy, Hdr, sizeof (Copy));
    Copy.Header.CRC32 = 0U;
    Computed          = GptCrc32 (&Copy, sizeof (Copy));
  } else {
    UINT8  *Buf = AllocateCopyPool (Hdr->Header.HeaderSize, Hdr);

    if (Buf == NULL) {
      return FALSE;
    }

    ((EFI_PARTITION_TABLE_HEADER *)Buf)->Header.CRC32 = 0U;
    Computed                                          = GptCrc32 (Buf, Hdr->Header.HeaderSize);
    FreePool (Buf);
  }

  return Computed == Hdr->Header.CRC32;
}

STATIC
EFI_STATUS
ReadAndVerifyEntryArray (
  IN OUT BALDUR_UFS_TRANSPORT          *Transport,
  IN     CONST EFI_PARTITION_TABLE_HEADER  *Hdr,
  OUT    UINT8                         **ArrayOut,
  OUT    UINTN                         *ArrayBytesOut
  )
{
  UINTN       ArrayBytes;
  UINT32      Blocks;
  UINT8       *Buf;
  EFI_STATUS  Status;

  ArrayBytes = (UINTN)Hdr->NumberOfPartitionEntries * (UINTN)Hdr->SizeOfPartitionEntry;
  Blocks     = (UINT32)((ArrayBytes + UFS_BLOCK_SIZE - 1U) / UFS_BLOCK_SIZE);

  if ((Hdr->PartitionEntryLBA > Transport->Lun0LastLba) ||
      ((UINT64)Blocks > (Transport->Lun0LastLba - Hdr->PartitionEntryLBA + 1ULL)))
  {
    return EFI_VOLUME_CORRUPTED;
  }

  Buf = AllocateZeroPool ((UINTN)Blocks * UFS_BLOCK_SIZE);
  if (Buf == NULL) {
    return EFI_OUT_OF_RESOURCES;
  }

  Status = BaldurUfsReadBlocks (Transport, Hdr->PartitionEntryLBA, Blocks, Buf);
  if (EFI_ERROR (Status)) {
    FreePool (Buf);
    return Status;
  }

  if (GptCrc32 (Buf, ArrayBytes) != Hdr->PartitionEntryArrayCRC32) {
    FreePool (Buf);
    return EFI_CRC_ERROR;
  }

  *ArrayOut      = Buf;
  *ArrayBytesOut = ArrayBytes;
  return EFI_SUCCESS;
}

STATIC
BOOLEAN
IsBaldurEspName (
  IN CONST CHAR16  Name[36]
  )
{
  UINTN  Index;

  for (Index = 0; Index < ARRAY_SIZE (mBaldurEspName); Index++) {
    if (Name[Index] != mBaldurEspName[Index]) {
      return FALSE;
    }
  }

  return TRUE;
}

EFI_STATUS
BaldurUfsFindBaldurEsp (
  IN OUT BALDUR_UFS_TRANSPORT  *Transport,
  OUT    BALDUR_GPT_PARTITION  *Partition
  )
{
  EFI_STATUS                  Status;
  UINT8                       *PrimarySector = NULL;
  UINT8                       *BackupSector  = NULL;
  UINT8                       *PrimaryArray  = NULL;
  UINT8                       *BackupArray   = NULL;
  UINTN                       PrimaryBytes   = 0;
  UINTN                       BackupBytes    = 0;
  EFI_PARTITION_TABLE_HEADER  *PrimaryHdr;
  EFI_PARTITION_TABLE_HEADER  *BackupHdr;
  UINT32                      Index;
  UINT32                      Matches        = 0U;

  ZeroMem (Partition, sizeof (*Partition));

  PrimarySector = AllocateZeroPool (UFS_BLOCK_SIZE);
  BackupSector  = AllocateZeroPool (UFS_BLOCK_SIZE);
  if ((PrimarySector == NULL) || (BackupSector == NULL)) {
    Status = EFI_OUT_OF_RESOURCES;
    goto Done;
  }

  //
  // 1. Read & verify primary GPT header (LBA 1) and entry array.
  //
  Status = BaldurUfsReadBlocks (Transport, PRIMARY_PART_HEADER_LBA, 1U, PrimarySector);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: failed to read primary GPT header: %r\n", Status));
    goto Done;
  }

  PrimaryHdr = (EFI_PARTITION_TABLE_HEADER *)PrimarySector;
  if (!ValidateGptHeader (PrimaryHdr, PRIMARY_PART_HEADER_LBA, Transport->Lun0LastLba)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: primary GPT header invalid\n"));
    Status = EFI_VOLUME_CORRUPTED;
    goto Done;
  }

  Status = ReadAndVerifyEntryArray (Transport, PrimaryHdr, &PrimaryArray, &PrimaryBytes);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: primary GPT entry array invalid: %r\n", Status));
    goto Done;
  }

  //
  // 2. Read & verify backup GPT header (AlternateLBA) and entry array.
  //
  Status = BaldurUfsReadBlocks (Transport, PrimaryHdr->AlternateLBA, 1U, BackupSector);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: failed to read backup GPT header at LBA %lu: %r\n",
            PrimaryHdr->AlternateLBA, Status));
    goto Done;
  }

  BackupHdr = (EFI_PARTITION_TABLE_HEADER *)BackupSector;
  if (!ValidateGptHeader (BackupHdr, PrimaryHdr->AlternateLBA, Transport->Lun0LastLba) ||
      (BackupHdr->AlternateLBA != PRIMARY_PART_HEADER_LBA) ||
      !CompareGuid (&PrimaryHdr->DiskGUID, &BackupHdr->DiskGUID) ||
      (PrimaryHdr->FirstUsableLBA != BackupHdr->FirstUsableLBA) ||
      (PrimaryHdr->LastUsableLBA != BackupHdr->LastUsableLBA) ||
      (PrimaryHdr->NumberOfPartitionEntries != BackupHdr->NumberOfPartitionEntries) ||
      (PrimaryHdr->SizeOfPartitionEntry != BackupHdr->SizeOfPartitionEntry) ||
      (PrimaryHdr->PartitionEntryArrayCRC32 != BackupHdr->PartitionEntryArrayCRC32))
  {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: backup GPT header mismatch or corrupt\n"));
    Status = EFI_VOLUME_CORRUPTED;
    goto Done;
  }

  Status = ReadAndVerifyEntryArray (Transport, BackupHdr, &BackupArray, &BackupBytes);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: backup GPT entry array invalid: %r\n", Status));
    goto Done;
  }

  if ((PrimaryBytes != BackupBytes) || (CompareMem (PrimaryArray, BackupArray, PrimaryBytes) != 0)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: primary and backup GPT entry arrays differ\n"));
    Status = EFI_VOLUME_CORRUPTED;
    goto Done;
  }

  //
  // 3. Locate unique EFI System Partition named "baldur_esp".
  //
  for (Index = 0U; Index < PrimaryHdr->NumberOfPartitionEntries; Index++) {
    EFI_PARTITION_ENTRY  *Entry;

    Entry = (EFI_PARTITION_ENTRY *)(PrimaryArray + (UINTN)Index * PrimaryHdr->SizeOfPartitionEntry);
    if (!CompareGuid (&Entry->PartitionTypeGUID, &mEfiSystemPartGuid)) {
      continue;
    }

    if (!IsBaldurEspName (Entry->PartitionName)) {
      continue;
    }

    if ((Entry->StartingLBA < PrimaryHdr->FirstUsableLBA) ||
        (Entry->EndingLBA > PrimaryHdr->LastUsableLBA) ||
        (Entry->StartingLBA > Entry->EndingLBA))
    {
      DEBUG ((DEBUG_ERROR, "BALDUR-UFS: baldur_esp has invalid LBA bounds %lu..%lu\n",
              Entry->StartingLBA, Entry->EndingLBA));
      Status = EFI_VOLUME_CORRUPTED;
      goto Done;
    }

    Matches++;
    CopyMem (&Partition->Entry, Entry, sizeof (EFI_PARTITION_ENTRY));
    Partition->PartitionNumber = Index + 1U;
  }

  if (Matches != 1U) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS: expected 1 baldur_esp partition, found %u\n", Matches));
    Status = (Matches == 0U) ? EFI_NOT_FOUND : EFI_VOLUME_CORRUPTED;
    goto Done;
  }

  DEBUG ((
    DEBUG_INFO,
    "BALDUR-UFS: verified primary+backup GPT; baldur_esp #%u LBAs %lu..%lu (%lu MiB)\n",
    Partition->PartitionNumber,
    Partition->Entry.StartingLBA,
    Partition->Entry.EndingLBA,
    ((Partition->Entry.EndingLBA - Partition->Entry.StartingLBA + 1ULL) * UFS_BLOCK_SIZE) >> 20
    ));
  Status = EFI_SUCCESS;

Done:
  if (PrimarySector != NULL) {
    FreePool (PrimarySector);
  }

  if (BackupSector != NULL) {
    FreePool (BackupSector);
  }

  if (PrimaryArray != NULL) {
    FreePool (PrimaryArray);
  }

  if (BackupArray != NULL) {
    FreePool (BackupArray);
  }

  return Status;
}
