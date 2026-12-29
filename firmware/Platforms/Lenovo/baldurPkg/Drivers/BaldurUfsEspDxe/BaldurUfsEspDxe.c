/** @file
  BaldurUfsEspDxe: pure open-source read-only LUN 0 `baldur_esp` block device
  for TB323FU (baldur, SM8850P) Phase 3 ESP-boot UEFI.

  Publishes ONLY the verified GPT `baldur_esp` partition (4096-byte logical
  blocks, read-only) with EFI_BLOCK_IO_PROTOCOL, EFI_PARTITION_INFO_PROTOCOL,
  and EFI_DEVICE_PATH_PROTOCOL so DiskIoDxe + FatDxe mount \EFI\UniXNU\unixnu.toml
  directly from UFS LUN 0, and cleanly quiesces the UFSHCI UTRL at
  ExitBootServices so macOS BaldurUfs can take over cleanly.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#include <Uefi.h>
#include <Guid/EventGroup.h>
#include <Library/BaseMemoryLib.h>
#include <Library/DebugLib.h>
#include <Library/DevicePathLib.h>
#include <Library/MemoryAllocationLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Protocol/BlockIo.h>
#include <Protocol/DevicePath.h>
#include <Protocol/PartitionInfo.h>

#include "UfsHw.h"

STATIC CONST EFI_GUID  mBaldurUfsLun0VendorGuid = {
  0x2B9D64E8, 0x41C7, 0x4A53, { 0x9F, 0x38, 0x7E, 0x52, 0x1D, 0xA6, 0x80, 0xC4 }
};

#pragma pack(1)
typedef struct {
  VENDOR_DEVICE_PATH        Vendor;
  HARDDRIVE_DEVICE_PATH     Partition;
  EFI_DEVICE_PATH_PROTOCOL  End;
} BALDUR_UFS_ESP_DEVICE_PATH;
#pragma pack()

STATIC BALDUR_UFS_TRANSPORT        mTransport;
STATIC BALDUR_GPT_PARTITION        mEspPartition;
STATIC EFI_BLOCK_IO_MEDIA          mMedia;
STATIC EFI_BLOCK_IO_PROTOCOL       mBlockIo;
STATIC EFI_PARTITION_INFO_PROTOCOL mPartitionInfo;
STATIC BALDUR_UFS_ESP_DEVICE_PATH  mDevicePath;
STATIC EFI_EVENT                   mExitBootServicesEvent;

STATIC
EFI_STATUS
EFIAPI
BaldurEspReset (
  IN EFI_BLOCK_IO_PROTOCOL  *This,
  IN BOOLEAN                ExtendedVerification
  )
{
  (VOID)This;
  (VOID)ExtendedVerification;
  return (mTransport.Quiesced || mTransport.Poisoned) ? EFI_DEVICE_ERROR : EFI_SUCCESS;
}

STATIC
EFI_STATUS
EFIAPI
BaldurEspReadBlocks (
  IN  EFI_BLOCK_IO_PROTOCOL  *This,
  IN  UINT32                 MediaId,
  IN  EFI_LBA                Lba,
  IN  UINTN                  BufferSize,
  OUT VOID                   *Buffer
  )
{
  UINT64  BlockCount;

  if (Buffer == NULL) {
    return EFI_INVALID_PARAMETER;
  }

  if (MediaId != This->Media->MediaId) {
    return EFI_MEDIA_CHANGED;
  }

  if (BufferSize == 0U) {
    return EFI_SUCCESS;
  }

  if ((BufferSize % UFS_BLOCK_SIZE) != 0U) {
    return EFI_BAD_BUFFER_SIZE;
  }

  BlockCount = (UINT64)(BufferSize / UFS_BLOCK_SIZE);
  if ((Lba > This->Media->LastBlock) ||
      (BlockCount > (This->Media->LastBlock - Lba + 1ULL)) ||
      (BlockCount > MAX_UINT32))
  {
    return EFI_INVALID_PARAMETER;
  }

  return BaldurUfsReadBlocks (
           &mTransport,
           mEspPartition.Entry.StartingLBA + (UINT64)Lba,
           (UINT32)BlockCount,
           Buffer
           );
}

STATIC
EFI_STATUS
EFIAPI
BaldurEspWriteBlocks (
  IN EFI_BLOCK_IO_PROTOCOL  *This,
  IN UINT32                 MediaId,
  IN EFI_LBA                Lba,
  IN UINTN                  BufferSize,
  IN VOID                   *Buffer
  )
{
  (VOID)This;
  (VOID)MediaId;
  (VOID)Lba;
  (VOID)BufferSize;
  (VOID)Buffer;
  return EFI_WRITE_PROTECTED;
}

STATIC
EFI_STATUS
EFIAPI
BaldurEspFlushBlocks (
  IN EFI_BLOCK_IO_PROTOCOL  *This
  )
{
  (VOID)This;
  return EFI_SUCCESS;
}

STATIC
VOID
EFIAPI
BaldurUfsOnExitBootServices (
  IN EFI_EVENT  Event,
  IN VOID       *Context
  )
{
  (VOID)Event;
  (VOID)Context;
  if (!BaldurUfsQuiesce (&mTransport)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS-ESP: ExitBootServices quiesce did not complete cleanly\n"));
  }
}

EFI_STATUS
EFIAPI
BaldurUfsEspDxeEntry (
  IN EFI_HANDLE        ImageHandle,
  IN EFI_SYSTEM_TABLE  *SystemTable
  )
{
  EFI_STATUS  Status;
  EFI_HANDLE  Handle;
  UINT64      PartBlocks;

  (VOID)ImageHandle;
  (VOID)SystemTable;

  Status = BaldurUfsInit (&mTransport);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS-ESP: UFS transport init failed: %r\n", Status));
    return EFI_SUCCESS;
  }

  Status = BaldurUfsFindBaldurEsp (&mTransport, &mEspPartition);
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS-ESP: baldur_esp not found/verified: %r\n", Status));
    (VOID)BaldurUfsQuiesce (&mTransport);
    return EFI_SUCCESS;
  }

  PartBlocks = mEspPartition.Entry.EndingLBA - mEspPartition.Entry.StartingLBA + 1ULL;

  ZeroMem (&mMedia, sizeof (mMedia));
  mMedia.MediaId          = 0x42455350U; /* "BESP" */
  mMedia.RemovableMedia   = FALSE;
  mMedia.MediaPresent     = TRUE;
  mMedia.LogicalPartition = TRUE;
  mMedia.ReadOnly         = TRUE;
  mMedia.WriteCaching     = FALSE;
  mMedia.BlockSize        = UFS_BLOCK_SIZE;
  mMedia.IoAlign          = 4U;
  mMedia.LastBlock        = PartBlocks - 1ULL;

  ZeroMem (&mBlockIo, sizeof (mBlockIo));
  mBlockIo.Revision    = EFI_BLOCK_IO_PROTOCOL_REVISION;
  mBlockIo.Media       = &mMedia;
  mBlockIo.Reset       = BaldurEspReset;
  mBlockIo.ReadBlocks  = BaldurEspReadBlocks;
  mBlockIo.WriteBlocks = BaldurEspWriteBlocks;
  mBlockIo.FlushBlocks = BaldurEspFlushBlocks;

  ZeroMem (&mPartitionInfo, sizeof (mPartitionInfo));
  mPartitionInfo.Revision = EFI_PARTITION_INFO_PROTOCOL_REVISION;
  mPartitionInfo.Type     = PARTITION_TYPE_GPT;
  mPartitionInfo.System   = 1U;
  CopyMem (&mPartitionInfo.Info.Gpt, &mEspPartition.Entry, sizeof (EFI_PARTITION_ENTRY));

  ZeroMem (&mDevicePath, sizeof (mDevicePath));
  mDevicePath.Vendor.Header.Type    = HARDWARE_DEVICE_PATH;
  mDevicePath.Vendor.Header.SubType = HW_VENDOR_DP;
  SetDevicePathNodeLength (&mDevicePath.Vendor.Header, sizeof (VENDOR_DEVICE_PATH));
  CopyGuid (&mDevicePath.Vendor.Guid, &mBaldurUfsLun0VendorGuid);

  mDevicePath.Partition.Header.Type     = MEDIA_DEVICE_PATH;
  mDevicePath.Partition.Header.SubType  = MEDIA_HARDDRIVE_DP;
  SetDevicePathNodeLength (&mDevicePath.Partition.Header, sizeof (HARDDRIVE_DEVICE_PATH));
  mDevicePath.Partition.PartitionNumber = mEspPartition.PartitionNumber;
  mDevicePath.Partition.PartitionStart  = mEspPartition.Entry.StartingLBA;
  mDevicePath.Partition.PartitionSize   = PartBlocks;
  CopyMem (mDevicePath.Partition.Signature, &mEspPartition.Entry.UniquePartitionGUID, sizeof (EFI_GUID));
  mDevicePath.Partition.MBRType       = MBR_TYPE_EFI_PARTITION_TABLE_HEADER;
  mDevicePath.Partition.SignatureType = SIGNATURE_TYPE_GUID;

  SetDevicePathEndNode (&mDevicePath.End);

  Status = gBS->CreateEventEx (
                  EVT_NOTIFY_SIGNAL,
                  TPL_CALLBACK,
                  BaldurUfsOnExitBootServices,
                  NULL,
                  &gEfiEventExitBootServicesGuid,
                  &mExitBootServicesEvent
                  );
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS-ESP: ExitBootServices event creation failed: %r\n", Status));
    (VOID)BaldurUfsQuiesce (&mTransport);
    return Status;
  }

  Handle = NULL;
  Status = gBS->InstallMultipleProtocolInterfaces (
                  &Handle,
                  &gEfiBlockIoProtocolGuid,
                  &mBlockIo,
                  &gEfiPartitionInfoProtocolGuid,
                  &mPartitionInfo,
                  &gEfiDevicePathProtocolGuid,
                  &mDevicePath,
                  NULL
                  );
  if (EFI_ERROR (Status)) {
    DEBUG ((DEBUG_ERROR, "BALDUR-UFS-ESP: protocol install failed: %r\n", Status));
    gBS->CloseEvent (mExitBootServicesEvent);
    (VOID)BaldurUfsQuiesce (&mTransport);
    return Status;
  }

  DEBUG ((DEBUG_INFO, "BALDUR-UFS-ESP: published read-only baldur_esp (%lu blocks x 4096B)\n", PartBlocks));
  return EFI_SUCCESS;
}
