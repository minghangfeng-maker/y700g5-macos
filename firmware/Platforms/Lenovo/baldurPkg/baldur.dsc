##
#  Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur, SM8850P)
#  SPDX-License-Identifier: BSD-2-Clause-Patent
##

[Defines]
  PLATFORM_NAME                  = baldur
  PLATFORM_GUID                  = 7D9A4E21-5C6B-4F18-9A34-8E2C61B0D7F5
  PLATFORM_VERSION               = 0.1
  DSC_SPECIFICATION              = 0x00010005
  OUTPUT_DIRECTORY               = Build/baldurPkg
  SUPPORTED_ARCHITECTURES        = AARCH64
  BUILD_TARGETS                  = RELEASE|DEBUG
  SKUID_IDENTIFIER               = DEFAULT
  FLASH_DEFINITION               = baldurPkg/baldur.fdf
  USE_CUSTOM_DISPLAY_DRIVER      = 0
  ENABLE_UFS_DXE                 = 0

  #
  # Phase selector (see docs/M2-CONTRACT.md):
  #   1 = Phase 1: FV-embedded 4 MiB FAT16 UniXNU menu (BaldurRamDiskDxe)
  #   2 = Phase 2: boot_a embedded payload channel (BaldurPayloadDxe, no FAT16)
  #   3 = Phase 3: Stage 0 + UFS LUN 0 baldur_esp (BaldurUfsEspDxe + BaldurBootBridgeDxe)
  # Override on the edk2 command line with -D BALDUR_PHASE=2 (or 3)
  # (stuart: BLD_*_BALDUR_PHASE=3, set by baldurPkg/DeviceBuild.py from $BALDUR_PHASE).
  #
  DEFINE BALDUR_PHASE            = 1

  #
  # 0 = SM8850-AC
  # 1 = SM8850-5-AC
  # 2 = SM8850-1-AD (4.60 GHz, TB323FU SM8850P)
  #
  SOC_TYPE                       = 2

!include KaanapaliPkg/KaanapaliPkg.dsc.inc

[PcdsFixedAtBuild]
  #
  # DDR Memory
  #
  gArmTokenSpaceGuid.PcdSystemMemoryBase|0x80000000

  #
  # UEFI Stack (verified from baldur xbl_config.elf: 0xC6E0D000, size 0x40000)
  #
  gArmPlatformTokenSpaceGuid.PcdCPUCoresStackBase|0xC6E0D000
  gArmPlatformTokenSpaceGuid.PcdCPUCorePrimaryStackSize|0x40000

  #
  # SMBIOS
  #
  gSiliciumPkgTokenSpaceGuid.PcdSmbiosSystemManufacturer|"Lenovo"
  gSiliciumPkgTokenSpaceGuid.PcdSmbiosSystemModel|"Legion Y700 Gen 5"
  gSiliciumPkgTokenSpaceGuid.PcdSmbiosSystemRetailModel|"baldur"
  gSiliciumPkgTokenSpaceGuid.PcdSmbiosSystemRetailSku|"TB323FU"
  gSiliciumPkgTokenSpaceGuid.PcdSmbiosSystemBoardModel|"ZAH20046CN"

  #
  # Simple Frame Buffer (verified via ADB wm size + splash_region 0xFC800000)
  #
  gSiliciumPkgTokenSpaceGuid.PcdFrameBufferWidth|1904
  gSiliciumPkgTokenSpaceGuid.PcdFrameBufferHeight|3040
  gSiliciumPkgTokenSpaceGuid.PcdFrameBufferColorDepth|32

  #
  # Platform PEI
  #
  gQcomPkgTokenSpaceGuid.PcdPlatformType|"LA"

[LibraryClasses]
  #
  # Board Libraries
  #
  PlatformSecLib|SiliciumNullPkg/Library/PlatformSecLibNull/PlatformSecLibNull.inf
  MemoryMapLib|baldurPkg/Library/MemoryMapLib/MemoryMapLib.inf
  ConfigurationMapLib|baldurPkg/Library/ConfigurationMapLib/ConfigurationMapLib.inf

  #
  # UniXNU / DarwinBoot Libraries
  #
  UniXNULib|UniXNUPkg/Library/UniXNULib/UniXNULib.inf
  FdtLib|MdePkg/Library/BaseFdtLib/BaseFdtLib.inf
  HobLib|MdePkg/Library/DxeHobLib/DxeHobLib.inf

[Components]
  #
  # Custom SEC (preserves incoming ABL FDT x0 -> mEntryArgHobGuid)
  #
  baldurPkg/Sec/Sec.inf {
    <LibraryClasses>
      NULL|MdeModulePkg/Library/LzmaCustomDecompressLib/LzmaCustomDecompressLib.inf
  }

  #
  # Pure open-source hardware buttons -> SimpleTextInput(Ex) ConIn
  #
  baldurPkg/Drivers/BaldurButtonsDxe/BaldurButtonsDxe.inf

!if $(BALDUR_PHASE) == 1
  #
  # Phase-1 FV-embedded FAT16 menu ramdisk block device
  #
  baldurPkg/Drivers/BaldurRamDiskDxe/BaldurRamDiskDxe.inf
!elseif $(BALDUR_PHASE) == 2
  #
  # Phase-2 boot_a embedded payload block device (raw FAT32 or UNXNFAT1)
  #
  baldurPkg/Drivers/BaldurPayloadDxe/BaldurPayloadDxe.inf {
    <LibraryClasses>
      NULL|MdeModulePkg/Library/LzmaCustomDecompressLib/LzmaCustomDecompressLib.inf
  }
!else
  #
  # Phase-3 pure open-source read-only LUN 0 baldur_esp + Stage 0 boot bridge
  #
  baldurPkg/Drivers/BaldurUfsEspDxe/BaldurUfsEspDxe.inf
  baldurPkg/Drivers/BaldurBootBridgeDxe/BaldurBootBridgeDxe.inf
  baldurPkg/Drivers/BaldurBootBridgeDxe/BaldurAndroidBootApp.inf
!endif

  #
  # UniXNU Boot Manager + RamDisk + DarwinBoot (with LZMA kernel expansion)
  #
  UniXNUPkg/Application/UniXNU/UniXNU.inf
  UniXNUPkg/Driver/UniXNUDxe/UniXNUDxe.inf
  UniXNUPkg/Driver/UniXNURamDiskDxe/UniXNURamDiskDxe.inf
  DarwinBootPkg/Driver/DarwinBoot.inf {
    <LibraryClasses>
      ExtractGuidedSectionLib|MdePkg/Library/DxeExtractGuidedSectionLib/DxeExtractGuidedSectionLib.inf
      NULL|MdeModulePkg/Library/LzmaCustomDecompressLib/LzmaCustomDecompressLib.inf
  }
