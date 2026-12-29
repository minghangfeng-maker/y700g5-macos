/** @file
  TB323FU (baldur, SM8850P) UFS host controller, GCC clocks, SMMU v500 identity
  validation, and read-only LUN 0 GPT definitions.

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/

#ifndef BALDUR_UFS_HW_H_
#define BALDUR_UFS_HW_H_

#include <Uefi.h>
#include <Uefi/UefiGpt.h>

//
// Verified TB323FU SM8850P physical MMIO addresses (mapped in MemoryMapLib.c).
//
#define BALDUR_GCC_BASE                 0x00100000ULL
#define BALDUR_GCC_UFS_PHY_GDSCR        0x77004U
#define BALDUR_GCC_UFS_PHY_AXI_ENABLE   0x77018U
#define BALDUR_GCC_UFS_PHY_AHB_ENABLE   0x77028U
#define BALDUR_GCC_AGGRE_UFS_AXI_ENABLE 0x770F0U

#define BALDUR_SMMU_BASE                0x15000000ULL
#define BALDUR_SMMU_SIZE                0x00200000ULL
#define BALDUR_UFS_SMMU_SID             0x60U

#define BALDUR_UFS_HC_BASE              0x01D84000ULL
#define BALDUR_UFS_HC_SIZE              0x00003000ULL

//
// UFSHCI register offsets.
//
#define UFS_REG_CAP                     0x00U
#define UFS_REG_VER                     0x08U
#define UFS_REG_AHIT                    0x18U
#define UFS_REG_IS                      0x20U
#define UFS_REG_IE                      0x24U
#define UFS_REG_HCS                     0x30U
#define UFS_REG_HCE                     0x34U
#define UFS_REG_UTRIACR                 0x4CU
#define UFS_REG_UTRLBA                  0x50U
#define UFS_REG_UTRLBAU                 0x54U
#define UFS_REG_UTRLDBR                 0x58U
#define UFS_REG_UTRLRSR                 0x60U
#define UFS_REG_UTMRLDBR                0x78U
#define UFS_REG_UICCMD                  0x90U
#define UFS_REG_UICCMDARG1              0x94U
#define UFS_REG_UICCMDARG2              0x98U
#define UFS_REG_UICCMDARG3              0x9CU
#define UFS_REG_MEMCFG                  0x300U

#define UFS_CAP_MCQS                    BIT30
#define UFS_IS_UTRCS                    BIT0
#define UFS_IS_UE                       BIT2
#define UFS_IS_UHXS                     BIT5
#define UFS_IS_UCCS                     BIT10
#define UFS_IS_FATAL_MASK               0x71880U

#define UFS_HCS_DP                      BIT0
#define UFS_HCS_UTRLRDY                 BIT1
#define UFS_HCS_UTMRLRDY                BIT2
#define UFS_HCS_UCRDY                   BIT3
#define UFS_HCS_READY_MASK              0x0FU

#define UFS_UIC_DME_GET                 0x01U
#define UFS_UIC_DME_HIBERNATE_EXIT      0x18U
#define UFS_MPHY_TX_FSM_STATE_LANE0     0x00410000U

//
// Single-slot synchronous DMA layout (34 * 4 KiB = 136 KiB, page aligned).
//
#define UFS_DMA_UTRD_OFFSET             0x0000U
#define UFS_DMA_UCD_OFFSET              0x1000U
#define UFS_DMA_RSP_OFFSET              0x0200U
#define UFS_DMA_PRDT_OFFSET             0x0400U
#define UFS_DMA_DATA_OFFSET             0x2000U
#define UFS_DMA_DATA_MAX                0x20000U   /* 128 KiB = 32 * 4 KiB blocks */
#define UFS_DMA_TOTAL_BYTES             (UFS_DMA_DATA_OFFSET + UFS_DMA_DATA_MAX)

#define UFS_BLOCK_SIZE                  4096U
#define UFS_LUN0                        0U
#define UFS_WLU_DEVICE                  0xD0U

typedef struct {
  UINT64   DmaPhys;
  UINT8    *DmaVirt;
  UINT64   Lun0LastLba;
  UINT32   BlockSize;
  BOOLEAN  Initialized;
  BOOLEAN  QueueOwned;
  BOOLEAN  Poisoned;
  BOOLEAN  Quiesced;
  BOOLEAN  QuiesceOk;
} BALDUR_UFS_TRANSPORT;

typedef struct {
  EFI_PARTITION_ENTRY  Entry;
  UINT32               PartitionNumber;
} BALDUR_GPT_PARTITION;

EFI_STATUS
BaldurUfsInit (
  OUT BALDUR_UFS_TRANSPORT  *Transport
  );

EFI_STATUS
BaldurUfsReadBlocks (
  IN OUT BALDUR_UFS_TRANSPORT  *Transport,
  IN     UINT64                Lba,
  IN     UINT32                BlockCount,
  OUT    VOID                  *Buffer
  );

BOOLEAN
BaldurUfsQuiesce (
  IN OUT BALDUR_UFS_TRANSPORT  *Transport
  );

EFI_STATUS
BaldurUfsFindBaldurEsp (
  IN OUT BALDUR_UFS_TRANSPORT  *Transport,
  OUT    BALDUR_GPT_PARTITION  *Partition
  );

#endif
