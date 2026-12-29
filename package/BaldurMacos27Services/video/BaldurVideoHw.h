/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * BALDUR (TB323FU / SM8850P / Canoe v2 / Kaanapali) Iris VPU 4.0 hardware contract.
 * Verified against stock Canoe v2 DTB (vendor_boot_a @ 0xce1281), Linux mainline
 * videocc-kaanapali.c / iris_vpu4x.c / ubwc_config.c, and tb323fu-linux patches
 * 0084..0095, 0111, 0112, 0206.
 */
#ifndef BALDUR_VIDEO_HW_H
#define BALDUR_VIDEO_HW_H

#include <stdint.h>

/* MMIO physical windows */
#define BALDUR_VPU_BASE                 0x02000000ULL
#define BALDUR_VPU_SIZE                 0x000f0000u
#define BALDUR_VIDEO_CC_BASE            0x020f0000ULL
#define BALDUR_VIDEO_CC_SIZE            0x00010000u
/* GCC video branch CBCRs sit within one 4 KiB page at 0x00132000 (0x04/0x18/0x2c/0x40). */
#define BALDUR_GCC_VIDEO_BASE           0x00132000ULL
#define BALDUR_GCC_VIDEO_SIZE           0x00001000u
#define BALDUR_GCC_VIDEO_AHB_OFF        0x04u
#define BALDUR_GCC_VIDEO_AXI0_OFF       0x18u
#define BALDUR_GCC_VIDEO_AXI1_OFF       0x2cu
#define BALDUR_GCC_VIDEO_XO_OFF         0x40u

/* APPS SMMU (Canoe v2 DTB: 0x15000000 size 0x100000, 4 KiB stride, 128 pages) */
#define BALDUR_VIDEO_SMMU_BASE          0x15000000ULL
#define BALDUR_VIDEO_SMMU_SIZE          0x00100000u
#define BALDUR_VIDEO_SID_COUNT          4u
#define BALDUR_VIDEO_SID_0              0x1940u  /* non_secure_cb */
#define BALDUR_VIDEO_SID_1              0x1943u  /* non_secure_pixel_cb */
#define BALDUR_VIDEO_SID_2              0x1944u  /* non_secure_cb */
#define BALDUR_VIDEO_SID_3              0x1a20u  /* non_secure_cb */

/* Carveout & PAS (Canoe v2 DTB video_region@9a600000, PAS 9, vpu40_2v.mbn) */
#define BALDUR_VIDEO_CARVEOUT_PA        0x9a600000ULL
#define BALDUR_VIDEO_CARVEOUT_SIZE      0x00800000ULL
#define BALDUR_VIDEO_PAS_ID             9u
#define BALDUR_VIDEO_SPI                174u
#define BALDUR_VIDEO_INTID              (32u + BALDUR_VIDEO_SPI) /* 206 */
#define BALDUR_VIDEO_NUM_VPP_PIPES      2u

/* SCM service & command IDs (through WujiAudioPas wuji_audio_scm) */
#define BALDUR_SCM_SVC_BOOT             0x01u
#define BALDUR_SCM_BOOT_SET_REMOTE      0x0au
#define BALDUR_SCM_SVC_PIL              0x02u
#define BALDUR_SCM_PAS_AUTH_AND_RESET   0x05u
#define BALDUR_SCM_PAS_SHUTDOWN         0x06u
#define BALDUR_SCM_PAS_IS_SUPPORTED     0x07u
#define BALDUR_SCM_SVC_MP               0x0cu
#define BALDUR_SCM_MP_VIDEO_VAR         0x08u

/* Kaanapali 2-region TZ CP config (iris_platform_kaanapali.h) */
#define BALDUR_CP_REGION1_ID            1ULL
#define BALDUR_CP_REGION1_START         0x01000000ULL
#define BALDUR_CP_REGION1_SIZE          0x24800000ULL
#define BALDUR_CP_REGION2_ID            5ULL
#define BALDUR_CP_REGION2_START         0x25800000ULL
#define BALDUR_CP_REGION2_SIZE          0xda400000ULL

/* RPMh operating floors (mmcx.lvl must stay >= display NOM_L1 0x140) */
#define BALDUR_VIDEO_MXC_LEVEL          0x100u   /* NOM */
#define BALDUR_VIDEO_MMCX_LEVEL         0x140u   /* NOM_L1 display floor */

/* VPU EFUSE monitor bits (WRAPPER_EFUSE_MONITOR @ 0xb0008) */
#define BALDUR_VPU_EFUSE_OFF            0xb0008u
#define BALDUR_EFUSE_DISABLE_APV        (1u << 27)
#define BALDUR_EFUSE_DISABLE_VPP1       (1u << 28)
#define BALDUR_EFUSE_DISABLE_VPP0       (1u << 29)

/* IOVA window (strictly above protected [0x0, 0x25800000) and below 0xe0000000) */
#define BALDUR_VIDEO_ZEROCOPY_BASE      0x40000000u
#define BALDUR_VIDEO_ZEROCOPY_END       0x80000000u
#define BALDUR_VIDEO_ZEROCOPY_BYTES     (BALDUR_VIDEO_ZEROCOPY_END - BALDUR_VIDEO_ZEROCOPY_BASE)
#define BALDUR_VIDEO_IOVA_BASE          0x80000000u
#define BALDUR_VIDEO_ARENA_BASE         0x80400000u
#define BALDUR_VIDEO_IOVA_LIMIT         0xe0000000u
#define BALDUR_VIDEO_ARENA_BYTES        (BALDUR_VIDEO_IOVA_LIMIT - BALDUR_VIDEO_ARENA_BASE)

/* HFI Gen2 UC region geometry */
#define BALDUR_HFI_QTBL_BYTES           456u     /* 288 + 3 * 56 */
#define BALDUR_HFI_QUEUE_BYTES          (1024u * 64u * 16u) /* 1 MiB per queue */
#define BALDUR_HFI_QUEUE_COUNT          3u
#define BALDUR_HFI_QAREA_BYTES          ((BALDUR_HFI_QTBL_BYTES + BALDUR_HFI_QUEUE_COUNT * BALDUR_HFI_QUEUE_BYTES + 4095u) & ~4095u) /* 0x301000 */
#define BALDUR_HFI_SFR_OFFSET           BALDUR_HFI_QAREA_BYTES
#define BALDUR_HFI_SFR_BYTES            4096u
#define BALDUR_HFI_UC_BACKED_BYTES      (BALDUR_HFI_QAREA_BYTES + BALDUR_HFI_SFR_BYTES) /* 0x302000 */
#define BALDUR_HFI_UC_DECLARED_BYTES    0x00400000u /* 4 MiB aligned */

/* HFI Gen2 wire constants */
#define BALDUR_HFI_HEADER_BYTES         32u
#define BALDUR_HFI_PACKET_BYTES         32u
#define BALDUR_HFI_CORE_PKT_BYTES       4096u
#define BALDUR_HFI_DFLT_QHDR            0x0101u

#define BALDUR_HFI_CMD_INIT             0x01000001u
#define BALDUR_HFI_CMD_POWER_COLLAPSE   0x01000002u
#define BALDUR_HFI_PROP_IMAGE_VERSION   0x03000001u
#define BALDUR_HFI_PROP_INTRA_FRAME_PC  0x03000002u
#define BALDUR_HFI_PROP_UBWC_MAX_CH     0x03000003u
#define BALDUR_HFI_PROP_UBWC_MAL        0x03000004u
#define BALDUR_HFI_PROP_UBWC_HBB        0x03000005u
#define BALDUR_HFI_PROP_UBWC_SWZL1      0x03000006u
#define BALDUR_HFI_PROP_UBWC_SWZL2      0x03000007u
#define BALDUR_HFI_PROP_UBWC_SWZL3      0x03000008u
#define BALDUR_HFI_PROP_UBWC_SPREAD     0x03000009u
#define BALDUR_HFI_SYS_ERR_BEGIN        0x05000000u
#define BALDUR_HFI_SYS_ERR_END          0x05ffffffu

#define BALDUR_HFI_HOST_INTR            1u
#define BALDUR_HFI_HOST_RESPONSE        2u
#define BALDUR_HFI_HOST_NON_DISCARD     4u
#define BALDUR_HFI_HOST_GET_PROP        8u
#define BALDUR_HFI_FW_SUCCESS           1u
#define BALDUR_HFI_FW_SYS_ERROR         8u
#define BALDUR_HFI_PAYLOAD_NONE         0u
#define BALDUR_HFI_PAYLOAD_U32          1u
#define BALDUR_HFI_PORT_NONE            0u
#define BALDUR_HFI_ARCH_LX              1u
#define BALDUR_HFI_VERSION_CHARS        128u

/* SM8850P UBWC 6.0 HBB=16 parameters (Linux ubwc_config.c) */
#define BALDUR_UBWC_MAX_CHANNELS        8u
#define BALDUR_UBWC_MAL_LENGTH          32u
#define BALDUR_UBWC_HBB                 16u
#define BALDUR_UBWC_SWZL1               0u
#define BALDUR_UBWC_SWZL2               1u
#define BALDUR_UBWC_SWZL3               1u
#define BALDUR_UBWC_BANK_SPREAD         1u

#endif /* BALDUR_VIDEO_HW_H */
