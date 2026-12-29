// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB323FU (SM8850P / Adreno 840v2, chip_id 0x44050a31) hardware registers,
// memory map, SMMU constants, preemption geometry, and Gen8 PM4 packet encoders.
#pragma once

#include <stdint.h>

/* ---- Physical windows (TB323FU / SM8850P DT) --------------------------------------- */
#define A840_GCC_PA                    0x00100000ull
#define A840_GCC_GPU_CFG_AHB           0x00071004u
#define A840_GCC_GEMNOC_GFX            0x00071010u
#define A840_GCC_GPLL0_VOTE            0x00052000u

#define A840_GPU_PA                    0x03D00000ull
#define A840_GPU_SIZE                  0x00040000u
#define A840_GMU_PA                    0x03D37000ull
#define A840_GMU_SIZE                  0x00068000u
#define A840_GPUCC_PA                  0x03D90000ull
#define A840_GPUCC_SIZE                0x00009800u
#define A840_CX_MISC_PA                0x03D9E000ull
#define A840_CX_MISC_SIZE              0x00002000u     /* Kaanapali DT cx_mem: 2 pages [0x3d9e000, 0x3da0000) */
#define A840_CX_MISC_SLICE_OFF         0x0000021Cu     /* 0x87 * 4: slice mask */
#define A840_CX_MISC_SW_FUSE_OFF       0x00001000u     /* 0x3d9f000: CX_MISC_SW_FUSE_VALUE (dword 0x27c00) */
#define A840_SMMU_PA                   0x03DA0000ull
#define A840_SMMU_SIZE                 0x00040000u
#define A840_CMDDB_PA                  0x81C60000ull
#define A840_CMDDB_SIZE                0x00020000u
#define A840_ZAP_PA                    0x9959A000ull
#define A840_ZAP_SIZE                  0x00002000ull
#define A840_ZAP_PAS                   13u

#define A840_GMU_REG(dw)               ((uint32_t)(A840_GPU_PA + 4ull * (uint64_t)(dw) - A840_GMU_PA))

/* ---- GIC interrupt ----------------------------------------------------------------- */
#define A840_GIC_GPU_INTID             332u            /* GIC_SPI 300 (32 + 300), level-high */

/* ---- Adreno 840v2 architectural parameters (TB323FU) ------------------------------- */
#define A840_CHIP_ID_BASE              0x44050A01u
#define A840_CHIP_ID_3SLICE            0x44050A31u
#define A840_GMU_CHIPID                0x08020100u
#define A840_NULL_GUARD_BYTES          0x00100000ull   /* 1 MiB read-only zero page at IOVA 0 */
#define A840_GMEM_BASE                 0x04000000ull   /* 64 MiB */
#define A840_GMEM_BYTES                (18u << 20)     /* 18 MiB GMEM (3 slices) */
#define A840_GMEM_WINDOW_BASE          0x04000000ull   /* Full GMEM exclusion window [64 MiB, 512 MiB) */
#define A840_GMEM_WINDOW_END           0x20000000ull
#define A840_GMEM_WINDOW_BYTES         (A840_GMEM_WINDOW_END - A840_GMEM_WINDOW_BASE)
#define A840_PREEMPT_RECORD_BASE       0x20000000ull   /* 4 records above GMEM exclusion, below 4 GiB */
#define A840_PREEMPT_RECORD_STRIDE     0x02000000ull   /* 32 MiB stride per ring */
#define A840_PWRUP_IOVA                0x00630000ull   /* Dedicated 4 KiB SQE pwrup_reglist page (kPrivRwPerm, WC) */
#define A840_PWRUP_BYTES               0x00001000u
#define A840_UCHE_TRAP_BASE            0x1FFFFFFFFF000ull
#define A840_HIGHEST_BANK_BIT          16u
#define A840_UBWC_SWIZZLE              6u
#define A840_UBWC_VERSION              6u
#define A840_MACROTILE_MODE            1u
#define A840_SHADER_PROCESSORS         6u              /* 3 slices x 2 SP/CCU */

/* ---- Ring & 4-ring CP preemption geometry (Linux drm/msm a8xx_catalog.c A840) ------ */
#define A840_RING_BYTES                0x00008000u     /* 32 KiB = 8192 dwords */
#define A840_RING_DWORDS               (A840_RING_BYTES / 4u)
#define A840_CP_RB_CNTL_VALUE          0x0000020Cu     /* BUFSZ=12 (32 KiB), BLKSZ=2 (32 B) */
#define A840_PREEMPT_RECORD_BYTES      (19708u * 1024u)/* 18 MiB GMEM + context save state */
#define A840_PREEMPT_RECORD_MAGIC      0xAE399D6Eu
#define A840_PREEMPT_SMMU_INFO_MAGIC   0x241350D5u
#define A840_PREEMPT_SMMU_INFO_ASID    0xDECAFBADu
#define A840_CP_CONTEXT_SWITCH_CNTL_VALUE 0x00000341u  /* level 1, uses_gmem, skip_save_restore, stop */

/* ---- memptrs layout (struct msm_rbmemptrs) ----------------------------------------- */
#define A840_MEMPTRS_RPTR              0u              /* +0  BR RPTR shadow */
#define A840_MEMPTRS_FENCE             4u              /* +4  BR completed fence */
#define A840_MEMPTRS_BV_RPTR           8u              /* +8  BV RPTR shadow */
#define A840_MEMPTRS_BV_FENCE          12u             /* +12 BV completed fence */

/* ---- GPUCC registers --------------------------------------------------------------- */
#define A840_GPUCC_SMMU_VOTE           0x7000u
#define A840_GPUCC_CX_GDSCR            0x9080u
#define A840_GPUCC_CX_GDS_HW           0x9094u
#define A840_GPUCC_AHB                 0x90BCu
#define A840_GPUCC_CX_GMU              0x90D4u
#define A840_GPUCC_CXO                 0x90E4u
#define A840_GPUCC_HUB_CX_INT          0x90E8u
#define A840_GPUCC_GMU_RCG             0x9318u
#define A840_GPUCC_HUB_RCG             0x93F0u
#define A840_CBCR_CLK_OFF              (1u << 31)
#define A840_CBCR_CLK_ENABLE           (1u << 0)
#define A840_GDSCR_PWR_ON              (1u << 31)

/* ---- SMMU (MMU-500 @ 0x03DA0000) --------------------------------------------------- */
#define A840_SMMU_SCR0                 0x000u
#define A840_SMMU_ID0                  0x020u
#define A840_SMMU_ID1                  0x024u
#define A840_SMMU_ID2                  0x028u
#define A840_SMMU_SGFSR                0x048u
#define A840_SMMU_SMR(n)               (0x800u + 4u * (uint32_t)(n))
#define A840_SMMU_S2CR(n)              (0xC00u + 4u * (uint32_t)(n))
#define A840_SMMU_PRR_CFG_LADDR        0x6008u
#define A840_SMMU_PRR_CFG_UADDR        0x600Cu
#define A840_SMMU_CB_SCTLR             0x000u
#define A840_SMMU_CB_ACTLR             0x004u
#define A840_SMMU_CB_TTBR0             0x020u
#define A840_SMMU_CB_FSR               0x058u
#define A840_SMMU_CB_FAR               0x060u
#define A840_SMMU_CB_FAR_HI            0x064u
#define A840_SMMU_CB_FSYNR0            0x068u
#define A840_SMMU_CB_FSYNR1            0x06Cu
#define A840_SMMU_CB_TLBIASID          0x610u
#define A840_SMMU_CB_TLBIALL           0x618u
#define A840_SMMU_CB_TLBIVAL           0x620u
#define A840_SMMU_CB_TLBSYNC           0x7F0u
#define A840_SMMU_CB_TLBSTATUS         0x7F4u
#define A840_SMMU_ACTLR_DEFAULT        0x32Bu
#define A840_SMMU_ACTLR_PRR            (1u << 5)
#define A840_SMMU_FSR_FAULT_MASK       (~0x400u)       /* exclude format bits */
#define A840_SMMU_GMU_SID              5u
#define A840_SMMU_GMU_BANK             1u
#define A840_SMMU_GMU_ASID             1u
#define A840_SMMU_GMU_SLOT             2u
#define A840_SMMU_GPU_SID              0u
#define A840_SMMU_LPAC_SID             1u
#define A840_SMMU_GPU_BANK             0u
#define A840_SMMU_GPU_ASID             2u
#define A840_SMMU_GPU_SLOT             3u
#define A840_SMMU_LPAC_SLOT            4u
#define A840_SMMU_TLBI_PAGE_LIMIT      512u
#define A840_GPU_INPUT_BITS            39u

/* ---- RBBM & CP registers (GPU dword offsets) --------------------------------------- */
#define A8XX_RBBM_GBIF_HALT            0x0000Au
#define A8XX_RBBM_GBIF_HALT_ACK        0x0000Bu
#define A8XX_RBBM_STATUS               0x00012u
#define A8XX_RBBM_STATUS1              0x00013u
#define A8XX_RBBM_INTERFACE_HANG_INT_CNTL 0x0002Fu
#define A8XX_RBBM_INT_CLEAR_CMD        0x00061u
#define A8XX_RBBM_INT_0_MASK           0x00062u
#define A8XX_RBBM_INT_0_STATUS         0x0006Au
#define A8XX_RBBM_PERFCTR_GPU_BUSY_MASKED 0x0019Eu
#define A8XX_RBBM_PERFCTR_SRAM_INIT_STATUS 0x0019Fu
#define A8XX_RBBM_PERFCTR_SRAM_INIT_CMD 0x00449u
#define A8XX_RBBM_PERFCTR_CNTL         0x00460u
#define A8XX_RBBM_SLICE_PERFCTR_CNTL   0x00500u
#define A8XX_RBBM_SLICE_INTERFACE_HANG_INT_CNTL 0x0058Fu
#define A8XX_RBBM_SLICE_PERFCTR_SRAM_INIT_CMD 0x005E8u
#define A8XX_RBBM_SECVID_TSB_TRUSTED_BASE 0x0F800u
#define A8XX_RBBM_SECVID_TSB_TRUSTED_SIZE 0x0F802u
#define A8XX_RBBM_SECVID_TSB_CNTL      0x0F803u

#define A8XX_RBBM_INT_0_CP_AHB_ERROR   (1u << 1)
#define A8XX_RBBM_INT_0_CP_SW          (1u << 8)
#define A8XX_RBBM_INT_0_CP_HW_ERROR    (1u << 9)
#define A8XX_RBBM_INT_0_PM4CPINTERRUPT (1u << 15)
#define A8XX_RBBM_INT_0_CP_RB_DONE_TS  (1u << 17)
#define A8XX_RBBM_INT_0_CP_CACHE_FLUSH_TS (1u << 20)
#define A8XX_RBBM_INT_0_HANG_DETECT    (1u << 23)
#define A8XX_RBBM_INT_0_UCHE_OOB_ACCESS (1u << 24)
#define A8XX_RBBM_INT_0_UCHE_TRAP_INTR (1u << 25)
#define A8XX_RBBM_INT_0_TSBWRITEERROR  (1u << 28)
#define A8XX_RBBM_INT_0_SWFUSEVIOLATION (1u << 29)
#define A8XX_INT_MASK                  0x33D283C2u
#define A8XX_INT_FATAL                 (A8XX_RBBM_INT_0_CP_HW_ERROR | A8XX_RBBM_INT_0_HANG_DETECT)

#define A8XX_CP_RB_BASE                0x00800u
#define A8XX_CP_RB_CNTL                0x00802u
#define A8XX_CP_RB_RPTR_ADDR           0x00804u
#define A8XX_CP_RB_RPTR                0x00806u
#define A8XX_CP_RB_WPTR                0x00807u
#define A8XX_CP_RB_RPTR_ADDR_BV        0x00808u
#define A8XX_CP_RB_RPTR_BV             0x0080Au
#define A8XX_CP_SQE_CNTL               0x00815u
#define A8XX_CP_SQE_INSTR_BASE         0x00816u
#define A8XX_CP_APERTURE_CNTL_HOST     0x0081Cu
#define A8XX_CP_SCRATCH_GLOBAL(i)      (0x0082Au + (uint32_t)(i))
#define A8XX_CP_RL_ERROR_DETAILS_0     0x00840u
#define A8XX_CP_RL_ERROR_DETAILS_1     0x00841u
#define A8XX_CP_APRIV_CNTL_PIPE        0x0084Du
#define A8XX_CP_PROTECT_CNTL_PIPE      0x0084Eu
#define A8XX_CP_PROTECT_STATUS_PIPE    0x0084Fu
#define A8XX_CP_PROTECT_GLOBAL(i)      (0x00850u + (uint32_t)(i))
#define A8XX_CP_PROTECT_PIPE(i)        (0x008A0u + (uint32_t)(i))
#define A8XX_CP_PROTECT_PIPE_LAST      0x008AFu
#define A8XX_CP_HW_FAULT_STATUS_PIPE   0x008B3u
#define A8XX_CP_HW_FAULT_MASK_PIPE     0x008B4u
#define A8XX_CP_INTERRUPT_STATUS_GLOBAL 0x008B5u
#define A8XX_CP_INTERRUPT_MASK_GLOBAL  0x008B6u
#define A8XX_CP_INTERRUPT_STATUS_PIPE  0x008B7u
#define A8XX_CP_INTERRUPT_MASK_PIPE    0x008B8u
#define A8XX_CP_PIPE_STATUS_PIPE       0x008B9u
#define A8XX_CP_SQE_STATUS_PIPE        0x008BBu
#define A8XX_CP_CONTEXT_SWITCH_CNTL    0x008C0u
#define A8XX_CP_CONTEXT_SWITCH_SMMU_INFO 0x008C1u
#define A8XX_CP_CONTEXT_SWITCH_PRIV_NON_SECURE_RESTORE_ADDR 0x008C3u
#define A8XX_CP_PERFCTR_CP_SEL(i)      (0x008D0u + (uint32_t)(i))
#define A8XX_CP_ALWAYS_ON_COUNTER      0x008E7u
#define A8XX_CP_ALWAYS_ON_COUNTER_HI   0x008E8u
#define A8XX_CP_IB1_BASE               0x00900u
#define A8XX_CP_IB1_REM_SIZE           0x00902u
#define A8XX_CP_IB2_BASE               0x00904u
#define A8XX_CP_IB2_REM_SIZE           0x00906u

#define A8XX_CP_CONTEXT_SWITCH_CNTL_STOP (1u << 0)
#define A8XX_CP_CONTEXT_SWITCH_CNTL_BUSY (1u << 4)

#define A8XX_PIPE_NONE                 0u
#define A8XX_PIPE_BR                   1u
#define A8XX_PIPE_BV                   2u
#define A8XX_PIPE_LPAC                 3u
#define A8XX_PIPE_AQE0                 4u
#define A8XX_PIPE_AQE1                 5u
#define A8XX_PIPE_DDE_BR               6u
#define A8XX_PIPE_DDE_BV               7u
#define A8XX_CP_APERTURE_PIPE(p)       (((uint32_t)(p) & 0xFu) << 12)
#define A8XX_CP_APERTURE_PIPE_SLICE(p, s) \
    ((((uint32_t)(p) & 0xFu) << 12) | (((uint32_t)(s) & 0x7u) << 16))

#define A8XX_UCHE_MODE_CNTL            0x00E01u
#define A8XX_UCHE_CLIENT_PF            0x00E11u
#define A8XX_UCHE_CCHE_GC_GMEM_RANGE_MIN 0x00F08u
#define A8XX_RB_RBP_CNTL               0x08E01u
#define A8XX_RB_DBG_ECO_CNTL           0x08E04u
#define A8XX_RB_CCU_CNTL               0x08E07u
#define A8XX_RB_GC_GMEM_PROTECT        0x08E09u
#define A840_RB_GC_GMEM_PROTECT_VALUE  ((A840_GMEM_BYTES / 4096u) << 16) /* 0x12000000 */
#define A8XX_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE 0x08E50u
#define A8XX_SP_HLSQ_GC_GMEM_RANGE_MIN 0x0AE10u
#define A8XX_SP_READ_SEL               0x0AE6Du
#define A8XX_GBIF_CX_CONFIG            0x03C00u
#define A8XX_GBIF_QSB_SIDE0            0x03C03u
#define A8XX_GBIF_HALT                 0x03C45u
#define A8XX_GBIF_HALT_ACK             0x03C46u
#define A8XX_GBIF_HALT_CLIENT          (1u << 0)
#define A8XX_GBIF_HALT_ARB             (1u << 1)
#define A8XX_RBBM_GBIF_HALT_GX         (1u << 0)

/* ---- GMU & CX_MISC registers (GPU dword offsets) ----------------------------------- */
#define A8XX_GMU_CM3_ITCM_START        0x1B400u
#define A8XX_GMU_CM3_DTCM_START        0x1C400u
#define A8XX_GMU_CORE_FW_VERSION       0x1D3F8u
#define A8XX_GMU_ICACHE_CONFIG         0x1F400u
#define A8XX_GMU_DCACHE_CONFIG         0x1F401u
#define A8XX_GMU_SYS_BUS_CONFIG        0x1F40Fu
#define A8XX_GMU_MRC_GBIF_QOS_CTRL     0x1F50Bu
#define A8XX_GMUCX_PWR_COL_PREEMPTION_KEEPALIVE 0x1F7E5u
#define A8XX_GMUCX_GFX_PWR_CLK_STATUS  0x1F7E8u
#define A8XX_GMUCX_RPMH_POWER_STATE    0x1F7E9u
#define A8XX_GMU_CX_FAL_INTF           0x1F7ECu
#define A8XX_GMU_CX_FALNEXT_INTF       0x1F7EDu
#define A8XX_GMU_CM3_SYSRESET          0x1F800u
#define A8XX_GMU_CM3_BOOT_CONFIG       0x1F801u
#define A8XX_GMU_CM3_FW_INIT_RESULT    0x1F81Cu
#define A8XX_GMU_CM3_CFG               0x1F82Du
#define A8XX_GMU_HFI_CTRL_STATUS       0x1F980u
#define A8XX_GMU_HFI_QTBL_INFO         0x1F984u
#define A8XX_GMU_HFI_QTBL_ADDR         0x1F985u
#define A8XX_GMU_HFI_CTRL_INIT         0x1F986u
#define A8XX_GMU_GMU2HOST_INTR_CLR     0x1F991u
#define A8XX_GMU_GMU2HOST_INTR_INFO    0x1F992u
#define A8XX_GMU_GMU2HOST_INTR_MASK    0x1F993u
#define A8XX_GMU_HOST2GMU_INTR_SET     0x1F994u
#define A8XX_GMU_GENERAL_8             0x1F9C8u
#define A8XX_GMU_GENERAL_9             0x1F9C9u
#define A8XX_GMU_GENERAL_10            0x1F9CAu
#define A8XX_GMU_POWER_COUNTER_ENABLE  0x1FC10u
#define A8XX_GMU_POWER_COUNTER_SELECT_XO0 0x1FC40u
#define A8XX_GMU_POWER_COUNTER_SELECT_XO1 0x1FC41u
#define A8XX_GMU_POWER_COUNTER_XO0_L   0x1FCA0u
#define A8XX_GMU_POWER_COUNTER_XO0_H   0x1FCA1u
#define A8XX_GMU_POWER_COUNTER_XO1_L   0x1FCA2u
#define A8XX_GMU_POWER_COUNTER_XO1_H   0x1FCA3u
#define A8XX_GMU_AO_HOST_INTR_STATUS   0x23B05u
#define A8XX_GMU_AO_GPU_CX_BUSY_STATUS 0x23B0Cu
#define A8XX_GMU_AO_GPU_CX_BUSY_MASK   0x23B0Eu
#define A8XX_GMU_AHB_FENCE_RANGE_0     0x23B11u
#define A8XX_GMU_AHB_FENCE_STATUS      0x23B13u
#define A8XX_AHB_FENCE_WRITEDROPPED0   (1u << 0)
#define A8XX_AHB_FENCE_WRITEDROPPED1   (1u << 1)

#define A8XX_CX_MISC_SW_FUSE_VALUE     0x27C00u
#define A8XX_CX_MISC_SW_FUSE_RAYTRACING (1u << 2)

/* ---- PM4 opcodes & events (adreno_pm4.xml, Gen8) ----------------------------------- */
#define A8XX_PM4_CP_NOP                0x10u
#define A8XX_PM4_CP_WAIT_MEM_WRITES    0x12u
#define A8XX_PM4_CP_WAIT_TIMESTAMP     0x14u
#define A8XX_PM4_CP_THREAD_CONTROL     0x17u
#define A8XX_PM4_CP_RESET_CONTEXT_STATE 0x1Fu
#define A8XX_PM4_CP_WAIT_FOR_IDLE      0x26u
#define A8XX_PM4_CP_WAIT_REG_MEM       0x3Cu
#define A8XX_PM4_CP_MEM_WRITE          0x3Du
#define A8XX_PM4_CP_REG_TO_MEM         0x3Eu
#define A8XX_PM4_CP_INDIRECT_BUFFER    0x3Fu
#define A8XX_PM4_CP_EVENT_WRITE7       0x46u
#define A8XX_PM4_CP_ME_INIT            0x48u
#define A8XX_PM4_CP_SET_AMBLE          0x55u
#define A8XX_PM4_CP_SET_PSEUDO_REG     0x56u
#define A8XX_PM4_CP_SET_PROTECTED_MODE 0x5Fu
#define A8XX_PM4_CP_SET_MARKER         0x65u
#define A8XX_PM4_CP_SET_SECURE_MODE    0x66u
#define A8XX_PM4_CP_CONTEXT_SWITCH_YIELD 0x6Bu

#define A8XX_CP_THREAD_BR              1u
#define A8XX_CP_THREAD_BV              2u
#define A8XX_CP_THREAD_BOTH            3u
#define A8XX_CP_THREAD_SYNC            (1u << 31)

#define A8XX_CP_SET_MARKER_IFPC_ENABLE  0x100u
#define A8XX_CP_SET_MARKER_IFPC_DISABLE 0x101u
#define A8XX_CP_SET_MARKER_IB1LIST_START 0x0Du
#define A8XX_CP_SET_MARKER_IB1LIST_END   0x0Eu

#define A8XX_EVENT_CCU_INVALIDATE_DEPTH 0x18u
#define A8XX_EVENT_CCU_INVALIDATE_COLOR 0x19u
#define A8XX_EVENT_LRZ_CACHE_FLUSH     0x26u
#define A8XX_EVENT_CACHE_CLEAN         0x31u
#define A8XX_EVENT_CACHE_FLUSH7        0x32u
#define A8XX_EVENT_CACHE_INVALIDATE7   0x33u
#define A8XX_CP_EVENT_WRITE7_WRITE_ENABLED (1u << 27)
#define A8XX_CP_EVENT_WRITE7_IRQ       (1u << 31)

#define A8XX_PSEUDO_REG_SMMU_INFO      0u
#define A8XX_PSEUDO_REG_NON_SECURE_SAVE_ADDR 1u
#define A8XX_PSEUDO_REG_NON_PRIV_SAVE_ADDR 3u
#define A8XX_PSEUDO_REG_COUNTER        4u
#define A8XX_CP_SET_AMBLE_KMD(words)   ((3u << 20) | ((uint32_t)(words) & 0xFFFFFu))
#define A8XX_CP_REG_TO_MEM_64(reg)     ((1u << 30) | (2u << 18) | ((uint32_t)(reg) & 0x3FFFFu))

static inline uint32_t a840Pm4OddParity(uint32_t v)
{
    return (~(uint32_t)__builtin_popcount(v)) & 1u;
}

static inline uint32_t a840Pm4Type4(uint32_t reg, uint32_t count)
{
    return (4u << 28) | (a840Pm4OddParity(reg) << 27) | ((reg & 0x3FFFFu) << 8) |
           (a840Pm4OddParity(count) << 7) | (count & 0x7Fu);
}

static inline uint32_t a840Pm4Type7(uint32_t opcode, uint32_t count)
{
    return (7u << 28) | (a840Pm4OddParity(opcode) << 23) | ((opcode & 0x7Fu) << 16) |
           (a840Pm4OddParity(count) << 15) | (count & 0x3FFFu);
}
