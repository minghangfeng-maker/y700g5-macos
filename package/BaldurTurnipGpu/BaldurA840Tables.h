// SPDX-License-Identifier: BSD-2-Clause-Patent
// Adreno 840v2 (SM8850P / Kaanapali, chip_id 0x44050a31) hw_init & SQE pwrup_reglist tables.
// Generated verbatim from Linux mainline drm/msm:
//   - drivers/gpu/drm/msm/adreno/a8xx_catalog.c (a840_nonctxt_regs, a840_ifpc_reglist,
//     a840_pwrup_reglist, a840_dyn_pwrup_reglist)
//   - drivers/gpu/drm/msm/adreno/catalog/adreno_kaanapali.h (kaanapali_protect_regs)
#pragma once

#include <stddef.h>
#include <stdint.h>

struct BaldurA840PipeReg {
    uint32_t off;
    uint32_t val;
    uint32_t pipes;
};

struct BaldurA840DynReg {
    uint32_t off;
    uint32_t pipes;
};

static constexpr uint32_t baldurA840ProtRo(uint32_t reg, uint32_t len)
{
    return ((len & 0x1FFFu) << 18) | (reg & 0x3FFFFu);
}

static constexpr uint32_t baldurA840ProtNa(uint32_t reg, uint32_t len)
{
    return (1u << 31) | baldurA840ProtRo(reg, len);
}

/* Exact Linux a840_nonctxt_regs (51 entries; RB_GC_GMEM_PROTECT 0x08e09 is intentionally
 * omitted here and written on PIPE_BR ONLY after CP_SET_SECURE_MODE(0)). */
static constexpr BaldurA840PipeReg kA840NonCtxt[] = {
    {0x00814u, 0x00000101u, 0x01u}, /* REG_A8XX_CP_SMMU_STREAM_ID_LPAC */
    {0x08702u, 0x00000800u, 0x06u}, /* REG_A8XX_GRAS_DBG_ECO_CNTL */
    {0x08600u, 0x00200000u, 0x06u}, /* REG_A8XX_GRAS_TSEFE_DBG_ECO_CNTL */
    {0x09E0Au, 0x00000001u, 0x06u}, /* REG_A6XX_PC_AUTO_VERTEX_STRIDE */
    {0x09E0Du, 0x10010000u, 0x06u}, /* REG_A8XX_PC_VIS_STREAM_CNTL */
    {0x09E64u, 0x00000002u, 0x06u}, /* REG_A8XX_PC_CONTEXT_SWITCH_STABILIZE_CNTL_1 */
    {0x09E50u, 0x00000003u, 0x06u}, /* REG_A8XX_PC_CHICKEN_BITS_1 */
    {0x09F20u, 0x00000200u, 0x06u}, /* REG_A8XX_PC_CHICKEN_BITS_2 */
    {0x09E22u, 0x00500000u, 0x06u}, /* REG_A8XX_PC_CHICKEN_BITS_3 */
    {0x09E23u, 0x00500050u, 0x06u}, /* REG_A8XX_PC_CHICKEN_BITS_4 */
    {0x08E01u, 0x00000060u, 0x06u}, /* REG_A6XX_RB_RBP_CNTL */
    {0x08E07u, 0x00000068u, 0x02u}, /* REG_A7XX_RB_CCU_CNTL */
    {0x08E04u, 0x00020000u, 0x06u}, /* REG_A6XX_RB_DBG_ECO_CNTL */
    {0x08E06u, 0x00002200u, 0x02u}, /* REG_A7XX_RB_CCU_DBG_ECO_CNTL */
    {0x08F01u, 0x00000007u, 0x02u}, /* REG_A8XX_RB_RESOLVE_PREFETCH_CNTL */
    {0x08E28u, 0x00004000u, 0x02u}, /* REG_A8XX_RB_CMP_DBG_ECO_CNTL */
    {0x00440u, 0x00000001u, 0x01u}, /* REG_A8XX_RBBM_NC_MODE_CNTL */
    {0x00500u, 0x00000001u, 0x01u}, /* REG_A8XX_RBBM_SLICE_PERFCTR_CNTL */
    {0x005ECu, 0x00000001u, 0x01u}, /* REG_A8XX_RBBM_SLICE_NC_MODE_CNTL */
    {0x0007Du, 0x70809060u, 0x01u}, /* REG_A8XX_RBBM_POWER_UP_RESET_SW_OVERRIDE */
    {0x0007Eu, 0x30000000u, 0x01u}, /* REG_A8XX_RBBM_POWER_UP_RESET_SW_BV_OVERRIDE */
    {0x00010u, 0x00000030u, 0x01u}, /* REG_A8XX_RBBM_WAIT_IDLE_CLOCKS_CNTL */
    {0x00011u, 0x00000030u, 0x01u}, /* REG_A8XX_RBBM_WAIT_IDLE_CLOCKS_CNTL2 */
    {0x0002Fu, 0x0FFFFFFFu, 0x01u}, /* REG_A8XX_RBBM_INTERFACE_HANG_INT_CNTL */
    {0x00008u, 0x22122212u, 0x01u}, /* REG_A8XX_RBBM_GBIF_CLIENT_QOS_CNTL */
    {0x0009Du, 0x00000040u, 0x01u}, /* REG_A8XX_RBBM_CGC_P2S_CNTL */
    {0x0AE03u, 0x04000000u, 0x01u}, /* REG_A6XX_SP_CHICKEN_BITS */
    {0x0AE05u, 0x00000008u, 0x01u}, /* REG_A8XX_SP_SS_CHICKEN_BITS_0 */
    {0x0AE09u, 0x00C20800u, 0x01u}, /* REG_A7XX_SP_CHICKEN_BITS_2 */
    {0x0AE0Au, 0x00300000u, 0x01u}, /* REG_A7XX_SP_CHICKEN_BITS_3 */
    {0x0AE0Bu, 0x00000002u, 0x01u}, /* REG_A8XX_SP_CHICKEN_BITS_4 */
    {0x0AE0Fu, 0x0000003Fu, 0x01u}, /* REG_A6XX_SP_PERFCTR_SHADER_MASK */
    {0x0AE6Cu, 0x00004000u, 0x01u}, /* REG_A7XX_SP_HLSQ_DBG_ECO_CNTL */
    {0x0AE73u, 0x00020000u, 0x01u}, /* REG_A7XX_SP_HLSQ_DBG_ECO_CNTL_1 */
    {0x0AE74u, 0x01000000u, 0x01u}, /* REG_A7XX_SP_HLSQ_DBG_ECO_CNTL_2 */
    {0x0AE76u, 0x00000080u, 0x01u}, /* REG_A8XX_SP_HLSQ_DBG_ECO_CNTL_3 */
    {0x0AE6Bu, 0x00000080u, 0x01u}, /* REG_A7XX_SP_HLSQ_TIMEOUT_THRESHOLD_DP */
    {0x0AE6Du, 0x0001FF00u, 0x01u}, /* REG_A7XX_SP_READ_SEL */
    {0x0B600u, 0x10100000u, 0x01u}, /* REG_A6XX_TPL1_DBG_ECO_CNTL */
    {0x0B602u, 0x06000720u, 0x01u}, /* REG_A6XX_TPL1_DBG_ECO_CNTL1 */
    {0x00E01u, 0x80080000u, 0x01u}, /* REG_A6XX_UCHE_MODE_CNTL */
    {0x00F01u, 0x00001000u, 0x01u}, /* REG_A8XX_UCHE_CCHE_MODE_CNTL */
    {0x00F02u, 0x00000800u, 0x01u}, /* REG_A8XX_UCHE_CCHE_CACHE_WAYS */
    {0x00E12u, 0x010240E0u, 0x01u}, /* REG_A8XX_UCHE_GBIF_GX_CONFIG */
    {0x00E10u, 0x00000020u, 0x01u}, /* REG_A8XX_UCHE_VARB_IDLE_TIMEOUT */
    {0x0A600u, 0x00008000u, 0x06u}, /* REG_A7XX_VFD_DBG_ECO_CNTL */
    {0x0A639u, 0x00500050u, 0x06u}, /* REG_A8XX_VFD_CB_BV_THRESHOLD */
    {0x0A63Au, 0x00600060u, 0x06u}, /* REG_A8XX_VFD_CB_BR_THRESHOLD */
    {0x0A63Bu, 0x00200020u, 0x06u}, /* REG_A8XX_VFD_CB_BUSY_REQ_CNT */
    {0x0A63Cu, 0x00000020u, 0x06u}, /* REG_A8XX_VFD_CB_LP_REQ_CNT */
    {0x09741u, 0x00000001u, 0x06u}, /* REG_A8XX_VPC_FLATSHADE_MODE_CNTL */
};
static_assert(sizeof(kA840NonCtxt) / sizeof(kA840NonCtxt[0]) == 51u, "a840_nonctxt_regs count");

/* Exact Linux kaanapali_protect_regs (68 entries: 0..63 global, 64..67 PIPE[0..3], 67 -> PIPE[15]). */
static constexpr uint32_t kA840Protect[] = {
    baldurA840ProtRo(0x00008u, 0x039Bu),
    baldurA840ProtRo(0x003B4u, 0x008Bu),
    baldurA840ProtNa(0x00440u, 0x0000u),
    baldurA840ProtNa(0x00449u, 0x0016u),
    baldurA840ProtRo(0x00580u, 0x005Fu),
    baldurA840ProtNa(0x005E8u, 0x0117u),
    baldurA840ProtRo(0x0074Au, 0x0005u),
    baldurA840ProtRo(0x00759u, 0x001Bu),
    baldurA840ProtNa(0x00775u, 0x000Au),
    baldurA840ProtRo(0x00789u, 0x0000u),
    baldurA840ProtRo(0x0078Cu, 0x0013u),
    baldurA840ProtNa(0x00800u, 0x0029u),
    baldurA840ProtNa(0x00837u, 0x0099u),
    baldurA840ProtRo(0x008E7u, 0x00C9u),
    baldurA840ProtNa(0x008ECu, 0x00C3u),
    baldurA840ProtNa(0x009B1u, 0x0250u),
    baldurA840ProtNa(0x00C07u, 0x0008u),
    baldurA840ProtRo(0x00CE0u, 0x0001u),
    baldurA840ProtRo(0x00DF0u, 0x0000u),
    baldurA840ProtNa(0x00DF1u, 0x0000u),
    baldurA840ProtNa(0x00E01u, 0x0000u),
    baldurA840ProtNa(0x00E03u, 0x001Cu),
    baldurA840ProtNa(0x00E40u, 0x00DFu),
    baldurA840ProtNa(0x03C00u, 0x00C5u),
    baldurA840ProtRo(0x03CC6u, 0x0039u),
    baldurA840ProtNa(0x03D00u, 0x1FFFu),
    baldurA840ProtNa(0x08600u, 0x000Fu),
    baldurA840ProtNa(0x08700u, 0x000Fu),
    baldurA840ProtNa(0x08740u, 0x00BFu),
    baldurA840ProtNa(0x08E00u, 0x000Fu),
    baldurA840ProtNa(0x08E3Bu, 0x00C4u),
    baldurA840ProtRo(0x08F00u, 0x0000u),
    baldurA840ProtNa(0x08F01u, 0x0002u),
    baldurA840ProtNa(0x08F20u, 0x019Fu),
    baldurA840ProtNa(0x09600u, 0x006Fu),
    baldurA840ProtNa(0x09680u, 0x000Fu),
    baldurA840ProtNa(0x09740u, 0x000Fu),
    baldurA840ProtNa(0x09770u, 0x008Fu),
    baldurA840ProtRo(0x0981Au, 0x02E5u),
    baldurA840ProtNa(0x09E00u, 0x002Fu),
    baldurA840ProtNa(0x09E50u, 0x00AFu),
    baldurA840ProtNa(0x09F20u, 0x00DFu),
    baldurA840ProtNa(0x0A600u, 0x000Fu),
    baldurA840ProtNa(0x0A630u, 0x01CFu),
    baldurA840ProtNa(0x0A82Eu, 0x0000u),
    baldurA840ProtNa(0x0AE00u, 0x0000u),
    baldurA840ProtNa(0x0AE02u, 0x0004u),
    baldurA840ProtNa(0x0AE08u, 0x0006u),
    baldurA840ProtNa(0x0AE10u, 0x004Fu),
    baldurA840ProtNa(0x0AE66u, 0x0019u),
    baldurA840ProtRo(0x0AED0u, 0x002Fu),
    baldurA840ProtNa(0x0AF00u, 0x027Fu),
    baldurA840ProtNa(0x0B600u, 0x001Fu),
    baldurA840ProtNa(0x0D200u, 0x03FFu),
    baldurA840ProtNa(0x0DC00u, 0x1FFFu),
    baldurA840ProtRo(0x0FC00u, 0x1FFFu),
    baldurA840ProtNa(0x18400u, 0x003Fu),
    baldurA840ProtRo(0x18440u, 0x013Fu),
    baldurA840ProtNa(0x18580u, 0x1FFFu),
    baldurA840ProtNa(0x1B400u, 0x1FFFu),
    baldurA840ProtNa(0x1F400u, 0x0477u),
    baldurA840ProtRo(0x1F878u, 0x0507u),
    baldurA840ProtNa(0x1F930u, 0x032Fu),
    baldurA840ProtNa(0x1FD80u, 0x1FFFu),
    baldurA840ProtNa(0x27800u, 0x007Fu),
    baldurA840ProtRo(0x27880u, 0x0001u),
    baldurA840ProtNa(0x27882u, 0x037Du),
    baldurA840ProtNa(0x27C06u, 0x0000u),
};
static_assert(sizeof(kA840Protect) / sizeof(kA840Protect[0]) == 68u, "kaanapali_protect_regs count");

/* Exact Linux a840_ifpc_reglist_regs (84 static IFPC-only registers). */
static constexpr uint32_t kA840IfpcRegs[] = {
    0x00440u, 0x005ECu, 0x0AE02u, 0x0AE03u,
    0x0AE05u, 0x0AE08u, 0x0AE09u, 0x0AE0Au,
    0x0AE0Bu, 0x0AE0Fu, 0x00500u, 0x0058Fu,
    0x0AE6Cu, 0x0AE73u, 0x0AE74u, 0x0AE76u,
    0x0AE12u, 0x0AE13u, 0x008B6u, 0x00460u,
    0x00850u, 0x00851u, 0x00852u, 0x00853u,
    0x00854u, 0x00855u, 0x00856u, 0x00857u,
    0x00858u, 0x00859u, 0x0085Au, 0x0085Bu,
    0x0085Cu, 0x0085Du, 0x0085Eu, 0x0085Fu,
    0x00860u, 0x00861u, 0x00862u, 0x00863u,
    0x00864u, 0x00865u, 0x00866u, 0x00867u,
    0x00868u, 0x00869u, 0x0086Au, 0x0086Bu,
    0x0086Cu, 0x0086Du, 0x0086Eu, 0x0086Fu,
    0x00870u, 0x00871u, 0x00872u, 0x00873u,
    0x00874u, 0x00875u, 0x00876u, 0x00877u,
    0x00878u, 0x00879u, 0x0087Au, 0x0087Bu,
    0x0087Cu, 0x0087Du, 0x0087Eu, 0x0087Fu,
    0x00880u, 0x00881u, 0x00882u, 0x00883u,
    0x00884u, 0x00885u, 0x00886u, 0x00887u,
    0x00888u, 0x00889u, 0x0088Au, 0x0088Bu,
    0x0088Cu, 0x0088Du, 0x0088Eu, 0x0088Fu,
};
static_assert(sizeof(kA840IfpcRegs) / sizeof(kA840IfpcRegs[0]) == 84u, "a840_ifpc_reglist count");

/* Exact Linux a840_pwrup_reglist_regs (48 static IFPC + preemption registers). */
static constexpr uint32_t kA840PwrupRegs[] = {
    0x0AE6Bu, 0x0AE6Du, 0x00E01u, 0x00E10u,
    0x00E12u, 0x00F01u, 0x00F02u, 0x00E04u,
    0x00F08u, 0x00F09u, 0x00F0Au, 0x00F0Bu,
    0x00F06u, 0x00F07u, 0x00F04u, 0x00F05u,
    0x00E16u, 0x00E06u, 0x00E07u, 0x00E08u,
    0x00E09u, 0x00E11u, 0x08F00u, 0x0AE10u,
    0x0AE11u, 0x0B604u, 0x0B600u, 0x0B602u,
    0x0B606u, 0x0B607u, 0x0B608u, 0x0B609u,
    0x0B60Au, 0x0B60Bu, 0x0B60Cu, 0x0B60Du,
    0x0B60Eu, 0x0B60Fu, 0x0B610u, 0x0B611u,
    0x0B612u, 0x0B613u, 0x0B614u, 0x0B615u,
    0x0B616u, 0x0B617u, 0x0B618u, 0x0B619u,
};
static_assert(sizeof(kA840PwrupRegs) / sizeof(kA840PwrupRegs[0]) == 48u, "a840_pwrup_reglist count");

/* Exact Linux a840_dyn_pwrup_reglist_regs (46 entries -> 110 triplets across PIPE_BR..PIPE_DDE_BV). */
static constexpr BaldurA840DynReg kA840DynPwrupRegs[] = {
    {0x08600u, 0x06u}, /* REG_A8XX_GRAS_TSEFE_DBG_ECO_CNTL */
    {0x08700u, 0x06u}, /* REG_A8XX_GRAS_NC_MODE_CNTL */
    {0x08702u, 0x06u}, /* REG_A8XX_GRAS_DBG_ECO_CNTL */
    {0x09E0Au, 0x06u}, /* REG_A6XX_PC_AUTO_VERTEX_STRIDE */
    {0x09E50u, 0x06u}, /* REG_A8XX_PC_CHICKEN_BITS_1 */
    {0x09F20u, 0x06u}, /* REG_A8XX_PC_CHICKEN_BITS_2 */
    {0x09E22u, 0x06u}, /* REG_A8XX_PC_CHICKEN_BITS_3 */
    {0x09E23u, 0x06u}, /* REG_A8XX_PC_CHICKEN_BITS_4 */
    {0x09E64u, 0x06u}, /* REG_A8XX_PC_CONTEXT_SWITCH_STABILIZE_CNTL_1 */
    {0x09E0Du, 0x06u}, /* REG_A8XX_PC_VIS_STREAM_CNTL */
    {0x08E07u, 0x02u}, /* REG_A7XX_RB_CCU_CNTL */
    {0x08E06u, 0x02u}, /* REG_A7XX_RB_CCU_DBG_ECO_CNTL */
    {0x08E08u, 0x02u}, /* REG_A8XX_RB_CCU_NC_MODE_CNTL */
    {0x08F00u, 0x02u}, /* REG_A8XX_RB_CMP_NC_MODE_CNTL */
    {0x08E01u, 0x06u}, /* REG_A6XX_RB_RBP_CNTL */
    {0x08F01u, 0x02u}, /* REG_A8XX_RB_RESOLVE_PREFETCH_CNTL */
    {0x08E04u, 0x06u}, /* REG_A6XX_RB_DBG_ECO_CNTL */
    {0x08E28u, 0x02u}, /* REG_A8XX_RB_CMP_DBG_ECO_CNTL */
    {0x0A600u, 0x06u}, /* REG_A7XX_VFD_DBG_ECO_CNTL */
    {0x0A639u, 0x06u}, /* REG_A8XX_VFD_CB_BV_THRESHOLD */
    {0x0A63Au, 0x06u}, /* REG_A8XX_VFD_CB_BR_THRESHOLD */
    {0x0A63Bu, 0x06u}, /* REG_A8XX_VFD_CB_BUSY_REQ_CNT */
    {0x0A63Cu, 0x06u}, /* REG_A8XX_VFD_CB_LP_REQ_CNT */
    {0x09741u, 0x06u}, /* REG_A8XX_VPC_FLATSHADE_MODE_CNTL */
    {0x008B4u, 0xFEu}, /* REG_A8XX_CP_HW_FAULT_STATUS_MASK_PIPE */
    {0x008B8u, 0xFEu}, /* REG_A8XX_CP_INTERRUPT_STATUS_MASK_PIPE */
    {0x0084Eu, 0x0Eu}, /* REG_A8XX_CP_PROTECT_CNTL_PIPE */
    {0x008A0u, 0x0Eu}, /* REG_A8XX_CP_PROTECT_PIPE(0) */
    {0x008A1u, 0x0Eu}, /* REG_A8XX_CP_PROTECT_PIPE(1) */
    {0x008A2u, 0x0Eu}, /* REG_A8XX_CP_PROTECT_PIPE(2) */
    {0x008A3u, 0x0Eu}, /* REG_A8XX_CP_PROTECT_PIPE(3) */
    {0x008A4u, 0x0Eu}, /* REG_A8XX_CP_PROTECT_PIPE(4) */
    {0x008A5u, 0x0Eu}, /* REG_A8XX_CP_PROTECT_PIPE(5) */
    {0x008A6u, 0x0Eu}, /* REG_A8XX_CP_PROTECT_PIPE(6) */
    {0x008A7u, 0x0Eu}, /* REG_A8XX_CP_PROTECT_PIPE(7) */
    {0x008A8u, 0x0Eu}, /* REG_A8XX_CP_PROTECT_PIPE(8) */
    {0x008A9u, 0x0Eu}, /* REG_A8XX_CP_PROTECT_PIPE(9) */
    {0x008AAu, 0x0Eu}, /* REG_A8XX_CP_PROTECT_PIPE(10) */
    {0x008ABu, 0x0Eu}, /* REG_A8XX_CP_PROTECT_PIPE(11) */
    {0x008ACu, 0x0Eu}, /* REG_A8XX_CP_PROTECT_PIPE(12) */
    {0x008ADu, 0x0Eu}, /* REG_A8XX_CP_PROTECT_PIPE(13) */
    {0x008AEu, 0x0Eu}, /* REG_A8XX_CP_PROTECT_PIPE(14) */
    {0x008AFu, 0x0Eu}, /* REG_A8XX_CP_PROTECT_PIPE(15) */
    {0x08E09u, 0x02u}, /* REG_A8XX_RB_GC_GMEM_PROTECT */
    {0x08E0Au, 0x02u}, /* REG_A8XX_RB_LPAC_GMEM_PROTECT */
    {0x08E50u, 0x02u}, /* REG_A6XX_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE */
};
static_assert(sizeof(kA840DynPwrupRegs) / sizeof(kA840DynPwrupRegs[0]) == 46u, "a840_dyn_pwrup_reglist count");

/* struct cpu_gpu_lock Gen8 layout constants (Linux a6xx_gpu.h / a8xx_gpu.c). */
static constexpr uint32_t kA840PwrupHeaderBytes = 16u;
static constexpr uint32_t kA840PwrupIfpcCount = 84u;
static constexpr uint32_t kA840PwrupStaticCount = 48u;
static constexpr uint32_t kA840PwrupDynTriplets = 110u;
static constexpr uint32_t kA840PwrupHeaderWord3 =
    (kA840PwrupIfpcCount & 0xFFu) |
    ((kA840PwrupStaticCount & 0xFFu) << 8) |
    ((kA840PwrupDynTriplets & 0xFFFFu) << 16);
static constexpr uint32_t kA840PwrupTotalDwords =
    4u + kA840PwrupIfpcCount * 2u + kA840PwrupStaticCount * 2u + kA840PwrupDynTriplets * 3u;
static constexpr uint32_t kA840PwrupTotalBytes = kA840PwrupTotalDwords * 4u;

static_assert(kA840PwrupHeaderWord3 == 0x006E3054u, "cpu_gpu_lock DW3 header");
static_assert(kA840PwrupTotalDwords == 598u, "pwrup_reglist total dwords");
static_assert(kA840PwrupTotalBytes == 2392u, "pwrup_reglist total bytes");
static_assert(kA840PwrupTotalBytes <= 4096u, "pwrup_reglist fits single 4 KiB page");

/* Packs live register values into the 4 KiB SQE pwrup_reglist page (writes data first,
 * clears Peterson spinlock words, then publishes length word3 last). */
template <typename ReadGlobalFn, typename ReadPipeFn, typename BarrierFn>
static inline bool baldurA840BuildPwrupReglist(void *page, size_t pageBytes,
                                               ReadGlobalFn readGlobal,
                                               ReadPipeFn readPipe,
                                               BarrierFn publishBarrier,
                                               size_t *outBytes = nullptr,
                                               uint32_t *outGmemProtect = nullptr)
{
    if (!page || pageBytes < kA840PwrupTotalBytes) {
        return false;
    }
    auto *dst = static_cast<volatile uint32_t *>(page);

    /* Zero Peterson spinlock & length header before writing entries. */
    dst[0] = 0u; /* gpu_req */
    dst[1] = 0u; /* cpu_req */
    dst[2] = 0u; /* turn */
    dst[3] = 0u; /* lengths (published last) */

    size_t idx = 4u;
    for (uint32_t i = 0u; i < kA840PwrupIfpcCount; ++i) {
        const uint32_t reg = kA840IfpcRegs[i];
        dst[idx++] = reg;
        dst[idx++] = readGlobal(reg);
    }
    for (uint32_t i = 0u; i < kA840PwrupStaticCount; ++i) {
        const uint32_t reg = kA840PwrupRegs[i];
        dst[idx++] = reg;
        dst[idx++] = readGlobal(reg);
    }

    uint32_t triplets = 0u;
    uint32_t capturedGmemProtect = 0u;
    for (uint32_t pipe = 1u; pipe <= 7u; ++pipe) {
        const uint32_t bit = 1u << pipe;
        for (uint32_t i = 0u; i < sizeof(kA840DynPwrupRegs) / sizeof(kA840DynPwrupRegs[0]); ++i) {
            if (!(kA840DynPwrupRegs[i].pipes & bit)) {
                continue;
            }
            if (triplets >= kA840PwrupDynTriplets) {
                return false;
            }
            const uint32_t reg = kA840DynPwrupRegs[i].off;
            const uint32_t val = readPipe(pipe, reg);
            if (pipe == 1u && reg == 0x08E09u) {
                capturedGmemProtect = val;
            }
            dst[idx++] = (pipe & 0xFu) << 12;
            dst[idx++] = reg;
            dst[idx++] = val;
            ++triplets;
        }
    }
    if (triplets != kA840PwrupDynTriplets || idx != kA840PwrupTotalDwords) {
        return false;
    }

    publishBarrier();
    dst[3] = kA840PwrupHeaderWord3;
    publishBarrier();

    if (outBytes) {
        *outBytes = idx * 4u;
    }
    if (outGmemProtect) {
        *outGmemProtect = capturedGmemProtect;
    }
    return true;
}

