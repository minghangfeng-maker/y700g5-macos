/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* SM8850 (kaanapali) counterpart of UniXNU-sm8550-common kits/Sm8550Platform/Sm8550GeniUart.h (2dc650c): the Bluetooth
 * HS-UART is QUPv3 wrapper 3 SE5 (Linux kaanapali.dtsi uart18, wuji's Android hsuart0). Kept under wuji's package until
 * UniXNU-sm8850-common grows kits/Sm8850Platform (soc-support.md: shared platform operations belong to the SoC repository). */
#ifndef SM8850_GENI_UART_H
#define SM8850_GENI_UART_H
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
/* Xlie-Electronic-Customs/linux 0eca928 kaanapali.dtsi: uart18 serial@1994000 (GIC_SPI 587), qupv3_3 geniqup@19c0000
 * (iommus <&apps_smmu 0x4c3 0x0>). */
#define SM8850_UART18_BASE 0x01994000ULL
#define SM8850_QUP3_BASE 0x019c0000ULL
#define SM8850_UART18_INTID (587u + 32u)
#define SM8850_QUP3_SID 0x4c3u
struct sm8850_geni_clock_io {
    void *context;
    uint32_t (*read)(void *, uint32_t);
    void (*write)(void *, uint32_t, uint32_t);
    void (*delay_us)(void *, unsigned);
};
/* UART engine is stopped before source changes. GPLL0-even is 300 MHz. 115200, 3000000, 3200000 or 4000000 baud at
 * oversampling 16; *hz is the SE clock to divide. */
int sm8850_geni_uart18_source(const struct sm8850_geni_clock_io *, uint32_t baud, uint32_t *hz);
/* Serialize shared GCC votes from worker context. Returns false on allocation failure. */
bool sm8850_gcc_update32(volatile uint32_t *, uint32_t clear, uint32_t set);
/* Own SE5 of wrapper 3 (GCC 0x52018 bit 17) and its newly acquired wrapper 3 bus votes (bits 8-11). reg = GCC + 0x52018. */
bool sm8850_geni_uart18_vote(volatile uint32_t *, bool enabled);
/* The apps-SMMU configuration lock (Sm8850Gcc.c, sheng's sm8550_apps_smmu_lock): held from a free-SMR pick through its SMR/S2CR
 * writes. false only when the lock cannot be allocated (nothing is held then). */
bool sm8850_apps_smmu_lock(void);
void sm8850_apps_smmu_unlock(void);
#ifdef __cplusplus
}
#endif
#endif
