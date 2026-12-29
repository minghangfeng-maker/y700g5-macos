// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (TB323FU / SM8850P) Adreno 840v2 TurnipMetal kernel driver contract.
//
// Exports both the TurnipMetal surface-sync hooks and the drop-in BaldurA840
// lifecycle/diagnostics C contract so BaldurMacos27Services and BaldurGopDisplay
// link and operate seamlessly whether libBaldurA840.a or libBaldurTurnipGpu.a is selected.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
#include <IOKit/IOTypes.h>
class IOMemoryDescriptor;
class IOService;
class IOUserClient;
class OSDictionary;
class OSMetaClass;
extern "C" {
#endif

/* Startup & lifecycle (drop-in compatible with BaldurA840 + Macos27Services) */
void native_baldur_a840_start(void);
void native_baldur_turnip_start(void);
int baldur_a840_ready(void);
int baldur_a840_accel_ready(void);
uint32_t baldur_a840_chip_id(void);
uint32_t baldur_a840_issued(void);
uint32_t baldur_a840_retired(void);
uint32_t baldur_a840_prop_reads(void);
bool baldur_a840_owned_coherent(void);
uint32_t baldur_turnip_gpu_cores(void);
void baldur_gpu_input_boost(uint32_t ms);

/* Legacy fence & display scanout synchronization hooks (BaldurGopDisplay) */
int baldur_a840_wait(uint64_t fence, uint64_t timeout_ns);
bool native_adreno_fences(uint32_t *submitted, uint32_t *retired);
bool native_adreno_fences_detail(uint32_t *submitted, uint32_t *retired, uint32_t *ring_retired);

/* Core hardware bring-up & IRQ entry points (BaldurA840Hw.cpp) */
int baldur_turnip_hw_bringup(void);
int baldur_turnip_hw_irq(void);
void baldur_turnip_hw_irq_attach(void (*enable)(void), bool (*mask)(bool masked));
void baldur_turnip_hw_irq_set_polling(bool polling);

#ifdef __cplusplus
/* Per-surface display synchronization hook (strong override of BaldurDpuPresent weak default). */
int baldur_gpu_wait_memory(IOMemoryDescriptor *memory, uint64_t timeout_ns);

/* Service & deferred AGXAccelerator hooks across BaldurA840Hw.cpp / BaldurTurnipAccel.cpp / BaldurTurnipStart.cpp */
IOService *baldur_turnip_published_service(void);
IOReturn baldur_turnip_publish_and_start(IOService *service);
void baldur_turnip_unpublish_and_stop(void);
const OSMetaClass *native_baldur_turnip_accel_parent(void);
IOService *baldur_turnip_accel_allocate(void);
uint32_t baldur_turnip_accel_instance_size(void);
}
#endif
