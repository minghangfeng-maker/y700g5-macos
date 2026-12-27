/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* A firmware segment into its carveout. No hardware here but the barrier: package/tests/wuji_carve_host.c runs this file on the host. */
#ifndef WUJI_CARVE_H
#define WUJI_CARVE_H
#include <stdint.h>
#include <string.h>

#define WUJI_CARVE_CHUNK (256u * 1024)
#ifndef WUJI_CARVE_BARRIER
#define WUJI_CARVE_BARRIER() __asm__ volatile ("dsb sy" ::: "memory")
#endif

/*
 * bytes from src, then zeroes up to zero_to; dst 4-byte aligned, and whole words are written (the caller leaves room up to the next
 * multiple of 4). Only aligned stores, never memcpy or bzero, whatever the mapping: WujiGpu.c's zap region (apfs-50..52) hung the
 * core on memcpy's first store through a write-combined mapping, because stage 2 makes such a region Device, where unaligned accesses and DC ZVA
 * fault. Aligned stores are right on both, and a write-combined mapping gathers them where stage 2 lets it.
 */
static inline void
wuji_carve_store(volatile uint8_t *dst, const uint8_t *src, uint64_t bytes, uint64_t zero_to)
{
	uint64_t end = zero_to > bytes ? zero_to : bytes, chunk = WUJI_CARVE_CHUNK;
	for (uint64_t at = 0; at < end;) {
		const uint32_t step = (((uintptr_t)dst + at) & 7) || end - at < 8 ? 4 : 8;
		uint64_t v = 0;
		if (at < bytes) {
			memcpy(&v, src + at, bytes - at < step ? (size_t)(bytes - at) : step);
		}
		if (step == 8) {
			*(volatile uint64_t *)(volatile void *)(dst + at) = v;
		} else {
			*(volatile uint32_t *)(volatile void *)(dst + at) = (uint32_t)v;
		}
		at += step;
		if (at >= chunk) {              /* never more than a chunk waiting in the write buffers */
			WUJI_CARVE_BARRIER();
			chunk += WUJI_CARVE_CHUNK;
		}
	}
	WUJI_CARVE_BARRIER();
}
#endif
