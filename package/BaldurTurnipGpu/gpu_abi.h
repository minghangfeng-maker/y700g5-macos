/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifndef GPU_ABI_H
#define GPU_ABI_H
#include <stdint.h>

/* The GPU driver's interface to user space. Three objects: memory (Bo), a timeline (Event) and a stream of jobs (Queue, which is
 * itself a timeline). A handle names one of them within one connection. A field documented as zero is refused when it is not. */
/* What a program opens the driver with carries this version, and the kernel knows its own only: raised by every change of this file that a
 * program and a kernel built apart would not both understand. */
enum { GpuAbiVersion = 3, GpuOpenType = 0x41330000 | GpuAbiVersion };
enum { GpuWindowOpenType = 0x20 };                   /* IOKit's, of its IOAccelSurface functions: GpuWindows.cpp */

enum GpuMethod {               /* input -> output */
    GpuMethodInfo,             /* none -> GpuInfo */
    GpuMethodBoCreate,         /* GpuBoCreate -> GpuBoCreated */
    GpuMethodBoState,          /* GpuBoState -> GpuBoState, the state it was in */
    GpuMethodQueueCreate,      /* none -> GpuQueueCreated */
    GpuMethodEventCreate,      /* GpuEventCreate -> GpuEventCreated */
    GpuMethodEventSignal,      /* GpuPoint -> none */
    GpuMethodSubmit,           /* GpuSubmit and its arrays -> GpuSubmitted */
    GpuMethodWait,             /* GpuWait and its points -> none; Success, Timeout (also early, when a signal interrupts the thread), or
                                * Aborted when the connection closes or the GPU is lost */
    GpuMethodClose,            /* GpuHandle -> none */
    GpuMethodWindow,           /* GpuWindow -> GpuWindow, NotFound without one of that id */
    GpuMethodWindowImage,      /* GpuWindowImage -> GpuWindowImage, NotReady when the window has another size by now */
    GpuMethodBind,             /* GpuBind and its arrays -> GpuSubmitted */
    GpuMethodCount
};
enum { GpuMaxInput = 4096 };   /* what IOKit copies inline */

struct GpuHandle { uint64_t handle; };
struct GpuPoint { uint64_t handle, value; };         /* of an Event or a Queue: reached once its value is at least this */

/* Mapped read only into the task at open: everything a client polls. */
enum { GpuPageBytes = 16384, GpuPageSlots = (GpuPageBytes - 64) / 8 };
struct GpuPage {
    uint32_t lost;                                   /* nonzero: the GPU is gone for good and every wait ends */
    uint32_t zero;
    uint64_t clock_zero;                             /* mach_absolute_time when the GPU's counter was 0; GpuTicksToNs() later it is at ticks */
    uint64_t reserved[6];
    uint64_t slots[GpuPageSlots];                    /* release-stored before anyone is woken */
};
/* The GPU's counter runs at 19.2 MHz and mach_absolute_time at its own rate, 24 MHz here: mach_timebase_info. */
enum { GpuClockTicks = 12, GpuClockNs = 625 };       /* so many ticks take so many nanoseconds */
static inline uint64_t GpuTicksToNs(uint64_t ticks) { return ticks * GpuClockNs / GpuClockTicks; }
struct GpuInfo {
    uint32_t chip_id, flags;                         /* GpuInfoCached, GpuInfoRayTracing */
    uint64_t page;                                   /* GpuPage in the caller's address space */
    uint64_t gmem_base, uche_trap_base;
    uint32_t gmem_bytes, highest_bank_bit;
    uint32_t ubwc_swizzle, ubwc_version, macrotile_mode, cores;      /* cores: shader processors */
    uint64_t max_bo_bytes, budget_bytes;             /* budget: recommendedMaxWorkingSetSize */
};
enum {
    GpuInfoCached = 1,                               /* GpuBoCached is available: always, on this GPU */
    GpuInfoRayTracing = 2,                           /* the fuse leaves the ray intersection unit on */
};

enum GpuBoSource {
    GpuBoNew,                                        /* zeroed pages; object is zero */
    GpuBoSurface,                                    /* object is an IOSurfaceID the task may look up, bytes and flags are zero. The
                                                      * pages are wired once for every task, from the first job that names it until
                                                      * no job does and memory is short or its owner made it purgeable */
    GpuBoPages                                       /* object is a page-aligned address in the task, bytes whole pages; these very
                                                      * pages, whatever the task later maps there */
};
enum {
    GpuBoCached = 1,                                 /* New: CPU write-back and the GPU snoops. Otherwise CPU write-combined */
    GpuBoNoCpu = 2,                                  /* New: no CPU mapping */
    GpuBoGpuReadOnly = 4,                            /* New, Pages */
    GpuBoUnbacked = 8,                               /* New: an address only, in state Empty (memoryless, purgeable). Its CPU mapping,
                                                      * unless NoCpu, may be used once it is backed */
    GpuBoSparse = 16                                 /* New, alone: addresses, each page with whatever GpuMethodBind gives it. Without any
                                                      * it reads as zeros, and what the GPU writes to it is lost */
};
struct GpuBoCreate { uint64_t object, bytes; uint32_t source, flags; };
/* cpu is zero for NoCpu, Surface and Pages. iova is 64 KiB aligned, except that a surface keeps its offset within a page, and no object
 * crosses a 4 GiB line. After Close the memory goes once the jobs this connection had submitted are done. */
struct GpuBoCreated { uint64_t handle, iova, cpu, bytes; };

enum GpuBoStateValue { GpuBoKeep, GpuBoVolatile, GpuBoEmpty };   /* MTLPurgeableState; leaving Empty backs the object again */
struct GpuBoState { uint64_t handle; uint32_t state, zero; };

/* value_slot: the newest job done. fault_slot: the newest job skipped, because it hung or faulted the GPU, because an earlier job of its
 * queue did, or because there was no memory for its surfaces; stored before value_slot passes it. A skipped job still signals. */
struct GpuQueueCreated { uint64_t handle; uint32_t value_slot, fault_slot; };

/* port: zero, or the caller's of an IOSurfaceSharedEvent, and initial zero: then the two have one value, which others raise as well. The
 * slot of such an event may be behind until a job waits for it, and GpuMethodWait refuses it: IOSurface waits for it. */
struct GpuEventCreate { uint64_t initial; uint32_t port, zero; };
struct GpuEventCreated { uint64_t handle; uint32_t value_slot, zero; };

/* Followed by GpuIb[ibs], GpuSurfaceUse[surfaces], GpuPoint[waits], GpuPoint[signals]; the input is exactly that long. The job runs in
 * queue order, once its waits are reached. It names every surface it touches, and also runs after the jobs of any process that write one
 * of them and were in line before it, as do the CPU's locks and the display after its own writes. A job is in line at once, unless it
 * waits for a value nobody has promised yet: then once somebody signals it, or a job that is in line will. A job without IBs is a point in
 * the queue. NoResources: too many unfinished jobs. NotPermitted: the connection hung the GPU too often. */
struct GpuSubmit { uint64_t queue; uint16_t ibs, surfaces, waits, signals; };
enum { GpuIbBegins = 1 };      /* it begins a command buffer: first of all it says which threads it runs on */
struct GpuIb { uint64_t iova; uint32_t dwords, flags; };
enum { GpuSurfaceRead = 1, GpuSurfaceWrite = 2 };
struct GpuSurfaceUse { uint64_t bo; uint32_t access, zero; };
struct GpuSubmitted { uint64_t value; };             /* the queue's value once this job is done: 1, 2, 3, ... */

/* Followed by GpuPoint[waits], GpuPoint[signals], GpuBindRange[ranges]; the input is exactly that long. A job of the queue like any other,
 * done by the kernel once its waits are reached: from then on the ranges of bo, a Sparse one, have the memory's pages, or none when memory
 * is zero. The GPU must not use them meanwhile. The memory is New and backed. It can no longer be Volatile or Empty, and a Close leaves its
 * pages as long as they are bound. The ranges are in the order of page, and no two overlap. */
struct GpuBind { uint64_t queue, bo, memory; uint16_t waits, signals, ranges, zero; };
struct GpuBindRange { uint32_t page, memory_page, pages; };          /* pages of 4 KB; memory_page is zero without memory */

enum { GpuWaitAny = 1 };
struct GpuWait { uint64_t deadline; uint32_t count, flags; };        /* mach_absolute_time, UINT64_MAX for none; then GpuPoint[count] */

/* A window OpenGL draws in, which the window server's library opens in the same task. It has two images, of which
 * the library shows the one a program flushes: none until one is set, and none again once the window's size changes. */
struct GpuWindow { uint32_t id, mode, width, height; };                    /* in: id, and zeros */
struct GpuWindowImage { uint32_t id, index, width, height, surface, zero; };   /* in: the size GpuMethodWindow gave, and the IOSurfaceID to
                                                                             * set or zero; out: the one the window has, or zero */

#ifdef __cplusplus
static_assert(sizeof(GpuPage) == GpuPageBytes);
static_assert(sizeof(GpuInfo) == 72 && sizeof(GpuBoCreate) == 24 && sizeof(GpuBoCreated) == 32 && sizeof(GpuBoState) == 16);
static_assert(sizeof(GpuQueueCreated) == 16 && sizeof(GpuEventCreate) == 16 && sizeof(GpuEventCreated) == 16);
static_assert(sizeof(GpuSubmit) == 16 && sizeof(GpuIb) == 16 && sizeof(GpuSurfaceUse) == 16 && sizeof(GpuWait) == 16);
static_assert(sizeof(GpuBind) == 32 && sizeof(GpuBindRange) == 12);
static_assert(sizeof(GpuWindow) == 16 && sizeof(GpuWindowImage) == 24);
#endif
#endif
