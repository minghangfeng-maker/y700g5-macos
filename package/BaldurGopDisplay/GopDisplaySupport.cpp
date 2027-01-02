// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR macOS 27 GopFramebuffer observation and surface hooks (pl21).
//
// NativeLegacyDisplay.cpp calls these as plain C hooks. On iPadOS they came from
// the reference device's probe unit and from the family's own helpers; the macOS 27
// family helpers are prelinked kext functions this board cannot bind by address, so
// the IOSurface accessors are decoded from the reviewed 26C5035r stubs (six leaf
// loads: descriptor 0x30, width 0x58, height 0x60, stride 0x68, format 0x80,
// planes 0x98).
//
// pl47 turns the IOAV, vsync, refresh and swap-info hooks from no-ops into calls
// into the *live* IOAVFamily / IOMobileFramebufferLegacy code. Every target is
// derived from the runtime image itself (live metaclass minus the fixture VA) and
// checked before use, so a fileset that moves the code degrades to the pl46
// down-grade instead of trapping.
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOService.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOUserClient.h>
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSet.h>
#include <libkern/c++/OSSymbol.h>
#include <pexpert/pexpert.h>
#include <ptrauth.h>
#include <sys/errno.h>
#include "GopDisplayTraits.h"
#include "BaldurDpu.h"

namespace {
/* IOMobileFramebufferLegacy instance +0x2380 (26C5035r): the word
 * set_hotPlug_state_gated() stores and get_digital_out_state_gated() reads. */
constexpr unsigned kLegacyHotPlugState = 0x2380;

volatile uint64_t gFrames;
volatile uint64_t gTransfers;
volatile uint64_t gRetirements;
volatile uint64_t gVsyncSends;
volatile uint64_t gVsyncDelivered;
volatile uint64_t gHotplugSends;
volatile uint64_t gSwapInfoSends;
volatile uint64_t gSwapInfoDelivered;
volatile uint64_t gIoavRequests;
volatile uint64_t gIoavTimings;
volatile uint64_t gIoavColors;
volatile uint64_t gRejectedSurfaces;
volatile uint64_t gClientEntries;
volatile uint64_t gGuardHits;

/* pl52: one-shot latches. Every hook below fires hundreds of times per second
 * once the compositor is live, so each of the first occurrences prints once and
 * the totals are read back through the CDC "disp" verb instead. */
bool gClientLogged;
bool gClientObservedLogged;
bool gModeLogged[7];
bool gAcceptLogged;
bool gRejectLogged;
bool gSurfaceLogged;
bool gTransferOkLogged;
bool gTransferFailLogged;
bool gFrameLogged;
bool gRetireLogged;
uint32_t gSwapStagesSeen;

/* Relative positions in thousandths of the active image. Keep samples outside
 * the password field and report counts, never pixel values or addresses. */
struct PixelSampleRegion {
    const char *name;
    uint16_t left, right, top, bottom;
};
constexpr PixelSampleRegion kPixelSampleRegions[] = {
    {"upper-center", 420, 580, 70, 280},
    {"menu-right", 850, 985, 4, 19},
    {"center", 400, 600, 325, 420},
    {"background", 50, 180, 320, 820},
};
constexpr unsigned kPixelSampleGrid = 4;
constexpr unsigned kPixelSamplesPerRegion = kPixelSampleGrid * kPixelSampleGrid;
constexpr unsigned kPixelSampleRegionCount = sizeof(kPixelSampleRegions) / sizeof(*kPixelSampleRegions);
constexpr unsigned kPixelSampleCount = kPixelSampleRegionCount * kPixelSamplesPerRegion;
struct PixelSampleCounts {
    unsigned sourceBlack, scanoutBlack, sourceGreen, scanoutGreen;
    unsigned sourceChanged, scanoutMismatch;
};
struct PixelSampleResult {
    uint64_t frame, timeUs, sourceStride, sourceOffset, scanoutStride;
    uint32_t format, width, height;
    PixelSampleCounts counts[kPixelSampleRegionCount];
};
uint32_t gPixelSampleEnabled;
uint64_t gPixelSampleFrame;
uint32_t gPixelSampleLocked;
PixelSampleResult gPixelSampleResult;
uint64_t gPixelSampleReports;
uint64_t gPixelSampleChangedFrames;
uint64_t gPixelSampleMismatchFrames;

bool pixelSampleLayout(const volatile void *address, uint64_t length, uint64_t stride,
                       uint32_t width, uint32_t height)
{
    const uint64_t rowBytes = uint64_t(width) * sizeof(uint32_t);
    return address && width && height && rowBytes <= length && rowBytes <= stride &&
           height - 1 <= (length - rowBytes) / stride && length <= UINTPTR_MAX - uintptr_t(address);
}

void pixelSamplePoint(unsigned region, unsigned point, uint32_t width, uint32_t height,
                      uint64_t &x, uint64_t &y)
{
    const auto &r = kPixelSampleRegions[region];
    const unsigned column = point % kPixelSampleGrid;
    const unsigned row = point / kPixelSampleGrid;
    x = uint64_t(width) * (r.left + (r.right - r.left) * column / (kPixelSampleGrid - 1)) / 1000;
    y = uint64_t(height) * (r.top + (r.bottom - r.top) * row / (kPixelSampleGrid - 1)) / 1000;
}

bool pixelSampleBlack(uint32_t pixel)
{
    return (pixel & 0x00f8f8f8u) == 0;
}

bool pixelSampleGreen(uint32_t pixel)
{
    const unsigned red = (pixel >> 16) & 0xff;
    const unsigned green = (pixel >> 8) & 0xff;
    const unsigned blue = pixel & 0xff;
    return green >= 32 && green > red + 16 && green > blue + 16;
}

bool lockPixelSampleResult()
{
    return !__atomic_exchange_n(&gPixelSampleLocked, 1, __ATOMIC_ACQUIRE);
}

void unlockPixelSampleResult()
{
    __atomic_store_n(&gPixelSampleLocked, 0, __ATOMIC_RELEASE);
}

constexpr unsigned kFrameWidth = 120;
constexpr unsigned kFrameHeight = 75;
enum FrameState : uint32_t { kFrameIdle, kFrameArmed, kFrameCapturing, kFrameReady };
uint32_t gFrameState;
uint32_t gFrameCommandLock;
struct FrameCapture {
    uint64_t timeUs;
    uint32_t id, format, width, height;
    uint16_t source[kFrameHeight][kFrameWidth];
    uint16_t scanout[kFrameHeight][kFrameWidth];
};
// Owned by the kernel-lifetime GOP service, allocated only by the first arm.
FrameCapture *gFrameCapture;

bool frameCaptureRequested()
{
    uint32_t requested = 0;
    return PE_parse_boot_argn("baldur-gop-frame", &requested, sizeof(requested)) && requested == 1;
}

template <typename ReadPixel>
void frameThumbnail(uint16_t (&image)[kFrameHeight][kFrameWidth], uint32_t width, uint32_t height,
                    uint64_t stride, ReadPixel readPixel)
{
    for (unsigned y = 0; y < kFrameHeight; ++y) {
        const uint64_t rowOffset = ((2u * y + 1u) * uint64_t(height) / (2u * kFrameHeight)) * stride;
        for (unsigned x = 0; x < kFrameWidth; ++x) {
            const uint64_t offset = rowOffset + ((2u * x + 1u) * uint64_t(width) / (2u * kFrameWidth)) * 4u;
            const uint32_t pixel = readPixel(offset);
            image[y][x] = uint16_t(((pixel >> 8) & 0xf800u) | ((pixel >> 5) & 0x07e0u) | ((pixel >> 3) & 0x001fu));
        }
    }
}

bool frameReadNumber(const char *&arg, uint32_t &value)
{
    if (*arg < '0' || *arg > '9') return false;
    value = 0;
    do {
        const uint32_t digit = *arg++ - '0';
        if (value > (UINT32_MAX - digit) / 10u) return false;
        value = value * 10u + digit;
    } while (*arg >= '0' && *arg <= '9');
    return true;
}

bool frameReadArgs(const char *arg, uint32_t &id, bool &scanout, uint32_t &row)
{
    if (strncmp(arg, "read ", 5) != 0) return false;
    arg += 5;
    if (!frameReadNumber(arg, id) || *arg++ != ' ') return false;
    scanout = strncmp(arg, "dst ", 4) == 0;
    if (!scanout && strncmp(arg, "src ", 4) != 0) return false;
    arg += 4;
    return frameReadNumber(arg, row) && *arg == '\0' && row < kFrameHeight;
}

void frameCommandError(void (*emit)(const char *, size_t), const char *reason)
{
    char line[80];
    const int bytes = snprintf(line, sizeof(line), "BALDUR FRAME error reason=%s\n", reason);
    if (bytes > 0 && size_t(bytes) < sizeof(line)) emit(line, size_t(bytes));
}

/* The swap lifecycle counters live in the generated NativeLegacyDisplay
 * translation unit (extern "C" globals, so the same link unit resolves them):
 *   native_legacy_swapstat[0..15]  validated, kicks, in-flight, not-ready,
 *                                  no-head, latch-busy, fence waits, copies,
 *                                  blank frames, flips, latches, retires,
 *                                  slow (us), longest (us), total (us), depth
 *   native_legacy_formats[0..9]    'BGRA', '&BGA', 'RGhA', refused, last refused
 *                                  format, direct flips, GPU 8-bit, GPU half,
 *                                  CPU 8-bit, CPU half
 *   native_legacy_direct[0..13]    flips, mapped, map failures, slow latches,
 *                                  longest (us), total (us), released, copies,
 *                                  boot flips, GPU waits, wait total (us),
 *                                  longest wait (us), waits >= 250 ms, >= 8 ms
 *   native_legacy_surfaces[0..13]  distinct surfaces, swaps checked, then
 *                                  allocation/segments/largest for the first four
 * The definitions live in the generated NativeLegacyDisplay translation unit and
 * are declared at file scope below, outside this unnamed namespace: an extern
 * declaration inside an unnamed namespace would acquire internal linkage. */

uintptr_t surfaceField(OSObject *surface, unsigned offset, unsigned width)
{
    uintptr_t value = 0;
    if (!surface) {
        return 0;
    }
    memcpy(&value, (const unsigned char *)surface + offset, width);
    return value;
}

/* ---- pl47: live IOAVFamily element construction ----------------------------
 *
 * NativeLegacyDisplay::publishDisplayAttributes() builds the timing and colour
 * elements macOS reads the display mode from, and publishes "DisplayAttributes"
 * only when both exist. pl46 left both hooks returning nullptr, which is exactly
 * the "display attributes not published" line on COM5.
 *
 * 26C5035r evidence (prelinked IOAVFamily, disassembled from the pl45b image;
 * the fixture addresses below are that image minus its 0xf00000000 image-base
 * difference from the reviewed ABI fixture):
 *
 *   IOAVVideoTimingElement::withData (0xfffffe000a7e8d68) allocates through
 *   gMetaClass.alloc and then calls initWithData through the *live* vtable:
 *     ldr x16,[x0]            ; object vptr, pacda/0xcda1
 *     add x16,x16,#0x170      ; address-point offset
 *     ldr x8,[x16]
 *     blraa x8,x16(0xf722)
 *   i.e. initWithData is virtual at address-point offset 0x170 with slot
 *   diversity 0xf722, so the live table of the allocated object is authoritative.
 *   setColorElements is virtual at address-point offset 0x1a0 with diversity
 *   0x828c (it retains the array into +0x70 and prunes the element IDs).
 *
 *   IOAVVideoColorElement::withCapabilities (0xfffffe000a7e80c0) is NOT virtual:
 *   the 61-word colour vtable (__ZTV21IOAVVideoColorElement .. +0x1e8) contains
 *   neither it nor its initWithData, and the function itself builds an
 *   IOAVVideoColorData on the stack and calls withData/initWithData directly.
 *   It is therefore called at its live text address, after checking the arm64e
 *   prologue, and the returned object's vptr is checked against the live colour
 *   table before it is handed to the display.
 *
 * The slide comes from the two IOAV metaclasses (their fixture addresses are in
 * __DATA, which XnuPrelink does not move): live - fixture must agree for both
 * classes and be page aligned. Nothing here is called unless that holds. */
constexpr uintptr_t kIoavTimingMetaClassFixture = 0xfffffe000cc1c3d8ull;
constexpr uintptr_t kIoavColorMetaClassFixture = 0xfffffe000cc1c3b0ull;
constexpr uintptr_t kIoavTimingVtableFixture = 0xfffffe00084fd1c0ull;
constexpr uintptr_t kIoavColorVtableFixture = 0xfffffe00084fcec0ull;
constexpr uintptr_t kIoavColorFactoryFixture = 0xfffffe000a7e80c0ull;
constexpr uintptr_t kIoavTimingInitWithDataSlot = 0x170;
constexpr uint16_t kIoavTimingInitWithDataDiversity = 0xf722;
constexpr uintptr_t kIoavTimingSetColorElementsSlot = 0x1a0;
constexpr uint16_t kIoavTimingSetColorElementsDiversity = 0x828c;
constexpr uint16_t kMetaClassBaseDiversity = 0xcda1; /* "_ZTV15OSMetaClassBase" */

/* IOMobileFramebufferLegacy 26C5035r senders, same fixture base:
 *   swap_notify_dispatch_gated(self, timestamp, continuous host time, interval)
 *     sends the six-word display-refresh message to the clients queued at +0x2078;
 *     without it the render server never sees a vblank.
 *   setDisplayRefreshProperties(self) publishes IOMFBDisplayRefresh; without it
 *     WindowServer falls back to its own 1/60 s heartbeat.
 *   swap_info_notify_dispatch(self, SwapInfoBlob *) forwards swap statistics. */
constexpr uintptr_t kLegacySwapNotifyDispatchFixture = 0xfffffe000ac2e678ull;
constexpr uintptr_t kLegacyRelbufinfoNotifyFixture = 0xfffffe000ac2e780ull;
constexpr uintptr_t kLegacyRefreshPropertiesFixture = 0xfffffe000ac329d0ull;
constexpr uintptr_t kLegacySwapInfoDispatchFixture = 0xfffffe000ac2e844ull;
constexpr uintptr_t kLegacyHotPlugNotifyFixture = 0xfffffe000ac2e954ull;
constexpr uintptr_t kIosurfaceCreateFixture = 0xfffffe000aef4218ull;
constexpr uintptr_t kIosurfaceAllocateFixture = 0xfffffe000aede790ull;
constexpr unsigned kLegacyNotifyObjectOffset = 0x2108;

bool gIoavProbed;
bool gIoavReady;
bool gIoavSlideValid;
uintptr_t gIoavSlide;
bool gVsyncLogged;
bool gRefreshLogged;
bool gSwapInfoLogged;

const OSMetaClass *ioavMetaClass(const char *className)
{
    const OSSymbol *symbol = OSSymbol::withCString(className);
    if (!symbol) {
        return nullptr;
    }
    const OSMetaClass *meta = OSMetaClass::getMetaClassWithName(symbol);
    symbol->release();
    return meta;
}

/* A PAC-stripped or plain live address of this image: canonical kernel VA. */
bool ioavCanonical(uintptr_t address)
{
    return (address >> 48) == 0xffffull && (address & 1u) == 0;
}

/* Every target below starts with `bti c` (0xd503245f) in 26C5035r. Requiring it
 * proves the computed address is a function entry and not a data word. */
bool ioavTextLooksLive(uintptr_t address)
{
    if (!ioavCanonical(address) || (address & 3u) != 0) {
        return false;
    }
    uint32_t word = 0;
    memcpy(&word, (const void *)address, sizeof(word));
    return word == 0xd503245fu;
}

bool ioavPrepare(void)
{
    if (gIoavProbed) {
        return gIoavReady;
    }
    gIoavProbed = true;
    OSReturn loaded = OSKextLoadKextWithIdentifier("com.apple.iokit.IOAVFamily");
    const OSMetaClass *timing = ioavMetaClass("IOAVVideoTimingElement");
    const OSMetaClass *color = ioavMetaClass("IOAVVideoColorElement");
    printf("BALDUR GopDisplay: IOAV load=%x meta timing=%p color=%p\n",
           loaded, (void *)timing, (void *)color);
    if (!timing || !color) {
        return false;
    }
    uintptr_t timingAddress = (uintptr_t)timing;
    uintptr_t colorAddress = (uintptr_t)color;
    if (!ioavCanonical(timingAddress) || !ioavCanonical(colorAddress)) {
        printf("BALDUR GopDisplay: IOAV metaclass outside the kernel image, attributes stay unpublished\n");
        return false;
    }
    uintptr_t timingSlide = timingAddress - kIoavTimingMetaClassFixture;
    uintptr_t colorSlide = colorAddress - kIoavColorMetaClassFixture;
    if (timingSlide != colorSlide || (timingSlide & 0x3fffull) != 0 ||
        timingSlide > 0x100000000000ull) {
        printf("BALDUR GopDisplay: IOAV slide mismatch %llx/%llx, attributes stay unpublished\n",
               (unsigned long long)timingSlide, (unsigned long long)colorSlide);
        return false;
    }
    gIoavSlide = timingSlide;
    gIoavSlideValid = true;
    gIoavReady = true;
    printf("BALDUR GopDisplay: IOAV slide=%llx\n", (unsigned long long)gIoavSlide);
    return true;
}

/* Authenticate the object's vptr exactly as the family does: ASDA key, address
 * discrimination on `this`, root discriminator 0xcda1. The strip first rejects a
 * word that is not a kernel pointer without authenticating it. */
uintptr_t ioavObjectVtable(OSObject *object)
{
    uintptr_t raw = 0;
    memcpy(&raw, (const void *)object, sizeof(raw));
    uintptr_t stripped = (uintptr_t)ptrauth_strip((void *)raw, ptrauth_key_cxx_vtable_pointer);
    if (!ioavCanonical(stripped) || (stripped & 7u) != 0) {
        return 0;
    }
    uintptr_t vtable = (uintptr_t)ptrauth_auth_data((void *)raw, ptrauth_key_cxx_vtable_pointer,
                                                    ptrauth_blend_discriminator(object, kMetaClassBaseDiversity));
    /* AUTDA of a word signed with another modifier returns a corrupted pointer
     * rather than trapping; the authenticated value must equal the stripped one. */
    if (vtable != stripped) {
        return 0;
    }
    return vtable;
}

/* One live virtual entry: signed with the slot's own address + diversity, then
 * re-signed for this call (the pattern proven in pl45b). */
template <typename Fn>
Fn ioavEntry(uintptr_t vtable, uintptr_t offset, uint16_t diversity)
{
    const volatile uint64_t *slot = (const volatile uint64_t *)(vtable + offset);
    uintptr_t signedEntry = (uintptr_t)slot[0];
    uintptr_t target = (uintptr_t)ptrauth_strip((void *)signedEntry, ptrauth_key_function_pointer);
    if (!ioavCanonical(target) || (target & 3u) != 0) {
        return nullptr;
    }
    void *entry = ptrauth_auth_and_resign((void *)signedEntry, ptrauth_key_function_pointer,
                                          ptrauth_blend_discriminator((void *)(uintptr_t)slot, diversity),
                                          ptrauth_key_function_pointer, 0);
    if ((uintptr_t)ptrauth_strip(entry, ptrauth_key_function_pointer) != target) {
        return nullptr;
    }
    return (Fn)(uintptr_t)entry;
}

template <typename Fn>
Fn legacyFamilyFunction(uintptr_t fixtureAddress)
{
    if (!ioavPrepare() || !gIoavSlideValid) {
        return nullptr;
    }
    uintptr_t address = fixtureAddress + gIoavSlide;
    if (!ioavTextLooksLive(address)) {
        return nullptr;
    }
    return reinterpret_cast<Fn>(
        ptrauth_sign_unauthenticated(reinterpret_cast<void *>(address),
                                     ptrauth_key_function_pointer, 0));
}
}  // namespace

/* Swap lifecycle counters owned by the generated NativeLegacyDisplay object.
 * extern "C" at file scope, because the definitions are extern "C" globals in
 * that translation unit. */
extern "C" {
extern volatile uint32_t native_legacy_swapstat[16];
extern volatile uint32_t native_legacy_formats[10];
extern volatile uint32_t native_legacy_direct[14];
extern volatile uint32_t native_legacy_surfaces[14];
}

extern "C" __attribute__((noreturn)) void native_legacy_backend_guard(unsigned slot, void *object, void *returnAddress)
{
    gGuardHits = gGuardHits + 1;
    panic("BALDUR GopDisplay: unowned IOMobileFramebufferLegacy slot %u entered (object %p, caller %p); "
          "the live vtable was not adopted", slot, object, returnAddress);
}

extern "C" IOMemoryDescriptor *native_legacy_surface_descriptor(OSObject *surface)
{
    return (IOMemoryDescriptor *)surfaceField(surface, BALDUR_GOP_SURFACE_DESCRIPTOR,
                                              BALDUR_GOP_SURFACE_DESCRIPTOR_WIDTH);
}

extern "C" uint64_t native_legacy_surface_width(OSObject *surface)
{
    return surfaceField(surface, BALDUR_GOP_SURFACE_WIDTH, BALDUR_GOP_SURFACE_WIDTH_WIDTH);
}

extern "C" uint64_t native_legacy_surface_height(OSObject *surface)
{
    return surfaceField(surface, BALDUR_GOP_SURFACE_HEIGHT, BALDUR_GOP_SURFACE_HEIGHT_WIDTH);
}

extern "C" uint64_t native_legacy_surface_stride(OSObject *surface)
{
    uint64_t stride = surfaceField(surface, BALDUR_GOP_SURFACE_STRIDE, BALDUR_GOP_SURFACE_STRIDE_WIDTH);
    uint32_t planeCount = (uint32_t)surfaceField(surface, BALDUR_GOP_SURFACE_PLANES, BALDUR_GOP_SURFACE_PLANES_WIDTH);
    if (surface && planeCount >= 1) {
        /* 26C5035r IOSurface plane table at +0x180 (count at +0x188), 56-byte
         * entries. The entry layout was resolved symbol-for-symbol from the
         * pl92 prelinked kernel's IOSurface accessors (each loads one entry
         * word and falls back to the legacy surface field for plane 0):
         *   +0x00 getPlaneWidth        +0x08 getPlaneHeight
         *   +0x10 getPlaneBase         <- kIOSurfacePlaneBase, the baseOffset
         *   +0x18 getPlaneOffset       <- kIOSurfacePlaneOffset (secondary)
         *   +0x20 getPlaneBytesPerRow  <- the real row stride (12800)
         *   +0x28 getPlaneSize         <- kIOSurfacePlaneSize, planeAllocSize
         *   +0x30 getPlaneBytesPerElement (u16)
         * pl93-5g-srgb logged plane0_offset=26279936 because +0x28 was read as
         * the offset; that word is getPlaneSize (the allocation size), NOT the
         * baseOffset. The baseOffset is +0x10 (getPlaneBase). +0x68 on the
         * surface itself holds the pixel width (3200), so the plane table's
         * +0x20 (12800) is the stride scanout must use. */
        uintptr_t planes = surfaceField(surface, 0x180u, 8u);
        uint32_t allocCount = (uint32_t)surfaceField(surface, 0x188u, 4u);
        if (planes && (planes >> 48) == 0xffffull && allocCount >= 1) {
            const unsigned char *plane0 = (const unsigned char *)planes;
            uint64_t planeStride = 0;   /* +0x20 getPlaneBytesPerRow */
            uint64_t planeBase = 0;     /* +0x10 getPlaneBase == baseOffset */
            memcpy(&planeStride, plane0 + 0x20u, sizeof(planeStride));
            memcpy(&planeBase, plane0 + 0x10u, sizeof(planeBase));
            static bool logged = false;
            if (!logged) {
                logged = true;
                /* One-shot dump of every 64-bit word of plane[0] so the exact
                 * baseOffset is confirmed on hardware, not inferred. */
                uint64_t w[7] = {};
                for (unsigned i = 0; i < 7; ++i) {
                    memcpy(&w[i], plane0 + i * 8u, sizeof(w[i]));
                }
                printf("BALDUR GopDisplay: plane0 words +00=%llu +08=%llu +10=%llu "
                       "+18=%llu +20=%llu +28=%llu +30=%llu\n",
                       (unsigned long long)w[0], (unsigned long long)w[1],
                       (unsigned long long)w[2], (unsigned long long)w[3],
                       (unsigned long long)w[4], (unsigned long long)w[5],
                       (unsigned long long)w[6]);
                printf("BALDUR GopDisplay: planar stride raw=%llu plane0_stride=%llu "
                       "plane0_baseOffset=%llu plane0_size=%llu\n",
                       (unsigned long long)stride, (unsigned long long)planeStride,
                       (unsigned long long)planeBase, (unsigned long long)w[5]);
            }
            if (planeStride > stride) {
                stride = planeStride;
            }
        }
    }
    return stride;
}

extern "C" uint64_t native_legacy_surface_base_offset(OSObject *surface)
{
    const uint32_t planeCount = (uint32_t)surfaceField(
        surface, BALDUR_GOP_SURFACE_PLANES, BALDUR_GOP_SURFACE_PLANES_WIDTH);

    if (!surface || planeCount == 0u) return 0;
    const uintptr_t planes = surfaceField(surface, 0x180u, 8u);
    const uint32_t allocCount = (uint32_t)surfaceField(surface, 0x188u, 4u);
    if (!planes || (planes >> 48) != 0xffffull || allocCount == 0u) return UINT64_MAX;

    uint64_t baseOffset = 0;
    memcpy(&baseOffset, (const unsigned char *)planes + 0x10u, sizeof(baseOffset));
    return baseOffset;
}

extern "C" uint64_t native_legacy_surface_allocation(OSObject *surface);
extern "C" uint32_t native_legacy_surface_format(OSObject *surface);
extern "C" uint32_t native_legacy_surface_planes(OSObject *surface);

namespace {
/* Per-thread synchronous handoff from NativeLegacyDisplay::transfer() surface inspection
 * directly into native_legacy_gpu_offer() on the same thread (never a raw-pointer cache
 * reused across frames). Consumed & cleared immediately when native_legacy_gpu_offer runs. */
constexpr unsigned kThreadMetaSlots = 8u;
struct ThreadSurfaceHandoff {
    thread_t owner;
    IOMemoryDescriptor *memory;
    uint64_t width;
    uint64_t height;
    uint64_t stride;
    struct baldur_dpu_frame_meta meta;
};
IOLock *gHandoffLock = nullptr;
ThreadSurfaceHandoff gHandoff[kThreadMetaSlots] = {};
uint64_t gHandoffSeq = 0;

IOLock *handoffLock()
{
    IOLock *lock = __atomic_load_n(&gHandoffLock, __ATOMIC_ACQUIRE);
    if (!lock) {
        IOLock *cand = IOLockAlloc();
        if (!cand) return nullptr;
        if (__atomic_compare_exchange_n(&gHandoffLock, &lock, cand,
                                        false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            lock = cand;
        } else {
            IOLockFree(cand);
        }
    }
    return lock;
}

void stashThreadSurfaceMeta(OSObject *surface, IOMemoryDescriptor *memory, uint64_t allocBytes)
{
    if (!surface || !memory || !allocBytes) return;
    IOLock *lock = handoffLock();
    if (!lock) return;
    const thread_t self = current_thread();
    const uint32_t fourcc = native_legacy_surface_format(surface);
    const uint32_t planes = native_legacy_surface_planes(surface);
    const uint64_t baseOff = native_legacy_surface_base_offset(surface);
    const uint64_t w = native_legacy_surface_width(surface);
    const uint64_t h = native_legacy_surface_height(surface);
    const uint64_t st = native_legacy_surface_stride(surface);
    IOLockLock(lock);
    unsigned pick = 0u;
    for (unsigned i = 0u; i < kThreadMetaSlots; ++i) {
        if (gHandoff[i].owner == self) {
            pick = i;
            break;
        }
        if (!gHandoff[i].owner || gHandoff[i].meta.frame_seq < gHandoff[pick].meta.frame_seq) {
            pick = i;
        }
    }
    gHandoff[pick] = {
        self, memory, w, h, st,
        { fourcc, planes, baseOff, allocBytes, __atomic_add_fetch(&gHandoffSeq, 1u, __ATOMIC_RELAXED), baseOff != UINT64_MAX }
    };
    IOLockUnlock(lock);
}

struct baldur_dpu_frame_meta consumeThreadSurfaceMeta(IOMemoryDescriptor *memory,
                                                      uint64_t stride,
                                                      uint32_t width,
                                                      uint32_t height)
{
    struct baldur_dpu_frame_meta out = {};
    IOLock *lock = __atomic_load_n(&gHandoffLock, __ATOMIC_ACQUIRE);
    if (!lock || !memory) return out;
    const thread_t self = current_thread();
    const uint64_t memLen = static_cast<uint64_t>(memory->getLength());
    IOLockLock(lock);
    for (unsigned i = 0u; i < kThreadMetaSlots; ++i) {
        if (gHandoff[i].owner == self) {
            const ThreadSurfaceHandoff h = gHandoff[i];
            gHandoff[i] = {};
            if (h.meta.valid && h.memory == memory && h.stride == stride &&
                h.width >= width && h.height >= height && h.meta.alloc_bytes == memLen) {
                out = h.meta;
            }
            break;
        }
    }
    IOLockUnlock(lock);
    return out;
}
}  // namespace

extern "C" uint64_t native_legacy_surface_allocation(OSObject *surface)
{
    IOMemoryDescriptor *memory = native_legacy_surface_descriptor(surface);
    const uint64_t len = memory ? (uint64_t)memory->getLength() : 0;
    if (surface && memory && len) {
        stashThreadSurfaceMeta(surface, memory, len);
    }
    return len;
}

extern "C" uint32_t native_legacy_surface_format(OSObject *surface)
{
    return (uint32_t)surfaceField(surface, BALDUR_GOP_SURFACE_FORMAT, BALDUR_GOP_SURFACE_FORMAT_WIDTH);
}

extern "C" uint32_t native_legacy_surface_planes(OSObject *surface)
{
    return (uint32_t)surfaceField(surface, BALDUR_GOP_SURFACE_PLANES, BALDUR_GOP_SURFACE_PLANES_WIDTH);
}

#include "WujiSleep.h"

extern "C" __attribute__((weak)) bool baldur_backlight_power(bool on)
{
    (void)on;
    return false;
}
extern "C" __attribute__((weak)) uint32_t baldur_backlight_rescue_gen(void)
{
    return 0u;
}
extern "C" __attribute__((weak)) bool baldur_backlight_power_for_rescue_gen(bool on, uint32_t expectedRescueGen)
{
    (void)expectedRescueGen;
    return baldur_backlight_power(on);
}
extern "C" void baldur_backlight_ensure_lit(void) __attribute__((weak_import));
extern "C" void baldur_touch_force_enable(void) __attribute__((weak_import));
extern "C" bool wuji_extdisp_plugged(void);
extern "C" bool wuji_extdisp_mode_switching(void);
extern "C" void wuji_extdisp_clear_mode_switch(void);
extern "C" void baldur_dpu_power(bool on);
extern "C" void native_legacy_power_transition(bool on);
extern "C" int wuji_dpout_quiesce(uint32_t ms);
extern "C" void wuji_dpout_resume(void) __attribute__((weak_import));

namespace {
bool extConnectedNow()
{
    return wuji_extdisp_plugged() || wuji_extdisp_mode_switching();
}

volatile uint32_t gInternalDisplayOn = 1u;
volatile uint32_t gExtDisplayOn = 1u;

struct PmCoordinatorState {
    IOLock *lock = nullptr;
    bool workerStarted = false;
    bool internalOn = true;
    bool internalAppliedOn = true;
    uint64_t internalGen = 0;
    uint64_t internalAppliedGen = 0;
    uint32_t internalRescueGen = 0;
    bool extOn = true;
    bool extPlugged = false;
    bool extModeSwitching = false;
    bool dpQuietApplied = false;
    uint32_t quiesceRetries = 0;
    uint64_t gen = 0;
};

constexpr uint32_t kDpQuiesceWaitMs = 150u;
constexpr uint32_t kMaxDpQuiesceRetries = 12u;
PmCoordinatorState gPm;

IOLock *pmLock()
{
    IOLock *lock = __atomic_load_n(&gPm.lock, __ATOMIC_ACQUIRE);
    if (!lock) {
        IOLock *cand = IOLockAlloc();
        if (!cand) return nullptr;
        if (__atomic_compare_exchange_n(&gPm.lock, &lock, cand,
                                        false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            lock = cand;
        } else {
            IOLockFree(cand);
        }
    }
    return lock;
}

void pmCoordinatorWorker(void *, wait_result_t)
{
    thread_set_thread_name(current_thread(), "baldur pm coord");
    IOLock *lock = pmLock();
    if (!lock) {
        thread_terminate(current_thread());
        return;
    }

    static constexpr uint32_t kBackoffMs[5] = { 50u, 100u, 200u, 400u, 500u };

    IOLockLock(lock);
    for (;;) {
        /* 1. Strictly serialize internal DPU + backlight power transitions in generation order,
         * skipping stale OFF requests whenever a newer ON or rescue has arrived. */
        if (gPm.internalAppliedGen != gPm.internalGen) {
            const uint64_t snapInternalGen = gPm.internalGen;
            const bool wantInternalOn = gPm.internalOn;
            const uint32_t snapRescueGen = gPm.internalRescueGen;
            IOLockUnlock(lock);
            baldur_dpu_power(wantInternalOn);
            (void)baldur_backlight_power_for_rescue_gen(wantInternalOn, snapRescueGen);
            IOLockLock(lock);
            gPm.internalAppliedGen = snapInternalGen;
            gPm.internalAppliedOn = wantInternalOn;
            continue;
        }

        /* 2. Always re-read the single authoritative atomic plugged / mode-switch state under gPm.lock. */
        const uint64_t snapGen = gPm.gen;
        const bool realPlugged = wuji_extdisp_plugged();
        const bool modeSwitching = !realPlugged && wuji_extdisp_mode_switching();
        const bool extPlugged = realPlugged || modeSwitching;
        const bool modeSwitchExpiredWithoutPlug =
            (gPm.extModeSwitching && !realPlugged && !modeSwitching);
        gPm.extPlugged = extPlugged;
        gPm.extModeSwitching = modeSwitching;
        const bool extActive = gPm.extOn && extPlugged;
        const bool wantDpQuiet = (!gPm.internalOn && !extActive);

        if (modeSwitchExpiredWithoutPlug && !gPm.internalOn && wuji_sleep_holds() == 0) {
            IOLockUnlock(lock);
            native_legacy_power_transition(true);
            if (baldur_touch_force_enable) {
                baldur_touch_force_enable();
            }
            if (baldur_backlight_ensure_lit) {
                baldur_backlight_ensure_lit();
            }
            IOLockLock(lock);
            continue;
        }

        if (wantDpQuiet == gPm.dpQuietApplied) {
            gPm.quiesceRetries = 0u;
            if (modeSwitching && !gPm.internalOn) {
                /* Poll at 500ms while holding mode-switch so deadline expiry is observed promptly. */
                uint64_t pollDeadline = 0;
                clock_interval_to_deadline(500u, NSEC_PER_MSEC, &pollDeadline);
                (void)IOLockSleepDeadline(lock, &gPm.gen, pollDeadline, THREAD_UNINT);
            } else {
                IOLockSleep(lock, &gPm.gen, THREAD_UNINT);
            }
            continue;
        }

        if (!wantDpQuiet) {
            gPm.quiesceRetries = 0u;
            IOLockUnlock(lock);
            if (wuji_dpout_resume) {
                wuji_dpout_resume();
            }
            IOLockLock(lock);
            gPm.dpQuietApplied = false;
            continue;
        }

        IOLockUnlock(lock);
        const int rc = wuji_dpout_quiesce(kDpQuiesceWaitMs);
        IOLockLock(lock);
        if (rc == 0) {
            gPm.dpQuietApplied = true;
            gPm.quiesceRetries = 0u;
            continue;
        }

        if (gPm.gen != snapGen || gPm.internalAppliedGen != gPm.internalGen) {
            gPm.quiesceRetries = 0u;
            continue;
        }

        if ((rc == ETIMEDOUT || rc == EBUSY) && gPm.quiesceRetries < kMaxDpQuiesceRetries) {
            const uint32_t idx = (gPm.quiesceRetries < 5u) ? gPm.quiesceRetries : 4u;
            const uint32_t delayMs = kBackoffMs[idx];
            gPm.quiesceRetries++;
            uint64_t deadline = 0;
            clock_interval_to_deadline(delayMs, NSEC_PER_MSEC, &deadline);
            (void)IOLockSleepDeadline(lock, &gPm.gen, deadline, THREAD_UNINT);
            continue;
        }

        printf("BALDUR GopDisplay: DP quiesce stopped retrying rc=%d attempts=%u (gen=%llu)\n",
               rc, gPm.quiesceRetries, (unsigned long long)gPm.gen);
        gPm.quiesceRetries = 0u;
        IOLockSleep(lock, &gPm.gen, THREAD_UNINT);
    }
}

void ensurePmWorkerLocked()
{
    if (gPm.workerStarted) return;
    gPm.workerStarted = true;
    thread_t th = nullptr;
    if (kernel_thread_start(pmCoordinatorWorker, nullptr, &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    } else {
        gPm.workerStarted = false;
    }
}
}  // namespace

extern "C" bool baldur_internal_display_is_on(void)
{
    return __atomic_load_n(&gInternalDisplayOn, __ATOMIC_ACQUIRE) != 0u;
}

extern "C" bool baldur_ext_display_active(void)
{
    return (__atomic_load_n(&gExtDisplayOn, __ATOMIC_ACQUIRE) != 0u) &&
           extConnectedNow();
}

extern "C" bool baldur_display_is_on(void)
{
    return baldur_internal_display_is_on() || baldur_ext_display_active();
}

namespace {
volatile uintptr_t gBootScanoutVa = 0;
uint64_t gBootScanoutBytes = 0;
}

extern "C" bool native_legacy_gop_mapping_observed(IOService *display, IOMemoryMap *mapping,
                                                   uint32_t width, uint32_t height)
{
    if (!display || !mapping || !width || !height) {
        return false;
    }
    uint32_t sample = 0;
    PE_parse_boot_argn("baldur-gop-sample", &sample, sizeof(sample));
    __atomic_store_n(&gPixelSampleEnabled, sample == 1, __ATOMIC_RELAXED);
    gBootScanoutBytes = (uint64_t)mapping->getLength();
    __atomic_store_n(&gBootScanoutVa, (uintptr_t)mapping->getVirtualAddress(), __ATOMIC_RELEASE);
    return mapping->getVirtualAddress() != 0 && mapping->getLength() != 0;
}

extern "C" void baldur_gop_blank_now(void)
{
    const uintptr_t va = __atomic_load_n(&gBootScanoutVa, __ATOMIC_ACQUIRE);
    const uint64_t bytes = gBootScanoutBytes;
    if (!va || !bytes || (bytes & 3u) != 0) {
        return;
    }
    volatile uint32_t *pixels = reinterpret_cast<volatile uint32_t *>(va);
    const uint64_t count = bytes / 4u;
    for (uint64_t i = 0; i < count; ++i) {
        pixels[i] = 0xff000000u;
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

extern "C" void native_legacy_power_transition(bool on)
{
    IOLock *lock = pmLock();
    bool changed = false;
    bool extActive = false;
    uint32_t rescueGen = baldur_backlight_rescue_gen();
    if (lock) {
        IOLockLock(lock);
        gPm.extPlugged = extConnectedNow();
        changed = (gPm.internalOn != on);
        if (changed) {
            gPm.internalOn = on;
            __atomic_store_n(&gInternalDisplayOn, on ? 1u : 0u, __ATOMIC_RELEASE);
            gPm.internalRescueGen = baldur_backlight_rescue_gen();
            gPm.internalGen++;
            gPm.gen++;
            ensurePmWorkerLocked();
            IOLockWakeup(lock, &gPm.gen, true);
        }
        extActive = gPm.extOn && gPm.extPlugged;
        IOLockUnlock(lock);
    } else {
        const uint32_t next = on ? 1u : 0u;
        changed = (__atomic_exchange_n(&gInternalDisplayOn, next, __ATOMIC_ACQ_REL) != next);
        extActive = baldur_ext_display_active();
        if (changed) {
            baldur_dpu_power(on);
            (void)baldur_backlight_power_for_rescue_gen(on, rescueGen);
        }
    }
    if (!changed) {
        return;
    }
    printf("BALDUR GopDisplay: internal pm -> %s (extActive=%u)\n",
           on ? "ON" : "OFF", extActive ? 1u : 0u);
}

extern "C" void baldur_ext_power_transition(bool on)
{
    IOLock *lock = pmLock();
    bool changed = false;
    bool internalOn = true;
    if (lock) {
        IOLockLock(lock);
        gPm.extPlugged = extConnectedNow();
        changed = (gPm.extOn != on);
        if (changed) {
            gPm.extOn = on;
            __atomic_store_n(&gExtDisplayOn, on ? 1u : 0u, __ATOMIC_RELEASE);
            gPm.gen++;
            ensurePmWorkerLocked();
            IOLockWakeup(lock, &gPm.gen, true);
        }
        internalOn = gPm.internalOn;
        IOLockUnlock(lock);
    } else {
        const uint32_t next = on ? 1u : 0u;
        changed = (__atomic_exchange_n(&gExtDisplayOn, next, __ATOMIC_ACQ_REL) != next);
        internalOn = baldur_internal_display_is_on();
    }
    if (!changed) {
        return;
    }
    printf("BALDUR ExtDisplay: ext pm -> %s (internalOn=%u)\n",
           on ? "ON" : "OFF", internalOn ? 1u : 0u);
}

extern "C" void baldur_ext_plugged_notify(void)
{
    IOLock *lock = pmLock();
    if (!lock) return;
    IOLockLock(lock);
    const bool realPlugged = wuji_extdisp_plugged();
    const bool modeSwitching = !realPlugged && wuji_extdisp_mode_switching();
    const bool plugged = realPlugged || modeSwitching;
    const bool changed = (gPm.extPlugged != plugged) ||
                         (gPm.extModeSwitching != modeSwitching) ||
                         (plugged && gPm.dpQuietApplied);
    gPm.extPlugged = plugged;
    gPm.extModeSwitching = modeSwitching;
    if (changed) {
        gPm.gen++;
        ensurePmWorkerLocked();
        IOLockWakeup(lock, &gPm.gen, true);
    }
    IOLockUnlock(lock);
}

extern "C" void baldur_on_extdisp_gone(void)
{
    wuji_extdisp_clear_mode_switch();
    const bool systemSleeping = (wuji_sleep_holds() != 0);
    IOLock *lock = pmLock();
    bool internalOn = baldur_internal_display_is_on();
    if (lock) {
        IOLockLock(lock);
        gPm.extPlugged = extConnectedNow();
        gPm.extModeSwitching = false;
        if (!systemSleeping) {
            gPm.extOn = true;
            __atomic_store_n(&gExtDisplayOn, 1u, __ATOMIC_RELEASE);
        }
        gPm.gen++;
        ensurePmWorkerLocked();
        IOLockWakeup(lock, &gPm.gen, true);
        internalOn = gPm.internalOn;
        IOLockUnlock(lock);
    } else {
        if (!systemSleeping) {
            __atomic_store_n(&gExtDisplayOn, 1u, __ATOMIC_RELEASE);
        }
    }

    if (systemSleeping) {
        printf("BALDUR ExtDisplay: gone during whole-system sleep (skipping backlight/touch rescue)\n");
        return;
    }

    printf("BALDUR ExtDisplay: gone -> L5 failsafe (internalOn=%u)\n", internalOn ? 1u : 0u);
    if (!internalOn) {
        native_legacy_power_transition(true);
    }
    if (baldur_touch_force_enable) {
        baldur_touch_force_enable();
    }
    if (baldur_backlight_ensure_lit) {
        baldur_backlight_ensure_lit();
    }
}

extern "C" void native_legacy_registration_observed(IOService *display)
{
    if (display) {
        printf("BALDUR GopDisplay: registered %s\n", display->getName());
    }
}

extern "C" void native_legacy_swap_stage(unsigned stage)
{
    /* pl52: the display raises stage 1 on the flip and further stages on later
     * paths; recording which ones were reached separates "the swap never got
     * here" from "the swap got here and the scanout did not follow". */
    if (stage < 32 && !(gSwapStagesSeen & (1u << stage))) {
        gSwapStagesSeen |= 1u << stage;
        printf("BALDUR GopDisplay: swap stage %u reached\n", stage);
    }
}

extern "C" void native_legacy_client_enter(task_t task, uint32_t type)
{
    gClientEntries = gClientEntries + 1;
    if (!gClientLogged) {
        gClientLogged = true;
        printf("BALDUR GopDisplay: first user client entry type=%u task=%p\n",
               (unsigned)type, (void *)task);
    }
}

extern "C" void native_legacy_client_observed(IOReturn status, IOUserClient *client)
{
    if (!gClientObservedLogged) {
        gClientObservedLogged = true;
        printf("BALDUR GopDisplay: first user client status=%x client=%p entries=%llu\n",
               (unsigned)status, (void *)client, (unsigned long long)gClientEntries);
    }
}

extern "C" void native_legacy_mode_observed(unsigned which, uint32_t first, uint32_t second,
                                            IOReturn status)
{
    /* The six macOS IOMFB display-client entry points, in the order
     * setDigitalOutMode, setDisplayDevice, setGammaTable, setColorRemapMode,
     * getColorRemapMode, swapSetColorMatrix. A first call that answers
     * kIOReturnUnsupported here is the reason WindowServer never presents. */
    if (which < 7 && !gModeLogged[which]) {
        gModeLogged[which] = true;
        printf("BALDUR GopDisplay: first mode call %u args=%08x/%08x status=%x\n",
               which, (unsigned)first, (unsigned)second, (unsigned)status);
    }
}

extern "C" void native_legacy_pm_observed(unsigned event, IOReturn status, unsigned long ordinal)
{
    (void)event;
    (void)status;
    (void)ordinal;
}

extern "C" void native_legacy_frame_observed(unsigned kind, uint64_t count, uint64_t minx,
                                             uint64_t miny, uint64_t maxx, uint64_t maxy)
{
    gFrames = gFrames + 1;
    if (!gFrameLogged) {
        gFrameLogged = true;
        printf("BALDUR GopDisplay: first frame kind=%u count=%llu rect=%llu,%llu-%llu,%llu\n",
               (unsigned)kind, (unsigned long long)count, (unsigned long long)minx,
               (unsigned long long)miny, (unsigned long long)maxx, (unsigned long long)maxy);
    }
}

extern "C" void native_legacy_frame_colors_observed(const uint32_t *colors, const uint64_t *counts, uint64_t other)
{
    (void)colors;
    (void)counts;
    (void)other;
}

extern "C" void native_legacy_swap_validation_observed(bool accepted, unsigned reason,
                                                       const void *request, const void *surface)
{
    /* Reasons: 1 gate off or no request, 2 no single surface, 3 layers/rects/
     * options/dimensions refused, 4 surface format/geometry/backing refused,
     * 5 accepted blank swap, 0 accepted. */
    if (accepted) {
        if (!gAcceptLogged) {
            OSObject *object = (OSObject *)const_cast<void *>(surface);
            gAcceptLogged = true;
            printf("BALDUR GopDisplay: first swap accepted reason=%u request=%p surface=%p "
                   "%llux%llu fmt=%08x planes=%u stride=%llu alloc=%llu\n",
                   reason, request, surface,
                   (unsigned long long)native_legacy_surface_width(object),
                   (unsigned long long)native_legacy_surface_height(object),
                   (unsigned)native_legacy_surface_format(object),
                   (unsigned)native_legacy_surface_planes(object),
                   (unsigned long long)native_legacy_surface_stride(object),
                   (unsigned long long)native_legacy_surface_allocation(object));
        }
    } else if (!gRejectLogged) {
        gRejectLogged = true;
        printf("BALDUR GopDisplay: first swap rejected reason=%u request=%p surface=%p\n",
               reason, request, surface);
    }
}

extern "C" void native_legacy_surface_rejected(uint64_t width, uint64_t height, uint32_t format,
                                               uint32_t planes, uint64_t stride, uint64_t allocation,
                                               uint64_t length)
{
    gRejectedSurfaces = gRejectedSurfaces + 1;
    if (!gSurfaceLogged) {
        gSurfaceLogged = true;
        printf("BALDUR GopDisplay: first surface rejected %llux%llu fmt=%08x planes=%u "
               "stride=%llu alloc=%llu length=%llu\n",
               (unsigned long long)width, (unsigned long long)height, (unsigned)format,
               (unsigned)planes, (unsigned long long)stride,
               (unsigned long long)allocation, (unsigned long long)length);
    }
}

extern "C" bool native_legacy_prepare_scanout(void)
{
    /* Legacy 0x0ae01000 INTF wait path belonged to a previous-generation SoC
     * (TB323FU / SM8850P MDSS lives at 0x09800000 and is managed by BaldurDpu). */
    baldur_dpu_note_prepare();
    return true;
}

extern "C" void native_legacy_transfer_observed(IOReturn status, const void *request, uint64_t bytes)
{
    if (status == kIOReturnSuccess) {
        gTransfers = gTransfers + 1;
        if (!gTransferOkLogged) {
            gTransferOkLogged = true;
            printf("BALDUR GopDisplay: first transfer ok bytes=%llu request=%p transfers=%llu\n",
                   (unsigned long long)bytes, request, (unsigned long long)gTransfers);
        }
    } else if (!gTransferFailLogged) {
        gTransferFailLogged = true;
        printf("BALDUR GopDisplay: first transfer failed status=%x request=%p\n",
               (unsigned)status, request);
    }
}

volatile uint64_t gCopyCount;
volatile uint64_t gCopyTicksLast;
volatile uint64_t gCopyTicksMax;
volatile uint64_t gCopyTicksSum;
volatile uint64_t gCopyBytesLast;

extern "C" void native_legacy_copy_timing_observed(uint64_t ticks, uint64_t bytes)
{
    gCopyCount = gCopyCount + 1;
    gCopyTicksLast = ticks;
    gCopyTicksSum = gCopyTicksSum + ticks;
    gCopyBytesLast = bytes;
    if (ticks > gCopyTicksMax) {
        gCopyTicksMax = ticks;
    }
}

extern "C" uint64_t native_legacy_gop_sample_begin(uint32_t *before, unsigned capacity,
    const void *source, uint64_t sourceBytes, uint64_t sourceStride,
    const volatile void *scanout, uint64_t scanoutBytes, uint64_t scanoutStride,
    uint32_t width, uint32_t height)
{
    if (!__atomic_load_n(&gPixelSampleEnabled, __ATOMIC_RELAXED)) return 0;
    const uint64_t frame = __atomic_add_fetch(&gPixelSampleFrame, 1, __ATOMIC_RELAXED);
    if (frame > 4 && frame % 16) return 0;
    if (!before || capacity < kPixelSampleCount || ((uintptr_t(scanout) | scanoutStride) & 3) != 0 ||
        !pixelSampleLayout(source, sourceBytes, sourceStride, width, height) ||
        !pixelSampleLayout(scanout, scanoutBytes, scanoutStride, width, height)) return 0;

    const auto *sourceBytesAt = static_cast<const uint8_t *>(source);
    for (unsigned region = 0; region < kPixelSampleRegionCount; ++region) {
        for (unsigned point = 0; point < kPixelSamplesPerRegion; ++point) {
            uint64_t x, y;
            pixelSamplePoint(region, point, width, height, x, y);
            memcpy(&before[region * kPixelSamplesPerRegion + point],
                   sourceBytesAt + y * sourceStride + x * sizeof(uint32_t), sizeof(uint32_t));
        }
    }
    return frame;
}

// Called after the scanout store barrier, before the swap retires and while both maps are live.
extern "C" void native_legacy_gop_sample_end(uint64_t frame, uint64_t timeUs, const uint32_t *before,
    const void *source, uint64_t sourceStride, uint64_t sourceOffset, uint32_t format,
    const volatile void *scanout, uint64_t scanoutStride, uint32_t width, uint32_t height)
{
    const auto *sourceBytesAt = static_cast<const uint8_t *>(source);
    const auto *scanoutBytesAt = static_cast<const volatile uint8_t *>(scanout);
    PixelSampleResult result = {frame, timeUs, sourceStride, sourceOffset, scanoutStride, format, width, height, {}};
    bool sourceChanged = false, scanoutMismatch = false;
    for (unsigned region = 0; region < kPixelSampleRegionCount; ++region) {
        auto &counts = result.counts[region];
        for (unsigned point = 0; point < kPixelSamplesPerRegion; ++point) {
            uint64_t x, y;
            pixelSamplePoint(region, point, width, height, x, y);
            const uint32_t first = before[region * kPixelSamplesPerRegion + point];
            uint32_t after;
            const uint64_t column = x * sizeof(uint32_t);
            memcpy(&after, sourceBytesAt + y * sourceStride + column, sizeof(after));
            const auto *target = reinterpret_cast<const volatile uint32_t *>(scanoutBytesAt + y * scanoutStride + column);
            const uint32_t scanned = *target;
            counts.sourceBlack += pixelSampleBlack(first);
            counts.scanoutBlack += pixelSampleBlack(scanned);
            counts.sourceGreen += pixelSampleGreen(first);
            counts.scanoutGreen += pixelSampleGreen(scanned);
            counts.sourceChanged += first != after;
            counts.scanoutMismatch += first == after && first != scanned;
        }
        sourceChanged |= counts.sourceChanged != 0;
        scanoutMismatch |= counts.scanoutMismatch != 0;
    }
    if (!lockPixelSampleResult()) return;
    gPixelSampleResult = result;
    ++gPixelSampleReports;
    gPixelSampleChangedFrames += sourceChanged;
    gPixelSampleMismatchFrames += scanoutMismatch;
    unlockPixelSampleResult();
}

extern "C" bool native_legacy_gop_frame_begin(const void *source, uint64_t sourceBytes, uint64_t sourceStride,
    const volatile void *scanout, uint64_t scanoutBytes, uint64_t scanoutStride, uint32_t width, uint32_t height)
{
    if (__atomic_load_n(&gFrameState, __ATOMIC_RELAXED) != kFrameArmed ||
        ((uintptr_t(scanout) | scanoutStride) & 3) != 0 ||
        !pixelSampleLayout(source, sourceBytes, sourceStride, width, height) ||
        !pixelSampleLayout(scanout, scanoutBytes, scanoutStride, width, height)) return false;

    uint32_t expected = kFrameArmed;
    if (!__atomic_compare_exchange_n(&gFrameState, &expected, kFrameCapturing, false,
                                     __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) return false;
    const auto *bytes = static_cast<const uint8_t *>(source);
    frameThumbnail(gFrameCapture->source, width, height, sourceStride, [bytes](uint64_t offset) {
        uint32_t pixel;
        memcpy(&pixel, bytes + offset, sizeof(pixel));
        return pixel;
    });
    return true;
}

// The CPU copy's error path leaves the explicit request armed for a later swap.
extern "C" void native_legacy_gop_frame_abort(void)
{
    __atomic_store_n(&gFrameState, kFrameArmed, __ATOMIC_RELEASE);
}

// Called after the scanout store barrier with the same validated mapping and geometry.
extern "C" void native_legacy_gop_frame_end(uint64_t timeUs, uint32_t format,
    const volatile void *scanout, uint64_t scanoutStride, uint32_t width, uint32_t height)
{
    const auto *bytes = static_cast<const volatile uint8_t *>(scanout);
    frameThumbnail(gFrameCapture->scanout, width, height, scanoutStride, [bytes](uint64_t offset) {
        return *reinterpret_cast<const volatile uint32_t *>(bytes + offset);
    });
    gFrameCapture->timeUs = timeUs;
    gFrameCapture->format = format;
    gFrameCapture->width = width;
    gFrameCapture->height = height;
    __atomic_store_n(&gFrameState, kFrameReady, __ATOMIC_RELEASE);
}

extern "C" void baldur_gop_frame_command(const char *arg, void (*emit)(const char *, size_t))
{
    if (!emit) return;
    if (!arg) arg = "";
    const bool arm = strcmp(arg, "arm") == 0;
    const bool status = *arg == '\0' || strcmp(arg, "status") == 0;
    uint32_t id = 0, row = 0;
    bool scanout = false;
    if (!arm && !status && !frameReadArgs(arg, id, scanout, row)) {
        frameCommandError(emit, "syntax");
        return;
    }
    const bool enabled = frameCaptureRequested();
    if (!enabled && !arm && !status) {
        frameCommandError(emit, "disabled");
        return;
    }
    // Capture writes without this lock. The display publishes immutable buffers
    // only when it sets Ready, and only the command path can rearm Ready.
    if (__atomic_exchange_n(&gFrameCommandLock, 1, __ATOMIC_ACQUIRE)) {
        frameCommandError(emit, "busy");
        return;
    }
    uint32_t state = __atomic_load_n(&gFrameState, __ATOMIC_ACQUIRE);
    char line[4 * kFrameWidth + 80];
    int bytes = 0;
    if (arm || status) {
        if (arm && enabled && (state == kFrameIdle || state == kFrameReady)) {
            if (!gFrameCapture) gFrameCapture = static_cast<FrameCapture *>(IOMallocZeroData(sizeof(FrameCapture)));
            if (!gFrameCapture) {
                __atomic_store_n(&gFrameCommandLock, 0, __ATOMIC_RELEASE);
                frameCommandError(emit, "no-memory");
                return;
            }
            if (++gFrameCapture->id == 0) ++gFrameCapture->id;
            state = kFrameArmed;
            __atomic_store_n(&gFrameState, state, __ATOMIC_RELEASE);
        }
        const char *name = !enabled ? "disabled" : state == kFrameIdle ? "idle" :
                           state == kFrameArmed ? "armed" : state == kFrameCapturing ? "capturing" : "ready";
        id = enabled && gFrameCapture ? gFrameCapture->id : 0;
        if (state == kFrameReady && enabled) {
            bytes = snprintf(line, sizeof(line), "BALDUR FRAME status state=%s id=%u w=%u h=%u "
                             "us=%llu format=%08x source_w=%u source_h=%u\n", name, id, kFrameWidth, kFrameHeight,
                             (unsigned long long)gFrameCapture->timeUs, gFrameCapture->format,
                             gFrameCapture->width, gFrameCapture->height);
        } else {
            bytes = snprintf(line, sizeof(line), "BALDUR FRAME status state=%s id=%u w=%u h=%u\n",
                             name, id, kFrameWidth, kFrameHeight);
        }
    } else if (state != kFrameReady || id != gFrameCapture->id) {
        __atomic_store_n(&gFrameCommandLock, 0, __ATOMIC_RELEASE);
        frameCommandError(emit, state != kFrameReady ? "not-ready" : "wrong-id");
        return;
    } else {
        bytes = snprintf(line, sizeof(line), "BALDUR FRAME row id=%u side=%s y=%u data=", id, scanout ? "dst" : "src", row);
        if (bytes > 0 && size_t(bytes) + kFrameWidth * 4 < sizeof(line)) {
            const auto &pixels = scanout ? gFrameCapture->scanout[row] : gFrameCapture->source[row];
            constexpr char hex[] = "0123456789abcdef";
            for (const uint16_t pixel : pixels) {
                line[bytes++] = hex[(pixel >> 12) & 15];
                line[bytes++] = hex[(pixel >> 8) & 15];
                line[bytes++] = hex[(pixel >> 4) & 15];
                line[bytes++] = hex[pixel & 15];
            }
            line[bytes++] = '\n';
        } else {
            bytes = 0;
        }
    }
    __atomic_store_n(&gFrameCommandLock, 0, __ATOMIC_RELEASE);
    if (bytes > 0 && size_t(bytes) < sizeof(line)) emit(line, size_t(bytes));
}

extern "C" void native_legacy_retirement_observed(IOService *display)
{
    gRetirements = gRetirements + 1;
    if (!gRetireLogged) {
        gRetireLogged = true;
        printf("BALDUR GopDisplay: first retirement display=%p retires=%llu\n",
               (void *)display, (unsigned long long)gRetirements);
    }
}

extern "C" void baldur_gop_display_report(void)
{
    /* pl52: the CDC "disp" verb. Everything the pl51 log could not show: how many
     * clients arrived, how many frames reached the scanout, and - the decisive
     * one - where each submitted swap stopped inside the lifecycle below. */
    printf("BALDUR GopDisplay: disp clients=%llu frames=%llu transfers=%llu retire=%llu "
           "vsync_send=%llu vsync_deliv=%llu rejected=%llu hotplug=%llu swapinfo=%llu/%llu "
           "guards=%llu\n",
           (unsigned long long)gClientEntries, (unsigned long long)gFrames,
           (unsigned long long)gTransfers, (unsigned long long)gRetirements,
           (unsigned long long)gVsyncSends, (unsigned long long)gVsyncDelivered,
           (unsigned long long)gRejectedSurfaces, (unsigned long long)gHotplugSends,
           (unsigned long long)gSwapInfoSends, (unsigned long long)gSwapInfoDelivered,
           (unsigned long long)gGuardHits);
    printf("BALDUR GopDisplay: swap validated=%u kicks=%u inflight=%u notready=%u nohead=%u "
           "latchbusy=%u fence=%u copy=%u blank=%u flips=%u latches=%u retires=%u slow=%u "
           "maxus=%u totalus=%u depth=%u\n",
           native_legacy_swapstat[0], native_legacy_swapstat[1], native_legacy_swapstat[2],
           native_legacy_swapstat[3], native_legacy_swapstat[4], native_legacy_swapstat[5],
           native_legacy_swapstat[6], native_legacy_swapstat[7], native_legacy_swapstat[8],
           native_legacy_swapstat[9], native_legacy_swapstat[10], native_legacy_swapstat[11],
           native_legacy_swapstat[12], native_legacy_swapstat[13], native_legacy_swapstat[14],
           native_legacy_swapstat[15]);
    printf("BALDUR GopDisplay: formats bgra=%u abgr=%u half=%u refused=%u lastfmt=%08x "
           "direct=%u gpu8=%u gpu16=%u cpu8=%u cpu16=%u\n",
           native_legacy_formats[0], native_legacy_formats[1], native_legacy_formats[2],
           native_legacy_formats[3], native_legacy_formats[4], native_legacy_formats[5],
           native_legacy_formats[6], native_legacy_formats[7], native_legacy_formats[8],
           native_legacy_formats[9]);
    printf("BALDUR GopDisplay: scanout flips=%u mapped=%u mapfail=%u released=%u copies=%u "
           "bootflips=%u gpuwait=%u waitus=%u maxwait=%u long250=%u miss8=%u "
           "surfaces=%u checked=%u\n",
           native_legacy_direct[0], native_legacy_direct[1], native_legacy_direct[2],
           native_legacy_direct[6], native_legacy_direct[7], native_legacy_direct[8],
           native_legacy_direct[9], native_legacy_direct[10], native_legacy_direct[11],
           native_legacy_direct[12], native_legacy_direct[13],
           native_legacy_surfaces[0], native_legacy_surfaces[1]);
    /* Legacy 0x0ae01000 INTF scanout-wait path removed on TB323FU (SM8850P). */
    {
        uint64_t lastNs = 0, maxNs = 0, sumNs = 0;
        const uint64_t cnt = gCopyCount;
        absolutetime_to_nanoseconds(gCopyTicksLast, &lastNs);
        absolutetime_to_nanoseconds(gCopyTicksMax, &maxNs);
        absolutetime_to_nanoseconds(gCopyTicksSum, &sumNs);
        printf("BALDUR GopDisplay: copy n=%llu bytes=%llu last_us=%llu avg_us=%llu max_us=%llu\n",
               (unsigned long long)cnt, (unsigned long long)gCopyBytesLast,
               (unsigned long long)(lastNs / 1000ull),
               (unsigned long long)(cnt ? (sumNs / 1000ull) / cnt : 0ull),
               (unsigned long long)(maxNs / 1000ull));
    }

    if (!__atomic_load_n(&gPixelSampleEnabled, __ATOMIC_RELAXED) || !lockPixelSampleResult()) return;
    const auto sample = gPixelSampleResult;
    const uint64_t reports = gPixelSampleReports;
    const uint64_t sourceChanged = gPixelSampleChangedFrames;
    const uint64_t scanoutMismatch = gPixelSampleMismatchFrames;
    unlockPixelSampleResult();
    printf("BALDUR GopDisplay: sample reports=%llu changed_frames=%llu mismatch_frames=%llu "
           "cpu_frame=%llu us=%llu %ux%u format=%08x source_stride=%llu source_offset=%llu scanout_stride=%llu\n",
           (unsigned long long)reports, (unsigned long long)sourceChanged, (unsigned long long)scanoutMismatch,
           (unsigned long long)sample.frame, (unsigned long long)sample.timeUs, sample.width, sample.height, sample.format,
           (unsigned long long)sample.sourceStride, (unsigned long long)sample.sourceOffset, (unsigned long long)sample.scanoutStride);
    if (!reports) return;
    for (unsigned region = 0; region < kPixelSampleRegionCount; ++region) {
        const auto &counts = sample.counts[region];
        printf("BALDUR GopDisplay: sample %s points=%u black_src/dst=%u/%u green_src/dst=%u/%u changed=%u mismatch=%u\n",
               kPixelSampleRegions[region].name, kPixelSamplesPerRegion, counts.sourceBlack, counts.scanoutBlack,
               counts.sourceGreen, counts.scanoutGreen, counts.sourceChanged, counts.scanoutMismatch);
    }
}

extern "C" bool native_legacy_gpu_offer(void *display, IOMemoryDescriptor *memory, uint64_t stride,
                                        uint32_t width, uint32_t height, uint32_t format)
{
    const struct baldur_dpu_frame_meta meta = consumeThreadSurfaceMeta(memory, stride, width, height);
    return baldur_dpu_offer(display, memory, stride, width, height, format, &meta);
}

extern "C" bool native_legacy_gpu_offer_meta(void *display, IOMemoryDescriptor *memory, uint64_t stride,
                                             uint32_t width, uint32_t height, uint32_t format,
                                             uint32_t fourcc, uint32_t planes,
                                             uint64_t baseOffset, uint64_t allocBytes)
{
    /* Direct stack-passed metadata from NativeLegacyDisplay::kickOnce(), avoiding
     * any thread-local stash/consume race or mismatch. */
    struct baldur_dpu_frame_meta meta = {
        fourcc,
        planes,
        baseOffset,
        allocBytes,
        __atomic_add_fetch(&gHandoffSeq, 1u, __ATOMIC_RELAXED),
        baseOffset != UINT64_MAX && allocBytes != 0u
    };
    return baldur_dpu_offer(display, memory, stride, width, height, format, &meta);
}

extern "C" void native_legacy_gpu_fallback_observed(int status)
{
    (void)status;
}

extern "C" void native_legacy_vsync_notify(void *display, uint64_t timestamp, uint64_t continuousTime,
                                           uint64_t interval)
{
    /* The family's own display-refresh sender. The render server paces its
     * display timer by these messages; pl46's no-op left it without a vblank. */
    gVsyncSends = gVsyncSends + 1;
    typedef void (*Fn)(void *, uint64_t, uint64_t, uint64_t);
    Fn send = legacyFamilyFunction<Fn>(kLegacySwapNotifyDispatchFixture);
    if (!display || !send) {
        if (!gVsyncLogged) {
            gVsyncLogged = true;
            printf("BALDUR GopDisplay: vsync sender unavailable (display=%p slide=%llx), clients get no vblank\n",
                   (void *)display, (unsigned long long)gIoavSlide);
        }
        return;
    }
    if (!gVsyncLogged) {
        gVsyncLogged = true;
        printf("BALDUR GopDisplay: vsync sender live (fixture %llx + slide %llx)\n",
               (unsigned long long)kLegacySwapNotifyDispatchFixture, (unsigned long long)gIoavSlide);
    }
    send(display, timestamp, continuousTime, interval);
    gVsyncDelivered = gVsyncDelivered + 1;
}

extern "C" bool native_legacy_set_refresh_properties(void *display)
{
    /* Publishes IOMFBDisplayRefresh through slot-301 refresh words. Nothing in
     * the family calls it; without it the render server keeps its own 1/60 s
     * heartbeat, so this is pacing fidelity rather than a hard blocker. */
    typedef bool (*Fn)(void *);
    Fn publish = legacyFamilyFunction<Fn>(kLegacyRefreshPropertiesFixture);
    if (!display || !publish) {
        if (!gRefreshLogged) {
            gRefreshLogged = true;
            printf("BALDUR GopDisplay: refresh publisher unavailable (display=%p), render server keeps 1/60 s\n",
                   (void *)display);
        }
        return false;
    }
    bool ok = publish(display);
    if (!gRefreshLogged) {
        gRefreshLogged = true;
        printf("BALDUR GopDisplay: IOMFBDisplayRefresh published=%d\n", ok ? 1 : 0);
    }
    return ok;
}

extern "C" void native_legacy_vsync_observed(unsigned event, unsigned hz)
{
    (void)event;
    (void)hz;
}

extern "C" void native_legacy_swap_info_dispatch(void *display, void *blob)
{
    /* The family's swap-statistics sender. It dereferences the notification
     * object at instance +0x2108 without a null check, so that pointer is tested
     * here first; a display that never started leaves it null and is skipped. */
    gSwapInfoSends = gSwapInfoSends + 1;
    typedef void (*Fn)(void *, void *);
    Fn dispatch = legacyFamilyFunction<Fn>(kLegacySwapInfoDispatchFixture);
    if (!display || !blob || !dispatch) {
        if (!gSwapInfoLogged) {
            gSwapInfoLogged = true;
            printf("BALDUR GopDisplay: swap-info sender unavailable (display=%p blob=%p)\n",
                   (void *)display, blob);
        }
        return;
    }
    uintptr_t notification = 0;
    memcpy(&notification, (const unsigned char *)display + kLegacyNotifyObjectOffset, sizeof(notification));
    if (!notification) {
        if (!gSwapInfoLogged) {
            gSwapInfoLogged = true;
            printf("BALDUR GopDisplay: swap-info sender has no notification object at +%x, skipped\n",
                   kLegacyNotifyObjectOffset);
        }
        return;
    }
    if (!gSwapInfoLogged) {
        gSwapInfoLogged = true;
        printf("BALDUR GopDisplay: swap-info sender live (fixture %llx + slide %llx)\n",
               (unsigned long long)kLegacySwapInfoDispatchFixture, (unsigned long long)gIoavSlide);
    }
    dispatch(display, blob);
    gSwapInfoDelivered = gSwapInfoDelivered + 1;
}

extern "C" void native_legacy_hotplug_notify(void *display, uint64_t state)
{
    gHotplugSends = gHotplugSends + 1;
    typedef void (*Fn)(void *, uint64_t);
    Fn notify = legacyFamilyFunction<Fn>(kLegacyHotPlugNotifyFixture);
    if (display && notify) {
        notify(display, state);
        printf("BALDUR GopDisplay: hotplug state %llu notified via family\n",
               (unsigned long long)state);
        return;
    }
    if (display) {
        uint32_t value = (uint32_t)state;
        memcpy((unsigned char *)display + kLegacyHotPlugState, &value, sizeof(value));
    }
    printf("BALDUR GopDisplay: hotplug state %llu published to the family\n",
           (unsigned long long)state);
}

extern "C" OSObject *native_legacy_default_surface_create(OSObject *root, uint32_t width, uint32_t height)
{
    if (!root || !width || !height || width > 16384u || height > 16384u) {
        return nullptr;
    }
    typedef OSObject *(*CreateFn)(OSObject *, void *, OSDictionary *);
    typedef IOReturn (*AllocFn)(OSObject *);
    CreateFn createFn = legacyFamilyFunction<CreateFn>(kIosurfaceCreateFixture);
    AllocFn allocFn = legacyFamilyFunction<AllocFn>(kIosurfaceAllocateFixture);
    if (!createFn || !allocFn) {
        printf("BALDUR GopDisplay: default surface factories unavailable\n");
        return nullptr;
    }
    const uint64_t stride = ((uint64_t)width * 4ull + 127ull) & ~127ull;
    const uint64_t bytes = (stride * height + 4095ull) & ~4095ull;
    OSDictionary *properties = OSDictionary::withCapacity(6);
    if (!properties) {
        return nullptr;
    }
    const char *keys[6] = {
        "IOSurfaceWidth", "IOSurfaceHeight", "IOSurfaceBytesPerRow",
        "IOSurfaceBytesPerElement", "IOSurfacePixelFormat", "IOSurfaceAllocSize"
    };
    const uint64_t values[6] = {width, height, stride, 4ull, 0x42475241ull, bytes};
    bool valid = true;
    for (unsigned i = 0; i < 6 && valid; ++i) {
        OSNumber *number = OSNumber::withNumber(values[i], 64);
        valid = number && properties->setObject(keys[i], number);
        if (number) {
            number->release();
        }
    }
    OSObject *surface = valid ? createFn(root, nullptr, properties) : nullptr;
    properties->release();
    if (!surface) {
        printf("BALDUR GopDisplay: default surface create failed\n");
        return nullptr;
    }
    IOReturn status = allocFn(surface);
    IOMemoryDescriptor *memory = native_legacy_surface_descriptor(surface);
    valid = (status == kIOReturnSuccess) && memory && memory->getLength() >= bytes &&
            native_legacy_surface_width(surface) == width &&
            native_legacy_surface_height(surface) == height &&
            native_legacy_surface_stride(surface) == stride &&
            native_legacy_surface_format(surface) == 0x42475241u &&
            native_legacy_surface_planes(surface) == 0u;
    if (!valid) {
        printf("BALDUR GopDisplay: default surface invalid status=0x%x %ux%u\n",
               status, width, height);
        surface->release();
        return nullptr;
    }
    return surface;
}

extern "C" OSObject *native_legacy_ioav_timing(const void *data, uint32_t standardType, uint32_t timingStandard)
{
    gIoavRequests = gIoavRequests + 1;
    if (!data) {
        printf("BALDUR GopDisplay: IOAV timing called without data\n");
        return nullptr;
    }
    if (!ioavPrepare()) {
        return nullptr;
    }
    /* withData's own sequence: allocate through the class, then initWithData
     * through the object's live vtable (slot 0x170, diversity 0xf722). */
    OSObject *timing = OSMetaClass::allocClassWithName("IOAVVideoTimingElement");
    if (!timing) {
        printf("BALDUR GopDisplay: IOAV timing allocation failed\n");
        return nullptr;
    }
    uintptr_t vtable = ioavObjectVtable(timing);
    uintptr_t expected = kIoavTimingVtableFixture + 16 + gIoavSlide;
    if (vtable != expected) {
        printf("BALDUR GopDisplay: IOAV timing vtable %p != %p, element rejected\n",
               (void *)vtable, (void *)expected);
        timing->release();
        return nullptr;
    }
    typedef bool (*Fn)(void *, const void *, uint32_t, uint32_t);
    Fn initWithData = ioavEntry<Fn>(vtable, kIoavTimingInitWithDataSlot,
                                    kIoavTimingInitWithDataDiversity);
    bool built = initWithData ? initWithData(timing, data, standardType, timingStandard) : false;
    printf("BALDUR GopDisplay: IOAV timing=%p vtable=%p initWithData=%d%s\n",
           (void *)timing, (void *)vtable, built ? 1 : 0,
           initWithData ? "" : " (slot rejected)");
    if (!built) {
        timing->release();
        return nullptr;
    }
    gIoavTimings = gIoavTimings + 1;
    return timing;
}

extern "C" void native_legacy_ioav_timing_colors(OSObject *timing, OSArray *colors)
{
    if (!timing || !colors) {
        printf("BALDUR GopDisplay: IOAV setColorElements skipped (timing=%p colors=%p)\n",
               (void *)timing, (void *)colors);
        return;
    }
    uintptr_t vtable = ioavObjectVtable(timing);
    typedef void (*Fn)(void *, OSArray *);
    Fn setColorElements = vtable ? ioavEntry<Fn>(vtable, kIoavTimingSetColorElementsSlot,
                                                 kIoavTimingSetColorElementsDiversity) : nullptr;
    if (!setColorElements) {
        printf("BALDUR GopDisplay: IOAV setColorElements unavailable (vtable=%p)\n", (void *)vtable);
        return;
    }
    setColorElements(timing, colors);
    printf("BALDUR GopDisplay: IOAV setColorElements done\n");
}

extern "C" OSObject *native_legacy_ioav_color(uint32_t standardType, uint32_t depth, uint32_t encoding,
                                              uint32_t range, uint32_t eotf, uint32_t colorimetry, bool wide,
                                              const OSDictionary *primaries, const OSDictionary *gamma,
                                              const OSDictionary *matrix, const OSSet *capabilities)
{
    gIoavRequests = gIoavRequests + 1;
    if (!ioavPrepare()) {
        return nullptr;
    }
    if (!gIoavSlideValid) {
        printf("BALDUR GopDisplay: IOAV color skipped, slide unresolved\n");
        return nullptr;
    }
    /* withCapabilities is not virtual: no colour-vtable entry exists for it, so
     * it is called at fixture + slide after the prologue check. */
    uintptr_t address = kIoavColorFactoryFixture + gIoavSlide;
    if (!ioavTextLooksLive(address)) {
        printf("BALDUR GopDisplay: IOAV color factory not at %p, color stays unpublished\n",
               (void *)address);
        return nullptr;
    }
    typedef OSObject *(*Fn)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, bool,
                            const OSDictionary *, const OSDictionary *, const OSDictionary *, const OSSet *);
    Fn withCapabilities = reinterpret_cast<Fn>(
        ptrauth_sign_unauthenticated(reinterpret_cast<void *>(address),
                                     ptrauth_key_function_pointer, 0));
    OSObject *color = withCapabilities(standardType, depth, encoding, range, eotf, colorimetry, wide,
                                       primaries, gamma, matrix, capabilities);
    uintptr_t vtable = color ? ioavObjectVtable(color) : 0;
    uintptr_t expected = kIoavColorVtableFixture + 16 + gIoavSlide;
    printf("BALDUR GopDisplay: IOAV color=%p vtable=%p expected=%p\n",
           (void *)color, (void *)vtable, (void *)expected);
    if (!color || vtable != expected) {
        if (color) {
            color->release();
        }
        return nullptr;
    }
    gIoavColors = gIoavColors + 1;
    return color;
}

// Optional GPU fence / trace hooks from NativeLegacyDisplay.cpp.
//
// M3 has no Adreno hardware driver archive for the SM8850P: the desktop runs
// on NativeSoftGpu + NativeSoftMetal and the GOP CPU copy path.  This archive
// therefore owns the fallback stubs unconditionally - the fence hooks report
// "not known" (so gpuWrote() always decides with the CPU copy path) and the
// trace hooks are disabled.  A future Baldur Adreno driver archive would
// define the real pair; this block is then the one to remove.
extern "C" IOReturn native_legacy_relbufinfo_notify_dispatch(void *display, uint32_t swapID,
                                                             uint64_t time1, uint64_t time2)
{
    typedef IOReturn (*Fn)(void *, uint32_t, uint64_t, uint64_t);
    Fn dispatch = legacyFamilyFunction<Fn>(kLegacyRelbufinfoNotifyFixture);
    if (!display || !dispatch) {
        return kIOReturnSuccess;
    }
    uintptr_t notification = 0;
    memcpy(&notification, (const unsigned char *)display + kLegacyNotifyObjectOffset, sizeof(notification));
    if (!notification) {
        return kIOReturnSuccess;
    }
    return dispatch(display, swapID, time1, time2);
}

extern "C" __attribute__((weak)) bool native_adreno_fences(uint32_t *submitted, uint32_t *retired)
{
    (void)submitted;
    (void)retired;
    return false;
}

extern "C" __attribute__((weak)) bool native_adreno_fences_detail(uint32_t *a, uint32_t *b, uint32_t *c)
{
    (void)a;
    (void)b;
    (void)c;
    return false;
}

extern "C" __attribute__((weak)) bool native_adreno_surface_fence(uint64_t first_pa, uint64_t mid_pa, uint64_t last_pa, void *info)
{
    (void)first_pa;
    (void)mid_pa;
    (void)last_pa;
    (void)info;
    return false;
}

extern "C" __attribute__((weak)) void native_adreno_register_display_wake(void (*cb)(void *ctx), void *ctx)
{
    (void)cb;
    (void)ctx;
}

extern "C" __attribute__((weak)) void native_adreno_arm_display_watch(uint32_t r0Target, uint32_t r1Target,
                                                                      uint32_t globalTarget, bool useSurface)
{
    (void)r0Target;
    (void)r1Target;
    (void)globalTarget;
    (void)useSurface;
}

extern "C" __attribute__((weak)) void native_adreno_disarm_display_watch(void)
{
}

extern "C" int native_gpu_trace_enabled(void)
{
    return 0;
}

extern "C" void native_gpu_trace_record(uint32_t event, uint32_t pid, const uint64_t *values, uint32_t count)
{
    (void)event;
    (void)pid;
    (void)values;
    (void)count;
}

/* M3 weak defaults for optional Adreno/DPU hooks referenced via weak_import by
 * upstream GopFramebuffer NativeLegacyDisplay.cpp. coalesce_weak_for_fixup_chains()
 * promotes these to strong when no hardware GPU/DPU archive is linked (0 chained
 * fixup imports) and defers to real drivers automatically in M4. */
extern "C" __attribute__((weak)) void sheng_gpu_note_display_wait(void)
{
}

extern "C" __attribute__((weak)) volatile uint32_t sheng_system_sleeping = 0u;

extern "C" __attribute__((weak)) void sheng_display_standby_notify(bool off)
{
    (void)off;
}

extern "C" __attribute__((weak)) bool sheng_display_standby_mmio_ready(void)
{
    // This board never gates the internal DPU MMIO window or its clocks for a
    // logical panel-off / s2idle transition: baldur_dpu_power() only suspends
    // VBlank and the panel/backlight work is serialized by the PM coordinator.
    // GopFramebuffer's standby contract (see NativeLegacyDisplay::
    // displayHardwareReady) expects the board hook to stay true through such
    // transitions so an already latched display-sleep/wake swap can retire
    // immediately, instead of stalling WindowServer on the 5 s
    // IOMobileFramebufferSwapWait timeout (observed on M17.1 first boot:
    // "IOMobileFramebufferSwapWait took 5.00 seconds" at both sleep and wake).
    // Tying this to baldur_internal_display_is_on()/wuji_sleep_holds() made the
    // final sleep swap and the first wake swap time out for 5 s each.
    return true;
}

extern "C" __attribute__((weak)) bool sheng_display_standby_wait_awake(void)
{
    // No hardware-gating standby waits exist on this board; MMIO stays
    // accessible.  Actual panel/backlight power-up remains asynchronous and
    // ordered by the GopDisplay PM coordinator.
    return true;
}

extern "C" __attribute__((weak)) bool native_gop_gpu_withdraw(IOService *presenter, void *display)
{
    (void)presenter;
    (void)display;
    return false;
}

extern "C" __attribute__((weak)) bool native_dpu_query_ubwc_surface(
    uint64_t anchor_pa, uint32_t *out_total_bytes, uint32_t *out_pixel_offset,
    uint32_t *out_pixel_pitch, uint32_t *out_flag_pitch)
{
    (void)anchor_pa;
    (void)out_total_bytes;
    (void)out_pixel_offset;
    (void)out_pixel_pitch;
    (void)out_flag_pitch;
    return false;
}

extern "C" __attribute__((weak)) uint64_t native_legacy_surface_plane_offset(OSObject *, uint32_t) { return 0; }
extern "C" __attribute__((weak)) uint64_t native_legacy_surface_plane_stride(OSObject *, uint32_t) { return 0; }
extern "C" __attribute__((weak)) uint64_t native_legacy_surface_plane_width(OSObject *, uint32_t) { return 0; }
extern "C" __attribute__((weak)) uint64_t native_legacy_surface_plane_height(OSObject *, uint32_t) { return 0; }
extern "C" __attribute__((weak)) uint64_t native_legacy_surface_plane_element(OSObject *, uint32_t) { return 0; }
extern "C" __attribute__((weak)) uint64_t native_legacy_surface_plane_size(OSObject *, uint32_t) { return 0; }
extern "C" __attribute__((weak)) OSObject *native_legacy_surface_copy_value(OSObject *, const char *, uint32_t *) { return nullptr; }

extern "C" __attribute__((weak)) bool native_adreno_both_rings_fences(
    uint32_t *r0_sub, uint32_t *r0_hw, uint32_t *r1_sub, uint32_t *r1_hw)
{
    (void)r0_sub;
    (void)r0_hw;
    (void)r1_sub;
    (void)r1_hw;
    return false;
}

extern "C" __attribute__((weak)) bool native_adreno_ring_done_lockfree(
    uint32_t ring_done[2], uint32_t *recovery_epoch)
{
    (void)ring_done;
    (void)recovery_epoch;
    return false;
}

extern "C" __attribute__((weak)) void native_adreno_scanout_released(void)
{
}

extern "C" __attribute__((weak)) bool native_dpu_ubwc_ready(void)
{
    return false;
}

extern "C" __attribute__((weak)) void native_dpu_set_scanout_slot(unsigned slot, uint64_t physical)
{
    (void)slot;
    (void)physical;
}

extern "C" __attribute__((weak)) bool native_dpu_retain_ubwc_companion(
    uint64_t anchor_pa, IOMemoryDescriptor **out_comp,
    uint32_t *out_total_bytes, uint32_t *out_pixel_offset,
    uint32_t *out_pixel_pitch, uint32_t *out_flag_pitch)
{
    (void)anchor_pa;
    (void)out_comp;
    (void)out_total_bytes;
    (void)out_pixel_offset;
    (void)out_pixel_pitch;
    (void)out_flag_pitch;
    return false;
}

extern "C" void baldur_gop_diag(uint32_t *outRot, uint64_t *outFrames,
                                uint64_t *outTransfers, uint64_t *outRejected)
{
    unsigned rot = 0;
    PE_parse_boot_argn("baldur-rotate", &rot, sizeof(rot));
    if (outRot) *outRot = (rot == 90u || rot == 180u || rot == 270u) ? rot : 0u;
    if (outFrames) *outFrames = gFrames;
    if (outTransfers) *outTransfers = gTransfers;
    if (outRejected) *outRejected = gRejectedSurfaces;
}

extern "C" __attribute__((weak)) bool native_dpu_ubwc_companion_matches(
    uint64_t anchor_pa, const IOMemoryDescriptor *comp_desc, bool cur_active)
{
    (void)anchor_pa;
    (void)comp_desc;
    (void)cur_active;
    return false;
}

/* ============================================================================
 * M5 Zero-Allocation Multi-Threaded Striped Scanout Copy & D-Cache Flush Pool
 *
 * Pre-spawns up to (baldur-gop-threads - 1) helper kernel threads (default 4
 * total threads = 3 helpers + caller, clamped 1..6; baldur-gop-threads=1 runs
 * strictly single-threaded inline). Each frame is split into disjoint 16-row
 * bands (for pixel copy/rotation) or 64-byte-aligned ranges (for flush_dcache64)
 * with zero per-frame allocation and zero spinlocks held during work.
 * ============================================================================ */
namespace {

constexpr uint32_t kGopMaxWorkers = 5u;

enum GopCopyJobKind : uint32_t {
    kGopJobNone = 0u,
    kGopJobFlush = 1u,
    kGopJobCopy32 = 2u,
    kGopJobCopyHalf = 3u,
};

struct GopCopyJob {
    uint32_t kind;
    uint32_t width;
    uint32_t height;
    uint32_t physW;
    uint32_t physH;
    uint32_t rot;
    uint32_t useSrgb;
    uintptr_t dst;
    uintptr_t src;
    uint64_t dstStride;
    uint64_t srcStride;
    uint64_t flushBytes;
    const uint8_t *tbl;
};

struct GopCopyPoolState {
    volatile uint32_t initState; /* 0 = uninit, 1 = init in progress, 2 = ready */
    volatile uint32_t busy;
    volatile uint32_t gen;
    volatile uint32_t remaining;
    uint32_t workerCount;
    uint32_t activeThreads;
    uint32_t doneToken;
    GopCopyJob job;
};

GopCopyPoolState gGopCopyPool = {};

inline uint32_t gopSrgbPixel(uint32_t p, const uint8_t *tbl)
{
    return (p & 0xff000000u) |
           ((uint32_t)tbl[(p >> 16) & 0xffu] << 16) |
           ((uint32_t)tbl[(p >> 8) & 0xffu] << 8) |
           (uint32_t)tbl[p & 0xffu];
}

inline uint32_t gopHalfPixel(const uint16_t *h, const uint8_t *tbl)
{
    return 0xff000000u |
           ((uint32_t)tbl[h[0]] << 16) |
           ((uint32_t)tbl[h[1]] << 8) |
           (uint32_t)tbl[h[2]];
}

void gopRunFlushBand(const GopCopyJob &j, uint32_t tid, uint32_t nThreads)
{
    if (!j.src || !j.flushBytes) {
        return;
    }
    const uintptr_t baseAligned = j.src & ~(uintptr_t)63u;
    const uint64_t lead = (uint64_t)(j.src - baseAligned);
    const uint64_t totalLines = (j.flushBytes + lead + 63ull) >> 6;
    const uint64_t startLine = (totalLines * tid) / nThreads;
    const uint64_t endLine = (totalLines * (tid + 1u)) / nThreads;
    if (endLine <= startLine) {
        return;
    }
    const uintptr_t segStart = baseAligned + (uintptr_t)(startLine << 6);
    const uint64_t segLen = (endLine - startLine) << 6;
    uint64_t pos = 0ull;
    while (pos < segLen) {
        const uint64_t chunk = (segLen - pos > 0x40000000ull) ? 0x40000000ull : (segLen - pos);
        flush_dcache64((addr64_t)(segStart + pos), (unsigned)chunk, 0);
        pos += chunk;
    }
}

void gopRunCopy32Band(const GopCopyJob &j, uint32_t tid, uint32_t nThreads)
{
    const bool wide = !(j.dst & 7u) && !(j.dstStride & 7u);
    const bool useSrgb = (j.useSrgb != 0u) && (j.tbl != nullptr);
    const uint32_t rot = j.rot;

    if (rot == 0u) {
        const uint32_t yStart = (uint32_t)(((uint64_t)j.height * tid) / nThreads);
        const uint32_t yEnd = (uint32_t)(((uint64_t)j.height * (tid + 1u)) / nThreads);
        for (uint32_t row = yStart; row < yEnd; ++row) {
            volatile uint32_t *out = reinterpret_cast<volatile uint32_t *>(j.dst + (uint64_t)row * j.dstStride);
            const unsigned char *in = reinterpret_cast<const unsigned char *>(j.src + (uint64_t)row * j.srcStride);
            if (row + 1u < yEnd) {
                __builtin_prefetch(reinterpret_cast<const void *>(j.src + (uint64_t)(row + 1u) * j.srcStride), 0, 0);
            }
            uint32_t col = 0u;
            if (wide) {
                volatile uint64_t *out64 = reinterpret_cast<volatile uint64_t *>(out);
                if (useSrgb) {
                    for (; col + 2u <= j.width; col += 2u) {
                        uint32_t a, b;
                        __builtin_memcpy(&a, in + (uint64_t)col * 4ull, 4);
                        __builtin_memcpy(&b, in + (uint64_t)col * 4ull + 4ull, 4);
                        out64[col >> 1] = ((uint64_t)gopSrgbPixel(b, j.tbl) << 32) | gopSrgbPixel(a, j.tbl);
                    }
                } else {
                    for (; col + 2u <= j.width; col += 2u) {
                        uint64_t pair;
                        __builtin_memcpy(&pair, in + (uint64_t)col * 4ull, 8);
                        out64[col >> 1] = pair;
                    }
                }
            }
            for (; col < j.width; ++col) {
                uint32_t v;
                __builtin_memcpy(&v, in + (uint64_t)col * 4ull, 4);
                out[col] = useSrgb ? gopSrgbPixel(v, j.tbl) : v;
            }
        }
        return;
    }

    const uint32_t totalTiles = (j.physH + 15u) >> 4;
    const uint32_t pyStart = (uint32_t)((((uint64_t)totalTiles * tid) / nThreads) << 4);
    uint32_t pyEnd = (uint32_t)((((uint64_t)totalTiles * (tid + 1u)) / nThreads) << 4);
    if (pyEnd > j.physH) {
        pyEnd = j.physH;
    }
    if (pyStart >= pyEnd) {
        return;
    }

    uint32_t tile[16][16];
    for (uint32_t py0 = pyStart; py0 < pyEnd; py0 += 16u) {
        const uint32_t th = (pyEnd - py0 < 16u) ? (pyEnd - py0) : 16u;
        for (uint32_t px0 = 0u; px0 < j.physW; px0 += 16u) {
            const uint32_t tw = (j.physW - px0 < 16u) ? (j.physW - px0) : 16u;
            if (rot == 90u) {
                const uint32_t lxBase = (j.width - 1u) - py0;
                if (px0 + 16u < j.physW) {
                    const uint32_t nextRow = px0 + 16u;
                    const uint32_t lxMin = (lxBase >= 15u) ? (lxBase - 15u) : 0u;
                    __builtin_prefetch(reinterpret_cast<const void *>(j.src + (uint64_t)nextRow * j.srcStride + (uint64_t)lxMin * 4ull), 0, 0);
                }
                for (uint32_t dx = 0u; dx < tw; ++dx) {
                    const unsigned char *row = reinterpret_cast<const unsigned char *>(j.src + (uint64_t)(px0 + dx) * j.srcStride);
                    for (uint32_t dy = 0u; dy < th; ++dy) {
                        uint32_t v;
                        __builtin_memcpy(&v, row + (uint64_t)(lxBase - dy) * 4ull, 4);
                        if (useSrgb) {
                            v = gopSrgbPixel(v, j.tbl);
                        }
                        tile[dy][dx] = v;
                    }
                }
            } else if (rot == 270u) {
                const uint32_t lyBase = (j.height - 1u) - px0;
                for (uint32_t dx = 0u; dx < tw; ++dx) {
                    const unsigned char *row = reinterpret_cast<const unsigned char *>(j.src + (uint64_t)(lyBase - dx) * j.srcStride);
                    for (uint32_t dy = 0u; dy < th; ++dy) {
                        uint32_t v;
                        __builtin_memcpy(&v, row + (uint64_t)(py0 + dy) * 4ull, 4);
                        if (useSrgb) {
                            v = gopSrgbPixel(v, j.tbl);
                        }
                        tile[dy][dx] = v;
                    }
                }
            } else {
                const uint32_t lyBase = (j.height - 1u) - py0;
                const uint32_t lxBase = (j.width - 1u) - px0;
                for (uint32_t dy = 0u; dy < th; ++dy) {
                    const unsigned char *row = reinterpret_cast<const unsigned char *>(j.src + (uint64_t)(lyBase - dy) * j.srcStride);
                    for (uint32_t dx = 0u; dx < tw; ++dx) {
                        uint32_t v;
                        __builtin_memcpy(&v, row + (uint64_t)(lxBase - dx) * 4ull, 4);
                        if (useSrgb) {
                            v = gopSrgbPixel(v, j.tbl);
                        }
                        tile[dy][dx] = v;
                    }
                }
            }
            for (uint32_t dy = 0u; dy < th; ++dy) {
                volatile uint32_t *out = reinterpret_cast<volatile uint32_t *>(j.dst + (uint64_t)(py0 + dy) * j.dstStride) + px0;
                if (wide && tw == 16u) {
                    volatile uint64_t *out64 = reinterpret_cast<volatile uint64_t *>(out);
                    for (uint32_t dx = 0u; dx < 16u; dx += 2u) {
                        out64[dx >> 1] = ((uint64_t)tile[dy][dx + 1u] << 32) | tile[dy][dx];
                    }
                } else {
                    for (uint32_t dx = 0u; dx < tw; ++dx) {
                        out[dx] = tile[dy][dx];
                    }
                }
            }
        }
    }
}

void gopRunCopyHalfBand(const GopCopyJob &j, uint32_t tid, uint32_t nThreads)
{
    if (!j.tbl) {
        return;
    }
    const bool wide = !(j.dst & 7u) && !(j.dstStride & 7u);
    const uint32_t rot = j.rot;

    if (rot == 0u) {
        const uint32_t yStart = (uint32_t)(((uint64_t)j.height * tid) / nThreads);
        const uint32_t yEnd = (uint32_t)(((uint64_t)j.height * (tid + 1u)) / nThreads);
        for (uint32_t row = yStart; row < yEnd; ++row) {
            volatile uint32_t *out = reinterpret_cast<volatile uint32_t *>(j.dst + (uint64_t)row * j.dstStride);
            const unsigned char *in = reinterpret_cast<const unsigned char *>(j.src + (uint64_t)row * j.srcStride);
            if (row + 1u < yEnd) {
                __builtin_prefetch(reinterpret_cast<const void *>(j.src + (uint64_t)(row + 1u) * j.srcStride), 0, 0);
            }
            uint32_t col = 0u;
            if (wide) {
                volatile uint64_t *out64 = reinterpret_cast<volatile uint64_t *>(out);
                for (; col + 2u <= j.width; col += 2u) {
                    uint16_t h0[4], h1[4];
                    __builtin_memcpy(h0, in + (uint64_t)col * 8ull, 8);
                    __builtin_memcpy(h1, in + (uint64_t)col * 8ull + 8ull, 8);
                    out64[col >> 1] = ((uint64_t)gopHalfPixel(h1, j.tbl) << 32) | gopHalfPixel(h0, j.tbl);
                }
            }
            for (; col < j.width; ++col) {
                uint16_t h[4];
                __builtin_memcpy(h, in + (uint64_t)col * 8ull, 8);
                out[col] = gopHalfPixel(h, j.tbl);
            }
        }
        return;
    }

    const uint32_t totalTiles = (j.physH + 15u) >> 4;
    const uint32_t pyStart = (uint32_t)((((uint64_t)totalTiles * tid) / nThreads) << 4);
    uint32_t pyEnd = (uint32_t)((((uint64_t)totalTiles * (tid + 1u)) / nThreads) << 4);
    if (pyEnd > j.physH) {
        pyEnd = j.physH;
    }
    if (pyStart >= pyEnd) {
        return;
    }

    uint32_t tile[16][16];
    for (uint32_t py0 = pyStart; py0 < pyEnd; py0 += 16u) {
        const uint32_t th = (pyEnd - py0 < 16u) ? (pyEnd - py0) : 16u;
        for (uint32_t px0 = 0u; px0 < j.physW; px0 += 16u) {
            const uint32_t tw = (j.physW - px0 < 16u) ? (j.physW - px0) : 16u;
            if (rot == 90u) {
                const uint32_t lxBase = (j.width - 1u) - py0;
                if (px0 + 16u < j.physW) {
                    const uint32_t nextRow = px0 + 16u;
                    const uint32_t lxMin = (lxBase >= 15u) ? (lxBase - 15u) : 0u;
                    __builtin_prefetch(reinterpret_cast<const void *>(j.src + (uint64_t)nextRow * j.srcStride + (uint64_t)lxMin * 8ull), 0, 0);
                }
                for (uint32_t dx = 0u; dx < tw; ++dx) {
                    const unsigned char *row = reinterpret_cast<const unsigned char *>(j.src + (uint64_t)(px0 + dx) * j.srcStride);
                    for (uint32_t dy = 0u; dy < th; ++dy) {
                        uint16_t h[4];
                        __builtin_memcpy(h, row + (uint64_t)(lxBase - dy) * 8ull, 8);
                        tile[dy][dx] = gopHalfPixel(h, j.tbl);
                    }
                }
            } else if (rot == 270u) {
                const uint32_t lyBase = (j.height - 1u) - px0;
                for (uint32_t dx = 0u; dx < tw; ++dx) {
                    const unsigned char *row = reinterpret_cast<const unsigned char *>(j.src + (uint64_t)(lyBase - dx) * j.srcStride);
                    for (uint32_t dy = 0u; dy < th; ++dy) {
                        uint16_t h[4];
                        __builtin_memcpy(h, row + (uint64_t)(py0 + dy) * 8ull, 8);
                        tile[dy][dx] = gopHalfPixel(h, j.tbl);
                    }
                }
            } else {
                const uint32_t lyBase = (j.height - 1u) - py0;
                const uint32_t lxBase = (j.width - 1u) - px0;
                for (uint32_t dy = 0u; dy < th; ++dy) {
                    const unsigned char *row = reinterpret_cast<const unsigned char *>(j.src + (uint64_t)(lyBase - dy) * j.srcStride);
                    for (uint32_t dx = 0u; dx < tw; ++dx) {
                        uint16_t h[4];
                        __builtin_memcpy(h, row + (uint64_t)(lxBase - dx) * 8ull, 8);
                        tile[dy][dx] = gopHalfPixel(h, j.tbl);
                    }
                }
            }
            for (uint32_t dy = 0u; dy < th; ++dy) {
                volatile uint32_t *out = reinterpret_cast<volatile uint32_t *>(j.dst + (uint64_t)(py0 + dy) * j.dstStride) + px0;
                if (wide && tw == 16u) {
                    volatile uint64_t *out64 = reinterpret_cast<volatile uint64_t *>(out);
                    for (uint32_t dx = 0u; dx < 16u; dx += 2u) {
                        out64[dx >> 1] = ((uint64_t)tile[dy][dx + 1u] << 32) | tile[dy][dx];
                    }
                } else {
                    for (uint32_t dx = 0u; dx < tw; ++dx) {
                        out[dx] = tile[dy][dx];
                    }
                }
            }
        }
    }
}

void gopRunBand(const GopCopyJob &j, uint32_t tid, uint32_t nThreads)
{
    if (j.kind == kGopJobFlush) {
        gopRunFlushBand(j, tid, nThreads);
    } else if (j.kind == kGopJobCopy32) {
        gopRunCopy32Band(j, tid, nThreads);
    } else if (j.kind == kGopJobCopyHalf) {
        gopRunCopyHalfBand(j, tid, nThreads);
    }
}

void gopCopyWorker(void *arg, wait_result_t)
{
    const uint32_t workerId = (uint32_t)(uintptr_t)arg;
    char tname[24];
    snprintf(tname, sizeof(tname), "baldur-gop-copy-%u", workerId);
    thread_set_thread_name(current_thread(), tname);
    uint32_t myGen = 0u;
    for (;;) {
        uint32_t curGen = __atomic_load_n(&gGopCopyPool.gen, __ATOMIC_ACQUIRE);
        if (curGen == myGen) {
            assert_wait_timeout((event_t)&gGopCopyPool.gen, THREAD_UNINT, 1000u, NSEC_PER_MSEC);
            curGen = __atomic_load_n(&gGopCopyPool.gen, __ATOMIC_ACQUIRE);
            if (curGen != myGen) {
                (void)clear_wait(current_thread(), THREAD_AWAKENED);
            } else {
                thread_block(THREAD_CONTINUE_NULL);
                continue;
            }
        }
        myGen = curGen;
        const uint32_t nThreads = gGopCopyPool.activeThreads;
        if (workerId < nThreads) {
            gopRunBand(gGopCopyPool.job, workerId, nThreads);
            if (__atomic_sub_fetch(&gGopCopyPool.remaining, 1u, __ATOMIC_RELEASE) == 0u) {
                thread_wakeup((event_t)&gGopCopyPool.doneToken);
            }
        }
    }
}

uint32_t gopEnsureCopyPool(void)
{
    uint32_t st = __atomic_load_n(&gGopCopyPool.initState, __ATOMIC_ACQUIRE);
    if (st == 2u) {
        return gGopCopyPool.workerCount + 1u;
    }
    if (st == 1u) {
        return 1u; /* initializing on another core; fall back inline */
    }
    uint32_t expected = 0u;
    if (!__atomic_compare_exchange_n(&gGopCopyPool.initState, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return 1u;
    }
    uint32_t wantThreads = 6u;
    (void)PE_parse_boot_argn("baldur-gop-threads", &wantThreads, sizeof(wantThreads));
    if (wantThreads < 1u) {
        wantThreads = 1u;
    } else if (wantThreads > kGopMaxWorkers + 1u) {
        wantThreads = kGopMaxWorkers + 1u;
    }
    uint32_t spawned = 0u;
    for (uint32_t w = 1u; w < wantThreads; ++w) {
        thread_t t = nullptr;
        if (kernel_thread_start(gopCopyWorker, (void *)(uintptr_t)w, &t) == KERN_SUCCESS) {
            thread_deallocate(t);
            ++spawned;
        } else {
            break;
        }
    }
    gGopCopyPool.workerCount = spawned;
    __atomic_store_n(&gGopCopyPool.initState, 2u, __ATOMIC_RELEASE);
    printf("BALDUR GopDisplay: multi-threaded scanout pool ready (threads=%u, req=%u)\n",
           spawned + 1u, wantThreads);
    return spawned + 1u;
}

void gopExecuteParallel(const GopCopyJob &job)
{
    const uint32_t totalThreads = gopEnsureCopyPool();
    if (totalThreads <= 1u || __atomic_exchange_n(&gGopCopyPool.busy, 1u, __ATOMIC_ACQ_REL) != 0u) {
        gopRunBand(job, 0u, 1u);
        return;
    }
    gGopCopyPool.job = job;
    gGopCopyPool.activeThreads = totalThreads;
    __atomic_store_n(&gGopCopyPool.remaining, totalThreads - 1u, __ATOMIC_RELAXED);
    __atomic_fetch_add(&gGopCopyPool.gen, 1u, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gGopCopyPool.gen);

    gopRunBand(job, 0u, totalThreads);

    while (__atomic_load_n(&gGopCopyPool.remaining, __ATOMIC_ACQUIRE) != 0u) {
        for (unsigned spin = 0u; spin < 4000u; ++spin) {
            if (__atomic_load_n(&gGopCopyPool.remaining, __ATOMIC_ACQUIRE) == 0u) {
                break;
            }
            __asm__ volatile("yield");
        }
        if (__atomic_load_n(&gGopCopyPool.remaining, __ATOMIC_ACQUIRE) == 0u) {
            break;
        }
        assert_wait_timeout((event_t)&gGopCopyPool.doneToken, THREAD_UNINT, 2u, NSEC_PER_MSEC);
        if (__atomic_load_n(&gGopCopyPool.remaining, __ATOMIC_ACQUIRE) == 0u) {
            (void)clear_wait(current_thread(), THREAD_AWAKENED);
            break;
        }
        thread_block(THREAD_CONTINUE_NULL);
    }
    __atomic_store_n(&gGopCopyPool.busy, 0u, __ATOMIC_RELEASE);
}

bool gopFlushEnabled(void)
{
    static int cached = -1;
    if (cached < 0) {
        uint32_t v = 1u;
        (void)PE_parse_boot_argn("baldur-gop-flush", &v, sizeof(v));
        cached = (v != 0u) ? 1 : 0;
    }
    return cached != 0;
}

}  // namespace

extern "C" void baldur_gop_flush_dcache_mt(const void *addr, uint64_t bytes)
{
    if (!addr || !bytes || !gopFlushEnabled()) {
        return;
    }
    GopCopyJob job = {};
    job.kind = kGopJobFlush;
    job.src = reinterpret_cast<uintptr_t>(addr);
    job.flushBytes = bytes;
    if (bytes < 262144ull) {
        gopRunFlushBand(job, 0u, 1u);
        return;
    }
    gopExecuteParallel(job);
}

extern "C" int baldur_gop_copy_scanout_mt(volatile void *destination, uint64_t destinationBytes,
                                          uint64_t destinationStride, const void *source,
                                          uint64_t sourceBytes, uint64_t sourceStride,
                                          uint32_t width, uint32_t height, uint32_t rot,
                                          uint32_t useSrgb, const uint8_t *srgbTbl)
{
    if (!destination || !source || !width || !height || width > 16384u || height > 16384u) {
        return 0;
    }
    const uint32_t r = (rot == 90u || rot == 180u || rot == 270u) ? rot : 0u;
    const uint32_t physW = (r == 90u || r == 270u) ? height : width;
    const uint32_t physH = (r == 90u || r == 270u) ? width : height;
    const uint64_t dstRow = (uint64_t)physW * 4ull;
    const uint64_t srcRow = (uint64_t)width * 4ull;
    const uintptr_t dstAddr = reinterpret_cast<uintptr_t>(destination);
    const uintptr_t srcAddr = reinterpret_cast<uintptr_t>(source);
    if ((dstAddr & 3u) != 0u || (destinationStride & 3u) != 0u) {
        return 0;
    }
    if (destinationStride < dstRow || destinationStride > UINT64_MAX / physH ||
        destinationBytes < (uint64_t)physH * destinationStride ||
        (uint64_t)physH * destinationStride > UINTPTR_MAX - dstAddr) {
        return 0;
    }
    if (sourceStride < srcRow || sourceStride > UINT64_MAX / height ||
        sourceBytes < (uint64_t)height * sourceStride ||
        (uint64_t)height * sourceStride > UINTPTR_MAX - srcAddr) {
        return 0;
    }
    GopCopyJob job = {};
    job.kind = kGopJobCopy32;
    job.width = width;
    job.height = height;
    job.physW = physW;
    job.physH = physH;
    job.rot = r;
    job.useSrgb = (useSrgb != 0u && srgbTbl != nullptr) ? 1u : 0u;
    job.dst = reinterpret_cast<uintptr_t>(destination);
    job.src = reinterpret_cast<uintptr_t>(source);
    job.dstStride = destinationStride;
    job.srcStride = sourceStride;
    job.tbl = srgbTbl;
    gopExecuteParallel(job);
    return 1;
}

extern "C" int baldur_gop_convert_half_scanout_mt(volatile void *destination, uint64_t destinationBytes,
                                                  uint64_t destinationStride, const void *source,
                                                  uint64_t sourceBytes, uint64_t sourceStride,
                                                  uint32_t width, uint32_t height, uint32_t rot,
                                                  const uint8_t *halfTbl)
{
    if (!destination || !source || !halfTbl || !width || !height || width > 16384u || height > 16384u) {
        return 0;
    }
    const uint32_t r = (rot == 90u || rot == 180u || rot == 270u) ? rot : 0u;
    const uint32_t physW = (r == 90u || r == 270u) ? height : width;
    const uint32_t physH = (r == 90u || r == 270u) ? width : height;
    const uint64_t dstRow = (uint64_t)physW * 4ull;
    const uint64_t srcRow = (uint64_t)width * 8ull;
    const uintptr_t dstAddr = reinterpret_cast<uintptr_t>(destination);
    const uintptr_t srcAddr = reinterpret_cast<uintptr_t>(source);
    if ((dstAddr & 3u) != 0u || (destinationStride & 3u) != 0u) {
        return 0;
    }
    if (destinationStride < dstRow || destinationStride > UINT64_MAX / physH ||
        destinationBytes < (uint64_t)physH * destinationStride ||
        (uint64_t)physH * destinationStride > UINTPTR_MAX - dstAddr) {
        return 0;
    }
    if (sourceStride < srcRow || sourceStride > UINT64_MAX / height ||
        sourceBytes < (uint64_t)height * sourceStride ||
        (uint64_t)height * sourceStride > UINTPTR_MAX - srcAddr) {
        return 0;
    }
    GopCopyJob job = {};
    job.kind = kGopJobCopyHalf;
    job.width = width;
    job.height = height;
    job.physW = physW;
    job.physH = physH;
    job.rot = r;
    job.dst = reinterpret_cast<uintptr_t>(destination);
    job.src = reinterpret_cast<uintptr_t>(source);
    job.dstStride = destinationStride;
    job.srcStride = sourceStride;
    job.tbl = halfTbl;
    gopExecuteParallel(job);
    return 1;
}
