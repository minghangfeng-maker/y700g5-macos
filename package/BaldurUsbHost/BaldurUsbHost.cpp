// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR (TB323FU / SM8850P) DWC3 xHCI USB Host driver:
//  - Registers the 3 macOS 27.3 USB HID IOCatalogue personalities
//    (IOUSBHostHIDDevice class 3 subclass 0/1 + IOHIDEventDriver Transport=USB).
//  - Quiesces BaldurUsbCdc and switches APPS SMMU SID 0x40 to Stage-1 bypass
//    (CBA2R=1, CBAR=0x1f300, SCTLR=0) for full 1:1 physical DMA pass-through.
//  - Switches DWC3 (0x0a600000) + QSCRATCH (0x0a6f8800) cleanly to Host mode,
//    halts and HCRST-resets xHCI, and attaches runtime-adopted BaldurXhciHost
//    onto deferred BaldurUsbHostNub ("usb-host0").
//  - Controls TB323FU dual USB-C HS port mux on TLMM GPIO 30 (0x0f100000 + 30*0x1000):
//      0 = long-edge bottom (USB 3.2 + DP + HS, full-featured, ucsi port0)
//      1 = short-edge side (USB 2.0 only, ucsi port1)
//      2 = auto-scan (default: start at 0, toggle every 4s when all ports CCS==0,
//          latch onto connected port and only resume toggling if disconnected > 20s).
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOCatalogue.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/libkern.h>
#include <machine/machine_routines.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

#include "BaldurUsbMfindex.h"

extern kmod_info_t g_kernel_kmod_info;
extern "C" void baldur_usbhost_meta_init(void) __asm__("__GLOBAL__sub_I_BaldurUsbHost.cpp");
extern "C" bool baldur_xhcihost_register(void);
extern "C" void baldur_xhcihost_set_trace(bool enable);
extern "C" void baldur_xhcihost_mmio64_stats(uint64_t *outReads, uint64_t *outWrites, uint64_t *outErdpSup);
extern "C" uint32_t baldur_xhcihost_dump_mmio64(const char *tag, uint32_t maxWrites, uint32_t maxReads);
extern "C" void baldur_usb_cdc_quiesce(void) __attribute__((weak_import));
extern "C" int baldur_usb_cdc_smmu_bypass(void) __attribute__((weak_import));
extern "C" int baldur_usb_cdc_ready(void) __attribute__((weak_import));
extern "C" int baldur_usb_cdc_pc_connected(void) __attribute__((weak_import));
extern "C" int baldur_usb_cdc_host_requested(void) __attribute__((weak_import));
extern "C" IOReturn armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context,
                                      uint32_t *readback, uint64_t *router) __attribute__((weak_import));
extern "C" IOReturn armcpu_spi_mask(uint32_t intid, bool masked) __attribute__((weak_import));
extern "C" volatile uint32_t wuji_sleep_hold __attribute__((weak_import));

namespace {

constexpr uint64_t kDwc3Phys = 0x0a600000ull;
constexpr uint32_t kDwc3MapBytes = 0x10000u;
constexpr uint32_t kXhciWindowBytes = 0x8000u;
constexpr uint32_t kDwc3GicIntid = 165u; /* SM8850P usb_dwc3: GIC_SPI 133 (32 + 133), level-high */

constexpr uint64_t kQscratchPhys = 0x0a6f8800ull;
constexpr uint64_t kUsbGccPhys = 0x00139000ull;
constexpr uint64_t kUsbPhyBcrPhys = 0x00112000ull;
constexpr uint64_t kUsbTcsrPagePhys = 0x01fd5000ull;
constexpr uint32_t kUsbTcsrUsb2Off = 0x5cu;
constexpr uint64_t kM31PhyPhys = 0x088e3000ull;
constexpr uint32_t kM31PhyBytes = 0x1000u;
constexpr uint64_t kTlmmBasePhys = 0x0f100000ull;
constexpr uint32_t kUsbMuxGpio = 30u;

/* SM8850P (kaanapali) SPMI PMIC Arbiter v8 & pmih0108 eUSB2 repeater (bus 1, SID 7, 0xfd00) */
constexpr uint64_t kSpmiCorePhys = 0x0c400000ull;
constexpr uint32_t kSpmiCoreBytes = 0x3000u;
constexpr uint64_t kSpmiMapPhys = 0x0c403000ull;
constexpr uint32_t kSpmiMapBytes = 0x8000u;
constexpr uint64_t kSpmiBus1OwnPhys = 0x0c43b000ull;
constexpr uint32_t kSpmiBus1OwnBytes = 0x4000u;
constexpr uint64_t kSpmiObsPhys = 0x0c4c0000ull;
constexpr uint32_t kSpmiObsBytes = 0x400000u;
constexpr uint64_t kSpmiRwPhys = 0x0c900000ull;
constexpr uint32_t kSpmiRwBytes = 0x400000u;
constexpr uint16_t kRepeaterPpid = 0x07fdu;
constexpr uint8_t kRepStatus = 0x08u;
constexpr uint8_t kRepEnable = 0x46u;
constexpr uint8_t kRepForceEn5 = 0xe8u;
constexpr uint8_t kRepForceVal5 = 0xedu;
constexpr uint8_t kRepEnableBit = 0x80u;
constexpr uint8_t kRepForce19p2 = 0x40u;

constexpr uint64_t kAppsSmmuPhys = 0x15000000ull;
constexpr uint32_t kAppsSmmuBytes = 0x200000u;
constexpr uint32_t kUsbSmmuSid = 0x40u;
/* TB323FU RAM windows mapped 1:1 in APPS SMMU Stage-1 WB-IS (36-bit IA, 4 KiB granule):
 *  - Low DDR <4 GiB:
 *      [0x80000000,  0xc2000000) : L1[2] (1 GiB) + L1[3]->L2[0..15] (2 MiB)
 *      [0xc20c0000,  0xfc800000) : L1[3]->L2[16]->L3[192..511] + L2[17..483] (leaves Ramoops_Reserved 0xc2000000..0xc20c0000 unmapped; covers Low_RAM_DF through 0xfc800000)
 *      [0xff300000,  0xff800000) : L1[3]->L2[505]->L3[256..511] + L2[506..507] (Low_RAM_FF; leaves Display_Reserved 0xfc800000..0xff300000 and llcc_lpi 0xff800000..0x100000000 unmapped)
 *  - High DDR:
 *      [0x886000000, 0x8af6fd000): L1[34]->L2[48..378] + L2[379]->L3[0..252] (High_RAM_Low1; leaves lcp_dare 0x880000000..0x886000000 and gap 1 0x8af6fd000..0x8b0000000 unmapped)
 *      [0x8b0000000, 0x8b8500000): L1[34]->L2[384..449] + L2[450]->L3[0..255] (High_RAM_Low2; leaves gap 2 0x8b8500000..0x8c0000000 unmapped)
 *      [0x8c0000000, 0xc00000000): L1[35..47] (13 GiB, 1 GiB blocks; High_RAM) */
struct UsbSmmuRamRange {
    uint64_t start;
    uint64_t end;
};

constexpr UsbSmmuRamRange kUsbSmmuRamRanges[] = {
    {0x0080000000ull, 0x00c2000000ull}, /* Low DDR below Ramoops_Reserved (incl. DXE_Heap) */
    {0x00c20c0000ull, 0x00fc800000ull}, /* Low DDR above Ramoops_Reserved to Display_Reserved (incl. [0xfc000000, 0xfc800000)) */
    {0x00ff300000ull, 0x00ff800000ull}, /* Low_RAM_FF above Display_Reserved, below llcc_lpi */
    {0x0886000000ull, 0x08af6fd000ull}, /* High_RAM_Low1 above lcp_dare_region, below gap 1 */
    {0x08b0000000ull, 0x08b8500000ull}, /* High_RAM_Low2 between gap 1 and gap 2 */
    {0x08c0000000ull, 0x0c00000000ull}, /* High_RAM (13 GiB) */
};
constexpr uint32_t kSmmuPtPages = 7u; /* L1 + L2(L1[3]) + L3(ramoops) + L3(low_ff) + L2(L1[34]) + L3(low1) + L3(low2) */
constexpr uint32_t kSmmuPtBytes = kSmmuPtPages * 4096u;
constexpr uint64_t kSmmuL1BlockWbIs = 0x0060000000000741ull; /* UXN|PXN|AF|SH_INNER|AP_RW|Attr0|Block */
constexpr uint64_t kSmmuL3PageWbIs  = 0x0060000000000743ull; /* UXN|PXN|AF|SH_INNER|AP_RW|Attr0|Page  */
constexpr uint64_t kSmmuL1TableDesc = 0x3ull;
constexpr uint32_t kSmmuQcomDummyVal = 0xffffffffu;

/* DWC3 global & device register offsets */
constexpr uint32_t kDwcGsbusCfg0 = 0xc100u;
constexpr uint32_t kDwcGsbusCfg1 = 0xc104u;
constexpr uint32_t kDwcGctl = 0xc110u;
constexpr uint32_t kDwcGsts = 0xc118u;
constexpr uint32_t kDwcGuctl1 = 0xc11cu;
constexpr uint32_t kDwcGsnpsid = 0xc120u;
constexpr uint32_t kDwcGuctl = 0xc12cu;
constexpr uint32_t kDwcGusb2PhyCfg = 0xc200u;
constexpr uint32_t kDwcGusb3PipeCtl = 0xc2c0u;
constexpr uint32_t kDwcGevntSiz0 = 0xc408u;
constexpr uint32_t kDwcDctl = 0xc704u;
constexpr uint32_t kDwcDsts = 0xc70cu;

/* xHCI operational registers (from CAPLENGTH) */
constexpr uint32_t kXhciOpUsbCmd = 0x00u;
constexpr uint32_t kXhciOpUsbSts = 0x04u;
constexpr uint32_t kXhciOpPageSize = 0x08u;
constexpr uint32_t kXhciOpCrcr = 0x18u;
constexpr uint32_t kXhciOpDcbaap = 0x30u;
constexpr uint32_t kXhciOpConfig = 0x38u;
constexpr uint32_t kXhciOpPortBase = 0x400u;
constexpr uint32_t kXhciOpPortPmsc = 0x404u;
constexpr uint32_t kXhciOpPortHlpmc = 0x40cu;
constexpr uint32_t kXhciOpPortStride = 0x10u;

/* xHCI runtime interrupter 0 registers (from RTSOFF) */
constexpr uint32_t kXhciRtIman0 = 0x20u;
constexpr uint32_t kXhciRtImod0 = 0x24u;
constexpr uint32_t kXhciRtErstsz0 = 0x28u;
constexpr uint32_t kXhciRtErstba0 = 0x30u;
constexpr uint32_t kXhciRtErdp0 = 0x38u;

/* APPS SMMU (qsmmu-v500) registers */
constexpr uint32_t kSmmuSmrBase = 0x800u;
constexpr uint32_t kSmmuS2crBase = 0xc00u;
constexpr uint32_t kSmmuCbarBypass = 0x1f300u;
constexpr uint32_t kSmmuFsrFaultMask = 0xc00001feu;

uint32_t gUsbHostStarted = 0;
uint32_t gUsbHostMode = 1u;
bool gHidPersonalitiesAdded = false;
baldur_usb::MfindexTimeoutState gMfindexTimeout = {};
baldur_usb::MonitorStopState gPortWatchStop = {};

IOMemoryMap *gDwcMap = nullptr;
IOMemoryMap *gQsMap = nullptr;
IOMemoryMap *gM31Map = nullptr;
IOMemoryMap *gUsbGccMap = nullptr;
IOMemoryMap *gUsbPhyBcrMap = nullptr;
IOMemoryMap *gUsbTcsrMap = nullptr;
IOMemoryMap *gTlmmMap = nullptr;
IOMemoryMap *gSmmuCbMap = nullptr;
IOMemoryMap *gRepObsMap = nullptr;
IOMemoryDescriptor *gEvRingMd = nullptr;
IOMemoryMap *gEvRingMap = nullptr;
uint64_t gEvRingPagePa = 0ull;
uintptr_t gEvRingVa = 0;
uint64_t gLastDumpedErdp = 0ull;
IOMemoryDescriptor *gTrbPeekMd = nullptr;
IOMemoryMap *gTrbPeekMap = nullptr;
uint64_t gTrbPeekPagePa = 0ull;
uintptr_t gTrbPeekVa = 0;
uint64_t gLastEp0RingPa = 0ull;
IOService *gXhciSvc = nullptr;
uint32_t gAutoRetry = 0u;
IOBufferMemoryDescriptor *gSmmuL1Desc = nullptr;
uintptr_t gDwcVa = 0;
uintptr_t gQsVa = 0;
uintptr_t gM31Va = 0;
uintptr_t gUsbGccVa = 0;
uintptr_t gUsbPhyBcrVa = 0;
uintptr_t gUsbTcsrVa = 0;
uintptr_t gTlmmVa = 0;
uintptr_t gSmmuCbVa = 0;
uintptr_t gRepObsVa = 0;

uint32_t gPortMode = 2u;   /* 0 = long-edge (full-featured), 1 = short-edge (USB 2.0), 2 = auto */
uint32_t gActivePort = 0u;
volatile uint64_t gAutoMuxSilentSwitches = 0ull;
const char *volatile gUsbHostStep = "uninit";
volatile uint32_t gUsbHostErr = 0u;
volatile uint32_t gUsbHostPorts = 0u;
volatile uint32_t gUsbHostPortsc0 = 0u;

struct RepeaterDiagState {
    bool found;
    uint16_t apid;
    uint32_t owner;
    uint32_t r0Mask;
    uint32_t wTryMask;
    uint32_t wOkMask;
    uint32_t r1Mask;
    bool ready;
    uint8_t st;
    uint8_t en;
    uint8_t fe5;
    uint8_t fv5;
};
RepeaterDiagState gRepDiag = {false, 0xffffu, 7u, 0u, 0u, 0u, 0u, false, 0u, 0u, 0u, 0u};

struct SmmuDiagState {
    const char *mode;
    uint32_t slot;
    uint32_t bank;
    uint32_t asid;
    uint32_t sctlr;
    int32_t cdcBypassRc;
    uint32_t s1Tried;
    uint32_t s1Ok;
    uint32_t faultCount;
    uint32_t firstFsr;
    uint64_t firstFar;
    uint32_t firstFsynr0;
};
SmmuDiagState gSmmuDiag = {"uninit", 0xffffffffu, 0xffffffffu, 0u, 0u, -1, 0u, 0u, 0u, 0u, 0ull, 0u};

struct XhciCapDiag {
    uint32_t cap0;
    uint32_t capLen;
    uint32_t hcs1;
    uint32_t hcs2;
    uint32_t hcc1;
    uint32_t dboff;
    uint32_t rtsoff;
    uint32_t maxPorts;
    uint32_t nubWinOk;
    uint8_t portProto[16];
};
XhciCapDiag gXhciCap = {0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u, {0}};

OSReturn gUsbFamilyRc = 0;
char gUsbResourcesName[48] = "none";

constexpr uint32_t kNumIrqSources = 3u; /* 0=primary (IR0), 1=io (IR1), 2=isochronous (IR2) */

struct IrqSlot {
    IOInterruptAction action;
    OSObject *target;
    void *refCon;
    IOService *nub;
    uint32_t registered;
    uint32_t enabled;
    uint32_t closing;
    uint32_t dispatching;
    uint32_t workloopPending;
    uint32_t inFlight;
    uint32_t generation;
    uint32_t regCalls;
    uint32_t enCalls;
    uint32_t disCalls;
    uint64_t deliveredHw;
    uint64_t deliveredPoll;
    uint64_t ieZeroPending;
};

struct IrqHubState {
    IOSimpleLock *lock;
    IrqSlot slots[kNumIrqSources];
    volatile uint32_t closed;
    volatile uint32_t pollThreadStarted;
    volatile uint32_t pollThreadFailed;
    volatile uint32_t hwAttached;
    volatile uint32_t hwTried;
    volatile uint32_t hwMasked;
    volatile uint32_t polled;
    uint32_t anyDispatching;
    uint32_t wakeSeq;
    uint32_t stormCount;
    uint32_t consecNoWork;
    uint64_t stormWindowStart;
    uint64_t stormWindowTicks;
    volatile uint64_t hwEntries;
    uint64_t strays;
    volatile int32_t lastRegRc;
    volatile int32_t lastEnRc;
};
IrqHubState gIrq = {};
uint32_t gIrqWaitToken = 0;

uint64_t irqTotalDelivered(void)
{
    uint64_t total = 0ull;
    for (uint32_t s = 0u; s < kNumIrqSources; ++s) {
        total += __atomic_load_n(&gIrq.slots[s].deliveredHw, __ATOMIC_RELAXED);
        total += __atomic_load_n(&gIrq.slots[s].deliveredPoll, __ATOMIC_RELAXED);
    }
    return total;
}

inline uint32_t rd32(uintptr_t addr)
{
    uint32_t val = 0;
    __asm__ volatile("ldr %w0, [%1]" : "=r"(val) : "r"(addr) : "memory");
    return val;
}

inline uint64_t rd64LoHi(uintptr_t addr)
{
    const uint32_t lo = rd32(addr);
    const uint32_t hi = rd32(addr + 4u);
    return (uint64_t)lo | ((uint64_t)hi << 32);
}

inline void wr32(uintptr_t addr, uint32_t val)
{
    __asm__ volatile("str %w0, [%1]" : : "r"(val), "r"(addr) : "memory");
}

inline void dsbSy(void)
{
    __asm__ volatile("dsb sy" ::: "memory");
}

uint64_t nowMs(void)
{
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ull;
}

bool mapMmioRange(uint64_t physAddr, uint32_t bytes, IOMemoryMap **outMap, uintptr_t *outVa)
{
    const uint64_t pageBase = physAddr & ~0xfffull;
    const uint32_t offset = (uint32_t)(physAddr - pageBase);
    const uint32_t mapLen = (offset + bytes + 0xfffu) & ~0xfffu;
    IODeviceMemory *mem = IODeviceMemory::withRange(pageBase, mapLen);
    IOMemoryMap *map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    OSSafeReleaseNULL(mem);
    if (!map) {
        return false;
    }
    *outMap = map;
    *outVa = (uintptr_t)map->getVirtualAddress() + offset;
    return true;
}

bool interrupterPending(uint32_t s, bool *outIeZero)
{
    if (outIeZero) {
        *outIeZero = false;
    }
    if (s >= kNumIrqSources || !gDwcVa ||
        !baldur_usb::rtsoffInWindow(gXhciCap.rtsoff, kDwc3MapBytes)) {
        return false;
    }
    const uint32_t relOff = 0x20u + 0x20u * s;
    if (!baldur_usb::mmioSubrangeInWindow(gXhciCap.rtsoff, relOff, 0x20u, kDwc3MapBytes)) {
        return false;
    }
    const uint32_t off = gXhciCap.rtsoff + relOff;
    const uintptr_t ir = gDwcVa + off;
    if (rd32(ir + 0x08u) == 0u) { /* ERSTSZ == 0: ring not initialized yet */
        return false;
    }
    const uint32_t iman = rd32(ir + 0x00u);
    const uint32_t erdpLo = rd32(ir + 0x18u);
    const bool pend = ((iman & 1u) != 0u) || ((erdpLo & 8u) != 0u);
    if (!pend) {
        return false;
    }
    if ((iman & 2u) == 0u) { /* IE == 0 */
        if (outIeZero) {
            *outIeZero = true;
        }
        return false;
    }
    return true;
}

void recomputeGicMaskLocked(void)
{
    if (!gIrq.hwAttached || !armcpu_spi_mask) {
        return;
    }
    bool anyEnabled = false;
    bool anyWorkloopPending = false;
    bool anyDispatching = false;
    for (uint32_t s = 0u; s < kNumIrqSources; ++s) {
        const IrqSlot &sl = gIrq.slots[s];
        if (sl.registered && sl.enabled && !sl.closing) {
            anyEnabled = true;
        }
        if (sl.workloopPending) {
            anyWorkloopPending = true;
        }
        if (sl.dispatching) {
            anyDispatching = true;
        }
    }
    const bool wantMasked = (gIrq.closed != 0u) || (gIrq.polled != 0u) ||
                            !anyEnabled || anyWorkloopPending || anyDispatching;
    if (wantMasked != (gIrq.hwMasked != 0u)) {
        (void)armcpu_spi_mask(kDwc3GicIntid, wantMasked);
        gIrq.hwMasked = wantMasked ? 1u : 0u;
    }
}

bool dispatchOneSlot(uint32_t s, bool fromHwIrq, bool requirePending,
                     bool *outBusy = nullptr, bool *outWorkloopArmed = nullptr)
{
    if (outBusy) {
        *outBusy = false;
    }
    if (outWorkloopArmed) {
        *outWorkloopArmed = false;
    }
    if (s >= kNumIrqSources || !gIrq.lock) {
        return false;
    }
    const IOInterruptState irqState = IOSimpleLockLockDisableInterrupt(gIrq.lock);
    IrqSlot &sl = gIrq.slots[s];
    if (gIrq.closed || !sl.registered || !sl.enabled || sl.closing || !sl.action) {
        IOSimpleLockUnlockEnableInterrupt(gIrq.lock, irqState);
        return false;
    }
    if (gIrq.anyDispatching != 0u || sl.dispatching != 0u) {
        if (outBusy) {
            *outBusy = true;
        }
        IOSimpleLockUnlockEnableInterrupt(gIrq.lock, irqState);
        return false;
    }
    if (requirePending) {
        bool ieZero = false;
        if (!interrupterPending(s, &ieZero)) {
            if (ieZero) {
                ++sl.ieZeroPending;
            }
            IOSimpleLockUnlockEnableInterrupt(gIrq.lock, irqState);
            return false;
        }
    }
    gIrq.anyDispatching = 1u;
    sl.dispatching = 1u;
    ++sl.inFlight;
    const IOInterruptAction act = sl.action;
    OSObject *const tgt = sl.target;
    void *const rc = sl.refCon;
    IOService *const n = sl.nub;
    recomputeGicMaskLocked();
    /* Release spinlock while keeping local IRQs disabled: Apple's level filter
     * synchronously calls disableInterrupt(s) when returning true. */
    IOSimpleLockUnlock(gIrq.lock);

    act(tgt, rc, n, (int)s);

    IOSimpleLockLock(gIrq.lock);
    const bool armed = (sl.workloopPending != 0u);
    sl.dispatching = 0u;
    gIrq.anyDispatching = 0u;
    if (sl.inFlight > 0u) {
        --sl.inFlight;
    }
    if (fromHwIrq) {
        ++sl.deliveredHw;
    } else {
        ++sl.deliveredPoll;
    }
    recomputeGicMaskLocked();
    IOSimpleLockUnlockEnableInterrupt(gIrq.lock, irqState);
    if (outWorkloopArmed) {
        *outWorkloopArmed = armed;
    }
    return true;
}

void xhciPrimaryIrq(void *)
{
    __atomic_add_fetch(&gIrq.hwEntries, 1u, __ATOMIC_RELAXED);
    if (!gIrq.lock) {
        if (armcpu_spi_mask) {
            (void)armcpu_spi_mask(kDwc3GicIntid, true);
        }
        return;
    }

    bool wakePoll = false;
    bool abortNow = false;
    const IOInterruptState irqState = IOSimpleLockLockDisableInterrupt(gIrq.lock);
    const uint64_t now = mach_absolute_time();
    if (gIrq.stormWindowTicks != 0ull) {
        if (now - gIrq.stormWindowStart > gIrq.stormWindowTicks) {
            gIrq.stormWindowStart = now;
            gIrq.stormCount = 1u;
        } else if (++gIrq.stormCount >= 2000u) {
            if (!gIrq.polled) {
                gIrq.polled = 1u;
                ++gIrq.wakeSeq;
                wakePoll = true;
            }
            recomputeGicMaskLocked();
            abortNow = true;
        }
    }
    if (!abortNow && (gIrq.closed || gIrq.polled)) {
        recomputeGicMaskLocked();
        abortNow = true;
    }
    IOSimpleLockUnlockEnableInterrupt(gIrq.lock, irqState);
    if (wakePoll) {
        thread_wakeup((event_t)&gIrqWaitToken);
    }
    if (abortNow) {
        return;
    }

    bool anyArmed = false;
    bool anyBusy = false;
    for (uint32_t s = 0u; s < kNumIrqSources; ++s) {
        bool busy = false;
        bool armed = false;
        (void)dispatchOneSlot(s, true, true, &busy, &armed);
        if (busy) {
            anyBusy = true;
        }
        if (armed) {
            anyArmed = true;
        }
    }

    if (anyArmed) {
        const IOInterruptState st2 = IOSimpleLockLockDisableInterrupt(gIrq.lock);
        gIrq.consecNoWork = 0u;
        recomputeGicMaskLocked();
        IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st2);
        return;
    }
    if (anyBusy) {
        return;
    }

    /* No interrupter accepted work (line stayed asserted without workloop arm):
     * trip quickly to polled mode so ArmCpu::interrupt() never livelocks CPU0. */
    bool tripNoProgress = false;
    {
        const IOInterruptState st2 = IOSimpleLockLockDisableInterrupt(gIrq.lock);
        ++gIrq.strays;
        if (++gIrq.consecNoWork >= 16u) {
            if (!gIrq.polled) {
                gIrq.polled = 1u;
                ++gIrq.wakeSeq;
                tripNoProgress = true;
            }
            recomputeGicMaskLocked();
        }
        IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st2);
    }
    if (tripNoProgress) {
        thread_wakeup((event_t)&gIrqWaitToken);
        return;
    }
    (void)dispatchOneSlot(0u, true, false);
}

void pollIrqWorker(void *, wait_result_t)
{
    thread_set_thread_name(current_thread(), "baldur-usbhost-irq");
    for (;;) {
        bool needRun = false;
        uint32_t seenSeq = 0u;
        if (gIrq.lock) {
            const IOInterruptState st = IOSimpleLockLockDisableInterrupt(gIrq.lock);
            seenSeq = gIrq.wakeSeq;
            if (!gIrq.closed && gIrq.polled != 0u) {
                for (uint32_t s = 0u; s < kNumIrqSources; ++s) {
                    if (gIrq.slots[s].registered && gIrq.slots[s].enabled && !gIrq.slots[s].closing) {
                        needRun = true;
                        break;
                    }
                }
            }
            IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st);
        }
        if (!needRun) {
            assert_wait_timeout((event_t)&gIrqWaitToken, THREAD_UNINT, 20u, NSEC_PER_MSEC);
            bool skipBlock = false;
            if (gIrq.lock) {
                const IOInterruptState st = IOSimpleLockLockDisableInterrupt(gIrq.lock);
                skipBlock = (gIrq.wakeSeq != seenSeq);
                IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st);
            }
            if (skipBlock) {
                (void)clear_wait(current_thread(), THREAD_AWAKENED);
            } else {
                thread_block(THREAD_CONTINUE_NULL);
            }
            continue;
        }
        IOSleep(1u);
        for (uint32_t s = 0u; s < kNumIrqSources; ++s) {
            (void)dispatchOneSlot(s, false, true);
        }
    }
}

bool ensurePollThreadStarted(void)
{
    if (__atomic_exchange_n(&gIrq.pollThreadStarted, 1u, __ATOMIC_ACQ_REL)) {
        return __atomic_load_n(&gIrq.pollThreadFailed, __ATOMIC_ACQUIRE) == 0u;
    }
    thread_t t = nullptr;
    if (kernel_thread_start(pollIrqWorker, nullptr, &t) == KERN_SUCCESS) {
        thread_deallocate(t);
        __atomic_store_n(&gIrq.pollThreadFailed, 0u, __ATOMIC_RELEASE);
        return true;
    }
    __atomic_store_n(&gIrq.pollThreadFailed, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&gIrq.pollThreadStarted, 0u, __ATOMIC_RELEASE);
    printf("BALDUR UsbHost: failed to start polled IRQ thread\n");
    return false;
}

void quiesceAllIrqSlots(void)
{
    if (!gIrq.lock) {
        return;
    }
    {
        const IOInterruptState st = IOSimpleLockLockDisableInterrupt(gIrq.lock);
        gIrq.closed = 1u;
        ++gIrq.wakeSeq;
        for (uint32_t s = 0u; s < kNumIrqSources; ++s) {
            gIrq.slots[s].closing = 1u;
            gIrq.slots[s].enabled = 0u;
            gIrq.slots[s].workloopPending = 0u;
        }
        recomputeGicMaskLocked();
        IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st);
    }
    thread_wakeup((event_t)&gIrqWaitToken);
    for (unsigned i = 0u; i < 5000u; ++i) {
        uint32_t active = 0u;
        const IOInterruptState st = IOSimpleLockLockDisableInterrupt(gIrq.lock);
        for (uint32_t s = 0u; s < kNumIrqSources; ++s) {
            active += gIrq.slots[s].inFlight;
        }
        IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st);
        if (active == 0u) {
            break;
        }
        IOSleep(1u);
    }
}

bool setDictStr(OSDictionary *d, const char *k, const char *v)
{
    OSString *s = OSString::withCString(v);
    if (!s) {
        return false;
    }
    const bool ok = d->setObject(k, s);
    s->release();
    return ok;
}

bool setDictU32(OSDictionary *d, const char *k, uint32_t v)
{
    OSNumber *n = OSNumber::withNumber(v, 32);
    if (!n) {
        return false;
    }
    const bool ok = d->setObject(k, n);
    n->release();
    return ok;
}

OSDictionary *makeUsbHidIfaceMatch(uint32_t subClass)
{
    OSDictionary *d = OSDictionary::withCapacity(8);
    if (!d) {
        return nullptr;
    }
    if (!setDictStr(d, "CFBundleIdentifier", "com.apple.driver.usb.IOUSBHostHIDDevice") ||
        !setDictStr(d, "IOClass", "IOUSBHostHIDDevice") ||
        !setDictStr(d, "IOProviderClass", "IOUSBHostInterface") ||
        !setDictU32(d, "bInterfaceClass", 3u) ||
        !setDictU32(d, "bInterfaceSubClass", subClass) ||
        !setDictU32(d, "IOProbeScore", 2000u) ||
        !setDictStr(d, "HIDDefaultBehavior", "")) {
        d->release();
        return nullptr;
    }
    return d;
}

OSDictionary *makeUsbHidEventDriverMatch(void)
{
    static const uint32_t kPairs[5][2] = {
        {1u, 1u},   /* Generic Desktop: Pointer */
        {1u, 2u},   /* Generic Desktop: Mouse */
        {1u, 6u},   /* Generic Desktop: Keyboard */
        {1u, 7u},   /* Generic Desktop: Keypad */
        {12u, 1u},  /* Consumer: Consumer Control */
    };
    OSDictionary *d = OSDictionary::withCapacity(8);
    OSDictionary *propMatch = OSDictionary::withCapacity(2);
    OSArray *pairs = OSArray::withCapacity(5);
    if (!d || !propMatch || !pairs) {
        OSSafeReleaseNULL(d);
        OSSafeReleaseNULL(propMatch);
        OSSafeReleaseNULL(pairs);
        return nullptr;
    }
    bool ok = setDictStr(propMatch, "Transport", "USB");
    for (unsigned i = 0; ok && i < 5u; ++i) {
        OSDictionary *p = OSDictionary::withCapacity(2);
        ok = p && setDictU32(p, "DeviceUsagePage", kPairs[i][0]) &&
             setDictU32(p, "DeviceUsage", kPairs[i][1]) && pairs->setObject(p);
        OSSafeReleaseNULL(p);
    }
    ok = ok &&
         setDictStr(d, "CFBundleIdentifier", "com.apple.iokit.IOHIDFamily") &&
         setDictStr(d, "IOClass", "IOHIDEventDriver") &&
         setDictStr(d, "IOProviderClass", "IOHIDInterface") &&
         d->setObject("IOPropertyMatch", propMatch) &&
         d->setObject("DeviceUsagePairs", pairs) &&
         setDictU32(d, "IOProbeScore", 2000u);
    propMatch->release();
    pairs->release();
    if (!ok) {
        d->release();
        return nullptr;
    }
    return d;
}

void registerUsbHidPersonalities(void)
{
    if (gHidPersonalitiesAdded || !gIOCatalogue) {
        return;
    }
    OSArray *arr = OSArray::withCapacity(3);
    OSDictionary *m0 = makeUsbHidIfaceMatch(0u);
    OSDictionary *m1 = makeUsbHidIfaceMatch(1u);
    OSDictionary *m2 = makeUsbHidEventDriverMatch();
    if (arr && m0 && m1 && m2) {
        arr->setObject(m0);
        arr->setObject(m1);
        arr->setObject(m2);
        const bool added = gIOCatalogue->addDrivers(arr, true);
        gHidPersonalitiesAdded = added;
        printf("BALDUR UsbHost: registered 3 USB HID IOCatalogue personalities -> %s\n",
               added ? "OK" : "FAILED");
    } else {
        printf("BALDUR UsbHost: failed to build USB HID personality dicts\n");
    }
    OSSafeReleaseNULL(m0);
    OSSafeReleaseNULL(m1);
    OSSafeReleaseNULL(m2);
    OSSafeReleaseNULL(arr);
}

void cleanDcacheRange(const void *va, size_t bytes)
{
    uintptr_t p = (uintptr_t)va & ~(uintptr_t)63u;
    const uintptr_t end = ((uintptr_t)va + bytes + 63u) & ~(uintptr_t)63u;
    for (; p < end; p += 64u) {
        __asm__ volatile("dc cvac, %0" :: "r"(p) : "memory");
    }
    dsbSy();
}

bool spmiV8ReadAt(uintptr_t chanVa, uint8_t reg, uint8_t *out)
{
    if (!chanVa) {
        return false;
    }
    wr32(chanVa + 0x00u, (1u << 27) | ((uint32_t)reg << 4));
    dsbSy();
    for (unsigned i = 0; i < 1000u; ++i) {
        const uint32_t st = rd32(chanVa + 0x08u);
        if (st & 1u) {
            if (st & 0x0eu) {
                return false;
            }
            *out = (uint8_t)(rd32(chanVa + 0x18u) & 0xffu);
            return true;
        }
        IODelay(2u);
    }
    return false;
}

bool spmiV8Read(uintptr_t obsVa, uint16_t apid, uint8_t reg, uint8_t *out)
{
    const uint32_t off = 0x20u * (uint32_t)apid;
    if (off + 0x20u > kSpmiObsBytes) {
        return false;
    }
    return spmiV8ReadAt(obsVa + off, reg, out);
}

uint32_t readRepeaterRegsAt(uintptr_t chanVa, uint8_t *st, uint8_t *en, uint8_t *fe5, uint8_t *fv5)
{
    *st = 0u;
    *en = 0u;
    *fe5 = 0u;
    *fv5 = 0u;
    if (!chanVa) {
        return 0u;
    }
    uint32_t mask = 0u;
    if (spmiV8ReadAt(chanVa, kRepStatus, st)) mask |= 1u << 0;
    if (spmiV8ReadAt(chanVa, kRepEnable, en)) mask |= 1u << 1;
    if (spmiV8ReadAt(chanVa, kRepForceEn5, fe5)) mask |= 1u << 2;
    if (spmiV8ReadAt(chanVa, kRepForceVal5, fv5)) mask |= 1u << 3;
    return mask;
}

bool spmiV8Write(uintptr_t rwVa, uint16_t apid, uint8_t reg, uint8_t val)
{
    const uint32_t off = 0x200u * (uint32_t)apid;
    if (off + 0x20u > kSpmiRwBytes) {
        return false;
    }
    wr32(rwVa + off + 0x10u, (uint32_t)val);
    dsbSy();
    wr32(rwVa + off + 0x00u, (0u << 27) | ((uint32_t)reg << 4));
    dsbSy();
    for (unsigned i = 0; i < 1000u; ++i) {
        const uint32_t st = rd32(rwVa + off + 0x08u);
        if (st & 1u) {
            return (st & 0x0eu) == 0u;
        }
        IODelay(2u);
    }
    return false;
}

/* SM8850P (kaanapali) pmih0108 eUSB2 repeater on SPMI bus 1, SID 7, 0xfd00:
 * Host mode requires FORCE_EN_5 (0xe8) bit 6 = 1 and FORCE_VAL_5 (0xed) bit 6 = 1
 * so the repeater keeps its 19.2 MHz reference clock running for Host HS link-up. */
void configureEusb2RepeaterHost(void)
{
    IOMemoryMap *coreMap = nullptr, *mapMap = nullptr, *ownMap = nullptr;
    IOMemoryMap *obsMap = nullptr, *rwMap = nullptr;
    uintptr_t coreVa = 0, mapVa = 0, ownVa = 0, obsVa = 0, rwVa = 0;
    if (!mapMmioRange(kSpmiCorePhys, kSpmiCoreBytes, &coreMap, &coreVa) ||
        !mapMmioRange(kSpmiMapPhys, kSpmiMapBytes, &mapMap, &mapVa) ||
        !mapMmioRange(kSpmiBus1OwnPhys, kSpmiBus1OwnBytes, &ownMap, &ownVa) ||
        !mapMmioRange(kSpmiObsPhys, kSpmiObsBytes, &obsMap, &obsVa) ||
        !mapMmioRange(kSpmiRwPhys, kSpmiRwBytes, &rwMap, &rwVa)) {
        printf("BALDUR UsbHost: SPMI v8 MMIO map failed; skipping eUSB2 repeater host clock\n");
        OSSafeReleaseNULL(coreMap);
        OSSafeReleaseNULL(mapMap);
        OSSafeReleaseNULL(ownMap);
        OSSafeReleaseNULL(obsMap);
        OSSafeReleaseNULL(rwMap);
        return;
    }

    const uint32_t ver = rd32(coreVa + 0x00u);
    const uint32_t bus0Count = rd32(coreVa + 0x04u) & 0x1fffu;
    const uint32_t bus1Count = rd32(coreVa + 0x08u) & 0x1fffu;
    const uint32_t mapMax = kSpmiMapBytes / 4u;
    const uint32_t ownMax = kSpmiBus1OwnBytes / 4u;

    uint16_t repApid = 0xffffu;
    uint32_t repOwner = 7u;
    for (uint32_t i = 0u; i < bus1Count && i < ownMax; ++i) {
        const uint32_t apid = bus0Count + i;
        if (apid >= mapMax) {
            break;
        }
        const uint32_t entry = rd32(mapVa + 4u * apid);
        if (entry == 0u || (entry & 0x1fffu) != kRepeaterPpid) {
            continue;
        }
        const uint32_t owner = rd32(ownVa + 4u * i) & 7u;
        if (repApid == 0xffffu || owner == 0u) {
            repApid = (uint16_t)apid;
            repOwner = owner;
            if (owner == 0u) {
                break;
            }
        }
    }

    gRepDiag.found = (repApid != 0xffffu);
    gRepDiag.apid = repApid;
    gRepDiag.owner = repOwner;

    if (repApid == 0xffffu) {
        printf("BALDUR UsbHost: eUSB2 repeater PPID 0x%03x not found on SPMI1 (ver=%#x bus0=%u bus1=%u)\n",
               kRepeaterPpid, ver, bus0Count, bus1Count);
    } else {
        const uint32_t obsOff = 0x20u * (uint32_t)repApid;
        if (obsOff + 0x20u <= kSpmiObsBytes) {
            OSSafeReleaseNULL(gRepObsMap);
            gRepObsVa = 0;
            (void)mapMmioRange(kSpmiObsPhys + obsOff, 0x20u, &gRepObsMap, &gRepObsVa);
        }
        const uintptr_t chanVa = gRepObsVa ? gRepObsVa : (obsVa + obsOff);

        uint8_t st0 = 0, en0 = 0, fe0 = 0, fv0 = 0;
        const uint32_t r0Mask = readRepeaterRegsAt(chanVa, &st0, &en0, &fe0, &fv0);
        uint32_t wTryMask = 0u;
        uint32_t wOkMask = 0u;

        /* P0 guardrail: never RMW from zeros if any pre-read failed. */
        if (repOwner == 0u && r0Mask == 0xfu) {
            if ((en0 & kRepEnableBit) == 0u) {
                wTryMask |= 1u << 0;
                if (spmiV8Write(rwVa, repApid, kRepEnable, (uint8_t)(en0 | kRepEnableBit))) {
                    wOkMask |= 1u << 0;
                }
            }
            wTryMask |= 1u << 1;
            if (spmiV8Write(rwVa, repApid, kRepForceEn5, (uint8_t)(fe0 | kRepForce19p2))) {
                wOkMask |= 1u << 1;
            }
            wTryMask |= 1u << 2;
            if (spmiV8Write(rwVa, repApid, kRepForceVal5, (uint8_t)(fv0 | kRepForce19p2))) {
                wOkMask |= 1u << 2;
            }
            IODelay(100u);
        } else if (repOwner == 0u) {
            printf("BALDUR UsbHost: eUSB2 repeater pre-read incomplete (r0=%#x); refusing RMW write\n",
                   r0Mask);
        }

        bool ready = false;
        uint8_t stPoll = st0;
        for (unsigned t = 0u; t < 50u; ++t) {
            if (spmiV8ReadAt(chanVa, kRepStatus, &stPoll) && (stPoll & 0x80u) != 0u) {
                ready = true;
                break;
            }
            IODelay(100u);
        }

        uint8_t st1 = 0, en1 = 0, fe1 = 0, fv1 = 0;
        const uint32_t r1Mask = readRepeaterRegsAt(chanVa, &st1, &en1, &fe1, &fv1);
        gRepDiag.r0Mask = r0Mask;
        gRepDiag.wTryMask = wTryMask;
        gRepDiag.wOkMask = wOkMask;
        gRepDiag.r1Mask = r1Mask;
        gRepDiag.ready = ready || ((r1Mask & 1u) != 0u && (st1 & 0x80u) != 0u);
        gRepDiag.st = st1;
        gRepDiag.en = en1;
        gRepDiag.fe5 = fe1;
        gRepDiag.fv5 = fv1;

        printf("BALDUR UsbHost: eUSB2 repeater apid=%u owner=EE%u before(r0=%#x st=%02x en=%02x fe5=%02x fv5=%02x) "
               "wr(try=%#x ok=%#x) ready=%u after(r1=%#x st=%02x en=%02x fe5=%02x fv5=%02x)\n",
               repApid, repOwner, r0Mask, st0, en0, fe0, fv0,
               wTryMask, wOkMask, gRepDiag.ready ? 1u : 0u,
               r1Mask, st1, en1, fe1, fv1);
    }

    OSSafeReleaseNULL(coreMap);
    OSSafeReleaseNULL(mapMap);
    OSSafeReleaseNULL(ownMap);
    OSSafeReleaseNULL(obsMap);
    OSSafeReleaseNULL(rwMap);
}

/* Populate the bounded 7-page ARMv8 LPAE Stage-1 1:1 identity tables for all
 * usable TB323FU DDR intervals in kUsbSmmuRamRanges, using 1 GiB L1 blocks,
 * 2 MiB L2 blocks, and 4 KiB L3 page descriptors while leaving holes, splash,
 * ramoops, LLCC, and lcp_dare unmapped. */
bool buildAppsSmmuIdentityTables(uint64_t *ptBase, uint64_t ptPa, uint32_t maxPages, uint32_t *outUsedPages)
{
    if (!ptBase || !ptPa || (ptPa & 0xfffu) != 0u || maxPages < 1u) {
        return false;
    }
    memset(ptBase, 0, (size_t)maxPages * 4096u);
    uint64_t *const l1 = ptBase;
    uint32_t nextPage = 1u;

    auto getOrAllocTable = [&](uint64_t &parentEntry) -> uint64_t * {
        if ((parentEntry & 0x3ull) == kSmmuL1TableDesc) {
            const uint64_t childPa = parentEntry & 0x0000fffffffff000ull;
            if (childPa < ptPa) {
                return nullptr;
            }
            const uint64_t idx = (childPa - ptPa) >> 12;
            if (idx >= maxPages) {
                return nullptr;
            }
            return ptBase + idx * 512u;
        }
        if (parentEntry != 0ull || nextPage >= maxPages) {
            return nullptr;
        }
        const uint32_t pageIdx = nextPage++;
        parentEntry = (ptPa + ((uint64_t)pageIdx << 12)) | kSmmuL1TableDesc;
        return ptBase + (size_t)pageIdx * 512u;
    };

    constexpr uint64_t kL1Size = 1ull << 30;
    constexpr uint64_t kL2Size = 1ull << 21;
    constexpr uint64_t kL3Size = 1ull << 12;
    constexpr uint64_t kMaxIa = 1ull << 36; /* T0SZ=28 -> 36-bit IA */

    for (const UsbSmmuRamRange &r : kUsbSmmuRamRanges) {
        if (r.start >= r.end || (r.start & 0xfffu) != 0u || (r.end & 0xfffu) != 0u || r.end > kMaxIa) {
            return false;
        }
        uint64_t addr = r.start;
        while (addr < r.end) {
            const uint64_t rem = r.end - addr;
            const uint32_t i1 = (uint32_t)((addr >> 30) & 0x3fu);
            if ((addr & (kL1Size - 1u)) == 0u && rem >= kL1Size && l1[i1] == 0ull) {
                l1[i1] = addr | kSmmuL1BlockWbIs;
                addr += kL1Size;
                continue;
            }
            uint64_t *l2 = getOrAllocTable(l1[i1]);
            if (!l2) {
                return false;
            }
            const uint32_t i2 = (uint32_t)((addr >> 21) & 0x1ffu);
            if ((addr & (kL2Size - 1u)) == 0u && rem >= kL2Size && l2[i2] == 0ull) {
                l2[i2] = addr | kSmmuL1BlockWbIs;
                addr += kL2Size;
                continue;
            }
            uint64_t *l3 = getOrAllocTable(l2[i2]);
            if (!l3) {
                return false;
            }
            const uint32_t i3 = (uint32_t)((addr >> 12) & 0x1ffu);
            l3[i3] = addr | kSmmuL3PageWbIs;
            addr += kL3Size;
        }
    }

    if (outUsedPages) {
        *outUsedPages = nextPage;
    }
    return true;
}

void releaseAppsSmmuTables(void)
{
    if (gSmmuL1Desc) {
        (void)gSmmuL1Desc->complete();
        OSSafeReleaseNULL(gSmmuL1Desc);
    }
}

/* Install a cache-coherent Write-Back Inner-Shareable 1:1 Stage-1 identity map
 * for APPS SMMU SID 0x40 covering all usable M12a low + high DDR ranges in
 * kUsbSmmuRamRanges using a bounded 7-page L1/L2/L3 pool while leaving
 * ramoops, Display_Reserved/splash, llcc_lpi, lcp_dare, and both high DDR gaps
 * strictly unmapped. */
bool setupAppsSmmuIdentity(void)
{
    bool allocatedNow = false;
    if (!gSmmuL1Desc) {
        gSmmuL1Desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
            kernel_task,
            static_cast<IOOptionBits>(kIODirectionInOut) |
                static_cast<IOOptionBits>(kIOMemoryMapperNone) |
                static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
            static_cast<mach_vm_size_t>(kSmmuPtBytes),
            ((1ull << 36) - 1ull) & ~4095ull);
        if (!gSmmuL1Desc) {
            printf("BALDUR UsbHost: SMMU identity PT alloc failed\n");
            return false;
        }
        if (gSmmuL1Desc->prepare() != kIOReturnSuccess) {
            printf("BALDUR UsbHost: SMMU identity PT prepare failed\n");
            OSSafeReleaseNULL(gSmmuL1Desc);
            return false;
        }
        allocatedNow = true;
    }
    uint64_t *l1 = (uint64_t *)gSmmuL1Desc->getBytesNoCopy();
    IOByteCount segLen = 0;
    const uint64_t l1Pa = (uint64_t)gSmmuL1Desc->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
    if (!l1 || !l1Pa || segLen < kSmmuPtBytes || (l1Pa & 0xfffu) != 0u) {
        printf("BALDUR UsbHost: invalid SMMU PT va=%p pa=%#llx len=%llu\n",
               l1, (unsigned long long)l1Pa, (unsigned long long)segLen);
        if (allocatedNow) {
            releaseAppsSmmuTables();
        }
        return false;
    }
    uint32_t usedPages = 0u;
    if (!buildAppsSmmuIdentityTables(l1, l1Pa, kSmmuPtPages, &usedPages)) {
        printf("BALDUR UsbHost: SMMU identity PT build failed (maxPages=%u)\n", kSmmuPtPages);
        if (allocatedNow) {
            releaseAppsSmmuTables();
        }
        return false;
    }
    cleanDcacheRange(l1, kSmmuPtBytes);

    IOMemoryMap *smmuMap = nullptr;
    uintptr_t smmu = 0;
    if (!mapMmioRange(kAppsSmmuPhys, kAppsSmmuBytes, &smmuMap, &smmu)) {
        printf("BALDUR UsbHost: APPS SMMU map failed\n");
        if (allocatedNow) {
            releaseAppsSmmuTables();
        }
        return false;
    }

    const uint32_t cr0 = rd32(smmu + 0x00u);
    const uint32_t id0 = rd32(smmu + 0x20u);
    const uint32_t id1 = rd32(smmu + 0x24u);
    const uint32_t id2 = rd32(smmu + 0x28u);
    const uint32_t streams = id0 & 0xffu;
    const uint32_t banks = id1 & 0xffu;
    const uint32_t stage2 = (id1 >> 16) & 0xffu;
    const uint32_t exids = (cr0 >> 3) & 1u;
    const uint32_t shift = (id1 & 0x80000000u) ? 16u : 12u;
    const uint32_t pages = 2u << ((id1 >> 28) & 7u);
    const uint32_t gr1 = 1u << shift;
    const uint32_t psRaw = (id2 & 15u) < ((id2 >> 4) & 15u) ? (id2 & 15u) : ((id2 >> 4) & 15u);
    const uint32_t ps = psRaw > 5u ? 5u : psRaw;

    if ((cr0 & 1u) != 0u || (id0 & 0x48000000u) != 0x48000000u || (id2 & 0x1000u) == 0u ||
        (exids && !(id0 & (1u << 8))) || streams == 0u || streams > 128u ||
        banks == 0u || banks > 128u || stage2 >= banks ||
        ((uint64_t)(pages + banks) << shift) > kAppsSmmuBytes) {
        printf("BALDUR UsbHost: SMMU ID unsupported cr0=%08x id0=%08x id1=%08x id2=%08x\n",
               cr0, id0, id1, id2);
        smmuMap->release();
        if (allocatedNow) {
            releaseAppsSmmuTables();
        }
        return false;
    }

    uint8_t used[128];
    uint8_t usedAsid[256];
    memset(used, 0, sizeof(used));
    memset(usedAsid, 0, sizeof(usedAsid));
    uint32_t slot = 0xffffffffu;
    uint32_t freeSlot = 0xffffffffu;
    uint32_t matches = 0u;
    uint32_t matchMask = 0u;
    uint32_t existingBank = 0xffffffffu;

    for (uint32_t i = 0u; i < streams; ++i) {
        const uint32_t v = rd32(smmu + kSmmuSmrBase + 4u * i);
        const uint32_t c = rd32(smmu + kSmmuS2crBase + 4u * i);
        const uint32_t valid = exids ? ((c >> 10) & 1u) : ((v >> 31) & 1u);
        if (!valid) {
            if (freeSlot == 0xffffffffu) {
                freeSlot = i;
            }
            continue;
        }
        const uint32_t mask = (v >> 16) & (exids ? 0xffffu : 0x7fffu);
        const uint32_t sid = v & (exids ? 0xffffu : 0x7fffu);
        if ((kUsbSmmuSid & ~mask) == (sid & ~mask)) {
            ++matches;
            slot = i;
            matchMask = mask;
            if ((c & 0x30000u) == 0u && (c & 0xffu) < banks) {
                existingBank = c & 0xffu;
            }
            continue;
        }
        if ((c & 0xffu) < banks) {
            used[c & 0xffu] = 1u;
        }
    }

    if (matches > 1u || (matches == 1u && matchMask != 0u)) {
        printf("BALDUR UsbHost: SMMU SID 0x%x ambiguous matches=%u mask=%#x\n",
               kUsbSmmuSid, matches, matchMask);
        smmuMap->release();
        if (allocatedNow) {
            releaseAppsSmmuTables();
        }
        return false;
    }
    if (matches == 0u) {
        if (freeSlot == 0xffffffffu) {
            printf("BALDUR UsbHost: SMMU no free stream slot\n");
            smmuMap->release();
            if (allocatedNow) {
                releaseAppsSmmuTables();
            }
            return false;
        }
        slot = freeSlot;
    }

    for (uint32_t b = 0u; b < banks; ++b) {
        if (!used[b]) {
            continue;
        }
        const uint32_t cbar = rd32(smmu + gr1 + 4u * b);
        if (((cbar >> 16) & 3u) == 3u && ((cbar >> 8) & 0xffu) < banks) {
            used[(cbar >> 8) & 0xffu] = 1u;
        }
        const uint32_t cb = (pages + b) << shift;
        if ((rd32(smmu + cb) & 1u) != 0u) {
            usedAsid[(rd32(smmu + cb + 0x24u) >> 16) & 0xffu] = 1u;
            usedAsid[(rd32(smmu + cb + 0x2cu) >> 16) & 0xffu] = 1u;
        }
    }

    uint32_t bank = (existingBank != 0xffffffffu && existingBank > stage2 && existingBank < banks && !used[existingBank])
                        ? existingBank
                        : 0xffffffffu;
    if (bank == 0xffffffffu && banks > stage2 + 1u) {
        for (uint32_t i = banks - 1u; i-- > stage2;) {
            if (i == 0u || used[i]) {
                continue;
            }
            const uint32_t cb = (pages + i) << shift;
            if ((rd32(smmu + cb) & 1u) != 0u) {
                continue;
            }
            if ((rd32(smmu + cb + 0x58u) & kSmmuFsrFaultMask) == 0u) {
                bank = i;
                break;
            }
        }
    }
    if (bank == 0xffffffffu) {
        printf("BALDUR UsbHost: SMMU no free context bank for SID 0x%x\n", kUsbSmmuSid);
        smmuMap->release();
        if (allocatedNow) {
            releaseAppsSmmuTables();
        }
        return false;
    }

    uint32_t asid = (bank < 256u && !usedAsid[bank]) ? bank : 0u;
    if (asid == 0u) {
        for (uint32_t a = 1u; a < 256u; ++a) {
            if (!usedAsid[a]) {
                asid = a;
                break;
            }
        }
    }

    const uint32_t cb = (pages + bank) << shift;
    const uint64_t ttbr0 = l1Pa | ((uint64_t)asid << 48);
    const uint32_t tcr = 0x0080351cu;          /* T0SZ=28 (36-bit), WB WA IS, 4K, EPD1=1 */
    const uint32_t tcr2 = 0x00038000u | ps;    /* SEP=7 (bits 17:15), PA=ps */

    wr32(smmu + cb, 0u);                       /* disable CB while reprogramming */
    dsbSy();
    wr32(smmu + gr1 + 0x800u + 4u * bank, 1u); /* CBA2R = 1 (AArch64) */
    dsbSy();
    wr32(smmu + gr1 + 4u * bank, kSmmuCbarBypass); /* CBAR = 0x1f300 (Stage-1) */
    dsbSy();
    wr32(smmu + cb + 0x58u, 0xffffffffu);      /* clear stale FSR */
    wr32(smmu + cb + 0x20u, (uint32_t)ttbr0);
    wr32(smmu + cb + 0x24u, (uint32_t)(ttbr0 >> 32));
    wr32(smmu + cb + 0x28u, 0u);
    wr32(smmu + cb + 0x2cu, 0u);
    wr32(smmu + cb + 0x30u, tcr);
    wr32(smmu + cb + 0x10u, tcr2);
    wr32(smmu + cb + 0x38u, 0x000000ffu);      /* MAIR0 Attr0 = Normal WB RW-Allocate */
    wr32(smmu + cb + 0x3cu, 0u);
    dsbSy();

    wr32(smmu + cb + 0x618u, kSmmuQcomDummyVal); /* TLBIALL (non-WZR for qsmmu) */
    wr32(smmu + cb + 0x7f0u, kSmmuQcomDummyVal); /* TLBSYNC */
    for (unsigned i = 0; i < 1000u && (rd32(smmu + cb + 0x7f4u) & 1u) != 0u; ++i) {
        IODelay(1u);
    }
    wr32(smmu + cb, 0x1027u);                    /* SCTLR = ASIDPNE|CFRE|AFE|TRE|M */
    dsbSy();
    wr32(smmu + cb + 0x618u, kSmmuQcomDummyVal);
    wr32(smmu + cb + 0x7f0u, kSmmuQcomDummyVal);
    for (unsigned i = 0; i < 1000u && (rd32(smmu + cb + 0x7f4u) & 1u) != 0u; ++i) {
        IODelay(1u);
    }

    if (exids) {
        wr32(smmu + kSmmuSmrBase + 4u * slot, kUsbSmmuSid);
        dsbSy();
        wr32(smmu + kSmmuS2crBase + 4u * slot, bank | (1u << 10));
    } else {
        wr32(smmu + kSmmuS2crBase + 4u * slot, bank);
        dsbSy();
        wr32(smmu + kSmmuSmrBase + 4u * slot, 0x80000000u | kUsbSmmuSid);
    }
    dsbSy();
    wr32(smmu + 0x68u, kSmmuQcomDummyVal);       /* TLBIALLNSNH */
    wr32(smmu + 0x70u, kSmmuQcomDummyVal);       /* sTLBGSYNC */
    for (unsigned i = 0; i < 1000u && (rd32(smmu + 0x74u) & 1u) != 0u; ++i) {
        IODelay(1u);
    }

    OSSafeReleaseNULL(gSmmuCbMap);
    gSmmuCbVa = 0;
    (void)mapMmioRange(kAppsSmmuPhys + cb, 0x1000u, &gSmmuCbMap, &gSmmuCbVa);

    const uint32_t sctlrRb = rd32(smmu + cb);
    gSmmuDiag.mode = "s1-wb";
    gSmmuDiag.slot = slot;
    gSmmuDiag.bank = bank;
    gSmmuDiag.asid = asid;
    gSmmuDiag.sctlr = sctlrRb;

    printf("BALDUR UsbHost: SMMU SID 0x%x WB identity S1 (low+high) slot=%u bank=%u asid=%u l1=%#llx pages=%u sctlr=%#x tcr=%#x tcr2=%#x fsr=%#x\n",
           kUsbSmmuSid, slot, bank, asid, (unsigned long long)l1Pa, usedPages,
           sctlrRb, rd32(smmu + cb + 0x30u), rd32(smmu + cb + 0x10u), rd32(smmu + cb + 0x58u));
    smmuMap->release();
    return true;
}

bool setupAppsSmmuBypass(void)
{
    IOMemoryMap *smmuMap = nullptr;
    uintptr_t smmu = 0;
    if (!mapMmioRange(kAppsSmmuPhys, kAppsSmmuBytes, &smmuMap, &smmu)) {
        printf("BALDUR UsbHost: APPS SMMU map failed\n");
        return false;
    }

    const uint32_t cr0 = rd32(smmu + 0x00u);
    const uint32_t id0 = rd32(smmu + 0x20u);
    const uint32_t id1 = rd32(smmu + 0x24u);
    const uint32_t id2 = rd32(smmu + 0x28u);
    const uint32_t streams = id0 & 0xffu;
    const uint32_t banks = id1 & 0xffu;
    const uint32_t stage2 = (id1 >> 16) & 0xffu;
    const uint32_t exids = (cr0 >> 3) & 1u;
    const uint32_t shift = (id1 & 0x80000000u) ? 16u : 12u;
    const uint32_t pages = 2u << ((id1 >> 28) & 7u);
    const uint32_t gr1 = 1u << shift;

    if ((cr0 & 1u) != 0u || (id0 & 0x48000000u) != 0x48000000u || (id2 & 0x1000u) == 0u ||
        (exids && !(id0 & (1u << 8))) || streams == 0u || streams > 128u ||
        banks == 0u || banks > 128u || stage2 >= banks ||
        ((uint64_t)(pages + banks) << shift) > kAppsSmmuBytes) {
        printf("BALDUR UsbHost: SMMU ID unsupported cr0=%08x id0=%08x id1=%08x id2=%08x\n",
               cr0, id0, id1, id2);
        smmuMap->release();
        return false;
    }

    uint8_t used[128];
    memset(used, 0, sizeof(used));
    uint32_t slot = 0xffffffffu;
    uint32_t freeSlot = 0xffffffffu;
    uint32_t matches = 0u;
    uint32_t matchMask = 0u;

    for (uint32_t i = 0u; i < streams; ++i) {
        const uint32_t v = rd32(smmu + kSmmuSmrBase + 4u * i);
        const uint32_t c = rd32(smmu + kSmmuS2crBase + 4u * i);
        const uint32_t valid = exids ? ((c >> 10) & 1u) : ((v >> 31) & 1u);
        if (!valid) {
            if (freeSlot == 0xffffffffu) {
                freeSlot = i;
            }
            continue;
        }
        if ((c & 0xffu) < banks) {
            used[c & 0xffu] = 1u;
        }
        const uint32_t mask = (v >> 16) & (exids ? 0xffffu : 0x7fffu);
        const uint32_t sid = v & (exids ? 0xffffu : 0x7fffu);
        if ((kUsbSmmuSid & ~mask) == (sid & ~mask)) {
            ++matches;
            slot = i;
            matchMask = mask;
        }
    }

    if (matches > 1u || (matches == 1u && matchMask != 0u)) {
        printf("BALDUR UsbHost: SMMU SID 0x%x ambiguous matches=%u mask=%#x\n",
               kUsbSmmuSid, matches, matchMask);
        smmuMap->release();
        return false;
    }
    if (matches == 0u) {
        if (freeSlot == 0xffffffffu) {
            printf("BALDUR UsbHost: SMMU no free stream slot\n");
            smmuMap->release();
            return false;
        }
        slot = freeSlot;
    }

    for (uint32_t i = 0u; i < banks; ++i) {
        if (!used[i]) {
            continue;
        }
        const uint32_t cbar = rd32(smmu + gr1 + 4u * i);
        if (((cbar >> 16) & 3u) == 3u && ((cbar >> 8) & 0xffu) < banks) {
            used[(cbar >> 8) & 0xffu] = 1u;
        }
    }

    uint32_t bank = 0xffffffffu;
    if (banks > stage2 + 1u) {
        for (uint32_t i = banks - 1u; i-- > stage2;) {
            if (i == 0u || used[i]) {
                continue;
            }
            const uint32_t cb = (pages + i) << shift;
            if ((rd32(smmu + cb) & 1u) != 0u) {
                continue;
            }
            if ((rd32(smmu + cb + 0x58u) & kSmmuFsrFaultMask) == 0u) {
                bank = i;
                break;
            }
        }
    }
    if (bank == 0xffffffffu) {
        printf("BALDUR UsbHost: SMMU no free context bank for SID 0x%x\n", kUsbSmmuSid);
        smmuMap->release();
        return false;
    }

    const uint32_t cb = (pages + bank) << shift;
    wr32(smmu + gr1 + 0x800u + 4u * bank, 1u);           /* CBA2R = 1 */
    dsbSy();
    wr32(smmu + gr1 + 4u * bank, kSmmuCbarBypass);        /* CBAR = 0x1f300 */
    dsbSy();
    wr32(smmu + cb + 0x58u, 0xffffffffu);                 /* clear stale FSR */
    wr32(smmu + cb, 0u);                                  /* SCTLR = 0 (1:1 bypass) */
    dsbSy();

    if (exids) {
        wr32(smmu + kSmmuSmrBase + 4u * slot, kUsbSmmuSid);
        dsbSy();
        wr32(smmu + kSmmuS2crBase + 4u * slot, bank | (1u << 10));
    } else {
        wr32(smmu + kSmmuS2crBase + 4u * slot, bank);
        dsbSy();
        wr32(smmu + kSmmuSmrBase + 4u * slot, 0x80000000u | kUsbSmmuSid);
    }
    dsbSy();

    OSSafeReleaseNULL(gSmmuCbMap);
    gSmmuCbVa = 0;
    (void)mapMmioRange(kAppsSmmuPhys + cb, 0x1000u, &gSmmuCbMap, &gSmmuCbVa);

    const uint32_t sctlrRb = rd32(smmu + cb);
    gSmmuDiag.mode = "bypass-direct";
    gSmmuDiag.slot = slot;
    gSmmuDiag.bank = bank;
    gSmmuDiag.asid = 0u;
    gSmmuDiag.sctlr = sctlrRb;

    printf("BALDUR UsbHost: SMMU SID 0x%x direct bypass slot=%u bank=%u (CBA2R=1 CBAR=0x%x SCTLR=%#x)\n",
           kUsbSmmuSid, slot, bank, kSmmuCbarBypass, sctlrRb);
    smmuMap->release();
    return true;
}

void attachExistingSmmuCbForSid(void)
{
    IOMemoryMap *smmuMap = nullptr;
    uintptr_t smmu = 0;
    if (!mapMmioRange(kAppsSmmuPhys, kAppsSmmuBytes, &smmuMap, &smmu)) {
        return;
    }
    const uint32_t cr0 = rd32(smmu + 0x00u);
    const uint32_t id0 = rd32(smmu + 0x20u);
    const uint32_t id1 = rd32(smmu + 0x24u);
    const uint32_t streams = id0 & 0xffu;
    const uint32_t banks = id1 & 0xffu;
    const uint32_t exids = (cr0 >> 3) & 1u;
    const uint32_t shift = (id1 & 0x80000000u) ? 16u : 12u;
    const uint32_t pages = 2u << ((id1 >> 28) & 7u);
    if (streams > 0u && streams <= 128u && banks > 0u && banks <= 128u &&
        ((uint64_t)(pages + banks) << shift) <= kAppsSmmuBytes) {
        for (uint32_t i = 0u; i < streams; ++i) {
            const uint32_t v = rd32(smmu + kSmmuSmrBase + 4u * i);
            const uint32_t c = rd32(smmu + kSmmuS2crBase + 4u * i);
            const uint32_t valid = exids ? ((c >> 10) & 1u) : ((v >> 31) & 1u);
            if (!valid) {
                continue;
            }
            const uint32_t mask = (v >> 16) & (exids ? 0xffffu : 0x7fffu);
            const uint32_t sid = v & (exids ? 0xffffu : 0x7fffu);
            if ((kUsbSmmuSid & ~mask) == (sid & ~mask) && (c & 0xffu) < banks) {
                const uint32_t bank = c & 0xffu;
                const uint32_t cb = (pages + bank) << shift;
                OSSafeReleaseNULL(gSmmuCbMap);
                gSmmuCbVa = 0;
                (void)mapMmioRange(kAppsSmmuPhys + cb, 0x1000u, &gSmmuCbMap, &gSmmuCbVa);
                gSmmuDiag.slot = i;
                gSmmuDiag.bank = bank;
                gSmmuDiag.sctlr = rd32(smmu + cb);
                break;
            }
        }
    }
    smmuMap->release();
}

uint32_t checkSmmuFault(const char *stage, uint32_t usbcmd, uint32_t usbsts)
{
    if (!gSmmuCbVa) {
        return 0u;
    }
    const uint32_t fsr = rd32(gSmmuCbVa + 0x58u);
    if ((fsr & kSmmuFsrFaultMask) != 0u) {
        const uint64_t far = (uint64_t)rd32(gSmmuCbVa + 0x60u) |
                             ((uint64_t)rd32(gSmmuCbVa + 0x64u) << 32);
        const uint32_t fsynr0 = rd32(gSmmuCbVa + 0x68u);
        ++gSmmuDiag.faultCount;
        if (gSmmuDiag.firstFsr == 0u) {
            gSmmuDiag.firstFsr = fsr;
            gSmmuDiag.firstFar = far;
            gSmmuDiag.firstFsynr0 = fsynr0;
        }
        printf("BALDUR UsbHost: [t=%llums %s] SMMU FAULT #%u mode=%s cb=%u fsr=%08x far=%#llx fsynr0=%08x "
               "cmd=%08x sts=%08x irq(hw=%llu del=%llu poll=%u)\n",
               (unsigned long long)nowMs(), stage ? stage : "?", gSmmuDiag.faultCount,
               gSmmuDiag.mode, gSmmuDiag.bank, fsr, (unsigned long long)far, fsynr0,
               usbcmd, usbsts,
               (unsigned long long)__atomic_load_n(&gIrq.hwEntries, __ATOMIC_RELAXED),
               (unsigned long long)irqTotalDelivered(),
               __atomic_load_n(&gIrq.polled, __ATOMIC_RELAXED));
        wr32(gSmmuCbVa + 0x58u, fsr);
        dsbSy();
    }
    return fsr;
}

void selectUsbPort(uint32_t port, bool log = true)
{
    const uint32_t sel = port ? 1u : 0u;
    if (!gTlmmVa) {
        return;
    }
    const uint32_t io = (rd32(gTlmmVa + 0x04u) & ~(1u << 1)) | (sel << 1);
    wr32(gTlmmVa + 0x04u, io);
    dsbSy();
    /* Preserve drive [8:6], set func=0 [5:2], pull-down=1 [1:0], OE=1 (bit 9). */
    const uint32_t cfg = (rd32(gTlmmVa + 0x00u) & ~((0xfu << 2) | 0x3u)) | 0x1u | (1u << 9);
    wr32(gTlmmVa + 0x00u, cfg);
    dsbSy();
    gActivePort = sel;
    if (log) {
        const uint32_t cfgRb = rd32(gTlmmVa + 0x00u);
        const uint32_t ioRb = rd32(gTlmmVa + 0x04u);
        printf("BALDUR UsbHost: [t=%llums] TLMM GPIO %u -> %u (%s) cfg=%08x io=%08x (in=%u out=%u)\n",
               (unsigned long long)nowMs(), kUsbMuxGpio, sel,
               sel ? "short-edge side USB2" : "long-edge bottom USB3+DP+HS",
               cfgRb, ioRb, ioRb & 1u, (ioRb >> 1) & 1u);
    } else {
        __atomic_fetch_add(&gAutoMuxSilentSwitches, 1ull, __ATOMIC_RELAXED);
    }
}

const char *portProtoTag(uint32_t portIdx)
{
    if (portIdx < 16u) {
        if (gXhciCap.portProto[portIdx] == 2u) return "U2";
        if (gXhciCap.portProto[portIdx] == 3u) return "U3";
    }
    return "U?";
}

bool parseXhciCapabilities(uint32_t *outMaxPorts, uintptr_t *outOpBase)
{
    memset(&gXhciCap, 0, sizeof(gXhciCap));
    const uint32_t cap0 = rd32(gDwcVa + 0x00u);
    const uint32_t capLen = cap0 & 0xffu;
    const uint32_t hcs1 = rd32(gDwcVa + 0x04u);
    const uint32_t hcs2 = rd32(gDwcVa + 0x08u);
    const uint32_t hcc1 = rd32(gDwcVa + 0x10u);
    const uint32_t dboff = rd32(gDwcVa + 0x14u) & ~3u;
    const uint32_t rtsoff = rd32(gDwcVa + 0x18u) & ~0x1fu;
    const uint32_t maxPorts = (hcs1 >> 24) & 0xffu;

    if (capLen < 0x20u || capLen >= 0x400u || maxPorts == 0u ||
        capLen + kXhciOpPortBase + kXhciOpPortStride * maxPorts > kDwc3MapBytes) {
        printf("BALDUR UsbHost: invalid xHCI CAP0=%08x capLen=%#x maxPorts=%u\n",
               cap0, capLen, maxPorts);
        return false;
    }
    // Validate RTSOFF + runtime register window using overflow-safe subtraction BEFORE saving rtsoff.
    if (!baldur_usb::rtsoffInWindow(rtsoff, kXhciWindowBytes) ||
        !baldur_usb::rtsoffInWindow(rtsoff, kDwc3MapBytes)) {
        printf("BALDUR UsbHost: invalid xHCI RTSOFF=%#x (window=%#x map=%#x)\n",
               rtsoff, kXhciWindowBytes, kDwc3MapBytes);
        return false;
    }

    gXhciCap.cap0 = cap0;
    gXhciCap.capLen = capLen;
    gXhciCap.hcs1 = hcs1;
    gXhciCap.hcs2 = hcs2;
    gXhciCap.hcc1 = hcc1;
    gXhciCap.dboff = dboff;
    gXhciCap.rtsoff = rtsoff;
    gXhciCap.maxPorts = maxPorts;

    uint32_t maxUsedOff = capLen + kXhciOpPortBase + kXhciOpPortStride * maxPorts;
    const uint32_t dbBytes = 4u * ((hcs1 & 0xffu) + 1u);
    if (baldur_usb::mmioSubrangeInWindow(dboff, 0u, dbBytes, kDwc3MapBytes) &&
        dboff + dbBytes > maxUsedOff) {
        maxUsedOff = dboff + dbBytes;
    }
    if (rtsoff + baldur_usb::kXhciRuntimeMinBytes > maxUsedOff) {
        maxUsedOff = rtsoff + baldur_usb::kXhciRuntimeMinBytes;
    }

    uint32_t xecpOff = ((hcc1 >> 16) & 0xffffu) * 4u;
    uint32_t visited[32];
    uint32_t nVisited = 0u;
    while (xecpOff != 0u && nVisited < 32u) {
        if ((xecpOff & 3u) != 0u || xecpOff + 16u > kDwc3MapBytes) {
            printf("BALDUR UsbHost: xECP out-of-range off=%#x\n", xecpOff);
            break;
        }
        bool seen = false;
        for (uint32_t k = 0u; k < nVisited; ++k) {
            if (visited[k] == xecpOff) {
                seen = true;
                break;
            }
        }
        if (seen) {
            printf("BALDUR UsbHost: xECP loop at off=%#x\n", xecpOff);
            break;
        }
        visited[nVisited++] = xecpOff;
        if (xecpOff + 16u > maxUsedOff) {
            maxUsedOff = xecpOff + 16u;
        }
        const uint32_t hdr = rd32(gDwcVa + xecpOff);
        const uint32_t capId = hdr & 0xffu;
        const uint32_t nextDw = (hdr >> 8) & 0xffu;
        if (capId == 2u) {
            const uint32_t revMaj = (hdr >> 24) & 0xffu;
            const uint32_t revMin = (hdr >> 16) & 0xffu;
            const uint32_t nameStr = rd32(gDwcVa + xecpOff + 0x04u);
            const uint32_t cap2 = rd32(gDwcVa + xecpOff + 0x08u);
            const uint32_t portOff = cap2 & 0xffu; /* 1-based */
            const uint32_t portCnt = (cap2 >> 8) & 0xffu;
            const uint32_t psic = (cap2 >> 28) & 0xfu;
            printf("BALDUR UsbHost: xECP+%#x SupportedProto USB%u.%02x name=%08x ports=%u..%u cnt=%u psic=%u\n",
                   xecpOff, revMaj, revMin, nameStr, portOff,
                   portCnt ? (portOff + portCnt - 1u) : portOff, portCnt, psic);
            for (uint32_t p = 0u; p < portCnt; ++p) {
                const uint32_t idx = (portOff >= 1u) ? (portOff - 1u + p) : p;
                if (idx < 16u) {
                    gXhciCap.portProto[idx] = (uint8_t)revMaj;
                }
            }
        }
        if (nextDw == 0u) {
            break;
        }
        xecpOff += nextDw * 4u;
    }

    gXhciCap.nubWinOk = (maxUsedOff <= kXhciWindowBytes) ? 1u : 0u;
    printf("BALDUR UsbHost: xHCI CAP=%08x HCS1=%08x HCS2=%08x HCC1=%08x(AC64=%u CSZ=%u) "
           "DBOFF=%#x RTSOFF=%#x maxOff=%#x nubWin(%#x)=%u\n",
           cap0, hcs1, hcs2, hcc1, hcc1 & 1u, (hcc1 >> 2) & 1u,
           dboff, rtsoff, maxUsedOff, kXhciWindowBytes, gXhciCap.nubWinOk);

    *outMaxPorts = maxPorts;
    *outOpBase = gDwcVa + capLen;
    return true;
}

void dumpPortscLine(const char *prefix, uint32_t portIdx, uint32_t prev, uint32_t cur, bool showDelta)
{
    const uint32_t ccs = (cur >> 0) & 1u;
    const uint32_t ped = (cur >> 1) & 1u;
    const uint32_t oca = (cur >> 3) & 1u;
    const uint32_t pr = (cur >> 4) & 1u;
    const uint32_t pls = (cur >> 5) & 0xfu;
    const uint32_t pp = (cur >> 9) & 1u;
    const uint32_t spd = (cur >> 10) & 0xfu;
    const uint32_t chg = (cur >> 17) & 0x7fu;
    if (showDelta) {
        printf("BALDUR UsbHost: %s port%u(%s) PORTSC=%08x->%08x (CCS=%u PED=%u OCA=%u PR=%u PLS=%u PP=%u SPD=%u CHG=%02x)\n",
               prefix, portIdx + 1u, portProtoTag(portIdx), prev, cur, ccs, ped, oca, pr, pls, pp, spd, chg);
    } else {
        printf("BALDUR UsbHost: %s port%u(%s) PORTSC=%08x (CCS=%u PED=%u OCA=%u PR=%u PLS=%u PP=%u SPD=%u CHG=%02x)\n",
               prefix, portIdx + 1u, portProtoTag(portIdx), cur, ccs, ped, oca, pr, pls, pp, spd, chg);
    }
}

bool isValidRamRange(uint64_t pa, uint64_t len)
{
    if (len == 0ull || pa + len < pa) {
        return false;
    }
    const uint64_t end = pa + len;
    for (const UsbSmmuRamRange &r : kUsbSmmuRamRanges) {
        if (pa >= r.start && end <= r.end) {
            return true;
        }
    }
    return false;
}

bool isValidRamAddr(uint64_t pa)
{
    return isValidRamRange(pa, 1ull);
}

bool peekPhysBytes(uint64_t pa, void *dst, uint32_t len)
{
    if (pa == 0ull || !dst || len == 0u || len > 0x1000u || !isValidRamRange(pa, len)) {
        return false;
    }
    const uint64_t page = pa & ~0xfffull;
    const uint32_t off = (uint32_t)(pa - page);
    if (off + len > 0x1000u) {
        return false;
    }
    if (gTrbPeekPagePa != page || !gTrbPeekVa) {
        OSSafeReleaseNULL(gTrbPeekMap);
        OSSafeReleaseNULL(gTrbPeekMd);
        gTrbPeekPagePa = 0ull;
        gTrbPeekVa = 0;
        IOMemoryDescriptor *md = IOMemoryDescriptor::withAddressRange(
            page, 0x1000u,
            static_cast<IOOptionBits>(kIODirectionIn) | static_cast<IOOptionBits>(kIOMemoryMapperNone),
            TASK_NULL);
        IOMemoryMap *map = md ? md->createMappingInTask(kernel_task, 0, kIOMapAnywhere) : nullptr;
        if (!map) {
            OSSafeReleaseNULL(md);
            return false;
        }
        gTrbPeekMd = md;
        gTrbPeekMap = map;
        gTrbPeekPagePa = page;
        gTrbPeekVa = (uintptr_t)map->getVirtualAddress();
    }
    const volatile uint8_t *src = reinterpret_cast<const volatile uint8_t *>(gTrbPeekVa + off);
    uint8_t *out = static_cast<uint8_t *>(dst);
    for (uint32_t i = 0u; i < len; ++i) {
        out[i] = src[i];
    }
    return true;
}

bool peekPhysTrb(uint64_t pa, uint32_t out[4])
{
    if ((pa & 0xfull) != 0ull) {
        return false;
    }
    return peekPhysBytes(pa, out, 16u);
}

void formatPowerParents(IOService *svc, char *buf, size_t bufLen)
{
    if (!svc || !buf || bufLen == 0u) {
        return;
    }
    buf[0] = '\0';
    OSIterator *pit = svc->getParentIterator(gIOPowerPlane);
    if (!pit) {
        snprintf(buf, bufLen, "none");
        return;
    }
    size_t pos = 0u;
    uint32_t seen = 0u;
    while (OSObject *po = pit->getNextObject()) {
        IORegistryEntry *link = OSDynamicCast(IORegistryEntry, po);
        if (!link) {
            continue;
        }
        IORegistryEntry *par = link->getParentEntry(gIOPowerPlane);
        const char *name = par ? par->getMetaClass()->getClassName() : link->getMetaClass()->getClassName();
        if (!name) {
            name = "?";
        }
        if (pos < bufLen) {
            const int n = snprintf(buf + pos, bufLen - pos, "%s%s", seen ? "," : "", name);
            if (n > 0) {
                pos += (static_cast<size_t>(n) < (bufLen - pos)) ? static_cast<size_t>(n) : (bufLen - pos - 1u);
            }
        }
        ++seen;
    }
    pit->release();
    if (seen == 0u) {
        snprintf(buf, bufLen, "none");
    }
}

void dumpPortPowerStates(const char *tag)
{
    if (!gXhciSvc) {
        return;
    }
    char ctrlPar[96];
    formatPowerParents(gXhciSvc, ctrlPar, sizeof(ctrlPar));
    printf("BALDUR UsbHost: PWR[%s] ctrl=%s pwr=%d pm=%u ppar=%s\n",
           tag ? tag : "?", gXhciSvc->getMetaClass()->getClassName(),
           (int32_t)gXhciSvc->getPowerState(), gXhciSvc->inPlane(gIOPowerPlane) ? 1u : 0u,
           ctrlPar);

    OSIterator *it = gXhciSvc->getClientIterator();
    if (!it) {
        return;
    }
    while (OSObject *obj = it->getNextObject()) {
        IOService *port = OSDynamicCast(IOService, obj);
        if (!port) {
            continue;
        }
        const int32_t pPwr = (int32_t)port->getPowerState();
        const unsigned pPlane = port->inPlane(gIOPowerPlane) ? 1u : 0u;
        char portPar[96];
        formatPowerParents(port, portPar, sizeof(portPar));
        IOService *dev = nullptr;
        if (OSIterator *cit = port->getClientIterator()) {
            while (OSObject *co = cit->getNextObject()) {
                if ((dev = OSDynamicCast(IOService, co))) {
                    break;
                }
            }
            cit->release();
        }
        if (dev) {
            char devPar[96];
            formatPowerParents(dev, devPar, sizeof(devPar));
            printf("BALDUR UsbHost: PWR[%s] %s@%s pwr=%d pm=%u ppar=%s -> %s pwr=%d pm=%u ppar=%s\n",
                   tag ? tag : "?", port->getMetaClass()->getClassName(),
                   port->getLocation() ? port->getLocation() : "?",
                   pPwr, pPlane, portPar, dev->getMetaClass()->getClassName(),
                   (int32_t)dev->getPowerState(), dev->inPlane(gIOPowerPlane) ? 1u : 0u,
                   devPar);
        } else {
            printf("BALDUR UsbHost: PWR[%s] %s@%s pwr=%d pm=%u ppar=%s (no dev)\n",
                   tag ? tag : "?", port->getMetaClass()->getClassName(),
                   port->getLocation() ? port->getLocation() : "?",
                   pPwr, pPlane, portPar);
        }
    }
    it->release();
}

/* Port power-state clamp (default ON; pass baldur-usbhost-pinport=0 to disable):
 * calling public IOService::changePowerStateTo(3) submits an async
 * gIOPMPowerClientDriver=3 request on USB 2.0 / 3.0 XHCI ports stuck in
 * low-power states (1..2) while the controller itself is awake (>= 3). */
uint64_t gLastPinPortMs = 0ull;
uint32_t gPinPortMode = 1u;
uint32_t gLastEnumDevCount = 0u;

void maybePinUsb20PortsOn(uint64_t now)
{
    if (!gPinPortMode || !gXhciSvc) {
        return;
    }
    if (gXhciSvc->getPowerState() < 3ul) {
        return;
    }
    if (gLastPinPortMs != 0ull && (now - gLastPinPortMs) < 500ull) {
        return;
    }
    OSIterator *it = gXhciSvc->getClientIterator();
    if (!it) {
        return;
    }
    while (OSObject *obj = it->getNextObject()) {
        IOService *port = OSDynamicCast(IOService, obj);
        if (!port || !port->inPlane(gIOPowerPlane)) {
            continue;
        }
        const char *cls = port->getMetaClass()->getClassName();
        if (!cls || (strcmp(cls, "AppleUSB20XHCIPort") != 0 &&
                     strcmp(cls, "AppleUSB20XHCITypeCPort") != 0 &&
                     strcmp(cls, "AppleUSB30XHCIPort") != 0 &&
                     strcmp(cls, "AppleUSB30XHCITypeCPort") != 0)) {
            continue;
        }
        const unsigned curPwr = static_cast<unsigned>(port->getPowerState());
        if (curPwr >= 1u && curPwr < 3u) {
            const IOReturn rc = port->changePowerStateTo(3ul);
            gLastPinPortMs = now;
            printf("BALDUR UsbHost: [t=%llums] pin %s@%s changePowerStateTo(3) rc=%#x (pwr=%u->%u)\n",
                   (unsigned long long)now, cls, port->getLocation() ? port->getLocation() : "?",
                   (unsigned)rc, curPwr, static_cast<unsigned>(port->getPowerState()));
        }
    }
    it->release();
}

void logEnumeratedUsbDevices(uint64_t now)
{
    OSDictionary *match = IOService::serviceMatching("IOUSBHostDevice");
    OSIterator *it = match ? IOService::getMatchingServices(match) : nullptr;
    uint32_t count = 0u;
    uint32_t summaryCount = 0u;
    if (it) {
        while (OSObject *obj = it->getNextObject()) {
            IORegistryEntry *e = OSDynamicCast(IORegistryEntry, obj);
            if (!e) {
                continue;
            }
            OSNumber *vid = OSDynamicCast(OSNumber, e->getProperty("idVendor"));
            OSNumber *pid = OSDynamicCast(OSNumber, e->getProperty("idProduct"));
            if (!vid || !pid) {
                continue;
            }
            const uint32_t v = vid->unsigned32BitValue();
            const uint32_t p = pid->unsigned32BitValue();
            if (v == 0u && p == 0u) {
                continue;
            }
            ++count;
            if (count > gLastEnumDevCount && summaryCount < 8u) {
                OSString *prod = OSDynamicCast(OSString, e->getProperty("USB Product Name"));
                OSNumber *cls = OSDynamicCast(OSNumber, e->getProperty("bDeviceClass"));
                printf("BALDUR UsbHost: [t=%llums] ENUMERATED USB #%u %04x:%04x class=%u name=%s\n",
                       (unsigned long long)now, count, v & 0xffffu, p & 0xffffu,
                       cls ? cls->unsigned32BitValue() : 0u,
                       prod ? prod->getCStringNoCopy() : "?");
                ++summaryCount;
            }
        }
        it->release();
    }
    OSSafeReleaseNULL(match);
    if (count != gLastEnumDevCount) {
        if (count > 0u && gLastEnumDevCount == 0u) {
            dumpPortPowerStates("T4-enum");
        }
        if (count < gLastEnumDevCount) {
            printf("BALDUR UsbHost: [t=%llums] ENUMERATED USB count %u -> %u\n",
                   (unsigned long long)now, gLastEnumDevCount, count);
        }
        gLastEnumDevCount = count;
    }
}

void dumpSlot1ContextAndEp0Ring(const char *tag, uintptr_t opBase)
{
    if (!opBase) {
        return;
    }
    const uint64_t dcbaap = rd64LoHi(opBase + kXhciOpDcbaap);
    uint64_t slot1Pa = 0ull;
    if (!peekPhysBytes(dcbaap + 8ull, &slot1Pa, 8u) || slot1Pa == 0ull) {
        printf("BALDUR UsbHost: SLOT1[%s] dcbaap=%#llx slot1Pa=%#llx (unreadable)\n",
               tag ? tag : "?", (unsigned long long)dcbaap, (unsigned long long)slot1Pa);
        return;
    }
    const uint32_t cszStride = (gXhciCap.hcc1 & (1u << 2)) ? 0x40u : 0x20u;
    uint32_t sc[4] = {0u, 0u, 0u, 0u};
    uint32_t ep0[5] = {0u, 0u, 0u, 0u, 0u};
    const bool scOk = peekPhysBytes(slot1Pa, sc, sizeof(sc));
    const bool ep0Ok = peekPhysBytes(slot1Pa + cszStride, ep0, sizeof(ep0));
    const uint64_t ep0DeqFull = (uint64_t)ep0[2] | ((uint64_t)ep0[3] << 32);
    printf("BALDUR UsbHost: SLOT1[%s] ctx=%#llx scOk=%u(st=%u addr=%u rh=%u spd=%u ent=%u) "
           "ep0Ok=%u(st=%u cerr=%u ty=%u mps=%u deq=%#llx dcs=%u)\n",
           tag ? tag : "?", (unsigned long long)slot1Pa,
           scOk ? 1u : 0u, (sc[3] >> 27) & 0x1fu, sc[3] & 0xffu,
           (sc[1] >> 16) & 0xffu, (sc[0] >> 20) & 0xfu, (sc[0] >> 27) & 0x1fu,
           ep0Ok ? 1u : 0u, ep0[0] & 7u, (ep0[1] >> 1) & 3u,
           (ep0[1] >> 3) & 7u, (ep0[1] >> 16) & 0xffffu,
           (unsigned long long)(ep0DeqFull & ~0xfull), (unsigned)(ep0DeqFull & 1u));

    const uint64_t ringBase = gLastEp0RingPa ? gLastEp0RingPa : (ep0DeqFull & ~0xfull);
    if (!ringBase) {
        return;
    }
    for (uint32_t i = 0u; i < 6u; ++i) {
        const uint64_t tpa = ringBase + 16ull * i;
        uint32_t w[4] = {0u, 0u, 0u, 0u};
        if (!peekPhysTrb(tpa, w)) {
            break;
        }
        if ((w[0] | w[1] | w[2] | w[3]) == 0u) {
            continue;
        }
        const uint32_t ty = (w[3] >> 10) & 0x3fu;
        const uint32_t cyc = w[3] & 1u;
        const uint32_t ioc = (w[3] >> 5) & 1u;
        printf("BALDUR UsbHost: EP0TRB[%s] [%u]@%#llx t=%u c=%u ioc=%u w0=%08x w1=%08x w2=%08x w3=%08x\n",
               tag ? tag : "?", i, (unsigned long long)tpa, ty, cyc, ioc, w[0], w[1], w[2], w[3]);
        if (ty == 3u) { /* Data Stage TRB */
            const uint64_t dataPa = (uint64_t)w[0] | ((uint64_t)w[1] << 32);
            const uint32_t xferLen = w[2] & 0x1ffffu;
            uint8_t buf[18];
            memset(buf, 0, sizeof(buf));
            const bool dOk = peekPhysBytes(dataPa, buf, sizeof(buf));
            printf("BALDUR UsbHost: EP0DATA[%s] pa=%#llx len=%u validRam=%u rdOk=%u "
                   "b=%02x%02x%02x%02x%02x%02x%02x%02x\n",
                   tag ? tag : "?", (unsigned long long)dataPa, xferLen,
                   isValidRamAddr(dataPa) ? 1u : 0u, dOk ? 1u : 0u,
                   buf[0], buf[1], buf[2], buf[3], buf[4], buf[5], buf[6], buf[7]);
        }
    }
}

void dumpRecentEventTrbs(const char *tag, uint64_t erdpFull)
{
    const uint64_t erdp = erdpFull & ~0xfull;
    if (erdp == 0ull || !isValidRamAddr(erdp)) {
        return;
    }
    const uint64_t page = erdp & ~0xfffull;
    if (gEvRingPagePa != page || !gEvRingVa) {
        OSSafeReleaseNULL(gEvRingMap);
        OSSafeReleaseNULL(gEvRingMd);
        gEvRingPagePa = 0ull;
        gEvRingVa = 0;
        IOMemoryDescriptor *md = IOMemoryDescriptor::withAddressRange(
            page, 0x1000u,
            static_cast<IOOptionBits>(kIODirectionIn) | static_cast<IOOptionBits>(kIOMemoryMapperNone),
            TASK_NULL);
        IOMemoryMap *map = md ? md->createMappingInTask(kernel_task, 0, kIOMapAnywhere) : nullptr;
        if (!map) {
            OSSafeReleaseNULL(md);
            return;
        }
        gEvRingMd = md;
        gEvRingMap = map;
        gEvRingPagePa = page;
        gEvRingVa = (uintptr_t)map->getVirtualAddress();
    }

    uint64_t start = (erdp >= page + 128ull) ? (erdp - 128ull) : page;
    if (gLastDumpedErdp >= page && gLastDumpedErdp < erdp) {
        start = gLastDumpedErdp;
        if (erdp - start > 128ull) {
            start = erdp - 128ull;
        }
    } else if (gLastDumpedErdp == erdp) {
        return;
    }
    gLastDumpedErdp = erdp;

    for (uint64_t addr = start; addr < erdp; addr += 16ull) {
        const uint32_t off = (uint32_t)(addr - page);
        const volatile uint32_t *trb = reinterpret_cast<const volatile uint32_t *>(gEvRingVa + off);
        const uint32_t w0 = trb[0];
        const uint32_t w1 = trb[1];
        const uint32_t w2 = trb[2];
        const uint32_t w3 = trb[3];
        const uint32_t trbType = (w3 >> 10) & 0x3fu;
        if (trbType == 0u || trbType == 39u) { /* skip empty & periodic MFINDEX Wrap */
            continue;
        }
        const uint32_t cc = (w2 >> 24) & 0xffu;
        const uint32_t len = w2 & 0xffffffu;
        const uint32_t cyc = w3 & 1u;
        const uint32_t epId = (w3 >> 16) & 0x1fu;
        const uint32_t slotId = (w3 >> 24) & 0xffu;
        const uint64_t param = (uint64_t)w0 | ((uint64_t)w1 << 32);
        uint32_t src[4] = {0u, 0u, 0u, 0u};
        if ((trbType == 32u || trbType == 33u) && peekPhysTrb(param, src)) {
            const uint32_t srcType = (src[3] >> 10) & 0x3fu;
            const uint32_t bsr = (src[3] >> 9) & 1u;
            if (trbType == 33u && srcType == 16u && slotId == 1u && cc == 1u) {
                gLastEp0RingPa = ((uint64_t)src[0] | ((uint64_t)src[1] << 32)) & ~0xfull;
            }
            printf("BALDUR UsbHost: EVTRB[%s] @%#llx t=%u cc=%u s=%u ep=%u len=%u p=%#llx src(t=%u bsr=%u w0=%08x w1=%08x w3=%08x)\n",
                   tag ? tag : "?", (unsigned long long)addr, trbType, cc, slotId, epId, len,
                   (unsigned long long)param, srcType, bsr, src[0], src[1], src[3]);
        } else {
            printf("BALDUR UsbHost: EVTRB[%s] @%#llx t=%u cc=%u s=%u ep=%u len=%u cyc=%u p=%#llx ctl=%08x\n",
                   tag ? tag : "?", (unsigned long long)addr, trbType, cc, slotId, epId, len, cyc,
                   (unsigned long long)param, w3);
        }
    }
}

void dumpHostSnapshot(const char *stage, uintptr_t opBase, uint32_t maxPorts)
{
    const uint64_t tMs = nowMs();
    const uint32_t muxCfg = gTlmmVa ? rd32(gTlmmVa + 0x00u) : 0u;
    const uint32_t muxIo = gTlmmVa ? rd32(gTlmmVa + 0x04u) : 0u;

    uint8_t rSt = gRepDiag.st, rEn = gRepDiag.en, rFe5 = gRepDiag.fe5, rFv5 = gRepDiag.fv5;
    uint32_t rMask = gRepDiag.r1Mask;
    if (gRepObsVa) {
        rMask = readRepeaterRegsAt(gRepObsVa, &rSt, &rEn, &rFe5, &rFv5);
    }

    uint32_t cmd = 0u, sts = 0u;
    if (opBase) {
        cmd = rd32(opBase + kXhciOpUsbCmd);
        sts = rd32(opBase + kXhciOpUsbSts);
    }
    const uint32_t smmuFsr = checkSmmuFault(stage, cmd, sts);
    const uint32_t smmuSctlr = gSmmuCbVa ? rd32(gSmmuCbVa + 0x00u) : gSmmuDiag.sctlr;

    printf("BALDUR UsbHost: [SNAP t=%llums %s] portMode=%u active=%u mux=%08x/%08x(in=%u) "
           "rep(apid=%u own=%u r=%#x st=%02x en=%02x fe5=%02x fv5=%02x rdy=%u) "
           "smmu(mode=%s cb=%u sctlr=%#x fsr=%08x faults=%u f0=%08x@%#llx)\n",
           (unsigned long long)tMs, stage ? stage : "?", gPortMode, gActivePort,
           muxCfg, muxIo, muxIo & 1u,
           gRepDiag.apid, gRepDiag.owner, rMask, rSt, rEn, rFe5, rFv5, (rSt & 0x80u) ? 1u : 0u,
           gSmmuDiag.mode, gSmmuDiag.bank, smmuSctlr, smmuFsr, gSmmuDiag.faultCount,
           gSmmuDiag.firstFsr, (unsigned long long)gSmmuDiag.firstFar);

    if (gDwcVa && gQsVa) {
        const uint32_t gsb0 = rd32(gDwcVa + kDwcGsbusCfg0);
        const uint32_t gsb1 = rd32(gDwcVa + kDwcGsbusCfg1);
        const uint32_t gctl = rd32(gDwcVa + kDwcGctl);
        const uint32_t gsts = rd32(gDwcVa + kDwcGsts);
        const uint32_t u2phy = rd32(gDwcVa + kDwcGusb2PhyCfg);
        const uint32_t u3pipe = rd32(gDwcVa + kDwcGusb3PipeCtl);
        const uint32_t guctl = rd32(gDwcVa + kDwcGuctl);
        const uint32_t guctl1 = rd32(gDwcVa + kDwcGuctl1);
        const uint32_t qs08 = rd32(gQsVa + 0x08u);
        const uint32_t qs10 = rd32(gQsVa + 0x10u);
        const uint32_t qs30 = rd32(gQsVa + 0x30u);
        if (gM31Va) {
            printf("BALDUR UsbHost: [SNAP %s] DWC3(GSB=%08x/%08x GCTL=%08x GSTS=%08x U2=%08x U3=%08x GU=%08x GU1=%08x) "
                   "QS[08,10,30]=%08x,%08x,%08x M31[03c,050,054,064,094,0b8,154,15c]=%02x,%02x,%02x,%02x,%02x,%02x,%02x,%02x\n",
                   stage ? stage : "?", gsb0, gsb1, gctl, gsts, u2phy, u3pipe, guctl, guctl1,
                   qs08, qs10, qs30,
                   rd32(gM31Va + 0x03cu) & 0xffu, rd32(gM31Va + 0x050u) & 0xffu,
                   rd32(gM31Va + 0x054u) & 0xffu, rd32(gM31Va + 0x064u) & 0xffu,
                   rd32(gM31Va + 0x094u) & 0xffu, rd32(gM31Va + 0x0b8u) & 0xffu,
                   rd32(gM31Va + 0x154u) & 0xffu, rd32(gM31Va + 0x15cu) & 0xffu);
        } else {
            printf("BALDUR UsbHost: [SNAP %s] DWC3(GSB=%08x/%08x GCTL=%08x GSTS=%08x U2=%08x U3=%08x GU=%08x GU1=%08x) "
                   "QS[08,10,30]=%08x,%08x,%08x M31=unmapped\n",
                   stage ? stage : "?", gsb0, gsb1, gctl, gsts, u2phy, u3pipe, guctl, guctl1,
                   qs08, qs10, qs30);
        }
    }

    if (opBase) {
        const uint32_t pgsz = rd32(opBase + kXhciOpPageSize);
        const uint32_t cfg = rd32(opBase + kXhciOpConfig);
        const uint64_t crcr = rd64LoHi(opBase + kXhciOpCrcr);
        const uint64_t dcbaap = rd64LoHi(opBase + kXhciOpDcbaap);
        uint32_t iman = 0u, imod = 0u, erstsz = 0u;
        uint64_t erstba = 0ull, erdp = 0ull;
        if (baldur_usb::rtsoffInWindow(gXhciCap.rtsoff, kDwc3MapBytes)) {
            const uintptr_t rt = gDwcVa + gXhciCap.rtsoff;
            iman = rd32(rt + kXhciRtIman0);
            imod = rd32(rt + kXhciRtImod0);
            erstsz = rd32(rt + kXhciRtErstsz0);
            erstba = rd64LoHi(rt + kXhciRtErstba0);
            erdp = rd64LoHi(rt + kXhciRtErdp0);
        }
        uint64_t r64 = 0ull, w64 = 0ull, erdpSup = 0ull;
        baldur_xhcihost_mmio64_stats(&r64, &w64, &erdpSup);
        const int32_t pwrState = gXhciSvc ? (int32_t)gXhciSvc->getPowerState() : -1;
        printf("BALDUR UsbHost: [SNAP %s] OP(CMD=%08x STS=%08x PGSZ=%08x CFG=%08x CRCR=%#llx DCBAAP=%#llx)\n",
               stage ? stage : "?", cmd, sts, pgsz, cfg,
               (unsigned long long)crcr, (unsigned long long)dcbaap);
        printf("BALDUR UsbHost: [SNAP %s] RT0(IMAN=%08x IMOD=%08x ERSTSZ=%u ERSTBA=%#llx ERDP=%#llx) "
               "irq(hw=%llu del=%llu/%llu/%llu p=%llu/%llu stray=%llu poll=%u en=%u%u%u reg=%u%u%u/%#x) "
               "mmio64(r=%llu w=%llu sup=%llu) pwr=%d fam=%#x res=%s\n",
               stage ? stage : "?", iman, imod, erstsz, (unsigned long long)erstba, (unsigned long long)erdp,
               (unsigned long long)__atomic_load_n(&gIrq.hwEntries, __ATOMIC_RELAXED),
               (unsigned long long)__atomic_load_n(&gIrq.slots[0].deliveredHw, __ATOMIC_RELAXED),
               (unsigned long long)__atomic_load_n(&gIrq.slots[1].deliveredHw, __ATOMIC_RELAXED),
               (unsigned long long)__atomic_load_n(&gIrq.slots[2].deliveredHw, __ATOMIC_RELAXED),
               (unsigned long long)__atomic_load_n(&gIrq.slots[0].deliveredPoll, __ATOMIC_RELAXED),
               (unsigned long long)__atomic_load_n(&gIrq.slots[1].deliveredPoll, __ATOMIC_RELAXED),
               (unsigned long long)__atomic_load_n(&gIrq.strays, __ATOMIC_RELAXED),
               __atomic_load_n(&gIrq.polled, __ATOMIC_RELAXED),
               gIrq.slots[0].enabled, gIrq.slots[1].enabled, gIrq.slots[2].enabled,
               gIrq.slots[0].regCalls, gIrq.slots[1].regCalls, gIrq.slots[2].regCalls,
               (unsigned)__atomic_load_n(&gIrq.lastRegRc, __ATOMIC_RELAXED),
               (unsigned long long)r64, (unsigned long long)w64, (unsigned long long)erdpSup,
               pwrState, (unsigned)gUsbFamilyRc, gUsbResourcesName);

        const uint32_t count = maxPorts < 16u ? maxPorts : 16u;
        for (uint32_t i = 0u; i < count; ++i) {
            const uint32_t psc = rd32(opBase + kXhciOpPortBase + kXhciOpPortStride * i);
            const uint32_t pmsc = rd32(opBase + kXhciOpPortPmsc + kXhciOpPortStride * i);
            const uint32_t hlpmc = rd32(opBase + kXhciOpPortHlpmc + kXhciOpPortStride * i);
            dumpPortscLine(stage ? stage : "SNAP", i, psc, psc, false);
            printf("BALDUR UsbHost: [SNAP %s] port%u(%s) PMSC=%08x(HLE=%u L1S=%u) HLPMC=%08x\n",
                   stage ? stage : "?", i + 1u, portProtoTag(i), pmsc,
                   (pmsc >> 16) & 1u, pmsc & 7u, hlpmc);
        }
        dumpRecentEventTrbs(stage ? stage : "SNAP", erdp);
    }
}

bool enableUsbGccClocks()
{
    if (!gUsbGccVa) {
        if (!mapMmioRange(kUsbGccPhys, 0x1000u, &gUsbGccMap, &gUsbGccVa)) {
            return false;
        }
    }
    /* Enable all 5 SM8850P (kaanapali) GCC USB30_PRIM branch clocks so
     * DWC3 MMIO accesses are safe even when baldur-usb-cdc=0. */
    static const uint32_t kCbcrs[5] = {0x18u, 0x28u, 0x2cu, 0x90u, 0x94u};
    bool allOn = true;
    for (unsigned c = 0; c < 5u; ++c) {
        const uint32_t v = rd32(gUsbGccVa + kCbcrs[c]);
        if ((v & 1u) == 0u) {
            wr32(gUsbGccVa + kCbcrs[c], v | 1u);
            dsbSy();
        }
        bool ready = false;
        for (unsigned t = 0; t < 200u; ++t) {
            if ((rd32(gUsbGccVa + kCbcrs[c]) & 0x80000000u) == 0u) {
                ready = true;
                break;
            }
            IODelay(10u);
        }
        if (!ready) {
            allOn = false;
        }
    }
    return allOn;
}

void initUsbClocksAndM31Phy(bool forceReset)
{
    (void)enableUsbGccClocks();
    if (!gUsbPhyBcrVa) {
        (void)mapMmioRange(kUsbPhyBcrPhys, 0x1000u, &gUsbPhyBcrMap, &gUsbPhyBcrVa);
    }
    if (!gUsbTcsrVa) {
        (void)mapMmioRange(kUsbTcsrPagePhys, 0x1000u, &gUsbTcsrMap, &gUsbTcsrVa);
    }
    if (!gM31Va) {
        (void)mapMmioRange(kM31PhyPhys, kM31PhyBytes, &gM31Map, &gM31Va);
    }

    /* 2. Enable SM8850P TCSR USB2 refclk (0x01fd505c bit 0) and let it settle. */
    uint32_t tcsr5c = 0u;
    if (gUsbTcsrVa) {
        const uint32_t ref = rd32(gUsbTcsrVa + kUsbTcsrUsb2Off);
        if ((ref & 1u) == 0u) {
            wr32(gUsbTcsrVa + kUsbTcsrUsb2Off, ref | 1u);
            dsbSy();
        }
        tcsr5c = rd32(gUsbTcsrVa + kUsbTcsrUsb2Off);
        IOSleep(2u);
    }

    /* 3. Bring up M31 eUSB2 PHY (0x088e3000) if POR/disabled or forceReset requested. */
    if (!gM31Va) {
        return;
    }
    const uint32_t orig50 = rd32(gM31Va + 0x50u);
    const uint32_t orig54 = rd32(gM31Va + 0x54u);
    const uint32_t orig3c = rd32(gM31Va + 0x3cu);
    const uint32_t origFsel = orig54 & 0x70u;
    const bool needInit = forceReset || ((orig50 & 2u) != 0u) || ((orig54 & 1u) == 0u) || ((orig3c & 1u) == 0u);
    if (!needInit) {
        printf("BALDUR UsbHost: M31 PHY already active (tcsr5c=%#x 50=%#x 54=%#x 3c=%#x)\n",
               tcsr5c, orig50, orig54, orig3c);
        return;
    }

    if (gUsbPhyBcrVa) {
        wr32(gUsbPhyBcrVa + 0u, rd32(gUsbPhyBcrVa + 0u) | 1u);
        dsbSy();
        IODelay(150u);
        wr32(gUsbPhyBcrVa + 0u, rd32(gUsbPhyBcrVa + 0u) & ~1u);
        dsbSy();
        IODelay(50u);
    }

    struct PhyWrite {
        uint32_t off;
        uint32_t mask;
        uint32_t val;
    };
    /* Match M5-verified BaldurUsbCdc M31 eUSB2 PHY init sequence verbatim
     * (fixed FSEL=0x60, no extra 0x1a8/0x1bc writes). */
    const uint32_t fsel = 0x60u;
    const PhyWrite kSeq[] = {
        {0x094u, 0x02u, 0x02u},
        {0x050u, 0x02u, 0x02u},
        {0x054u, 0x01u, 0x01u},
        {0x154u, 0x01u, 0x00u},
        {0x0b8u, 0x01u, 0x01u},
        {0x054u, 0x70u, fsel},
        {0x16cu, 0x0cu, 0x00u},
        {0x17cu, 0x0fu, 0x07u},
        {0x168u, 0x07u, 0x00u},
        {0x15cu, 0x03u, 0x00u},
        {0x064u, 0x08u, 0x08u},
        {0x064u, 0x04u, 0x04u},
        {0x03cu, 0x01u, 0x01u},
        {0x054u, 0x02u, 0x02u},
        {0x054u, 0x04u, 0x00u},
        {0x050u, 0x02u, 0x00u},
        {0x064u, 0x08u, 0x00u},
        {0x094u, 0x02u, 0x00u},
    };
    for (unsigned i = 0; i < sizeof(kSeq) / sizeof(kSeq[0]); ++i) {
        const uint32_t cur = rd32(gM31Va + kSeq[i].off);
        wr32(gM31Va + kSeq[i].off, (cur & ~kSeq[i].mask) | (kSeq[i].val & kSeq[i].mask));
        dsbSy();
    }
    IOSleep(2u);
    printf("BALDUR UsbHost: M31 PHY %s (tcsr5c=%#x origFsel=%#x fsel=%#x 50=%#x->%#x 54=%#x->%#x 3c=%#x->%#x)\n",
           forceReset ? "force-reset" : "init", tcsr5c, origFsel, fsel,
           orig50, rd32(gM31Va + 0x50u), orig54, rd32(gM31Va + 0x54u),
           orig3c, rd32(gM31Va + 0x3cu));
}

bool switchDwc3ToHost(uint32_t *outMaxPorts, uintptr_t *outOpBase)
{
    /* Ensure GCC USB30 clocks, TCSR USB2 refclk, and M31 eUSB2 PHY are active
     * before touching DWC3 (works identically with baldur-usb-cdc=0 or =1). */
    initUsbClocksAndM31Phy(false);

    const uint32_t gsnpsid = rd32(gDwcVa + kDwcGsnpsid);
    const uint32_t ip = gsnpsid >> 16;
    if (ip != 0x5533u && ip != 0x3331u && ip != 0x3332u) {
        gUsbHostStep = "dwc3-id-bad";
        gUsbHostErr = gsnpsid;
        printf("BALDUR UsbHost: unexpected DWC3 GSNPSID=%08x\n", gsnpsid);
        return false;
    }

    printf("BALDUR UsbHost: pre-CSFTRST GSNPSID=%08x GCTL=%08x GSTS=%08x U2=%08x U3=%08x GU=%08x GU1=%08x QS=%08x,%08x,%08x\n",
           gsnpsid, rd32(gDwcVa + kDwcGctl), rd32(gDwcVa + kDwcGsts),
           rd32(gDwcVa + kDwcGusb2PhyCfg), rd32(gDwcVa + kDwcGusb3PipeCtl),
           rd32(gDwcVa + kDwcGuctl), rd32(gDwcVa + kDwcGuctl1),
           rd32(gQsVa + 0x08u), rd32(gQsVa + 0x10u), rd32(gQsVa + 0x30u));

    /* Mask DWC3 device event interrupt during role transition. */
    wr32(gDwcVa + kDwcGevntSiz0, rd32(gDwcVa + kDwcGevntSiz0) | (1u << 31));
    dsbSy();

    /* 1. Clear DCTL.RUN_STOP (bit 31 at 0xc704), wait DSTS.DEVCTRLHLT (bit 22 at 0xc70c) up to 50 ms. */
    uint32_t dctl = rd32(gDwcVa + kDwcDctl) & ~(0xfu << 5);
    if (dctl & (1u << 31)) {
        wr32(gDwcVa + kDwcDctl, dctl & ~(1u << 31));
        dsbSy();
    }
    bool halted = false;
    for (unsigned t = 0; t < 500u; ++t) {
        if (rd32(gDwcVa + kDwcDsts) & (1u << 22)) {
            halted = true;
            break;
        }
        IODelay(100u);
    }
    if (!halted) {
        printf("BALDUR UsbHost: warning DWC3 DSTS.DEVCTRLHLT not set within 50 ms (dsts=%08x)\n",
               rd32(gDwcVa + kDwcDsts));
    }

    /* 2. Clear QSCRATCH device VBUS overrides, wake BOTH USB2 and USB3 PHY
     * interfaces (GUSB3PIPECTL.SUSPHY MUST be 0 during CSFTRST!), and route
     * UTMI clock as PIPE clock in QSCRATCH_GENERAL_CFG (0x08) before
     * CSFTRST/HCRST so SM8850P DWC3 never stalls without QMP PIPE clock. */
    wr32(gQsVa + 0x10u, rd32(gQsVa + 0x10u) & ~((1u << 20) | (1u << 28)));
    dsbSy();
    wr32(gQsVa + 0x30u, rd32(gQsVa + 0x30u) & ~(1u << 24));
    dsbSy();
    wr32(gDwcVa + kDwcGctl, rd32(gDwcVa + kDwcGctl) | (1u << 0));
    wr32(gDwcVa + kDwcGusb2PhyCfg, rd32(gDwcVa + kDwcGusb2PhyCfg) & ~((1u << 6) | (1u << 8)));
    wr32(gDwcVa + kDwcGusb3PipeCtl, rd32(gDwcVa + kDwcGusb3PipeCtl) & ~(1u << 17));
    dsbSy();
    wr32(gQsVa + 0x08u, rd32(gQsVa + 0x08u) | (1u << 8));
    dsbSy();
    IODelay(200u);
    wr32(gQsVa + 0x08u, rd32(gQsVa + 0x08u) | (1u << 0) | (1u << 3));
    dsbSy();
    IODelay(200u);
    wr32(gQsVa + 0x08u, rd32(gQsVa + 0x08u) & ~(1u << 8));
    dsbSy();
    IOSleep(1u);

    /* 3. Pulse DCTL.CSFTRST (bit 30 at 0xc704), wait clear up to 250 ms.
     * On timeout, force-reset M31 eUSB2 PHY + UTMI-as-PIPE clock and retry once
     * so DWC3 never stays permanently wedged if ABL/bootloader left PHY asleep. */
    bool csftrstOk = false;
    for (unsigned attempt = 0; attempt < 2u && !csftrstOk; ++attempt) {
        if (attempt > 0u) {
            printf("BALDUR UsbHost: DCTL.CSFTRST attempt 1 timed out (dctl=%08x); force-resetting M31 PHY and retrying\n",
                   rd32(gDwcVa + kDwcDctl));
            wr32(gDwcVa + kDwcDctl, rd32(gDwcVa + kDwcDctl) & ~((1u << 31) | (1u << 30) | (0xfu << 5)));
            dsbSy();
            IOSleep(2u);
            initUsbClocksAndM31Phy(true);
            wr32(gDwcVa + kDwcGctl, rd32(gDwcVa + kDwcGctl) | (1u << 0));
            wr32(gDwcVa + kDwcGusb2PhyCfg, rd32(gDwcVa + kDwcGusb2PhyCfg) & ~((1u << 6) | (1u << 8)));
            wr32(gDwcVa + kDwcGusb3PipeCtl, rd32(gDwcVa + kDwcGusb3PipeCtl) & ~(1u << 17));
            dsbSy();
            wr32(gQsVa + 0x08u, rd32(gQsVa + 0x08u) | (1u << 8));
            dsbSy();
            IODelay(200u);
            wr32(gQsVa + 0x08u, rd32(gQsVa + 0x08u) | (1u << 0) | (1u << 3));
            dsbSy();
            IODelay(200u);
            wr32(gQsVa + 0x08u, rd32(gQsVa + 0x08u) & ~(1u << 8));
            dsbSy();
            IOSleep(2u);
        }
        dctl = (rd32(gDwcVa + kDwcDctl) & ~((1u << 31) | (0xfu << 5))) | (1u << 30);
        wr32(gDwcVa + kDwcDctl, dctl);
        dsbSy();
        for (unsigned t = 0; t < 250u; ++t) {
            if ((rd32(gDwcVa + kDwcDctl) & (1u << 30)) == 0u) {
                csftrstOk = true;
                break;
            }
            IOSleep(1u);
        }
    }
    if (!csftrstOk) {
        gUsbHostStep = "dwc3-csftrst-to";
        gUsbHostErr = rd32(gDwcVa + kDwcDctl);
        wr32(gDwcVa + kDwcDctl, gUsbHostErr & ~(1u << 30));
        dsbSy();
        printf("BALDUR UsbHost: DCTL.CSFTRST timeout after retry (dctl=%08x)\n", gUsbHostErr);
        dumpHostSnapshot("T1-csftrst-fail", 0, 0);
        return false;
    }
    IOSleep(50u);

    /* 4. Clear GUSB2PHYCFG (0xc200) SUSPHY/ENBLSLPM; clear GUSB3PIPECTL (0xc2c0) SUSPHY. */
    wr32(gDwcVa + kDwcGusb2PhyCfg, rd32(gDwcVa + kDwcGusb2PhyCfg) & ~((1u << 6) | (1u << 8)));
    dsbSy();
    wr32(gDwcVa + kDwcGusb3PipeCtl, rd32(gDwcVa + kDwcGusb3PipeCtl) & ~(1u << 17));
    dsbSy();

    /* 5. Set GCTL (0xc110): PRTCAPDIR=1 (bits 13:12 = 1), DSBLCLKGTNG=1 (bit 0),
     * clear GBLHIBERNATIONEN (bit 1). */
    uint32_t gctl = rd32(gDwcVa + kDwcGctl);
    gctl = (gctl & ~((3u << 12) | (1u << 1))) | (1u << 12) | (1u << 0);
    wr32(gDwcVa + kDwcGctl, gctl);
    dsbSy();

    /* 6. Configure GUCTL (0xc12c) HSTINAUTORETRY (bit 14, default OFF so IN errors
     * surface real xHCI completion codes instead of wedging EP0/Stop-EP -> HCE);
     * set GUCTL1 (0xc11c) RESUME_OPMODE_HS_HOST (bit 10). */
    gAutoRetry = 0u;
    (void)PE_parse_boot_argn("baldur-usbhost-autoretry", &gAutoRetry, sizeof(gAutoRetry));
    uint32_t guctl = rd32(gDwcVa + kDwcGuctl);
    if (gAutoRetry) {
        guctl |= (1u << 14);
    } else {
        guctl &= ~(1u << 14);
    }
    wr32(gDwcVa + kDwcGuctl, guctl);
    dsbSy();
    wr32(gDwcVa + kDwcGuctl1, rd32(gDwcVa + kDwcGuctl1) | (1u << 10));
    dsbSy();

    bool curmodHost = false;
    for (unsigned t = 0; t < 500u; ++t) {
        if ((rd32(gDwcVa + kDwcGsts) & 3u) == 1u) {
            curmodHost = true;
            break;
        }
        IODelay(100u);
    }
    if (!curmodHost) {
        gUsbHostStep = "dwc3-curmod-to";
        gUsbHostErr = rd32(gDwcVa + kDwcGsts);
        printf("BALDUR UsbHost: GSTS.CURMOD!=Host timeout (gsts=%08x gctl=%08x); stopping host switch\n",
               gUsbHostErr, rd32(gDwcVa + kDwcGctl));
        dumpHostSnapshot("T1-curmod-fail", 0, 0);
        return false;
    }

    /* 7. Parse xHCI CAP/xECP, wait CNR==0, halt xHCI, and run HCRST. */
    uint32_t maxPorts = 0u;
    uintptr_t op = 0u;
    if (!parseXhciCapabilities(&maxPorts, &op)) {
        gUsbHostStep = "xhci-cap-bad";
        gUsbHostErr = rd32(gDwcVa + 0x00u);
        dumpHostSnapshot("T1-cap-fail", 0, 0);
        return false;
    }

    dumpHostSnapshot("T1-host", op, maxPorts);

    bool cnrClear = false;
    for (unsigned t = 0; t < 500u; ++t) {
        if ((rd32(op + kXhciOpUsbSts) & (1u << 11)) == 0u) {
            cnrClear = true;
            break;
        }
        IOSleep(1u);
    }
    if (!cnrClear) {
        gUsbHostStep = "xhci-cnr-to";
        gUsbHostErr = rd32(op + kXhciOpUsbSts);
        printf("BALDUR UsbHost: xHCI initial CNR timeout (cmd=%08x sts=%08x); stopping host switch\n",
               rd32(op + kXhciOpUsbCmd), gUsbHostErr);
        dumpHostSnapshot("T1-cnr-fail", op, maxPorts);
        return false;
    }

    if ((rd32(op + kXhciOpUsbSts) & 1u) == 0u) {
        wr32(op + kXhciOpUsbCmd, rd32(op + kXhciOpUsbCmd) & ~((1u << 0) | (1u << 2)));
        dsbSy();
        bool xhciHalted = false;
        for (unsigned t = 0; t < 100u; ++t) {
            if (rd32(op + kXhciOpUsbSts) & 1u) {
                xhciHalted = true;
                break;
            }
            IOSleep(1u);
        }
        if (!xhciHalted) {
            gUsbHostStep = "xhci-halt-to";
            gUsbHostErr = rd32(op + kXhciOpUsbSts);
            printf("BALDUR UsbHost: xHCI halt timeout (usbsts=%08x)\n", gUsbHostErr);
            dumpHostSnapshot("T1-halt-fail", op, maxPorts);
            return false;
        }
    }

    wr32(op + kXhciOpUsbCmd, (rd32(op + kXhciOpUsbCmd) & ~((1u << 0) | (1u << 2))) | (1u << 1));
    dsbSy();
    IOSleep(1u);

    bool hcrstDone = false;
    for (unsigned t = 0; t < 1000u; ++t) {
        const uint32_t cmd = rd32(op + kXhciOpUsbCmd);
        const uint32_t sts = rd32(op + kXhciOpUsbSts);
        if ((cmd & (1u << 1)) == 0u && (sts & (1u << 11)) == 0u) {
            hcrstDone = true;
            break;
        }
        IOSleep(1u);
    }
    if (!hcrstDone) {
        gUsbHostStep = "xhci-hcrst-to";
        gUsbHostErr = rd32(op + kXhciOpUsbSts);
        printf("BALDUR UsbHost: xHCI HCRST/CNR timeout (cmd=%08x sts=%08x)\n",
               rd32(op + kXhciOpUsbCmd), gUsbHostErr);
        dumpHostSnapshot("T2-hcrst-fail", op, maxPorts);
        return false;
    }

    gUsbHostPorts = maxPorts;
    gUsbHostPortsc0 = rd32(op + kXhciOpPortBase);
    printf("BALDUR UsbHost: DWC3 host switch OK (gsnpsid=%08x gsts=%08x cap=%#x ports=%u hch=%u portsc0=%08x)\n",
           gsnpsid, rd32(gDwcVa + kDwcGsts), gXhciCap.capLen, maxPorts,
           rd32(op + kXhciOpUsbSts) & 1u, gUsbHostPortsc0);
    dumpHostSnapshot("T2-hcrst", op, maxPorts);
    *outMaxPorts = maxPorts;
    *outOpBase = op;
    return true;
}

void ensureUsbHostStackLoaded(void)
{
    const OSReturn rc = OSKextLoadKextWithIdentifier("com.apple.iokit.IOUSBHostFamily");
    gUsbFamilyRc = rc;
    IOService *resources = nullptr;
    const char *const names[2] = {"AppleUSBHostResources", "AppleUSBHostResourcesTypeC"};
    for (unsigned i = 0; i < 2u && !resources; ++i) {
        OSDictionary *match = IOService::serviceMatching(names[i]);
        if (match) {
            resources = IOService::waitForMatchingService(match, 2ull * kSecondScale);
            match->release();
        }
    }
    const char *cls = resources ? resources->getMetaClass()->getClassName() : "none";
    strlcpy(gUsbResourcesName, cls, sizeof(gUsbResourcesName));
    printf("BALDUR UsbHost: IOUSBHostFamily load=%#x resources=%s\n",
           rc, resources ? cls : "none (non-fatal)");
    OSSafeReleaseNULL(resources);
}

void resetMfindexTimeout(void);

/* Read-only host/port/SMMU/mmio64 monitor (runs in ALL port modes 0/1/2).
 * Only toggles TLMM GPIO 30 when gPortMode == 2 (auto-scan). */
void runPortWatchLoop(uintptr_t opBase, uint32_t maxPorts)
{
    if (!gPortWatchStop.enterMonitor()) {
        return;
    }

    const uint32_t count = maxPorts < 16u ? maxPorts : 16u;
    const uint64_t startMs = nowMs();
    uint32_t prevPortsc[16];
    for (uint32_t i = 0u; i < count; ++i) {
        prevPortsc[i] = rd32(opBase + kXhciOpPortBase + kXhciOpPortStride * i);
    }
    if (count > 0u) {
        gUsbHostPortsc0 = prevPortsc[0];
    }

    uint32_t prevCmd = rd32(opBase + kXhciOpUsbCmd);
    uint32_t prevStsFiltered = rd32(opBase + kXhciOpUsbSts) & ~(1u << 3); /* ignore noisy EINT toggle */
    uint32_t prevMuxCfg = gTlmmVa ? rd32(gTlmmVa + 0x00u) : 0u;
    uint32_t prevMuxIo = gTlmmVa ? rd32(gTlmmVa + 0x04u) : 0u;
    uint32_t prevPolled = __atomic_load_n(&gIrq.polled, __ATOMIC_RELAXED);

    static const uint64_t kCheckpointsMs[4] = {100ull, 1000ull, 5000ull, 15000ull};
    static const char *const kCheckpointTags[4] = {"T3+0.1s", "T3+1s", "T3+5s", "T3+15s"};
    uint32_t nextCp = 0u;

    bool everConnected = false;
    bool prevAnyConnected = false;
    bool loggedFirstAutoSwitch = false;
    uint64_t lastConnectedMs = startMs;
    uint64_t lastAutoCheckMs = startMs;
    uint64_t fastUntilMs = 0ull;
    uint64_t lastEnumPollMs = startMs;

    gPinPortMode = 1u;
    (void)PE_parse_boot_argn("baldur-usbhost-pinport", &gPinPortMode, sizeof(gPinPortMode));

    uint32_t usbDbgArg = 0u;
    (void)PE_parse_boot_argn("baldur-usbhost-dbg", &usbDbgArg, sizeof(usbDbgArg));
    uint32_t watchVerbose = (usbDbgArg != 0u) ? 1u : 0u;
    (void)PE_parse_boot_argn("baldur-usbhost-watch", &watchVerbose, sizeof(watchVerbose));
    baldur_xhcihost_set_trace(watchVerbose != 0u);

    printf("BALDUR UsbHost: port watch active (mode=%u %s, ports=%u, pinport=%u, watch=%u)\n",
           gPortMode, (gPortMode == 2u) ? "auto-mux" : "fixed-port", count, gPinPortMode, watchVerbose);
    if (watchVerbose != 0u) {
        dumpPortPowerStates("T3-started");
    }

    while (!gPortWatchStop.isStopRequested()) {
        const uint64_t preNow = nowMs();
        const uint32_t sleepMs = (watchVerbose != 0u) ? ((preNow < fastUntilMs) ? 2u : 50u) : 500u;
        uint32_t remaining = sleepMs;
        while (remaining > 0u && !gPortWatchStop.isStopRequested()) {
            const uint32_t step = (remaining > 50u) ? 50u : remaining;
            IOSleep(step);
            remaining -= step;
        }
        if (gPortWatchStop.isStopRequested()) {
            break;
        }
        const uint64_t now = nowMs();
        maybePinUsb20PortsOn(now);
        if (watchVerbose != 0u && (now - lastEnumPollMs) >= 500ull) {
            lastEnumPollMs = now;
            logEnumeratedUsbDevices(now);
        }
        const uint32_t usbcmd = rd32(opBase + kXhciOpUsbCmd);
        const uint32_t usbsts = rd32(opBase + kXhciOpUsbSts);
        const uint32_t stsFiltered = usbsts & ~(1u << 3);
        const uint32_t muxCfg = gTlmmVa ? rd32(gTlmmVa + 0x00u) : 0u;
        const uint32_t muxIo = gTlmmVa ? rd32(gTlmmVa + 0x04u) : 0u;
        const uint32_t curPolled = __atomic_load_n(&gIrq.polled, __ATOMIC_RELAXED);

        (void)checkSmmuFault("watch", usbcmd, usbsts);

        bool anyConnected = false;
        bool anyPortChanged = false;
        bool ccsEdge = false;
        bool u3Edge = false;
        for (uint32_t i = 0u; i < count; ++i) {
            const uint32_t psc = rd32(opBase + kXhciOpPortBase + kXhciOpPortStride * i);
            if (i == 0u) {
                gUsbHostPortsc0 = psc;
            }
            if ((psc & 1u) != 0u) {
                anyConnected = true;
            }
            if (psc != prevPortsc[i]) {
                if (((psc ^ prevPortsc[i]) & 1u) != 0u) {
                    ccsEdge = true;
                }
                const uint32_t prevPls = (prevPortsc[i] >> 5) & 0xfu;
                const uint32_t curPls = (psc >> 5) & 0xfu;
                if (watchVerbose != 0u && ((psc & (1u << 4)) != 0u || ((psc & (1u << 1)) != 0u && curPls == 0u))) {
                    fastUntilMs = now + 300ull;
                }
                if (i == 0u && (psc & (1u << 1)) != 0u && curPls == 3u && prevPls != 3u) {
                    u3Edge = true;
                }
                if (watchVerbose != 0u) {
                    char tag[40];
                    snprintf(tag, sizeof(tag), "[T4 t=%llums]", (unsigned long long)now);
                    dumpPortscLine(tag, i, prevPortsc[i], psc, true);
                }
                prevPortsc[i] = psc;
                anyPortChanged = true;
            }
        }

        const bool hceEdge = ((usbsts & (1u << 12)) != 0u) && ((prevStsFiltered & (1u << 12)) == 0u);
        uint32_t iman = 0u;
        uint64_t erdp = 0ull;
        if (baldur_usb::rtsoffInWindow(gXhciCap.rtsoff, kDwc3MapBytes)) {
            const uintptr_t rt = gDwcVa + gXhciCap.rtsoff;
            iman = rd32(rt + kXhciRtIman0);
            erdp = rd64LoHi(rt + kXhciRtErdp0);
        }

        const bool ctrlChanged = (usbcmd != prevCmd) || (stsFiltered != prevStsFiltered) ||
                                 (muxCfg != prevMuxCfg) || (muxIo != prevMuxIo) ||
                                 (curPolled != prevPolled);
        if (anyPortChanged || ctrlChanged) {
            if (watchVerbose != 0u || hceEdge) {
                printf("BALDUR UsbHost: [T4 t=%llums] cmd=%08x sts=%08x cfg=%08x iman=%08x erdp=%#llx "
                       "mux=%08x/%08x(in=%u) irq(hw=%llu del=%llu/%llu p=%llu/%llu poll=%u)\n",
                       (unsigned long long)now, usbcmd, usbsts, rd32(opBase + kXhciOpConfig),
                       iman, (unsigned long long)erdp, muxCfg, muxIo, muxIo & 1u,
                       (unsigned long long)__atomic_load_n(&gIrq.hwEntries, __ATOMIC_RELAXED),
                       (unsigned long long)__atomic_load_n(&gIrq.slots[0].deliveredHw, __ATOMIC_RELAXED),
                       (unsigned long long)__atomic_load_n(&gIrq.slots[1].deliveredHw, __ATOMIC_RELAXED),
                       (unsigned long long)__atomic_load_n(&gIrq.slots[0].deliveredPoll, __ATOMIC_RELAXED),
                       (unsigned long long)__atomic_load_n(&gIrq.slots[1].deliveredPoll, __ATOMIC_RELAXED),
                       curPolled);
            }
            prevCmd = usbcmd;
            prevStsFiltered = stsFiltered;
            prevMuxCfg = muxCfg;
            prevMuxIo = muxIo;
            prevPolled = curPolled;
        }

        if (watchVerbose != 0u) {
            dumpRecentEventTrbs("watch", erdp);

            if (u3Edge) {
                dumpPortPowerStates("T4-U3");
                dumpSlot1ContextAndEp0Ring("T4-U3", opBase);
            }

            if (ccsEdge) {
                dumpPortPowerStates("T4-ccs-edge");
                dumpHostSnapshot("T4-ccs-edge", opBase, count);
            } else if (hceEdge) {
                dumpPortPowerStates("T4-HCE");
                dumpSlot1ContextAndEp0Ring("T4-HCE", opBase);
                dumpHostSnapshot("T4-HCE", opBase, count);
            }

            (void)baldur_xhcihost_dump_mmio64("watch", 16u, 8u);

            if (nextCp < 4u && (now - startMs) >= kCheckpointsMs[nextCp]) {
                dumpPortPowerStates(kCheckpointTags[nextCp]);
                dumpHostSnapshot(kCheckpointTags[nextCp], opBase, count);
                (void)baldur_xhcihost_dump_mmio64(kCheckpointTags[nextCp], 24u, 12u);
                ++nextCp;
            }
        } else if (hceEdge) {
            dumpHostSnapshot("T4-HCE", opBase, count);
        }

        if (anyConnected != prevAnyConnected) {
            if (anyConnected) {
                printf("BALDUR UsbHost: [t=%llums] USB device connected on port %u (%s, silent_mux_switches=%llu)\n",
                       (unsigned long long)now, gActivePort,
                       gActivePort ? "short-edge side USB2" : "long-edge bottom USB3+DP+HS",
                       (unsigned long long)__atomic_load_n(&gAutoMuxSilentSwitches, __ATOMIC_RELAXED));
            }
            prevAnyConnected = anyConnected;
        }

        if (anyConnected) {
            everConnected = true;
            lastConnectedMs = now;
        }

        const bool ctrlAsleep = gXhciSvc && (gXhciSvc->getPowerState() < 3ul);
        const bool sleepHeld = (&wuji_sleep_hold != nullptr) &&
                               (__atomic_load_n(&wuji_sleep_hold, __ATOMIC_ACQUIRE) != 0u);
        if (ctrlAsleep || sleepHeld) {
            if (everConnected) {
                lastConnectedMs = now;
            }
        } else if (gPortMode == 2u && (now - lastAutoCheckMs) >= 4000ull) {
            lastAutoCheckMs = now;
            if (!anyConnected && (!everConnected || (now - lastConnectedMs) > 20000ull)) {
                const uint32_t nextPort = gActivePort ? 0u : 1u;
                const bool logSwitch = (watchVerbose != 0u) || !loggedFirstAutoSwitch || everConnected;
                selectUsbPort(nextPort, logSwitch);
                if (logSwitch) {
                    loggedFirstAutoSwitch = true;
                }
                everConnected = false;
            }
        }
    }
    gPortWatchStop.finishMonitorAndResetIfStopped([]() { resetMfindexTimeout(); });
}

void setMfindexTimeout(void)
{
    const bool wasActive = gMfindexTimeout.isActive();
    const int err = gMfindexTimeout.apply(
        kDwc3Phys, gXhciCap.rtsoff, kXhciWindowBytes,
        [](uint64_t pa, size_t len, uint32_t readUs, uint32_t writeUs) -> int {
            return ml_io_increase_timeouts_phys(pa, len, readUs, writeUs);
        });
    if (err != 0) {
        printf("BALDUR UsbHost: MFINDEX read timeout registration failed (%d)\n", err);
    } else if (!wasActive && gMfindexTimeout.isActive()) {
        printf("BALDUR UsbHost: MFINDEX read timeout %u us at %#llx\n",
               baldur_usb::kXhciMfindexReadUs,
               (unsigned long long)(kDwc3Phys + baldur_usb::kXhciMfindexOffset));
    }
}

void resetMfindexTimeout(void)
{
    const int err = gMfindexTimeout.reset(
        kDwc3Phys,
        [](uint64_t pa, size_t len) -> int {
            return ml_io_reset_timeouts_phys(pa, len);
        });
    if (err != 0) {
        printf("BALDUR UsbHost: MFINDEX read timeout removal failed (%d)\n", err);
    }
}

}  // namespace

class BaldurUsbHostNub : public IOService {
    OSDeclareDefaultStructors(BaldurUsbHostNub)

public:
    void stop(IOService *provider) override;
    IOReturn getInterruptType(int source, int *interruptType) override;
    IOReturn registerInterrupt(int source, OSObject *target, IOInterruptAction handler, void *refCon) override;
    IOReturn unregisterInterrupt(int source) override;
    IOReturn enableInterrupt(int source) override;
    IOReturn disableInterrupt(int source) override;
};
OSDefineMetaClassAndStructors(BaldurUsbHostNub, IOService)

void BaldurUsbHostNub::stop(IOService *provider)
{
    const bool stopped = gPortWatchStop.stopAndResetIfIdle(
        100u,
        []() { IOSleep(10); },
        []() { resetMfindexTimeout(); });
    if (!stopped) {
        printf("BALDUR UsbHost: port watch loop did not exit within 1000ms; "
               "deferring MFINDEX timeout reset to monitor exit\n");
    }
    IOService::stop(provider);
}

IOReturn BaldurUsbHostNub::getInterruptType(int source, int *interruptType)
{
    if (source < 0 || source >= (int)kNumIrqSources || !interruptType) {
        return kIOReturnNoInterrupt;
    }
    *interruptType = kIOInterruptTypeLevel;
    return kIOReturnSuccess;
}

IOReturn BaldurUsbHostNub::registerInterrupt(
    int source, OSObject *target, IOInterruptAction handler, void *refCon)
{
    if (source < 0 || source >= (int)kNumIrqSources || !handler || !gIrq.lock) {
        __atomic_store_n(&gIrq.lastRegRc, (int32_t)kIOReturnNoInterrupt, __ATOMIC_RELAXED);
        return kIOReturnNoInterrupt;
    }
    const uint32_t s = (uint32_t)source;

    if (!__atomic_exchange_n(&gIrq.hwTried, 1u, __ATOMIC_ACQ_REL)) {
        /* Default to safe 1ms 3-slot polled mode (proven freeze-free on SM8850P);
         * GIC SPI 133 hardware IRQ remains opt-in via baldur-usbhost-irq=1. */
        uint32_t wantHwIrq = 0u;
        (void)PE_parse_boot_argn("baldur-usbhost-irq", &wantHwIrq, sizeof(wantHwIrq));
        if (wantHwIrq && armcpu_spi_attach && armcpu_spi_mask) {
            uint64_t winTicks = 0ull;
            nanoseconds_to_absolutetime(100ull * 1000000ull, &winTicks);
            {
                const IOInterruptState st = IOSimpleLockLockDisableInterrupt(gIrq.lock);
                gIrq.stormWindowTicks = winTicks;
                gIrq.stormWindowStart = mach_absolute_time();
                gIrq.stormCount = 0u;
                gIrq.consecNoWork = 0u;
                IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st);
            }
            uint32_t rb = 0u;
            uint64_t router = 0ull;
            const IOReturn rc = armcpu_spi_attach(kDwc3GicIntid, false, xhciPrimaryIrq, nullptr, &rb, &router);
            if (rc == kIOReturnSuccess) {
                const IOInterruptState st = IOSimpleLockLockDisableInterrupt(gIrq.lock);
                (void)armcpu_spi_mask(kDwc3GicIntid, true);
                gIrq.hwAttached = 1u;
                gIrq.hwMasked = 1u;
                gIrq.polled = 0u;
                IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st);
                printf("BALDUR UsbHost: GIC SPI 133 (INTID %u, level, 3 sources) attached rb=%#x router=%#llx\n",
                       kDwc3GicIntid, rb, (unsigned long long)router);
            } else {
                const IOInterruptState st = IOSimpleLockLockDisableInterrupt(gIrq.lock);
                gIrq.polled = 1u;
                IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st);
                printf("BALDUR UsbHost: GIC SPI 133 attach rc=%#x; using 1ms polled IRQ\n", (unsigned)rc);
            }
        } else {
            const IOInterruptState st = IOSimpleLockLockDisableInterrupt(gIrq.lock);
            gIrq.polled = 1u;
            IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st);
        }
    }

    const bool pollOk = ensurePollThreadStarted();
    const IOInterruptState st = IOSimpleLockLockDisableInterrupt(gIrq.lock);
    IrqSlot &sl = gIrq.slots[s];
    ++sl.regCalls;
    if (gIrq.closed) {
        gIrq.lastRegRc = (int32_t)kIOReturnNotReady;
        IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st);
        return kIOReturnNotReady;
    }
    if (gIrq.polled && !pollOk) {
        gIrq.lastRegRc = (int32_t)kIOReturnNoResources;
        IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st);
        return kIOReturnNoResources;
    }
    if (sl.registered || sl.closing || sl.inFlight != 0u) {
        const IOReturn rc = (sl.closing || sl.inFlight != 0u) ? kIOReturnBusy : kIOReturnNoResources;
        gIrq.lastRegRc = (int32_t)rc;
        IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st);
        return rc;
    }
    sl.action = handler;
    sl.target = target;
    sl.refCon = refCon;
    sl.nub = this;
    sl.registered = 1u;
    sl.enabled = 0u;
    sl.closing = 0u;
    sl.dispatching = 0u;
    sl.workloopPending = 0u;
    recomputeGicMaskLocked();
    gIrq.lastRegRc = (int32_t)kIOReturnSuccess;
    IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st);
    return kIOReturnSuccess;
}

IOReturn BaldurUsbHostNub::unregisterInterrupt(int source)
{
    if (source < 0 || source >= (int)kNumIrqSources || !gIrq.lock) {
        return kIOReturnNoInterrupt;
    }
    const uint32_t s = (uint32_t)source;
    {
        const IOInterruptState st = IOSimpleLockLockDisableInterrupt(gIrq.lock);
        IrqSlot &sl = gIrq.slots[s];
        if (!sl.registered || sl.nub != this) {
            IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st);
            return kIOReturnSuccess;
        }
        sl.closing = 1u;
        sl.enabled = 0u;
        sl.workloopPending = 0u;
        recomputeGicMaskLocked();
        IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st);
    }

    bool idle = false;
    for (unsigned i = 0u; i < 5000u; ++i) {
        const IOInterruptState st = IOSimpleLockLockDisableInterrupt(gIrq.lock);
        idle = (gIrq.slots[s].inFlight == 0u);
        if (idle) {
            IrqSlot &sl = gIrq.slots[s];
            sl.action = nullptr;
            sl.target = nullptr;
            sl.refCon = nullptr;
            sl.nub = nullptr;
            sl.registered = 0u;
            sl.closing = 0u;
            ++sl.generation;
            recomputeGicMaskLocked();
        }
        IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st);
        if (idle) {
            break;
        }
        IOSleep(1u);
    }
    return idle ? kIOReturnSuccess : kIOReturnBusy;
}

IOReturn BaldurUsbHostNub::enableInterrupt(int source)
{
    if (source < 0 || source >= (int)kNumIrqSources || !gIrq.lock) {
        __atomic_store_n(&gIrq.lastEnRc, (int32_t)kIOReturnNoInterrupt, __ATOMIC_RELAXED);
        return kIOReturnNoInterrupt;
    }
    const uint32_t s = (uint32_t)source;
    bool wakePoll = false;
    IOReturn rc = kIOReturnSuccess;
    {
        const IOInterruptState st = IOSimpleLockLockDisableInterrupt(gIrq.lock);
        IrqSlot &sl = gIrq.slots[s];
        ++sl.enCalls;
        if (gIrq.closed || !sl.registered || sl.closing || sl.nub != this) {
            rc = sl.registered ? kIOReturnNotReady : kIOReturnNoInterrupt;
            gIrq.lastEnRc = (int32_t)rc;
            IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st);
            return rc;
        }
        sl.enabled = 1u;
        sl.workloopPending = 0u;
        ++gIrq.wakeSeq;
        recomputeGicMaskLocked();
        wakePoll = (gIrq.polled != 0u);
        gIrq.lastEnRc = (int32_t)kIOReturnSuccess;
        IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st);
    }
    if (wakePoll) {
        thread_wakeup((event_t)&gIrqWaitToken);
    }
    return kIOReturnSuccess;
}

IOReturn BaldurUsbHostNub::disableInterrupt(int source)
{
    if (source < 0 || source >= (int)kNumIrqSources || !gIrq.lock) {
        return kIOReturnNoInterrupt;
    }
    const uint32_t s = (uint32_t)source;
    const IOInterruptState st = IOSimpleLockLockDisableInterrupt(gIrq.lock);
    IrqSlot &sl = gIrq.slots[s];
    ++sl.disCalls;
    if (!sl.registered || sl.nub != this) {
        IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st);
        return kIOReturnSuccess;
    }
    sl.enabled = 0u;
    if (sl.dispatching) {
        sl.workloopPending = 1u;
    }
    recomputeGicMaskLocked();
    IOSimpleLockUnlockEnableInterrupt(gIrq.lock, st);
    return kIOReturnSuccess;
}

namespace {

void usbHostWorker(void *, wait_result_t)
{
    uint32_t delaySec = 8u;
    if (PE_parse_boot_argn("baldur-usbhost-delay", &delaySec, sizeof(delaySec))) {
        if (delaySec > 600u) {
            delaySec = 600u;
        }
    }
    gUsbHostStep = "delay";
    if (delaySec > 0u) {
        IOSleep(delaySec * 1000u);
    }

    /* Smart coexistence (baldur-usbhost=1): while a PC host is actively attached
     * to BaldurUsbCdc (live logs + remote EDL/reboot console), hold off taking
     * over DWC3 until the PC is unplugged (2 consecutive idle polls) or the
     * user sends the 'host' command over CDC. baldur-usbhost=2 forces immediate
     * takeover regardless of CDC state. */
    if (gUsbHostMode == 1u && baldur_usb_cdc_ready && baldur_usb_cdc_ready() &&
        baldur_usb_cdc_pc_connected) {
        unsigned detachedStreak = 0u;
        for (;;) {
            if (baldur_usb_cdc_host_requested && baldur_usb_cdc_host_requested()) {
                printf("BALDUR UsbHost: CDC 'host' command received, starting host takeover\n");
                break;
            }
            if (baldur_usb_cdc_pc_connected()) {
                gUsbHostStep = "cdc-held";
                detachedStreak = 0u;
            } else {
                ++detachedStreak;
                if (detachedStreak >= 2u) {
                    printf("BALDUR UsbHost: no PC CDC host attached, switching DWC3 to xHCI Host\n");
                    break;
                }
            }
            IOSleep(1000u);
        }
    }

    gUsbHostStep = "wait-platform";
    IOService *platform = IOService::getPlatform();
    for (unsigned tries = 0; !platform && tries < 50u; ++tries) {
        IOSleep(100u);
        platform = IOService::getPlatform();
    }
    if (!platform) {
        gUsbHostStep = "no-platform";
        printf("BALDUR UsbHost: IOPlatformExpert unavailable\n");
        thread_terminate(current_thread());
        return;
    }

    /* (a) Register the 3 missing macOS 27.3 USB HID IOCatalogue personalities. */
    gUsbHostStep = "hid-cat";
    registerUsbHidPersonalities();

    /* (b) Enable GCC USB30 clocks, map DWC3 + QSCRATCH + TLMM early, and halt
     * any inherited ABL/CDC device-mode DMA BEFORE reprogramming APPS SMMU. */
    gUsbHostStep = "gcc-clocks";
    if (!enableUsbGccClocks()) {
        gUsbHostStep = "gcc-clk-fail";
        printf("BALDUR UsbHost: GCC USB30 clocks failed to enable\n");
        thread_terminate(current_thread());
        return;
    }
    gUsbHostStep = "mmio-map";
    if (!mapMmioRange(kDwc3Phys, kDwc3MapBytes, &gDwcMap, &gDwcVa) ||
        !mapMmioRange(kQscratchPhys, 0x100u, &gQsMap, &gQsVa) ||
        !mapMmioRange(kTlmmBasePhys + (uint64_t)kUsbMuxGpio * 0x1000ull, 0x1000u, &gTlmmMap, &gTlmmVa)) {
        gUsbHostStep = "mmio-fail";
        printf("BALDUR UsbHost: MMIO map failed\n");
        thread_terminate(current_thread());
        return;
    }
    if (!mapMmioRange(kM31PhyPhys, kM31PhyBytes, &gM31Map, &gM31Va)) {
        printf("BALDUR UsbHost: M31 PHY MMIO map failed (diag only, continuing)\n");
    }

    gUsbHostStep = "smmu-setup";
    if (baldur_usb_cdc_quiesce) {
        baldur_usb_cdc_quiesce();
    }
    /* If BaldurUsbCdc was disabled (baldur-usb-cdc=0), halt inherited ABL
     * device-mode DMA before replacing the SMMU page tables. */
    {
        const uint32_t gctlPre = rd32(gDwcVa + kDwcGctl);
        if (((gctlPre >> 12) & 3u) == 2u) {
            wr32(gDwcVa + kDwcGevntSiz0, rd32(gDwcVa + kDwcGevntSiz0) | (1u << 31));
            const uint32_t dctlPre = rd32(gDwcVa + kDwcDctl) & ~(0xfu << 5);
            if (dctlPre & (1u << 31)) {
                wr32(gDwcVa + kDwcDctl, dctlPre & ~(1u << 31));
                dsbSy();
            }
            bool preHalt = false;
            for (unsigned t = 0; t < 500u; ++t) {
                if (rd32(gDwcVa + kDwcDsts) & (1u << 22)) {
                    preHalt = true;
                    break;
                }
                IODelay(100u);
            }
            printf("BALDUR UsbHost: pre-SMMU device halt=%d dsts=%08x dctl=%08x\n",
                   preHalt ? 1 : 0, rd32(gDwcVa + kDwcDsts), rd32(gDwcVa + kDwcDctl));
            if (!preHalt) {
                gUsbHostStep = "pre-halt-fail";
                gUsbHostErr = rd32(gDwcVa + kDwcDsts);
                printf("BALDUR UsbHost: aborting SMMU reprogram because DWC3 device did not halt\n");
                thread_terminate(current_thread());
                return;
            }
        }
    }
    uint32_t smmuMode = 2u;
    (void)PE_parse_boot_argn("baldur-usbhost-smmu", &smmuMode, sizeof(smmuMode));
    bool smmuOk = false;
    if (smmuMode == 1u) {
        const int cdcBypassRc = baldur_usb_cdc_smmu_bypass ? baldur_usb_cdc_smmu_bypass() : -1;
        gSmmuDiag.cdcBypassRc = cdcBypassRc;
        if (cdcBypassRc == 0) {
            gSmmuDiag.mode = "bypass-cdc";
            attachExistingSmmuCbForSid();
            printf("BALDUR UsbHost: BaldurUsbCdc flipped SID 0x%x CB=%u to bypass (SCTLR=%#x)\n",
                   kUsbSmmuSid, gSmmuDiag.bank, gSmmuDiag.sctlr);
            smmuOk = true;
        } else {
            smmuOk = setupAppsSmmuBypass();
        }
    } else {
        gSmmuDiag.s1Tried = 1u;
        smmuOk = setupAppsSmmuIdentity();
        gSmmuDiag.s1Ok = smmuOk ? 1u : 0u;
        if (!smmuOk) {
            printf("BALDUR UsbHost: WB identity S1 failed; falling back to SMMU bypass\n");
            const int cdcBypassRc = baldur_usb_cdc_smmu_bypass ? baldur_usb_cdc_smmu_bypass() : -1;
            gSmmuDiag.cdcBypassRc = cdcBypassRc;
            if (cdcBypassRc == 0) {
                gSmmuDiag.mode = "bypass-cdc";
                attachExistingSmmuCbForSid();
                smmuOk = true;
            } else {
                smmuOk = setupAppsSmmuBypass();
            }
        }
    }
    if (!smmuOk) {
        gSmmuDiag.mode = "failed";
        gUsbHostStep = "smmu-fail";
        printf("BALDUR UsbHost: APPS SMMU setup failed (req=%u s1Tried=%u s1Ok=%u cdcRc=%d); aborting host takeover\n",
               smmuMode, gSmmuDiag.s1Tried, gSmmuDiag.s1Ok, gSmmuDiag.cdcBypassRc);
        thread_terminate(current_thread());
        return;
    }
    printf("BALDUR UsbHost: SMMU effective mode=%s sid=0x%x slot=%u cb=%u sctlr=%#x (req=%u s1Ok=%u cdcRc=%d)\n",
           gSmmuDiag.mode, kUsbSmmuSid, gSmmuDiag.slot, gSmmuDiag.bank, gSmmuDiag.sctlr,
           smmuMode, gSmmuDiag.s1Ok, gSmmuDiag.cdcBypassRc);

    /* (b2) Enable pmih0108 eUSB2 repeater Host-mode 19.2 MHz clock over SPMI1 v8. */
    gUsbHostStep = "eusb2-rep";
    configureEusb2RepeaterHost();

    /* (d) Select initial USB-C port on TLMM GPIO 30. */
    gUsbHostStep = "port-mux";
    uint32_t portArg = 2u;
    if (PE_parse_boot_argn("baldur-usb-port", &portArg, sizeof(portArg))) {
        gPortMode = (portArg <= 2u) ? portArg : 2u;
    } else {
        gPortMode = 2u;
    }
    const uint32_t initialPort = (gPortMode == 1u) ? 1u : 0u;
    selectUsbPort(initialPort);

    /* (e) Switch DWC3 to Host mode cleanly and reset xHCI. */
    gUsbHostStep = "dwc3-host";
    uint32_t maxPorts = 0;
    uintptr_t opBase = 0;
    if (!switchDwc3ToHost(&maxPorts, &opBase)) {
        if (strcmp(gUsbHostStep, "dwc3-host") == 0) {
            gUsbHostStep = "dwc3-host-fail";
        }
        printf("BALDUR UsbHost: DWC3 host switch failed\n");
        thread_terminate(current_thread());
        return;
    }

    /* (f) Ensure IOUSBHostFamily / AppleUSBHostResources is loaded (non-fatal). */
    gUsbHostStep = "usb-family";
    ensureUsbHostStackLoaded();

    /* (g) Register BaldurXhciHost, create BaldurUsbHostNub, and attach/start BaldurXhciHost. */
    gUsbHostStep = "xhci-reg";
    if (!baldur_xhcihost_register()) {
        gUsbHostStep = "xhci-reg-fail";
        printf("BALDUR UsbHost: baldur_xhcihost_register failed\n");
        thread_terminate(current_thread());
        return;
    }

    void *modHandle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!modHandle) {
        gUsbHostStep = "premod-fail";
        printf("BALDUR UsbHost: BaldurUsbHostNub preModLoad failed\n");
        thread_terminate(current_thread());
        return;
    }
    baldur_usbhost_meta_init();
    const OSReturn postRc = OSMetaClass::postModLoad(modHandle);
    if (postRc != kOSReturnSuccess) {
        gUsbHostStep = "postmod-fail";
        gUsbHostErr = (uint32_t)postRc;
        printf("BALDUR UsbHost: BaldurUsbHostNub postModLoad failed %x\n", postRc);
        thread_terminate(current_thread());
        return;
    }

    uint32_t usbDbgArg = 0u;
    (void)PE_parse_boot_argn("baldur-usbhost-dbg", &usbDbgArg, sizeof(usbDbgArg));
    const uint32_t usbDbgMask = (usbDbgArg == 1u) ? 0x40000112u : usbDbgArg;

    BaldurUsbHostNub *nub = OSTypeAlloc(BaldurUsbHostNub);
    if (!gIrq.lock) {
        gIrq.lock = IOSimpleLockAlloc();
    }
    if (!gIrq.lock) {
        gUsbHostStep = "irqlock-fail";
        printf("BALDUR UsbHost: IOSimpleLockAlloc failed\n");
        thread_terminate(current_thread());
        return;
    }

    IODeviceMemory *range = IODeviceMemory::withRange(kDwc3Phys, kXhciWindowBytes);
    const OSObject *rangeObj = range;
    OSArray *ranges = range ? OSArray::withObjects(&rangeObj, 1u) : nullptr;
    OSData *busNum = OSData::withBytes("\0\0\0\0", 4u);
    bool nubOk = nub && nub->init() && ranges && busNum;
    if (nubOk) {
        nub->setDeviceMemory(ranges);
        nub->setName("usb-host0");
        nub->setProperty("bus-number", busNum);
        nub->setProperty("UsbHostControllerUSB2LPMPolicy", uint64_t(0), 32);
        if (usbDbgMask != 0u) {
            nub->setProperty("kUSBDebugOptions", uint64_t(usbDbgMask), 32);
        }
        nubOk = nub->attach(platform);
    }
    OSSafeReleaseNULL(ranges);
    OSSafeReleaseNULL(range);
    OSSafeReleaseNULL(busNum);
    if (!nubOk) {
        gUsbHostStep = "nub-fail";
        printf("BALDUR UsbHost: BaldurUsbHostNub init/attach failed\n");
        OSSafeReleaseNULL(nub);
        thread_terminate(current_thread());
        return;
    }

    OSObject *xhciObj = OSMetaClass::allocClassWithName("BaldurXhciHost");
    IOService *xhci = OSDynamicCast(IOService, xhciObj);
    if (!xhci) {
        gUsbHostStep = "xhci-alloc-fail";
        printf("BALDUR UsbHost: allocClassWithName(BaldurXhciHost) failed\n");
        OSSafeReleaseNULL(xhciObj);
        nub->detach(platform);
        nub->release();
        thread_terminate(current_thread());
        return;
    }

    OSDictionary *table = OSDictionary::withCapacity(6);
    if (table) {
        setDictStr(table, "IOClass", "BaldurXhciHost");
        setDictStr(table, "IOProviderClass", "BaldurUsbHostNub");
        setDictStr(table, "CFBundleIdentifier", "com.apple.driver.usb.AppleUSBXHCI");
        setDictU32(table, "UsbHostControllerUSB2LPMPolicy", 0u);
        if (usbDbgMask != 0u) {
            setDictU32(table, "kUSBDebugOptions", usbDbgMask);
        }
    }
    const bool initOk = xhci->init(table);
    OSSafeReleaseNULL(table);

    gUsbHostStep = "xhci-start";
    bool started = false;
    if (initOk && xhci->attach(nub)) {
        setMfindexTimeout();
        started = xhci->start(nub);
        if (!started) {
            xhci->detach(nub);
        }
    }
    if (!started) {
        resetMfindexTimeout();
        gUsbHostStep = "xhci-start-fail";
        gUsbHostErr = initOk ? 1u : 0u;
        printf("BALDUR UsbHost: BaldurXhciHost init/attach/start failed (init=%u)\n", initOk ? 1u : 0u);
        dumpHostSnapshot("T3-start-fail", opBase, maxPorts);
        (void)baldur_xhcihost_dump_mmio64("start-fail", 32u, 16u);
        quiesceAllIrqSlots();
        xhci->release();
        nub->detach(platform);
        nub->release();
        thread_terminate(current_thread());
        return;
    }
    xhci->registerService();
    gXhciSvc = xhci; /* keep retained reference for read-only getPowerState() diagnostics */
    nub->release();
    gUsbHostStep = "active";
    gUsbHostErr = 0u;
    printf("BALDUR UsbHost: BaldurXhciHost started and registered on usb-host0\n");
    dumpHostSnapshot("T3-started", opBase, maxPorts);
    (void)baldur_xhcihost_dump_mmio64("started", 32u, 16u);

    /* (h) Always run read-only port/SMMU/mmio64 monitor; only toggle GPIO 30 in auto mode (gPortMode == 2). */
    runPortWatchLoop(opBase, maxPorts);
    resetMfindexTimeout();

    thread_terminate(current_thread());
}

}  // namespace

extern "C" void baldur_usbhost_diag(const char **outStep, uint32_t *outErr,
                                    uint32_t *outPort, uint32_t *outPorts, uint32_t *outPortsc0)
{
    if (outStep) *outStep = gUsbHostStep;
    if (outErr) *outErr = gUsbHostErr;
    if (outPort) *outPort = gActivePort;
    if (outPorts) *outPorts = gUsbHostPorts;
    if (outPortsc0) *outPortsc0 = gUsbHostPortsc0;
}

extern "C" void native_baldur_usbhost_start(void)
{
    uint32_t on = 1u;
    if (PE_parse_boot_argn("baldur-usbhost", &on, sizeof(on)) && on == 0u) {
        return;
    }
    if (__atomic_exchange_n(&gUsbHostStarted, 1u, __ATOMIC_ACQ_REL)) {
        return;
    }
    gUsbHostMode = on;
    thread_t thread = nullptr;
    if (kernel_thread_start(usbHostWorker, nullptr, &thread) == KERN_SUCCESS) {
        thread_deallocate(thread);
        printf("BALDUR UsbHost: worker launched\n");
    } else {
        __atomic_store_n(&gUsbHostStarted, 0u, __ATOMIC_RELEASE);
        printf("BALDUR UsbHost: worker launch failed\n");
    }
}
