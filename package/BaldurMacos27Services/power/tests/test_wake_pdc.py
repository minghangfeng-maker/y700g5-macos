#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Exercise the production power-key arm/stop sequence against fake SPMI/PDC/GIC."""
import os
from pathlib import Path
import subprocess
import tempfile

POWER = Path(__file__).resolve().parents[1]


def test_wake_pdc():
    buttons = (POWER / 'BaldurButtons.cpp').read_text()

    def function(signature):
        start = buttons.index(signature)
        return buttons[start:buttons.index('\n}', start) + 2] + '\n'

    source = '''
#include "BaldurSleep.h"
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <initializer_list>
using IOReturn = int;
enum { kIOReturnSuccess = 0, kIOReturnNotReady = 1, kIOReturnExclusiveAccess = 2 };
struct IOLock {} lock;
IOLock *spmiLock() { return &lock; }
void IOLockLock(IOLock *) {}
void IOLockUnlock(IOLock *) {}
void IODelay(unsigned) {}
void IOSleep(unsigned) {}
void sleepMmioBarrier() {}
uint32_t regs[0x2000 / 4];
uint32_t mapRegs[16];
uint32_t ownerRegs[16];
uint32_t chnlRegs[0x10000 / 4];
uint32_t bus0IntrRegs[0x4000 / 4];
struct Window { volatile uint32_t *va; } gPdc, gMap{mapRegs}, gOwner{ownerRegs}, gChnls{chnlRegs}, gBus0Intr{bus0IntrRegs};
bool mapWindow(Window &w, uint64_t, uint64_t) {
    if (&w == &gPdc) w.va = regs;
    else if (&w == &gChnls) w.va = chnlRegs;
    else if (&w == &gBus0Intr) w.va = bus0IntrRegs;
    return true;
}
uint32_t gApids = 4, gStage = 2, gPendingPonRestore = 0, gSleepIrqAttached = 0;
int gPonApid = 0, ponCalls = 0, ponError = 0;
IOReturn attachMaskedRc = kIOReturnSuccess;
IOReturn spiMaskRc = kIOReturnSuccess;
int attachMaskedCalls = 0;
uint8_t fakeRtSts = 0u;
baldur_sleep::WakeIrqGate gIrqGate{};
baldur_sleep::WakeIrqStormGuard gWakeIrq{};
void buttonsSleepIrq(void *) {}
IOReturn armcpu_spi_mask(unsigned, bool) { return spiMaskRc; }
IOReturn armcpu_spi_attach_masked(unsigned, void (*)(void *), void *) {
    ++attachMaskedCalls;
    return attachMaskedRc;
}
int spmiObsRead8(int, uint8_t reg, uint8_t *out) {
    if (reg == 4) *out = 1;
    else if (reg == 5) *out = 9;
    else *out = fakeRtSts;
    return 0;
}
void restorePonPowerIrqLocked(int) {}
int armPonPowerIrqLocked(int) { ++ponCalls; return ponError; }
'''
    source += buttons[buttons.index('constexpr uint64_t kSpmiCore'):buttons.index('struct Window {')]
    source += next(line for line in buttons.splitlines() if line.startswith('uint32_t gPdcVer ')) + '\n'
    for signature in ('volatile uint32_t *apidChnlReg(', 'bool ponWakeOwned()', 'bool wakeLineFree()',
                      'void maskPdcPin1()', 'bool enablePdcPin1()', 'bool stopWakeLocked()',
                      'void restoreWakeLocked()', 'static bool armWakeLocked()'):
        source += function(signature)
    source += r'''
static void resetFixtures(uint32_t ver) {
    memset(regs, 0, sizeof(regs));
    memset(mapRegs, 0, sizeof(mapRegs));
    memset(ownerRegs, 0, sizeof(ownerRegs));
    memset(chnlRegs, 0, sizeof(chnlRegs));
    memset(bus0IntrRegs, 0, sizeof(bus0IntrRegs));
    gPdc.va = nullptr;
    gPdcVer = 0u;
    gSleepIrqAttached = 0u;
    gPendingPonRestore = 0u;
    gApids = 4u;
    gPonApid = 0;
    ponCalls = 0;
    ponError = 0;
    attachMaskedRc = kIOReturnSuccess;
    spiMaskRc = kIOReturnSuccess;
    attachMaskedCalls = 0;
    fakeRtSts = 0u;
    gIrqGate.close();
    gWakeIrq = {};
    // Single PON IRQ owner on APID 0 owned by EE0.
    mapRegs[0] = (1u << 31) | kPonPpid;
    ownerRegs[0] = kEe;
    regs[0x10 / 4] = 0xa5a50002u;
    regs[0x114 / 4] = 0xabcd000cu;
    regs[0x1000 / 4] = ver;
}

int main(int argc, char **) {
    auto &bank = regs[0x10 / 4], &pin = regs[0x114 / 4];

    if (argc > 1) {
        resetFixtures(0x30200u);
        assert(armWakeLocked() && attachMaskedCalls == 1 && bank == 0xa5a50002u && pin == 0xabcd000cu);
        assert(stopWakeLocked() && bank == 0xa5a50002u && pin == 0xabcd0004u);
        puts("PASS: first arm without a PON error");
        return 0;
    }

    // 1. Fail after the very first mask, before enable: legacy +0x10 untouched, +0x114 masked.
    resetFixtures(0x30200u);
    ponError = -1;
    assert(!armWakeLocked());
    fprintf(stderr, "first mask: version=%#x bank=%#x pin=%#x\n", gPdcVer, bank, pin);
    assert(ponCalls == 1 && attachMaskedCalls == 1 && bank == 0xa5a50002u && pin == 0xabcd0004u);
    ponError = 0;
    assert(armWakeLocked() && attachMaskedCalls == 1 && pin == 0xabcd000cu && bank == 0xa5a50002u);
    assert(stopWakeLocked() && pin == 0xabcd0004u && bank == 0xa5a50002u);

    // 2. Invalid PDC version (0 / 0xffffffff) refused before any PDC or GIC write.
    for (uint32_t bad : {0u, 0xffffffffu}) {
        resetFixtures(bad);
        assert(!armWakeLocked());
        restoreWakeLocked();
        assert(ponCalls == 0 && attachMaskedCalls == 0 && pin == 0xabcd000cu && bank == 0xa5a50002u);
    }

    // 3. Legacy PDC (< 0x30200) uses bank register +0x10.
    resetFixtures(0x30100u);
    assert(armWakeLocked() && pin == 0xabcd000cu && bank == 0xa5a50002u);
    assert(stopWakeLocked() && bank == 0xa5a50000u);

    // 4. Reject ambiguous PON IRQ/writer ownership.
    resetFixtures(0x30200u);
    mapRegs[1] = (1u << 31) | kPonPpid;
    ownerRegs[1] = kEe;
    assert(!armWakeLocked() && ponCalls == 0 && attachMaskedCalls == 0);

    // 5. Reject when another SPMI peripheral asserts the shared EE0 line or power key is held.
    resetFixtures(0x30200u);
    bus0IntrRegs[0] = (1u << 2); // unrelated APID 2 pending
    assert(!armWakeLocked() && ponCalls == 0 && attachMaskedCalls == 0);

    resetFixtures(0x30200u);
    fakeRtSts = kPowerBit; // power button currently held
    assert(!armWakeLocked() && ponCalls == 0 && attachMaskedCalls == 0);

    // 6. Reject when armcpu_spi_attach_masked reports already-live firmware route.
    resetFixtures(0x30200u);
    attachMaskedRc = kIOReturnExclusiveAccess;
    assert(!armWakeLocked() && ponCalls == 0 && gSleepIrqAttached == 0 && gPdcVer == 0);

    puts("PASS: wake PDC, masked SPI attach, ownership, shared-line, invalid version and legacy PDC");
}
'''
    with tempfile.TemporaryDirectory() as tmp:
        binary = Path(tmp) / 'wake-pdc'
        subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++17', '-Wall', '-Wextra', '-Wno-address',
                        '-fsanitize=address,undefined', '-I', POWER,
                        '-x', 'c++', '-', '-o', binary],
                       input=source, text=True, check=True)
        subprocess.run([binary, 'cold'], cwd=tmp, check=True)
        subprocess.run([binary], cwd=tmp, check=True)


if __name__ == '__main__':
    test_wake_pdc()
