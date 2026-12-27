/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* UniXNU-sm8550-common kits/Sm8550Platform/Sm8550Gcc.c (2dc650c) sm8550_gcc_update32 and sm8550_geni_uart14_vote for SM8850:
 * gcc-kaanapali.c (Xlie-Electronic-Customs/linux 0eca928) votes wrapper 3 in 0x52018: m_ahb 8, s_ahb 9, core 10, core_2x 11
 * (the shared bus votes), s0..s5 12..17, wrap_3 ibi_1/ibi_2 ahb 18/19, ibi_ctrl_1/2 20/21. UART18 is s5 (bit 17).
 * sm8550_apps_smmu_lock/unlock (Sm8550Gcc.c:18-27) as sm8850_apps_smmu_lock/unlock: every apps-SMMU writer that picks a free SMR
 * (TouchProbe.cpp, WujiWifi.c, WujiAudio.cpp) holds it from the pick through the write, as sheng's AppsSmmuLock.h users do. */
#include "Sm8850GeniUart.h"
#include <IOKit/IOLocks.h>
static IOLock *gcc_lock;
static IOLock *smmu_lock;
static uint32_t uart18_initial_bus;
static bool uart18_claimed;
static IOLock *get_gcc_lock(void) {
    IOLock *lock=__atomic_load_n(&gcc_lock,__ATOMIC_ACQUIRE);
    if(!lock) {
        IOLock *candidate=IOLockAlloc();if(!candidate)return NULL;
        if(__atomic_compare_exchange_n(&gcc_lock,&lock,candidate,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE))lock=candidate;
        else IOLockFree(candidate);
    }
    return lock;
}
bool sm8850_apps_smmu_lock(void) {
    IOLock *lock=__atomic_load_n(&smmu_lock,__ATOMIC_ACQUIRE);
    if(!lock) {
        IOLock *candidate=IOLockAlloc();if(!candidate)return false;
        if(__atomic_compare_exchange_n(&smmu_lock,&lock,candidate,false,__ATOMIC_ACQ_REL,__ATOMIC_ACQUIRE))lock=candidate;
        else IOLockFree(candidate);
    }
    IOLockLock(lock);return true;
}
void sm8850_apps_smmu_unlock(void) {IOLockUnlock(smmu_lock);}
bool sm8850_gcc_update32(volatile uint32_t *reg,uint32_t clear,uint32_t set) {
    if(!reg)return false;
    IOLock *lock=get_gcc_lock();if(!lock)return false;
    IOLockLock(lock);*reg=(*reg&~clear)|set;
    __asm__ volatile("dsb sy" ::: "memory");
    bool ok=(*reg&set)==set && (*reg&(clear&~set))==0;
    IOLockUnlock(lock);return ok;
}
bool sm8850_geni_uart18_vote(volatile uint32_t *reg,bool enabled) {
    if(!reg)return false;
    IOLock *lock=get_gcc_lock();if(!lock)return false;
    IOLockLock(lock);uint32_t value=*reg;
    if(!enabled && !uart18_claimed){IOLockUnlock(lock);return true;}
    if(enabled) {
        if(!uart18_claimed){uart18_initial_bus=value&0xf00u;uart18_claimed=true;}
        value|=0x20f00u;
    } else {
        value&=~0x20000u;
        /* Another wrapper 3 SE (s0..s4) or IBI vote keeps the bus votes. */
        if(!(value&0x3df000u))value&=~(0xf00u&~uart18_initial_bus);
    }
    *reg=value;__asm__ volatile("dsb sy" ::: "memory");
    bool ok=(*reg&0x20f00u)==(value&0x20f00u);IOLockUnlock(lock);return ok;
}
