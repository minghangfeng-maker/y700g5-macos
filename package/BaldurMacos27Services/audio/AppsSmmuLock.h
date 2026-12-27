/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* UniXNU-sheng package/AppsSmmuLock.h (639d6a0) over wuji's sm8850_apps_smmu_lock (Sm8850Platform/Sm8850Gcc.c). The functions are
 * strong declarations here, not sheng's weak_import: Sm8850Gcc.o is always linked, and XnuPrelink refuses weak symbols. */
#ifndef WUJI_APPS_SMMU_LOCK_H
#define WUJI_APPS_SMMU_LOCK_H
#include "Sm8850Platform/Sm8850GeniUart.h"
class AppsSmmuLock {
    bool held;
public:
    AppsSmmuLock():held(sm8850_apps_smmu_lock()) {}
    ~AppsSmmuLock(){if(held)sm8850_apps_smmu_unlock();}
    bool ready() const {return held;}
    AppsSmmuLock(const AppsSmmuLock&)=delete;
    AppsSmmuLock& operator=(const AppsSmmuLock&)=delete;
};
#endif
