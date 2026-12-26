// SPDX-License-Identifier: BSD-2-Clause-Patent
// BALDUR hooks for MinimalAppleACM deferred OSMetaClass registration
// (avoids unresolved weak_import in static arm64e ld64 -fixup_chains prelink).
#include <libkern/c++/OSMetaClass.h>

extern "C" void *minimal_acm_class_begin(const char *identifier) {
    return OSMetaClass::preModLoad(identifier);
}

extern "C" OSReturn minimal_acm_class_end(void *handle) {
    return OSMetaClass::postModLoad(handle);
}
