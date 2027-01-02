// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host-test stub for the PMIC GLINK header. WujiDpHw.h only needs the clock/domain helpers; the real
// WujiPmicGlinkCore.h stays under package/BaldurMacos27Services/pmic and is not part of the host build.
#ifndef WUJI_PMIC_GLINK_CORE_H
#define WUJI_PMIC_GLINK_CORE_H
#include <stdint.h>

namespace pmic {
enum Block : uint8_t {BlockNone, BlockConflict, BlockDomain};

inline bool clockRuns(uint32_t cbcr) { return cbcr && cbcr != ~0u && !(cbcr >> 31); }
inline Block domain(uint32_t gdscr, uint32_t cfg) {
    if (gdscr == ~0u || cfg == ~0u || (gdscr >> 31) != ((cfg >> 16) & 1u)) return BlockConflict;
    return (cfg >> 16) & 1u ? BlockNone : BlockDomain;
}
}  // namespace pmic

#endif
