// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "BaldurDataWindow.h"

// Strictly bounded LUN 0 "baldur_esp" Dual-GPT verifier and SCSI WRITE(10) gate.
// LBAs are in 4096-byte units on LUN 0.
constexpr uint8_t kBaldurEspLun = 0u;
constexpr uint64_t kBaldurEspBlockBytes = kBaldurDataBlockBytes;  // 4096 B
constexpr uint64_t kBaldurEspMinFirstLba = 34ULL;                 // Protect LBA 0..33 (MBR + primary GPT)
constexpr uint64_t kBaldurEspTailGuardLbas = 33ULL;               // Protect trailing 33 sectors + backup GPT header
constexpr uint64_t kBaldurEspMinBlocks = 256ULL * 256ULL;         // 256 MiB (65536 * 4 KiB)
constexpr uint64_t kBaldurEspMaxBlocks = 1024ULL * 256ULL;        // 1024 MiB (262144 * 4 KiB)

// Standard EFI System Partition Type GUID: C12A7328-F81F-11D2-BA4B-00A0C93EC93B (GPT mixed-endian LE).
static constexpr uint8_t kBaldurEspTypeGuid[16] = {
    0x28u, 0x73u, 0x2au, 0xc1u, 0x1fu, 0xf8u, 0xd2u, 0x11u,
    0xbau, 0x4bu, 0x00u, 0xa0u, 0xc9u, 0x3eu, 0xc9u, 0x3bu,
};

struct BaldurEspWindow {
  bool verified;
  uint64_t first;   // first absolute 4096-byte LBA on LUN 0
  uint64_t blocks;  // partition length in 4096-byte blocks
};

struct BaldurEspVerifySpec {
  uint64_t lunLastLba;            // gLuns[0].last (last addressable 4 KiB LBA on LUN 0)
  bool hasRootGeometry;           // true when runtime root partition geometry (gStoreGeometry) is valid
  uint64_t rootFirstLba;          // runtime root (unixnu) first LBA
  uint64_t rootLastLba;           // runtime root (unixnu) last LBA
  const char *rootPartitionName;  // optional root partition name (default "unixnu")
};

static inline bool baldurEspGptNameEquals(const uint8_t *entry, const char *name) {
  if (!entry || !name || !name[0]) return false;
  size_t len = 0;
  while (len < 36u && name[len]) ++len;
  if (len == 0u || (len == 36u && name[36u] != '\0')) return false;
  for (size_t n = 0; n < len; ++n) {
    if (entry[56u + 2u * n] != static_cast<uint8_t>(name[n]) || entry[57u + 2u * n] != 0u) return false;
  }
  return len == 36u || (entry[56u + 2u * len] == 0u && entry[57u + 2u * len] == 0u);
}

static inline bool baldurEspRangesOverlap(uint64_t aFirst, uint64_t aLast, uint64_t bFirst, uint64_t bLast) {
  return aFirst <= bLast && bFirst <= aLast;
}

// Verify LUN 0 Primary + Backup GPT integrity, CRC32, primary/backup byte-exact consistency,
// global partition non-overlap, exact UTF-16LE "baldur_esp" match with EFI System Partition
// Type GUID (C12A7328-F81F-11D2-BA4B-00A0C93EC93B), size in [256 MiB, 1024 MiB], explicit
// protection of LBA 0..33 and trailing 33 sectors, and strict disjointness from userdata & unixnu.
template <typename ReadBlocks>
static inline bool baldurVerifyEspPartition(const BaldurEspVerifySpec &spec, ReadBlocks read4k,
                                            uint8_t *scratch, size_t scratchBytes,
                                            BaldurEspWindow *out, const char **why = nullptr) {
  if (out) *out = {false, 0, 0};
  auto fail = [&](const char *reason) {
    if (why) *why = reason;
    return false;
  };

  if (!scratch || scratchBytes < kBaldurVerifyScratchBytes) return fail("scratch buffer");
  if (spec.lunLastLba < kBaldurEspMinFirstLba + kBaldurEspTailGuardLbas + 1ULL ||
      spec.lunLastLba >= 0xffffffffULL) {
    return fail("LUN 0 capacity");
  }
  if (spec.hasRootGeometry) {
    if (spec.rootLastLba < spec.rootFirstLba || spec.rootLastLba >= spec.lunLastLba) {
      return fail("root geometry bounds");
    }
  }
  const char *rootName = (spec.rootPartitionName && spec.rootPartitionName[0]) ? spec.rootPartitionName : "unixnu";

  uint8_t *pri = scratch;
  uint8_t *bak = scratch + kBaldurGptMaxArrayBlocks * kBaldurEspBlockBytes;

  // 1. Read & verify Primary GPT Header (LUN 0, LBA 1).
  if (!read4k(kBaldurEspLun, 1ULL, 1U, pri)) return fail("primary GPT header read");
  if (baldurLe32(pri) != 0x20494645U || baldurLe32(pri + 4) != 0x54524150U) {
    return fail("primary GPT signature");
  }
  if (baldurLe32(pri + 8) != 0x00010000U || baldurLe32(pri + 12) != kBaldurGptHeaderSize ||
      baldurLe32(pri + 20) != 0U) {
    return fail("primary GPT header size/revision");
  }
  const uint32_t priHdrCrc = baldurLe32(pri + 16);
  if (baldurCrc32(pri, kBaldurGptHeaderSize, true) != priHdrCrc) return fail("primary GPT header CRC");
  if (baldurLe64(pri + 24) != 1ULL || baldurLe64(pri + 32) != spec.lunLastLba) {
    return fail("primary GPT LBA links");
  }

  const uint64_t priFirstUsable = baldurLe64(pri + 40);
  const uint64_t priLastUsable = baldurLe64(pri + 48);
  const uint64_t priEntriesLba = baldurLe64(pri + 72);
  const uint32_t priCount = baldurLe32(pri + 80);
  const uint32_t priEntrySize = baldurLe32(pri + 84);
  const uint32_t priEntriesCrc = baldurLe32(pri + 88);
  if (priEntrySize != kBaldurGptEntrySize || !priCount || priCount > kBaldurGptMaxEntries ||
      priEntriesLba < 2ULL || priEntriesLba > 64ULL) {
    return fail("primary GPT geometry");
  }
  const uint32_t entryBytes = priCount * kBaldurGptEntrySize;
  const uint32_t entryBlocks = (entryBytes + 4095U) / 4096U;
  if (priFirstUsable < priEntriesLba + entryBlocks || priLastUsable < priFirstUsable ||
      priLastUsable >= spec.lunLastLba || spec.lunLastLba - priLastUsable <= entryBlocks) {
    return fail("primary GPT usable range");
  }

  // 2. Read & verify Backup GPT Header (LUN 0, LBA lunLastLba).
  if (!read4k(kBaldurEspLun, spec.lunLastLba, 1U, bak)) return fail("backup GPT header read");
  if (baldurLe32(bak) != 0x20494645U || baldurLe32(bak + 4) != 0x54524150U) {
    return fail("backup GPT signature");
  }
  if (baldurLe32(bak + 8) != 0x00010000U || baldurLe32(bak + 12) != kBaldurGptHeaderSize ||
      baldurLe32(bak + 20) != 0U) {
    return fail("backup GPT header size/revision");
  }
  if (baldurCrc32(bak, kBaldurGptHeaderSize, true) != baldurLe32(bak + 16)) {
    return fail("backup GPT header CRC");
  }
  if (baldurLe64(bak + 24) != spec.lunLastLba || baldurLe64(bak + 32) != 1ULL) {
    return fail("backup GPT LBA links");
  }
  if (baldurLe64(bak + 40) != priFirstUsable || baldurLe64(bak + 48) != priLastUsable ||
      !baldurBytesEqual(pri + 56, bak + 56, 16) ||
      baldurLe32(bak + 80) != priCount || baldurLe32(bak + 84) != priEntrySize ||
      baldurLe32(bak + 88) != priEntriesCrc) {
    return fail("primary/backup GPT header mismatch");
  }
  const uint64_t bakEntriesLba = baldurLe64(bak + 72);
  if (bakEntriesLba <= priLastUsable || bakEntriesLba >= spec.lunLastLba ||
      entryBlocks > spec.lunLastLba - bakEntriesLba) {
    return fail("backup GPT entries LBA");
  }

  // 3. Read & verify BOTH Primary and Backup Partition Entry Arrays.
  if (!read4k(kBaldurEspLun, priEntriesLba, entryBlocks, pri)) return fail("primary GPT entries read");
  if (baldurCrc32(pri, entryBytes) != priEntriesCrc) return fail("primary GPT entries CRC");
  if (!read4k(kBaldurEspLun, bakEntriesLba, entryBlocks, bak)) return fail("backup GPT entries read");
  if (baldurCrc32(bak, entryBytes) != priEntriesCrc) return fail("backup GPT entries CRC");
  if (!baldurBytesEqual(pri, bak, entryBytes)) return fail("primary/backup GPT entries mismatch");

  // 4. Scan all used entries: validate bounds, pairwise non-overlap, locate baldur_esp / userdata / root.
  bool foundEsp = false;
  uint64_t espFirst = 0, espLast = 0;
  bool foundUserdata = false;
  uint64_t userdataFirst = 0, userdataLast = 0;
  bool foundRoot = false;
  uint64_t gptRootFirst = 0, gptRootLast = 0;

  for (uint32_t i = 0; i < priCount; ++i) {
    const uint8_t *entry = pri + size_t(i) * kBaldurGptEntrySize;
    if (!baldurGptEntryUsed(entry)) continue;
    const uint64_t eFirst = baldurLe64(entry + 32);
    const uint64_t eLast = baldurLe64(entry + 40);
    if (eFirst < priFirstUsable || eLast < eFirst || eLast > priLastUsable) {
      return fail("GPT partition bounds");
    }
    for (uint32_t j = 0; j < i; ++j) {
      const uint8_t *other = pri + size_t(j) * kBaldurGptEntrySize;
      if (baldurGptEntryUsed(other) &&
          baldurEspRangesOverlap(eFirst, eLast, baldurLe64(other + 32), baldurLe64(other + 40))) {
        return fail("GPT partition overlap");
      }
    }

    if (baldurEspGptNameEquals(entry, "baldur_esp")) {
      if (foundEsp) return fail("duplicate baldur_esp partition");
      if (!baldurBytesEqual(entry, kBaldurEspTypeGuid, 16)) {
        return fail("baldur_esp type GUID is not EFI System Partition");
      }
      foundEsp = true;
      espFirst = eFirst;
      espLast = eLast;
    } else if (baldurEspGptNameEquals(entry, "userdata")) {
      if (foundUserdata) return fail("duplicate userdata partition");
      foundUserdata = true;
      userdataFirst = eFirst;
      userdataLast = eLast;
    }
    if (baldurEspGptNameEquals(entry, rootName)) {
      if (foundRoot) return fail("duplicate root partition");
      foundRoot = true;
      gptRootFirst = eFirst;
      gptRootLast = eLast;
    }
  }

  if (!foundEsp) return fail("baldur_esp partition not found");

  // 5. Enforce exact baldur_esp geometry, GPT guard margins, and strict non-overlap with userdata & unixnu.
  const uint64_t espBlocks = espLast - espFirst + 1ULL;
  if (espBlocks < kBaldurEspMinBlocks || espBlocks > kBaldurEspMaxBlocks) {
    return fail("baldur_esp size out of bounds (256..1024 MiB)");
  }
  if (espFirst > 0xffffffffULL || espBlocks > 0xffffffffULL - espFirst) {
    return fail("baldur_esp exceeds 32-bit SCSI LBA range");
  }
  if (espFirst < kBaldurEspMinFirstLba) {
    return fail("baldur_esp encroaches primary GPT guard (LBA < 34)");
  }
  if (espLast >= spec.lunLastLba || spec.lunLastLba - espLast <= kBaldurEspTailGuardLbas) {
    return fail("baldur_esp encroaches backup GPT guard (last 33 sectors)");
  }
  if (foundUserdata && baldurEspRangesOverlap(espFirst, espLast, userdataFirst, userdataLast)) {
    return fail("baldur_esp overlaps userdata");
  }
  if (foundRoot && baldurEspRangesOverlap(espFirst, espLast, gptRootFirst, gptRootLast)) {
    return fail("baldur_esp overlaps root partition");
  }
  if (spec.hasRootGeometry) {
    if (!foundRoot) return fail("root partition missing from GPT");
    if (gptRootFirst != spec.rootFirstLba || gptRootLast != spec.rootLastLba) {
      return fail("GPT root partition drifted from runtime geometry");
    }
    if (baldurEspRangesOverlap(espFirst, espLast, spec.rootFirstLba, spec.rootLastLba)) {
      return fail("baldur_esp overlaps runtime root geometry");
    }
  }

  if (out) {
    out->verified = true;
    out->first = espFirst;
    out->blocks = espBlocks;
  }
  if (why) *why = "";
  return true;
}

// Validate a relative 4 KiB-block I/O range strictly inside [0, espBlocks).
static inline bool baldurEspValidateBlockRange(bool open, uint64_t espBlocks, uint64_t relLba, uint32_t sectors) {
  return open && espBlocks >= kBaldurEspMinBlocks && espBlocks <= kBaldurEspMaxBlocks &&
         sectors > 0u && relLba < espBlocks && static_cast<uint64_t>(sectors) <= espBlocks - relLba;
}

// Validate a byte-addressed 4 KiB-aligned I/O strictly inside [0, espBlocks * 4096).
static inline bool baldurEspValidateByteIo(bool open, uint64_t espBlocks, int64_t offset, uint64_t length,
                                           uint64_t *outRelLba = nullptr, uint32_t *outSectors = nullptr) {
  if (!open || espBlocks < kBaldurEspMinBlocks || espBlocks > kBaldurEspMaxBlocks) return false;
  if (offset < 0 || length == 0ULL) return false;
  const uint64_t uoff = static_cast<uint64_t>(offset);
  if ((uoff & (kBaldurEspBlockBytes - 1ULL)) != 0ULL || (length & (kBaldurEspBlockBytes - 1ULL)) != 0ULL) {
    return false;
  }
  const uint64_t totalBytes = espBlocks * kBaldurEspBlockBytes;
  if (uoff >= totalBytes || length > totalBytes - uoff) return false;
  const uint64_t relLba = uoff / kBaldurEspBlockBytes;
  const uint64_t secs = length / kBaldurEspBlockBytes;
  if (secs == 0ULL || secs > 0xffffffffULL || relLba >= espBlocks || secs > espBlocks - relLba) return false;
  if (outRelLba) *outRelLba = relLba;
  if (outSectors) *outSectors = static_cast<uint32_t>(secs);
  return true;
}

// Runtime SCSI write gate for LUN 0 baldur_esp: admits ONLY
//   - LUN 0 WRITE(10) (0x2A) with FUA=1 (cdb[1] == 0x08) strictly inside [espFirst, espFirst + espBlocks)
//   - LUN 0 SYNCHRONIZE CACHE(10) (0x35) with all remaining CDB bytes zeroed
static inline bool baldurEspWriteCommand(bool open, uint64_t espFirst, uint64_t espBlocks,
                                         uint8_t lun, const uint8_t *cdb, unsigned length,
                                         unsigned direction, uint32_t bytes) {
  if (!open || lun != kBaldurEspLun || !cdb || length != 10u) return false;
  if (espFirst < kBaldurEspMinFirstLba || espBlocks < kBaldurEspMinBlocks ||
      espBlocks > kBaldurEspMaxBlocks || espFirst > 0xffffffffULL ||
      espBlocks > 0xffffffffULL - espFirst) {
    return false;
  }
  if (cdb[0] == 0x35u && direction == 0u && bytes == 0u) {
    for (unsigned i = 1u; i < 10u; ++i) {
      if (cdb[i] != 0u) return false;
    }
    return true;
  }
  if (cdb[0] == 0x2au && direction == 1u &&
      cdb[1] == 0x08u && cdb[6] == 0u && cdb[9] == 0u) {
    const uint64_t lba = (uint64_t(cdb[2]) << 24) | (uint64_t(cdb[3]) << 16) |
                         (uint64_t(cdb[4]) << 8) | uint64_t(cdb[5]);
    const uint32_t blocks = (uint32_t(cdb[7]) << 8) | uint32_t(cdb[8]);
    if (blocks > 0u && bytes == blocks * kBaldurEspBlockBytes &&
        lba >= espFirst && static_cast<uint64_t>(blocks) <= espBlocks &&
        lba - espFirst <= espBlocks - static_cast<uint64_t>(blocks)) {
      return true;
    }
  }
  return false;
}
