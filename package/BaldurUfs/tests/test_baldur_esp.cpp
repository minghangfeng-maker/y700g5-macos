// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host C++17 unit test for LUN 0 /dev/baldur_esp Dual-GPT verification,
// GPT/userdata/unixnu non-overlap guards, 4 KiB alignment & bounds validation,
// and SCSI WRITE(10) FUA=1 / SYNCHRONIZE CACHE(10) gate.
#include "../BaldurEspWindow.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace {

constexpr uint64_t kRealLun0LastLba = 123871231ULL;      // ~512 GB UFS 4K LUN 0
constexpr uint64_t kRealPriEntriesLba = 2ULL;
constexpr uint32_t kRealNumEntries = 128U;
constexpr uint32_t kRealEntryBlocks = (kRealNumEntries * kBaldurGptEntrySize + 4095U) / 4096U;  // 4
constexpr uint64_t kRealFirstUsable = 6ULL;
constexpr uint64_t kRealLastUsable = kRealLun0LastLba - kRealEntryBlocks - 1ULL;  // 123871226

// 128 GiB userdata + 1 GiB baldur_esp + ~322 GiB unixnu (matches win-edl-setup-lun0-unixnu.py)
constexpr uint64_t kUdFirst = 5923840ULL;
constexpr uint64_t kUdLast = kUdFirst + (128ULL * 1024ULL * 256ULL) - 1ULL;      // 39478271
constexpr uint64_t kEspFirst = kUdLast + 1ULL;                                    // 39478272 (1 MiB aligned)
constexpr uint64_t kEspBlocks1G = 1024ULL * 256ULL;                               // 262144 (1.000000 GiB)
constexpr uint64_t kEspLast = kEspFirst + kEspBlocks1G - 1ULL;                    // 39740415
constexpr uint64_t kUxFirst = kEspLast + 1ULL;                                    // 39740416
constexpr uint64_t kUxLast = kRealLastUsable;                                     // 123871226

// Linux filesystem data Type GUID: 0FC63DAF-8483-4772-8E79-3D69D8477DE4 (LE)
constexpr uint8_t kLinuxDataTypeGuid[16] = {
    0xafu, 0x3du, 0xc6u, 0x0fu, 0x83u, 0x84u, 0x72u, 0x47u,
    0x8eu, 0x79u, 0x3du, 0x69u, 0xd8u, 0x47u, 0x7du, 0xe4u,
};

void fail(const char *msg) {
  std::fprintf(stderr, "FAIL: %s\n", msg);
  std::exit(1);
}

#define CHECK(cond, msg) do { if (!(cond)) fail(msg); } while (0)

void putLe32(uint8_t *p, uint32_t v) {
  p[0] = static_cast<uint8_t>(v);
  p[1] = static_cast<uint8_t>(v >> 8);
  p[2] = static_cast<uint8_t>(v >> 16);
  p[3] = static_cast<uint8_t>(v >> 24);
}

void putLe64(uint8_t *p, uint64_t v) {
  putLe32(p, static_cast<uint32_t>(v));
  putLe32(p + 4, static_cast<uint32_t>(v >> 32));
}

struct PartDef {
  uint32_t slot;
  uint8_t typeGuid[16];
  uint64_t firstLba;
  uint64_t lastLba;
  const char *name;
};

struct FakeLun0 {
  uint64_t lastLba = kRealLun0LastLba;
  std::map<uint64_t, std::vector<uint8_t>> blocks;

  std::vector<uint8_t> &block(uint64_t lba) {
    auto &b = blocks[lba];
    if (b.size() != 4096U) b.assign(4096U, 0U);
    return b;
  }

  bool read4k(uint8_t lun, uint64_t lba, uint32_t count, void *dst) const {
    if (lun != 0u || !dst || !count) return false;
    uint8_t *out = static_cast<uint8_t *>(dst);
    for (uint32_t i = 0; i < count; ++i) {
      auto it = blocks.find(lba + i);
      if (it == blocks.end()) return false;
      std::memcpy(out + static_cast<size_t>(i) * 4096U, it->second.data(), 4096U);
    }
    return true;
  }

  void buildDualGpt(const std::vector<PartDef> &parts, uint64_t customLastLba = kRealLun0LastLba,
                    uint64_t customFirstUsable = kRealFirstUsable) {
    blocks.clear();
    lastLba = customLastLba;
    const uint64_t bakEntriesLba = lastLba - kRealEntryBlocks;
    const uint64_t lastUsable = bakEntriesLba - 1ULL;

    std::vector<uint8_t> entries(static_cast<size_t>(kRealEntryBlocks) * 4096U, 0U);
    for (const auto &p : parts) {
      uint8_t *e = entries.data() + static_cast<size_t>(p.slot) * kBaldurGptEntrySize;
      std::memcpy(e, p.typeGuid, 16);
      // Non-zero deterministic unique partition GUID
      e[16] = static_cast<uint8_t>(0x10U + p.slot);
      e[17] = 0x55U;
      putLe64(e + 32, p.firstLba);
      putLe64(e + 40, p.lastLba);
      const size_t nlen = std::strlen(p.name);
      for (size_t i = 0; i < nlen && i < 36U; ++i) {
        e[56U + 2U * i] = static_cast<uint8_t>(p.name[i]);
        e[57U + 2U * i] = 0U;
      }
    }

    const uint32_t entryBytes = kRealNumEntries * kBaldurGptEntrySize;
    const uint32_t entriesCrc = baldurCrc32(entries.data(), entryBytes, false);

    for (uint32_t i = 0; i < kRealEntryBlocks; ++i) {
      auto &pb = block(kRealPriEntriesLba + i);
      auto &bb = block(bakEntriesLba + i);
      std::memcpy(pb.data(), entries.data() + static_cast<size_t>(i) * 4096U, 4096U);
      std::memcpy(bb.data(), entries.data() + static_cast<size_t>(i) * 4096U, 4096U);
    }

    auto fillHeader = [&](std::vector<uint8_t> &hdr, uint64_t myLba, uint64_t altLba, uint64_t entLba) {
      hdr.assign(4096U, 0U);
      std::memcpy(hdr.data(), "EFI PART", 8);
      putLe32(hdr.data() + 8, 0x00010000U);
      putLe32(hdr.data() + 12, kBaldurGptHeaderSize);
      putLe32(hdr.data() + 20, 0U);
      putLe64(hdr.data() + 24, myLba);
      putLe64(hdr.data() + 32, altLba);
      putLe64(hdr.data() + 40, customFirstUsable);
      putLe64(hdr.data() + 48, lastUsable);
      for (unsigned i = 0; i < 16U; ++i) hdr[56U + i] = static_cast<uint8_t>(0xA0U + i);
      putLe64(hdr.data() + 72, entLba);
      putLe32(hdr.data() + 80, kRealNumEntries);
      putLe32(hdr.data() + 84, kBaldurGptEntrySize);
      putLe32(hdr.data() + 88, entriesCrc);
      const uint32_t hcrc = baldurCrc32(hdr.data(), kBaldurGptHeaderSize, true);
      putLe32(hdr.data() + 16, hcrc);
    };

    fillHeader(block(1ULL), 1ULL, lastLba, kRealPriEntriesLba);
    fillHeader(block(lastLba), lastLba, 1ULL, bakEntriesLba);
  }
};

std::vector<PartDef> makeStandard128gEspParts() {
  std::vector<PartDef> parts;
  PartDef ssd = {0, {}, 6ULL, 9ULL, "ssd"};
  std::memcpy(ssd.typeGuid, kLinuxDataTypeGuid, 16);
  parts.push_back(ssd);

  PartDef persist = {1, {}, 10ULL, 8201ULL, "persist"};
  std::memcpy(persist.typeGuid, kLinuxDataTypeGuid, 16);
  parts.push_back(persist);

  PartDef super = {12, {}, 10000ULL, kUdFirst - 1ULL, "super"};
  std::memcpy(super.typeGuid, kLinuxDataTypeGuid, 16);
  parts.push_back(super);

  PartDef ud = {13, {}, kUdFirst, kUdLast, "userdata"};
  std::memcpy(ud.typeGuid, kLinuxDataTypeGuid, 16);
  parts.push_back(ud);

  PartDef esp = {14, {}, kEspFirst, kEspLast, "baldur_esp"};
  std::memcpy(esp.typeGuid, kBaldurEspTypeGuid, 16);
  parts.push_back(esp);

  PartDef ux = {15, {}, kUxFirst, kUxLast, "unixnu"};
  std::memcpy(ux.typeGuid, kLinuxDataTypeGuid, 16);
  parts.push_back(ux);

  return parts;
}

bool runVerify(const FakeLun0 &disk, const BaldurEspVerifySpec &spec, BaldurEspWindow *out, const char **why) {
  std::vector<uint8_t> scratch(kBaldurVerifyScratchBytes, 0U);
  auto reader = [&](uint8_t lun, uint64_t lba, uint32_t count, void *dst) -> bool {
    return disk.read4k(lun, lba, count, dst);
  };
  return baldurVerifyEspPartition(spec, reader, scratch.data(), scratch.size(), out, why);
}

// 1. Valid 128G / 1G baldur_esp / ~322G unixnu layout + boundary sizes (256 MiB / 512 MiB / 1024 MiB)
void testValidLayouts() {
  FakeLun0 disk;
  disk.buildDualGpt(makeStandard128gEspParts());

  BaldurEspVerifySpec spec = {kRealLun0LastLba, true, kUxFirst, kUxLast, "unixnu"};
  BaldurEspWindow win = {};
  const char *why = nullptr;
  CHECK(runVerify(disk, spec, &win, &why), "standard 128G/1G/322G layout must pass");
  CHECK(win.verified && win.first == kEspFirst && win.blocks == kEspBlocks1G,
        "verified ESP geometry must match exact 1 GiB slot 14");

  // Minimum valid size: 256 MiB
  {
    auto parts = makeStandard128gEspParts();
    parts[4].lastLba = kEspFirst + kBaldurEspMinBlocks - 1ULL;
    disk.buildDualGpt(parts);
    CHECK(runVerify(disk, spec, &win, &why), "256 MiB baldur_esp must pass");
    CHECK(win.blocks == kBaldurEspMinBlocks, "256 MiB block count mismatch");
  }

  // Mid valid size: 512 MiB
  {
    auto parts = makeStandard128gEspParts();
    const uint64_t blocks512 = 512ULL * 256ULL;
    parts[4].lastLba = kEspFirst + blocks512 - 1ULL;
    disk.buildDualGpt(parts);
    CHECK(runVerify(disk, spec, &win, &why), "512 MiB baldur_esp must pass");
    CHECK(win.blocks == blocks512, "512 MiB block count mismatch");
  }
}

// 2. Missing baldur_esp (legacy single-OS / M4 partition table) -> rejected cleanly
void testMissingEsp() {
  FakeLun0 disk;
  auto parts = makeStandard128gEspParts();
  parts.erase(parts.begin() + 4);  // remove baldur_esp
  disk.buildDualGpt(parts);

  BaldurEspVerifySpec spec = {kRealLun0LastLba, true, kUxFirst, kUxLast, "unixnu"};
  BaldurEspWindow win = {};
  const char *why = nullptr;
  CHECK(!runVerify(disk, spec, &win, &why), "missing baldur_esp must be rejected");
  CHECK(!win.verified && win.blocks == 0, "rejected window must stay zeroed");
}

// 3. Wrong Partition Type GUID -> rejected
void testWrongTypeGuid() {
  FakeLun0 disk;
  BaldurEspVerifySpec spec = {kRealLun0LastLba, true, kUxFirst, kUxLast, "unixnu"};
  BaldurEspWindow win = {};
  const char *why = nullptr;

  // Linux Data GUID instead of EFI System Partition GUID
  {
    auto parts = makeStandard128gEspParts();
    std::memcpy(parts[4].typeGuid, kLinuxDataTypeGuid, 16);
    disk.buildDualGpt(parts);
    CHECK(!runVerify(disk, spec, &win, &why), "Linux Data Type GUID on baldur_esp must be rejected");
  }

  // Single-bit flip in ESP Type GUID
  {
    auto parts = makeStandard128gEspParts();
    parts[4].typeGuid[15] ^= 0x01U;
    disk.buildDualGpt(parts);
    CHECK(!runVerify(disk, spec, &win, &why), "1-bit flipped ESP Type GUID must be rejected");
  }
}

// 4. Size out of [256 MiB, 1024 MiB] -> rejected
void testSizeBounds() {
  FakeLun0 disk;
  BaldurEspVerifySpec spec = {kRealLun0LastLba, true, kUxFirst, kUxLast, "unixnu"};
  BaldurEspWindow win = {};
  const char *why = nullptr;

  // Too small: 256 MiB - 1 block
  {
    auto parts = makeStandard128gEspParts();
    parts[4].lastLba = kEspFirst + kBaldurEspMinBlocks - 2ULL;
    disk.buildDualGpt(parts);
    CHECK(!runVerify(disk, spec, &win, &why), "< 256 MiB baldur_esp must be rejected");
  }

  // Too large: 1024 MiB + 1 block (shift unixnu up by 1 block so no overlap)
  {
    auto parts = makeStandard128gEspParts();
    parts[4].lastLba = kEspFirst + kBaldurEspMaxBlocks;  // +1 block over 1024 MiB
    parts[5].firstLba = parts[4].lastLba + 1ULL;
    disk.buildDualGpt(parts);
    BaldurEspVerifySpec shiftedSpec = {kRealLun0LastLba, true, parts[5].firstLba, kUxLast, "unixnu"};
    CHECK(!runVerify(disk, shiftedSpec, &win, &why), "> 1024 MiB baldur_esp must be rejected");
  }
}

// 5. Overlap with unixnu / userdata / runtime root geometry / GPT guard margins -> rejected
void testOverlapsAndGuards() {
  FakeLun0 disk;
  BaldurEspWindow win = {};
  const char *why = nullptr;

  // Overlap with unixnu by 1 sector in GPT
  {
    auto parts = makeStandard128gEspParts();
    parts[5].firstLba = kEspLast;  // overlaps last block of baldur_esp
    disk.buildDualGpt(parts);
    BaldurEspVerifySpec spec = {kRealLun0LastLba, true, parts[5].firstLba, kUxLast, "unixnu"};
    CHECK(!runVerify(disk, spec, &win, &why), "baldur_esp overlapping unixnu in GPT must be rejected");
  }

  // Overlap with userdata by 1 sector in GPT
  {
    auto parts = makeStandard128gEspParts();
    parts[3].lastLba = kEspFirst;  // overlaps first block of baldur_esp
    disk.buildDualGpt(parts);
    BaldurEspVerifySpec spec = {kRealLun0LastLba, true, kUxFirst, kUxLast, "unixnu"};
    CHECK(!runVerify(disk, spec, &win, &why), "baldur_esp overlapping userdata in GPT must be rejected");
  }

  // Non-overlapping GPT, but runtime root geometry claims overlap with baldur_esp
  {
    disk.buildDualGpt(makeStandard128gEspParts());
    BaldurEspVerifySpec badRuntime = {kRealLun0LastLba, true, kEspLast, kUxLast, "unixnu"};
    CHECK(!runVerify(disk, badRuntime, &win, &why), "runtime root geometry overlapping baldur_esp must be rejected");
  }

  // Primary GPT guard: espFirst == 33 (< 34) even when FirstUsableLBA == 6
  {
    std::vector<PartDef> parts;
    PartDef esp = {0, {}, 33ULL, 33ULL + kBaldurEspMinBlocks - 1ULL, "baldur_esp"};
    std::memcpy(esp.typeGuid, kBaldurEspTypeGuid, 16);
    parts.push_back(esp);
    PartDef ux = {1, {}, kUxFirst, kUxLast, "unixnu"};
    std::memcpy(ux.typeGuid, kLinuxDataTypeGuid, 16);
    parts.push_back(ux);
    disk.buildDualGpt(parts);
    BaldurEspVerifySpec spec = {kRealLun0LastLba, true, kUxFirst, kUxLast, "unixnu"};
    CHECK(!runVerify(disk, spec, &win, &why), "espFirst < 34 must be rejected");
  }

  // Backup GPT tail guard: espLast == lunLastLba - 33 (inside trailing 33 sectors)
  {
    std::vector<PartDef> parts;
    PartDef ux = {0, {}, kUdFirst, kUdLast, "unixnu"};
    std::memcpy(ux.typeGuid, kLinuxDataTypeGuid, 16);
    parts.push_back(ux);
    const uint64_t badEspLast = kRealLun0LastLba - 33ULL;
    PartDef esp = {1, {}, badEspLast - kBaldurEspMinBlocks + 1ULL, badEspLast, "baldur_esp"};
    std::memcpy(esp.typeGuid, kBaldurEspTypeGuid, 16);
    parts.push_back(esp);
    disk.buildDualGpt(parts);
    BaldurEspVerifySpec spec = {kRealLun0LastLba, true, kUdFirst, kUdLast, "unixnu"};
    CHECK(!runVerify(disk, spec, &win, &why), "espLast within trailing 33 sectors must be rejected");
  }
}

// 6. Dual-GPT CRC32, primary/backup consistency, and name/duplicate checks
void testGptIntegrityAndNames() {
  FakeLun0 disk;
  BaldurEspVerifySpec spec = {kRealLun0LastLba, true, kUxFirst, kUxLast, "unixnu"};
  BaldurEspWindow win = {};
  const char *why = nullptr;

  // Corrupted primary GPT header CRC
  {
    disk.buildDualGpt(makeStandard128gEspParts());
    disk.block(1ULL)[16] ^= 0x80U;
    CHECK(!runVerify(disk, spec, &win, &why), "corrupted primary GPT header CRC must be rejected");
  }

  // Corrupted backup GPT header CRC
  {
    disk.buildDualGpt(makeStandard128gEspParts());
    disk.block(kRealLun0LastLba)[16] ^= 0x01U;
    CHECK(!runVerify(disk, spec, &win, &why), "corrupted backup GPT header CRC must be rejected");
  }

  // Backup entry array tampered (mismatches primary)
  {
    disk.buildDualGpt(makeStandard128gEspParts());
    const uint64_t bakEntriesLba = kRealLun0LastLba - kRealEntryBlocks;
    disk.block(bakEntriesLba)[14 * kBaldurGptEntrySize + 56] ^= 0x01U;
    CHECK(!runVerify(disk, spec, &win, &why), "tampered backup GPT entries must be rejected");
  }

  // Primary vs Backup Disk GUID mismatch (both with individually valid header CRCs)
  {
    disk.buildDualGpt(makeStandard128gEspParts());
    auto &bh = disk.block(kRealLun0LastLba);
    bh[56] ^= 0xFFU;
    putLe32(bh.data() + 16, baldurCrc32(bh.data(), kBaldurGptHeaderSize, true));
    CHECK(!runVerify(disk, spec, &win, &why), "primary/backup Disk GUID mismatch must be rejected");
  }

  // Prefix-trap name ("baldur_esp2") -> rejected
  {
    auto parts = makeStandard128gEspParts();
    parts[4].name = "baldur_esp2";
    disk.buildDualGpt(parts);
    CHECK(!runVerify(disk, spec, &win, &why), "baldur_esp2 must not match baldur_esp");
  }

  // Duplicate baldur_esp entries -> rejected
  {
    auto parts = makeStandard128gEspParts();
    parts[4].lastLba = kEspFirst + kBaldurEspMinBlocks - 1ULL;
    PartDef esp2 = {16, {}, parts[4].lastLba + 1ULL, parts[4].lastLba + kBaldurEspMinBlocks, "baldur_esp"};
    std::memcpy(esp2.typeGuid, kBaldurEspTypeGuid, 16);
    parts.push_back(esp2);
    disk.buildDualGpt(parts);
    CHECK(!runVerify(disk, spec, &win, &why), "duplicate baldur_esp partitions must be rejected");
  }
}

// 7. SCSI WRITE(10) FUA=1 & SYNCHRONIZE CACHE(10) gate + LBA/byte alignment bounds
void testScsiGateAndIoBounds() {
  auto makeWrite10 = [](uint64_t lba, uint16_t blocks, uint8_t flags) {
    return std::vector<uint8_t>{
        0x2au, flags,
        static_cast<uint8_t>(lba >> 24), static_cast<uint8_t>(lba >> 16),
        static_cast<uint8_t>(lba >> 8), static_cast<uint8_t>(lba),
        0x00u, static_cast<uint8_t>(blocks >> 8), static_cast<uint8_t>(blocks), 0x00u,
    };
  };
  const uint8_t syncCdb[10] = {0x35u, 0, 0, 0, 0, 0, 0, 0, 0, 0};

  // Valid writes inside [kEspFirst, kEspFirst + kEspBlocks1G) with FUA=1 (0x08)
  auto cFirst = makeWrite10(kEspFirst, 1, 0x08u);
  CHECK(baldurEspWriteCommand(true, kEspFirst, kEspBlocks1G, 0u, cFirst.data(), 10u, 1u, 4096u),
        "FUA=1 write at espFirst must be allowed");

  auto cLast = makeWrite10(kEspLast, 1, 0x08u);
  CHECK(baldurEspWriteCommand(true, kEspFirst, kEspBlocks1G, 0u, cLast.data(), 10u, 1u, 4096u),
        "FUA=1 write at espLast must be allowed");

  auto cChunk = makeWrite10(kEspFirst + 100ULL, 28, 0x08u);
  CHECK(baldurEspWriteCommand(true, kEspFirst, kEspBlocks1G, 0u, cChunk.data(), 10u, 1u, 28u * 4096u),
        "FUA=1 112 KiB chunk inside ESP must be allowed");

  // SYNCHRONIZE CACHE(10) on LUN 0 allowed when open
  CHECK(baldurEspWriteCommand(true, kEspFirst, kEspBlocks1G, 0u, syncCdb, 10u, 0u, 0u),
        "LUN 0 SYNCHRONIZE CACHE(10) must be allowed");

  // Closed gate rejects everything
  CHECK(!baldurEspWriteCommand(false, kEspFirst, kEspBlocks1G, 0u, cFirst.data(), 10u, 1u, 4096u),
        "closed gate must reject WRITE(10)");
  CHECK(!baldurEspWriteCommand(false, kEspFirst, kEspBlocks1G, 0u, syncCdb, 10u, 0u, 0u),
        "closed gate must reject SYNCHRONIZE CACHE(10)");

  // FUA=0 MUST be rejected
  auto cNoFua = makeWrite10(kEspFirst, 1, 0x00u);
  CHECK(!baldurEspWriteCommand(true, kEspFirst, kEspBlocks1G, 0u, cNoFua.data(), 10u, 1u, 4096u),
        "FUA=0 write to baldur_esp must be rejected");

  // Wrong LUN (LUN 4) MUST be rejected
  CHECK(!baldurEspWriteCommand(true, kEspFirst, kEspBlocks1G, 4u, cFirst.data(), 10u, 1u, 4096u),
        "LUN 4 write must be rejected by baldur_esp gate");
  CHECK(!baldurEspWriteCommand(true, kEspFirst, kEspBlocks1G, 4u, syncCdb, 10u, 0u, 0u),
        "LUN 4 sync must be rejected by baldur_esp gate");

  // Out-of-bounds LBA writes MUST be rejected (before espFirst, after espLast, straddling end, GPT LBA 1)
  auto cBefore = makeWrite10(kEspFirst - 1ULL, 1, 0x08u);
  CHECK(!baldurEspWriteCommand(true, kEspFirst, kEspBlocks1G, 0u, cBefore.data(), 10u, 1u, 4096u),
        "write at espFirst - 1 (userdata) must be rejected");

  auto cAfter = makeWrite10(kEspLast + 1ULL, 1, 0x08u);
  CHECK(!baldurEspWriteCommand(true, kEspFirst, kEspBlocks1G, 0u, cAfter.data(), 10u, 1u, 4096u),
        "write at espLast + 1 (unixnu) must be rejected");

  auto cStraddle = makeWrite10(kEspLast, 2, 0x08u);
  CHECK(!baldurEspWriteCommand(true, kEspFirst, kEspBlocks1G, 0u, cStraddle.data(), 10u, 1u, 8192u),
        "write straddling espLast into unixnu must be rejected");

  auto cGpt = makeWrite10(1ULL, 1, 0x08u);
  CHECK(!baldurEspWriteCommand(true, kEspFirst, kEspBlocks1G, 0u, cGpt.data(), 10u, 1u, 4096u),
        "write to LBA 1 (primary GPT) must be rejected");

  // Non-4K byte transfer length rejected
  CHECK(!baldurEspWriteCommand(true, kEspFirst, kEspBlocks1G, 0u, cFirst.data(), 10u, 1u, 512u),
        "512-byte transfer must be rejected");

  // Byte/block I/O bounds & 4 KiB alignment validation
  const uint64_t totalBytes = kEspBlocks1G * 4096ULL;
  uint64_t relLba = 0;
  uint32_t secs = 0;
  CHECK(baldurEspValidateByteIo(true, kEspBlocks1G, 0, 4096ULL, &relLba, &secs) &&
            relLba == 0ULL && secs == 1U,
        "aligned 4 KiB I/O at offset 0 must pass");
  CHECK(baldurEspValidateByteIo(true, kEspBlocks1G, static_cast<int64_t>(totalBytes - 4096ULL),
                                4096ULL, &relLba, &secs) &&
            relLba == kEspBlocks1G - 1ULL && secs == 1U,
        "aligned 4 KiB I/O at final block must pass");

  // Unaligned offset / length -> rejected
  CHECK(!baldurEspValidateByteIo(true, kEspBlocks1G, 512, 4096ULL), "unaligned offset 512 must be rejected");
  CHECK(!baldurEspValidateByteIo(true, kEspBlocks1G, 4095, 4096ULL), "unaligned offset 4095 must be rejected");
  CHECK(!baldurEspValidateByteIo(true, kEspBlocks1G, 0, 512ULL), "unaligned length 512 must be rejected");
  CHECK(!baldurEspValidateByteIo(true, kEspBlocks1G, 0, 4097ULL), "unaligned length 4097 must be rejected");
  CHECK(!baldurEspValidateByteIo(true, kEspBlocks1G, -4096, 4096ULL), "negative offset must be rejected");
  CHECK(!baldurEspValidateByteIo(true, kEspBlocks1G, 0, 0ULL), "zero length must be rejected");

  // Out-of-bounds offset / straddling end -> rejected
  CHECK(!baldurEspValidateByteIo(true, kEspBlocks1G, static_cast<int64_t>(totalBytes), 4096ULL),
        "offset == totalBytes must be rejected");
  CHECK(!baldurEspValidateByteIo(true, kEspBlocks1G, static_cast<int64_t>(totalBytes - 4096ULL), 8192ULL),
        "straddling end byte I/O must be rejected");
  CHECK(!baldurEspValidateBlockRange(true, kEspBlocks1G, kEspBlocks1G, 1U),
        "relLba == espBlocks must be rejected");
  CHECK(!baldurEspValidateBlockRange(true, kEspBlocks1G, kEspBlocks1G - 1ULL, 2U),
        "straddling block range must be rejected");
  CHECK(!baldurEspValidateBlockRange(true, kEspBlocks1G, UINT64_MAX, 1U),
        "overflowing relLba must be rejected");
  CHECK(!baldurEspValidateBlockRange(false, kEspBlocks1G, 0ULL, 1U),
        "closed block range must be rejected");
}

}  // namespace

int main() {
  testValidLayouts();
  testMissingEsp();
  testWrongTypeGuid();
  testSizeBounds();
  testOverlapsAndGuards();
  testGptIntegrityAndNames();
  testScsiGateAndIoBounds();
  std::printf("PASS: all baldur_esp Dual-GPT, non-overlap, 4K alignment & SCSI FUA=1 gate tests passed.\n");
  return 0;
}
