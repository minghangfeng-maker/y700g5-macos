#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""
Verified Qualcomm EDL (9008) Firehose LUN 0 GPT partitioner & streaming flasher
for Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur, 512 GB UFS).

Actions (mutually exclusive):
  --partition-128g-esp : Requires --confirm-wipe-userdata.
                         Validates original LUN 0 primary & backup GPTs, saves
                         backups without overwriting existing backups, preserves
                         stock slots 0..12 untouched, sets:
                           - slot 13 `userdata`   : exact 128.000000 GiB
                           - slot 14 `baldur_esp` : exact   1.000000 GiB (EFI System Partition)
                           - slot 15 `unixnu`     : ~321.93 GiB (Linux Data)
                         Supports both fresh stock LUN 0 and re-partitioning an
                         already-M4-split LUN 0 (`userdata` + `unixnu`).
                         Writes & verifies BACKUP GPT first, then PRIMARY GPT,
                         then wipes userdata head/tail, metadata, baldur_esp head,
                         and unixnu head.
  --partition-128g     : Legacy M4 split (128 GiB `userdata` + ~322.93 GiB `unixnu`).
                         Requires --confirm-wipe-userdata.
  --flash-esp PATH     : Locate `baldur_esp` dynamically by GPT name + ESP GUID,
                         verify PATH is a 4096-byte-sector FAT32 image with 0x55AA
                         boot signature, stream to LUN 0, and SHA-256 verify head + tail.
  --flash-unixnu PATH  : Validate SHNGROOT v2 header + SHA-256, stream directly to
                         LUN 0 `unixnu` partition with exact-length read loop, and
                         SHA-256 verify head + tail sectors via readback.
  --restore-gpt DIR    : Validate and restore backed-up LUN 0 backup + primary GPTs
                         from DIR (backup-first write + SHA-256 readback verify).
  --self-test          : Pure-memory offline verification suite using the stock
                         TB323FU LUN 0 GPT dump (no EDL hardware required).
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import struct
import sys
import tempfile
import time
import uuid
import zlib
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
ROOT_DIR = SCRIPT_DIR.parent

SECTOR_SIZE = 4096
LUN0 = 0
ALIGN_1MIB_SECTORS = (1024 * 1024) // SECTOR_SIZE             # 256 sectors (1 MiB)
GIB_1_SECTORS = (1 * 1024 * 1024 * 1024) // SECTOR_SIZE       # 262,144 sectors (1.000000 GiB)
GIB_128_SECTORS = (128 * 1024 * 1024 * 1024) // SECTOR_SIZE   # 33,554,432 sectors (128.000000 GiB)

EFI_SYSTEM_TYPE_GUID = uuid.UUID("C12A7328-F81F-11D2-BA4B-00A0C93EC93B").bytes_le
LINUX_DATA_TYPE_GUID = uuid.UUID("0FC63DAF-8483-4772-8E79-3D69D8477DE4").bytes_le

_RO_MOD = None


def _load_ro():
    global _RO_MOD
    if _RO_MOD is None:
        ro_path = SCRIPT_DIR / "win-edl-readonly.py"
        ro_spec = importlib.util.spec_from_file_location("win_edl_readonly", ro_path)
        if ro_spec is None or ro_spec.loader is None:
            raise RuntimeError(f"Cannot load {ro_path}")
        mod = importlib.util.module_from_spec(ro_spec)
        ro_spec.loader.exec_module(mod)
        _RO_MOD = mod
    return _RO_MOD


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def fh_program_raw(usb, lun: int, start_sector: int, data_padded: bytes, max_payload: int) -> None:
    assert len(data_padded) % SECTOR_SIZE == 0
    num_sectors = len(data_padded) // SECTOR_SIZE
    xml = (
        f'<program SECTOR_SIZE_IN_BYTES="{SECTOR_SIZE}" num_partition_sectors="{num_sectors}" '
        f'physical_partition_number="{lun}" start_sector="{start_sector}" read_back_verify="0" />'
    )
    payload = ('<?xml version="1.0" encoding="UTF-8" ?>\n<data>\n' + xml + "\n</data>\n").encode("utf-8")
    usb.write(payload, timeout_ms=10000, zlp=True)

    hdr = ""
    deadline = time.time() + 10.0
    while time.time() < deadline:
        chunk = usb.read_nonempty(16384, timeout_ms=5000)
        if chunk is None:
            continue
        txt = chunk.decode("utf-8", errors="replace")
        hdr += txt
        if 'value="NAK"' in txt:
            raise RuntimeError(f"Firehose NAK on <program> lun={lun} start={start_sector}: {hdr}")
        if 'rawmode="true"' in txt or 'value="ACK"' in txt:
            break
    else:
        raise RuntimeError(f"Timeout waiting rawmode ACK lun={lun} start={start_sector}: {hdr}")

    sent = 0
    total = len(data_padded)
    while sent < total:
        step = min(total - sent, max_payload)
        usb.write(data_padded[sent : sent + step], timeout_ms=30000, zlp=True)
        sent += step

    tail = ""
    deadline = time.time() + 30.0
    while time.time() < deadline:
        chunk = usb.read_nonempty(16384, timeout_ms=5000)
        if chunk is None:
            continue
        txt = chunk.decode("utf-8", errors="replace")
        tail += txt
        if 'value="NAK"' in txt:
            raise RuntimeError(f"Firehose NAK after data lun={lun} start={start_sector}: {tail}")
        if 'value="ACK"' in txt:
            return
    raise RuntimeError(f"Timeout waiting final ACK lun={lun} start={start_sector}: {tail}")


def fh_read_bytes(usb, lun: int, start_sector: int, num_sectors: int) -> bytes:
    ro = _load_ro()
    with tempfile.NamedTemporaryFile(delete=False) as tf:
        p = Path(tf.name)
    try:
        ro.fh_read_sectors(usb, lun, start_sector, num_sectors, p)
        return p.read_bytes()
    finally:
        try:
            p.unlink()
        except OSError:
            pass


# --------------------------------------------------------------------------
# Dual-GPT validation & construction
# --------------------------------------------------------------------------

def validate_dual_gpt(
    prim_hdr_bytes: bytes,
    prim_entries_bytes: bytes,
    bkp_hdr_bytes: bytes,
    bkp_entries_bytes: bytes,
) -> dict:
    """Strictly validate BOTH primary and backup GPT headers and entry tables."""
    if len(prim_hdr_bytes) != SECTOR_SIZE or len(bkp_hdr_bytes) != SECTOR_SIZE:
        raise RuntimeError(
            f"GPT header buffers must be {SECTOR_SIZE} B: "
            f"primary={len(prim_hdr_bytes)} backup={len(bkp_hdr_bytes)}"
        )
    if prim_hdr_bytes[:8] != b"EFI PART" or bkp_hdr_bytes[:8] != b"EFI PART":
        raise RuntimeError("Invalid GPT header signature (missing 'EFI PART')")

    p_hdr_size, p_hdr_crc = struct.unpack_from("<II", prim_hdr_bytes, 12)
    b_hdr_size, b_hdr_crc = struct.unpack_from("<II", bkp_hdr_bytes, 12)
    if p_hdr_size < 92 or p_hdr_size > SECTOR_SIZE or b_hdr_size != p_hdr_size:
        raise RuntimeError(f"Invalid GPT header size: primary={p_hdr_size} backup={b_hdr_size}")

    for label, raw_h, expected_crc in (
        ("primary", prim_hdr_bytes, p_hdr_crc),
        ("backup", bkp_hdr_bytes, b_hdr_crc),
    ):
        chk = bytearray(raw_h[:p_hdr_size])
        struct.pack_into("<I", chk, 16, 0)
        got_crc = zlib.crc32(bytes(chk)) & 0xFFFFFFFF
        if got_crc != expected_crc:
            raise RuntimeError(
                f"Input {label} GPT header CRC32 mismatch: got 0x{got_crc:08x}, expected 0x{expected_crc:08x}"
            )

    p_my_lba, p_alt_lba, p_first_u, p_last_u = struct.unpack_from("<QQQQ", prim_hdr_bytes, 24)
    b_my_lba, b_alt_lba, b_first_u, b_last_u = struct.unpack_from("<QQQQ", bkp_hdr_bytes, 24)
    p_disk_guid = prim_hdr_bytes[56:72]
    b_disk_guid = bkp_hdr_bytes[56:72]
    p_ent_lba, p_num_ent, p_ent_sz, p_ent_crc = struct.unpack_from("<QIII", prim_hdr_bytes, 72)
    b_ent_lba, b_num_ent, b_ent_sz, b_ent_crc = struct.unpack_from("<QIII", bkp_hdr_bytes, 72)

    if p_my_lba != 1:
        raise RuntimeError(f"Primary GPT my_lba={p_my_lba} != 1")
    if b_my_lba != p_alt_lba or b_alt_lba != 1:
        raise RuntimeError(
            f"Primary/Backup LBA cross-link mismatch: primary(my={p_my_lba}, alt={p_alt_lba}) "
            f"vs backup(my={b_my_lba}, alt={b_alt_lba})"
        )
    if p_first_u != b_first_u or p_last_u != b_last_u or p_first_u >= p_last_u:
        raise RuntimeError(
            f"Usable LBA range invalid/mismatched: primary=[{p_first_u}..{p_last_u}] "
            f"backup=[{b_first_u}..{b_last_u}]"
        )
    if p_alt_lba <= p_last_u:
        raise RuntimeError(f"Backup GPT alt_lba={p_alt_lba} <= last_usable_lba={p_last_u}")
    if p_disk_guid != b_disk_guid:
        raise RuntimeError("Primary and Backup GPT Disk GUID mismatch")
    if p_num_ent == 0 or p_num_ent != b_num_ent:
        raise RuntimeError(f"GPT num_entries invalid/mismatched: primary={p_num_ent} backup={b_num_ent}")
    if p_ent_sz != b_ent_sz or p_ent_sz < 128 or p_ent_sz > 4096 or (p_ent_sz % 128) != 0:
        raise RuntimeError(f"Invalid GPT entry size: primary={p_ent_sz} backup={b_ent_sz}")
    if p_ent_crc != b_ent_crc:
        raise RuntimeError(
            f"Primary/Backup entries CRC32 header mismatch: 0x{p_ent_crc:08x} vs 0x{b_ent_crc:08x}"
        )

    table_len = p_num_ent * p_ent_sz
    entry_sectors = (table_len + SECTOR_SIZE - 1) // SECTOR_SIZE
    if p_ent_lba < 2 or p_ent_lba + entry_sectors > p_first_u:
        raise RuntimeError(
            f"Primary partition entries [{p_ent_lba}..{p_ent_lba + entry_sectors - 1}] "
            f"collide with header/usable range (first_usable={p_first_u})"
        )
    if b_ent_lba <= p_last_u or b_ent_lba + entry_sectors > p_alt_lba:
        raise RuntimeError(
            f"Backup partition entries [{b_ent_lba}..{b_ent_lba + entry_sectors - 1}] "
            f"out of bounds (last_usable={p_last_u}, alt_lba={p_alt_lba})"
        )
    if len(prim_entries_bytes) < table_len or len(bkp_entries_bytes) < table_len:
        raise RuntimeError(
            f"Truncated GPT partition entry array: need {table_len} B, "
            f"got primary={len(prim_entries_bytes)} backup={len(bkp_entries_bytes)}"
        )

    p_tbl = prim_entries_bytes[:table_len]
    b_tbl = bkp_entries_bytes[:table_len]
    if p_tbl != b_tbl:
        raise RuntimeError("Primary and Backup GPT partition entry arrays differ!")
    got_ent_crc = zlib.crc32(p_tbl) & 0xFFFFFFFF
    if got_ent_crc != p_ent_crc:
        raise RuntimeError(
            f"GPT partition array CRC32 mismatch: got 0x{got_ent_crc:08x}, expected 0x{p_ent_crc:08x}"
        )

    partitions: list[dict] = []
    free_slots: list[int] = []
    seen_names: set[str] = set()
    spans: list[tuple[int, int, str]] = []

    for i in range(p_num_ent):
        off = i * p_ent_sz
        ent = p_tbl[off : off + p_ent_sz]
        if ent[:16] == b"\x00" * 16:
            free_slots.append(i)
            continue
        p_first, p_last, p_flags = struct.unpack_from("<QQQ", ent, 32)
        if p_first > p_last or p_first < p_first_u or p_last > p_last_u:
            raise RuntimeError(
                f"GPT entry #{i} LBA range [{p_first}..{p_last}] outside usable [{p_first_u}..{p_last_u}]"
            )
        name = ent[56:128].decode("utf-16le", errors="strict").split("\x00", 1)[0]
        if not name:
            raise RuntimeError(f"GPT entry #{i} has an empty partition name")
        if name in seen_names:
            raise RuntimeError(f"Duplicate GPT partition name: {name!r}")
        seen_names.add(name)
        spans.append((p_first, p_last, name))
        partitions.append({
            "slot": i,
            "name": name,
            "type_guid": ent[0:16],
            "unique_guid": ent[16:32],
            "first_lba": p_first,
            "last_lba": p_last,
            "flags": p_flags,
        })

    spans.sort()
    for idx in range(1, len(spans)):
        prev_s, prev_e, prev_n = spans[idx - 1]
        cur_s, cur_e, cur_n = spans[idx]
        if cur_s <= prev_e:
            raise RuntimeError(
                f"Overlapping GPT partitions: {prev_n}[{prev_s}..{prev_e}] vs {cur_n}[{cur_s}..{cur_e}]"
            )

    return {
        "hdr_size": p_hdr_size,
        "my_lba": p_my_lba,
        "alt_lba": p_alt_lba,
        "first_usable": p_first_u,
        "last_usable": p_last_u,
        "part_entry_lba": p_ent_lba,
        "bkp_entry_lba": b_ent_lba,
        "num_entries": p_num_ent,
        "entry_size": p_ent_sz,
        "entry_sectors": entry_sectors,
        "partitions": partitions,
        "free_slots": free_slots,
    }


def _recompute_gpt_headers(
    prim_hdr_bytes: bytes,
    bkp_hdr_bytes: bytes,
    entries_bytes: bytes,
    hdr_size: int,
    num_entries: int,
    entry_size: int,
) -> tuple[bytes, bytes]:
    table_bytes = bytes(entries_bytes[: num_entries * entry_size])
    entries_crc = zlib.crc32(table_bytes) & 0xFFFFFFFF

    ph = bytearray(prim_hdr_bytes)
    struct.pack_into("<I", ph, 88, entries_crc)
    struct.pack_into("<I", ph, 16, 0)
    struct.pack_into("<I", ph, 16, zlib.crc32(bytes(ph[:hdr_size])) & 0xFFFFFFFF)

    bh = bytearray(bkp_hdr_bytes)
    struct.pack_into("<I", bh, 88, entries_crc)
    struct.pack_into("<I", bh, 16, 0)
    struct.pack_into("<I", bh, 16, zlib.crc32(bytes(bh[:hdr_size])) & 0xFFFFFFFF)
    return bytes(ph), bytes(bh)


def _make_gpt_entry(entry_size: int, type_guid: bytes, first_lba: int, last_lba: int, name: str) -> bytes:
    ent = bytearray(entry_size)
    ent[0:16] = type_guid
    ent[16:32] = uuid.uuid4().bytes_le
    struct.pack_into("<QQQ", ent, 32, first_lba, last_lba, 0)
    name_utf16 = name.encode("utf-16le")
    if len(name_utf16) > 72:
        raise RuntimeError(f"GPT partition name too long: {name!r}")
    ent[56 : 56 + len(name_utf16)] = name_utf16
    return bytes(ent)


def build_updated_gpts(
    prim_hdr_bytes: bytes,
    entries_bytes: bytes,
    bkp_hdr_bytes: bytes,
    bkp_entries_bytes: bytes | None = None,
) -> tuple[bytes, bytes, bytes, dict]:
    """Legacy M4 split: shrink userdata -> 128.00 GiB and append unixnu in next free slot."""
    if bkp_entries_bytes is None:
        bkp_entries_bytes = entries_bytes
    meta = validate_dual_gpt(prim_hdr_bytes, entries_bytes, bkp_hdr_bytes, bkp_entries_bytes)

    by_name = {p["name"]: p for p in meta["partitions"]}
    if "userdata" not in by_name:
        raise RuntimeError("LUN 0 GPT has no 'userdata' partition")
    if "unixnu" in by_name:
        raise RuntimeError(f"LUN 0 GPT already has a 'unixnu' partition at slot {by_name['unixnu']['slot']}")
    if "baldur_esp" in by_name:
        raise RuntimeError(f"LUN 0 GPT already has a 'baldur_esp' partition at slot {by_name['baldur_esp']['slot']}")
    if not meta["free_slots"]:
        raise RuntimeError("LUN 0 GPT has no free partition slot")

    ud = by_name["userdata"]
    for p in meta["partitions"]:
        if p["name"] != "userdata" and p["last_lba"] >= ud["first_lba"]:
            raise RuntimeError(
                f"Partition {p['name']!r} [{p['first_lba']}..{p['last_lba']}] is not before userdata "
                f"[{ud['first_lba']}..{ud['last_lba']}]; refusing non-tail userdata split"
            )

    ud_first = ud["first_lba"]
    ud_last_orig = ud["last_lba"]
    ud_orig_sectors = ud_last_orig - ud_first + 1
    if ud_orig_sectors <= GIB_128_SECTORS + ALIGN_1MIB_SECTORS:
        raise RuntimeError(f"Original userdata ({ud_orig_sectors} sectors) too small to shrink to 128 GiB")

    ud_last_new = ud_first + GIB_128_SECTORS - 1
    ux_first = ((ud_last_new + 1 + ALIGN_1MIB_SECTORS - 1) // ALIGN_1MIB_SECTORS) * ALIGN_1MIB_SECTORS
    ux_last = min(ud_last_orig, meta["last_usable"])
    if ux_first >= ux_last:
        raise RuntimeError("Invalid geometry after 128 GiB userdata shrink")

    entry_size = meta["entry_size"]
    entries = bytearray(entries_bytes)
    struct.pack_into("<Q", entries, ud["slot"] * entry_size + 40, ud_last_new)

    ux_slot = meta["free_slots"][0]
    entries[ux_slot * entry_size : (ux_slot + 1) * entry_size] = _make_gpt_entry(
        entry_size, LINUX_DATA_TYPE_GUID, ux_first, ux_last, "unixnu"
    )

    new_ent = bytes(entries)
    new_ph, new_bh = _recompute_gpt_headers(
        prim_hdr_bytes, bkp_hdr_bytes, new_ent, meta["hdr_size"], meta["num_entries"], entry_size
    )
    validate_dual_gpt(new_ph, new_ent, new_bh, new_ent)

    info = {
        "my_lba": meta["my_lba"],
        "alt_lba": meta["alt_lba"],
        "part_entry_lba": meta["part_entry_lba"],
        "bkp_entry_lba": meta["bkp_entry_lba"],
        "entry_sectors": meta["entry_sectors"],
        "userdata_slot": ud["slot"],
        "userdata_first": ud_first,
        "userdata_last_orig": ud_last_orig,
        "userdata_last_new": ud_last_new,
        "unixnu_slot": ux_slot,
        "unixnu_first": ux_first,
        "unixnu_last": ux_last,
    }
    return new_ph, new_ent, new_bh, info


def build_updated_gpts_128g_esp(
    prim_hdr_bytes: bytes,
    entries_bytes: bytes,
    bkp_hdr_bytes: bytes,
    bkp_entries_bytes: bytes | None = None,
) -> tuple[bytes, bytes, bytes, dict]:
    """M12b split: 128.00 GiB `userdata` + 1.00 GiB `baldur_esp` (ESP) + ~321.93 GiB `unixnu`.

    Accepts BOTH:
      1. Fresh stock LUN 0 (stock slots 0..12 + tail `userdata`), and
      2. Already-M4-partitioned LUN 0 (stock slots 0..12 + `userdata` + tail `unixnu`).
    Preserves stock slots 0..12 untouched and preserves `userdata` start LBA,
    type GUID, unique GUID, and flags.
    """
    if bkp_entries_bytes is None:
        bkp_entries_bytes = entries_bytes
    meta = validate_dual_gpt(prim_hdr_bytes, entries_bytes, bkp_hdr_bytes, bkp_entries_bytes)

    by_name = {p["name"]: p for p in meta["partitions"]}
    if "userdata" not in by_name:
        raise RuntimeError("LUN 0 GPT has no 'userdata' partition")
    if "baldur_esp" in by_name:
        raise RuntimeError(
            f"LUN 0 GPT already has a 'baldur_esp' partition at slot {by_name['baldur_esp']['slot']}"
        )

    ud = by_name["userdata"]
    existing_ux = by_name.get("unixnu")
    if existing_ux is not None:
        if existing_ux["first_lba"] <= ud["last_lba"]:
            raise RuntimeError(
                f"Existing 'unixnu' [{existing_ux['first_lba']}..{existing_ux['last_lba']}] "
                f"must follow 'userdata' [{ud['first_lba']}..{ud['last_lba']}]"
            )
        tail_last = existing_ux["last_lba"]
        repartition_mode = "m4-upgrade"
    else:
        tail_last = ud["last_lba"]
        repartition_mode = "stock-fresh"

    for p in meta["partitions"]:
        if p["name"] in ("userdata", "unixnu"):
            continue
        if p["last_lba"] >= ud["first_lba"]:
            raise RuntimeError(
                f"Partition {p['name']!r} [{p['first_lba']}..{p['last_lba']}] is not before userdata "
                f"[{ud['first_lba']}..{tail_last}]; refusing non-tail split"
            )

    ud_first = ud["first_lba"]
    total_tail_sectors = tail_last - ud_first + 1
    min_required_sectors = GIB_128_SECTORS + ALIGN_1MIB_SECTORS + GIB_1_SECTORS + GIB_1_SECTORS
    if total_tail_sectors < min_required_sectors:
        raise RuntimeError(
            f"Available tail span ({total_tail_sectors} sectors) too small for "
            f"128 GiB userdata + 1 GiB baldur_esp + unixnu"
        )

    ud_last_new = ud_first + GIB_128_SECTORS - 1
    esp_first = ((ud_last_new + 1 + ALIGN_1MIB_SECTORS - 1) // ALIGN_1MIB_SECTORS) * ALIGN_1MIB_SECTORS
    esp_last = esp_first + GIB_1_SECTORS - 1
    ux_first = ((esp_last + 1 + ALIGN_1MIB_SECTORS - 1) // ALIGN_1MIB_SECTORS) * ALIGN_1MIB_SECTORS
    ux_last = min(tail_last, meta["last_usable"])
    if not (ud_first <= ud_last_new < esp_first <= esp_last < ux_first <= ux_last):
        raise RuntimeError("Computed 128G/1G/unixnu LBA layout is inconsistent")

    if existing_ux is not None:
        if len(meta["free_slots"]) < 1:
            raise RuntimeError("LUN 0 GPT needs at least 1 free slot to add baldur_esp")
        esp_slot = existing_ux["slot"]
        ux_slot = meta["free_slots"][0]
    else:
        if len(meta["free_slots"]) < 2:
            raise RuntimeError("LUN 0 GPT needs at least 2 free slots for baldur_esp + unixnu")
        esp_slot = meta["free_slots"][0]
        ux_slot = meta["free_slots"][1]

    entry_size = meta["entry_size"]
    entries = bytearray(entries_bytes)

    # Update userdata last_lba only (preserves start, type GUID, unique GUID, flags, name)
    struct.pack_into("<Q", entries, ud["slot"] * entry_size + 40, ud_last_new)

    # Populate baldur_esp (EFI System Partition, 1.000000 GiB) and unixnu (Linux Data)
    entries[esp_slot * entry_size : (esp_slot + 1) * entry_size] = _make_gpt_entry(
        entry_size, EFI_SYSTEM_TYPE_GUID, esp_first, esp_last, "baldur_esp"
    )
    entries[ux_slot * entry_size : (ux_slot + 1) * entry_size] = _make_gpt_entry(
        entry_size, LINUX_DATA_TYPE_GUID, ux_first, ux_last, "unixnu"
    )

    new_ent = bytes(entries)
    new_ph, new_bh = _recompute_gpt_headers(
        prim_hdr_bytes, bkp_hdr_bytes, new_ent, meta["hdr_size"], meta["num_entries"], entry_size
    )
    validate_dual_gpt(new_ph, new_ent, new_bh, new_ent)

    info = {
        "mode": repartition_mode,
        "my_lba": meta["my_lba"],
        "alt_lba": meta["alt_lba"],
        "part_entry_lba": meta["part_entry_lba"],
        "bkp_entry_lba": meta["bkp_entry_lba"],
        "entry_sectors": meta["entry_sectors"],
        "userdata_slot": ud["slot"],
        "userdata_first": ud_first,
        "userdata_last_orig": ud["last_lba"],
        "userdata_last_new": ud_last_new,
        "esp_slot": esp_slot,
        "esp_first": esp_first,
        "esp_last": esp_last,
        "unixnu_slot": ux_slot,
        "unixnu_first": ux_first,
        "unixnu_last": ux_last,
    }
    return new_ph, new_ent, new_bh, info


# --------------------------------------------------------------------------
# Backup dir hygiene, backup-first GPT write, and image validation
# --------------------------------------------------------------------------

def prepare_backup_dir(backup_dir: Path, force_overwrite: bool = False) -> Path:
    """Return a safe backup directory; never overwrite existing backups unless forced."""
    if not backup_dir.exists():
        backup_dir.mkdir(parents=True, exist_ok=True)
        return backup_dir
    existing_items = list(backup_dir.iterdir())
    if not existing_items or force_overwrite:
        return backup_dir
    stamp = time.strftime("%Y%m%d-%H%M%S")
    candidate = backup_dir.parent / f"{backup_dir.name}-{stamp}"
    suffix = 1
    while candidate.exists():
        candidate = backup_dir.parent / f"{backup_dir.name}-{stamp}-{suffix}"
        suffix += 1
    candidate.mkdir(parents=True, exist_ok=False)
    print(
        f"[BACKUP] {backup_dir} is non-empty; preserving it and writing new backup to {candidate}",
        flush=True,
    )
    return candidate


def save_verified_gpt_backup(
    backup_dir: Path,
    prim_hdr: bytes,
    prim_entries: bytes,
    bkp_hdr: bytes,
    bkp_entries: bytes,
    force_overwrite: bool = False,
) -> Path:
    """Validate GPTs first, then write & verify backup files into a non-destructive directory."""
    validate_dual_gpt(prim_hdr, prim_entries, bkp_hdr, bkp_entries)
    out_dir = prepare_backup_dir(backup_dir, force_overwrite=force_overwrite)
    files = {
        "lun0_primary_hdr.bin": prim_hdr,
        "lun0_primary_entries.bin": prim_entries,
        "lun0_backup_hdr.bin": bkp_hdr,
        "lun0_backup_entries.bin": bkp_entries,
    }
    sums = []
    for fname, blob in files.items():
        dst = out_dir / fname
        dst.write_bytes(blob)
        if dst.read_bytes() != blob:
            raise RuntimeError(f"Backup verification failed for {dst}")
        sums.append(f"{sha256_bytes(blob)}  {fname}")
    (out_dir / "SHA256SUMS.txt").write_text("\n".join(sums) + "\n", encoding="utf-8")
    print(f"[BACKUP] Saved & verified original LUN 0 primary & backup GPTs to {out_dir}", flush=True)
    return out_dir


def write_and_verify_dual_gpt(
    usb,
    max_payload: int,
    new_ph: bytes,
    new_ent: bytes,
    new_bh: bytes,
    part_entry_lba: int,
    bkp_entry_lba: int,
    alt_lba: int,
    entry_sectors: int,
    *,
    program_fn=fh_program_raw,
    read_fn=fh_read_bytes,
) -> None:
    """Power-loss-safer backup-first GPT commit: write & verify BACKUP before PRIMARY."""
    # 1. Write & readback-verify BACKUP GPT entries + header FIRST
    program_fn(usb, LUN0, bkp_entry_lba, new_ent, max_payload)
    program_fn(usb, LUN0, alt_lba, new_bh, max_payload)
    rb_be = read_fn(usb, LUN0, bkp_entry_lba, entry_sectors)
    rb_bh = read_fn(usb, LUN0, alt_lba, 1)
    if sha256_bytes(rb_be) != sha256_bytes(new_ent) or sha256_bytes(rb_bh) != sha256_bytes(new_bh):
        raise RuntimeError("LUN 0 BACKUP GPT readback verification FAILED before touching primary GPT!")

    # 2. Write & readback-verify PRIMARY GPT entries + header SECOND
    program_fn(usb, LUN0, part_entry_lba, new_ent, max_payload)
    program_fn(usb, LUN0, 1, new_ph, max_payload)
    rb_pe = read_fn(usb, LUN0, part_entry_lba, entry_sectors)
    rb_ph = read_fn(usb, LUN0, 1, 1)
    if sha256_bytes(rb_pe) != sha256_bytes(new_ent) or sha256_bytes(rb_ph) != sha256_bytes(new_ph):
        raise RuntimeError("LUN 0 PRIMARY GPT readback verification FAILED!")


def validate_shngroot_v2_image(img_path: Path, part_bytes: int | None = None) -> tuple[bytes, int]:
    """Validate SHNGROOT v2 header, embedded SHA-256, and image size bounds."""
    if not img_path.is_file():
        raise SystemExit(f"Root image not found: {img_path}")
    img_size = img_path.stat().st_size
    if img_size < SECTOR_SIZE:
        raise SystemExit(f"Root image too small ({img_size} B): {img_path}")
    with img_path.open("rb") as f:
        hdr4k = f.read(SECTOR_SIZE)
    if len(hdr4k) != SECTOR_SIZE or hdr4k[:8] != b"SHNGROOT":
        raise SystemExit(f"Refusing to flash: {img_path} does not start with SHNGROOT magic!")
    version, count, total_bytes = struct.unpack_from("<IIQ", hdr4k, 8)
    if version != 2:
        raise SystemExit(f"Refusing to flash: unsupported SHNGROOT version {version} (expected 2)")
    if not (1 <= count <= 31):
        raise SystemExit(f"Refusing to flash: invalid SHNGROOT entry count {count}")
    expected_hdr_sha = hashlib.sha256(hdr4k[:4064]).digest()
    if hdr4k[4064:4096] != expected_hdr_sha:
        raise SystemExit("Refusing to flash: SHNGROOT v2 header SHA-256 mismatch!")
    if total_bytes < SECTOR_SIZE or total_bytes > img_size:
        raise SystemExit(
            f"Refusing to flash: SHNGROOT total_bytes={total_bytes} incompatible with file size {img_size}"
        )
    if part_bytes is not None and img_size > part_bytes:
        raise RuntimeError(f"Image {img_size} B exceeds unixnu partition {part_bytes} B")
    return hdr4k, img_size


def validate_esp_fat32_image(img_path: Path, part_bytes: int | None = None) -> tuple[bytes, int]:
    """Validate a 4096-byte-sector FAT32 ESP image before flashing to `baldur_esp`."""
    if not img_path.is_file():
        raise SystemExit(f"ESP image not found: {img_path}")
    img_size = img_path.stat().st_size
    if img_size < SECTOR_SIZE:
        raise SystemExit(f"ESP image too small ({img_size} B): {img_path}")
    if img_size % SECTOR_SIZE != 0:
        raise SystemExit(f"ESP image size ({img_size} B) is not a multiple of {SECTOR_SIZE} B")
    if part_bytes is not None and img_size > part_bytes:
        raise RuntimeError(f"ESP image {img_size} B exceeds baldur_esp partition {part_bytes} B")
    with img_path.open("rb") as f:
        boot_sec = f.read(SECTOR_SIZE)
    if len(boot_sec) != SECTOR_SIZE:
        raise SystemExit(f"Failed to read 4 KiB boot sector from {img_path}")
    if boot_sec[510:512] != b"\x55\xaa":
        raise SystemExit(f"Refusing to flash ESP: missing 0x55AA boot signature in {img_path}")
    (byts_per_sec,) = struct.unpack_from("<H", boot_sec, 11)
    if byts_per_sec != SECTOR_SIZE:
        raise SystemExit(
            f"Refusing to flash ESP: BPB_BytsPerSec={byts_per_sec} != {SECTOR_SIZE} (UFS requires 4 KiB sectors!)"
        )
    if boot_sec[82:90] != b"FAT32   ":
        raise SystemExit(f"Refusing to flash ESP: filesystem type {boot_sec[82:90]!r} != b'FAT32   '")
    return boot_sec, img_size


def _read_lun0_dual_gpt(usb) -> tuple[bytes, bytes, bytes, bytes, dict]:
    prim6 = fh_read_bytes(usb, LUN0, 0, 6)
    prim_hdr = prim6[SECTOR_SIZE : 2 * SECTOR_SIZE]
    if prim_hdr[:8] != b"EFI PART":
        raise RuntimeError("LUN 0 primary GPT signature missing")
    alt_lba = struct.unpack_from("<Q", prim_hdr, 32)[0]
    part_entry_lba, num_entries, entry_size = struct.unpack_from("<QII", prim_hdr, 72)
    entry_sectors = (num_entries * entry_size + SECTOR_SIZE - 1) // SECTOR_SIZE

    prim_entries = fh_read_bytes(usb, LUN0, part_entry_lba, entry_sectors)
    bkp_hdr = fh_read_bytes(usb, LUN0, alt_lba, 1)
    bkp_entry_lba = struct.unpack_from("<Q", bkp_hdr, 72)[0]
    bkp_entries = fh_read_bytes(usb, LUN0, bkp_entry_lba, entry_sectors)
    meta = validate_dual_gpt(prim_hdr, prim_entries, bkp_hdr, bkp_entries)
    return prim_hdr, prim_entries, bkp_hdr, bkp_entries, meta


def wipe_sectors(usb, lun: int, start_lba: int, count: int, max_payload: int, label: str) -> None:
    chunk_sectors = 16 * 1024 * 1024 // SECTOR_SIZE  # 16 MiB
    zeros = bytes(chunk_sectors * SECTOR_SIZE)
    done = 0
    while done < count:
        step = min(chunk_sectors, count - done)
        fh_program_raw(usb, lun, start_lba + done, zeros[: step * SECTOR_SIZE], max_payload)
        done += step
    print(f"[WIPE] {label}: lun={lun} lba={start_lba}..{start_lba + count - 1} ({count * 4 / 1024:.1f} MiB)", flush=True)


def _stream_file_to_lun0(
    usb,
    max_payload: int,
    img_path: Path,
    img_size: int,
    start_lba: int,
    label: str,
    verify_sectors: int = 1,
) -> None:
    total_sectors = (img_size + SECTOR_SIZE - 1) // SECTOR_SIZE
    chunk_bytes = 64 * 1024 * 1024  # 64 MiB per <program> command
    verify_sectors = max(1, min(verify_sectors, total_sectors))
    verify_bytes = verify_sectors * SECTOR_SIZE

    print(
        f"[FLASH] {label} lun=0 lba={start_lba}..{start_lba + total_sectors - 1} "
        f"({img_size / (1024**3):.2f} GiB / {total_sectors} sectors) from {img_path.name}",
        flush=True,
    )
    t0 = time.time()
    bytes_read = 0
    written_sectors = 0
    head_buf = bytearray()
    tail_buf = bytearray()

    with img_path.open("rb") as f:
        while bytes_read < img_size:
            to_read = min(chunk_bytes, img_size - bytes_read)
            raw = f.read(to_read)
            if not raw:
                raise RuntimeError(
                    f"Unexpected truncated EOF reading {img_path}: got {bytes_read}/{img_size} B"
                )
            bytes_read += len(raw)
            rem = len(raw) % SECTOR_SIZE
            if rem:
                if bytes_read != img_size:
                    raise RuntimeError(
                        f"Short non-final read from {img_path}: {len(raw)} B at offset {bytes_read}"
                    )
                raw += b"\x00" * (SECTOR_SIZE - rem)
            n_sec = len(raw) // SECTOR_SIZE
            if written_sectors + n_sec > total_sectors:
                raise RuntimeError(f"Sector overflow while streaming {img_path}")
            fh_program_raw(usb, LUN0, start_lba + written_sectors, raw, max_payload)
            written_sectors += n_sec

            if len(head_buf) < verify_bytes:
                need = verify_bytes - len(head_buf)
                head_buf.extend(raw[:need])
            if len(raw) >= verify_bytes:
                tail_buf = bytearray(raw[-verify_bytes:])
            else:
                tail_buf.extend(raw)
                if len(tail_buf) > verify_bytes:
                    del tail_buf[: len(tail_buf) - verify_bytes]

            dt = max(time.time() - t0, 0.001)
            mb_s = (written_sectors * SECTOR_SIZE) / (1024 * 1024 * dt)
            pct = 100.0 * written_sectors / total_sectors
            print(
                f"        {written_sectors}/{total_sectors} sectors ({pct:5.1f}%, {mb_s:5.1f} MB/s, {dt:.0f}s)",
                flush=True,
            )

    if bytes_read != img_size or written_sectors != total_sectors:
        raise RuntimeError(
            f"Incomplete stream for {img_path}: bytes={bytes_read}/{img_size}, "
            f"sectors={written_sectors}/{total_sectors}"
        )

    rb_head = fh_read_bytes(usb, LUN0, start_lba, verify_sectors)
    rb_tail = fh_read_bytes(usb, LUN0, start_lba + total_sectors - verify_sectors, verify_sectors)
    if sha256_bytes(rb_head) != sha256_bytes(bytes(head_buf)):
        raise RuntimeError(f"READBACK SHA-256 MISMATCH on {label} head ({verify_sectors} sectors)!")
    if sha256_bytes(rb_tail) != sha256_bytes(bytes(tail_buf)):
        raise RuntimeError(f"READBACK SHA-256 MISMATCH on {label} tail ({verify_sectors} sectors)!")
    print(
        f"[VERIFY] {label} head & tail ({verify_sectors} sectors each) SHA-256 readback OK! "
        f"({time.time() - t0:.1f}s total)",
        flush=True,
    )


def do_partition_128g(usb, max_payload: int, backup_dir: Path, force_backup_overwrite: bool) -> None:
    prim_hdr, prim_entries, bkp_hdr, bkp_entries, meta = _read_lun0_dual_gpt(usb)
    by_name = {p["name"]: p for p in meta["partitions"]}
    if "metadata" not in by_name:
        raise RuntimeError("LUN 0 'metadata' partition not found")
    meta_part = by_name["metadata"]

    save_verified_gpt_backup(
        backup_dir, prim_hdr, prim_entries, bkp_hdr, bkp_entries, force_overwrite=force_backup_overwrite
    )
    new_ph, new_ent, new_bh, info = build_updated_gpts(prim_hdr, prim_entries, bkp_hdr, bkp_entries)
    print(
        f"[PLAN] userdata: {info['userdata_first']}..{info['userdata_last_new']} (128.000000 GiB)\n"
        f"       unixnu  : {info['unixnu_first']}..{info['unixnu_last']} "
        f"({(info['unixnu_last'] - info['unixnu_first'] + 1) * 4096 / (1024**3):.6f} GiB)",
        flush=True,
    )

    write_and_verify_dual_gpt(
        usb,
        max_payload,
        new_ph,
        new_ent,
        new_bh,
        info["part_entry_lba"],
        info["bkp_entry_lba"],
        info["alt_lba"],
        info["entry_sectors"],
    )
    print("[VERIFY] Backup-first & Primary LUN 0 GPT readback SHA-256 100% MATCH!", flush=True)

    wipe_64m = (64 * 1024 * 1024) // SECTOR_SIZE
    wipe_sectors(usb, LUN0, info["userdata_first"], wipe_64m, max_payload, "userdata-head")
    wipe_sectors(usb, LUN0, info["userdata_last_new"] - wipe_64m + 1, wipe_64m, max_payload, "userdata-tail")
    wipe_sectors(
        usb, LUN0, meta_part["first_lba"], meta_part["last_lba"] - meta_part["first_lba"] + 1, max_payload, "metadata"
    )
    wipe_sectors(usb, LUN0, info["unixnu_first"], ALIGN_1MIB_SECTORS, max_payload, "unixnu-head")
    print("[+] LUN 0 partitioned: 128 GiB Android userdata + ~322.93 GiB macOS unixnu!", flush=True)


def do_partition_128g_esp(usb, max_payload: int, backup_dir: Path, force_backup_overwrite: bool) -> None:
    prim_hdr, prim_entries, bkp_hdr, bkp_entries, meta = _read_lun0_dual_gpt(usb)
    by_name = {p["name"]: p for p in meta["partitions"]}
    if "metadata" not in by_name:
        raise RuntimeError("LUN 0 'metadata' partition not found")
    meta_part = by_name["metadata"]

    save_verified_gpt_backup(
        backup_dir, prim_hdr, prim_entries, bkp_hdr, bkp_entries, force_overwrite=force_backup_overwrite
    )
    new_ph, new_ent, new_bh, info = build_updated_gpts_128g_esp(prim_hdr, prim_entries, bkp_hdr, bkp_entries)
    print(
        f"[PLAN] mode={info['mode']}\n"
        f"       slot {info['userdata_slot']:2d} userdata  : {info['userdata_first']}..{info['userdata_last_new']} "
        f"({(info['userdata_last_new'] - info['userdata_first'] + 1) * 4096 / (1024**3):.6f} GiB)\n"
        f"       slot {info['esp_slot']:2d} baldur_esp: {info['esp_first']}..{info['esp_last']} "
        f"({(info['esp_last'] - info['esp_first'] + 1) * 4096 / (1024**3):.6f} GiB, ESP GUID)\n"
        f"       slot {info['unixnu_slot']:2d} unixnu    : {info['unixnu_first']}..{info['unixnu_last']} "
        f"({(info['unixnu_last'] - info['unixnu_first'] + 1) * 4096 / (1024**3):.6f} GiB, Linux Data)",
        flush=True,
    )

    write_and_verify_dual_gpt(
        usb,
        max_payload,
        new_ph,
        new_ent,
        new_bh,
        info["part_entry_lba"],
        info["bkp_entry_lba"],
        info["alt_lba"],
        info["entry_sectors"],
    )
    print("[VERIFY] Backup-first & Primary LUN 0 GPT readback SHA-256 100% MATCH!", flush=True)

    wipe_64m = (64 * 1024 * 1024) // SECTOR_SIZE
    wipe_sectors(usb, LUN0, info["userdata_first"], wipe_64m, max_payload, "userdata-head")
    wipe_sectors(usb, LUN0, info["userdata_last_new"] - wipe_64m + 1, wipe_64m, max_payload, "userdata-tail")
    wipe_sectors(
        usb, LUN0, meta_part["first_lba"], meta_part["last_lba"] - meta_part["first_lba"] + 1, max_payload, "metadata"
    )
    wipe_sectors(usb, LUN0, info["esp_first"], ALIGN_1MIB_SECTORS, max_payload, "baldur_esp-head")
    wipe_sectors(usb, LUN0, info["unixnu_first"], ALIGN_1MIB_SECTORS, max_payload, "unixnu-head")
    print("[+] LUN 0 partitioned: 128 GiB Android userdata + 1 GiB baldur_esp + ~321.93 GiB macOS unixnu!", flush=True)


def do_flash_unixnu(usb, max_payload: int, img_path: Path) -> None:
    _, _, _, _, meta = _read_lun0_dual_gpt(usb)
    by_name = {p["name"]: p for p in meta["partitions"]}
    if "unixnu" not in by_name:
        raise RuntimeError("LUN 0 has no 'unixnu' partition! Run --partition-128g-esp first.")
    ux = by_name["unixnu"]
    part_bytes = (ux["last_lba"] - ux["first_lba"] + 1) * SECTOR_SIZE
    _hdr4k, img_size = validate_shngroot_v2_image(img_path, part_bytes=part_bytes)
    _stream_file_to_lun0(usb, max_payload, img_path, img_size, ux["first_lba"], "unixnu", verify_sectors=1)


def do_flash_esp(usb, max_payload: int, img_path: Path) -> None:
    _, _, _, _, meta = _read_lun0_dual_gpt(usb)
    by_name = {p["name"]: p for p in meta["partitions"]}
    if "baldur_esp" not in by_name:
        raise RuntimeError("LUN 0 has no 'baldur_esp' partition! Run --partition-128g-esp first.")
    esp = by_name["baldur_esp"]
    if esp["type_guid"] != EFI_SYSTEM_TYPE_GUID:
        raise RuntimeError(
            f"Refusing to flash: 'baldur_esp' type GUID {uuid.UUID(bytes_le=esp['type_guid'])} "
            f"!= EFI System Partition ({uuid.UUID(bytes_le=EFI_SYSTEM_TYPE_GUID)})"
        )
    part_bytes = (esp["last_lba"] - esp["first_lba"] + 1) * SECTOR_SIZE
    _boot_sec, img_size = validate_esp_fat32_image(img_path, part_bytes=part_bytes)
    _stream_file_to_lun0(usb, max_payload, img_path, img_size, esp["first_lba"], "baldur_esp", verify_sectors=16)


def do_restore_gpt(usb, max_payload: int, backup_dir: Path) -> None:
    ph = (backup_dir / "lun0_primary_hdr.bin").read_bytes()
    pe = (backup_dir / "lun0_primary_entries.bin").read_bytes()
    bh = (backup_dir / "lun0_backup_hdr.bin").read_bytes()
    be = (backup_dir / "lun0_backup_entries.bin").read_bytes()
    meta = validate_dual_gpt(ph, pe, bh, be)
    write_and_verify_dual_gpt(
        usb,
        max_payload,
        ph,
        pe,
        bh,
        meta["part_entry_lba"],
        meta["bkp_entry_lba"],
        meta["alt_lba"],
        meta["entry_sectors"],
    )
    print("[+] Original LUN 0 backup & primary GPT restored and SHA-256 verified!", flush=True)


# --------------------------------------------------------------------------
# Offline self-test suite
# --------------------------------------------------------------------------

def _synthesize_backup_gpt_header(prim_hdr: bytes) -> bytes:
    hdr_size = struct.unpack_from("<I", prim_hdr, 12)[0]
    my_lba, alt_lba = struct.unpack_from("<QQ", prim_hdr, 24)
    _part_lba, num_entries, entry_size = struct.unpack_from("<QII", prim_hdr, 72)
    entry_sectors = (num_entries * entry_size + SECTOR_SIZE - 1) // SECTOR_SIZE
    bh = bytearray(prim_hdr)
    struct.pack_into("<QQ", bh, 24, alt_lba, my_lba)
    struct.pack_into("<Q", bh, 72, alt_lba - entry_sectors)
    struct.pack_into("<I", bh, 16, 0)
    struct.pack_into("<I", bh, 16, zlib.crc32(bytes(bh[:hdr_size])) & 0xFFFFFFFF)
    return bytes(bh)


def _find_stock_lun0_gpt_dump() -> Path:
    candidates = [
        Path("/home/xdedmi/ds-work/y700g5-macos/dumps/backup-2.0.12.088/gpt/lun0_gpt_6sec.bin"),
        ROOT_DIR.parent / "y700g5-macos" / "dumps" / "backup-2.0.12.088" / "gpt" / "lun0_gpt_6sec.bin",
        ROOT_DIR / "dumps" / "backup-2.0.12.088" / "gpt" / "lun0_gpt_6sec.bin",
    ]
    for p in candidates:
        if p.is_file():
            return p
    raise SystemExit(f"ERROR: cannot locate stock lun0_gpt_6sec.bin (checked: {candidates})")


def run_self_test() -> None:
    gpt_dump = _find_stock_lun0_gpt_dump()
    raw6 = gpt_dump.read_bytes()
    assert len(raw6) == 6 * SECTOR_SIZE, f"Unexpected GPT dump size: {len(raw6)}"
    prim_hdr = raw6[SECTOR_SIZE : 2 * SECTOR_SIZE]
    part_lba, num_entries, entry_size = struct.unpack_from("<QII", prim_hdr, 72)
    entry_sectors = (num_entries * entry_size + SECTOR_SIZE - 1) // SECTOR_SIZE
    prim_ent = raw6[part_lba * SECTOR_SIZE : (part_lba + entry_sectors) * SECTOR_SIZE]
    bkp_hdr = _synthesize_backup_gpt_header(prim_hdr)

    # 1. Validate stock LUN 0 dual GPT
    orig_meta = validate_dual_gpt(prim_hdr, prim_ent, bkp_hdr, prim_ent)
    orig_by_name = {p["name"]: p for p in orig_meta["partitions"]}
    assert orig_by_name["userdata"]["slot"] == 13
    assert orig_by_name["userdata"]["first_lba"] == 5661480
    assert orig_by_name["userdata"]["last_lba"] == 123871226

    # 2. Fresh stock -> 128G / 1G baldur_esp / ~322G unixnu
    ph1, ent1, bh1, info1 = build_updated_gpts_128g_esp(prim_hdr, prim_ent, bkp_hdr, prim_ent)
    assert info1["mode"] == "stock-fresh"
    assert (info1["userdata_slot"], info1["userdata_first"], info1["userdata_last_new"]) == (13, 5661480, 39215911)
    assert (info1["esp_slot"], info1["esp_first"], info1["esp_last"]) == (14, 39216128, 39478271)
    assert (info1["unixnu_slot"], info1["unixnu_first"], info1["unixnu_last"]) == (15, 39478272, 123871226)
    assert info1["esp_last"] - info1["esp_first"] + 1 == GIB_1_SECTORS
    assert info1["userdata_last_new"] - info1["userdata_first"] + 1 == GIB_128_SECTORS
    assert info1["unixnu_last"] - info1["unixnu_first"] + 1 == 84392955

    # Verify stock slots 0..12 are byte-for-byte identical, and userdata GUIDs/flags preserved
    assert ent1[: 13 * entry_size] == prim_ent[: 13 * entry_size]
    m1 = validate_dual_gpt(ph1, ent1, bh1, ent1)
    m1_by_name = {p["name"]: p for p in m1["partitions"]}
    assert m1_by_name["userdata"]["type_guid"] == orig_by_name["userdata"]["type_guid"]
    assert m1_by_name["userdata"]["unique_guid"] == orig_by_name["userdata"]["unique_guid"]
    assert m1_by_name["userdata"]["flags"] == orig_by_name["userdata"]["flags"]
    assert m1_by_name["baldur_esp"]["type_guid"] == EFI_SYSTEM_TYPE_GUID
    assert m1_by_name["unixnu"]["type_guid"] == LINUX_DATA_TYPE_GUID

    # 3. Already-split M4 GPT -> upgrade to 128G / 1G baldur_esp / ~322G unixnu
    m4_ph, m4_ent, m4_bh, m4_info = build_updated_gpts(prim_hdr, prim_ent, bkp_hdr, prim_ent)
    assert (m4_info["userdata_first"], m4_info["userdata_last_new"]) == (5661480, 39215911)
    assert (m4_info["unixnu_first"], m4_info["unixnu_last"]) == (39216128, 123871226)

    ph2, ent2, bh2, info2 = build_updated_gpts_128g_esp(m4_ph, m4_ent, m4_bh, m4_ent)
    assert info2["mode"] == "m4-upgrade"
    assert (info2["userdata_slot"], info2["userdata_first"], info2["userdata_last_new"]) == (13, 5661480, 39215911)
    assert (info2["esp_slot"], info2["esp_first"], info2["esp_last"]) == (14, 39216128, 39478271)
    assert (info2["unixnu_slot"], info2["unixnu_first"], info2["unixnu_last"]) == (15, 39478272, 123871226)
    assert ent2[: 13 * entry_size] == prim_ent[: 13 * entry_size]
    validate_dual_gpt(ph2, ent2, bh2, ent2)

    # 4. Reject already-ESP-partitioned GPT
    def expect_fail(fn, label: str) -> None:
        try:
            fn()
        except (RuntimeError, SystemExit):
            return
        raise AssertionError(f"Expected failure for: {label}")

    expect_fail(lambda: build_updated_gpts_128g_esp(ph1, ent1, bh1, ent1), "already has baldur_esp")

    # 5. Corruption, CRC32, duplicate name, overlap, non-tail userdata rejections
    bad_ph = bytearray(prim_hdr)
    bad_ph[20] ^= 0xFF
    expect_fail(lambda: validate_dual_gpt(bytes(bad_ph), prim_ent, bkp_hdr, prim_ent), "bad primary header CRC")

    bad_bh = bytearray(bkp_hdr)
    bad_bh[20] ^= 0xFF
    expect_fail(lambda: validate_dual_gpt(prim_hdr, prim_ent, bytes(bad_bh), prim_ent), "bad backup header CRC")

    bad_ent = bytearray(prim_ent)
    bad_ent[0] ^= 0x01
    expect_fail(lambda: validate_dual_gpt(prim_hdr, bytes(bad_ent), bkp_hdr, prim_ent), "primary/backup entries mismatch")
    expect_fail(lambda: validate_dual_gpt(prim_hdr, bytes(bad_ent), bkp_hdr, bytes(bad_ent)), "bad entries CRC")

    # Duplicate partition name
    dup_ent = bytearray(prim_ent)
    dup_ent[14 * entry_size : 15 * entry_size] = _make_gpt_entry(entry_size, LINUX_DATA_TYPE_GUID, 100, 101, "misc")
    dup_ph, dup_bh = _recompute_gpt_headers(prim_hdr, bkp_hdr, bytes(dup_ent), 92, num_entries, entry_size)
    expect_fail(lambda: validate_dual_gpt(dup_ph, bytes(dup_ent), dup_bh, bytes(dup_ent)), "duplicate partition name")

    # Overlapping partition ranges
    ov_ent = bytearray(prim_ent)
    ov_ent[14 * entry_size : 15 * entry_size] = _make_gpt_entry(entry_size, LINUX_DATA_TYPE_GUID, 5661480, 5661500, "evil")
    ov_ph, ov_bh = _recompute_gpt_headers(prim_hdr, bkp_hdr, bytes(ov_ent), 92, num_entries, entry_size)
    expect_fail(lambda: validate_dual_gpt(ov_ph, bytes(ov_ent), ov_bh, bytes(ov_ent)), "overlapping partition range")

    # Non-tail userdata (another partition placed after userdata)
    nt_ent = bytearray(prim_ent)
    struct.pack_into("<Q", nt_ent, 13 * entry_size + 40, 100000000)
    nt_ent[14 * entry_size : 15 * entry_size] = _make_gpt_entry(
        entry_size, LINUX_DATA_TYPE_GUID, 100000256, 123871226, "tail_other"
    )
    nt_ph, nt_bh = _recompute_gpt_headers(prim_hdr, bkp_hdr, bytes(nt_ent), 92, num_entries, entry_size)
    expect_fail(lambda: build_updated_gpts_128g_esp(nt_ph, bytes(nt_ent), nt_bh, bytes(nt_ent)), "non-tail userdata")

    # 6. Verify backup-first write ordering using an in-memory mock Firehose
    ops: list[tuple[str, int, int]] = []
    disk: dict[int, bytes] = {}

    def mock_prog(_usb, lun: int, start: int, data: bytes, _mp: int) -> None:
        assert lun == LUN0 and len(data) % SECTOR_SIZE == 0
        ops.append(("W", start, len(data) // SECTOR_SIZE))
        for i in range(len(data) // SECTOR_SIZE):
            disk[start + i] = data[i * SECTOR_SIZE : (i + 1) * SECTOR_SIZE]

    def mock_read(_usb, lun: int, start: int, count: int) -> bytes:
        assert lun == LUN0
        ops.append(("R", start, count))
        return b"".join(disk[start + i] for i in range(count))

    write_and_verify_dual_gpt(
        None,
        1048576,
        ph1,
        ent1,
        bh1,
        info1["part_entry_lba"],
        info1["bkp_entry_lba"],
        info1["alt_lba"],
        info1["entry_sectors"],
        program_fn=mock_prog,
        read_fn=mock_read,
    )
    write_lbas = [lba for kind, lba, _ in ops if kind == "W"]
    assert write_lbas == [info1["bkp_entry_lba"], info1["alt_lba"], info1["part_entry_lba"], 1], (
        f"Expected backup-first write order, got {write_lbas}"
    )

    # 7. Verify backup directory non-overwrite & ESP FAT32 validator
    with tempfile.TemporaryDirectory(prefix="baldur-edl-test-") as td:
        tdir = Path(td)
        bdir = tdir / "gpt-backup"
        d1 = save_verified_gpt_backup(bdir, prim_hdr, prim_ent, bkp_hdr, prim_ent)
        assert d1 == bdir
        d2 = save_verified_gpt_backup(bdir, prim_hdr, prim_ent, bkp_hdr, prim_ent)
        assert d2 != bdir and d2.is_dir() and (d1 / "lun0_primary_hdr.bin").is_file()

        esp_bad512 = tdir / "esp512.img"
        bs512 = bytearray(SECTOR_SIZE)
        struct.pack_into("<H", bs512, 11, 512)
        bs512[82:90] = b"FAT32   "
        bs512[510:512] = b"\x55\xaa"
        esp_bad512.write_bytes(bytes(bs512))
        expect_fail(lambda: validate_esp_fat32_image(esp_bad512, part_bytes=GIB_1_SECTORS * SECTOR_SIZE), "512B ESP")

        esp_ok = tdir / "esp4k.img"
        bs4k = bytearray(SECTOR_SIZE)
        struct.pack_into("<H", bs4k, 11, 4096)
        bs4k[82:90] = b"FAT32   "
        bs4k[510:512] = b"\x55\xaa"
        esp_ok.write_bytes(bytes(bs4k))
        got_bs, got_sz = validate_esp_fat32_image(esp_ok, part_bytes=GIB_1_SECTORS * SECTOR_SIZE)
        assert got_sz == SECTOR_SIZE and got_bs[:SECTOR_SIZE] == bytes(bs4k)

    print(
        "[+] win-edl-setup-lun0-unixnu --self-test PASSED!\n"
        f"    userdata  : slot {info1['userdata_slot']} LBA {info1['userdata_first']}..{info1['userdata_last_new']} (128.000000 GiB)\n"
        f"    baldur_esp: slot {info1['esp_slot']} LBA {info1['esp_first']}..{info1['esp_last']} (1.000000 GiB, ESP GUID)\n"
        f"    unixnu    : slot {info1['unixnu_slot']} LBA {info1['unixnu_first']}..{info1['unixnu_last']} (321.933575 GiB)\n"
        "    dual-CRC32, M4-upgrade, backup-first write order, corruption rejections & 4K ESP checks OK"
    )


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--manifest", type=Path, help="Path to qsahara_device_programmer.xml (required for EDL actions)")
    ap.add_argument("--backup-dir", type=Path, default=Path(r"C:\Tools\LTBox\backup-2.0.12.088\lun0-gpt-orig"))
    ap.add_argument("--force-backup-overwrite", action="store_true",
                    help="Allow overwriting an existing non-empty backup directory")
    ap.add_argument("--confirm-wipe-userdata", action="store_true",
                    help="Explicit confirmation required for --partition-128g-esp and --partition-128g")
    grp = ap.add_mutually_exclusive_group(required=True)
    grp.add_argument("--partition-128g-esp", action="store_true",
                     help="Clean 128 GiB userdata + 1 GiB baldur_esp (FAT32 ESP) + ~321.93 GiB unixnu")
    grp.add_argument("--partition-128g", action="store_true",
                     help="Legacy M4 128 GiB userdata + ~322.93 GiB unixnu")
    grp.add_argument("--flash-esp", type=Path,
                     help="Stream verified 4 KiB-sector FAT32 image to LUN 0 baldur_esp")
    grp.add_argument("--flash-unixnu", type=Path,
                     help="Stream verified SHNGROOT v2 image to LUN 0 unixnu")
    grp.add_argument("--restore-gpt", type=Path,
                     help="Restore validated backup & primary LUN 0 GPTs from DIR")
    grp.add_argument("--self-test", action="store_true",
                     help="Run offline pure-memory GPT & safety unit tests")
    ap.add_argument("--no-reset", action="store_true")
    ap.add_argument("--firehose-only", action="store_true")
    args = ap.parse_args()

    if args.self_test:
        run_self_test()
        return

    if args.manifest is None:
        ap.error("--manifest is required for live EDL actions (or pass --self-test)")
    if (args.partition_128g_esp or args.partition_128g) and not args.confirm_wipe_userdata:
        ap.error("Refusing to repartition LUN 0 without explicit --confirm-wipe-userdata flag!")

    ro = _load_ro()
    images = ro.load_sahara_manifest(args.manifest)
    usb = ro.EdlUsb(timeout_wait=30.0)
    in_firehose = False
    reset_sent = False
    try:
        if not args.firehose_only:
            ro.sahara_handshake(usb, images)
            usb.close()
            time.sleep(2.0)
            usb = ro.EdlUsb(timeout_wait=15.0)
        in_firehose = True
        max_payload = ro.fh_configure(usb)

        if args.partition_128g_esp:
            do_partition_128g_esp(usb, max_payload, args.backup_dir, args.force_backup_overwrite)
        elif args.partition_128g:
            do_partition_128g(usb, max_payload, args.backup_dir, args.force_backup_overwrite)
        elif args.flash_esp:
            do_flash_esp(usb, max_payload, args.flash_esp)
        elif args.flash_unixnu:
            do_flash_unixnu(usb, max_payload, args.flash_unixnu)
        elif args.restore_gpt:
            do_restore_gpt(usb, max_payload, args.restore_gpt)

        if not args.no_reset:
            ro.fh_reset(usb)
            reset_sent = True
    finally:
        if in_firehose and not reset_sent and not args.no_reset:
            ro.fh_reset(usb)
        usb.close()


if __name__ == "__main__":
    main()
