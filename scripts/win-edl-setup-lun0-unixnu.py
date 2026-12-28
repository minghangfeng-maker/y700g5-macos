#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""
Verified Qualcomm EDL (9008) Firehose LUN 0 GPT partitioner & streaming unixnu
flasher for Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur, 512 GB UFS).

Actions (mutually exclusive):
  --partition-128g : Back up original LUN 0 primary & backup GPTs + metadata,
                     shrink `userdata` to exactly 128.00 GiB (keeping original
                     start LBA, type GUID, unique GUID, and flags), add a new
                     `unixnu` partition (~322.93 GiB, 1 MiB aligned) in the
                     next free GPT slot, write + SHA-256 readback verify BOTH
                     primary and backup GPTs, and wipe userdata head/tail +
                     metadata so Android cleanly formats 128 GiB /data.
  --flash-unixnu PATH : Stream a SHNGROOT v2 userdata-root.img directly to the
                        LUN 0 `unixnu` partition (located dynamically by GPT
                        name), then verify the 4 KiB SHNGROOT manifest header
                        and tail sectors via readback.
  --restore-gpt DIR : Restore backed-up primary & backup LUN 0 GPTs from DIR.
"""
from __future__ import annotations

import argparse
import hashlib
import struct
import sys
import tempfile
import time
import uuid
import zlib
from pathlib import Path

import importlib.util

SCRIPT_DIR = Path(__file__).resolve().parent
_ro_path = SCRIPT_DIR / "win-edl-readonly.py"
_ro_spec = importlib.util.spec_from_file_location("win_edl_readonly", _ro_path)
if _ro_spec is None or _ro_spec.loader is None:
    raise RuntimeError(f"Cannot load {_ro_path}")
ro = importlib.util.module_from_spec(_ro_spec)
_ro_spec.loader.exec_module(ro)

SECTOR_SIZE = 4096
LUN0 = 0
GIB_128_SECTORS = (128 * 1024 * 1024 * 1024) // SECTOR_SIZE  # 33,554,432
LINUX_DATA_TYPE_GUID = uuid.UUID("0FC63DAF-8483-4772-8E79-3D69D8477DE4").bytes_le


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


def build_updated_gpts(
    prim_hdr_bytes: bytes,
    entries_bytes: bytes,
    bkp_hdr_bytes: bytes,
) -> tuple[bytes, bytes, bytes, dict]:
    """Shrink userdata -> 128.00 GiB and append unixnu in the next free GPT entry."""
    if prim_hdr_bytes[:8] != b"EFI PART" or bkp_hdr_bytes[:8] != b"EFI PART":
        raise RuntimeError("Invalid GPT header signature")

    hdr_size, hdr_crc = struct.unpack_from("<II", prim_hdr_bytes, 12)
    bkp_hdr_size, bkp_hdr_crc = struct.unpack_from("<II", bkp_hdr_bytes, 12)
    if hdr_size < 92 or hdr_size > SECTOR_SIZE or bkp_hdr_size != hdr_size:
        raise RuntimeError(f"Invalid GPT header size: primary={hdr_size} backup={bkp_hdr_size}")
    for label, raw_h, expected_crc in (("primary", prim_hdr_bytes, hdr_crc), ("backup", bkp_hdr_bytes, bkp_hdr_crc)):
        chk = bytearray(raw_h[:hdr_size])
        struct.pack_into("<I", chk, 16, 0)
        got_crc = zlib.crc32(bytes(chk)) & 0xFFFFFFFF
        if got_crc != expected_crc:
            raise RuntimeError(f"Input {label} GPT header CRC32 mismatch: got 0x{got_crc:08x}, expected 0x{expected_crc:08x}")
    my_lba, alt_lba, first_u, last_u = struct.unpack_from("<QQQQ", prim_hdr_bytes, 24)
    part_entry_lba, num_entries, entry_size, orig_entries_crc = struct.unpack_from("<QIII", prim_hdr_bytes, 72)
    bkp_entry_lba = struct.unpack_from("<Q", bkp_hdr_bytes, 72)[0]
    if entry_size < 128 or entry_size > 4096 or (entry_size % 128) != 0:
        raise RuntimeError(f"Invalid GPT entry size: {entry_size}")
    if len(entries_bytes) < num_entries * entry_size:
        raise RuntimeError("Truncated GPT partition entry array")
    got_ent_crc = zlib.crc32(entries_bytes[: num_entries * entry_size]) & 0xFFFFFFFF
    if got_ent_crc != orig_entries_crc:
        raise RuntimeError(f"Input GPT entries CRC32 mismatch: got 0x{got_ent_crc:08x}, expected 0x{orig_entries_crc:08x}")

    entries = bytearray(entries_bytes)
    ud_idx = None
    free_idx = None
    existing_unixnu = None
    other_spans: list[tuple[int, int, str]] = []

    for i in range(num_entries):
        off = i * entry_size
        ent = entries[off : off + entry_size]
        if ent[:16] == b"\x00" * 16:
            if free_idx is None:
                free_idx = i
            continue
        p_first, p_last = struct.unpack_from("<QQ", ent, 32)
        if p_first > p_last or p_first < first_u or p_last > last_u:
            raise RuntimeError(f"Existing GPT entry #{i} out of usable range [{first_u}..{last_u}]")
        name = ent[56:128].decode("utf-16le").rstrip("\x00")
        if name == "userdata":
            if ud_idx is not None:
                raise RuntimeError("Duplicate 'userdata' GPT entries")
            ud_idx = i
        elif name == "unixnu":
            existing_unixnu = i
        else:
            other_spans.append((p_first, p_last, name or f"slot{i}"))

    if ud_idx is None:
        raise RuntimeError("LUN 0 GPT has no 'userdata' partition")
    if existing_unixnu is not None:
        raise RuntimeError(f"LUN 0 GPT already has a 'unixnu' partition at slot {existing_unixnu}")
    if free_idx is None:
        raise RuntimeError("LUN 0 GPT has no free partition slot")

    ud_off = ud_idx * entry_size
    ud_first, ud_last_orig = struct.unpack_from("<QQ", entries, ud_off + 32)
    ud_orig_sectors = ud_last_orig - ud_first + 1
    if ud_orig_sectors <= GIB_128_SECTORS + 256:
        raise RuntimeError(f"Original userdata ({ud_orig_sectors} sectors) too small to shrink to 128 GiB")
    ud_last_new = ud_first + GIB_128_SECTORS - 1
    ux_first = ((ud_last_new + 1 + 255) // 256) * 256
    # Strictly bound unixnu inside the original userdata span (never extend past ud_last_orig into trailing partitions).
    ux_last = min(ud_last_orig, last_u)
    if ux_first >= ux_last:
        raise RuntimeError("Invalid geometry after 128 GiB userdata shrink")
    for p_first, p_last, p_name in other_spans:
        if not (ux_last < p_first or ux_first > p_last):
            raise RuntimeError(
                f"Proposed unixnu [{ux_first}..{ux_last}] overlaps partition {p_name!r} [{p_first}..{p_last}]"
            )

    # Update userdata last_lba only (preserves start, type GUID, unique GUID, flags, name)
    struct.pack_into("<Q", entries, ud_off + 40, ud_last_new)

    # Populate new `unixnu` partition entry
    ux_off = free_idx * entry_size
    new_ent = bytearray(entry_size)
    new_ent[0:16] = LINUX_DATA_TYPE_GUID
    new_ent[16:32] = uuid.uuid4().bytes_le
    struct.pack_into("<QQQ", new_ent, 32, ux_first, ux_last, 0)
    name_utf16 = "unixnu".encode("utf-16le")
    new_ent[56 : 56 + len(name_utf16)] = name_utf16
    entries[ux_off : ux_off + entry_size] = new_ent

    table_bytes = bytes(entries[: num_entries * entry_size])
    entries_crc = zlib.crc32(table_bytes) & 0xFFFFFFFF

    # Recompute Primary GPT header CRC32
    ph = bytearray(prim_hdr_bytes)
    struct.pack_into("<I", ph, 88, entries_crc)
    struct.pack_into("<I", ph, 16, 0)
    struct.pack_into("<I", ph, 16, zlib.crc32(bytes(ph[:hdr_size])) & 0xFFFFFFFF)

    # Recompute Backup GPT header CRC32
    bh = bytearray(bkp_hdr_bytes)
    struct.pack_into("<I", bh, 88, entries_crc)
    struct.pack_into("<I", bh, 16, 0)
    struct.pack_into("<I", bh, 16, zlib.crc32(bytes(bh[:hdr_size])) & 0xFFFFFFFF)

    info = {
        "my_lba": my_lba,
        "alt_lba": alt_lba,
        "part_entry_lba": part_entry_lba,
        "bkp_entry_lba": bkp_entry_lba,
        "entry_sectors": (num_entries * entry_size + SECTOR_SIZE - 1) // SECTOR_SIZE,
        "userdata_first": ud_first,
        "userdata_last_orig": ud_last_orig,
        "userdata_last_new": ud_last_new,
        "unixnu_first": ux_first,
        "unixnu_last": ux_last,
    }
    return bytes(ph), bytes(entries), bytes(bh), info


def wipe_sectors(usb, lun: int, start_lba: int, count: int, max_payload: int, label: str) -> None:
    chunk_sectors = 16 * 1024 * 1024 // SECTOR_SIZE  # 16 MiB
    zeros = bytes(chunk_sectors * SECTOR_SIZE)
    done = 0
    while done < count:
        step = min(chunk_sectors, count - done)
        fh_program_raw(usb, lun, start_lba + done, zeros[: step * SECTOR_SIZE], max_payload)
        done += step
    print(f"[WIPE] {label}: lun={lun} lba={start_lba}..{start_lba + count - 1} ({count * 4 / 1024:.1f} MiB)", flush=True)


def do_partition_128g(usb, max_payload: int, backup_dir: Path) -> None:
    backup_dir.mkdir(parents=True, exist_ok=True)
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

    # Save backups BEFORE touching a single sector on LUN 0!
    (backup_dir / "lun0_primary_hdr.bin").write_bytes(prim_hdr)
    (backup_dir / "lun0_primary_entries.bin").write_bytes(prim_entries)
    (backup_dir / "lun0_backup_hdr.bin").write_bytes(bkp_hdr)
    (backup_dir / "lun0_backup_entries.bin").write_bytes(bkp_entries)
    print(f"[BACKUP] Saved original LUN 0 primary & backup GPTs to {backup_dir}", flush=True)

    # Locate metadata partition to wipe alongside userdata head/tail
    parts = {name: (fl, ll) for name, fl, ll in ro.parse_gpt(prim6)}
    if "metadata" not in parts:
        raise RuntimeError("LUN 0 'metadata' partition not found")
    meta_fl, meta_ll = parts["metadata"]

    new_ph, new_ent, new_bh, info = build_updated_gpts(prim_hdr, prim_entries, bkp_hdr)
    print(
        f"[PLAN] userdata: {info['userdata_first']}..{info['userdata_last_new']} (128.00 GiB)\n"
        f"       unixnu  : {info['unixnu_first']}..{info['unixnu_last']} "
        f"({(info['unixnu_last'] - info['unixnu_first'] + 1) * 4096 / (1024**3):.2f} GiB)",
        flush=True,
    )

    # Write & verify primary GPT (LBA 1 header + entries)
    fh_program_raw(usb, LUN0, 1, new_ph, max_payload)
    fh_program_raw(usb, LUN0, part_entry_lba, new_ent, max_payload)
    # Write & verify backup GPT (entries + alt_lba header)
    fh_program_raw(usb, LUN0, bkp_entry_lba, new_ent, max_payload)
    fh_program_raw(usb, LUN0, alt_lba, new_bh, max_payload)

    # Mandatory SHA-256 readback verify of BOTH primary and backup GPTs
    rb_ph = fh_read_bytes(usb, LUN0, 1, 1)
    rb_pe = fh_read_bytes(usb, LUN0, part_entry_lba, entry_sectors)
    rb_be = fh_read_bytes(usb, LUN0, bkp_entry_lba, entry_sectors)
    rb_bh = fh_read_bytes(usb, LUN0, alt_lba, 1)
    if (rb_ph != new_ph) or (rb_pe != new_ent) or (rb_be != new_ent) or (rb_bh != new_bh):
        raise RuntimeError("LUN 0 GPT readback verification FAILED!")
    print("[VERIFY] Primary & Backup LUN 0 GPT readback SHA-256 100% MATCH!", flush=True)

    # Clear userdata head (64 MiB), userdata tail (64 MiB), and metadata (64 MiB)
    # so Android formats a fresh 128 GiB F2FS /data cleanly on next boot.
    wipe_64m = (64 * 1024 * 1024) // SECTOR_SIZE
    wipe_sectors(usb, LUN0, info["userdata_first"], wipe_64m, max_payload, "userdata-head")
    wipe_sectors(usb, LUN0, info["userdata_last_new"] - wipe_64m + 1, wipe_64m, max_payload, "userdata-tail")
    wipe_sectors(usb, LUN0, meta_fl, meta_ll - meta_fl + 1, max_payload, "metadata")
    # Clear first 1 MiB of unixnu so stale F2FS data cannot confuse probes before root image flash
    wipe_sectors(usb, LUN0, info["unixnu_first"], 256, max_payload, "unixnu-head")
    print("[+] LUN 0 partitioned: 128 GiB Android userdata + 322.93 GiB macOS unixnu!", flush=True)


def do_flash_unixnu(usb, max_payload: int, img_path: Path) -> None:
    if not img_path.is_file():
        raise SystemExit(f"Root image not found: {img_path}")
    img_size = img_path.stat().st_size
    if img_size < SECTOR_SIZE:
        raise SystemExit("Root image too small")

    with img_path.open("rb") as f:
        hdr4k = f.read(SECTOR_SIZE)
    if hdr4k[:8] != b"SHNGROOT":
        raise SystemExit(f"Refusing to flash: {img_path} does not start with SHNGROOT magic!")

    prim6 = fh_read_bytes(usb, LUN0, 0, 6)
    parts = {name: (fl, ll) for name, fl, ll in ro.parse_gpt(prim6)}
    if "unixnu" not in parts:
        raise RuntimeError("LUN 0 has no 'unixnu' partition! Run --partition-128g first.")
    fl, ll = parts["unixnu"]
    part_bytes = (ll - fl + 1) * SECTOR_SIZE
    if img_size > part_bytes:
        raise RuntimeError(f"Image {img_size} B exceeds unixnu partition {part_bytes} B")

    total_sectors = (img_size + SECTOR_SIZE - 1) // SECTOR_SIZE
    chunk_bytes = 64 * 1024 * 1024  # 64 MiB per <program> command
    chunk_sectors = chunk_bytes // SECTOR_SIZE

    print(
        f"[FLASH] unixnu lun=0 lba={fl}..{fl + total_sectors - 1} "
        f"({img_size / (1024**3):.2f} GiB / {total_sectors} sectors) from {img_path.name}",
        flush=True,
    )
    t0 = time.time()
    written_sectors = 0
    last_sector_data = b""
    with img_path.open("rb") as f:
        while written_sectors < total_sectors:
            raw = f.read(chunk_bytes)
            if not raw:
                break
            rem = len(raw) % SECTOR_SIZE
            if rem:
                raw += b"\x00" * (SECTOR_SIZE - rem)
            n_sec = len(raw) // SECTOR_SIZE
            fh_program_raw(usb, LUN0, fl + written_sectors, raw, max_payload)
            written_sectors += n_sec
            last_sector_data = raw[-SECTOR_SIZE:]
            dt = max(time.time() - t0, 0.001)
            mb_s = (written_sectors * SECTOR_SIZE) / (1024 * 1024 * dt)
            pct = 100.0 * written_sectors / total_sectors
            print(
                f"        {written_sectors}/{total_sectors} sectors ({pct:5.1f}%, {mb_s:5.1f} MB/s, {dt:.0f}s)",
                flush=True,
            )

    # Verify first sector (SHNGROOT manifest) and last written sector via readback
    rb_head = fh_read_bytes(usb, LUN0, fl, 1)
    rb_tail = fh_read_bytes(usb, LUN0, fl + total_sectors - 1, 1)
    if rb_head != hdr4k or rb_tail != last_sector_data:
        raise RuntimeError("READBACK MISMATCH on unixnu head/tail sector!")
    print(f"[VERIFY] unixnu SHNGROOT header & tail sector readback OK! ({time.time() - t0:.1f}s total)", flush=True)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--manifest", type=Path, required=True)
    ap.add_argument("--backup-dir", type=Path, default=Path(r"C:\Tools\LTBox\backup-2.0.12.088\lun0-gpt-orig"))
    grp = ap.add_mutually_exclusive_group(required=True)
    grp.add_argument("--partition-128g", action="store_true")
    grp.add_argument("--flash-unixnu", type=Path)
    grp.add_argument("--restore-gpt", type=Path)
    ap.add_argument("--no-reset", action="store_true")
    ap.add_argument("--firehose-only", action="store_true")
    args = ap.parse_args()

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

        if args.partition_128g:
            do_partition_128g(usb, max_payload, args.backup_dir)
        elif args.flash_unixnu:
            do_flash_unixnu(usb, max_payload, args.flash_unixnu)
        elif args.restore_gpt:
            d = args.restore_gpt
            ph = (d / "lun0_primary_hdr.bin").read_bytes()
            pe = (d / "lun0_primary_entries.bin").read_bytes()
            bh = (d / "lun0_backup_hdr.bin").read_bytes()
            be = (d / "lun0_backup_entries.bin").read_bytes()
            alt_lba = struct.unpack_from("<Q", ph, 32)[0]
            part_lba = struct.unpack_from("<Q", ph, 72)[0]
            bkp_lba = struct.unpack_from("<Q", bh, 72)[0]
            fh_program_raw(usb, LUN0, 1, ph, max_payload)
            fh_program_raw(usb, LUN0, part_lba, pe, max_payload)
            fh_program_raw(usb, LUN0, bkp_lba, be, max_payload)
            fh_program_raw(usb, LUN0, alt_lba, bh, max_payload)
            print("[+] Original LUN 0 primary & backup GPT restored!", flush=True)

        if not args.no_reset:
            ro.fh_reset(usb)
            reset_sent = True
    finally:
        if in_firehose and not reset_sent and not args.no_reset:
            ro.fh_reset(usb)
        usb.close()


if __name__ == "__main__":
    main()
