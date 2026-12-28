#!/usr/bin/env python3
"""
Verified Qualcomm EDL (9008) Firehose flasher for Lenovo Legion Y700 Gen 5 (TB323FU).
SAFETY GUARANTEES:
  1. Hard-coded partition allowlist: ONLY {'efisp', 'boot_a', 'boot_b'} may ever be written.
  2. Resolves exact LUN + start_sector + sector_count dynamically from device GPT (never hardcoded LBAs).
  3. Verifies image size <= partition size before issuing any write command.
  4. Performs mandatory full SHA-256 readback verification after EVERY partition write.
  5. Refuses to write if expected SHA-256 (optional --expect-sha256) does not match input file.
"""
from __future__ import annotations

import argparse
import hashlib
import os
import sys
import tempfile
import time
from pathlib import Path

# Reuse tested USB / Sahara / Firehose read transport from win-edl-readonly.py
import importlib.util

SCRIPT_DIR = Path(__file__).resolve().parent
_ro_path = SCRIPT_DIR / "win-edl-readonly.py"
_ro_spec = importlib.util.spec_from_file_location("win_edl_readonly", _ro_path)
if _ro_spec is None or _ro_spec.loader is None:
    raise RuntimeError(f"Cannot load {_ro_path}")
ro = importlib.util.module_from_spec(_ro_spec)
_ro_spec.loader.exec_module(ro)

ALLOWED_PARTITIONS = frozenset({"efisp", "boot_a", "boot_b"})
SECTOR_SIZE = 4096


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def fh_program_chunk(
    usb,
    lun: int,
    start_sector: int,
    data_padded: bytes,
    max_payload: int,
) -> None:
    assert len(data_padded) % SECTOR_SIZE == 0
    num_sectors = len(data_padded) // SECTOR_SIZE
    xml = (
        f'<program SECTOR_SIZE_IN_BYTES="{SECTOR_SIZE}" num_partition_sectors="{num_sectors}" '
        f'physical_partition_number="{lun}" start_sector="{start_sector}" read_back_verify="0" />'
    )
    payload = ('<?xml version="1.0" encoding="UTF-8" ?>\n<data>\n' + xml + "\n</data>\n").encode("utf-8")
    usb.write(payload, timeout_ms=10000, zlp=True)

    # Wait for rawmode="true" ACK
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
        raise RuntimeError(f"Timeout waiting for rawmode ACK on <program> lun={lun} start={start_sector}: {hdr}")

    # Send raw data in chunks <= max_payload; terminate each transfer like qdl's submit_end()
    sent = 0
    total = len(data_padded)
    while sent < total:
        step = min(total - sent, max_payload)
        usb.write(data_padded[sent:sent + step], timeout_ms=30000, zlp=True)
        sent += step

    # Wait for final ACK
    tail = ""
    deadline = time.time() + 30.0
    while time.time() < deadline:
        chunk = usb.read_nonempty(16384, timeout_ms=5000)
        if chunk is None:
            continue
        txt = chunk.decode("utf-8", errors="replace")
        tail += txt
        if 'value="ACK"' in txt:
            return
        if 'value="NAK"' in txt:
            raise RuntimeError(f"Firehose post-program NAK lun={lun} start={start_sector}: {tail}")
    raise RuntimeError(f"Timeout waiting for post-program ACK lun={lun} start={start_sector}: {tail}")


def fh_program_and_verify(
    usb,
    pname: str,
    lun: int,
    first_lba: int,
    last_lba: int,
    image_path: Path,
    max_payload: int,
    expect_sha256: str | None = None,
) -> None:
    if pname not in ALLOWED_PARTITIONS:
        raise RuntimeError(f"SAFETY REFUSAL: partition '{pname}' is not in allowlist {sorted(ALLOWED_PARTITIONS)}")

    raw = image_path.read_bytes()
    if len(raw) == 0:
        raise RuntimeError(f"Refusing to flash empty file: {image_path}")

    actual_raw_sha = sha256_bytes(raw)
    if expect_sha256 and actual_raw_sha.lower() != expect_sha256.lower():
        raise RuntimeError(
            f"Input SHA-256 mismatch for {image_path.name}: got {actual_raw_sha}, want {expect_sha256}"
        )

    part_sectors = last_lba - first_lba + 1
    rem = len(raw) % SECTOR_SIZE
    padded = raw + (b"\x00" * (SECTOR_SIZE - rem) if rem else b"")
    img_sectors = len(padded) // SECTOR_SIZE
    if img_sectors > part_sectors:
        raise RuntimeError(
            f"Image {image_path.name} ({img_sectors} sectors) exceeds {pname} ({part_sectors} sectors)"
        )

    expected_padded_sha = sha256_bytes(padded)
    size_mb = len(padded) / (1024 * 1024)
    print(
        f"[WRITE] {pname} lun={lun} lba={first_lba}..{first_lba + img_sectors - 1} "
        f"({img_sectors}/{part_sectors} sectors, {size_mb:.2f} MiB) src={image_path.name} sha256={actual_raw_sha[:16]}...",
        flush=True,
    )

    t0 = time.time()
    # Program in 16 MiB (4096 sectors) Firehose windows for predictable progress + clean ACK boundaries
    window_sectors = 4096
    done_sec = 0
    while done_sec < img_sectors:
        step_sec = min(img_sectors - done_sec, window_sectors)
        off_b = done_sec * SECTOR_SIZE
        end_b = (done_sec + step_sec) * SECTOR_SIZE
        fh_program_chunk(usb, lun, first_lba + done_sec, padded[off_b:end_b], max_payload)
        done_sec += step_sec
        if img_sectors > window_sectors:
            print(f"        ... programmed {done_sec}/{img_sectors} sectors ({time.time() - t0:.1f}s)", flush=True)
    dt_w = time.time() - t0
    print(f"[WRITE] {pname} programmed in {dt_w:.1f}s; starting mandatory readback verify...", flush=True)

    t1 = time.time()
    with tempfile.NamedTemporaryFile(delete=False) as tf:
        tmp_path = Path(tf.name)
    try:
        readback_sha = ro.fh_read_sectors(usb, lun, first_lba, img_sectors, tmp_path)
    finally:
        try:
            tmp_path.unlink()
        except OSError:
            pass
    dt_r = time.time() - t1

    if readback_sha != expected_padded_sha:
        raise RuntimeError(
            f"READBACK MISMATCH on {pname}!\n"
            f"  wrote   : {expected_padded_sha}\n"
            f"  readback: {readback_sha}"
        )
    print(f"[VERIFY] {pname} READBACK OK ({dt_r:.1f}s) sha256={readback_sha}", flush=True)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--manifest", type=Path, required=True)
    ap.add_argument(
        "--flash",
        action="append",
        required=True,
        help="Spec: PARTITION=IMAGE_PATH[:EXPECTED_SHA256] (allowlist: efisp, boot_a, boot_b)",
    )
    ap.add_argument("--no-reset", action="store_true")
    ap.add_argument("--firehose-only", action="store_true")
    args = ap.parse_args()

    # Parse and pre-validate ALL flash specs BEFORE touching USB!
    ops: list[tuple[str, Path, str | None]] = []
    for spec in args.flash:
        if "=" not in spec:
            sys.exit(f"Invalid --flash spec (want PART=PATH[:SHA256]): {spec}")
        pname, rest = spec.split("=", 1)
        if pname not in ALLOWED_PARTITIONS:
            sys.exit(f"SAFETY REFUSAL: '{pname}' not in allowlist {sorted(ALLOWED_PARTITIONS)}")
        # Handle Windows drive letter C:\... carefully when splitting optional :sha256
        expect_sha = None
        if len(rest) > 65 and rest[-65] == ":" and all(c in "0123456789abcdefABCDEF" for c in rest[-64:]):
            path_str = rest[:-65]
            expect_sha = rest[-64:]
        else:
            path_str = rest
        p = Path(path_str)
        if not p.is_file():
            sys.exit(f"Image file not found: {p}")
        if expect_sha:
            got = sha256_bytes(p.read_bytes())
            if got.lower() != expect_sha.lower():
                sys.exit(f"Pre-flight SHA-256 mismatch for {p}: got {got}, want {expect_sha}")
        ops.append((pname, p, expect_sha))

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

        # Read GPT from LUN 4 (where efisp, boot_a, boot_b live) and verify all targets exist
        found_parts: dict[str, tuple[int, int, int]] = {}
        with tempfile.TemporaryDirectory() as td:
            for lun in (4,):
                gpt_file = Path(td) / f"lun{lun}_gpt.bin"
                ro.fh_read_sectors(usb, lun, 0, 6, gpt_file)
                for name, first_lba, last_lba in ro.parse_gpt(gpt_file.read_bytes()):
                    found_parts[name] = (lun, first_lba, last_lba)

        for pname, _, _ in ops:
            if pname not in found_parts:
                raise RuntimeError(f"Target partition '{pname}' not found in LUN 4 GPT!")

        for pname, img_path, expect_sha in ops:
            lun, first_lba, last_lba = found_parts[pname]
            fh_program_and_verify(usb, pname, lun, first_lba, last_lba, img_path, max_payload, expect_sha)

        print(f"[+] All {len(ops)} partition write(s) verified OK!", flush=True)
        if not args.no_reset:
            ro.fh_reset(usb)
            reset_sent = True
    finally:
        if in_firehose and not reset_sent and not args.no_reset:
            ro.fh_reset(usb)
        usb.close()


if __name__ == "__main__":
    main()
