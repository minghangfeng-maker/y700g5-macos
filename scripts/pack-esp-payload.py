#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Assemble a 4 KiB-sector FAT32 ESP image (`baldur_esp.img`) for Lenovo Legion
Tab Y700 Gen 5 (TB323FU / baldur) M12b Stage 0 + UniXNU UEFI boot.

Unlike `pack-m3-stage2-boot.py` (which packs payloads into the 96 MiB `boot_a`
partition), this script builds a standalone 4 KiB-sector FAT32 filesystem image
for the dedicated 1 GiB LUN 0 `baldur_esp` EFI System Partition — removing the
96 MiB payload ceiling entirely (supports up to 1024 MiB).

Staged layout inside the FAT32 ESP:
  \\EFI\\UniXNU\\unixnu.toml
  \\EFI\\UniXNU\\Payloads\\kernel.macho
  \\EFI\\UniXNU\\Payloads\\kernel.macho.adt
  \\EFI\\UniXNU\\Payloads\\kernel.macho.vroot
  \\EFI\\UniXNU\\Payloads\\kernel.macho.trustcache
  \\EFI\\UniXNU\\Payloads\\kernel.macho.gpuaddon
  \\EFI\\UniXNU\\Payloads\\scratch-data.img
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import lzma
import math
import os
import plistlib
import shlex
import shutil
import struct
import subprocess
import sys
import tempfile
import uuid
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DOCKER_IMAGE = "y700g5-uefi-builder:latest"

SECTOR_SIZE = 4096
ESP_VOLUME_LABEL = "BALDURESP"
ESP_OVERHEAD_MIB = 8
ESP_MIN_FAT32_4K_MIB = 260  # FAT32 requires >= 65,525 clusters; at 4 KiB/sector * 1 sec/cluster, 260 MiB = ~66,400 clusters
ESP_MAX_MIB = 1024          # Exact 1.000000 GiB LUN 0 `baldur_esp` partition capacity

VROOTKEY_MAGIC = b"VROOTKEY"
VROOTKEY_LEN = 395
VROOTKEY_PLACEHOLDER = VROOTKEY_MAGIC + bytes(VROOTKEY_LEN - len(VROOTKEY_MAGIC))

_M3_PACKER = None


def load_m3_packer():
    global _M3_PACKER
    if _M3_PACKER is None:
        mod_path = ROOT / "scripts" / "pack-m3-stage2-boot.py"
        spec = importlib.util.spec_from_file_location("pack_m3_stage2_boot", mod_path)
        if spec is None or spec.loader is None:
            raise SystemExit(f"ERROR: unable to import shared staging helpers from {mod_path}")
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        _M3_PACKER = mod
    return _M3_PACKER


def run(cmd: list[str]) -> None:
    print("+", " ".join(str(c) for c in cmd), flush=True)
    subprocess.run([str(c) for c in cmd], check=True)


def docker_run(inner_cmd: str) -> None:
    run([
        "docker", "run", "--rm",
        "-u", f"{os.getuid()}:{os.getgid()}",
        "-v", f"{ROOT}:/work",
        "-w", "/work",
        DOCKER_IMAGE,
        "bash", "-lc", inner_cmd,
    ])


def verify_fat32_4k_image(img_path: Path) -> dict:
    """Fail-closed verification that `img_path` is a valid 4 KiB-sector FAT32 ESP image."""
    if not img_path.is_file():
        raise SystemExit(f"ERROR: ESP image not found: {img_path}")
    img_size = img_path.stat().st_size
    if img_size < SECTOR_SIZE or (img_size % SECTOR_SIZE) != 0:
        raise SystemExit(f"ERROR: ESP image size {img_size} B is not a non-empty multiple of {SECTOR_SIZE} B")
    if img_size > ESP_MAX_MIB * (1 << 20):
        raise SystemExit(f"ERROR: ESP image size {img_size} B exceeds {ESP_MAX_MIB} MiB `baldur_esp` partition")
    with img_path.open("rb") as f:
        bs = f.read(SECTOR_SIZE)
    if len(bs) != SECTOR_SIZE:
        raise SystemExit(f"ERROR: short read of 4 KiB boot sector from {img_path}")
    if bs[510:512] != b"\x55\xaa":
        raise SystemExit(f"ERROR: missing 0x55AA boot signature in {img_path}")
    (byts_per_sec,) = struct.unpack_from("<H", bs, 11)
    if byts_per_sec != SECTOR_SIZE:
        raise SystemExit(
            f"ERROR: BPB_BytsPerSec={byts_per_sec} != {SECTOR_SIZE} in {img_path} "
            "(UFS LUN 0 requires 4096-byte logical sectors)"
        )
    sec_per_clus = bs[13]
    (tot_sec_16,) = struct.unpack_from("<H", bs, 19)
    (tot_sec_32,) = struct.unpack_from("<I", bs, 32)
    tot_sec = tot_sec_32 or tot_sec_16
    if bs[82:90] != b"FAT32   ":
        raise SystemExit(f"ERROR: FAT32 fs type string missing (got {bs[82:90]!r})")
    if tot_sec * SECTOR_SIZE != img_size:
        raise SystemExit(
            f"ERROR: BPB total sectors ({tot_sec} * {SECTOR_SIZE} = {tot_sec * SECTOR_SIZE} B) != image size {img_size} B"
        )
    vol_label = bs[71:82].decode("ascii", errors="replace").strip()
    return {
        "sector_size": byts_per_sec,
        "sectors_per_cluster": sec_per_clus,
        "total_sectors": tot_sec,
        "image_bytes": img_size,
        "volume_label": vol_label,
    }


def build_unixnu_toml(boot_args: str, timeout: int) -> str:
    if timeout == 0:
        raise SystemExit(
            "ERROR: --timeout 0 is forbidden (must be < 0 for wait-forever or >= 1 second) "
            "so UniXNUMenuRun never bypasses BaldurButtonsDxe synthetic SCAN_ESC (ForceMenu)"
        )
    lines = [
        "version = 1",
        "[boot]",
        f"timeout = {timeout}",
        'default = "xnu"',
        "[ui]",
        'title = "Y700 Gen 5 (baldur) macOS 27.3 [ESP]"',
        "[kits]",
        "autoload = false",
        "",
        "[[entry]]",
        'id = "xnu"',
        'title = "Boot macOS 27.3"',
        'type = "xnu"',
        'path = "Payloads/kernel.macho"',
        'initrd = "Payloads/scratch-data.img"',
        f'args = "{boot_args}"',
        "",
        "[[entry]]",
        'id = "install"',
        'title = "Initialize macOS Data and Boot"',
        'confirm = "Erase persistent macOS Data and re-initialize from seed?"',
        'confirm_titles = ["Cancel (boot normally)", "Confirm reset Data"]',
        'confirm_args = ["", "data-reset=1"]',
        'type = "xnu"',
        'path = "Payloads/kernel.macho"',
        'initrd = "Payloads/scratch-data.img"',
        f'args = "{boot_args}"',
        "",
        "[[entry]]",
        'id = "android"',
        'title = "Boot Android (ZUXOS)"',
        'type = "efi"',
        'path = "fv:B8D4E2A1-6C39-4F07-9E51-3A8D7F2C6B14"',
        "",
        "[[entry]]",
        'id = "tools"',
        'title = "Tools"',
        'type = "action"',
        'action = "tools"',
        "",
        "[[entry]]",
        'id = "reset"',
        'title = "Restart Device"',
        'type = "action"',
        'action = "reset"',
        "",
        "[[entry]]",
        'id = "shutdown"',
        'title = "Power Off"',
        'type = "action"',
        'action = "shutdown"',
        "",
    ]
    return "\n".join(lines)


def mformat_4k_cmd(img_arg: str, esp_mib: int) -> list[str]:
    """Build an mformat command for a 4 KiB-sector FAT32 image of exact size `esp_mib` MiB.

    `-S 5` sets physical sector size to 4096 B (`128 << 5 = 4096`), `-M 4096` sets
    BPB_BytsPerSec=4096, and `-T <esp_mib * 256>` explicitly sets the total 4 KiB
    sector count so mtools never derives total sectors assuming 512-byte sectors.
    """
    total_4k_sectors = (esp_mib * (1 << 20)) // SECTOR_SIZE
    return [
        "mformat", "-F", "-S", "5", "-M", str(SECTOR_SIZE),
        "-T", str(total_4k_sectors), "-c", "1",
        "-i", img_arg, "-v", ESP_VOLUME_LABEL, "::",
    ]


def _read_maybe_lzma_kernel(path: Path) -> tuple[bytes, bool]:
    """Read a raw or LZMA-alone kernel image and return (raw_bytes, was_lzma)."""
    data = path.read_bytes()
    if len(data) >= 13 and data[0] == 0x5D:
        return lzma.decompress(data, format=lzma.FORMAT_ALONE), True
    return data, False


def _extract_vroot_slot(raw: bytes, label: str) -> tuple[int, bytes]:
    idx = raw.find(VROOTKEY_MAGIC)
    if idx < 0:
        raise SystemExit(f"ERROR: {label} has no VROOTKEY anchor slot")
    if raw.find(VROOTKEY_MAGIC, idx + 1) >= 0:
        raise SystemExit(f"ERROR: {label} has multiple VROOTKEY occurrences; refusing ambiguous patch")
    if idx + VROOTKEY_LEN > len(raw):
        raise SystemExit(f"ERROR: {label} has truncated VROOTKEY slot at offset {idx}")
    return idx, raw[idx : idx + VROOTKEY_LEN]


def validate_staged_kernel_macho(kernel_path: Path) -> dict:
    """Fail-closed gate for every staged *.macho payload before packing into FAT32 ESP.

    Enforces:
      1. If LZMA-alone compressed (0x5D), header bytes 5..12 MUST carry the exact
         64-bit little-endian uncompressed size (EDK II LzmaUefiDecompressGetInfo
         rejects Python's default 0xffffffffffffffff unknown-size sentinel).
      2. The decompressed kernel MUST NOT carry the inert CI zeroed VROOTKEY
         placeholder (which causes SourceStorage.cpp:104 panic on boot).
    """
    data = kernel_path.read_bytes()
    is_lzma = len(data) >= 13 and data[0] == 0x5D
    if is_lzma:
        if data[5:13] == b"\xff" * 8:
            raise SystemExit(
                f"ERROR: {kernel_path.name} has unknown LZMA uncompressed size "
                f"(0xffffffffffffffff); EDK II DarwinBoot requires the exact 8-byte "
                f"little-endian uncompressed size in header bytes 5..12"
            )
        hdr_uncompressed = struct.unpack_from("<Q", data, 5)[0]
        try:
            raw = lzma.decompress(data, format=lzma.FORMAT_ALONE)
        except lzma.LZMAError as exc:
            raise SystemExit(f"ERROR: {kernel_path.name} failed LZMA decompression: {exc}") from exc
        if hdr_uncompressed != len(raw):
            raise SystemExit(
                f"ERROR: {kernel_path.name} LZMA header uncompressed size "
                f"({hdr_uncompressed}) != actual decompressed bytes ({len(raw)})"
            )
    else:
        raw = data

    if VROOTKEY_PLACEHOLDER in raw:
        raise SystemExit(
            f"ERROR: {kernel_path.name} contains the inert CI placeholder VROOTKEY "
            f"(all zeros after 'VROOTKEY'); SourceStorage.cpp:104 will panic at boot! "
            f"Splice the owner 395-byte public VROOTKEY before packing "
            f"(pass --vroot-ref <ref_kernel_or_trusted_key.bin> or call "
            f"splice_vroot_key_and_normalize_lzma)."
        )

    idx, slot = _extract_vroot_slot(raw, kernel_path.name)
    return {
        "name": kernel_path.name,
        "lzma": is_lzma,
        "compressed_bytes": len(data),
        "raw_bytes": len(raw),
        "vrootkey_offset": idx,
        "vrootkey_sha256_prefix": hashlib.sha256(slot).hexdigest()[:16],
    }


def splice_vroot_key_and_normalize_lzma(
    raw_kernel_path: Path,
    vroot_ref_path: Path,
    out_path: Path,
    *,
    preset: int = 6,
) -> dict:
    """Splice a verified 395-byte owner VROOTKEY into a CI kernel and emit EDK II LZMA-alone.

    `vroot_ref_path` may be either a raw 395-byte `trusted-key.bin` or a reference
    `.macho` / `.macho.lzma` kernel already carrying the owner's public VROOTKEY.
    Never prints raw key bytes.
    """
    ref_bytes = vroot_ref_path.read_bytes()
    if len(ref_bytes) == VROOTKEY_LEN and ref_bytes.startswith(VROOTKEY_MAGIC):
        ref_slot = ref_bytes
    else:
        ref_raw, _ = _read_maybe_lzma_kernel(vroot_ref_path)
        _, ref_slot = _extract_vroot_slot(ref_raw, str(vroot_ref_path))

    if ref_slot == VROOTKEY_PLACEHOLDER:
        raise SystemExit(
            f"ERROR: vroot reference {vroot_ref_path} itself contains the inert "
            f"placeholder VROOTKEY; refusing to splice"
        )

    target_raw, _ = _read_maybe_lzma_kernel(raw_kernel_path)
    target_idx, _ = _extract_vroot_slot(target_raw, str(raw_kernel_path))

    patched = bytearray(target_raw)
    patched[target_idx : target_idx + VROOTKEY_LEN] = ref_slot
    patched_bytes = bytes(patched)

    comp = bytearray(lzma.compress(patched_bytes, format=lzma.FORMAT_ALONE, preset=preset))
    if len(comp) < 13 or comp[0] != 0x5D:
        raise SystemExit("ERROR: unexpected LZMA-alone output header")
    comp[5:13] = struct.pack("<Q", len(patched_bytes))

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(bytes(comp))
    info = validate_staged_kernel_macho(out_path)
    print(
        f"[*] Spliced verified VROOTKEY ({info['vrootkey_sha256_prefix']}...) into "
        f"{out_path.name} (EDK II LZMA: {info['compressed_bytes']} B -> {info['raw_bytes']} B)"
    )
    return info


def build_fat32_4k_image(
    stage_dir: Path,
    staged_names: list[str],
    out_img: Path,
    esp_mib: int,
    work_dir: Path,
) -> dict:
    """Create and populate a 4 KiB-sector FAT32 ESP image using host tools or Docker."""
    for dst_name in staged_names:
        if dst_name.endswith(".macho"):
            info = validate_staged_kernel_macho(stage_dir / dst_name)
            print(
                f"[*] Verified staged kernel {dst_name}: lzma={info['lzma']} "
                f"raw={info['raw_bytes']} B vrootkey={info['vrootkey_sha256_prefix']}..."
            )

    out_img.parent.mkdir(parents=True, exist_ok=True)
    use_host_mkfs = bool(shutil.which("mkfs.fat") and shutil.which("mmd") and shutil.which("mcopy"))
    use_host_mformat = bool(shutil.which("mformat") and shutil.which("mmd") and shutil.which("mcopy"))

    if use_host_mkfs or use_host_mformat:
        with out_img.open("wb") as f:
            f.truncate(esp_mib * 1024 * 1024)
        if use_host_mkfs:
            run(["mkfs.fat", "-F", "32", "-S", str(SECTOR_SIZE), "-s", "1", "-n", ESP_VOLUME_LABEL, str(out_img)])
        else:
            run(mformat_4k_cmd(str(out_img), esp_mib))
        run(["mmd", "-i", str(out_img), "::/EFI"])
        run(["mmd", "-i", str(out_img), "::/EFI/UniXNU"])
        run(["mmd", "-i", str(out_img), "::/EFI/UniXNU/Payloads"])
        run(["mcopy", "-i", str(out_img), str(stage_dir / "unixnu.toml"), "::/EFI/UniXNU/unixnu.toml"])
        for dst_name in staged_names:
            run(["mcopy", "-i", str(out_img), str(stage_dir / dst_name), f"::/EFI/UniXNU/Payloads/{dst_name}"])
        if shutil.which("mdir"):
            run(["mdir", "-i", str(out_img), "::/EFI/UniXNU", "::/EFI/UniXNU/Payloads"])
    else:
        # Run inside y700g5-uefi-builder:latest (mounted at /work -> ROOT).
        docker_img = work_dir / "baldur_esp.tmp.img"
        with docker_img.open("wb") as f:
            f.truncate(esp_mib * 1024 * 1024)
        img_rel = docker_img.resolve().relative_to(ROOT.resolve())
        stg_rel = stage_dir.resolve().relative_to(ROOT.resolve())
        img_in_ctr = f"/work/{img_rel}"
        stg_in_ctr = f"/work/{stg_rel}"
        q_img = shlex.quote(img_in_ctr)
        q_toml = shlex.quote(f"{stg_in_ctr}/unixnu.toml")
        mformat_line = shlex.join(mformat_4k_cmd(img_in_ctr, esp_mib))
        copies = "\n".join(
            f"mcopy -i {q_img} {shlex.quote(f'{stg_in_ctr}/{dst_name}')} {shlex.quote(f'::/EFI/UniXNU/Payloads/{dst_name}')}"
            for dst_name in staged_names
        )
        docker_run(
            "set -euo pipefail\n"
            f"if command -v mkfs.fat >/dev/null 2>&1; then\n"
            f"  mkfs.fat -F 32 -S {SECTOR_SIZE} -s 1 -n {shlex.quote(ESP_VOLUME_LABEL)} {q_img}\n"
            f"else\n"
            f"  {mformat_line}\n"
            f"fi\n"
            f"mmd -i {q_img} ::/EFI\n"
            f"mmd -i {q_img} ::/EFI/UniXNU\n"
            f"mmd -i {q_img} ::/EFI/UniXNU/Payloads\n"
            f"mcopy -i {q_img} {q_toml} ::/EFI/UniXNU/unixnu.toml\n"
            f"{copies}\n"
            f"mdir -i {q_img} ::/EFI/UniXNU ::/EFI/UniXNU/Payloads\n"
        )
        shutil.move(str(docker_img), str(out_img))

    return verify_fat32_4k_image(out_img)


def stage_and_pack_esp(args: argparse.Namespace, *, work_dir: Path | None = None) -> dict:
    if args.timeout == 0:
        raise SystemExit(
            "ERROR: --timeout 0 is forbidden (must be < 0 for wait-forever or >= 1 second) "
            "so UniXNUMenuRun never bypasses BaldurButtonsDxe synthetic SCAN_ESC (ForceMenu)"
        )
    m3 = load_m3_packer()
    sdir = args.stage_dir.resolve()
    required = {
        "kernel": sdir / "kernel.macho.lzma",
        "vroot": sdir / "kernel.macho.vroot",
        "trustcache": sdir / "kernel.macho.trustcache",
        "gpuaddon": sdir / "kernel.macho.gpuaddon",
        "data_dbr": sdir / "data.dbr",
        "adt": sdir / "baldur.adt",
    }
    for name, path in required.items():
        if not path.is_file():
            raise SystemExit(f"ERROR: missing Stage-2 input {name}: {path}")

    if work_dir is None:
        work_dir = ROOT / "out" / "esp-work"
    stage_dir = work_dir / "_esp_stage"
    shutil.rmtree(stage_dir, ignore_errors=True)
    stage_dir.mkdir(parents=True, exist_ok=True)

    try:
        kernel_src = required["kernel"]
        if getattr(args, "vroot_ref", None) is not None:
            patched_kernel = work_dir / "kernel.macho.vroot-patched.lzma"
            splice_vroot_key_and_normalize_lzma(kernel_src, args.vroot_ref.resolve(), patched_kernel)
            kernel_src = patched_kernel
        kernel_in = m3.ensure_edk2_lzma_header(kernel_src, work_dir)
        validate_staged_kernel_macho(kernel_in)
        adt_in = m3.ensure_adt_aapl_phandle(required["adt"], work_dir)
        if args.ensure_adt_bluetooth or args.bt_userland_dir is not None:
            adt_in = m3.ensure_adt_bluetooth_node(adt_in, work_dir)
        if args.ensure_adt_appleid:
            adt_in = m3.ensure_adt_appleid_props(adt_in, work_dir, wifi_mac_str=args.wifi_mac)
        if args.ensure_adt_16gb:
            adt_in = m3.ensure_adt_memory_16gb(adt_in, work_dir, kernel_path=kernel_in)
        adt_text_fixups: list[str] = []
        if getattr(args, "adt_display_fixups", False):
            adt_text_fixups = list(m3.BALDUR_MACOS27_DISPLAY_TEXT_FIXUPS)
            adt_in = m3.ensure_adt_text_fixups(adt_in, work_dir, adt_text_fixups)

        gpuaddon_in = (
            m3.inject_gpu_firmware(
                required["gpuaddon"],
                args.gpu_fw_dir.resolve(),
                work_dir,
                allow_missing_zap=args.allow_missing_zap,
            )
            if args.gpu_fw_dir is not None
            else required["gpuaddon"]
        )
        trustcache_in = required["trustcache"]
        if args.bt_userland_dir is not None:
            gpuaddon_in, trustcache_in = m3.inject_bt_userland(
                gpuaddon_in, trustcache_in, args.bt_userland_dir.resolve(), work_dir
            )
        if args.wifi_userland_dir is not None:
            gpuaddon_in, trustcache_in = m3.inject_wifi_userland(
                gpuaddon_in, trustcache_in, args.wifi_userland_dir.resolve(), work_dir
            )
        if args.absentd_dir is not None:
            gpuaddon_in, trustcache_in = m3.inject_absentd(
                gpuaddon_in, trustcache_in, args.absentd_dir.resolve(), work_dir
            )
        ids_compat_staged = False
        if args.ids_compat_dir is not None:
            gpuaddon_in, trustcache_in = m3.inject_ids_compat(
                gpuaddon_in, trustcache_in, args.ids_compat_dir, work_dir
            )
            ids_compat_staged = True
        airdrop_compat_staged = False
        if args.airdrop_compat_dir is not None:
            gpuaddon_in, trustcache_in = m3.inject_airdrop_compat(
                gpuaddon_in, trustcache_in, args.airdrop_compat_dir, work_dir
            )
            airdrop_compat_staged = True
        if args.enable_runtime_jobs:
            gpuaddon_in, _ = m3.inject_runtime_jobs(gpuaddon_in, work_dir)
        else:
            gpuaddon_in = m3.strip_runtime_jobs(gpuaddon_in, work_dir)
        if args.audio_hal_dir is not None:
            gpuaddon_in, trustcache_in = m3.inject_audio_hal(
                gpuaddon_in, trustcache_in, args.audio_hal_dir.resolve(), work_dir
            )
        if args.audio_fw_dir is not None:
            gpuaddon_in = m3.inject_audio_amp_scripts(
                gpuaddon_in, args.audio_fw_dir.resolve(), work_dir
            )
        if args.nativemetal_dir is not None and args.turnipmetal_dir is not None:
            raise SystemExit("ERROR: --nativemetal-dir and --turnipmetal-dir are mutually exclusive")
        if args.nativemetal_dir is not None:
            gpuaddon_in, trustcache_in = m3.inject_nativemetal_bundle(
                gpuaddon_in, trustcache_in, args.nativemetal_dir.resolve(), work_dir
            )
        if args.turnipmetal_dir is not None:
            gpuaddon_in, trustcache_in = m3.inject_turnipmetal_bundle(
                gpuaddon_in, trustcache_in, args.turnipmetal_dir.resolve(), work_dir
            )
        if args.video_fw is not None:
            gpuaddon_in = m3.inject_video_firmware(
                gpuaddon_in, args.video_fw.resolve(), work_dir
            )
        if args.video_service_dir is not None:
            gpuaddon_in, trustcache_in = m3.inject_video_service(
                gpuaddon_in, trustcache_in, args.video_service_dir.resolve(), work_dir
            )

        turnipmetal_verification: dict | None = None
        if args.turnipmetal_dir is not None or m3.ngpuadd2_has_turnipmetal(gpuaddon_in):
            turnipmetal_verification = m3.verify_final_turnipmetal_boot_payload(
                gpuaddon_in, trustcache_in, allow_missing_zap=args.allow_missing_zap
            )

        extra_tokens = args.extra_args.split() if args.extra_args.strip() else []
        boot_args = m3.resolve_bootargs(args.root_partition, extra_tokens)
        install_max_len = len(f"{boot_args} data-reset=1".encode("ascii"))
        if install_max_len > 1000:
            raise SystemExit(
                f"FATAL: ESP install boot-args exceed 1000 B budget ({install_max_len} B > 1000 B): {boot_args}"
            )
        print(f"[*] ESP boot-args ({len(boot_args)} B, install max {install_max_len} B): {boot_args}")

        toml_text = build_unixnu_toml(boot_args, args.timeout)
        (stage_dir / "unixnu.toml").write_text(toml_text, encoding="utf-8")

        staged_files = [
            (kernel_in, "kernel.macho"),
            (adt_in, "kernel.macho.adt"),
            (required["vroot"], "kernel.macho.vroot"),
            (trustcache_in, "kernel.macho.trustcache"),
            (gpuaddon_in, "kernel.macho.gpuaddon"),
            (required["data_dbr"], "scratch-data.img"),
        ]
        total_bytes = len(toml_text.encode("utf-8"))
        file_sizes: dict[str, int] = {"unixnu.toml": len(toml_text.encode("utf-8"))}
        file_sha256: dict[str, str] = {
            "unixnu.toml": hashlib.sha256(toml_text.encode("utf-8")).hexdigest()
        }
        print("[*] ESP FAT32 payload staging breakdown (6 payload files + unixnu.toml):")
        for src, dst_name in staged_files:
            dst = stage_dir / dst_name
            shutil.copy2(src, dst)
            sz = dst.stat().st_size
            total_bytes += sz
            file_sizes[dst_name] = sz
            file_sha256[dst_name] = m3.sha256_file(dst)
            print(f"    stage {dst_name:24s} {sz:11,d} B ({sz / (1 << 20):6.2f} MiB)")

        needed_mib = int(math.ceil(total_bytes / (1 << 20))) + ESP_OVERHEAD_MIB
        if args.esp_mib > ESP_MAX_MIB:
            raise SystemExit(f"ERROR: --esp-mib {args.esp_mib} exceeds {ESP_MAX_MIB} MiB `baldur_esp` partition")
        if needed_mib > ESP_MAX_MIB:
            raise SystemExit(
                f"ERROR: staged ESP payload needs {needed_mib} MiB (> {ESP_MAX_MIB} MiB `baldur_esp` partition)"
            )
        esp_mib = max(args.esp_mib, needed_mib)
        if esp_mib < ESP_MIN_FAT32_4K_MIB:
            print(
                f"[*] Auto-adjusting 4 KiB-sector FAT32 size from {esp_mib} MiB -> {ESP_MIN_FAT32_4K_MIB} MiB "
                "(FAT32 requires >= 65,525 clusters at 4096 B/sector)"
            )
            esp_mib = ESP_MIN_FAT32_4K_MIB

        esp_bytes = esp_mib * (1 << 20)
        headroom_bytes = esp_bytes - total_bytes
        print(
            f"    TOTAL net bytes:             {total_bytes:11,d} B ({total_bytes / (1 << 20):6.2f} MiB) | "
            f"ESP alloc={esp_mib} MiB (4 KiB sectors, ceiling={ESP_MAX_MIB} MiB, headroom={headroom_bytes:+,d} B)"
        )

        fat_meta: dict | None = None
        esp_sha256: str | None = None
        if not args.dry_run_manifest:
            fat_meta = build_fat32_4k_image(
                stage_dir,
                [dst_name for _, dst_name in staged_files],
                args.out,
                esp_mib,
                work_dir,
            )
            esp_sha256 = m3.sha256_file(args.out)

        actual_runtime_jobs = m3.list_runtime_jobs_in_ngpuadd2(stage_dir / "kernel.macho.gpuaddon")

        report = {
            "schema": 1,
            "esp_img": str(args.out),
            "esp_img_sha256": esp_sha256,
            "dry_run": bool(args.dry_run_manifest),
            "sector_size": SECTOR_SIZE,
            "volume_label": ESP_VOLUME_LABEL,
            "esp_mib": esp_mib,
            "esp_partition_ceiling_mib": ESP_MAX_MIB,
            "fat32_verified": fat_meta,
            "payload_breakdown": {
                "files_bytes": file_sizes,
                "files_sha256": file_sha256,
                "net_bytes": total_bytes,
                "overhead_mib": ESP_OVERHEAD_MIB,
                "needed_mib": needed_mib,
                "headroom_bytes": headroom_bytes,
            },
            "turnipmetal_verified": turnipmetal_verification,
            "ids_compat_staged": ids_compat_staged,
            "airdrop_compat_staged": airdrop_compat_staged,
            "adt_text_fixups": adt_text_fixups,
            "runtime_jobs": actual_runtime_jobs,
            "runtime_jobs_staged": actual_runtime_jobs,
            "root_partition": args.root_partition,
            "boot_args": boot_args,
        }
        manifest_path = args.out.with_suffix(".json")
        manifest_path.parent.mkdir(parents=True, exist_ok=True)
        manifest_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        if args.dry_run_manifest:
            print(f"[+] ESP dry-run manifest OK: {manifest_path} (alloc={esp_mib} MiB, net={total_bytes:,d} B)")
        else:
            print(f"[+] ESP FAT32 image OK: {args.out} ({esp_mib} MiB, 4 KiB/sec, sha256={esp_sha256})")
        return report
    finally:
        shutil.rmtree(stage_dir, ignore_errors=True)


# --------------------------------------------------------------------------
# Offline self-test (no Docker, no mtools, no IPSW binaries required)
# --------------------------------------------------------------------------

def _build_synthetic_stage_dir(stage_dir: Path) -> None:
    m3 = load_m3_packer()
    # 1. LZMA-alone kernel containing darwinboot-dram-banks marker and non-zero synthetic VROOTKEY
    synth_vroot = VROOTKEY_MAGIC + bytes([(i * 37 + 11) & 0xFF for i in range(VROOTKEY_LEN - len(VROOTKEY_MAGIC))])
    raw_kernel = b"\xcf\xfa\xed\xfe" + b"darwinboot-dram-banks" + (b"\x00" * 64) + synth_vroot + (b"\x00" * 4096)
    (stage_dir / "kernel.macho.lzma").write_bytes(lzma.compress(raw_kernel, format=lzma.FORMAT_ALONE))

    # 2. Minimal valid ADT with /chosen (unique-chip-id), /defaults, /arm-io
    chosen = m3.adt_build_node("chosen", [
        ("unique-chip-id", bytes.fromhex("1122334455667788")),
    ])
    defaults = m3.adt_build_node("defaults", [
        ("sleep-disabled", struct.pack("<I", 1)),
    ])
    arm_io = m3.adt_build_node("arm-io", [
        ("phandle", struct.pack("<I", 1)),
    ])
    root_adt = m3.adt_build_node("device-tree", [], [chosen, defaults, arm_io])
    (stage_dir / "baldur.adt").write_bytes(root_adt)

    # 3. Minimal vroot + data.dbr
    (stage_dir / "kernel.macho.vroot").write_bytes(b"VROOTTEST" + b"\x00" * 512)
    (stage_dir / "data.dbr").write_bytes(b"DBRDISK1" + b"\x00" * 512)

    # 4. Minimal valid v2 TrustCache bundle
    h0 = hashlib.sha256(b"baldur-esp-selftest").digest()[:20]
    mod = struct.pack("<I16sI", 2, uuid.uuid4().bytes, 1) + h0 + bytes([2, 0, 0, 0])
    tc_blob = struct.pack("<II", 1, 8) + mod
    assert m3.valid_trustcache_bundle(tc_blob)
    (stage_dir / "kernel.macho.trustcache").write_bytes(tc_blob)

    # 5. Minimal valid NGPUADD2 (without TurnipMetal, testing generic ESP staging)
    name_b = b"bootshim/apfs_boot_util\x00"
    raw_b = b"dummy-shim"
    packed_b = zlib.compress(raw_b, 9)
    body = struct.pack("<IIQQ", len(name_b), 0o755, len(raw_b), len(packed_b)) + m3.pad8_bytes(name_b) + m3.pad8_bytes(packed_b)
    addon = b"NGPUADD2" + struct.pack("<IIQ", 1, 0, 24 + len(body)) + body
    (stage_dir / "kernel.macho.gpuaddon").write_bytes(addon)


def _build_synthetic_signed_arm64e_dylib(
    path: Path,
    ident: bytes,
    page_shift: int = 12,
    filetype: int = 6,
) -> bytes:
    """Build a minimal valid thin 64-bit arm64e Mach-O with a SHA-256 CodeDirectory and return its 20B CDHash."""
    # CodeDirectory (CSMAGIC_CODEDIRECTORY = 0xFADE0C02, hashType = 2 [SHA-256], pageSize = page_shift).
    cd_body = bytearray(44)
    struct.pack_into(">II", cd_body, 0, 0xFADE0C02, len(cd_body) + len(ident) + 1)
    cd_body[37] = 2           # CS_HASHTYPE_SHA256
    cd_body[39] = page_shift  # log2(page_size): 12 -> 4096
    cd = bytes(cd_body) + ident + b"\x00"
    # SuperBlob (CSMAGIC_EMBEDDED_SIGNATURE = 0xFADE0CC0) with 1 CodeDirectory slot.
    sb_hdr_len = 12 + 8
    sb = struct.pack(">IIIII", 0xFADE0CC0, sb_hdr_len + len(cd), 1, 0, sb_hdr_len) + cd
    # Thin 64-bit Mach-O header (32 B) + 1 LC_CODE_SIGNATURE (16 B) + SuperBlob at offset 48.
    hdr = struct.pack("<8I", 0xFEEDFACF, 0x0100000C, 2, filetype, 1, 16, 0, 0)
    lc = struct.pack("<4I", 0x1D, 16, 48, len(sb))
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(hdr + lc + sb)
    return hashlib.sha256(cd).digest()[:20]


def run_self_test() -> None:
    m3 = load_m3_packer()
    with tempfile.TemporaryDirectory(prefix="baldur-esp-selftest-") as td:
        tmp = Path(td)
        # 1. Verify FAT32 4 KiB sector validator accepts 4096 B/sec and rejects 512 B/sec
        good_img = tmp / "good4k.img"
        n_sec = 4
        bs = bytearray(n_sec * SECTOR_SIZE)
        struct.pack_into("<H", bs, 11, 4096)
        bs[13] = 1
        struct.pack_into("<I", bs, 32, n_sec)
        bs[71:82] = ESP_VOLUME_LABEL.ljust(11).encode("ascii")
        bs[82:90] = b"FAT32   "
        bs[510:512] = b"\x55\xaa"
        good_img.write_bytes(bytes(bs))
        fmeta = verify_fat32_4k_image(good_img)
        assert fmeta["sector_size"] == 4096 and fmeta["volume_label"] == ESP_VOLUME_LABEL

        bad512 = tmp / "bad512.img"
        bs512 = bytearray(bs)
        struct.pack_into("<H", bs512, 11, 512)
        bad512.write_bytes(bytes(bs512))
        try:
            verify_fat32_4k_image(bad512)
            raise AssertionError("Expected 512-byte sector FAT32 to be rejected")
        except SystemExit:
            pass

        # 2. Verify unixnu.toml dual-boot entries, timeout==0 guard, and mformat 4K geometry flags
        toml_ok = build_unixnu_toml("debug=0x14e", 5)
        assert 'id = "android"' in toml_ok
        assert 'path = "fv:B8D4E2A1-6C39-4F07-9E51-3A8D7F2C6B14"' in toml_ok
        assert 'id = "tools"' in toml_ok
        assert 'action = "tools"' in toml_ok
        assert "timeout = -1" in build_unixnu_toml("debug=0x14e", -1)
        try:
            build_unixnu_toml("debug=0x14e", 0)
            raise AssertionError("Expected timeout == 0 to be rejected")
        except SystemExit:
            pass

        mf_cmd = mformat_4k_cmd("/work/baldur_esp.img", 260)
        assert mf_cmd == [
            "mformat", "-F", "-S", "5", "-M", "4096",
            "-T", str(260 * 256), "-c", "1",
            "-i", "/work/baldur_esp.img", "-v", ESP_VOLUME_LABEL, "::",
        ], f"unexpected mformat command: {mf_cmd!r}"

        # 3. Synthesize signed 4K arm64e ids-compat and airdrop-compat bundles + reports
        ids_dir = tmp / "ids-compat"
        ids_dylib = ids_dir / "lib/libunixnu_ids_compat.dylib"
        ids_cdh = _build_synthetic_signed_arm64e_dylib(ids_dylib, b"org.unixnu.ids-compat")
        (ids_dir / "report.json").write_text(json.dumps({
            "built": True,
            "target": "macos27",
            "page_size": 4096,
            "cdhash": ids_cdh.hex(),
            "files": {"lib/libunixnu_ids_compat.dylib": hashlib.sha256(ids_dylib.read_bytes()).hexdigest()},
        }), encoding="utf-8")

        airdrop_dir = tmp / "airdrop-compat"
        airdrop_dylib = airdrop_dir / "lib/libunixnu_airdrop_compat.dylib"
        airdrop_cdh = _build_synthetic_signed_arm64e_dylib(airdrop_dylib, b"org.unixnu.airdrop-compat")
        (airdrop_dir / "report.json").write_text(json.dumps({
            "built": True,
            "target": "macos27",
            "page_size": 4096,
            "cdhash": airdrop_cdh.hex(),
            "files": {"lib/libunixnu_airdrop_compat.dylib": hashlib.sha256(airdrop_dylib.read_bytes()).hexdigest()},
        }), encoding="utf-8")

        # 4. Verify full staging + ADT 16GB/BT/AppleID + ids-compat + airdrop-compat + 3 runtime LaunchDaemons
        sdir = tmp / "stage"
        sdir.mkdir()
        _build_synthetic_stage_dir(sdir)
        out_img = tmp / "baldur_esp.img"
        work_on = tmp / "work-on"
        ns = argparse.Namespace(
            stage_dir=sdir,
            root_partition="unixnu",
            timeout=5,
            esp_mib=256,
            extra_args="",
            gpu_fw_dir=None,
            allow_missing_zap=False,
            bt_userland_dir=None,
            wifi_userland_dir=None,
            absentd_dir=None,
            ids_compat_dir=ids_dir,
            airdrop_compat_dir=airdrop_dir,
            enable_runtime_jobs=True,
            audio_hal_dir=None,
            audio_fw_dir=None,
            nativemetal_dir=None,
            turnipmetal_dir=None,
            video_fw=None,
            video_service_dir=None,
            ensure_adt_bluetooth=True,
            ensure_adt_appleid=True,
            ensure_adt_16gb=True,
            wifi_mac="fa:d4:2b:db:d1:91",
            out=out_img,
            dry_run_manifest=True,
        )
        report = stage_and_pack_esp(ns, work_dir=work_on)
        assert report["sector_size"] == 4096
        assert report["esp_mib"] == ESP_MIN_FAT32_4K_MIB
        assert report["esp_partition_ceiling_mib"] == ESP_MAX_MIB
        assert report["ids_compat_staged"] is True
        assert report["airdrop_compat_staged"] is True
        assert len(report["runtime_jobs"]) == 3
        assert report["runtime_jobs"] == report["runtime_jobs_staged"]
        assert out_img.with_suffix(".json").is_file()
        assert len(report["payload_breakdown"]["files_bytes"]) == 7
        assert "baldur-root-partition=unixnu" in report["boot_args"]

        # Verify merged NGPUADD2 entries + TrustCache CDHashes
        final_addon = work_on / "kernel.macho.runtimejobs.gpuaddon"
        final_tc = work_on / "kernel.macho.airdropcompat.trustcache"
        entries = {name: (mode, raw_size, zlib.decompress(packed)) for name, mode, raw_size, packed in m3.parse_ngpuadd2(final_addon)}
        assert "lib/libunixnu_ids_compat.dylib" in entries and entries["lib/libunixnu_ids_compat.dylib"][0] == 0o755
        assert "lib/libunixnu_airdrop_compat.dylib" in entries and entries["lib/libunixnu_airdrop_compat.dylib"][0] == 0o755
        expected_jobs = {
            "Library/LaunchDaemons/org.unixnu.spotlight-off.plist": "org.unixnu.spotlight-off",
            "Library/LaunchDaemons/org.unixnu.securetoken-disable.plist": "org.unixnu.securetoken-disable",
            "Library/LaunchDaemons/org.unixnu.powerlog-after-unlock.plist": "org.unixnu.powerlog-after-unlock",
        }
        for rel, label in expected_jobs.items():
            assert rel in entries, f"missing LaunchDaemon {rel}"
            mode, _sz, body = entries[rel]
            assert mode == 0o644, f"{rel} mode {oct(mode)} != 0o644"
            pl = plistlib.loads(body)
            assert pl["Label"] == label and pl["RunAtLoad"] is True
            if label == "org.unixnu.spotlight-off":
                assert "/private/var/db/.unixnu-spotlight-enable" in pl["ProgramArguments"][2]
        tc_hashes = m3.trustcache_existing_hashes(final_tc)
        assert ids_cdh in tc_hashes, "ids-compat CDHash missing from TrustCache"
        assert airdrop_cdh in tc_hashes, "airdrop-compat CDHash missing from TrustCache"

        # 5. Verify --no-enable-runtime-jobs strips pre-existing LaunchDaemons and reports runtime_jobs == []
        sdir_pre = tmp / "stage-with-jobs"
        shutil.copytree(sdir, sdir_pre)
        shutil.copy2(final_addon, sdir_pre / "kernel.macho.gpuaddon")
        pre_sha = m3.sha256_file(sdir_pre / "kernel.macho.gpuaddon")
        assert len(m3.list_runtime_jobs_in_ngpuadd2(sdir_pre / "kernel.macho.gpuaddon")) == 3

        work_off = tmp / "work-off"
        ns_off = argparse.Namespace(**{
            **vars(ns),
            "stage_dir": sdir_pre,
            "enable_runtime_jobs": False,
            "out": tmp / "baldur_esp_off.img",
        })
        rep_off = stage_and_pack_esp(ns_off, work_dir=work_off)
        assert rep_off["runtime_jobs"] == []
        assert rep_off["runtime_jobs_staged"] == []
        stripped_addon = work_off / "kernel.macho.noruntimejobs.gpuaddon"
        assert stripped_addon.is_file()
        assert m3.sha256_file(stripped_addon) != pre_sha
        assert rep_off["payload_breakdown"]["files_sha256"]["kernel.macho.gpuaddon"] == m3.sha256_file(stripped_addon)
        off_entries = {name for name, _, _, _ in m3.parse_ngpuadd2(stripped_addon)}
        for rel in expected_jobs:
            assert rel not in off_entries, f"unexpected LaunchDaemon {rel} remained after --no-enable-runtime-jobs"

        # 6. Negative fail-closed tests for compat dylib strict validation (GPT P1-5)
        def _expect_compat_reject(case_name: str, compat_dir: Path) -> None:
            try:
                m3.inject_ids_compat(
                    sdir / "kernel.macho.gpuaddon",
                    sdir / "kernel.macho.trustcache",
                    compat_dir,
                    tmp / f"work-bad-{case_name}",
                )
            except SystemExit:
                return
            raise AssertionError(f"Expected compat dylib case {case_name!r} to be rejected")

        # 6a. Missing report.json
        bad_no_rep = tmp / "ids-no-report"
        shutil.copytree(ids_dir, bad_no_rep)
        (bad_no_rep / "report.json").unlink()
        _expect_compat_reject("missing-report", bad_no_rep)

        # 6b. report.json missing/wrong built, target, page_size
        bad_built_false = tmp / "ids-built-false"
        shutil.copytree(ids_dir, bad_built_false)
        rep_bf = json.loads((bad_built_false / "report.json").read_text(encoding="utf-8"))
        rep_bf["built"] = False
        (bad_built_false / "report.json").write_text(json.dumps(rep_bf), encoding="utf-8")
        _expect_compat_reject("built-false", bad_built_false)

        bad_no_built = tmp / "ids-missing-built"
        shutil.copytree(ids_dir, bad_no_built)
        rep_nb = json.loads((bad_no_built / "report.json").read_text(encoding="utf-8"))
        del rep_nb["built"]
        (bad_no_built / "report.json").write_text(json.dumps(rep_nb), encoding="utf-8")
        _expect_compat_reject("missing-built", bad_no_built)

        bad_no_target = tmp / "ids-missing-target"
        shutil.copytree(ids_dir, bad_no_target)
        rep_nt = json.loads((bad_no_target / "report.json").read_text(encoding="utf-8"))
        del rep_nt["target"]
        (bad_no_target / "report.json").write_text(json.dumps(rep_nt), encoding="utf-8")
        _expect_compat_reject("missing-target", bad_no_target)

        bad_wrong_target = tmp / "ids-wrong-target"
        shutil.copytree(ids_dir, bad_wrong_target)
        rep_wt = json.loads((bad_wrong_target / "report.json").read_text(encoding="utf-8"))
        rep_wt["target"] = "macos26"
        (bad_wrong_target / "report.json").write_text(json.dumps(rep_wt), encoding="utf-8")
        _expect_compat_reject("wrong-target", bad_wrong_target)

        bad_no_pagesize = tmp / "ids-missing-pagesize"
        shutil.copytree(ids_dir, bad_no_pagesize)
        rep_np = json.loads((bad_no_pagesize / "report.json").read_text(encoding="utf-8"))
        del rep_np["page_size"]
        (bad_no_pagesize / "report.json").write_text(json.dumps(rep_np), encoding="utf-8")
        _expect_compat_reject("missing-pagesize", bad_no_pagesize)

        bad_wrong_pagesize = tmp / "ids-wrong-pagesize"
        shutil.copytree(ids_dir, bad_wrong_pagesize)
        rep_wp = json.loads((bad_wrong_pagesize / "report.json").read_text(encoding="utf-8"))
        rep_wp["page_size"] = 16384
        (bad_wrong_pagesize / "report.json").write_text(json.dumps(rep_wp), encoding="utf-8")
        _expect_compat_reject("wrong-pagesize", bad_wrong_pagesize)

        bad_float_pagesize = tmp / "ids-float-pagesize"
        shutil.copytree(ids_dir, bad_float_pagesize)
        rep_fp = json.loads((bad_float_pagesize / "report.json").read_text(encoding="utf-8"))
        rep_fp["page_size"] = 4096.0
        (bad_float_pagesize / "report.json").write_text(json.dumps(rep_fp), encoding="utf-8")
        _expect_compat_reject("float-pagesize", bad_float_pagesize)

        # 6c. report.json missing cdhash / wrong cdhash type / mismatched cdhash
        bad_no_cdh = tmp / "ids-no-cdhash"
        shutil.copytree(ids_dir, bad_no_cdh)
        rep_nc = json.loads((bad_no_cdh / "report.json").read_text(encoding="utf-8"))
        del rep_nc["cdhash"]
        (bad_no_cdh / "report.json").write_text(json.dumps(rep_nc), encoding="utf-8")
        _expect_compat_reject("missing-cdhash", bad_no_cdh)

        bad_type_cdh = tmp / "ids-bad-cdhash-type"
        shutil.copytree(ids_dir, bad_type_cdh)
        rep_tc = json.loads((bad_type_cdh / "report.json").read_text(encoding="utf-8"))
        rep_tc["cdhash"] = 123456
        (bad_type_cdh / "report.json").write_text(json.dumps(rep_tc), encoding="utf-8")
        _expect_compat_reject("bad-cdhash-type", bad_type_cdh)

        bad_mismatch_cdh = tmp / "ids-mismatch-cdhash"
        shutil.copytree(ids_dir, bad_mismatch_cdh)
        rep_mc = json.loads((bad_mismatch_cdh / "report.json").read_text(encoding="utf-8"))
        rep_mc["cdhash"] = "00" * 20
        (bad_mismatch_cdh / "report.json").write_text(json.dumps(rep_mc), encoding="utf-8")
        _expect_compat_reject("mismatch-cdhash", bad_mismatch_cdh)

        # 6d. Mach-O filetype == MH_EXECUTE (2) instead of MH_DYLIB (6), even with matching report
        bad_exec = tmp / "ids-mh-execute"
        bad_exec_bin = bad_exec / "lib/libunixnu_ids_compat.dylib"
        bad_exec_cdh = _build_synthetic_signed_arm64e_dylib(
            bad_exec_bin, b"org.unixnu.ids-compat", filetype=2
        )
        (bad_exec / "report.json").write_text(json.dumps({
            "built": True,
            "target": "macos27",
            "page_size": 4096,
            "cdhash": bad_exec_cdh.hex(),
            "files": {"lib/libunixnu_ids_compat.dylib": hashlib.sha256(bad_exec_bin.read_bytes()).hexdigest()},
        }), encoding="utf-8")
        _expect_compat_reject("mh-execute", bad_exec)

        # 6e. Symlink compat_dir (both direct and end-to-end via stage_and_pack_esp), symlink subdir, symlink dylib, symlink report.json
        bad_sym_dir = tmp / "ids-symlink-dir"
        bad_sym_dir.symlink_to(ids_dir, target_is_directory=True)
        _expect_compat_reject("symlink-dir", bad_sym_dir)

        for field_name, sym_path in (("ids_compat_dir", bad_sym_dir), ("airdrop_compat_dir", tmp / "airdrop-symlink-dir")):
            if not sym_path.is_symlink():
                sym_path.symlink_to(airdrop_dir, target_is_directory=True)
            ns_sym = argparse.Namespace(**{
                **vars(ns),
                field_name: sym_path,
                "out": tmp / f"baldur_esp_{field_name}_sym.img",
            })
            try:
                stage_and_pack_esp(ns_sym, work_dir=tmp / f"work-sym-{field_name}")
                raise AssertionError(f"Expected stage_and_pack_esp to reject directory symlink for {field_name}")
            except SystemExit:
                pass

        bad_sym_subdir = tmp / "ids-symlink-subdir"
        bad_sym_subdir.mkdir()
        shutil.copy2(ids_dir / "report.json", bad_sym_subdir / "report.json")
        (bad_sym_subdir / "lib").symlink_to(ids_dir / "lib", target_is_directory=True)
        _expect_compat_reject("symlink-subdir", bad_sym_subdir)

        bad_sym_dylib = tmp / "ids-symlink-dylib"
        (bad_sym_dylib / "lib").mkdir(parents=True)
        shutil.copy2(ids_dir / "report.json", bad_sym_dylib / "report.json")
        (bad_sym_dylib / "lib/libunixnu_ids_compat.dylib").symlink_to(ids_dylib)
        _expect_compat_reject("symlink-dylib", bad_sym_dylib)

        bad_sym_rep = tmp / "ids-symlink-report"
        (bad_sym_rep / "lib").mkdir(parents=True)
        shutil.copy2(ids_dylib, bad_sym_rep / "lib/libunixnu_ids_compat.dylib")
        (bad_sym_rep / "report.json").symlink_to(ids_dir / "report.json")
        _expect_compat_reject("symlink-report", bad_sym_rep)

        # 6f. Whole-file SHA-256 tampering
        bad_sha = tmp / "ids-tampered-sha"
        shutil.copytree(ids_dir, bad_sha)
        tampered = bytearray((bad_sha / "lib/libunixnu_ids_compat.dylib").read_bytes())
        tampered.extend(b"\x00")
        (bad_sha / "lib/libunixnu_ids_compat.dylib").write_bytes(bytes(tampered))
        _expect_compat_reject("tampered-sha256", bad_sha)

        # 5. Verify fail-closed kernel VROOTKEY + EDK II LZMA header gate (single & multi-boot)
        ktest_dir = tmp / "kernel_gate"
        ktest_dir.mkdir()
        real_vroot = VROOTKEY_MAGIC + bytes([(i * 19 + 7) & 0xFF for i in range(VROOTKEY_LEN - len(VROOTKEY_MAGIC))])
        ci_raw = b"\xcf\xfa\xed\xfe" + b"darwinboot-dram-banks" + VROOTKEY_PLACEHOLDER + (b"\x00" * 512)
        ref_raw = b"\xcf\xfa\xed\xfe" + b"darwinboot-dram-banks" + real_vroot + (b"\x00" * 512)

        def _make_edk2_lzma(raw_b: bytes) -> bytes:
            c = bytearray(lzma.compress(raw_b, format=lzma.FORMAT_ALONE))
            c[5:13] = struct.pack("<Q", len(raw_b))
            return bytes(c)

        # 5a. Placeholder VROOTKEY must be rejected (both raw and EDK II LZMA, and via build_fat32_4k_image)
        ci_lzma = ktest_dir / "m16.macho"
        ci_lzma.write_bytes(_make_edk2_lzma(ci_raw))
        try:
            validate_staged_kernel_macho(ci_lzma)
            raise AssertionError("placeholder VROOTKEY LZMA unexpectedly accepted")
        except SystemExit as exc:
            assert "placeholder VROOTKEY" in str(exc), f"unexpected error: {exc}"
        try:
            build_fat32_4k_image(ktest_dir, ["m16.macho"], ktest_dir / "should-not-exist.img", 260, ktest_dir)
            raise AssertionError("build_fat32_4k_image unexpectedly accepted placeholder VROOTKEY")
        except SystemExit as exc:
            assert "placeholder VROOTKEY" in str(exc), f"unexpected error: {exc}"
        assert not (ktest_dir / "should-not-exist.img").exists()

        # 5b. Unknown LZMA size (0xffffffffffffffff) must be rejected
        bad_hdr = ktest_dir / "unknown-size.macho"
        bad_hdr.write_bytes(lzma.compress(ref_raw, format=lzma.FORMAT_ALONE))
        try:
            validate_staged_kernel_macho(bad_hdr)
            raise AssertionError("0xffffffffffffffff LZMA header unexpectedly accepted")
        except SystemExit as exc:
            assert "0xffffffffffffffff" in str(exc), f"unexpected error: {exc}"

        # 5c. Mismatched LZMA uncompressed size header must be rejected
        mismatch_hdr = bytearray(_make_edk2_lzma(ref_raw))
        mismatch_hdr[5:13] = struct.pack("<Q", len(ref_raw) + 4096)
        (ktest_dir / "mismatch-size.macho").write_bytes(bytes(mismatch_hdr))
        try:
            validate_staged_kernel_macho(ktest_dir / "mismatch-size.macho")
            raise AssertionError("mismatched LZMA header size unexpectedly accepted")
        except SystemExit as exc:
            assert "actual decompressed bytes" in str(exc) or "failed LZMA decompression" in str(exc), f"unexpected error: {exc}"

        # 5d. splice_vroot_key_and_normalize_lzma works from both reference kernel and 395B trusted-key.bin
        ref_lzma = ktest_dir / "ref.macho"
        ref_lzma.write_bytes(_make_edk2_lzma(ref_raw))
        key_bin = ktest_dir / "trusted-key.bin"
        key_bin.write_bytes(real_vroot)

        out_from_ref = ktest_dir / "patched-from-ref.macho"
        info1 = splice_vroot_key_and_normalize_lzma(ci_lzma, ref_lzma, out_from_ref)
        out_from_key = ktest_dir / "patched-from-key.macho"
        info2 = splice_vroot_key_and_normalize_lzma(ci_lzma, key_bin, out_from_key)
        assert info1["vrootkey_sha256_prefix"] == info2["vrootkey_sha256_prefix"] == hashlib.sha256(real_vroot).hexdigest()[:16]
        assert out_from_ref.read_bytes()[5:13] == struct.pack("<Q", len(ci_raw))
        assert out_from_key.read_bytes()[5:13] == struct.pack("<Q", len(ci_raw))

        # 5e. Refusing placeholder reference
        try:
            splice_vroot_key_and_normalize_lzma(ci_lzma, ci_lzma, ktest_dir / "bad-ref-out.macho")
            raise AssertionError("placeholder reference unexpectedly accepted")
        except SystemExit as exc:
            assert "placeholder VROOTKEY" in str(exc), f"unexpected error: {exc}"

    print("[+] pack-esp-payload.py --self-test PASSED! (4 KiB FAT32 + ADT + VROOTKEY/LZMA gate + ids/airdrop compat + 3 runtime LaunchDaemons OK)")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stage-dir", type=Path,
                    help="Directory containing decrypted kernel.macho.lzma, .vroot, .trustcache, .gpuaddon, data.dbr, baldur.adt")
    ap.add_argument("--vroot-ref", type=Path, default=None,
                    help="Optional reference kernel (.macho/.macho.lzma) or 395-byte trusted-key.bin to splice the owner public VROOTKEY into a CI kernel before packing")
    ap.add_argument("--root-partition", default="unixnu")
    ap.add_argument("--timeout", type=int, default=5)
    ap.add_argument("--esp-mib", type=int, default=256,
                    help="Target ESP FAT32 size in MiB (default: 256 -> auto-adjusted to 260 MiB min for 4K FAT32; max: 1024)")
    ap.add_argument("--extra-args", default="")
    ap.add_argument("--gpu-fw-dir", type=Path, default=None)
    ap.add_argument("--allow-missing-zap", action="store_true")
    ap.add_argument("--bt-userland-dir", type=Path, default=None)
    ap.add_argument("--wifi-userland-dir", type=Path, default=None)
    ap.add_argument("--absentd-dir", type=Path, default=None)
    ap.add_argument("--ids-compat-dir", type=Path, default=None)
    ap.add_argument("--airdrop-compat-dir", type=Path, default=None)
    ap.add_argument("--enable-runtime-jobs", action=argparse.BooleanOptionalAction, default=True)
    ap.add_argument("--audio-hal-dir", type=Path, default=None)
    ap.add_argument("--audio-fw-dir", type=Path, default=None)
    ap.add_argument("--nativemetal-dir", type=Path, default=None)
    ap.add_argument("--turnipmetal-dir", type=Path, default=None)
    ap.add_argument("--video-fw", type=Path, default=None)
    ap.add_argument("--video-service-dir", type=Path, default=None)
    ap.add_argument("--allow-video-service-without-fw", action="store_true")
    ap.add_argument("--ensure-adt-bluetooth", action="store_true")
    ap.add_argument("--ensure-adt-appleid", action="store_true")
    ap.add_argument("--ensure-adt-16gb", action=argparse.BooleanOptionalAction, default=True)
    ap.add_argument("--adt-display-fixups", action=argparse.BooleanOptionalAction, default=False,
                    help="Inject verified 26C5035r QuartzCore/CoreUI /chosen/text-fixups into ADT (removes rotated camera-island letterbox border and unlocks DPU13 zero-copy)")
    ap.add_argument("--wifi-mac", default="fa:d4:2b:db:d1:91")
    ap.add_argument("--out", type=Path, default=ROOT / "out" / "esp" / "baldur_esp.img")
    ap.add_argument("--dry-run-manifest", action="store_true",
                    help="Validate & stage payloads and write manifest JSON without creating the FAT32 image")
    ap.add_argument("--self-test", action="store_true",
                    help="Run offline self-test (no Docker or IPSW binaries required)")
    args = ap.parse_args()

    if args.self_test:
        run_self_test()
        return

    if args.stage_dir is None:
        ap.error("--stage-dir is required (or pass --self-test)")
    if args.video_service_dir is not None and args.video_fw is None and not args.allow_video_service_without_fw:
        raise SystemExit(
            "ERROR: --video-service-dir requires --video-fw (staging BaldurVideoService.bundle "
            "without vpu40_2v.mbn breaks Safari/Bilibili software HEVC/AV1 fallback when baldur-video=0; "
            "pass --allow-video-service-without-fw only for VPU diagnostics)"
        )

    stage_and_pack_esp(args)


if __name__ == "__main__":
    main()
