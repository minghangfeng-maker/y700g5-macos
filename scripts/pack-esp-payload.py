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


def build_fat32_4k_image(
    stage_dir: Path,
    staged_names: list[str],
    out_img: Path,
    esp_mib: int,
    work_dir: Path,
) -> dict:
    """Create and populate a 4 KiB-sector FAT32 ESP image using host tools or Docker."""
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
        kernel_in = m3.ensure_edk2_lzma_header(required["kernel"], work_dir)
        adt_in = m3.ensure_adt_aapl_phandle(required["adt"], work_dir)
        if args.ensure_adt_bluetooth or args.bt_userland_dir is not None:
            adt_in = m3.ensure_adt_bluetooth_node(adt_in, work_dir)
        if args.ensure_adt_appleid:
            adt_in = m3.ensure_adt_appleid_props(adt_in, work_dir, wifi_mac_str=args.wifi_mac)
        if args.ensure_adt_16gb:
            adt_in = m3.ensure_adt_memory_16gb(adt_in, work_dir, kernel_path=kernel_in)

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
    # 1. LZMA-alone kernel containing darwinboot-dram-banks marker
    raw_kernel = b"\xcf\xfa\xed\xfe" + b"darwinboot-dram-banks" + (b"\x00" * 4096)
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


def run_self_test() -> None:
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

        # 3. Verify full staging + ADT 16GB/BT/AppleID + dry-run manifest generation
        sdir = tmp / "stage"
        sdir.mkdir()
        _build_synthetic_stage_dir(sdir)
        out_img = tmp / "baldur_esp.img"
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
        report = stage_and_pack_esp(ns, work_dir=tmp / "work")
        assert report["sector_size"] == 4096
        assert report["esp_mib"] == ESP_MIN_FAT32_4K_MIB
        assert report["esp_partition_ceiling_mib"] == ESP_MAX_MIB
        assert out_img.with_suffix(".json").is_file()
        assert len(report["payload_breakdown"]["files_bytes"]) == 7
        assert "baldur-root-partition=unixnu" in report["boot_args"]

    print("[+] pack-esp-payload.py --self-test PASSED! (4 KiB FAT32 validator + ADT/staging/manifest OK)")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stage-dir", type=Path,
                    help="Directory containing decrypted kernel.macho.lzma, .vroot, .trustcache, .gpuaddon, data.dbr, baldur.adt")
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
