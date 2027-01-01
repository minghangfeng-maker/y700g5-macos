#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Assemble a Lenovo Legion Tab Y700 Gen 5 (TB323FU / baldur) M3 Stage-2
macOS 27.3 TurnipMetal A840 / desktop boot_a.img (<= 96 MiB, AVB-preserved).

Takes the decrypted Stage-2 artifacts produced by macos-m3-release.yml:
  - kernel.macho.lzma
  - kernel.macho.vroot
  - kernel.macho.trustcache
  - kernel.macho.gpuaddon
  - data.dbr
  - baldur.adt
Builds a FAT32 payload image containing \\EFI\\UniXNU\\unixnu.toml and all
Payloads/* files, then wraps [BootShim] + [SILICIUM_UEFI-phase2-RELEASE.fd] +
[FAT32 payload] into stock 2.0.12.088 boot_a.img via scripts/pack-phase2-boot.py.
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
import re
import shutil
import stat
import struct
import subprocess
import sys
import uuid
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DOCKER_IMAGE = "y700g5-uefi-builder:latest"
DEFAULT_STOCK_BOOT = ROOT / "dumps" / "backup-2.0.12.088" / "boot_a.img"
PACK_PHASE2 = ROOT / "scripts" / "pack-phase2-boot.py"
# Adreno 840v2 firmware paths loaded by BaldurAddonFw.cpp / BaldurA840Hw.cpp.
# AQE (gen80200_aqe.fw) is optional and NOT currently loaded or enabled by BaldurTurnipGpu.
GPU_FW_REQUIRED = ("gen80200_gmu.bin", "gen80200_sqe.fw")
GPU_FW_OPTIONAL = ("gen80200_aqe.fw",)
GPU_FW_ZAP = "gen80200_zap.mbn"
TOUCH_FW = "novatek_ts_fw.bin"
LC_CODE_SIGNATURE = 0x1D
FAT32_OVERHEAD_MIB = 3
FAT32_RAW_CEILING_MIB = 91
FAT32_SAFE_NET_MIB = FAT32_RAW_CEILING_MIB - FAT32_OVERHEAD_MIB
_TURNIPMETAL_MOD = None


def _load_turnipmetal_module():
    global _TURNIPMETAL_MOD
    if _TURNIPMETAL_MOD is None:
        mod_path = ROOT / "scripts" / "build-baldur-turnip-metal.py"
        spec = importlib.util.spec_from_file_location("baldur_turnip_metal", mod_path)
        if spec is None or spec.loader is None:
            raise SystemExit(f"ERROR: unable to load shared TurnipMetal validator from {mod_path}")
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        _TURNIPMETAL_MOD = mod
    return _TURNIPMETAL_MOD
BT_USERLAND_FILES = (
    ("bin/bluetoothd", "sbin/bluetoothd", 0o755),
    ("bin/BlueTool", "sbin/BlueTool", 0o755),
    ("lib/QcaBTType0.dylib", "lib/QcaBTType0.dylib", 0o755),
)
WIFI_USERLAND_FILES = (
    ("bin/unixnu-wpa_supplicant", "bin/unixnu-wpa_supplicant", 0o755, True),
    ("etc/wifi/wpa_supplicant.conf", "etc/wifi/wpa_supplicant.conf", 0o644, False),
    (
        "Library/LaunchDaemons/org.unixnu.wifi.supplicant.plist",
        "Library/LaunchDaemons/org.unixnu.wifi.supplicant.plist",
        0o644,
        False,
    ),
)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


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


def ensure_edk2_lzma_header(kernel_path: Path, work_dir: Path) -> Path:
    data = kernel_path.read_bytes()
    if len(data) >= 13 and data[0] == 0x5D and data[5:13] == b"\xff" * 8:
        raw_len = len(lzma.decompress(data, format=lzma.FORMAT_ALONE))
        patched = bytearray(data)
        patched[5:13] = struct.pack("<Q", raw_len)
        fixed = work_dir / "kernel.macho.edk2.lzma"
        fixed.write_bytes(bytes(patched))
        print(f"[*] Patched LZMA-alone uncompressed size header: {raw_len} B ({raw_len:#x})")
        return fixed
    if len(data) >= 13 and data[0] == 0x5D:
        raw_len = struct.unpack_from("<Q", data, 5)[0]
        print(f"[*] LZMA-alone kernel OK: compressed={len(data)} B, uncompressed={raw_len} B ({raw_len:#x})")
        return kernel_path
    raise SystemExit(f"ERROR: unexpected kernel header in {kernel_path}")


def ensure_adt_aapl_phandle(adt_path: Path, work_dir: Path) -> Path:
    data = bytearray(adt_path.read_bytes())
    changed = 0

    def walk(off: int) -> int:
        nonlocal changed
        n_props, n_children = struct.unpack_from("<II", data, off)
        off += 8
        for _ in range(n_props):
            name = bytes(data[off : off + 32]).split(b"\x00", 1)[0]
            plen = struct.unpack_from("<I", data, off + 32)[0]
            if name == b"phandle":
                data[off : off + 32] = b"AAPL,phandle".ljust(32, b"\x00")
                changed += 1
            off += 36 + ((plen + 3) & ~3)
        for _ in range(n_children):
            off = walk(off)
        return off

    end = walk(0)
    if end != len(data):
        raise SystemExit(f"ERROR: Malformed ADT {adt_path}: walked {end} != {len(data)}")
    if changed:
        fixed = work_dir / "baldur.aapl.adt"
        fixed.write_bytes(bytes(data))
        print(f"[*] Patched ADT phandle -> AAPL,phandle ({changed})")
        return fixed
    print(f"[*] ADT AAPL,phandle already present ({len(data)} B)")
    return adt_path


def pad8_bytes(data: bytes) -> bytes:
    return data + bytes(-len(data) % 8)


def adt_build_node(name: str, props: list[tuple[str, bytes]], children: list[bytes] = ()) -> bytes:
    all_props = [("name", name.encode("utf-8") + b"\x00"), *props]
    out = bytearray(struct.pack("<II", len(all_props), len(children)))
    for key, val in all_props:
        kb = key.encode("utf-8")
        if len(kb) > 31:
            raise SystemExit(f"ERROR: ADT property name too long: {key}")
        out += struct.pack("<32sI", kb, len(val))
        out += val + bytes(-len(val) % 4)
    for child in children:
        out += child
    return bytes(out)


def ensure_adt_bluetooth_node(adt_path: Path, work_dir: Path, baud: int = 3200000) -> Path:
    """Ensure /arm-io/bluetooth exists in the ADT without altering any other node."""
    data = adt_path.read_bytes()

    def parse_node(buf: bytes, off: int) -> tuple[str, int, int, int, int, list[tuple[str, int, int]]]:
        n_props, n_children = struct.unpack_from("<II", buf, off)
        p_off = off + 8
        node_name = ""
        for _ in range(n_props):
            pname = buf[p_off : p_off + 32].split(b"\x00", 1)[0].decode("utf-8", errors="replace")
            plen = struct.unpack_from("<I", buf, p_off + 32)[0]
            pval = buf[p_off + 36 : p_off + 36 + plen]
            if pname == "name":
                node_name = pval.split(b"\x00", 1)[0].decode("utf-8", errors="replace")
            p_off += 36 + ((plen + 3) & ~3)
        c_off = p_off
        children_info: list[tuple[str, int, int]] = []
        for _ in range(n_children):
            cname, _, _, _, cend, _ = parse_node(buf, c_off)
            children_info.append((cname, c_off, cend))
            c_off = cend
        return node_name, n_props, n_children, off, c_off, children_info

    _, _, root_nchild, _, root_end, root_children = parse_node(data, 0)
    if root_end != len(data):
        raise SystemExit(f"ERROR: Malformed ADT {adt_path}: walked {root_end} != {len(data)}")

    arm_io = next((c for c in root_children if c[0] == "arm-io"), None)
    if arm_io is None:
        raise SystemExit(f"ERROR: /arm-io node not found in {adt_path}")
    _, arm_nprops, arm_nchildren, arm_start, arm_end, arm_children = parse_node(data, arm_io[1])
    if any(c[0] == "bluetooth" for c in arm_children):
        print(f"[*] ADT /arm-io/bluetooth already present ({len(data)} B)")
        return adt_path

    bt_node = adt_build_node("bluetooth", [
        ("device_type", b"bluetooth\x00"),
        ("compatible", b"qcom,wcn786x-bt\x00qcom,wcn7850-bt\x00"),
        ("transport-encoding", struct.pack("<I", 1)),
        ("transport-speed", struct.pack("<I", baud)),
    ])
    patched = bytearray(data[:arm_end]) + bt_node + bytearray(data[arm_end:])
    struct.pack_into("<II", patched, arm_start, arm_nprops, arm_nchildren + 1)
    _, _, _, _, verify_end, _ = parse_node(bytes(patched), 0)
    if verify_end != len(patched):
        raise SystemExit(f"ERROR: Patched ADT verification failed: {verify_end} != {len(patched)}")
    out_adt = work_dir / "baldur.bt.adt"
    out_adt.write_bytes(bytes(patched))
    print(f"[*] Inserted /arm-io/bluetooth into ADT ({len(data)} -> {len(patched)} B, baud={baud})")
    return out_adt


FP_ALPHABET = "0123456789ABCDEFGHJKLMNPQRSTUVWXYZ"
FP_LABEL_SER = b"UniXNU FairPlay serial-number"
FP_LABEL_MLB = b"UniXNU FairPlay mlb-serial-number"


def ensure_adt_appleid_props(adt_path: Path, work_dir: Path, wifi_mac_str: str = "fa:d4:2b:db:d1:91") -> Path:
    """Inject deterministic Apple ID / App Store platform properties into baldur.adt.

    Sets:
      - /serial-number (32B) & /mlb-serial-number (32B) derived from /chosen/unique-chip-id
      - /chosen/mac-address-wifi0 (6B) & /chosen/syscfg-v2-data (24x0xff)
      - /defaults/no-effaceable-storage = 1, /defaults/vmm-present = 0
    Leaves CHRP nvram-proxy-data untouched (4D1EDE05-...:MLB & :ROM are published natively
    via IODTNVRAM in BaldurFairPlayIdentity.cpp so XNU does not double-prefix Apple's common
    GUID onto custom GUID keys) and keeps /chosen/unique-device-id and /product/product-id
    strictly scoped to FairPlayIOKit.
    """
    mac_parts = wifi_mac_str.split(":")
    if len(mac_parts) != 6:
        raise SystemExit(f"ERROR: invalid --wifi-mac value: {wifi_mac_str}")
    wifi_mac = bytes(int(p, 16) for p in mac_parts)

    data = adt_path.read_bytes()

    def parse_tree(buf: bytes, off: int) -> tuple[dict, int]:
        n_props, n_children = struct.unpack_from("<II", buf, off)
        off += 8
        props: list[tuple[str, bytes]] = []
        node_name = ""
        for _ in range(n_props):
            pname = buf[off : off + 32].split(b"\x00", 1)[0].decode("utf-8", errors="replace")
            plen = struct.unpack_from("<I", buf, off + 32)[0]
            pval = buf[off + 36 : off + 36 + plen]
            if pname == "name":
                node_name = pval.split(b"\x00", 1)[0].decode("utf-8", errors="replace")
            props.append((pname, pval))
            off += 36 + ((plen + 3) & ~3)
        children: list[dict] = []
        for _ in range(n_children):
            child, off = parse_tree(buf, off)
            children.append(child)
        return {"name": node_name, "props": props, "children": children}, off

    def serialize_tree(node: dict) -> bytes:
        props = node["props"]
        children = node["children"]
        out = bytearray(struct.pack("<II", len(props), len(children)))
        for k, v in props:
            kb = k.encode("utf-8")
            if len(kb) > 31:
                raise SystemExit(f"ERROR: ADT property name too long: {k}")
            out += struct.pack("<32sI", kb, len(v))
            out += v + bytes(-len(v) % 4)
        for ch in children:
            out += serialize_tree(ch)
        return bytes(out)

    def set_prop(node: dict, key: str, val: bytes) -> None:
        for i, (k, _) in enumerate(node["props"]):
            if k == key:
                node["props"][i] = (key, val)
                return
        node["props"].append((key, val))

    def get_prop(node: dict, key: str) -> bytes | None:
        for k, v in node["props"]:
            if k == key:
                return v
        return None

    root, end = parse_tree(data, 0)
    if end != len(data):
        raise SystemExit(f"ERROR: Malformed ADT {adt_path}: walked {end} != {len(data)}")

    chosen = next((c for c in root["children"] if c["name"] == "chosen"), None)
    defaults = next((c for c in root["children"] if c["name"] == "defaults"), None)
    if chosen is None or defaults is None:
        raise SystemExit(f"ERROR: /chosen or /defaults missing in {adt_path}")

    chip_id = get_prop(chosen, "unique-chip-id")
    if not chip_id or len(chip_id) < 8 or not any(chip_id):
        raise SystemExit(f"ERROR: valid /chosen/unique-chip-id missing in {adt_path}")
    chip8 = chip_id[:8]

    ser_digest = hashlib.sha256(FP_LABEL_SER + chip8).digest()
    mlb_digest = hashlib.sha256(FP_LABEL_MLB + chip8).digest()
    fp_ser_str = "".join(FP_ALPHABET[ser_digest[i] % len(FP_ALPHABET)] for i in range(10))
    fp_mlb_str = "".join(FP_ALPHABET[mlb_digest[i] % len(FP_ALPHABET)] for i in range(17))
    fp_ser_bytes = fp_ser_str.encode("ascii").ljust(32, b"\x00")
    fp_mlb_bytes = fp_mlb_str.encode("ascii").ljust(32, b"\x00")

    set_prop(root, "serial-number", fp_ser_bytes)
    set_prop(root, "mlb-serial-number", fp_mlb_bytes)
    set_prop(chosen, "mac-address-wifi0", wifi_mac)
    if get_prop(chosen, "syscfg-v2-data") is None:
        set_prop(chosen, "syscfg-v2-data", b"\xff" * 24)
    set_prop(defaults, "no-effaceable-storage", struct.pack("<I", 1))
    set_prop(defaults, "vmm-present", struct.pack("<I", 0))

    rebuilt = serialize_tree(root)
    _, verify_end = parse_tree(rebuilt, 0)
    if verify_end != len(rebuilt):
        raise SystemExit(f"ERROR: AppleID ADT verification failed: {verify_end} != {len(rebuilt)}")
    out_adt = work_dir / "baldur.appleid.adt"
    out_adt.write_bytes(rebuilt)
    print(
        f"[*] Injected Apple ID ADT props ({len(data)} -> {len(rebuilt)} B): "
        "root=serial+mlb chosen=mac+syscfg defaults=no-effaceable+vmm0"
    )
    return out_adt


BALDUR_16GB_DRAM_BASE = 0x0080000000
BALDUR_16GB_DRAM_SIZE = 0x0400000000
BALDUR_16GB_DRAM_BANKS = struct.pack(
    "<QQQQ",
    0x0080000000,
    0x0080000000,  # Bank 0: 2 GiB low DDR
    0x0880000000,
    0x0380000000,  # Bank 1: 14 GiB high DDR
)
BALDUR_16GB_OUTSIDE_KEPT = struct.pack(
    "<QQQQ",
    0xFC800000,
    0x02B00000,  # Display_Reserved (includes WujiDp splash-tail 0xFDE20000..0xFF300000)
    0xC2000000,
    0x000C0000,  # Ramoops_Reserved (768 KiB Android ramoops no-map)
)
BALDUR_16GB_FALLBACK_WINDOW = 0x300000000


BALDUR_16GB_PLACEHOLDER_BYTES = 16 * 64


def verify_kernel_supports_16gb_dram_banks(kernel_path: Path) -> None:
    """Fail fast if a legacy kernel lacks XNU patch 0016 (/chosen/darwinboot-dram-banks)."""
    raw_blob = kernel_path.read_bytes()
    try:
        kernel_macho = lzma.decompress(raw_blob, format=lzma.FORMAT_ALONE)
    except lzma.LZMAError as exc:
        raise SystemExit(f"ERROR: failed to decompress kernel {kernel_path} for 16 GB capability check: {exc}") from exc
    if b"darwinboot-dram-banks" not in kernel_macho:
        raise SystemExit(
            f"ERROR: kernel {kernel_path} does not contain 'darwinboot-dram-banks' (missing XNU patch 0016).\n"
            "Injecting the 16 GB ADT layout (dram-base=0x80000000) with a legacy M9/M11 kernel causes high DDR\n"
            "to be misclassified as non-DRAM. Rebuild the kernel with patch 0016 or pass --no-ensure-adt-16gb for legacy kernels."
        )
    print(f"[*] Verified kernel supports darwinboot-dram-banks ({len(kernel_macho)} B uncompressed)")


def ensure_adt_memory_16gb(adt_path: Path, work_dir: Path, kernel_path: Path | None = None) -> Path:
    """Ensure full 16 GB RAM + splash/ramoops guard properties exist in /chosen of baldur.adt."""
    if kernel_path is not None:
        verify_kernel_supports_16gb_dram_banks(kernel_path)
    data = adt_path.read_bytes()

    def parse_tree(buf: bytes, off: int) -> tuple[dict, int]:
        n_props, n_children = struct.unpack_from("<II", buf, off)
        off += 8
        props: list[tuple[str, bytes]] = []
        node_name = ""
        for _ in range(n_props):
            pname = buf[off : off + 32].split(b"\x00", 1)[0].decode("utf-8", errors="replace")
            plen = struct.unpack_from("<I", buf, off + 32)[0]
            pval = buf[off + 36 : off + 36 + plen]
            if pname == "name":
                node_name = pval.split(b"\x00", 1)[0].decode("utf-8", errors="replace")
            props.append((pname, pval))
            off += 36 + ((plen + 3) & ~3)
        children: list[dict] = []
        for _ in range(n_children):
            child, off = parse_tree(buf, off)
            children.append(child)
        return {"name": node_name, "props": props, "children": children}, off

    def serialize_tree(node: dict) -> bytes:
        props = node["props"]
        children = node["children"]
        out = bytearray(struct.pack("<II", len(props), len(children)))
        for k, v in props:
            kb = k.encode("utf-8")
            if len(kb) > 31:
                raise SystemExit(f"ERROR: ADT property name too long: {k}")
            out += struct.pack("<32sI", kb, len(v))
            out += v + bytes(-len(v) % 4)
        for ch in children:
            out += serialize_tree(ch)
        return bytes(out)

    def get_prop(node: dict, key: str) -> bytes | None:
        for k, v in node["props"]:
            if k == key:
                return v
        return None

    def set_prop(node: dict, key: str, val: bytes) -> bool:
        for i, (k, existing) in enumerate(node["props"]):
            if k == key:
                if existing == val:
                    return False
                node["props"][i] = (key, val)
                return True
        node["props"].append((key, val))
        return True

    root, end = parse_tree(data, 0)
    if end != len(data):
        raise SystemExit(f"ERROR: Malformed ADT {adt_path}: walked {end} != {len(data)}")
    chosen = next((c for c in root["children"] if c["name"] == "chosen"), None)
    if chosen is None:
        raise SystemExit(f"ERROR: /chosen missing in {adt_path}")

    changed = False
    changed |= set_prop(chosen, "dram-base", struct.pack("<Q", BALDUR_16GB_DRAM_BASE))
    changed |= set_prop(chosen, "dram-size", struct.pack("<Q", BALDUR_16GB_DRAM_SIZE))
    changed |= set_prop(chosen, "darwinboot-dram-banks", BALDUR_16GB_DRAM_BANKS)
    changed |= set_prop(chosen, "darwinboot-memory-outside-kept", BALDUR_16GB_OUTSIDE_KEPT)
    existing_win = get_prop(chosen, "darwinboot-memory-size")
    if existing_win is None:
        changed |= set_prop(chosen, "darwinboot-memory-size", struct.pack("<Q", BALDUR_16GB_FALLBACK_WINDOW))
    elif len(existing_win) != 8 or struct.unpack("<Q", existing_win)[0] == 0:
        raise SystemExit(
            f"ERROR: invalid /chosen/darwinboot-memory-size in {adt_path}: "
            f"expected 8-byte non-zero uint64, got len={len(existing_win)} val={existing_win.hex()}"
        )
    for table_prop in ("darwinboot-memory-excluded", "darwinboot-memory-outside"):
        existing_tbl = get_prop(chosen, table_prop)
        if existing_tbl is None:
            changed |= set_prop(chosen, table_prop, bytes(BALDUR_16GB_PLACEHOLDER_BYTES))
        elif len(existing_tbl) != BALDUR_16GB_PLACEHOLDER_BYTES or any(existing_tbl):
            raise SystemExit(
                f"ERROR: invalid /chosen/{table_prop} placeholder in {adt_path}: "
                f"expected {BALDUR_16GB_PLACEHOLDER_BYTES} all-zero bytes, "
                f"got len={len(existing_tbl)} nonzero={any(existing_tbl)}"
            )

    if not changed:
        print(f"[*] ADT 16 GB memory properties already up to date ({len(data)} B)")
        return adt_path

    rebuilt = serialize_tree(root)
    _, verify_end = parse_tree(rebuilt, 0)
    if verify_end != len(rebuilt):
        raise SystemExit(f"ERROR: 16 GB ADT verification failed: {verify_end} != {len(rebuilt)}")
    work_dir.mkdir(parents=True, exist_ok=True)
    out_adt = work_dir / "baldur.16gb.adt"
    out_adt.write_bytes(rebuilt)
    print(
        f"[*] Updated ADT 16 GB memory props ({len(data)} -> {len(rebuilt)} B): "
        "dram-base=0x80000000 dram-size=0x400000000 banks=2 kept=splash+ramoops"
    )
    return out_adt


# Verified macOS 27.3 (26C5035r) /chosen/text-fixups entries (matching UniXNU native-text-fixup.patch):
#   - dyld_shared_cache_arm64e.03 @ 0x5de1134: QuartzCore framebuffer_pixel_format -> 8-bit BGRA
#   - dyld_shared_cache_arm64e.03 @ 0x6fcd28c, 0x6fcd7b4: CoreUI CUICreateDisplayShapeAndComputeCornerRadius
#     suppresses Mac17,11 camera island cutout so 90-deg rotated tablet display is NOT letterboxed to
#     (43, 122, 1818, 2901), restoring full 1904x3040 edge-to-edge desktop and DPU13 zero-copy scanout.
BALDUR_MACOS27_DISPLAY_TEXT_FIXUPS: tuple[str, ...] = (
    "dyld_shared_cache_arm64e.03,5de1134,08060037,1f2003d5",
    "dyld_shared_cache_arm64e.03,6fcd28c,3f270071,3f230071",
    "dyld_shared_cache_arm64e.03,6fcd7b4,400900b4,4a000014",
)


def _validate_text_fixup_entry(entry: str) -> None:
    parts = entry.split(",")
    if len(parts) != 4:
        raise SystemExit(f"ERROR: malformed text-fixup entry (expected 4 comma fields): {entry!r}")
    name, off_hex, orig_hex, repl_hex = parts
    if not name or len(name.encode("ascii")) >= 64:
        raise SystemExit(f"ERROR: invalid text-fixup binary name: {entry!r}")
    try:
        off = int(off_hex, 16)
        orig_b = bytes.fromhex(orig_hex)
        repl_b = bytes.fromhex(repl_hex)
    except ValueError as exc:
        raise SystemExit(f"ERROR: invalid hex in text-fixup {entry!r}: {exc}") from exc
    if not orig_b or len(orig_b) != len(repl_b) or len(orig_b) > 16:
        raise SystemExit(f"ERROR: invalid patch length in text-fixup {entry!r}")
    if (off & 0xFFF) + len(orig_b) > 0x1000:
        raise SystemExit(f"ERROR: text-fixup crosses 4K page boundary: {entry!r}")


def ensure_adt_text_fixups(adt_path: Path, work_dir: Path, fixups: tuple[str, ...] | list[str]) -> Path:
    """Inject NUL-separated /chosen/text-fixups into baldur.adt for XNU cs_text_fixup_init()."""
    if not fixups:
        return adt_path
    if len(fixups) > 32:
        raise SystemExit(f"ERROR: too many text-fixups ({len(fixups)} > 32)")
    for entry in fixups:
        _validate_text_fixup_entry(entry)
    blob = b"".join(entry.encode("ascii") + b"\x00" for entry in fixups)

    data = adt_path.read_bytes()

    def parse_tree(buf: bytes, off: int) -> tuple[dict, int]:
        n_props, n_children = struct.unpack_from("<II", buf, off)
        off += 8
        props: list[tuple[str, bytes]] = []
        node_name = ""
        for _ in range(n_props):
            pname = buf[off : off + 32].split(b"\x00", 1)[0].decode("utf-8", errors="replace")
            plen = struct.unpack_from("<I", buf, off + 32)[0]
            pval = buf[off + 36 : off + 36 + plen]
            if pname == "name":
                node_name = pval.split(b"\x00", 1)[0].decode("utf-8", errors="replace")
            props.append((pname, pval))
            off += 36 + ((plen + 3) & ~3)
        children: list[dict] = []
        for _ in range(n_children):
            child, off = parse_tree(buf, off)
            children.append(child)
        return {"name": node_name, "props": props, "children": children}, off

    def serialize_tree(node: dict) -> bytes:
        props = node["props"]
        children = node["children"]
        out = bytearray(struct.pack("<II", len(props), len(children)))
        for k, v in props:
            kb = k.encode("utf-8")
            if len(kb) > 31:
                raise SystemExit(f"ERROR: ADT property name too long: {k}")
            out += struct.pack("<32sI", kb, len(v))
            out += v + bytes(-len(v) % 4)
        for ch in children:
            out += serialize_tree(ch)
        return bytes(out)

    root, end = parse_tree(data, 0)
    if end != len(data):
        raise SystemExit(f"ERROR: Malformed ADT {adt_path}: walked {end} != {len(data)}")
    chosen = next((c for c in root["children"] if c["name"] == "chosen"), None)
    if chosen is None:
        raise SystemExit(f"ERROR: /chosen missing in {adt_path}")

    replaced = False
    for i, (k, existing) in enumerate(chosen["props"]):
        if k == "text-fixups":
            if existing == blob:
                print(f"[*] ADT /chosen/text-fixups already up to date ({len(fixups)} entries, {len(data)} B)")
                return adt_path
            chosen["props"][i] = ("text-fixups", blob)
            replaced = True
            break
    if not replaced:
        chosen["props"].append(("text-fixups", blob))

    rebuilt = serialize_tree(root)
    _, verify_end = parse_tree(rebuilt, 0)
    if verify_end != len(rebuilt):
        raise SystemExit(f"ERROR: text-fixups ADT verification failed: {verify_end} != {len(rebuilt)}")
    work_dir.mkdir(parents=True, exist_ok=True)
    out_adt = work_dir / "baldur.fixups.adt"
    out_adt.write_bytes(rebuilt)
    print(f"[*] Injected /chosen/text-fixups ({len(fixups)} entries, {len(data)} -> {len(rebuilt)} B)")
    return out_adt


def macho_cdhash_and_pagesize(path: Path) -> tuple[bytes, int]:
    """Compute (20-byte truncated SHA-256 CodeDirectory hash, page_size) of a signed thin arm64e Mach-O."""
    return _load_turnipmetal_module().inspect_macho_signature(path)


def macho_cdhash(path: Path) -> bytes:
    """Compute 20-byte truncated SHA-256 CodeDirectory hash of a signed thin arm64e Mach-O."""
    return macho_cdhash_and_pagesize(path)[0]


def valid_trustcache_bundle(data: bytes) -> bool:
    if len(data) < 8:
        return False
    (count,) = struct.unpack_from("<I", data, 0)
    if not 0 < count <= 128 or count > (len(data) - 4) // 4:
        return False
    for idx in range(count):
        start = struct.unpack_from("<I", data, 4 + 4 * idx)[0]
        end = struct.unpack_from("<I", data, 8 + 4 * idx)[0] if idx + 1 < count else len(data)
        if start < 4 + 4 * count or (start & 3) or end > len(data) or end - start < 24:
            return False
        if struct.unpack_from("<I", data, start)[0] != 2:
            return False
        entries = struct.unpack_from("<I", data, start + 20)[0]
        if end - start != 24 + entries * 24:
            return False
        for e in range(entries):
            at = start + 24 + e * 24
            if not 1 <= data[at + 20] <= 4:
                return False
            if e and data[at - 24 : at - 4] >= data[at : at + 20]:
                return False
    return True


def append_trustcache_module(
    tc_path: Path,
    cdhashes: list[bytes],
    work_dir: Path,
    *,
    tag: str = "bt",
) -> Path:
    """Append a new v2 TrustCache module while keeping all existing modules byte-for-byte intact."""
    raw = tc_path.read_bytes()
    if not valid_trustcache_bundle(raw):
        raise SystemExit(f"ERROR: invalid input TrustCache bundle: {tc_path}")
    (count,) = struct.unpack_from("<I", raw, 0)
    existing_mods: list[bytes] = []
    for idx in range(count):
        start = struct.unpack_from("<I", raw, 4 + 4 * idx)[0]
        end = struct.unpack_from("<I", raw, 8 + 4 * idx)[0] if idx + 1 < count else len(raw)
        existing_mods.append(raw[start:end])

    unique_hashes = sorted(set(cdhashes))
    if not unique_hashes:
        raise SystemExit("ERROR: refusing to append empty TrustCache module")
    ident = uuid.uuid5(uuid.NAMESPACE_URL, f"org.baldur.unixnu.{tag}:" + "".join(h.hex() for h in unique_hashes))
    new_mod = struct.pack("<I16sI", 2, ident.bytes, len(unique_hashes)) + b"".join(
        h + bytes([2, 0, 0, 0]) for h in unique_hashes
    )
    all_mods = [*existing_mods, new_mod]
    offsets: list[int] = []
    cursor = 4 + 4 * len(all_mods)
    for mod in all_mods:
        offsets.append(cursor)
        cursor += len(mod)
    blob = struct.pack(f"<{len(all_mods) + 1}I", len(all_mods), *offsets) + b"".join(all_mods)
    if not valid_trustcache_bundle(blob):
        raise SystemExit("ERROR: merged TrustCache bundle failed DarwinBoot validation")
    out_tc = work_dir / f"kernel.macho.{tag}.trustcache"
    out_tc.write_bytes(blob)
    print(
        f"[*] Appended TrustCache module #{len(all_mods)} ({len(unique_hashes)} {tag.upper()} CDHashes): "
        f"{len(raw)} -> {len(blob)} B"
    )
    return out_tc


def inject_bt_userland(
    gpuaddon_path: Path,
    tc_path: Path,
    bt_dir: Path,
    work_dir: Path,
) -> tuple[Path, Path]:
    """Merge signed QcaBluetooth userland into NGPUADD2 and append its TrustCache module."""
    if not bt_dir.is_dir():
        raise SystemExit(f"ERROR: --bt-userland-dir is not a directory: {bt_dir}")

    report_hashes: dict[str, str] = {}
    report_path = bt_dir / "report.json"
    if report_path.is_file():
        rep = json.loads(report_path.read_text(encoding="utf-8"))
        for rel, info in (rep.get("files") or {}).items():
            if isinstance(info, dict) and info.get("cdhash"):
                report_hashes[rel] = info["cdhash"]

    bt_payloads: list[tuple[str, int, bytes]] = []
    bt_cdhashes: list[bytes] = []
    for src_rel, dst_rel, mode in BT_USERLAND_FILES:
        src = bt_dir / src_rel
        if not src.is_file():
            raise SystemExit(f"ERROR: missing Bluetooth userland file {src_rel} in {bt_dir}")
        cdh = macho_cdhash(src)
        if src_rel in report_hashes and cdh.hex() != report_hashes[src_rel]:
            raise SystemExit(
                f"ERROR: CDHash mismatch for {src_rel}: computed {cdh.hex()} != report {report_hashes[src_rel]}"
            )
        bt_cdhashes.append(cdh)
        raw_bytes = src.read_bytes()
        bt_payloads.append((dst_rel, mode, raw_bytes))
        print(f"[*] Staging BT userland {dst_rel}: {len(raw_bytes)} B, cdhash={cdh.hex()}")

    raw = gpuaddon_path.read_bytes()
    if len(raw) < 24 or raw[:8] != b"NGPUADD2":
        raise SystemExit(f"ERROR: invalid NGPUADD2 magic in {gpuaddon_path}")
    count, _reserved, total_bytes = struct.unpack_from("<IIQ", raw, 8)
    if total_bytes < 24 or total_bytes > len(raw):
        raise SystemExit(f"ERROR: malformed NGPUADD2 total_bytes={total_bytes}")

    bt_dst_names = {dst_rel for _, dst_rel, _ in BT_USERLAND_FILES}
    entries: list[tuple[str, int, int, bytes]] = []
    cursor = 24
    for idx in range(count):
        if cursor + 24 > total_bytes:
            raise SystemExit(f"ERROR: truncated NGPUADD2 entry header at index {idx}")
        name_len, mode, raw_size, packed_size = struct.unpack_from("<IIQQ", raw, cursor)
        cursor += 24
        name_pad = (name_len + 7) & ~7
        packed_pad = (packed_size + 7) & ~7
        if cursor + name_pad + packed_pad > total_bytes:
            raise SystemExit(f"ERROR: truncated NGPUADD2 entry payload at index {idx}")
        name = raw[cursor : cursor + name_len].split(b"\x00", 1)[0].decode("utf-8")
        cursor += name_pad
        packed = raw[cursor : cursor + packed_size]
        cursor += packed_pad
        if name in bt_dst_names:
            continue
        entries.append((name, mode, raw_size, packed))
    if cursor != total_bytes:
        raise SystemExit(f"ERROR: NGPUADD2 trailing bytes: cursor={cursor} != total_bytes={total_bytes}")

    for dst_rel, mode, raw_bytes in bt_payloads:
        entries.append((dst_rel, mode, len(raw_bytes), zlib.compress(raw_bytes, 9)))

    body = bytearray()
    for name, mode, raw_size, packed in entries:
        encoded = name.encode("utf-8") + b"\x00"
        if len(encoded) > 160 or ".." in name.split("/") or name.startswith("/"):
            raise SystemExit(f"ERROR: invalid NGPUADD2 path: {name}")
        body += (
            struct.pack("<IIQQ", len(encoded), mode, raw_size, len(packed))
            + pad8_bytes(encoded)
            + pad8_bytes(packed)
        )
    merged = b"NGPUADD2" + struct.pack("<IIQ", len(entries), 0, 24 + len(body)) + bytes(body)
    merged_addon = work_dir / "kernel.macho.bt.gpuaddon"
    merged_addon.write_bytes(merged)
    print(f"[*] Merged BT userland into NGPUADD2 OK: {merged_addon} ({len(entries)} entries, {len(merged)} B)")

    merged_tc = append_trustcache_module(tc_path, bt_cdhashes, work_dir, tag="bt")
    return merged_addon, merged_tc


def inject_wifi_userland(
    gpuaddon_path: Path,
    tc_path: Path,
    wifi_dir: Path,
    work_dir: Path,
) -> tuple[Path, Path]:
    """Merge signed unixnu-wpa_supplicant + LaunchDaemon into NGPUADD2 and append its TrustCache module."""
    if not wifi_dir.is_dir():
        raise SystemExit(f"ERROR: --wifi-userland-dir is not a directory: {wifi_dir}")

    report_cdhash: str | None = None
    report_path = wifi_dir / "report.json"
    if report_path.is_file():
        rep = json.loads(report_path.read_text(encoding="utf-8"))
        if isinstance(rep.get("cdhash"), str) and rep["cdhash"]:
            report_cdhash = rep["cdhash"]

    wifi_payloads: list[tuple[str, int, bytes]] = []
    wifi_cdhashes: list[bytes] = []
    for src_rel, dst_rel, mode, is_macho in WIFI_USERLAND_FILES:
        src = wifi_dir / src_rel
        if not src.is_file():
            raise SystemExit(f"ERROR: missing Wi-Fi userland file {src_rel} in {wifi_dir}")
        raw_bytes = src.read_bytes()
        if is_macho:
            cdh = macho_cdhash(src)
            if report_cdhash and cdh.hex() != report_cdhash:
                raise SystemExit(
                    f"ERROR: CDHash mismatch for {src_rel}: computed {cdh.hex()} != report {report_cdhash}"
                )
            wifi_cdhashes.append(cdh)
            print(f"[*] Staging Wi-Fi userland {dst_rel}: {len(raw_bytes)} B, cdhash={cdh.hex()}")
        else:
            print(f"[*] Staging Wi-Fi userland {dst_rel}: {len(raw_bytes)} B")
        wifi_payloads.append((dst_rel, mode, raw_bytes))

    raw = gpuaddon_path.read_bytes()
    if len(raw) < 24 or raw[:8] != b"NGPUADD2":
        raise SystemExit(f"ERROR: invalid NGPUADD2 magic in {gpuaddon_path}")
    count, _reserved, total_bytes = struct.unpack_from("<IIQ", raw, 8)
    if total_bytes < 24 or total_bytes > len(raw):
        raise SystemExit(f"ERROR: malformed NGPUADD2 total_bytes={total_bytes}")

    wifi_dst_names = {dst_rel for _, dst_rel, _, _ in WIFI_USERLAND_FILES}
    entries: list[tuple[str, int, int, bytes]] = []
    cursor = 24
    for idx in range(count):
        if cursor + 24 > total_bytes:
            raise SystemExit(f"ERROR: truncated NGPUADD2 entry header at index {idx}")
        name_len, mode, raw_size, packed_size = struct.unpack_from("<IIQQ", raw, cursor)
        cursor += 24
        name_pad = (name_len + 7) & ~7
        packed_pad = (packed_size + 7) & ~7
        if cursor + name_pad + packed_pad > total_bytes:
            raise SystemExit(f"ERROR: truncated NGPUADD2 entry payload at index {idx}")
        name = raw[cursor : cursor + name_len].split(b"\x00", 1)[0].decode("utf-8")
        cursor += name_pad
        packed = raw[cursor : cursor + packed_size]
        cursor += packed_pad
        if name in wifi_dst_names:
            continue
        entries.append((name, mode, raw_size, packed))
    if cursor != total_bytes:
        raise SystemExit(f"ERROR: NGPUADD2 trailing bytes: cursor={cursor} != total_bytes={total_bytes}")

    for dst_rel, mode, raw_bytes in wifi_payloads:
        entries.append((dst_rel, mode, len(raw_bytes), zlib.compress(raw_bytes, 9)))

    body = bytearray()
    for name, mode, raw_size, packed in entries:
        encoded = name.encode("utf-8") + b"\x00"
        if len(encoded) > 160 or ".." in name.split("/") or name.startswith("/"):
            raise SystemExit(f"ERROR: invalid NGPUADD2 path: {name}")
        body += (
            struct.pack("<IIQQ", len(encoded), mode, raw_size, len(packed))
            + pad8_bytes(encoded)
            + pad8_bytes(packed)
        )
    merged = b"NGPUADD2" + struct.pack("<IIQ", len(entries), 0, 24 + len(body)) + bytes(body)
    merged_addon = work_dir / "kernel.macho.wifi.gpuaddon"
    merged_addon.write_bytes(merged)
    print(f"[*] Merged Wi-Fi userland into NGPUADD2 OK: {merged_addon} ({len(entries)} entries, {len(merged)} B)")

    merged_tc = append_trustcache_module(tc_path, wifi_cdhashes, work_dir, tag="wifi")
    return merged_addon, merged_tc


def inject_absentd(
    gpuaddon_path: Path,
    tc_path: Path,
    absentd_dir: Path,
    work_dir: Path,
) -> tuple[Path, Path]:
    """Merge signed bin/unixnu-absentd into NGPUADD2 and append its TrustCache module."""
    if not absentd_dir.is_dir():
        raise SystemExit(f"ERROR: --absentd-dir is not a directory: {absentd_dir}")

    src = absentd_dir / "bin" / "unixnu-absentd"
    if not src.is_file():
        src = absentd_dir / "unixnu-absentd"
    if not src.is_file():
        raise SystemExit(f"ERROR: missing unixnu-absentd binary in {absentd_dir}")

    cdh = macho_cdhash(src)
    report_path = absentd_dir / "report.json"
    if report_path.is_file():
        rep = json.loads(report_path.read_text(encoding="utf-8"))
        rep_cdhash = rep.get("cdhash")
        if isinstance(rep_cdhash, str) and rep_cdhash and cdh.hex() != rep_cdhash:
            raise SystemExit(
                f"ERROR: CDHash mismatch for bin/unixnu-absentd: computed {cdh.hex()} != report {rep_cdhash}"
            )
    raw_bytes = src.read_bytes()
    print(f"[*] Staging absentd bin/unixnu-absentd: {len(raw_bytes)} B, cdhash={cdh.hex()}")

    raw = gpuaddon_path.read_bytes()
    if len(raw) < 24 or raw[:8] != b"NGPUADD2":
        raise SystemExit(f"ERROR: invalid NGPUADD2 magic in {gpuaddon_path}")
    count, _reserved, total_bytes = struct.unpack_from("<IIQ", raw, 8)
    if total_bytes < 24 or total_bytes > len(raw):
        raise SystemExit(f"ERROR: malformed NGPUADD2 total_bytes={total_bytes}")

    entries: list[tuple[str, int, int, bytes]] = []
    cursor = 24
    for idx in range(count):
        if cursor + 24 > total_bytes:
            raise SystemExit(f"ERROR: truncated NGPUADD2 entry header at index {idx}")
        name_len, mode, raw_size, packed_size = struct.unpack_from("<IIQQ", raw, cursor)
        cursor += 24
        name_pad = (name_len + 7) & ~7
        packed_pad = (packed_size + 7) & ~7
        if cursor + name_pad + packed_pad > total_bytes:
            raise SystemExit(f"ERROR: truncated NGPUADD2 entry payload at index {idx}")
        name = raw[cursor : cursor + name_len].split(b"\x00", 1)[0].decode("utf-8")
        cursor += name_pad
        packed = raw[cursor : cursor + packed_size]
        cursor += packed_pad
        if name == "bin/unixnu-absentd":
            continue
        entries.append((name, mode, raw_size, packed))
    if cursor != total_bytes:
        raise SystemExit(f"ERROR: NGPUADD2 trailing bytes: cursor={cursor} != total_bytes={total_bytes}")

    entries.append(("bin/unixnu-absentd", 0o755, len(raw_bytes), zlib.compress(raw_bytes, 9)))

    body = bytearray()
    for name, mode, raw_size, packed in entries:
        encoded = name.encode("utf-8") + b"\x00"
        if len(encoded) > 160 or ".." in name.split("/") or name.startswith("/"):
            raise SystemExit(f"ERROR: invalid NGPUADD2 path: {name}")
        body += (
            struct.pack("<IIQQ", len(encoded), mode, raw_size, len(packed))
            + pad8_bytes(encoded)
            + pad8_bytes(packed)
        )
    merged = b"NGPUADD2" + struct.pack("<IIQ", len(entries), 0, 24 + len(body)) + bytes(body)
    merged_addon = work_dir / "kernel.macho.absentd.gpuaddon"
    merged_addon.write_bytes(merged)
    print(f"[*] Merged absentd into NGPUADD2 OK: {merged_addon} ({len(entries)} entries, {len(merged)} B)")

    merged_tc = append_trustcache_module(tc_path, [cdh], work_dir, tag="absentd")
    return merged_addon, merged_tc


AUDIO_HAL_FILES = (
    (
        "Library/Audio/Plug-Ins/HAL/ShengAudio.driver/Contents/Info.plist",
        "Library/Audio/Plug-Ins/HAL/ShengAudio.driver/Contents/Info.plist",
        0o644,
        False,
    ),
    (
        "Library/Audio/Plug-Ins/HAL/ShengAudio.driver/Contents/MacOS/ShengAudio",
        "Library/Audio/Plug-Ins/HAL/ShengAudio.driver/Contents/MacOS/ShengAudio",
        0o755,
        True,
    ),
)
AUDIO_AMP_SCRIPTS = ("aw882xx-34.txt", "aw882xx-37.txt")


def inject_audio_hal(
    gpuaddon_path: Path,
    tc_path: Path,
    hal_dir: Path,
    work_dir: Path,
) -> tuple[Path, Path]:
    """Merge signed ShengAudio.driver CoreAudio HAL bundle into NGPUADD2 and TrustCache."""
    if not hal_dir.is_dir():
        raise SystemExit(f"ERROR: --audio-hal-dir is not a directory: {hal_dir}")

    report_cdhash: str | None = None
    report_path = hal_dir / "report.json"
    if report_path.is_file():
        rep = json.loads(report_path.read_text(encoding="utf-8"))
        if isinstance(rep.get("cdhash"), str) and rep["cdhash"]:
            report_cdhash = rep["cdhash"]

    payloads: list[tuple[str, int, bytes]] = []
    cdhashes: list[bytes] = []
    for src_rel, dst_rel, mode, is_macho in AUDIO_HAL_FILES:
        src = hal_dir / src_rel
        if not src.is_file():
            raise SystemExit(f"ERROR: missing Audio HAL file {src_rel} in {hal_dir}")
        raw_bytes = src.read_bytes()
        if is_macho:
            cdh = macho_cdhash(src)
            if report_cdhash and cdh.hex() != report_cdhash:
                raise SystemExit(
                    f"ERROR: CDHash mismatch for {src_rel}: computed {cdh.hex()} != report {report_cdhash}"
                )
            cdhashes.append(cdh)
            print(f"[*] Staging Audio HAL {dst_rel}: {len(raw_bytes)} B, cdhash={cdh.hex()}")
        else:
            print(f"[*] Staging Audio HAL {dst_rel}: {len(raw_bytes)} B")
        payloads.append((dst_rel, mode, raw_bytes))

    raw = gpuaddon_path.read_bytes()
    if len(raw) < 24 or raw[:8] != b"NGPUADD2":
        raise SystemExit(f"ERROR: invalid NGPUADD2 magic in {gpuaddon_path}")
    count, _reserved, total_bytes = struct.unpack_from("<IIQ", raw, 8)
    if total_bytes < 24 or total_bytes > len(raw):
        raise SystemExit(f"ERROR: malformed NGPUADD2 total_bytes={total_bytes}")

    dst_names = {dst_rel for _, dst_rel, _, _ in AUDIO_HAL_FILES}
    entries: list[tuple[str, int, int, bytes]] = []
    cursor = 24
    for idx in range(count):
        if cursor + 24 > total_bytes:
            raise SystemExit(f"ERROR: truncated NGPUADD2 entry header at index {idx}")
        name_len, mode, raw_size, packed_size = struct.unpack_from("<IIQQ", raw, cursor)
        cursor += 24
        name_pad = (name_len + 7) & ~7
        packed_pad = (packed_size + 7) & ~7
        if cursor + name_pad + packed_pad > total_bytes:
            raise SystemExit(f"ERROR: truncated NGPUADD2 entry payload at index {idx}")
        name = raw[cursor : cursor + name_len].split(b"\x00", 1)[0].decode("utf-8")
        cursor += name_pad
        packed = raw[cursor : cursor + packed_size]
        cursor += packed_pad
        if name in dst_names:
            continue
        entries.append((name, mode, raw_size, packed))
    if cursor != total_bytes:
        raise SystemExit(f"ERROR: NGPUADD2 trailing bytes: cursor={cursor} != total_bytes={total_bytes}")

    for dst_rel, mode, raw_bytes in payloads:
        entries.append((dst_rel, mode, len(raw_bytes), zlib.compress(raw_bytes, 9)))

    body = bytearray()
    for name, mode, raw_size, packed in entries:
        encoded = name.encode("utf-8") + b"\x00"
        if len(encoded) > 160 or ".." in name.split("/") or name.startswith("/"):
            raise SystemExit(f"ERROR: invalid NGPUADD2 path: {name}")
        body += (
            struct.pack("<IIQQ", len(encoded), mode, raw_size, len(packed))
            + pad8_bytes(encoded)
            + pad8_bytes(packed)
        )
    merged = b"NGPUADD2" + struct.pack("<IIQ", len(entries), 0, 24 + len(body)) + bytes(body)
    merged_addon = work_dir / "kernel.macho.audiohal.gpuaddon"
    merged_addon.write_bytes(merged)
    print(f"[*] Merged Audio HAL into NGPUADD2 OK: {merged_addon} ({len(entries)} entries, {len(merged)} B)")

    merged_tc = append_trustcache_module(tc_path, cdhashes, work_dir, tag="audiohal")
    return merged_addon, merged_tc


def inject_audio_amp_scripts(
    gpuaddon_path: Path,
    audio_fw_dir: Path,
    work_dir: Path,
) -> Path:
    """Merge TB323FU aw882xx-34.txt / aw882xx-37.txt amplifier scripts into NGPUADD2."""
    if not audio_fw_dir.is_dir():
        raise SystemExit(f"ERROR: --audio-fw-dir is not a directory: {audio_fw_dir}")

    payloads: list[tuple[str, bytes]] = []
    for fname in AUDIO_AMP_SCRIPTS:
        src = audio_fw_dir / fname
        if not src.is_file():
            raise SystemExit(f"ERROR: missing amplifier register script {fname} in {audio_fw_dir}")
        raw_bytes = src.read_bytes()
        dst_rel = f"firmware/audio/{fname}"
        payloads.append((dst_rel, raw_bytes))
        print(f"[*] Staging Audio amp script {dst_rel}: {len(raw_bytes)} B")

    raw = gpuaddon_path.read_bytes()
    if len(raw) < 24 or raw[:8] != b"NGPUADD2":
        raise SystemExit(f"ERROR: invalid NGPUADD2 magic in {gpuaddon_path}")
    count, _reserved, total_bytes = struct.unpack_from("<IIQ", raw, 8)
    if total_bytes < 24 or total_bytes > len(raw):
        raise SystemExit(f"ERROR: malformed NGPUADD2 total_bytes={total_bytes}")

    dst_names = {dst_rel for dst_rel, _ in payloads}
    entries: list[tuple[str, int, int, bytes]] = []
    cursor = 24
    for idx in range(count):
        if cursor + 24 > total_bytes:
            raise SystemExit(f"ERROR: truncated NGPUADD2 entry header at index {idx}")
        name_len, mode, raw_size, packed_size = struct.unpack_from("<IIQQ", raw, cursor)
        cursor += 24
        name_pad = (name_len + 7) & ~7
        packed_pad = (packed_size + 7) & ~7
        if cursor + name_pad + packed_pad > total_bytes:
            raise SystemExit(f"ERROR: truncated NGPUADD2 entry payload at index {idx}")
        name = raw[cursor : cursor + name_len].split(b"\x00", 1)[0].decode("utf-8")
        cursor += name_pad
        packed = raw[cursor : cursor + packed_size]
        cursor += packed_pad
        if name in dst_names:
            continue
        entries.append((name, mode, raw_size, packed))
    if cursor != total_bytes:
        raise SystemExit(f"ERROR: NGPUADD2 trailing bytes: cursor={cursor} != total_bytes={total_bytes}")

    for dst_rel, raw_bytes in payloads:
        entries.append((dst_rel, 0o644, len(raw_bytes), zlib.compress(raw_bytes, 9)))

    body = bytearray()
    for name, mode, raw_size, packed in entries:
        encoded = name.encode("utf-8") + b"\x00"
        if len(encoded) > 160 or ".." in name.split("/") or name.startswith("/"):
            raise SystemExit(f"ERROR: invalid NGPUADD2 path: {name}")
        body += (
            struct.pack("<IIQQ", len(encoded), mode, raw_size, len(packed))
            + pad8_bytes(encoded)
            + pad8_bytes(packed)
        )
    merged = b"NGPUADD2" + struct.pack("<IIQ", len(entries), 0, 24 + len(body)) + bytes(body)
    merged_addon = work_dir / "kernel.macho.audiofw.gpuaddon"
    merged_addon.write_bytes(merged)
    print(f"[*] Merged Audio amp scripts into NGPUADD2 OK: {merged_addon} ({len(entries)} entries, {len(merged)} B)")
    return merged_addon


def inject_gpu_firmware(
    gpuaddon_path: Path,
    gpu_fw_dir: Path,
    work_dir: Path,
    *,
    allow_missing_zap: bool = False,
) -> Path:
    """Merge gen80200_* Adreno 840v2 firmware files from gpu_fw_dir into NGPUADD2."""
    if not gpu_fw_dir.is_dir():
        raise SystemExit(f"ERROR: --gpu-fw-dir is not a directory: {gpu_fw_dir}")

    fw_files: list[Path] = []
    for fname in GPU_FW_REQUIRED:
        p = gpu_fw_dir / fname
        if not p.is_file():
            raise SystemExit(f"ERROR: missing required Adreno 840v2 firmware {fname} in {gpu_fw_dir}")
        fw_files.append(p)

    for fname in GPU_FW_OPTIONAL:
        p = gpu_fw_dir / fname
        if p.is_file():
            fw_files.append(p)
            print(f"[*] Found optional firmware {fname} (not active in current BaldurTurnipGpu); staging")

    zap_path = gpu_fw_dir / GPU_FW_ZAP
    if zap_path.is_file():
        fw_files.append(zap_path)
    elif allow_missing_zap:
        print(f"WARNING: {GPU_FW_ZAP} missing in {gpu_fw_dir} (--allow-missing-zap); skipping", file=sys.stderr)
    else:
        raise SystemExit(
            f"ERROR: missing {GPU_FW_ZAP} in {gpu_fw_dir} "
            "(pass --allow-missing-zap to proceed without ZAP firmware)"
        )

    touch_fw_path = gpu_fw_dir / TOUCH_FW
    if touch_fw_path.is_file():
        fw_files.append(touch_fw_path)

    raw = gpuaddon_path.read_bytes()
    if len(raw) < 24 or raw[:8] != b"NGPUADD2":
        raise SystemExit(f"ERROR: invalid NGPUADD2 magic in {gpuaddon_path}")
    count, _reserved, total_bytes = struct.unpack_from("<IIQ", raw, 8)
    if total_bytes < 24 or total_bytes > len(raw):
        raise SystemExit(f"ERROR: malformed NGPUADD2 total_bytes={total_bytes} (file len={len(raw)})")

    entries: list[tuple[str, int, int, bytes]] = []
    cursor = 24
    for idx in range(count):
        if cursor + 24 > total_bytes:
            raise SystemExit(f"ERROR: truncated NGPUADD2 entry header at index {idx}")
        name_len, mode, raw_size, packed_size = struct.unpack_from("<IIQQ", raw, cursor)
        cursor += 24
        name_pad = (name_len + 7) & ~7
        packed_pad = (packed_size + 7) & ~7
        if cursor + name_pad + packed_pad > total_bytes:
            raise SystemExit(f"ERROR: truncated NGPUADD2 entry payload at index {idx}")
        name = raw[cursor : cursor + name_len].split(b"\x00", 1)[0].decode("utf-8")
        cursor += name_pad
        packed = raw[cursor : cursor + packed_size]
        cursor += packed_pad
        if name.startswith("firmware/gen80200_") or (touch_fw_path.is_file() and name == f"firmware/{TOUCH_FW}"):
            continue
        entries.append((name, mode, raw_size, packed))

    for fw_path in fw_files:
        fw_bytes = fw_path.read_bytes()
        packed = zlib.compress(fw_bytes, 9)
        digest = hashlib.sha256(fw_bytes).hexdigest()
        entry_name = f"firmware/{fw_path.name}"
        entries.append((entry_name, 0o644, len(fw_bytes), packed))
        print(
            f"[*] Injecting {entry_name}: raw={len(fw_bytes)} B, "
            f"compressed={len(packed)} B, sha256={digest}"
        )

    body = bytearray()
    for name, mode, raw_size, packed in entries:
        encoded = name.encode("utf-8") + b"\x00"
        if len(encoded) > 160 or ".." in name.split("/") or name.startswith("/"):
            raise SystemExit(f"ERROR: invalid NGPUADD2 path: {name}")
        body += (
            struct.pack("<IIQQ", len(encoded), mode, raw_size, len(packed))
            + pad8_bytes(encoded)
            + pad8_bytes(packed)
        )
    merged = b"NGPUADD2" + struct.pack("<IIQ", len(entries), 0, 24 + len(body)) + bytes(body)
    work_dir.mkdir(parents=True, exist_ok=True)
    merged_path = work_dir / "kernel.macho.gpuaddon"
    merged_path.write_bytes(merged)
    print(f"[*] Merged NGPUADD2 OK: {merged_path} ({len(entries)} entries, {len(merged)} B)")
    return merged_path


def inject_nativemetal_bundle(
    gpuaddon_path: Path,
    tc_path: Path,
    nm_dir: Path,
    work_dir: Path,
) -> tuple[Path, Path]:
    """Replace GPUBundles/NativeAdrenoMetal.bundle inside NGPUADD2 with standalone NativeMetal A840."""
    if not nm_dir.is_dir():
        raise SystemExit(f"ERROR: --nativemetal-dir is not a directory: {nm_dir}")
    bundle = nm_dir / "NativeAdrenoMetal.bundle"
    if not bundle.is_dir():
        raise SystemExit(f"ERROR: missing NativeAdrenoMetal.bundle in {nm_dir}")
    exe = bundle / "Contents/MacOS/NativeAdrenoMetal"
    if not exe.is_file():
        raise SystemExit(f"ERROR: missing Contents/MacOS/NativeAdrenoMetal in {bundle}")
    if not (bundle / "Contents/Info.plist").is_file():
        raise SystemExit(f"ERROR: missing Contents/Info.plist in {bundle}")
    if not (bundle / "Contents/_CodeSignature/CodeResources").is_file():
        raise SystemExit(f"ERROR: missing Contents/_CodeSignature/CodeResources in {bundle}")
    macos_files = sorted(p.name for p in (bundle / "Contents/MacOS").iterdir() if p.is_file())
    if macos_files != ["NativeAdrenoMetal"]:
        raise SystemExit(f"ERROR: unexpected Contents/MacOS entries in NativeMetal bundle: {macos_files}")

    receipt_path = nm_dir / "bundle-receipt.json"
    if not receipt_path.is_file():
        raise SystemExit(f"ERROR: missing required bundle-receipt.json in {nm_dir}")
    rep = json.loads(receipt_path.read_text(encoding="utf-8"))
    cdh = macho_cdhash(exe)
    exe_sha = sha256_file(exe)
    if rep.get("cdhash") != cdh.hex():
        raise SystemExit(f"ERROR: NativeMetal CDHash mismatch: computed {cdh.hex()} != receipt {rep.get('cdhash')}")
    if rep.get("signed_executable_sha256") != exe_sha:
        raise SystemExit(
            f"ERROR: NativeMetal exe SHA-256 mismatch: computed {exe_sha} != receipt {rep.get('signed_executable_sha256')}"
        )
    if (
        not isinstance(rep.get("driver_rev"), str) or len(rep["driver_rev"]) != 40
        or rep.get("target") != "macos27"
        or rep.get("page_size") != 4096
        or rep.get("air_cache_entries") != 0
        or rep.get("m2v_runtime") is not False
        or rep.get("turnip_runtime") is not False
    ):
        raise SystemExit(f"ERROR: NativeMetal bundle-receipt.json failed policy check: {rep}")

    raw = gpuaddon_path.read_bytes()
    if len(raw) < 24 or raw[:8] != b"NGPUADD2":
        raise SystemExit(f"ERROR: invalid NGPUADD2 magic in {gpuaddon_path}")
    count, _reserved, total_bytes = struct.unpack_from("<IIQ", raw, 8)
    if total_bytes < 24 or total_bytes > len(raw):
        raise SystemExit(f"ERROR: malformed NGPUADD2 total_bytes={total_bytes}")

    entries: list[tuple[str, int, int, bytes]] = []
    cursor = 24
    for idx in range(count):
        if cursor + 24 > total_bytes:
            raise SystemExit(f"ERROR: truncated NGPUADD2 entry header at index {idx}")
        name_len, mode, raw_size, packed_size = struct.unpack_from("<IIQQ", raw, cursor)
        cursor += 24
        name_pad = (name_len + 7) & ~7
        packed_pad = (packed_size + 7) & ~7
        if cursor + name_pad + packed_pad > total_bytes:
            raise SystemExit(f"ERROR: truncated NGPUADD2 entry payload at index {idx}")
        name = raw[cursor : cursor + name_len].split(b"\x00", 1)[0].decode("utf-8")
        cursor += name_pad
        packed = raw[cursor : cursor + packed_size]
        cursor += packed_pad
        if (
            name.startswith("GPUBundles/NativeAdrenoMetal.bundle/")
            or name == "GPUBundles/NativeAdrenoMetal.publish"
            or name.startswith("GPUBundles/NativeSoftMetal.bundle/")
            or name == "GPUBundles/NativeSoftMetal.publish"
            or name.startswith("GPUBundles/TurnipMetal.bundle/")
            or name == "GPUBundles/TurnipMetal.publish"
        ):
            continue
        entries.append((name, mode, raw_size, packed))
    if cursor != total_bytes:
        raise SystemExit(f"ERROR: NGPUADD2 trailing bytes: cursor={cursor} != total_bytes={total_bytes}")

    added = 0
    for path in sorted(p for p in bundle.rglob("*") if p.is_file()):
        rel = path.relative_to(bundle).as_posix()
        is_exec = path.parent.name == "MacOS" or path.suffix == ".dylib"
        mode = 0o755 if is_exec else 0o644
        data = path.read_bytes()
        entries.append((f"GPUBundles/NativeAdrenoMetal.bundle/{rel}", mode, len(data), zlib.compress(data, 9)))
        added += 1
    pub_bytes = b"1\n"
    entries.append(("GPUBundles/NativeAdrenoMetal.publish", 0o644, len(pub_bytes), zlib.compress(pub_bytes, 9)))

    body = bytearray()
    for name, mode, raw_size, packed in entries:
        encoded = name.encode("utf-8") + b"\x00"
        if len(encoded) > 160 or ".." in name.split("/") or name.startswith("/"):
            raise SystemExit(f"ERROR: invalid NGPUADD2 path: {name}")
        body += (
            struct.pack("<IIQQ", len(encoded), mode, raw_size, len(packed))
            + pad8_bytes(encoded)
            + pad8_bytes(packed)
        )
    merged = b"NGPUADD2" + struct.pack("<IIQ", len(entries), 0, 24 + len(body)) + bytes(body)
    merged_addon = work_dir / "kernel.macho.nativemetal.gpuaddon"
    merged_addon.write_bytes(merged)
    print(
        f"[*] Replaced GPU bundle with NativeMetal A840 in NGPUADD2 OK: {merged_addon} "
        f"({added} bundle files, {len(entries)} total entries, {len(merged)} B, cdhash={cdh.hex()})"
    )

    # Deduplicate TrustCache module if cdh is already present in tc_path.
    tc_raw = tc_path.read_bytes()
    already_present = False
    if len(tc_raw) >= 8:
        (tc_count,) = struct.unpack_from("<I", tc_raw, 0)
        for midx in range(tc_count):
            mstart = struct.unpack_from("<I", tc_raw, 4 + 4 * midx)[0]
            mend = struct.unpack_from("<I", tc_raw, 8 + 4 * midx)[0] if midx + 1 < tc_count else len(tc_raw)
            if mend - mstart >= 24:
                (n_ent,) = struct.unpack_from("<I", tc_raw, mstart + 20)
                for e in range(n_ent):
                    pos = mstart + 24 + e * 24
                    if pos + 20 <= mend and tc_raw[pos : pos + 20] == cdh:
                        already_present = True
                        break
            if already_present:
                break
    if already_present:
        print(f"[*] TrustCache already contains NativeMetal cdhash={cdh.hex()}; skipping duplicate module")
        return merged_addon, tc_path

    merged_tc = append_trustcache_module(tc_path, [cdh], work_dir, tag="nativemetal")
    return merged_addon, merged_tc


def trustcache_existing_hashes(tc_path: Path) -> set[bytes]:
    tc_raw = tc_path.read_bytes()
    if not valid_trustcache_bundle(tc_raw):
        raise SystemExit(f"ERROR: invalid TrustCache bundle: {tc_path}")
    found: set[bytes] = set()
    (tc_count,) = struct.unpack_from("<I", tc_raw, 0)
    for midx in range(tc_count):
        mstart = struct.unpack_from("<I", tc_raw, 4 + 4 * midx)[0]
        mend = struct.unpack_from("<I", tc_raw, 8 + 4 * midx)[0] if midx + 1 < tc_count else len(tc_raw)
        (n_ent,) = struct.unpack_from("<I", tc_raw, mstart + 20)
        for e in range(n_ent):
            pos = mstart + 24 + e * 24
            found.add(tc_raw[pos : pos + 20])
    return found


def parse_ngpuadd2(gpuaddon_path: Path) -> list[tuple[str, int, int, bytes]]:
    """Parse NGPUADD2 archive and return [(name, mode, raw_size, packed_bytes), ...]."""
    raw = gpuaddon_path.read_bytes()
    if len(raw) < 24 or raw[:8] != b"NGPUADD2":
        raise SystemExit(f"ERROR: invalid NGPUADD2 magic in {gpuaddon_path}")
    count, reserved, total_bytes = struct.unpack_from("<IIQ", raw, 8)
    if reserved != 0 or total_bytes < 24 or total_bytes > len(raw):
        raise SystemExit(
            f"ERROR: malformed NGPUADD2 header in {gpuaddon_path}: "
            f"reserved={reserved} total_bytes={total_bytes} file_len={len(raw)}"
        )
    entries: list[tuple[str, int, int, bytes]] = []
    seen_names: set[str] = set()
    cursor = 24
    for idx in range(count):
        if cursor + 24 > total_bytes:
            raise SystemExit(f"ERROR: truncated NGPUADD2 entry header at index {idx}")
        name_len, mode, raw_size, packed_size = struct.unpack_from("<IIQQ", raw, cursor)
        cursor += 24
        name_pad = (name_len + 7) & ~7
        packed_pad = (packed_size + 7) & ~7
        if name_len == 0 or name_len > 160 or cursor + name_pad + packed_pad > total_bytes:
            raise SystemExit(f"ERROR: truncated or invalid NGPUADD2 entry payload at index {idx}")
        raw_name = raw[cursor : cursor + name_len]
        if raw_name[-1] != 0:
            raise SystemExit(f"ERROR: NGPUADD2 entry name not NUL-terminated at index {idx}")
        name = raw_name[:-1].decode("utf-8")
        if name.startswith("/") or ".." in name.split("/") or name in seen_names:
            raise SystemExit(f"ERROR: invalid or duplicate NGPUADD2 entry path: {name!r}")
        seen_names.add(name)
        cursor += name_pad
        packed = raw[cursor : cursor + packed_size]
        cursor += packed_pad
        entries.append((name, mode, raw_size, packed))
    if cursor != total_bytes:
        raise SystemExit(f"ERROR: NGPUADD2 trailing bytes: cursor={cursor} != total_bytes={total_bytes}")
    return entries


def ngpuadd2_has_turnipmetal(gpuaddon_path: Path) -> bool:
    for name, _, _, _ in parse_ngpuadd2(gpuaddon_path):
        if name.startswith("GPUBundles/TurnipMetal.bundle/") or name == "GPUBundles/TurnipMetal.publish":
            return True
    return False


def verify_final_turnipmetal_boot_payload(
    gpuaddon_path: Path,
    tc_path: Path,
    *,
    allow_missing_zap: bool = False,
) -> dict:
    """Fail-closed verification of a final TurnipMetal boot payload (NGPUADD2 + TrustCache)."""
    tm_mod = _load_turnipmetal_module()
    entries = parse_ngpuadd2(gpuaddon_path)
    by_name = {name: (mode, raw_size, packed) for name, mode, raw_size, packed in entries}

    def inflate_entry(name: str) -> bytes:
        if name not in by_name:
            raise SystemExit(f"ERROR: final TurnipMetal NGPUADD2 missing required entry: {name}")
        _mode, raw_size, packed = by_name[name]
        try:
            data = zlib.decompress(packed)
        except zlib.error as exc:
            raise SystemExit(f"ERROR: failed to decompress NGPUADD2 entry {name}: {exc}") from exc
        if len(data) != raw_size:
            raise SystemExit(f"ERROR: NGPUADD2 entry {name} inflated size {len(data)} != header {raw_size}")
        return data

    # 1. Required TurnipMetal bundle files + publish marker; reject conflicting legacy bundles.
    for name in by_name:
        if (
            name.startswith("GPUBundles/NativeAdrenoMetal.bundle/")
            or name == "GPUBundles/NativeAdrenoMetal.publish"
            or name.startswith("GPUBundles/NativeSoftMetal.bundle/")
            or name == "GPUBundles/NativeSoftMetal.publish"
        ):
            raise SystemExit(f"ERROR: conflicting legacy Metal entry in TurnipMetal NGPUADD2: {name}")

    prefix = "GPUBundles/TurnipMetal.bundle/"
    required_entries = (
        prefix + "Contents/Info.plist",
        prefix + "Contents/MacOS/TurnipMetal",
        prefix + "Contents/Resources/libAdrenoCompiler.dylib",
        prefix + "Contents/Resources/compiler.identity",
        prefix + "Contents/_CodeSignature/CodeResources",
        "GPUBundles/TurnipMetal.publish",
    )
    for req in required_entries:
        if req not in by_name:
            raise SystemExit(f"ERROR: final TurnipMetal NGPUADD2 missing required entry: {req}")

    if inflate_entry("GPUBundles/TurnipMetal.publish") != b"1\n":
        raise SystemExit("ERROR: GPUBundles/TurnipMetal.publish must contain exactly '1\\n'")

    plist = plistlib.loads(inflate_entry(prefix + "Contents/Info.plist"))
    if plist.get("CFBundleExecutable") != tm_mod.EXPECTED_EXECUTABLE:
        raise SystemExit(
            f"ERROR: staged Info.plist CFBundleExecutable={plist.get('CFBundleExecutable')!r} "
            f"!= {tm_mod.EXPECTED_EXECUTABLE!r}"
        )
    if plist.get("NSPrincipalClass") != tm_mod.EXPECTED_PRINCIPAL_CLASS:
        raise SystemExit(
            f"ERROR: staged Info.plist NSPrincipalClass={plist.get('NSPrincipalClass')!r} "
            f"!= {tm_mod.EXPECTED_PRINCIPAL_CLASS!r}"
        )

    ident_bytes = inflate_entry(prefix + "Contents/Resources/compiler.identity")
    if len(ident_bytes) != 32:
        raise SystemExit(f"ERROR: staged compiler.identity must be 32 bytes, got {len(ident_bytes)}")

    if not inflate_entry(prefix + "Contents/_CodeSignature/CodeResources"):
        raise SystemExit("ERROR: staged Contents/_CodeSignature/CodeResources is empty")

    # Reject unexpected Mach-Os / dylibs inside GPUBundles/TurnipMetal.bundle/
    allowed_machos = {prefix + rel for rel in tm_mod.EXPECTED_MACHOS}
    macos_entries = sorted(n for n in by_name if n.startswith(prefix + "Contents/MacOS/"))
    if macos_entries != [prefix + "Contents/MacOS/TurnipMetal"]:
        raise SystemExit(f"ERROR: unexpected Contents/MacOS entries in staged NGPUADD2: {macos_entries}")
    for name in sorted(n for n in by_name if n.startswith(prefix)):
        if name.endswith(".dylib") and name not in allowed_machos:
            raise SystemExit(f"ERROR: unexpected dylib in staged TurnipMetal.bundle: {name}")
        if name not in allowed_machos and inflate_entry(name)[:4] in tm_mod.MACHO_MAGICS:
            raise SystemExit(f"ERROR: unexpected Mach-O binary in staged TurnipMetal.bundle: {name}")

    # 2. Verify both Mach-Os are arm64e 4 KiB signed and match TrustCache entries.
    cdhashes: dict[str, bytes] = {}
    for rel in tm_mod.EXPECTED_MACHOS:
        full_name = prefix + rel
        macho_bytes = inflate_entry(full_name)
        cdh, page_sz = tm_mod.inspect_macho_signature_bytes(macho_bytes, full_name)
        if page_sz != tm_mod.PAGE_SIZE:
            raise SystemExit(f"ERROR: staged {full_name} CodeDirectory page size {page_sz} != {tm_mod.PAGE_SIZE}")
        cdhashes[rel] = cdh

    existing_tc = trustcache_existing_hashes(tc_path)
    missing_tc = [rel for rel, cdh in cdhashes.items() if cdh not in existing_tc]
    if missing_tc:
        raise SystemExit(
            f"ERROR: TrustCache {tc_path} missing TurnipMetal CDHash(es) for: {', '.join(missing_tc)}"
        )

    # 3. Fail-closed check for required Adreno 840v2 firmware in the merged NGPUADD2.
    #    (AQE gen80200_aqe.fw is optional and not currently loaded by BaldurTurnipGpu.)
    missing_fw: list[str] = []
    for fname in GPU_FW_REQUIRED:
        fw_entry = f"firmware/{fname}"
        if fw_entry not in by_name or len(inflate_entry(fw_entry)) == 0:
            missing_fw.append(fw_entry)
    if missing_fw:
        raise SystemExit(
            f"ERROR: final TurnipMetal NGPUADD2 is missing required Adreno 840v2 firmware: "
            f"{', '.join(missing_fw)} (pass --gpu-fw-dir or provide an NGPUADD2 with firmware already embedded)"
        )
    zap_entry = f"firmware/{GPU_FW_ZAP}"
    has_zap = zap_entry in by_name and len(inflate_entry(zap_entry)) > 0
    if not has_zap:
        if allow_missing_zap:
            print(f"WARNING: {zap_entry} absent in merged NGPUADD2 (--allow-missing-zap)", file=sys.stderr)
        else:
            raise SystemExit(
                f"ERROR: final TurnipMetal NGPUADD2 is missing {zap_entry} "
                "(pass --gpu-fw-dir with gen80200_zap.mbn or --allow-missing-zap)"
            )

    print(
        "[*] Verified final TurnipMetal boot payload OK: "
        f"bundle + publish + GMU/SQE firmware ({'with ZAP' if has_zap else 'no ZAP'}) + "
        "2/2 arm64e 4K TrustCache entries"
    )
    return {
        "cdhashes": {k: v.hex() for k, v in cdhashes.items()},
        "has_zap": has_zap,
        "has_aqe": "firmware/gen80200_aqe.fw" in by_name,
    }


def inject_turnipmetal_bundle(
    gpuaddon_path: Path,
    tc_path: Path,
    tm_dir: Path,
    work_dir: Path,
) -> tuple[Path, Path]:
    """Replace GPUBundles/* inside NGPUADD2 with validated TurnipMetal.bundle and trust both Mach-Os."""
    tm_mod = _load_turnipmetal_module()
    tm_info = tm_mod.validate_turnipmetal_bundle(tm_dir, root=ROOT)
    bundle = tm_info["bundle"]
    cdhashes: list[bytes] = tm_info["cdhashes"]
    for rel, cdh in tm_info["cdhash_map"].items():
        path = bundle / rel
        print(f"[*] Staging TurnipMetal {rel}: {path.stat().st_size} B, cdhash={cdh.hex()}, page={tm_mod.PAGE_SIZE}")

    entries = [
        e for e in parse_ngpuadd2(gpuaddon_path)
        if not (
            e[0].startswith("GPUBundles/NativeAdrenoMetal.bundle/")
            or e[0] == "GPUBundles/NativeAdrenoMetal.publish"
            or e[0].startswith("GPUBundles/NativeSoftMetal.bundle/")
            or e[0] == "GPUBundles/NativeSoftMetal.publish"
            or e[0].startswith("GPUBundles/TurnipMetal.bundle/")
            or e[0] == "GPUBundles/TurnipMetal.publish"
        )
    ]

    added = 0
    for rel in tm_info["files"]:
        path = bundle / rel
        is_exec = path.parent.name == "MacOS" or path.suffix == ".dylib"
        mode = 0o755 if is_exec else 0o644
        data = path.read_bytes()
        entries.append((f"GPUBundles/TurnipMetal.bundle/{rel}", mode, len(data), zlib.compress(data, 9)))
        added += 1
    pub_bytes = b"1\n"
    entries.append(("GPUBundles/TurnipMetal.publish", 0o644, len(pub_bytes), zlib.compress(pub_bytes, 9)))

    body = bytearray()
    for name, mode, raw_size, packed in entries:
        encoded = name.encode("utf-8") + b"\x00"
        if len(encoded) > 160 or ".." in name.split("/") or name.startswith("/"):
            raise SystemExit(f"ERROR: invalid NGPUADD2 path: {name}")
        body += (
            struct.pack("<IIQQ", len(encoded), mode, raw_size, len(packed))
            + pad8_bytes(encoded)
            + pad8_bytes(packed)
        )
    merged = b"NGPUADD2" + struct.pack("<IIQ", len(entries), 0, 24 + len(body)) + bytes(body)
    work_dir.mkdir(parents=True, exist_ok=True)
    merged_addon = work_dir / "kernel.macho.turnipmetal.gpuaddon"
    merged_addon.write_bytes(merged)
    print(
        f"[*] Replaced GPU bundle with TurnipMetal A840 in NGPUADD2 OK: {merged_addon} "
        f"({added} bundle files, {len(entries)} total entries, {len(merged)} B)"
    )

    # Always validates tc_path via valid_trustcache_bundle() even when both hashes already exist.
    existing = trustcache_existing_hashes(tc_path)
    missing = [h for h in cdhashes if h not in existing]
    if not missing:
        print("[*] TrustCache validated and already contains both TurnipMetal CDHashes; skipping duplicate module")
        return merged_addon, tc_path

    merged_tc = append_trustcache_module(tc_path, missing, work_dir, tag="turnipmetal")
    return merged_addon, merged_tc


def inject_video_firmware(
    gpuaddon_path: Path,
    video_fw_path: Path,
    work_dir: Path,
) -> Path:
    """Merge device-signed vpu40_2v.mbn into NGPUADD2 at firmware/video/vpu40_2v.mbn."""
    if not video_fw_path.is_file():
        raise SystemExit(f"ERROR: --video-fw is not a file: {video_fw_path}")
    fw_bytes = video_fw_path.read_bytes()
    if len(fw_bytes) < 52 or len(fw_bytes) > 32 * 1024 * 1024:
        raise SystemExit(f"ERROR: --video-fw invalid size {len(fw_bytes)} B: {video_fw_path}")
    if fw_bytes[:4] != b"\x7fELF" or fw_bytes[4] != 1 or fw_bytes[5] != 1:
        raise SystemExit(f"ERROR: --video-fw must be a 32-bit little-endian ELF MBN image: {video_fw_path}")
    (phoff,) = struct.unpack_from("<I", fw_bytes, 28)
    (phentsize, phnum) = struct.unpack_from("<HH", fw_bytes, 42)
    if phentsize != 32 or phnum < 2 or phnum > 128 or phoff + phnum * 32 > len(fw_bytes):
        raise SystemExit(f"ERROR: --video-fw invalid ELF program header table: phoff={phoff} phnum={phnum}")
    has_hash = False
    lo = 1 << 64
    hi = 0
    for i in range(phnum):
        p_type, p_off, _vaddr, p_paddr, p_filesz, p_memsz, p_flags, _align = struct.unpack_from(
            "<IIIIIIII", fw_bytes, phoff + i * 32
        )
        if p_filesz and p_off + p_filesz > len(fw_bytes):
            raise SystemExit(f"ERROR: --video-fw segment {i} exceeds single-file MBN size")
        if i > 0 and ((p_flags >> 24) & 7) == 2 and p_filesz > 0:
            has_hash = True
        if p_type == 1 and ((p_flags >> 24) & 7) != 2 and p_memsz > 0:
            lo = min(lo, p_paddr)
            hi = max(hi, (p_paddr + p_memsz + 0xfff) & ~0xfff)
    if not has_hash or lo >= hi or (hi - lo) > 0x800000:
        raise SystemExit(f"ERROR: --video-fw invalid hash/load span ({lo:#x}..{hi:#x}, max 8 MiB)")

    raw = gpuaddon_path.read_bytes()
    if len(raw) < 24 or raw[:8] != b"NGPUADD2":
        raise SystemExit(f"ERROR: invalid NGPUADD2 magic in {gpuaddon_path}")
    count, _reserved, total_bytes = struct.unpack_from("<IIQ", raw, 8)
    if total_bytes < 24 or total_bytes > len(raw):
        raise SystemExit(f"ERROR: malformed NGPUADD2 total_bytes={total_bytes}")

    dst_rel = "firmware/video/vpu40_2v.mbn"
    entries: list[tuple[str, int, int, bytes]] = []
    cursor = 24
    for idx in range(count):
        if cursor + 24 > total_bytes:
            raise SystemExit(f"ERROR: truncated NGPUADD2 entry header at index {idx}")
        name_len, mode, raw_size, packed_size = struct.unpack_from("<IIQQ", raw, cursor)
        cursor += 24
        name_pad = (name_len + 7) & ~7
        packed_pad = (packed_size + 7) & ~7
        if cursor + name_pad + packed_pad > total_bytes:
            raise SystemExit(f"ERROR: truncated NGPUADD2 entry payload at index {idx}")
        name = raw[cursor : cursor + name_len].split(b"\x00", 1)[0].decode("utf-8")
        cursor += name_pad
        packed = raw[cursor : cursor + packed_size]
        cursor += packed_pad
        if name == dst_rel:
            continue
        entries.append((name, mode, raw_size, packed))
    if cursor != total_bytes:
        raise SystemExit(f"ERROR: NGPUADD2 trailing bytes: cursor={cursor} != total_bytes={total_bytes}")

    packed_fw = zlib.compress(fw_bytes, 9)
    entries.append((dst_rel, 0o644, len(fw_bytes), packed_fw))

    body = bytearray()
    for name, mode, raw_size, packed in entries:
        encoded = name.encode("utf-8") + b"\x00"
        if len(encoded) > 160 or ".." in name.split("/") or name.startswith("/"):
            raise SystemExit(f"ERROR: invalid NGPUADD2 path: {name}")
        body += (
            struct.pack("<IIQQ", len(encoded), mode, raw_size, len(packed))
            + pad8_bytes(encoded)
            + pad8_bytes(packed)
        )
    merged = b"NGPUADD2" + struct.pack("<IIQ", len(entries), 0, 24 + len(body)) + bytes(body)
    merged_addon = work_dir / "kernel.macho.videofw.gpuaddon"
    merged_addon.write_bytes(merged)
    print(
        f"[*] Injected {dst_rel} into NGPUADD2 OK: raw={len(fw_bytes)} B, "
        f"compressed={len(packed_fw)} B, total={len(merged)} B"
    )
    return merged_addon


VIDEO_SERVICE_BUNDLE_REL = "Library/Video/Plug-Ins/BaldurVideoService.bundle"


def inject_video_service(
    gpuaddon_path: Path,
    tc_path: Path,
    video_service_dir: Path,
    work_dir: Path,
) -> tuple[Path, Path]:
    """Merge signed BaldurVideoService.bundle VideoToolbox sandbox plug-in into NGPUADD2 and TrustCache."""
    if not video_service_dir.is_dir():
        raise SystemExit(f"ERROR: --video-service-dir is not a directory: {video_service_dir}")

    bundle = video_service_dir / VIDEO_SERVICE_BUNDLE_REL
    if not bundle.is_dir():
        alt = video_service_dir / "BaldurVideoService.bundle"
        if alt.is_dir():
            bundle = alt
        else:
            raise SystemExit(
                f"ERROR: missing {VIDEO_SERVICE_BUNDLE_REL} (or BaldurVideoService.bundle) in {video_service_dir}"
            )

    info_plist = bundle / "Contents/Info.plist"
    executable = bundle / "Contents/MacOS/BaldurVideoService"
    if not info_plist.is_file():
        raise SystemExit(f"ERROR: missing Contents/Info.plist in {bundle}")
    if not executable.is_file():
        raise SystemExit(f"ERROR: missing Contents/MacOS/BaldurVideoService in {bundle}")

    cdh = macho_cdhash(executable)
    report_path = video_service_dir / "report.json"
    if report_path.is_file():
        rep = json.loads(report_path.read_text(encoding="utf-8"))
        rep_cdhash = rep.get("cdhash")
        if isinstance(rep_cdhash, str) and rep_cdhash and cdh.hex() != rep_cdhash:
            raise SystemExit(
                f"ERROR: CDHash mismatch for BaldurVideoService: computed {cdh.hex()} != report {rep_cdhash}"
            )

    prefix = VIDEO_SERVICE_BUNDLE_REL + "/"
    entries = [e for e in parse_ngpuadd2(gpuaddon_path) if not e[0].startswith(prefix)]

    added = 0
    for path in sorted(p for p in bundle.rglob("*") if p.is_file()):
        rel = path.relative_to(bundle).as_posix()
        dst_rel = prefix + rel
        is_exec = path.parent.name == "MacOS" or path.suffix == ".dylib"
        mode = 0o755 if is_exec else 0o644
        raw_bytes = path.read_bytes()
        entries.append((dst_rel, mode, len(raw_bytes), zlib.compress(raw_bytes, 9)))
        added += 1
        if is_exec:
            print(f"[*] Staging VideoService {dst_rel}: {len(raw_bytes)} B, cdhash={cdh.hex()}")
        else:
            print(f"[*] Staging VideoService {dst_rel}: {len(raw_bytes)} B")

    body = bytearray()
    for name, mode, raw_size, packed in entries:
        encoded = name.encode("utf-8") + b"\x00"
        if len(encoded) > 160 or ".." in name.split("/") or name.startswith("/"):
            raise SystemExit(f"ERROR: invalid NGPUADD2 path: {name}")
        body += (
            struct.pack("<IIQQ", len(encoded), mode, raw_size, len(packed))
            + pad8_bytes(encoded)
            + pad8_bytes(packed)
        )
    merged = b"NGPUADD2" + struct.pack("<IIQ", len(entries), 0, 24 + len(body)) + bytes(body)
    work_dir.mkdir(parents=True, exist_ok=True)
    merged_addon = work_dir / "kernel.macho.videoservice.gpuaddon"
    merged_addon.write_bytes(merged)
    print(
        f"[*] Merged VideoService into NGPUADD2 OK: {merged_addon} "
        f"({added} bundle files, {len(entries)} total entries, {len(merged)} B)"
    )

    existing = trustcache_existing_hashes(tc_path)
    if cdh in existing:
        print(f"[*] TrustCache already contains VideoService cdhash={cdh.hex()}; skipping duplicate module")
        return merged_addon, tc_path

    merged_tc = append_trustcache_module(tc_path, [cdh], work_dir, tag="videoservice")
    return merged_addon, merged_tc


IDS_COMPAT_DYLIB_REL = "lib/libunixnu_ids_compat.dylib"
AIRDROP_COMPAT_DYLIB_REL = "lib/libunixnu_airdrop_compat.dylib"
MH_MAGIC_64 = 0xFEEDFACF
CPU_TYPE_ARM64 = 0x0100000C
CPU_SUBTYPE_ARM64E = 2
CPU_SUBTYPE_MASK = 0x00FFFFFF
MH_DYLIB = 6
_HEX40_RE = re.compile(r"^[0-9a-f]{40}$")
_HEX64_RE = re.compile(r"^[0-9a-f]{64}$")

RUNTIME_JOB_PATHS = (
    "Library/LaunchDaemons/org.unixnu.spotlight-off.plist",
    "Library/LaunchDaemons/org.unixnu.securetoken-disable.plist",
    "Library/LaunchDaemons/org.unixnu.powerlog-after-unlock.plist",
)


def _write_ngpuadd2(entries: list[tuple[str, int, int, bytes]], out_path: Path) -> bytes:
    body = bytearray()
    for name, mode, raw_size, packed in entries:
        encoded = name.encode("utf-8") + b"\x00"
        if len(encoded) > 160 or ".." in name.split("/") or name.startswith("/"):
            raise SystemExit(f"ERROR: invalid NGPUADD2 path: {name}")
        body += (
            struct.pack("<IIQQ", len(encoded), mode, raw_size, len(packed))
            + pad8_bytes(encoded)
            + pad8_bytes(packed)
        )
    merged = b"NGPUADD2" + struct.pack("<IIQ", len(entries), 0, 24 + len(body)) + bytes(body)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(merged)
    return merged


def _read_regular_no_symlink(root_dir: Path, rel_path: str, label: str) -> bytes:
    """Reject symlinks along root_dir/rel_path via O_DIRECTORY|O_NOFOLLOW dir_fd walk and read once."""
    if root_dir.is_symlink() or not root_dir.is_dir():
        raise SystemExit(f"ERROR: {label} parent directory is missing or a symlink: {root_dir}")
    parts = Path(rel_path).parts
    if not parts or any(p in ("", ".", "..") or "/" in p for p in parts):
        raise SystemExit(f"ERROR: invalid relative path for {label}: {rel_path!r}")
    cur = root_dir
    for part in parts:
        cur = cur / part
        if cur.is_symlink():
            raise SystemExit(f"ERROR: refusing symlink for {label}: {cur}")
    if not cur.exists():
        raise SystemExit(f"ERROR: missing {label}: {cur}")

    dir_flags = os.O_RDONLY | getattr(os, "O_DIRECTORY", 0) | getattr(os, "O_NOFOLLOW", 0)
    # O_NONBLOCK keeps a FIFO/device leaf from blocking open(); fstat below rejects it
    # immediately instead of waiting for a writer or reader.
    file_flags = os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0) | getattr(os, "O_NONBLOCK", 0)
    dir_fd = -1
    fd = -1
    try:
        try:
            dir_fd = os.open(root_dir, dir_flags)
        except OSError as exc:
            raise SystemExit(f"ERROR: refusing to open directory for {label} ({root_dir}): {exc}") from exc
        for part in parts[:-1]:
            try:
                next_fd = os.open(part, dir_flags, dir_fd=dir_fd)
            except OSError as exc:
                raise SystemExit(f"ERROR: refusing symlink/non-directory component {part!r} for {label}: {exc}") from exc
            os.close(dir_fd)
            dir_fd = next_fd
        try:
            fd = os.open(parts[-1], file_flags, dir_fd=dir_fd)
        except OSError as exc:
            raise SystemExit(f"ERROR: refusing to open {label} ({cur}): {exc}") from exc
    finally:
        if dir_fd >= 0:
            os.close(dir_fd)

    try:
        fst = os.fstat(fd)
        if not stat.S_ISREG(fst.st_mode):
            raise SystemExit(f"ERROR: {label} is not a regular file: {cur}")
        f = os.fdopen(fd, "rb")
        fd = -1
        with f:
            return f.read()
    finally:
        if fd >= 0:
            os.close(fd)


def inspect_compat_dylib_bytes(data: bytes, label: str) -> tuple[bytes, int]:
    """Validate thin arm64e MH_DYLIB Mach-O bytes with 4 KiB SHA-256 CodeDirectory and return (cdhash, page_size)."""
    if len(data) < 32:
        raise SystemExit(f"ERROR: {label} is too small to be a 64-bit Mach-O ({len(data)} B)")
    magic, cputype, cpusubtype, filetype, _ncmds = struct.unpack_from("<5I", data, 0)
    if magic != MH_MAGIC_64:
        raise SystemExit(f"ERROR: {label} is not a thin 64-bit little-endian Mach-O (magic={magic:#x})")
    if (
        cputype != CPU_TYPE_ARM64
        or (cpusubtype & 0xFF) != CPU_SUBTYPE_ARM64E
        or (cpusubtype & CPU_SUBTYPE_MASK) != CPU_SUBTYPE_ARM64E
    ):
        raise SystemExit(
            f"ERROR: {label} is not arm64e (cputype={cputype:#x}, cpusubtype={cpusubtype:#x})"
        )
    if filetype != MH_DYLIB:
        raise SystemExit(
            f"ERROR: {label} Mach-O filetype={filetype} != MH_DYLIB ({MH_DYLIB}); refusing non-dylib binary"
        )
    cdh, page_sz = _load_turnipmetal_module().inspect_macho_signature_bytes(data, label)
    if page_sz != 4096:
        raise SystemExit(
            f"ERROR: {label} CodeDirectory page size is {page_sz} != 4096 (macos27 arm64e requires 4K)"
        )
    return cdh, page_sz


def inject_compat_dylib(
    gpuaddon_path: Path,
    tc_path: Path,
    compat_dir: Path,
    dylib_rel: str,
    work_dir: Path,
    *,
    tag: str,
    flag_name: str,
) -> tuple[Path, Path]:
    """Merge a strictly verified signed 4K arm64e MH_DYLIB compat library into NGPUADD2 and TrustCache."""
    if compat_dir.is_symlink() or not compat_dir.is_dir():
        raise SystemExit(f"ERROR: {flag_name} is not a valid non-symlink directory: {compat_dir}")

    # 1. Require and strictly validate report.json (non-symlink regular file).
    report_bytes = _read_regular_no_symlink(compat_dir, "report.json", f"{tag} report.json")
    try:
        rep = json.loads(report_bytes.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise SystemExit(f"ERROR: invalid JSON in {compat_dir / 'report.json'}: {exc}") from exc
    if not isinstance(rep, dict):
        raise SystemExit(f"ERROR: {compat_dir / 'report.json'} must be a JSON object")
    if rep.get("built") is not True:
        raise SystemExit(f"ERROR: {compat_dir / 'report.json'} missing or invalid built={rep.get('built')!r} (must be true)")
    if rep.get("target") != "macos27":
        raise SystemExit(f"ERROR: {compat_dir / 'report.json'} missing or invalid target={rep.get('target')!r} (must be 'macos27')")
    if type(rep.get("page_size")) is not int or rep.get("page_size") != 4096:
        raise SystemExit(f"ERROR: {compat_dir / 'report.json'} missing or invalid page_size={rep.get('page_size')!r} (must be int 4096)")

    rep_cdhash = rep.get("cdhash")
    if not isinstance(rep_cdhash, str) or not _HEX40_RE.fullmatch(rep_cdhash):
        raise SystemExit(
            f"ERROR: {compat_dir / 'report.json'} missing or invalid 40-hex cdhash: {rep_cdhash!r}"
        )

    rep_files = rep.get("files")
    if not isinstance(rep_files, dict) or dylib_rel not in rep_files:
        raise SystemExit(
            f"ERROR: {compat_dir / 'report.json'} missing files[{dylib_rel!r}] SHA-256 entry"
        )
    rep_sha = rep_files[dylib_rel]
    if not isinstance(rep_sha, str) or not _HEX64_RE.fullmatch(rep_sha):
        raise SystemExit(
            f"ERROR: {compat_dir / 'report.json'} invalid 64-hex sha256 for {dylib_rel!r}: {rep_sha!r}"
        )

    # 2. Single read_bytes() of non-symlink regular dylib -> zero TOCTOU across SHA-256, Mach-O/CDHash, and staging.
    raw_bytes = _read_regular_no_symlink(compat_dir, dylib_rel, f"{tag} {dylib_rel}")
    actual_sha = hashlib.sha256(raw_bytes).hexdigest()
    if actual_sha != rep_sha:
        raise SystemExit(
            f"ERROR: SHA-256 mismatch for {dylib_rel}: computed {actual_sha} != report {rep_sha}"
        )

    cdh, page_sz = inspect_compat_dylib_bytes(raw_bytes, f"{tag}:{dylib_rel}")
    if cdh.hex() != rep_cdhash:
        raise SystemExit(
            f"ERROR: CDHash mismatch for {dylib_rel}: computed {cdh.hex()} != report {rep_cdhash}"
        )

    print(f"[*] Staging {tag} {dylib_rel}: {len(raw_bytes)} B, cdhash={cdh.hex()}, page={page_sz}")
    entries = [e for e in parse_ngpuadd2(gpuaddon_path) if e[0] != dylib_rel]
    entries.append((dylib_rel, 0o755, len(raw_bytes), zlib.compress(raw_bytes, 9)))

    merged_addon = work_dir / f"kernel.macho.{tag}.gpuaddon"
    merged = _write_ngpuadd2(entries, merged_addon)
    print(f"[*] Merged {tag} into NGPUADD2 OK: {merged_addon} ({len(entries)} entries, {len(merged)} B)")

    existing = trustcache_existing_hashes(tc_path)
    if cdh in existing:
        print(f"[*] TrustCache already contains {tag} cdhash={cdh.hex()}; skipping duplicate module")
        return merged_addon, tc_path

    merged_tc = append_trustcache_module(tc_path, [cdh], work_dir, tag=tag)
    return merged_addon, merged_tc


def inject_ids_compat(
    gpuaddon_path: Path,
    tc_path: Path,
    ids_compat_dir: Path,
    work_dir: Path,
) -> tuple[Path, Path]:
    """Merge signed lib/libunixnu_ids_compat.dylib (identityservicesd P-256 fallback) into NGPUADD2 + TrustCache."""
    return inject_compat_dylib(
        gpuaddon_path,
        tc_path,
        ids_compat_dir,
        IDS_COMPAT_DYLIB_REL,
        work_dir,
        tag="idscompat",
        flag_name="--ids-compat-dir",
    )


def inject_airdrop_compat(
    gpuaddon_path: Path,
    tc_path: Path,
    airdrop_compat_dir: Path,
    work_dir: Path,
) -> tuple[Path, Path]:
    """Merge signed lib/libunixnu_airdrop_compat.dylib (rapportd same-Apple-ID AirDrop) into NGPUADD2 + TrustCache."""
    return inject_compat_dylib(
        gpuaddon_path,
        tc_path,
        airdrop_compat_dir,
        AIRDROP_COMPAT_DYLIB_REL,
        work_dir,
        tag="airdropcompat",
        flag_name="--airdrop-compat-dir",
    )


def build_runtime_job_plists() -> list[tuple[str, bytes]]:
    """Build the 3 UniXNU @ ae0b6c4f SIP-safe macOS 27.3 LaunchDaemon plists.

    On macOS 27.3, `Library/*` entries in NGPUADD2 are written directly into
    `/Library/...` on the Data volume by `native_gpu_addon_install()` before
    `launchd` starts (same mechanism as `org.unixnu.wifi.supplicant.plist`),
    so macOS `launchd` automatically loads `/Library/LaunchDaemons/*.plist`
    without modifying `System/Library/xpc/launchd.plist`.
    """
    spotlight_off_cmd = (
        "[ -f /private/var/db/.unixnu-spotlight-enable ] && exit 0\n"
        "for attempt in 1 2 3 4 5; do\n"
        "    /usr/bin/mdutil -a -i off >/dev/null 2>&1 && exit 0\n"
        "    /bin/sleep 2\n"
        "done\n"
        "exit 0"
    )
    securetoken_disable_cmd = (
        'DSCL="${UNIXNU_DSCL:-/usr/bin/dscl}"\n'
        'SLEEP="${UNIXNU_SLEEP:-/bin/sleep}"\n'
        'users=""\n'
        "for attempt in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15; do\n"
        '    users=$("$DSCL" . -list /Users UniqueID 2>/dev/null) && [ -n "$users" ] && break\n'
        '    "$SLEEP" 2\n'
        "done\n"
        '[ -n "$users" ] || exit 0\n'
        "printf '%s\\n' \"$users\" | while read -r user uid; do\n"
        '    case "$user" in ""|_*|root|daemon|nobody) continue ;; esac\n'
        '    case "$uid" in ""|*[!0-9]*) continue ;; esac\n'
        '    [ "$uid" -ge 500 ] 2>/dev/null || continue\n'
        '    auth=$("$DSCL" . -read "/Users/$user" AuthenticationAuthority 2>/dev/null) || continue\n'
        '    case "$auth" in\n'
        '        *";SecureToken;"*|*";OTI;"*) continue ;;\n'
        "    esac\n"
        "    if printf '%s\\n' \"$auth\" | /usr/bin/grep -qE ';DisabledTags;([^[:space:]]*;)?SecureToken(;|$|[[:space:]])'; then\n"
        "        continue\n"
        "    fi\n"
        '    "$DSCL" . -append "/Users/$user" AuthenticationAuthority ";DisabledTags;SecureToken" >/dev/null 2>&1 || true\n'
        "done\n"
        "exit 0"
    )
    powerlog_after_unlock_cmd = (
        "while :; do\n"
        '    /usr/bin/who 2>/dev/null | /usr/bin/grep -q " console" && break\n'
        "    /bin/sleep 2\n"
        "done\n"
        "for attempt in 1 2 3; do\n"
        "    /bin/sleep 3\n"
        "    pid=$(/usr/bin/pgrep -x PerfPowerServices)\n"
        '    if [ -n "$pid" ] && /usr/sbin/lsof -p "$pid" 2>/dev/null | '
        '/usr/bin/grep -q "CurrentPowerlog.PLSQL"; then\n'
        "        exit 0\n"
        "    fi\n"
        '    [ -n "$pid" ] && /bin/kill "$pid"\n'
        "    /bin/sleep 5\n"
        "done\n"
        "exit 0"
    )
    jobs = [
        (
            "Library/LaunchDaemons/org.unixnu.spotlight-off.plist",
            {
                "Label": "org.unixnu.spotlight-off",
                "RunAtLoad": True,
                "ProgramArguments": ["/bin/sh", "-c", spotlight_off_cmd],
            },
        ),
        (
            "Library/LaunchDaemons/org.unixnu.securetoken-disable.plist",
            {
                "Label": "org.unixnu.securetoken-disable",
                "RunAtLoad": True,
                "ProgramArguments": ["/bin/sh", "-c", securetoken_disable_cmd],
            },
        ),
        (
            "Library/LaunchDaemons/org.unixnu.powerlog-after-unlock.plist",
            {
                "Label": "org.unixnu.powerlog-after-unlock",
                "RunAtLoad": True,
                "ProgramArguments": ["/bin/sh", "-c", powerlog_after_unlock_cmd],
            },
        ),
    ]
    return [(rel, plistlib.dumps(payload, fmt=plistlib.FMT_XML)) for rel, payload in jobs]


def list_runtime_jobs_in_ngpuadd2(gpuaddon_path: Path) -> list[str]:
    """Return runtime LaunchDaemon plist paths actually present in the given NGPUADD2 archive."""
    present = {name for name, _, _, _ in parse_ngpuadd2(gpuaddon_path)}
    return [rel for rel in RUNTIME_JOB_PATHS if rel in present]


def strip_runtime_jobs(
    gpuaddon_path: Path,
    work_dir: Path,
) -> Path:
    """Strip any pre-existing UniXNU runtime LaunchDaemon plists from NGPUADD2 and rewrite the archive."""
    drop = set(RUNTIME_JOB_PATHS)
    entries = parse_ngpuadd2(gpuaddon_path)
    kept = [e for e in entries if e[0] not in drop]
    removed = [e[0] for e in entries if e[0] in drop]
    stripped_addon = work_dir / "kernel.macho.noruntimejobs.gpuaddon"
    merged = _write_ngpuadd2(kept, stripped_addon)
    if removed:
        print(
            f"[*] Stripped {len(removed)} runtime LaunchDaemons from NGPUADD2 OK: "
            f"{stripped_addon} (removed={removed}, {len(kept)} entries, {len(merged)} B)"
        )
    else:
        print(
            f"[*] No runtime LaunchDaemons present to strip in NGPUADD2: "
            f"{stripped_addon} ({len(kept)} entries, {len(merged)} B)"
        )
    return stripped_addon


def inject_runtime_jobs(
    gpuaddon_path: Path,
    work_dir: Path,
) -> tuple[Path, list[str]]:
    """Merge the 3 SIP-safe UniXNU macOS 27.3 LaunchDaemon plists into NGPUADD2."""
    plists = build_runtime_job_plists()
    dst_names = {rel for rel, _ in plists}
    entries = [e for e in parse_ngpuadd2(gpuaddon_path) if e[0] not in dst_names]
    for rel, raw_bytes in plists:
        entries.append((rel, 0o644, len(raw_bytes), zlib.compress(raw_bytes, 9)))
        print(f"[*] Staging runtime LaunchDaemon {rel}: {len(raw_bytes)} B")

    merged_addon = work_dir / "kernel.macho.runtimejobs.gpuaddon"
    merged = _write_ngpuadd2(entries, merged_addon)
    print(
        f"[*] Merged {len(plists)} runtime LaunchDaemons into NGPUADD2 OK: "
        f"{merged_addon} ({len(entries)} entries, {len(merged)} B)"
    )
    return merged_addon, [rel for rel, _ in plists]


def resolve_bootargs(root_partition: str, extra_args: list[str]) -> str:
    sys.path.insert(0, str(ROOT / "tools"))
    from baldur_bootargs import check_bootargs, load_bootargs  # type: ignore

    args = [
        f"baldur-root-partition={root_partition}" if a.startswith("baldur-root-partition=") else a
        for a in load_bootargs()
    ]
    for item in extra_args:
        if item.startswith("!"):
            drop_key = item[1:].split("=", 1)[0]
            args = [a for a in args if (a.split("=", 1)[0] if "=" in a else a) != drop_key]
            continue
        key = item.split("=", 1)[0] if "=" in item else item
        args = [a for a in args if (a.split("=", 1)[0] if "=" in a else a) != key]
        args.append(item)
    return check_bootargs(args, strict=not extra_args, require_storage=not extra_args)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stage-dir", type=Path, required=True,
                    help="Directory containing decrypted kernel.macho.lzma, .vroot, .trustcache, .gpuaddon, data.dbr, baldur.adt")
    ap.add_argument("--target", default="RELEASE", choices=["RELEASE", "DEBUG"])
    ap.add_argument("--root-partition", default="unixnu")
    ap.add_argument("--timeout", type=int, default=5)
    ap.add_argument("--payload-mib", type=int, default=80)
    ap.add_argument("--extra-args", default="")
    ap.add_argument("--gpu-fw-dir", type=Path, default=None,
                    help="Local directory containing required gen80200_{gmu.bin,sqe.fw,zap.mbn} (plus optional gen80200_aqe.fw) to inject into NGPUADD2; optional only if firmware is already embedded in incoming NGPUADD2")
    ap.add_argument("--allow-missing-zap", action="store_true",
                    help="Warn instead of failing if gen80200_zap.mbn is absent in --gpu-fw-dir")
    ap.add_argument("--bt-userland-dir", type=Path, default=None,
                    help="Directory containing QcaBluetooth userland (bin/bluetoothd, bin/BlueTool, lib/QcaBTType0.dylib)")
    ap.add_argument("--wifi-userland-dir", type=Path, default=None,
                    help="Directory containing Ath12kWifi supplicant userland (bin/unixnu-wpa_supplicant, etc/wifi/wpa_supplicant.conf, Library/LaunchDaemons/org.unixnu.wifi.supplicant.plist)")
    ap.add_argument("--absentd-dir", type=Path, default=None,
                    help="Directory containing signed bin/unixnu-absentd (+ report.json) for absent system daemons")
    ap.add_argument("--ids-compat-dir", type=Path, default=None,
                    help="Directory containing signed lib/libunixnu_ids_compat.dylib (+ report.json) for identityservicesd")
    ap.add_argument("--airdrop-compat-dir", type=Path, default=None,
                    help="Directory containing signed lib/libunixnu_airdrop_compat.dylib (+ report.json) for rapportd")
    ap.add_argument("--enable-runtime-jobs", action=argparse.BooleanOptionalAction, default=True,
                    help="Inject SIP-safe macOS 27.3 LaunchDaemons (spotlight-off, securetoken-disable, powerlog-after-unlock) into NGPUADD2 (default: enabled)")
    ap.add_argument("--audio-hal-dir", type=Path, default=None,
                    help="Directory containing signed Library/Audio/Plug-Ins/HAL/ShengAudio.driver (+ report.json)")
    ap.add_argument("--audio-fw-dir", type=Path, default=None,
                    help="Directory containing TB323FU aw882xx-34.txt and aw882xx-37.txt amplifier scripts")
    ap.add_argument("--nativemetal-dir", type=Path, default=None,
                    help="Directory containing standalone NativeMetal A840 NativeAdrenoMetal.bundle (+ bundle-receipt.json)")
    ap.add_argument("--turnipmetal-dir", type=Path, default=None,
                    help="Directory containing TurnipMetal A840 TurnipMetal.bundle (+ bundle-receipt.json)")
    ap.add_argument("--video-fw", type=Path, default=None,
                    help="Optional device-signed vpu40_2v.mbn to inject into NGPUADD2 at firmware/video/vpu40_2v.mbn")
    ap.add_argument("--video-service-dir", type=Path, default=None,
                    help="Directory containing signed Library/Video/Plug-Ins/BaldurVideoService.bundle (+ report.json); requires --video-fw unless --allow-video-service-without-fw is set")
    ap.add_argument("--allow-video-service-without-fw", action="store_true",
                    help="Explicitly allow staging BaldurVideoService.bundle without --video-fw (for diagnostic VPU bringup only; breaks software HEVC/AV1 fallback when baldur-video=0)")
    ap.add_argument("--ensure-adt-bluetooth", action="store_true",
                    help="Ensure /arm-io/bluetooth exists in baldur.adt (implied by --bt-userland-dir)")
    ap.add_argument("--ensure-adt-appleid", action="store_true",
                    help="Inject deterministic root serial/MLB, NVRAM MLB/ROM, static Wi-Fi MAC, no-effaceable-storage=1, vmm-present=0 into baldur.adt")
    ap.add_argument("--ensure-adt-16gb", action=argparse.BooleanOptionalAction, default=True,
                    help="Ensure full 16 GB DDR bank/dram-base/dram-size/outside-kept properties exist in baldur.adt (default: enabled)")
    ap.add_argument("--wifi-mac", default="fa:d4:2b:db:d1:91",
                    help="Static /chosen/mac-address-wifi0 & NVRAM ROM address used with --ensure-adt-appleid")
    ap.add_argument("--stock-boot", type=Path, default=DEFAULT_STOCK_BOOT)
    ap.add_argument("--out", type=Path, default=ROOT / "out" / "uefi" / "tb323fu-macos27-m3-boot_a.img")
    args = ap.parse_args()
    if args.video_service_dir is not None and args.video_fw is None and not args.allow_video_service_without_fw:
        raise SystemExit(
            "ERROR: --video-service-dir requires --video-fw (staging BaldurVideoService.bundle "
            "without vpu40_2v.mbn breaks Safari/Bilibili software HEVC/AV1 fallback when baldur-video=0; "
            "pass --allow-video-service-without-fw only for VPU diagnostics)"
        )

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

    work_dir = ROOT / "out" / "m3-work"
    stage_dir = work_dir / "_m3_stage"
    shutil.rmtree(stage_dir, ignore_errors=True)
    stage_dir.mkdir(parents=True, exist_ok=True)

    kernel_in = ensure_edk2_lzma_header(required["kernel"], work_dir)
    adt_in = ensure_adt_aapl_phandle(required["adt"], work_dir)
    if args.ensure_adt_bluetooth or args.bt_userland_dir is not None:
        adt_in = ensure_adt_bluetooth_node(adt_in, work_dir)
    if args.ensure_adt_appleid:
        adt_in = ensure_adt_appleid_props(adt_in, work_dir, wifi_mac_str=args.wifi_mac)
    if args.ensure_adt_16gb:
        adt_in = ensure_adt_memory_16gb(adt_in, work_dir, kernel_path=kernel_in)
    gpuaddon_in = (
        inject_gpu_firmware(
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
        gpuaddon_in, trustcache_in = inject_bt_userland(
            gpuaddon_in,
            trustcache_in,
            args.bt_userland_dir.resolve(),
            work_dir,
        )
    if args.wifi_userland_dir is not None:
        gpuaddon_in, trustcache_in = inject_wifi_userland(
            gpuaddon_in,
            trustcache_in,
            args.wifi_userland_dir.resolve(),
            work_dir,
        )
    if args.absentd_dir is not None:
        gpuaddon_in, trustcache_in = inject_absentd(
            gpuaddon_in,
            trustcache_in,
            args.absentd_dir.resolve(),
            work_dir,
        )
    if args.ids_compat_dir is not None:
        gpuaddon_in, trustcache_in = inject_ids_compat(
            gpuaddon_in,
            trustcache_in,
            args.ids_compat_dir,
            work_dir,
        )
    if args.airdrop_compat_dir is not None:
        gpuaddon_in, trustcache_in = inject_airdrop_compat(
            gpuaddon_in,
            trustcache_in,
            args.airdrop_compat_dir,
            work_dir,
        )
    if args.enable_runtime_jobs:
        gpuaddon_in, _ = inject_runtime_jobs(gpuaddon_in, work_dir)
    else:
        gpuaddon_in = strip_runtime_jobs(gpuaddon_in, work_dir)
    if args.audio_hal_dir is not None:
        gpuaddon_in, trustcache_in = inject_audio_hal(
            gpuaddon_in,
            trustcache_in,
            args.audio_hal_dir.resolve(),
            work_dir,
        )
    if args.audio_fw_dir is not None:
        gpuaddon_in = inject_audio_amp_scripts(
            gpuaddon_in,
            args.audio_fw_dir.resolve(),
            work_dir,
        )
    if args.nativemetal_dir is not None and args.turnipmetal_dir is not None:
        raise SystemExit("ERROR: --nativemetal-dir and --turnipmetal-dir are mutually exclusive")
    if args.nativemetal_dir is not None:
        gpuaddon_in, trustcache_in = inject_nativemetal_bundle(
            gpuaddon_in,
            trustcache_in,
            args.nativemetal_dir.resolve(),
            work_dir,
        )
    if args.turnipmetal_dir is not None:
        gpuaddon_in, trustcache_in = inject_turnipmetal_bundle(
            gpuaddon_in,
            trustcache_in,
            args.turnipmetal_dir.resolve(),
            work_dir,
        )
    if args.video_fw is not None:
        gpuaddon_in = inject_video_firmware(
            gpuaddon_in,
            args.video_fw.resolve(),
            work_dir,
        )
    if args.video_service_dir is not None:
        gpuaddon_in, trustcache_in = inject_video_service(
            gpuaddon_in,
            trustcache_in,
            args.video_service_dir.resolve(),
            work_dir,
        )

    # Fail closed on incomplete TurnipMetal boot images (missing bundle, publish, GMU/SQE
    # firmware, or matching TrustCache entries). Skipping --gpu-fw-dir is allowed ONLY when
    # the required firmware is already embedded in the incoming NGPUADD2.
    turnipmetal_verification: dict | None = None
    if args.turnipmetal_dir is not None or ngpuadd2_has_turnipmetal(gpuaddon_in):
        turnipmetal_verification = verify_final_turnipmetal_boot_payload(
            gpuaddon_in,
            trustcache_in,
            allow_missing_zap=args.allow_missing_zap,
        )

    boot_args = resolve_bootargs(args.root_partition, args.extra_args.split() if args.extra_args.strip() else [])
    install_max_len = len(f"{boot_args} data-reset=1".encode("ascii"))
    if install_max_len > 1000:
        raise SystemExit(
            f"FATAL: M3 install boot-args exceed 1000 B budget ({install_max_len} B > 1000 B): {boot_args}"
        )
    print(f"[*] M3 boot-args ({len(boot_args)} B, install max {install_max_len} B): {boot_args}")

    toml_lines = [
        "version = 1",
        "[boot]",
        f"timeout = {args.timeout}",
        'default = "xnu"',
        "[ui]",
        'title = "Y700 Gen 5 (baldur) macOS 27.3"',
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
    (stage_dir / "unixnu.toml").write_text("\n".join(toml_lines), encoding="utf-8")

    staged_files = [
        (kernel_in, "kernel.macho"),
        (adt_in, "kernel.macho.adt"),
        (required["vroot"], "kernel.macho.vroot"),
        (trustcache_in, "kernel.macho.trustcache"),
        (gpuaddon_in, "kernel.macho.gpuaddon"),
        (required["data_dbr"], "scratch-data.img"),
    ]
    total_bytes = 0
    file_sizes: dict[str, int] = {}
    print("[*] Stage-2 FAT32 payload budget breakdown (6 files):")
    for src, dst_name in staged_files:
        shutil.copy2(src, stage_dir / dst_name)
        sz = src.stat().st_size
        total_bytes += sz
        file_sizes[dst_name] = sz
        print(f"    stage {dst_name:24s} {sz:11,d} B ({sz / (1 << 20):6.2f} MiB)")

    safe_net_bytes = FAT32_SAFE_NET_MIB * (1 << 20)
    raw_ceiling_bytes = FAT32_RAW_CEILING_MIB * (1 << 20)
    needed_mib = int(math.ceil(total_bytes / (1 << 20))) + FAT32_OVERHEAD_MIB
    payload_mib = max(36, args.payload_mib, needed_mib)
    net_headroom = safe_net_bytes - total_bytes
    print(
        f"    TOTAL net bytes:             {total_bytes:11,d} B ({total_bytes / (1 << 20):6.2f} MiB) | "
        f"FAT32 overhead: +{FAT32_OVERHEAD_MIB} MiB -> needed={needed_mib} MiB, alloc={payload_mib} MiB "
        f"(ceiling={FAT32_RAW_CEILING_MIB} MiB / net safe={FAT32_SAFE_NET_MIB} MiB, "
        f"net headroom={net_headroom:+,d} B)"
    )
    if total_bytes > safe_net_bytes or needed_mib > FAT32_RAW_CEILING_MIB or payload_mib > FAT32_RAW_CEILING_MIB:
        raise SystemExit(
            f"ERROR: Stage-2 payload exceeds {FAT32_RAW_CEILING_MIB} MiB safe raw FAT32 ceiling "
            f"(net={total_bytes:,d} B > {safe_net_bytes:,d} B safe net, needed={needed_mib} MiB, "
            f"payload_mib={payload_mib} MiB)"
        )

    fat_path = work_dir / "baldur-m3-payload.fat32"
    with fat_path.open("wb") as f:
        f.truncate(payload_mib * 1024 * 1024)

    try:
        if shutil.which("mformat") and shutil.which("mmd") and shutil.which("mcopy"):
            run(["mformat", "-F", "-i", str(fat_path), "-v", "BALDUR", "::"])
            run(["mmd", "-i", str(fat_path), "::/EFI"])
            run(["mmd", "-i", str(fat_path), "::/EFI/UniXNU"])
            run(["mmd", "-i", str(fat_path), "::/EFI/UniXNU/Payloads"])
            run(["mcopy", "-i", str(fat_path), str(stage_dir / "unixnu.toml"), "::/EFI/UniXNU/unixnu.toml"])
            for _, dst_name in staged_files:
                run(["mcopy", "-i", str(fat_path), str(stage_dir / dst_name), f"::/EFI/UniXNU/Payloads/{dst_name}"])
        else:
            fat_rel = fat_path.resolve().relative_to(ROOT.resolve())
            stg_rel = stage_dir.resolve().relative_to(ROOT.resolve())
            copies = "\n".join(
                f"mcopy -i /work/{fat_rel} /work/{stg_rel}/{dst_name} ::/EFI/UniXNU/Payloads/{dst_name}"
                for _, dst_name in staged_files
            )
            docker_run(
                "set -euo pipefail\n"
                f"mformat -F -i /work/{fat_rel} -v BALDUR ::\n"
                f"mmd -i /work/{fat_rel} ::/EFI\n"
                f"mmd -i /work/{fat_rel} ::/EFI/UniXNU\n"
                f"mmd -i /work/{fat_rel} ::/EFI/UniXNU/Payloads\n"
                f"mcopy -i /work/{fat_rel} /work/{stg_rel}/unixnu.toml ::/EFI/UniXNU/unixnu.toml\n"
                f"{copies}\n"
                f"mdir -i /work/{fat_rel} ::/EFI/UniXNU ::/EFI/UniXNU/Payloads\n"
            )
    finally:
        shutil.rmtree(stage_dir, ignore_errors=True)

    run([
        sys.executable, str(PACK_PHASE2),
        "--target", args.target,
        "--payload", str(fat_path),
        "--stock-boot", str(args.stock_boot),
        "--out", str(args.out),
    ])

    actual_runtime_jobs = list_runtime_jobs_in_ngpuadd2(gpuaddon_in)

    report = {
        "boot_img": str(args.out),
        "boot_img_sha256": sha256_file(args.out),
        "payload_mib": payload_mib,
        "payload_breakdown": {
            "files_bytes": file_sizes,
            "net_bytes": total_bytes,
            "fat32_overhead_mib": FAT32_OVERHEAD_MIB,
            "needed_mib": needed_mib,
            "safe_net_ceiling_bytes": safe_net_bytes,
            "raw_fat32_ceiling_bytes": raw_ceiling_bytes,
            "net_headroom_bytes": net_headroom,
        },
        "turnipmetal_verified": turnipmetal_verification,
        "runtime_jobs": actual_runtime_jobs,
        "root_partition": args.root_partition,
        "boot_args": boot_args,
    }
    args.out.with_suffix(".json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"[+] M3 Stage-2 boot_a OK: {args.out} (sha256={report['boot_img_sha256']})")


if __name__ == "__main__":
    main()
