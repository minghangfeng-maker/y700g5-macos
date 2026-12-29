#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""End-to-end Stage 2 macOS 27.3 (26C5035r) M3 release builder for baldur (TB323FU / SM8850P).

Builds on a macOS 26 host (Xcode 26.6 + LLVM), from the pinned UniXNU checkout
at .work/UniXNU (and pinned yzddmr6/TurnipMetal at .work/TurnipMetal for the
default turnipmetal backend):
  1. configure + fetch the macOS 27.3 IPSW windows: OS, SystemOS, App and the
     Static/System/App TrustCaches + KernelCache components;
  2. generate the owner RSA-3072 policy key and sign the OS / SystemOS / App
     verified-root policies (vroot hash tables);
  3. build and prelink the 4 KiB arm64e baldur kernel with BALDUR_POLICY_DIR,
     producing kernel.macho.lzma and the root-policies vroot bundle;
  4. build apfs_boot_util + the selected Metal userspace bundle (default:
     scripts/build-baldur-turnip-metal.py -> 4K-signed TurnipMetal.bundle; or
     legacy adreno / nativemetal / soft), validate TurnipMetal with the shared
     validator, and pack kernel.macho.gpuaddon (NGPUADD2);
  5. build the writable APFS data.dbr seed with make-macos-data-seed.py
     (--skip-setup --auto-login) and stage the selected Metal bundle (plus
     reduceTransparency managed prefs in soft mode) into data.dbr, using
     backend- and digest-keyed cache metadata so stale bundles are never reused;
  6. build the owner TrustCache bundle (validated owner CDHashes + Apple Static,
     Cryptex1,SystemTrustCache, and Cryptex1,AppTrustCache);
  7. optionally stream userdata-root.img (SHNGROOT v2: OS + SystemOS + App +
     {OS,SystemOS,App}.vroot) directly from the verified raw windows;
  8. write the Mac17,11 Stage-2 ADT (baldur.adt) with phandle -> AAPL,phandle.

Only age-encrypted artifacts leave the runner; no plaintext Apple binary is ever uploaded.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import os
import plistlib
import shutil
import struct
import subprocess
import sys
import tempfile
import uuid
import zlib
from pathlib import Path

try:  # Python 3.11+
    import tomllib
except ModuleNotFoundError:  # pragma: no cover
    import tomli as tomllib  # type: ignore

ROOT = Path(__file__).resolve().parents[1]
LOCK = json.loads((ROOT / "upstream.lock.json").read_text())
WORK_UX = ROOT / ".work/UniXNU"
DATA_VOLUME_UUID = "B323F000-8850-4D27-9A01-26C5035F0001"
LC_CODE_SIGNATURE = 0x1D
MIB = 1 << 20
FAT32_SAFE_NET_BYTES = 88 * MIB
FAT32_RAW_CEILING_MIB = 91
_TURNIPMETAL_MOD = None


def _load_turnipmetal_module():
    global _TURNIPMETAL_MOD
    if _TURNIPMETAL_MOD is None:
        mod_path = ROOT / "scripts/build-baldur-turnip-metal.py"
        spec = importlib.util.spec_from_file_location("baldur_turnip_metal", mod_path)
        if spec is None or spec.loader is None:
            raise SystemExit(f"Unable to load shared TurnipMetal validator from {mod_path}")
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        _TURNIPMETAL_MOD = mod
    return _TURNIPMETAL_MOD


def compute_bundle_digest(
    gpu_backend: str,
    metal_bundle: Path,
    *,
    receipt_sha256: str | None = None,
) -> str:
    """Deterministic digest of the staged GPU backend + bundle contents for data.dbr cache hygiene."""
    h = hashlib.sha256()
    h.update(f"backend={gpu_backend}\nbundle={metal_bundle.name}\n".encode("utf-8"))
    if receipt_sha256:
        h.update(f"receipt={receipt_sha256}\n".encode("utf-8"))
    for cur_root, dirs, files in os.walk(metal_bundle, followlinks=False):
        dirs.sort()
        files.sort()
        cur_path = Path(cur_root)
        for fname in files:
            fp = cur_path / fname
            if fp.is_symlink():
                raise SystemExit(f"Forbidden symlink inside Metal bundle: {fp}")
            rel = fp.relative_to(metal_bundle).as_posix()
            h.update(f"{rel}:{sha256_file(fp)}\n".encode("utf-8"))
    return h.hexdigest()


def run(cmd: list[str], *, cwd: Path | None = None, env: dict[str, str] | None = None,
        input_bytes: bytes | None = None) -> None:
    print("+", " ".join(str(c) for c in cmd), flush=True)
    subprocess.run([str(c) for c in cmd], cwd=cwd, env=env, input=input_bytes, check=True)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(4 * 1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def macho_cdhash(path: Path) -> bytes | None:
    """20-byte truncated SHA-256 CodeDirectory hash of a signed thin arm64e Mach-O."""
    data = path.read_bytes()
    if len(data) < 32 or data[:4] != b"\xcf\xfa\xed\xfe":
        return None
    (ncmds,) = struct.unpack_from("<I", data, 16)
    at = 32
    for _ in range(ncmds):
        cmd, size = struct.unpack_from("<II", data, at)
        if cmd == LC_CODE_SIGNATURE:
            off, length = struct.unpack_from("<II", data, at + 8)
            blob = data[off : off + length]
            magic, _, count = struct.unpack_from(">III", blob, 0)
            if magic != 0xFADE0CC0:
                raise SystemExit(f"{path}: missing embedded code signature")
            for i in range(count):
                _, start = struct.unpack_from(">II", blob, 12 + 8 * i)
                cd_magic, cd_len = struct.unpack_from(">II", blob, start)
                if cd_magic == 0xFADE0C02 and blob[start + 37] == 2:
                    return hashlib.sha256(blob[start : start + cd_len]).digest()[:20]
            raise SystemExit(f"{path}: no SHA-256 CodeDirectory")
        at += size
    raise SystemExit(f"{path}: Mach-O is not signed")


def valid_trustcache_bundle(data: bytes) -> bool:
    """Exact mirror of DarwinBoot ValidTrustCaches() structural validation."""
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


def build_trustcache_bundle(owner_hashes: list[bytes], apple_modules: list[bytes], out_path: Path) -> None:
    unique_hashes = sorted(set(owner_hashes))
    if not unique_hashes:
        raise SystemExit("Refusing to build empty owner trustcache module")
    ident = uuid.uuid5(uuid.NAMESPACE_URL, "org.baldur.unixnu.macos27:" + "".join(h.hex() for h in unique_hashes))
    own_mod = struct.pack("<I16sI", 2, ident.bytes, len(unique_hashes)) + b"".join(
        h + bytes([2, 0, 0, 0]) for h in unique_hashes
    )
    modules = [own_mod, *apple_modules]
    offsets: list[int] = []
    cursor = 4 + 4 * len(modules)
    for mod in modules:
        if len(mod) < 24 or struct.unpack_from("<I", mod, 0)[0] != 2:
            raise SystemExit("Invalid version-2 trustcache module")
        offsets.append(cursor)
        cursor += len(mod)
    blob = struct.pack(f"<{len(modules) + 1}I", len(modules), *offsets) + b"".join(modules)
    if not valid_trustcache_bundle(blob):
        raise SystemExit("Generated trustcache bundle failed DarwinBoot ValidTrustCaches check")
    out_path.write_bytes(blob)
    print(f"TrustCache OK: {out_path} ({len(blob)} bytes, {len(modules)} modules, {len(unique_hashes)} owner CDHashes)")


def pad8(data: bytes) -> bytes:
    return data + bytes(-len(data) % 8)


def build_apfs_boot_shim(work_dir: Path) -> Path:
    work_dir.mkdir(parents=True, exist_ok=True)
    shim_src = WORK_UX / "scripts/macos-boot-shims/apfs_boot_util.c"
    if not shim_src.is_file():
        raise SystemExit(f"Missing upstream apfs_boot_util.c at {shim_src}")
    out_exe = work_dir / "apfs_boot_util"
    sdk = subprocess.check_output(["xcrun", "--sdk", "macosx", "--show-sdk-path"], text=True).strip()
    run([
        "xcrun", "--sdk", "macosx", "clang",
        "-target", "arm64e-apple-macos27.0",
        "-isysroot", sdk,
        "-O2", "-Wall", "-Werror",
        str(shim_src), "-o", str(out_exe),
    ])
    run([
        "codesign", "--force", "--sign", "-", "--pagesize", "4096",
        "--identifier", "org.unixnu.apfs_boot_util", str(out_exe),
    ])
    return out_exe


def build_gpu_addon(
    metal_bundle: Path,
    apfs_shim: Path,
    out_path: Path,
    *,
    gpu_backend: str = "turnipmetal",
    validated_rel_files: list[str] | None = None,
) -> None:
    """Pack bootshim/apfs_boot_util + GPUBundles/<MetalBundle> into NGPUADD2."""
    bundle_name = metal_bundle.name
    bundle_stem = metal_bundle.stem
    if not (metal_bundle / f"Contents/MacOS/{bundle_stem}").is_file():
        raise SystemExit(f"{bundle_name} has no Contents/MacOS/{bundle_stem}: {metal_bundle}")
    vk_dylib = metal_bundle / "Contents/MacOS/libvulkan_freedreno.dylib"
    if gpu_backend == "adreno" and bundle_stem == "NativeAdrenoMetal" and not vk_dylib.is_file():
        raise SystemExit(f"{bundle_name} has no Contents/MacOS/libvulkan_freedreno.dylib: {metal_bundle}")
    if gpu_backend in ("nativemetal", "turnipmetal") and vk_dylib.exists():
        raise SystemExit(f"{bundle_name} must not contain libvulkan_freedreno.dylib in {gpu_backend} mode")
    if gpu_backend == "turnipmetal":
        for req in (
            "Contents/Info.plist",
            "Contents/MacOS/TurnipMetal",
            "Contents/Resources/libAdrenoCompiler.dylib",
            "Contents/Resources/compiler.identity",
            "Contents/_CodeSignature/CodeResources",
        ):
            if not (metal_bundle / req).is_file():
                raise SystemExit(f"{bundle_name} missing required file {req}: {metal_bundle}")
    entries: list[tuple[str, int, bytes]] = [
        ("bootshim/apfs_boot_util", 0o755, apfs_shim.read_bytes()),
    ]
    if validated_rel_files is not None:
        rel_list = sorted(validated_rel_files)
    else:
        rel_list = []
        for cur_root, dirs, files in os.walk(metal_bundle, followlinks=False):
            dirs.sort()
            files.sort()
            cur_path = Path(cur_root)
            for dname in dirs:
                if (cur_path / dname).is_symlink():
                    raise SystemExit(f"Forbidden symlink dir in {bundle_name}: {(cur_path / dname).relative_to(metal_bundle)}")
            for fname in files:
                fp = cur_path / fname
                if fp.is_symlink():
                    raise SystemExit(f"Forbidden symlink file in {bundle_name}: {fp.relative_to(metal_bundle)}")
                if fp.is_file():
                    rel_list.append(fp.relative_to(metal_bundle).as_posix())
        rel_list.sort()
    for rel in rel_list:
        path = metal_bundle / rel
        is_exec = path.parent.name == "MacOS" or path.suffix == ".dylib"
        mode = 0o755 if is_exec else 0o644
        entries.append((f"GPUBundles/{bundle_name}/{rel}", mode, path.read_bytes()))
    entries.append((f"GPUBundles/{bundle_stem}.publish", 0o644, b"1\n"))

    body = bytearray()
    for name, mode, data in entries:
        encoded = name.encode("utf-8") + b"\x00"
        if len(encoded) > 160 or ".." in name.split("/") or name.startswith("/"):
            raise SystemExit(f"Invalid NGPUADD2 path: {name}")
        packed = zlib.compress(data, 9)
        body += struct.pack("<IIQQ", len(encoded), mode, len(data), len(packed)) + pad8(encoded) + pad8(packed)
    blob = b"NGPUADD2" + struct.pack("<IIQ", len(entries), 0, 24 + len(body)) + bytes(body)
    out_path.write_bytes(blob)
    print(f"NGPUADD2 addon OK ({bundle_name}): {out_path} ({len(entries)} files, {len(blob)} bytes)")


def find_data_volume_dev(whole_disk: str) -> str:
    listing = plistlib.loads(subprocess.check_output(["diskutil", "apfs", "list", "-plist"]))
    for container in listing.get("Containers", []):
        stores = [s.get("DeviceIdentifier") for s in container.get("PhysicalStores", [])]
        if whole_disk in stores or container.get("ContainerReference") == whole_disk:
            vols = container.get("Volumes", [])
            for vol in vols:
                if vol.get("Name") == "Data":
                    return vol["DeviceIdentifier"]
            if vols:
                return vols[0]["DeviceIdentifier"]
    raise SystemExit(f"No APFS volume found on {whole_disk}")


def stage_metal_into_seed(
    seed_in: Path,
    seed_out: Path,
    metal_bundle: Path,
    *,
    gpu_backend: str,
) -> None:
    """Stage Metal GPU bundle (and reduceTransparency prefs for SoftMetal) into DBRDISK1 data.dbr."""
    sys.path.insert(0, str(WORK_UX / "drivers/DarwinBoot/Test"))
    import packed_ramdisk  # type: ignore

    bundle_name = metal_bundle.name
    bundle_stem = metal_bundle.stem
    logical, extents = packed_ramdisk.regions(seed_in.read_bytes())
    with tempfile.TemporaryDirectory(prefix="baldur-seed-") as tmp_s:
        tmp = Path(tmp_s)
        raw = tmp / "seed.raw"
        with raw.open("wb") as f:
            f.truncate(logical)
            for offset, data in extents:
                f.seek(offset)
                f.write(data)
        attached = plistlib.loads(subprocess.check_output([
            "hdiutil", "attach", "-imagekey", "diskimage-class=CRawDiskImage",
            "-nomount", "-nobrowse", "-plist", str(raw),
        ]))
        disks = [e["dev-entry"] for e in attached["system-entities"]]
        whole = min(disks, key=len).removeprefix("/dev/")
        mnt = tmp / "mnt"
        mnt.mkdir()
        try:
            vol = find_data_volume_dev(whole)
            run(["sudo", "-n", "diskutil", "mount", "-mountPoint", str(mnt), vol])
            run(["sudo", "-n", "diskutil", "enableOwnership", vol])
            try:
                gpu_bundles = mnt / "Library/GPUBundles"
                dst_bundle = gpu_bundles / bundle_name
                run(["sudo", "-n", "mkdir", "-p", str(gpu_bundles)])
                run(["sudo", "-n", "rm", "-rf",
                     str(gpu_bundles / "NativeSoftMetal.bundle"),
                     str(gpu_bundles / "NativeAdrenoMetal.bundle"),
                     str(gpu_bundles / "TurnipMetal.bundle")])
                run(["sudo", "-n", "cp", "-R", str(metal_bundle), str(dst_bundle)])
                run(["sudo", "-n", "xattr", "-cr", str(dst_bundle)])
                run(["sudo", "-n", "chown", "-R", "0:0", str(dst_bundle)])
                run(["sudo", "-n", "chmod", "-R", "go-w,a+rX", str(dst_bundle)])
                run(["sudo", "-n", "chmod", "755", str(dst_bundle / "Contents/MacOS" / bundle_stem)])
                for dylib_rel in (
                    "Contents/MacOS/libvulkan_freedreno.dylib",
                    "Contents/Resources/libAdrenoCompiler.dylib",
                ):
                    dylib_path = dst_bundle / dylib_rel
                    if dylib_path.is_file():
                        run(["sudo", "-n", "chmod", "755", str(dylib_path)])

                if gpu_backend == "soft":
                    # Prevent Core Animation backdrop assert on software Metal across
                    # root (loginwindow), _windowserver (UID 88), and admin (UID 501).
                    rt_plist = tmp / "com.apple.universalaccess.plist"
                    rt_plist.write_bytes(plistlib.dumps({"reduceTransparency": True}, fmt=plistlib.FMT_XML))
                    ax_plist = tmp / "com.apple.Accessibility.plist"
                    ax_plist.write_bytes(plistlib.dumps({"ReduceTransparency": True}, fmt=plistlib.FMT_XML))
                    pref_targets = (
                        ("Library/Managed Preferences", "0:0"),
                        ("Library/Managed Preferences/admin", "0:0"),
                        ("Library/Managed Preferences/_windowserver", "0:0"),
                        ("Library/Preferences", "0:0"),
                        ("private/var/root/Library/Preferences", "0:0"),
                        ("Users/admin/Library/Preferences", "501:20"),
                    )
                    for rel_dir, owner in pref_targets:
                        target_dir = mnt / rel_dir
                        run(["sudo", "-n", "mkdir", "-p", str(target_dir)])
                        for src_p in (rt_plist, ax_plist):
                            dst_plist = target_dir / src_p.name
                            run(["sudo", "-n", "cp", str(src_p), str(dst_plist)])
                            run(["sudo", "-n", "xattr", "-c", str(dst_plist)])
                            run(["sudo", "-n", "chown", owner, str(dst_plist)])
                            run(["sudo", "-n", "chmod", "644", str(dst_plist)])
            finally:
                run(["sudo", "-n", "diskutil", "unmount", str(mnt)])
        finally:
            run(["hdiutil", "detach", "/dev/" + whole])

        if seed_out.exists():
            seed_out.unlink()
        meta = packed_ramdisk.pack(raw, seed_out)
        print(f"Staged {bundle_name} into data.dbr OK ({meta['encoded_bytes']} B packed)")


def patch_adt_aapl_phandle(adt_bytes: bytes) -> tuple[bytes, int]:
    """Rename interrupt-controller `phandle` -> `AAPL,phandle` for XNU IOKit."""
    data = bytearray(adt_bytes)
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
        raise SystemExit(f"Malformed ADT: walked {end} != {len(data)}")
    return bytes(data), changed


def build_shngroot_v2(
    out_img: Path,
    raw_images: dict[str, Path],
    objects: list[tuple[str, Path]],
    capacity_bytes: int,
) -> Path:
    """Stream SHNGROOT v2 userdata-root.img directly from verified raw APFS windows + vroot tables."""
    order = [name for name in ("OS", "SystemOS", "App") if name in raw_images]
    layout: list[tuple[str, int, int, Path]] = []
    cursor = MIB
    for name in order:
        p = raw_images[name]
        size = p.stat().st_size
        layout.append((name, cursor, size, p))
        cursor += ((size + MIB - 1) // MIB) * MIB
    obj_layout: list[tuple[str, int, int, Path]] = []
    for name, p in objects:
        size = p.stat().st_size
        obj_layout.append((name, cursor, size, p))
        cursor += ((size + MIB - 1) // MIB) * MIB
    total = cursor
    if total > capacity_bytes:
        raise SystemExit(f"SHNGROOT image {total} B exceeds partition capacity {capacity_bytes} B")
    print(f"Building SHNGROOT v2 {out_img} ({total / (1 << 30):.2f} GiB)...", flush=True)

    win_entries: list[tuple[str, int, int, bytes]] = []
    obj_entries: list[tuple[str, int, int, bytes]] = []
    with out_img.open("wb") as target:
        target.truncate(total)
        for name, offset, size, src in layout:
            h = hashlib.sha256()
            target.seek(offset)
            done = 0
            with src.open("rb") as sf:
                for chunk in iter(lambda: sf.read(8 * MIB), b""):
                    h.update(chunk)
                    target.write(chunk)
                    done += len(chunk)
            if done != size:
                raise SystemExit(f"Short read from {src}: {done} != {size}")
            win_entries.append((name, offset, size, h.digest()))
            print(f"  window {name}: {size} B @ {offset:#x} sha256={h.hexdigest()[:16]}...", flush=True)
            src.unlink(missing_ok=True)
        for name, offset, size, src in obj_layout:
            data = src.read_bytes()
            if len(data) != size:
                raise SystemExit(f"Short read from {src}: {len(data)} != {size}")
            target.seek(offset)
            target.write(data)
            d = hashlib.sha256(data).digest()
            obj_entries.append((name, offset, size, d))
            print(f"  object {name}: {size} B @ {offset:#x} sha256={d.hex()[:16]}...", flush=True)
        header = bytearray(4096)
        header[0:8] = b"SHNGROOT"
        struct.pack_into("<IIQ", header, 8, 2, len(win_entries) + len(obj_entries), total)
        rows = [(e, 512, 1) for e in win_entries] + [(e, 4096, 3) for e in obj_entries]
        for idx, ((name, offset, size, digest), block_sz, flags) in enumerate(rows):
            struct.pack_into("<32sQQII32s40s", header, 24 + 128 * idx,
                             name.encode("utf-8"), offset, size, block_sz, flags, digest, bytes(40))
        header[4064:4096] = hashlib.sha256(bytes(header[:4064])).digest()
        target.seek(0)
        target.write(header)
    return out_img


def find_vroot_bundle(tree: Path) -> Path:
    candidates = [
        tree / "build/baldur-source-storage/root-policies.bin",
        tree / "build/baldur-source-storage/root_policies.bin",
    ]
    for p in candidates:
        if p.is_file():
            return p
    matches = sorted(tree.glob("build/*/root-policies.bin"))
    if matches:
        return matches[0]
    raise SystemExit(f"root-policies.bin vroot bundle not found under {tree / 'build'}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root-partition", default="unixnu")
    parser.add_argument("--data-gib", type=int, default=None)
    parser.add_argument(
        "--gpu-backend",
        choices=("turnipmetal", "adreno", "nativemetal", "soft"),
        default="turnipmetal",
        help="GPU userspace Metal bundle backend (default: turnipmetal)",
    )
    parser.add_argument("--turnipmetal-dir", type=Path, default=None,
                        help="Prebuilt directory containing TurnipMetal.bundle (+ bundle-receipt.json) for --gpu-backend turnipmetal")
    parser.add_argument("--build-root-image", action="store_true")
    parser.add_argument("--data-dbr-cache", type=Path, default=None)
    parser.add_argument("--out", type=Path, default=ROOT / "out/release")
    parser.add_argument("--jobs", type=int, default=4)
    args = parser.parse_args()

    chip_id = os.environ.get("UNIXNU_UNIQUE_CHIP_ID", "").strip()
    if len(chip_id) != 16 or any(c not in "0123456789abcdefABCDEF" for c in chip_id) or chip_id == "0" * 16:
        raise SystemExit("UNIXNU_UNIQUE_CHIP_ID must be a nonzero 16-hex-char string")
    lab_pw = os.environ.get("UNIXNU_LAB_PASSWORD") or "unixnu"
    board = tomllib.loads((ROOT / "board.toml").read_text(encoding="utf-8"))
    os_profile = LOCK["os_profile"]
    defconfig = board["kernel"]["defconfig"]
    ud_spec = board["userdata"]
    data_gib = args.data_gib if args.data_gib is not None else int(ud_spec["data_gib"])
    part_capacity = (int(ud_spec["last_lba"]) - int(ud_spec["first_lba"]) + 1) * int(ud_spec.get("lba_bytes", 4096))
    out_dir = args.out.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    if not (WORK_UX / "unixnu").is_file():
        raise SystemExit(f"Missing pinned UniXNU checkout at {WORK_UX}")

    # 1. Configure, fetch and extract the macOS 27.3 IPSW inputs.
    run(["./unixnu", "defconfig", defconfig, "-D", str(ROOT), "--os", os_profile], cwd=WORK_UX)
    run(["./unixnu", "fetch", "-D", str(ROOT), "--os", os_profile], cwd=WORK_UX)

    sys.path.insert(0, str(WORK_UX / "scripts"))
    from unixnu import devicetree as ux_dt  # type: ignore
    from unixnu import ipsw as ux_ipsw  # type: ignore
    from unixnu.cli import parser as ux_parser  # type: ignore
    from unixnu.config import Context  # type: ignore
    from unixnu.ipsw import Ipsw, im4p_payload  # type: ignore
    from unixnu.userdata import disk_blocks, image_size  # type: ignore

    ctx_args = ux_parser().parse_args([
        "build", "userdata", "-D", str(ROOT), "--os", os_profile, "-j", str(args.jobs),
    ])
    ctx = Context(ctx_args)
    ctx.tree.mkdir(parents=True, exist_ok=True)
    source = Ipsw(ctx)
    root_meta = ctx.board["root"]
    windows = ctx.board["userdata"]["windows"]

    raw_images: dict[str, Path] = {}
    for win in windows:
        wname = win["name"]
        comp = win["component"]
        raw_path = source.cache / f"{wname}.raw.dmg"
        expected_sha = root_meta[f"{wname.lower()}_image_sha256"]
        if not raw_path.is_file() or sha256_file(raw_path) != expected_sha:
            dmg = source.disk_image(comp)
            total = image_size(dmg)
            print(f"Extracting raw APFS window {wname} ({total >> 20} MiB) from {dmg.name}...", flush=True)
            tmp_raw = raw_path.with_suffix(".raw.part")
            h = hashlib.sha256()
            with tmp_raw.open("wb") as f:
                for chunk in disk_blocks(dmg, total):
                    f.write(chunk)
                    h.update(chunk)
            got = h.hexdigest()
            if got != expected_sha:
                tmp_raw.unlink(missing_ok=True)
                raise SystemExit(f"{wname}.raw.dmg sha256 {got} != expected {expected_sha}")
            tmp_raw.rename(raw_path)
            if dmg != raw_path and dmg.is_file():
                dmg.unlink()
            aea_file = dmg.with_suffix(dmg.suffix + ".aea")
            if aea_file.is_file():
                aea_file.unlink()
        raw_images[wname] = raw_path
        print(f"Verified raw window {wname}: {raw_path} ({raw_path.stat().st_size} B)")

    kernelcache = ux_ipsw.kernelcache(ctx, source)
    print(f"KernelCache OK: {kernelcache} ({kernelcache.stat().st_size} B)")

    # 2. Owner RSA-3072 policy key + OS/SystemOS/App verified-root policies.
    policy_dir = out_dir / "policies/26C5035r"
    if policy_dir.exists():
        shutil.rmtree(policy_dir)
    policy_dir.mkdir(parents=True)
    run([
        sys.executable, str(WORK_UX / "scripts/make-root-policies.py"),
        "--tree", str(ctx.tree),
        "--output", str(policy_dir),
        "--window", f"OS={raw_images['OS']}:{root_meta['os_volume_uuid']}",
        "--window", f"SystemOS={raw_images['SystemOS']}:{root_meta['systemos_volume_uuid']}",
        "--window", f"App={raw_images['App']}:{root_meta['app_volume_uuid']}",
    ], cwd=WORK_UX)

    # 3. Build + prelink the 4 KiB baldur kernel with the real policy directory.
    k_env = dict(
        os.environ,
        UNIXNU_DEVICE=str(ROOT),
        BALDUR_POLICY_DIR=str(policy_dir),
        BALDUR_REQUIRE_VERIFIED_POLICY="1",
        BALDUR_ROOT_PARTITION=args.root_partition,
        JOBS=str(args.jobs),
    )
    run([sys.executable, str(ROOT / "tools/ci_kernel.py"), "prelink"], cwd=ROOT, env=k_env)
    matches = sorted(ctx.work.rglob("kernel.macho.lzma"))
    if not matches:
        raise SystemExit(f"kernel.macho.lzma not found under {ctx.work}")
    kernel_lzma_out = out_dir / "kernel.macho.lzma"
    shutil.copyfile(matches[0], kernel_lzma_out)
    vroot_bundle = find_vroot_bundle(ctx.tree)
    vroot_out = out_dir / "kernel.macho.vroot"
    shutil.copyfile(vroot_bundle, vroot_out)
    print(f"vroot bundle: {vroot_bundle} -> {vroot_out} ({vroot_out.stat().st_size} B)")

    # 4. apfs_boot_util + GPU Metal bundle -> NGPUADD2 kernel.macho.gpuaddon.
    tm_info: dict | None = None
    if args.gpu_backend == "turnipmetal":
        if args.turnipmetal_dir is not None:
            metal_dir = args.turnipmetal_dir.resolve()
        else:
            metal_dir = out_dir / "turnipmetal"
            if metal_dir.exists():
                shutil.rmtree(metal_dir)
            run([
                sys.executable,
                str(ROOT / "scripts/build-baldur-turnip-metal.py"),
                "--out",
                str(metal_dir),
                "--jobs",
                str(args.jobs),
            ], cwd=ROOT)
        tm_mod = _load_turnipmetal_module()
        tm_info = tm_mod.validate_turnipmetal_bundle(
            metal_dir,
            root=ROOT,
            lock=LOCK,
            verify_codesign=(sys.platform == "darwin"),
        )
        metal_bundle = tm_info["bundle"]
    else:
        if args.gpu_backend == "adreno":
            metal_dir = out_dir / "adrenometal"
            build_script = ROOT / "scripts/build-baldur-adreno-metal.py"
            bundle_name = "NativeAdrenoMetal.bundle"
        elif args.gpu_backend == "nativemetal":
            metal_dir = out_dir / "nativemetal"
            build_script = ROOT / "scripts/build-baldur-native-metal.py"
            bundle_name = "NativeAdrenoMetal.bundle"
        else:
            metal_dir = out_dir / "softmetal"
            build_script = ROOT / "scripts/build-baldur-soft-metal.py"
            bundle_name = "NativeSoftMetal.bundle"
        if metal_dir.exists():
            shutil.rmtree(metal_dir)
        run([sys.executable, str(build_script), "--out", str(metal_dir)], cwd=ROOT)
        metal_bundle = metal_dir / bundle_name
        if not metal_bundle.is_dir():
            cands = sorted(metal_dir.rglob(bundle_name))
            if not cands:
                raise SystemExit(f"{bundle_name} not found under {metal_dir}")
            metal_bundle = cands[0]
    apfs_shim = build_apfs_boot_shim(out_dir / "work")
    gpu_addon = out_dir / "kernel.macho.gpuaddon"
    build_gpu_addon(
        metal_bundle,
        apfs_shim,
        gpu_addon,
        gpu_backend=args.gpu_backend,
        validated_rel_files=tm_info["files"] if tm_info else None,
    )

    # 5. Writable APFS data.dbr seed (admin auto-login + skip-setup + Metal bundle).
    #    Key any cached data.dbr strictly by (os_profile, data_gib, volume UUID, gpu_backend,
    #    bundle digest) and keep a GPU-agnostic .base.dbr seed so switching backends can never
    #    retain a stale Metal bundle inside data.dbr.
    data_dbr = out_dir / "data.dbr"
    cache_dbr = args.data_dbr_cache.resolve() if args.data_dbr_cache else None
    bundle_digest = compute_bundle_digest(
        args.gpu_backend,
        metal_bundle,
        receipt_sha256=tm_info["receipt_sha256"] if tm_info else None,
    )
    wanted_cache_meta = {
        "schema": 2,
        "os_profile": os_profile,
        "data_gib": data_gib,
        "data_volume_uuid": DATA_VOLUME_UUID,
        "gpu_backend": args.gpu_backend,
        "bundle_name": metal_bundle.name,
        "bundle_digest": bundle_digest,
    }
    wanted_base_meta = {
        "schema": 2,
        "os_profile": os_profile,
        "data_gib": data_gib,
        "data_volume_uuid": DATA_VOLUME_UUID,
    }
    if data_dbr.exists():
        data_dbr.unlink()

    cache_hit = False
    if cache_dbr is not None:
        cache_meta_path = cache_dbr.with_name(cache_dbr.name + ".meta.json")
        if cache_dbr.is_file() and cache_dbr.stat().st_size > 0 and cache_meta_path.is_file():
            try:
                got_meta = json.loads(cache_meta_path.read_text(encoding="utf-8"))
            except Exception:
                got_meta = {}
            if (
                all(got_meta.get(k) == v for k, v in wanted_cache_meta.items())
                and got_meta.get("cache_sha256") == sha256_file(cache_dbr)
            ):
                shutil.copy2(cache_dbr, data_dbr)
                cache_hit = True
                print(
                    f"Reused verified cached data.dbr seed ({args.gpu_backend}, "
                    f"bundle={bundle_digest[:12]}...): {cache_dbr} ({data_dbr.stat().st_size} B)"
                )
            else:
                print(
                    f"Ignoring stale cached data.dbr ({cache_dbr}): metadata/backend mismatch "
                    f"(want backend={args.gpu_backend}, bundle={bundle_digest[:12]}...)"
                )

    if not cache_hit:
        raw_seed_dbr = out_dir / "work/data-raw.dbr"
        raw_seed_dbr.parent.mkdir(parents=True, exist_ok=True)
        base_reused = False
        if cache_dbr is not None:
            base_dbr = cache_dbr.with_name(cache_dbr.stem + ".base.dbr")
            base_meta_path = base_dbr.with_name(base_dbr.name + ".meta.json")
            if base_dbr.is_file() and base_dbr.stat().st_size > 0 and base_meta_path.is_file():
                try:
                    got_base = json.loads(base_meta_path.read_text(encoding="utf-8"))
                except Exception:
                    got_base = {}
                if (
                    all(got_base.get(k) == v for k, v in wanted_base_meta.items())
                    and got_base.get("base_sha256") == sha256_file(base_dbr)
                ):
                    shutil.copy2(base_dbr, raw_seed_dbr)
                    base_reused = True
                    print(f"Reused GPU-agnostic base data seed: {base_dbr} ({raw_seed_dbr.stat().st_size} B)")
        if not base_reused:
            account_json = json.dumps({"name": "admin", "real_name": "Admin", "password": lab_pw}).encode("utf-8")
            run([
                "sudo", "-n", sys.executable, str(WORK_UX / "scripts/make-macos-data-seed.py"),
                str(raw_images["OS"]), str(raw_seed_dbr),
                "--gib", str(data_gib),
                "--skip-setup",
                "--user-stdin",
                "--auto-login",
                "--volume-uuid", DATA_VOLUME_UUID,
            ], cwd=WORK_UX, input_bytes=account_json)
            if cache_dbr is not None:
                base_dbr = cache_dbr.with_name(cache_dbr.stem + ".base.dbr")
                base_meta_path = base_dbr.with_name(base_dbr.name + ".meta.json")
                base_dbr.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(raw_seed_dbr, base_dbr)
                base_meta_path.write_text(
                    json.dumps({**wanted_base_meta, "base_sha256": sha256_file(base_dbr)}, indent=2) + "\n",
                    encoding="utf-8",
                )
        stage_metal_into_seed(raw_seed_dbr, data_dbr, metal_bundle, gpu_backend=args.gpu_backend)
        raw_seed_dbr.unlink(missing_ok=True)
        if cache_dbr is not None:
            cache_dbr.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(data_dbr, cache_dbr)
            cache_meta_path = cache_dbr.with_name(cache_dbr.name + ".meta.json")
            cache_meta_path.write_text(
                json.dumps({**wanted_cache_meta, "cache_sha256": sha256_file(cache_dbr)}, indent=2) + "\n",
                encoding="utf-8",
            )
            print(f"Cached data.dbr seed + metadata stamp to {cache_dbr}")
    print(f"data.dbr OK: {data_dbr} ({data_dbr.stat().st_size} B)")

    # 6. Owner TrustCache bundle: owner CDHashes + Apple Static/System/App TrustCaches.
    apple_tc_modules: list[bytes] = []
    for comp in ("StaticTrustCache", "Cryptex1,SystemTrustCache", "Cryptex1,AppTrustCache"):
        raw_tc = source.read(comp)
        mod = im4p_payload(raw_tc) if raw_tc[:1] == b"\x30" else raw_tc
        apple_tc_modules.append(mod)
    owner_hashes: list[bytes] = []
    if args.gpu_backend == "turnipmetal":
        assert tm_info is not None
        owner_hashes.extend(tm_info["cdhashes"])
    else:
        for exe in sorted(p for p in metal_bundle.rglob("*")
                          if p.is_file() and (p.parent.name == "MacOS" or p.suffix == ".dylib")):
            h = macho_cdhash(exe)
            if h is None:
                raise SystemExit(f"Expected a signed Mach-O at {exe}")
            owner_hashes.append(h)
    shim_h = macho_cdhash(apfs_shim)
    if shim_h is None:
        raise SystemExit(f"Expected a signed Mach-O at {apfs_shim}")
    owner_hashes.append(shim_h)
    trustcache_path = out_dir / "kernel.macho.trustcache"
    build_trustcache_bundle(owner_hashes, apple_tc_modules, trustcache_path)

    # 7. Optional userdata-root.img streamed directly from verified raw windows + *.vroot tables.
    root_img_out: Path | None = None
    if args.build_root_image:
        vroot_objs: list[tuple[str, Path]] = []
        for wname in ("OS", "SystemOS", "App"):
            hashes = ctx.tree / f"build/verified-root-{wname}/hashes.bin"
            if not hashes.is_file():
                raise SystemExit(f"Missing verified-root hash table: {hashes}")
            vroot_objs.append((f"{wname}.vroot", hashes))
        root_img_out = build_shngroot_v2(
            out_dir / "userdata-root.img",
            raw_images,
            vroot_objs,
            part_capacity,
        )
        print(f"Root image OK: {root_img_out} ({root_img_out.stat().st_size} bytes)")

    # 8. Mac17,11 Stage-2 ADT (PackedRAMDisk + TrustCache + GpuAddon + RootPolicies + AAPL,phandle).
    dtb_path = out_dir / "baldur.dtb"
    run([
        "dtc", "-I", "dts", "-O", "dtb",
        "-i", str(ROOT / "soc/sm8850/dts"),
        "-o", str(dtb_path),
        str(ROOT / "dts/baldur.dts"),
    ])
    raw_adt = ux_dt.generate(
        dtb_path,
        ctx.board,
        unique_chip_id=chip_id,
        data=True,
        trust=True,
        addon=True,
        root_policies=True,
    )
    patched_adt, patched_n = patch_adt_aapl_phandle(raw_adt)
    adt_path = out_dir / "baldur.adt"
    adt_path.write_bytes(patched_adt)
    print(f"Stage-2 ADT OK: {adt_path} ({len(patched_adt)} bytes, AAPL,phandle={patched_n})")

    stage2_files = (
        ("kernel.macho.lzma", kernel_lzma_out.stat().st_size),
        ("baldur.adt", adt_path.stat().st_size),
        ("kernel.macho.vroot", vroot_out.stat().st_size),
        ("kernel.macho.trustcache", trustcache_path.stat().st_size),
        ("kernel.macho.gpuaddon", gpu_addon.stat().st_size),
        ("data.dbr", data_dbr.stat().st_size),
    )
    stage2_net_bytes = sum(sz for _, sz in stage2_files)
    headroom_bytes = FAT32_SAFE_NET_BYTES - stage2_net_bytes
    print(
        f"Stage-2 6-file payload net total: {stage2_net_bytes:,} B ({stage2_net_bytes / MIB:.2f} MiB) "
        f"vs 88 MiB safe net / {FAT32_RAW_CEILING_MIB} MiB FAT32 ceiling "
        f"(headroom={headroom_bytes:,} B; local firmware injection adds ~1-2 MiB)"
    )

    manifest = {
        "os_profile": os_profile,
        "gpu_backend": args.gpu_backend,
        "bundle_name": metal_bundle.name,
        "bundle_digest": bundle_digest,
        "turnipmetal_receipt_sha256": tm_info["receipt_sha256"] if tm_info else None,
        "turnipmetal_cdhashes": {k: v.hex() for k, v in tm_info["cdhash_map"].items()} if tm_info else None,
        "root_partition": args.root_partition,
        "data_gib": data_gib,
        "data_volume_uuid": DATA_VOLUME_UUID,
        "stage2_payload_net_bytes": stage2_net_bytes,
        "stage2_payload_safe_net_ceiling_bytes": FAT32_SAFE_NET_BYTES,
        "stage2_payload_headroom_bytes": headroom_bytes,
        "kernel_macho_lzma_bytes": kernel_lzma_out.stat().st_size,
        "kernel_macho_lzma_sha256": sha256_file(kernel_lzma_out),
        "kernel_macho_vroot_bytes": vroot_out.stat().st_size,
        "kernel_macho_vroot_sha256": sha256_file(vroot_out),
        "kernel_macho_trustcache_bytes": trustcache_path.stat().st_size,
        "kernel_macho_trustcache_sha256": sha256_file(trustcache_path),
        "kernel_macho_gpuaddon_bytes": gpu_addon.stat().st_size,
        "kernel_macho_gpuaddon_sha256": sha256_file(gpu_addon),
        "data_dbr_bytes": data_dbr.stat().st_size,
        "data_dbr_sha256": sha256_file(data_dbr),
        "baldur_adt_bytes": adt_path.stat().st_size,
        "baldur_adt_sha256": sha256_file(adt_path),
        "root_img_bytes": root_img_out.stat().st_size if root_img_out else None,
        "root_img_sha256": sha256_file(root_img_out) if root_img_out else None,
    }
    (out_dir / "release-manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print("Stage-2 macOS 27.3 M3 release build COMPLETE!")


if __name__ == "__main__":
    main()
