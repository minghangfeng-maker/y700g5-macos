#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Cloud build orchestrator for the baldur (TB323FU) macOS 27.3 arm64e kernel.

Stages:
  configure  sync the defconfig and device scripts into the UniXNU tree
  native     build the native arm64e kernel plus the libBaldur*.a archives
  prelink    native + prelink against the macOS 27.3 kernelcache and write
             kernel.macho.lzma

All paths are derived from board.toml / upstream.lock.json; nothing here is a
machine-specific absolute path.  Run from a GitHub Actions macos-26 runner
with a checked-out UniXNU at .work/UniXNU.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import lzma
import os
import shutil
import struct
import subprocess
from pathlib import Path

try:  # Python 3.11+
    import tomllib
except ModuleNotFoundError:  # pragma: no cover - Python < 3.11
    import tomli as tomllib  # type: ignore

ROOT = Path(__file__).resolve().parents[1]
WORK_UX = ROOT / ".work/UniXNU"
BOARD_TOML = ROOT / "board.toml"
LOCK_PATH = ROOT / "upstream.lock.json"

XNU_OBJ_REL = Path("build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837")
NATIVE_KERNEL_NAME = "mach.development.bcm2837.unstripped.noctf"
LINKER_ARTIFACTS = (
    "mach.development.bcm2837",
    "mach.development.bcm2837.unstripped",
    "mach.development.bcm2837.unstripped.noctf",
)
BALDUR_ARCHIVES = (
    "build/baldur-armcpu/libBaldurArmCpu.a",
    "build/baldur-early-console/libBaldurEarlyConsole.a",
    "build/baldur-usb-cdc/libBaldurUsbCdc.a",
    "build/baldur-turnip-gpu/libBaldurTurnipGpu.a",
)
TURNIP_REQUIRED_STRONG_SYMBOLS = (
    "_native_baldur_a840_start",
    "_baldur_gpu_wait_memory",
    "_baldur_gpu_input_boost",
    "__GLOBAL__sub_I_BaldurTurnipAccel.cpp",
)


def run(cmd: list, *, cwd: Path | None = None, env: dict[str, str] | None = None) -> None:
    print("+", " ".join(str(c) for c in cmd), flush=True)
    subprocess.run([str(c) for c in cmd], cwd=cwd, env=env, check=True)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def load_board() -> dict:
    """Static facts from board.toml: [board] name, os_profile and defconfig."""
    if not BOARD_TOML.is_file():
        raise SystemExit(f"Missing {BOARD_TOML}; this is the baldur device repository.")
    data = tomllib.loads(BOARD_TOML.read_text(encoding="utf-8"))
    board = data.get("board", {})
    name = board.get("name")
    os_profile = board.get("os_profile")
    defconfig = data.get("kernel", {}).get("defconfig")
    if not name or not os_profile or not defconfig:
        raise SystemExit("board.toml needs [board] name, os_profile and [kernel] defconfig")
    return {"name": name, "os_profile": os_profile, "defconfig": defconfig}


def load_lock() -> dict:
    if not LOCK_PATH.is_file():
        raise SystemExit(f"Missing {LOCK_PATH}")
    return json.loads(LOCK_PATH.read_text())


def unixnu_commit(lock: dict) -> str | None:
    entry = lock.get("unixnu")
    if isinstance(entry, dict):
        return entry.get("commit")
    return lock.get("unixnu_commit")


def work_dir() -> Path:
    """out/<board>/<os_profile>/<defconfig-without-suffix> (UniXNU schema v2)."""
    board = load_board()
    config = board["defconfig"]
    if config.endswith("_defconfig"):
        config = config[: -len("_defconfig")]
    return WORK_UX / "out" / board["name"] / board["os_profile"] / config


def tree_dir() -> Path:
    return work_dir() / "tree"


def verify_lock() -> None:
    if not (WORK_UX / "unixnu").is_file():
        raise SystemExit(f"Missing UniXNU checkout at {WORK_UX}")
    wanted = unixnu_commit(load_lock())
    if not wanted:
        raise SystemExit("upstream.lock.json has no unixnu commit")
    head = subprocess.check_output(["git", "-C", str(WORK_UX), "rev-parse", "HEAD"], text=True).strip()
    if head != wanted:
        raise SystemExit(f"UniXNU HEAD {head} != pinned {wanted}")


def sync_device_scripts() -> None:
    """Refresh this repository's scripts into every cached build tree."""
    board = load_board()
    for tree in WORK_UX.glob(f"out/{board['name']}/*/*/tree"):
        dst = tree / "scripts"
        if not dst.is_dir():
            continue
        for src in (ROOT / "scripts").iterdir():
            if src.is_file():
                shutil.copy2(src, dst / src.name)


def patch_armdt_power_hierarchy() -> None:
    """Ensure ArmDTPlatform::PMRegisterDevice preserves the bus power hierarchy.

    UniXNU >= 24d4779 (ArmDTPlatform >= 8491e98) ships this natively via
    ArmDTPowerTree.h (`armdt_attach_power_child`), so we detect it and skip
    idempotently.  For older ArmDTPlatform checkouts without PMRegisterDevice,
    patch it locally so IOUSBHostDevice's On request reaches AppleUSB20XHCIPort.
    """
    candidates = [
        tree_dir() / "drivers/ArmDTPlatform/ArmDTPlatform.cpp",
        WORK_UX / "drivers/ArmDTPlatform/ArmDTPlatform.cpp",
    ]
    src_path = next((p.resolve() for p in candidates if p.is_file()), None)
    if src_path is None:
        raise SystemExit(
            f"ArmDTPlatform.cpp not found in {[str(p) for p in candidates]}"
        )
    text = src_path.read_text(encoding="utf-8")
    patched = False
    if "ArmDTPlatform::PMRegisterDevice" not in text:
        decl_anchor = "  bool configure (IOService *provider) override;\n"
        decl_patch = (
            decl_anchor
            + "  void PMRegisterDevice (IOService *nub, IOService *device) override;\n"
        )
        impl_anchor = (
            "const char *ArmDTPlatform::excludeList (void)\n"
            "{\n"
            '  return "()";\n'
            "}\n"
        )
        impl_patch = (
            impl_anchor
            + "\n"
            + "void ArmDTPlatform::PMRegisterDevice (IOService *nub, IOService *device)\n"
            + "{\n"
            + "  // Preserve the bus power hierarchy so USB devices keep their port and controller powered.\n"
            + "  for (IOService *parent = nub; parent != nullptr; parent = parent->getProvider ()) {\n"
            + "    if (parent != device && parent->inPlane (gIOPowerPlane)) {\n"
            + "      parent->addPowerChild (device);\n"
            + "      return;\n"
            + "    }\n"
            + "  }\n"
            + "  IODTPlatformExpert::PMRegisterDevice (nub, device);\n"
            + "}\n"
        )
        if text.count(decl_anchor) != 1 or text.count(impl_anchor) != 1:
            raise SystemExit(
                f"Unexpected ArmDTPlatform.cpp layout at {src_path}; cannot apply PMRegisterDevice patch"
            )
        text = text.replace(decl_anchor, decl_patch, 1).replace(impl_anchor, impl_patch, 1)
        src_path.write_text(text, encoding="utf-8")
        patched = True
        print(f"Patched ArmDTPlatform power hierarchy in {src_path}", flush=True)
    elif "armdt_attach_power_child" in text:
        print(f"Upstream ArmDTPlatform USB power tree already present in {src_path}; skipping local patch", flush=True)
    else:
        print(f"ArmDTPlatform power hierarchy already present in {src_path}", flush=True)

    # Record content SHA-256 of ALL headers/sources/build files in drivers/ArmDTPlatform
    # (including ArmDTPowerTree.h and any nested files) plus the pinned UniXNU commit, and drop
    # stale build outputs whenever anything changed, we patched locally, or the archive lacks PMRegisterDevice.
    h = hashlib.sha256()
    ux_pin = unixnu_commit(load_lock()) or ""
    h.update(f"unixnu:{ux_pin}\0".encode("utf-8"))
    armdt_dir = src_path.parent
    hashed_exts = {".c", ".cc", ".cpp", ".h", ".hpp", ".m", ".mm", ".s", ".S", ".mk", ".py"}
    hashed_names = {"Makefile", "CMakeLists.txt"}
    for p in sorted(armdt_dir.rglob("*")):
        if not p.is_file():
            continue
        if p.suffix in hashed_exts or p.name in hashed_names:
            rel = p.relative_to(armdt_dir).as_posix()
            data = p.read_bytes()
            h.update(f"{rel}:{len(data)}\0".encode("utf-8"))
            h.update(data)
            h.update(b"\0")
    src_sha = h.hexdigest()
    armdt_out = tree_dir() / "build/armdt-platform"
    armdt_archive = armdt_out / "libArmDTPlatform.a"
    fp_path = armdt_out / ".armdt.sha256"
    prev_sha = fp_path.read_text(encoding="utf-8").strip() if fp_path.is_file() else None
    pm_sym = b"__ZN13ArmDTPlatform16PMRegisterDeviceEP9IOServiceS1_"
    missing_sym = armdt_archive.is_file() and pm_sym not in armdt_archive.read_bytes()
    if patched or prev_sha != src_sha or missing_sym:
        for stale in ("libArmDTPlatform.a", "ArmDTPlatform.o"):
            (armdt_out / stale).unlink(missing_ok=True)
        armdt_out.mkdir(parents=True, exist_ok=True)
        fp_path.write_text(src_sha + "\n", encoding="utf-8")


def configure() -> None:
    verify_lock()
    board = load_board()
    run(
        ["./unixnu", "defconfig", board["defconfig"], "-D", str(ROOT), "--os", board["os_profile"]],
        cwd=WORK_UX,
    )
    sync_device_scripts()
    patch_armdt_power_hierarchy()


def _check_no_fixup_imports(kernel: Path) -> None:
    """A native (un-prelinked) kernel must have zero chained-fixup imports."""
    raw = kernel.read_bytes()
    ncmds = struct.unpack_from("<I", raw, 16)[0]
    off = 32
    for _ in range(ncmds):
        cmd, size = struct.unpack_from("<II", raw, off)
        if cmd == 0x80000034:  # LC_DYLD_CHAINED_FIXUPS
            dataoff = struct.unpack_from("<I", raw, off + 8)[0]
            _, _, imports_off, syms_off, imports_cnt, imports_fmt, _ = struct.unpack_from("<7I", raw, dataoff)
            if imports_cnt:
                names = []
                for idx in range(min(imports_cnt, 32)):
                    if imports_fmt == 1:
                        word = struct.unpack_from("<I", raw, dataoff + imports_off + idx * 4)[0]
                        name_off = (word >> 9) & 0x7FFFFF
                    else:
                        name_off = 0
                    s = raw[dataoff + syms_off + name_off :].split(b"\0", 1)[0].decode("utf-8", errors="ignore")
                    names.append(s)
                raise SystemExit(f"Native kernel has {imports_cnt} chained fixup imports: {names}")
        off += size


def _count_strong_external_symbols(binary: Path) -> dict[str, int]:
    """Count strong external symbol definitions in an archive or Mach-O via `xcrun nm -m`."""
    out = subprocess.check_output(["xcrun", "nm", "-m", str(binary)], text=True)
    counts: dict[str, int] = {}
    for line in out.splitlines():
        if "(undefined)" in line or " weak external " in line or " non-external " in line:
            continue
        if " external " not in line:
            continue
        sym = line.rsplit(" ", 1)[-1].strip()
        if sym:
            counts[sym] = counts.get(sym, 0) + 1
    return counts


def _verify_turnip_gpu_symbols(kernel: Path, turnip_archive: Path) -> None:
    """Verify unique strong TurnipGpu symbols + deferred constructor via `xcrun nm` on macOS."""
    if not turnip_archive.is_file():
        raise SystemExit(f"TurnipGpu archive missing: {turnip_archive}")
    if b"__mod_deferred" not in turnip_archive.read_bytes():
        raise SystemExit(f"{turnip_archive} missing __mod_deferred section for deferred AGXAccelerator metaclass init")
    if shutil.which("xcrun") is None:
        print("xcrun unavailable; skipped nm strong-symbol audit", flush=True)
        return
    for label, path in (("libBaldurTurnipGpu.a", turnip_archive), ("native kernel", kernel)):
        counts = _count_strong_external_symbols(path)
        bad = [
            f"{sym} (count={counts.get(sym, 0)})"
            for sym in TURNIP_REQUIRED_STRONG_SYMBOLS
            if counts.get(sym, 0) != 1
        ]
        if bad:
            raise SystemExit(
                f"{label} ({path}) failed unique strong TurnipGpu symbol check: {', '.join(bad)}"
            )
    print(
        "Verified unique strong TurnipGpu symbols in libBaldurTurnipGpu.a and native kernel: "
        + ", ".join(TURNIP_REQUIRED_STRONG_SYMBOLS),
        flush=True,
    )


def build_native() -> Path:
    configure()
    board = load_board()
    env = dict(os.environ, UNIXNU_DEVICE=str(ROOT))
    run(["./unixnu", "fetch", "-D", str(ROOT), "--os", board["os_profile"]], cwd=WORK_UX, env=env)
    run(
        ["./unixnu", "build", "kernel", "-D", str(ROOT), "--os", board["os_profile"], "--skip-prelink"],
        cwd=WORK_UX,
        env=env,
    )
    kernel = tree_dir() / XNU_OBJ_REL / NATIVE_KERNEL_NAME
    if not kernel.is_file():
        raise SystemExit(f"Native kernel missing: {kernel}")
    _check_no_fixup_imports(kernel)
    for rel in BALDUR_ARCHIVES:
        archive = tree_dir() / rel
        if not archive.is_file():
            raise SystemExit(f"Baldur driver archive missing after build: {archive}")
        print(f"archive: {rel} ({archive.stat().st_size} bytes)")
    pm_sym = b"__ZN13ArmDTPlatform16PMRegisterDeviceEP9IOServiceS1_"
    armdt_archive = tree_dir() / "build/armdt-platform/libArmDTPlatform.a"
    if not armdt_archive.is_file() or pm_sym not in armdt_archive.read_bytes():
        raise SystemExit(f"ArmDTPlatform::PMRegisterDevice missing from {armdt_archive}")
    if pm_sym not in kernel.read_bytes():
        raise SystemExit(f"ArmDTPlatform::PMRegisterDevice missing from linked kernel {kernel}")
    print("Verified ArmDTPlatform::PMRegisterDevice linked into native kernel", flush=True)
    turnip_archive = tree_dir() / "build/baldur-turnip-gpu/libBaldurTurnipGpu.a"
    _verify_turnip_gpu_symbols(kernel, turnip_archive)
    turnip_sym = b"TurnipMetalDevice"
    if turnip_sym not in kernel.read_bytes():
        raise SystemExit(f"TurnipMetalDevice missing from linked kernel {kernel}")
    print("Verified BaldurTurnipGpu (TurnipMetalDevice) linked into native kernel", flush=True)
    print(
        f"Native kernel built: {kernel} ({kernel.stat().st_size} bytes, 0 fixup imports, "
        f"sha256={sha256_file(kernel)[:16]}...)"
    )
    return kernel


def build_prelink() -> tuple[Path, Path]:
    build_native()
    board = load_board()
    env = dict(os.environ, UNIXNU_DEVICE=str(ROOT))
    run(["./unixnu", "build", "prelink", "-D", str(ROOT), "--os", board["os_profile"]], cwd=WORK_UX, env=env)

    out_dir = work_dir()
    matches = sorted(out_dir.rglob("kernel.macho"))
    if not matches:
        raise SystemExit(f"Prelinked kernel.macho not found under {out_dir}")
    kernel_macho = matches[0]
    lzma_path = kernel_macho.with_suffix(".macho.lzma")
    raw = kernel_macho.read_bytes()
    compressed = bytearray(lzma.compress(raw, format=lzma.FORMAT_ALONE, preset=6))
    # EDK2 LzmaUefiDecompressGetInfo rejects unknown size (0xFFFFFFFFFFFFFFFF);
    # write the exact 8-byte little-endian uncompressed size into LZMA header [5:13].
    compressed[5:13] = len(raw).to_bytes(8, "little")
    lzma_path.write_bytes(bytes(compressed))
    print(
        f"Prelinked kernel: {kernel_macho} ({len(raw)} B) -> LZMA ({len(compressed)} B, "
        f"sha256={sha256_file(lzma_path)[:16]}...)"
    )
    return kernel_macho, lzma_path


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("configure", "native", "prelink"))
    ns = parser.parse_args()
    if ns.stage == "configure":
        configure()
    elif ns.stage == "native":
        build_native()
    elif ns.stage == "prelink":
        build_prelink()


if __name__ == "__main__":
    main()
