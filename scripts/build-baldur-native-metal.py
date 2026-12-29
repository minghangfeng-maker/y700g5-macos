#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build standalone 4 KiB arm64e NativeAdrenoMetal.bundle from pinned NativeMetal A840.

Uses the pinned zhangxucheng018/NativeMetal (iceland/a840-main) repository and
UniXNU's build-native-metal-plugin.py (AIR 2.9 -> Mesa NIR -> IR3, zero Vulkan/Turnip,
zero metal2vulkan, --no-seed-cache to stay well under the 96 MiB boot_a budget).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WORK_UX = ROOT / ".work/UniXNU"
DEFAULT_SOURCE = ROOT / ".work/NativeMetal"
LEGACY_TURNIP_PATCH = "patches/mesa/baldur-turnip-a840.patch"


def run(cmd: list[str], *, cwd: Path | None = None, env: dict[str, str] | None = None) -> None:
    print("+", " ".join(str(c) for c in cmd), flush=True)
    subprocess.run([str(c) for c in cmd], cwd=cwd, env=env, check=True)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def ensure_clean_upstream_mesa_pins(ux: Path) -> None:
    """Validate adreno-compiler-inputs.json & cached mesa-work against clean upstream pins."""
    pins_path = ux / "scripts/data/adreno-compiler-inputs.json"
    if not pins_path.is_file():
        raise SystemExit(f"Missing Mesa compiler pins at {pins_path}")
    pins = json.loads(pins_path.read_text(encoding="utf-8"))
    patches = pins.get("patches", [])
    reset_mesa = False
    if LEGACY_TURNIP_PATCH in patches:
        pins["patches"] = [p for p in patches if p != LEGACY_TURNIP_PATCH]
        pins_path.write_text(json.dumps(pins, indent=2) + "\n", encoding="utf-8")
        reset_mesa = True

    mesa_dir = ux / ".cache/mesa-work"
    build_dir = ux / "build/mesa-tu-macos27"
    if not reset_mesa and (mesa_dir / ".git").exists():
        head = subprocess.check_output(["git", "-C", str(mesa_dir), "rev-parse", "HEAD"], text=True).strip()
        if head != pins["mesa"]["commit"]:
            reset_mesa = True
        else:
            sys.path.insert(0, str(ux / "scripts"))
            from mesa_patch_identity import validate_recorded_patches  # type: ignore

            try:
                validate_recorded_patches(ux, mesa_dir, pins)
            except SystemExit:
                reset_mesa = True

    if reset_mesa:
        if mesa_dir.exists():
            shutil.rmtree(mesa_dir)
        if build_dir.exists():
            shutil.rmtree(build_dir)
        print("Cleared stale or mismatched Mesa worktree/build before NativeMetal build")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--source", type=Path, default=DEFAULT_SOURCE,
                    help="Pinned NativeMetal A840 source checkout (default: .work/NativeMetal)")
    ap.add_argument("--out", type=Path, required=True,
                    help="Output directory for NativeAdrenoMetal.bundle and bundle-receipt.json")
    args = ap.parse_args()

    builder = WORK_UX / "scripts/build-native-metal-plugin.py"
    if not builder.is_file():
        raise SystemExit(f"Missing UniXNU NativeMetal builder at {builder}")

    src_dir = args.source.resolve()
    if not src_dir.is_dir():
        raise SystemExit(f"Missing NativeMetal A840 source checkout at {src_dir}")

    lock = json.loads((ROOT / "upstream.lock.json").read_text(encoding="utf-8"))
    expected_commit = (lock.get("nativemetal") or {}).get("commit", "")
    if not expected_commit:
        raise SystemExit("upstream.lock.json must pin nativemetal.commit")
    if (src_dir / ".git").exists():
        got = subprocess.check_output(["git", "-C", str(src_dir), "rev-parse", "HEAD"], text=True).strip()
    elif (src_dir / ".driver-rev").is_file():
        got = (src_dir / ".driver-rev").read_text(encoding="utf-8").strip()
    else:
        raise SystemExit(f"NativeMetal checkout at {src_dir} lacks .git or .driver-rev for commit verification")
    if got != expected_commit:
        raise SystemExit(f"NativeMetal checkout at {src_dir} is {got}, expected pinned {expected_commit}")

    ensure_clean_upstream_mesa_pins(WORK_UX)

    out_dir = args.out.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    out_bundle = out_dir / "NativeAdrenoMetal.bundle"
    if out_bundle.exists():
        shutil.rmtree(out_bundle)

    # Disable LLVM AArch64 machine outliner so Rust arm64e tail-call `br Xn` stays inside
    # its enclosing function epilogue instead of `_OUTLINED_FUNCTION_*` stubs that
    # rust-pac-rewrite.py rejects fail-closed.
    env = dict(os.environ)
    existing_rf = env.get("RUSTFLAGS", "").strip()
    outliner_flag = "-C llvm-args=-enable-machine-outliner=never"
    env["RUSTFLAGS"] = f"{existing_rf} {outliner_flag}".strip() if existing_rf else outliner_flag

    run([
        sys.executable,
        str(builder),
        "--source", str(src_dir),
        "--target", "macos27",
        "--pagesize", "4096",
        "--no-seed-cache",
        "--out", str(out_bundle),
    ], cwd=WORK_UX, env=env)

    exe = out_bundle / "Contents/MacOS/NativeAdrenoMetal"
    if not exe.is_file():
        raise SystemExit(f"Missing built NativeAdrenoMetal executable: {exe}")
    if (out_bundle / "Contents/MacOS/libvulkan_freedreno.dylib").exists():
        raise SystemExit(f"Unexpected libvulkan_freedreno.dylib in NativeMetal bundle: {out_bundle}")

    receipt_path = out_dir / "bundle-receipt.json"
    if not receipt_path.is_file():
        raise SystemExit(f"Missing bundle-receipt.json alongside {out_bundle}")
    receipt = json.loads(receipt_path.read_text(encoding="utf-8"))
    if (
        receipt.get("driver_rev") != expected_commit
        or receipt.get("target") != "macos27"
        or receipt.get("page_size") != 4096
        or receipt.get("air_cache_entries") != 0
        or receipt.get("m2v_runtime") is not False
        or receipt.get("turnip_runtime") is not False
        or receipt.get("signed_executable_sha256") != sha256_file(exe)
    ):
        raise SystemExit(f"NativeMetal bundle-receipt.json verification failed: {receipt}")

    print(f"NativeMetal A840 bundle ready: {out_bundle} ({exe.stat().st_size} B, cdhash={receipt.get('cdhash')})")


if __name__ == "__main__":
    main()
