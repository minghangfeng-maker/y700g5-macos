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


def apply_no_exceptions_release_compat(src_dir: Path) -> None:
    """Make pinned NativeMetal A840 compatible with UniXNU release hardening (-fno-exceptions, no @synchronized)."""
    emitter = src_dir / "cpp/pm4-a740/src/emitter.cpp"
    etext = emitter.read_text(encoding="utf-8")
    if "#if defined(__cpp_exceptions)" not in etext:
        pairs = (
            (
                "    try {\n        nm::pm4::IbLimits limits{};\n",
                "#if defined(__cpp_exceptions)\n    try {\n#endif\n        nm::pm4::IbLimits limits{};\n",
            ),
            (
                "    } catch (const std::bad_alloc &) {\n"
                "        if (!borrow_tls) nm_pm4_a740_result_free(out_result);\n"
                "        return NM_EMIT_ERR_OUT_OF_CAPACITY;\n"
                "    } catch (...) {\n"
                "        if (!borrow_tls) nm_pm4_a740_result_free(out_result);\n"
                "        return NM_EMIT_ERR_INVALID_ARGUMENT;\n"
                "    }\n",
                "#if defined(__cpp_exceptions)\n"
                "    } catch (const std::bad_alloc &) {\n"
                "        if (!borrow_tls) nm_pm4_a740_result_free(out_result);\n"
                "        return NM_EMIT_ERR_OUT_OF_CAPACITY;\n"
                "    } catch (...) {\n"
                "        if (!borrow_tls) nm_pm4_a740_result_free(out_result);\n"
                "        return NM_EMIT_ERR_INVALID_ARGUMENT;\n"
                "    }\n"
                "#endif\n",
            ),
            (
                "    try {\n        nm::pm4::IbLimits lim{};\n",
                "#if defined(__cpp_exceptions)\n    try {\n#endif\n        nm::pm4::IbLimits lim{};\n",
            ),
            (
                "    } catch (const std::bad_alloc &) {\n"
                "        return NM_EMIT_ERR_OUT_OF_CAPACITY;\n"
                "    } catch (...) {\n"
                "        return NM_EMIT_FAIL(NM_EMIT_ERR_INVALID_ARGUMENT);\n"
                "    }\n",
                "#if defined(__cpp_exceptions)\n"
                "    } catch (const std::bad_alloc &) {\n"
                "        return NM_EMIT_ERR_OUT_OF_CAPACITY;\n"
                "    } catch (...) {\n"
                "        return NM_EMIT_FAIL(NM_EMIT_ERR_INVALID_ARGUMENT);\n"
                "    }\n"
                "#endif\n",
            ),
        )
        for old, new in pairs:
            if old not in etext:
                raise SystemExit(f"emitter.cpp missing expected try/catch anchor: {old.splitlines()[0]}")
            etext = etext.replace(old, new, 1)
        emitter.write_text(etext, encoding="utf-8")

    mm = src_dir / "objc/NativeAdrenoMetalV2/NativeAdrenoMetalV2.mm"
    mtext = mm.read_text(encoding="utf-8")
    if "@synchronized(self)" in mtext:
        mm_pairs = (
            (
                "    BOOL _presented;\n"
                "    NSMutableArray<MTLDrawablePresentedHandler> *_handlers;\n"
                "}\n",
                "    BOOL _presented;\n"
                "    os_unfair_lock _lock;\n"
                "    NSMutableArray<MTLDrawablePresentedHandler> *_handlers;\n"
                "}\n",
            ),
            (
                "        _presentedTime = 0.0;\n"
                "        _presented = NO;\n"
                "    }\n",
                "        _presentedTime = 0.0;\n"
                "        _presented = NO;\n"
                "        _lock = OS_UNFAIR_LOCK_INIT;\n"
                "    }\n",
            ),
            (
                "    @synchronized(self) {\n"
                "        if (_presented) {\n"
                "            already = YES;\n"
                "        } else {\n"
                "            if (!_handlers) _handlers = [[NSMutableArray alloc] init];\n"
                "            [_handlers addObject:[block copy]];\n"
                "        }\n"
                "    }\n",
                "    os_unfair_lock_lock(&_lock);\n"
                "    if (_presented) {\n"
                "        already = YES;\n"
                "    } else {\n"
                "        if (!_handlers) _handlers = [[NSMutableArray alloc] init];\n"
                "        [_handlers addObject:[block copy]];\n"
                "    }\n"
                "    os_unfair_lock_unlock(&_lock);\n",
            ),
            (
                "    @synchronized(self) {\n"
                "        if (_presented) return;\n"
                "        _presented = YES;\n"
                "        _presentedTime = nm_v2_uptime_sec();\n"
                "        if (_handlers.count > 0) {\n"
                "            toRun = [_handlers copy];\n"
                "            [_handlers removeAllObjects];\n"
                "        }\n"
                "    }\n",
                "    os_unfair_lock_lock(&_lock);\n"
                "    if (_presented) {\n"
                "        os_unfair_lock_unlock(&_lock);\n"
                "        return;\n"
                "    }\n"
                "    _presented = YES;\n"
                "    _presentedTime = nm_v2_uptime_sec();\n"
                "    if (_handlers.count > 0) {\n"
                "        toRun = [_handlers copy];\n"
                "        [_handlers removeAllObjects];\n"
                "    }\n"
                "    os_unfair_lock_unlock(&_lock);\n",
            ),
        )
        for old, new in mm_pairs:
            if old not in mtext:
                raise SystemExit(f"NativeAdrenoMetalV2.mm missing expected @synchronized anchor: {old.splitlines()[0]}")
            mtext = mtext.replace(old, new, 1)
        mm.write_text(mtext, encoding="utf-8")
    ir3_pipe = src_dir / "cpp/air-to-nir/src/ir3_pipeline.cpp"
    itext = ir3_pipe.read_text(encoding="utf-8")
    old_nir = "    nir_lower_small_const_arrays(nir, 16);\n"
    new_nir = "    nir_lower_indirect_derefs_to_if_else_trees(nir, nir_var_function_temp, 16);\n"
    if old_nir in itext:
        ir3_pipe.write_text(itext.replace(old_nir, new_nir, 1), encoding="utf-8")

    print("Verified NativeMetal A840 -fno-exceptions / zero-@synchronized / Mesa 85fda3b3 release compatibility")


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
    apply_no_exceptions_release_compat(src_dir)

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
