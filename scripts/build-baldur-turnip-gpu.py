#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build BALDUR (TB323FU / SM8850P) TurnipMetal Adreno 840v2 static archive (libBaldurTurnipGpu.a).

Compiles shared ArmSmmu4K* + TurnipMetal ArmSmmu4KPaged.c against bsd/DEVELOPMENT/bsd_init.o.json
and TurnipMetal/kernel/ core + BaldurA840Rings / BaldurA840Hw / BaldurIosurfaceResolver /
deferred BaldurTurnipAccel.cpp / BaldurTurnipStart.cpp against
iokit/DEVELOPMENT/IOPlatformExpert.cpo.json, with runtime NGPUADD2 firmware loading via
BaldurAddonFw.
"""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from baldur_archive_util import (
    build_compile_cmd,
    coalesce_weak_for_fixup_chains,
    defer_constructor,
    load_compile_record,
    load_helper,
    move_rodata_to_data_const,
    pack_archive_and_invalidate,
    resolve_context,
)


def main() -> None:
    device, tree, framework, _ = resolve_context()
    target = load_helper("kernel_target", framework / "scripts/kernel_target.py")
    c_record = load_compile_record(tree, "bsd/DEVELOPMENT/bsd_init.o.json")
    cxx_record = load_compile_record(tree, "iokit/DEVELOPMENT/IOPlatformExpert.cpo.json")

    svc_dir = device / "package/BaldurMacos27Services"
    if not (svc_dir / "BaldurAddonFw.h").is_file():
        raise SystemExit(f"Missing BaldurAddonFw.h under {svc_dir}")

    smmu_vendor_dir = device / "package/BaldurA840/vendor"
    vendor_c = sorted(smmu_vendor_dir.glob("ArmSmmu4K*.c"))
    if not vendor_c:
        raise SystemExit(f"Missing shared ArmSmmu4K*.c sources under {smmu_vendor_dir}")

    src_dir = device / "package/BaldurTurnipGpu"
    core_dir = src_dir / "core"
    paged_c = core_dir / "ArmSmmu4K/ArmSmmu4KPaged.c"
    if not src_dir.is_dir() or not paged_c.is_file():
        raise SystemExit(f"Missing BaldurTurnipGpu sources under {src_dir}")

    output = tree / "build/baldur-turnip-gpu"
    output.mkdir(parents=True, exist_ok=True)

    includes = [
        output,
        src_dir,
        core_dir,
        core_dir / "ArmSmmu4K",
        smmu_vendor_dir,
        svc_dir,
        tree / ".cache/xnu-work/osfmk",
        tree / ".cache/xnu-work/libkern",
    ]
    c_flags = [
        "-Wno-sign-conversion",
        "-Wno-shorten-64-to-32",
        "-Wno-missing-field-initializers",
        "-Wno-unused-function",
    ]
    cxx_flags = [
        "-std=gnu++20",
        "-Wno-sign-conversion",
        "-Wno-shorten-64-to-32",
        "-Wno-missing-field-initializers",
        "-Wno-unused-function",
    ]

    jobs: list[tuple[dict, Path, list[str], bool]] = []
    for path in [*vendor_c, paged_c]:
        jobs.append((c_record, path, c_flags, True))

    core_cxx = [
        "GpuCache.cpp",
        "GpuDevice.cpp",
        "GpuMemory.cpp",
        "GpuResidency.cpp",
        "GpuScheduler.cpp",
        "GpuSpace.cpp",
        "GpuSurfaceCache.cpp",
        "GpuUserClient.cpp",
        "GpuWindows.cpp",
    ]
    for name in core_cxx:
        jobs.append((cxx_record, core_dir / name, cxx_flags, False))

    board_cxx = [
        "BaldurIosurfaceResolver.cpp",
        "BaldurA840Rings.cpp",
        "BaldurA840Hw.cpp",
        "BaldurTurnipAccel.cpp",
        "BaldurTurnipStart.cpp",
    ]
    for name in board_cxx:
        jobs.append((cxx_record, src_dir / name, cxx_flags, False))

    objects: list[Path] = []
    for record, path, extra, c_only in jobs:
        if not path.is_file():
            raise SystemExit(f"Missing BaldurTurnipGpu source: {path}")
        obj = output / (path.stem + ".o")
        cmd = build_compile_cmd(record, path, obj, includes, extra, c_only=c_only)
        res = subprocess.run(cmd, cwd=record["directory"], text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        (output / f"{path.stem}.log").write_text(res.stdout)
        if res.returncode:
            raise SystemExit(f"{path.name} compile failed:\n{res.stdout[-6000:]}")
        target.check_object(obj.read_bytes(), path.name)
        if path.name == "BaldurTurnipAccel.cpp":
            late = obj.with_suffix(".late.o")
            defer_constructor(obj, late, "__GLOBAL__sub_I_BaldurTurnipAccel.cpp")
            target.check_object(late.read_bytes(), path.name + " deferred")
            obj = late
        objects.append(obj)

    coalesce_weak_for_fixup_chains(tree, output, objects, "baldur-turnip-gpu")
    move_rodata_to_data_const(objects, "baldur-turnip-gpu")
    pack_archive_and_invalidate(tree, output / "libBaldurTurnipGpu.a", objects, "turnip-gpu")


if __name__ == "__main__":
    main()
