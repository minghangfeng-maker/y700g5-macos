#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build BALDUR (TB323FU / SM8850P) Novatek NT36536 SPI touchscreen + runtime-adopted
IOHIDDevice static kernel archive (libBaldurTouch.a).
"""
from __future__ import annotations

import concurrent.futures
import os
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from baldur_archive_util import (
    build_compile_cmd,
    coalesce_weak_for_fixup_chains,
    load_compile_record,
    load_helper,
    pack_archive_and_invalidate,
    resolve_context,
)
from baldur_hid_abi import emit_hid_slots


def main() -> None:
    device, tree, framework, lock = resolve_context()
    target = load_helper("kernel_target", framework / "scripts/kernel_target.py")
    c_record = load_compile_record(tree, "bsd/DEVELOPMENT/bsd_init.o.json")
    cxx_record = load_compile_record(tree, "iokit/DEVELOPMENT/IOPlatformExpert.cpo.json")

    src_dir = device / "package/BaldurTouch"
    if not src_dir.is_dir():
        raise SystemExit(f"Missing BaldurTouch sources under {src_dir}")

    svc_dir = device / "package/BaldurMacos27Services"
    if not (svc_dir / "BaldurAddonFw.h").is_file():
        raise SystemExit(f"Missing BaldurAddonFw.h under {svc_dir}")

    output = tree / "build/baldur-touch"
    gen_dir = output / "gen"
    gen_dir.mkdir(parents=True, exist_ok=True)
    emit_hid_slots(framework, device, lock, gen_dir / "BaldurHidSlots.h")

    includes = [
        gen_dir,
        src_dir,
        svc_dir,
        tree / ".cache/xnu-work/osfmk",
        tree / ".cache/xnu-work/libkern",
    ]
    c_flags = [
        "-Os",
        "-Wno-sign-conversion",
        "-Wno-shorten-64-to-32",
        "-Wno-missing-field-initializers",
        "-Wno-unused-function",
    ]
    cxx_flags = [
        "-Os",
        "-Dconstinit=",
        "-Wno-sign-conversion",
        "-Wno-shorten-64-to-32",
        "-Wno-missing-field-initializers",
        "-Wno-unused-function",
    ]

    jobs = [
        (c_record, src_dir / "BaldurGeniSpi.c", output / "BaldurGeniSpi.o", c_flags, True),
        (cxx_record, src_dir / "BaldurHidDevice.cpp", output / "BaldurHidDevice.o", cxx_flags, False),
        (cxx_record, src_dir / "BaldurKbd.cpp", output / "BaldurKbd.o", cxx_flags, False),
        (cxx_record, src_dir / "BaldurTouch.cpp", output / "BaldurTouch.o", cxx_flags, False),
    ]
    for _, src_path, _, _, _ in jobs:
        if not src_path.is_file():
            raise SystemExit(f"Missing BaldurTouch source: {src_path}")

    def compile_one(item):
        record, src, obj, extra, c_only = item
        cmd = build_compile_cmd(record, src, obj, includes, extra, c_only=c_only)
        res = subprocess.run(cmd, cwd=record["directory"], text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        (output / f"{src.stem}.log").write_text(res.stdout)
        if res.returncode:
            raise SystemExit(f"{src.name} compile failed:\n{res.stdout[-6000:]}")
        target.check_object(obj.read_bytes(), src.name)
        return obj

    max_workers = int(os.environ.get("JOBS", "4"))
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, max_workers)) as pool:
        objects = list(pool.map(compile_one, jobs))

    coalesce_weak_for_fixup_chains(tree, output, objects, "baldur-touch")
    pack_archive_and_invalidate(tree, output / "libBaldurTouch.a", objects, "touch")


if __name__ == "__main__":
    main()
