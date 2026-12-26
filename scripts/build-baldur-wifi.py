#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build BALDUR (TB323FU / SM8850P) WCN7860 "Peach" PCIe0 Wi-Fi static kernel
archive (libBaldurWifi.a).

Links cleanly against ArmSmmu4K* already compiled in libBaldurA840.a and
native_ufs_part_* in libBaldurSourceStorage.a, with zero IONetworkingFamily
link symbols (runtime-adopted IOEthernetController/IOEthernetInterface via
scripts/net-ether-26C5035r.json).
"""
from __future__ import annotations

import concurrent.futures
import json
import os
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
    pack_archive_and_invalidate,
    resolve_context,
)


def emit_wifi_slots(device: Path, gen_dir: Path) -> None:
    abi = json.loads((device / "scripts/net-ether-26C5035r.json").read_text(encoding="utf-8"))
    b = abi["bindings"]
    ctrl_divs = ", ".join(f"{int(d, 16):#06x}" for _, d in abi["slots"])
    iface_divs = ", ".join(f"{int(d, 16):#06x}" for _, d in abi["interface_slots"])
    (gen_dir / "BaldurWifiSlots.h").write_text(
        "#pragma once\n"
        "#include <stdint.h>\n"
        f'#define BALDUR_WIFI_METACLASS_VA {int(b["__ZN20IOEthernetController10gMetaClassE"], 16):#x}ULL\n'
        f'#define BALDUR_WIFI_VTABLE_VA {int(abi["vtable"], 16):#x}ULL\n'
        f'#define BALDUR_WIFI_C2_VA {int(b["__ZN20IOEthernetControllerC2EPK11OSMetaClass"], 16):#x}ULL\n'
        f'#define BALDUR_WIFI_INSTANCE_SIZE {int(abi["instance_size"], 16):#x}U\n'
        f'#define BALDUR_WIFI_SLOT_COUNT {len(abi["slots"])}U\n'
        f'#define BALDUR_WIFI_IFACE_METACLASS_VA {int(b["__ZN19IOEthernetInterface10gMetaClassE"], 16):#x}ULL\n'
        f'#define BALDUR_WIFI_IFACE_VTABLE_VA {int(abi["interface_vtable"], 16):#x}ULL\n'
        f'#define BALDUR_WIFI_IFACE_C2_VA {int(b["__ZN19IOEthernetInterfaceC2EPK11OSMetaClass"], 16):#x}ULL\n'
        f'#define BALDUR_WIFI_IFACE_INSTANCE_SIZE {int(abi["interface_instance_size"], 16):#x}U\n'
        f'#define BALDUR_WIFI_IFACE_SLOT_COUNT {len(abi["interface_slots"])}U\n'
        f'#define BALDUR_WIFI_SET_SUBTYPE_VA {int(b["__ZN18IONetworkInterface19setInterfaceSubTypeEj"], 16):#x}ULL\n'
        f'#define BALDUR_WIFI_SET_FLAGS_VA {int(b["__ZN18IONetworkInterface8setFlagsEtt"], 16):#x}ULL\n'
        f'#define BALDUR_WIFI_MED_CREATE_VA {int(b["__ZN15IONetworkMedium6mediumEjyjjPKc"], 16):#x}ULL\n'
        f'#define BALDUR_WIFI_MED_ADD_VA {int(b["__ZN15IONetworkMedium9addMediumEP12OSDictionaryPKS_"], 16):#x}ULL\n'
        f'#define BALDUR_WIFI_PUB_MED_VA {int(b["__ZN19IONetworkController23publishMediumDictionaryEPK12OSDictionary"], 16):#x}ULL\n'
        f'static const uint16_t baldur_wifi_slot_diversity[{len(abi["slots"])}] = {{ {ctrl_divs} }};\n'
        f'static const uint16_t baldur_wifi_iface_slot_diversity[{len(abi["interface_slots"])}] = {{ {iface_divs} }};\n',
        encoding="utf-8",
    )


def main() -> None:
    device, tree, framework, _ = resolve_context()
    target = load_helper("kernel_target", framework / "scripts/kernel_target.py")
    c_record = load_compile_record(tree, "bsd/DEVELOPMENT/bsd_init.o.json")
    cxx_record = load_compile_record(tree, "iokit/DEVELOPMENT/IOPlatformExpert.cpo.json")

    src_dir = device / "package/BaldurWifi"
    vendor_dir = src_dir / "vendor"
    a840_vendor = device / "package/BaldurA840/vendor"
    for d in (src_dir, vendor_dir, a840_vendor):
        if not d.is_dir():
            raise SystemExit(f"Missing BaldurWifi directory: {d}")

    output = tree / "build/baldur-wifi"
    gen_dir = output / "gen"
    gen_dir.mkdir(parents=True, exist_ok=True)
    emit_wifi_slots(device, gen_dir)

    includes = [
        gen_dir,
        src_dir,
        vendor_dir,
        a840_vendor,
        tree / ".cache/xnu-work/osfmk",
        tree / ".cache/xnu-work/libkern",
    ]
    c_flags = [
        "-Os",
        "-Wno-sign-conversion",
        "-Wno-shorten-64-to-32",
        "-Wno-missing-field-initializers",
        "-Wno-unused-function",
        "-Wno-shadow",
    ]
    cxx_flags = [
        "-Os",
        "-Dconstinit=",
        "-Wno-sign-conversion",
        "-Wno-shorten-64-to-32",
        "-Wno-missing-field-initializers",
        "-Wno-unused-function",
    ]

    vendor_c = [
        "FatVolume.c",
        "PeachMhiFirmware.c",
        "PeachMhiHost.c",
        "PeachWlfw.c",
        "PeachCe.c",
        "PeachHtc.c",
        "PeachHtt.c",
        "PeachWmi.c",
        "PeachSrng.c",
        "PeachRx.c",
        "PeachTx.c",
        "PeachStation.c",
        "PeachRsn.c",
    ]

    jobs: list[tuple[dict, Path, Path, list[str], bool]] = [
        (c_record, vendor_dir / name, output / (Path(name).stem + ".o"), c_flags, True)
        for name in vendor_c
    ]
    jobs += [
        (c_record, src_dir / "BaldurWifiFirmware.c", output / "BaldurWifiFirmware.o", c_flags, True),
        (c_record, src_dir / "BaldurWifiCore.c", output / "BaldurWifiCore.o", c_flags, True),
        (cxx_record, src_dir / "BaldurWifiNet.cpp", output / "BaldurWifiNet.o", cxx_flags, False),
    ]

    for _, src_path, _, _, _ in jobs:
        if not src_path.is_file():
            raise SystemExit(f"Missing BaldurWifi source: {src_path}")

    def compile_one(item: tuple[dict, Path, Path, list[str], bool]) -> tuple[Path, Path]:
        record, src, obj, extra, c_only = item
        cmd = build_compile_cmd(record, src, obj, includes, extra, c_only=c_only)
        res = subprocess.run(cmd, cwd=record["directory"], text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        (output / f"{src.stem}.log").write_text(res.stdout)
        if res.returncode:
            raise SystemExit(f"{src.name} compile failed:\n{res.stdout[-6000:]}")
        target.check_object(obj.read_bytes(), src.name)
        return src, obj

    deferred = {"BaldurWifiNet.cpp": "__GLOBAL__sub_I_BaldurWifiNet.cpp"}
    max_workers = int(os.environ.get("JOBS", "4"))
    objects: list[Path] = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, max_workers)) as pool:
        for src, obj in pool.map(compile_one, jobs):
            if src.name in deferred:
                late = obj.with_suffix(".late.o")
                defer_constructor(obj, late, deferred[src.name])
                target.check_object(late.read_bytes(), src.name + " deferred")
                obj = late
            objects.append(obj)

    coalesce_weak_for_fixup_chains(tree, output, objects, "baldur-wifi")
    pack_archive_and_invalidate(tree, output / "libBaldurWifi.a", objects, "wifi")


if __name__ == "__main__":
    main()
