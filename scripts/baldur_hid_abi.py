#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Extract 26C5035r IOHIDDevice vtable ABI from the pinned IPSW kernelcache at build time."""
from __future__ import annotations

import hashlib
import struct
import sys
from pathlib import Path


REQUIRED_SLOTS = {
    "BALDUR_HID_SLOT_GET_METACLASS": "12getMetaClassEv",
    "BALDUR_HID_SLOT_NEW_TRANSPORT": "18newTransportStringEv",
    "BALDUR_HID_SLOT_NEW_MANUF": "21newManufacturerStringEv",
    "BALDUR_HID_SLOT_NEW_PRODUCT": "16newProductStringEv",
    "BALDUR_HID_SLOT_NEW_VID": "17newVendorIDNumberEv",
    "BALDUR_HID_SLOT_NEW_PID": "18newProductIDNumberEv",
    "BALDUR_HID_SLOT_NEW_LOCATION": "19newLocationIDNumberEv",
    "BALDUR_HID_SLOT_NEW_USAGE_PAGE": "25newPrimaryUsagePageNumberEv",
    "BALDUR_HID_SLOT_NEW_USAGE": "21newPrimaryUsageNumberEv",
    "BALDUR_HID_SLOT_NEW_COUNTRY_CODE": "20newCountryCodeNumberEv",
    "BALDUR_HID_SLOT_GET_REPORT": "9getReportEP18IOMemoryDescriptor15IOHIDReportTypej",
    "BALDUR_HID_SLOT_SET_REPORT": "9setReportEP18IOMemoryDescriptor15IOHIDReportTypej",
}


def find_kernelcache(framework: Path, device: Path, lock: dict) -> Path:
    pinned = lock["ipsw"]["kernelcache_sha256"]
    # Fast path: scan already-decompressed kernelcache in framework out/ipsw or .cache
    for pattern in ("kernelcache.decompressed", "*kernelcache*"):
        for candidate in framework.rglob(pattern):
            if candidate.is_file() and candidate.stat().st_size > 20 * 1024 * 1024:
                if hashlib.sha256(candidate.read_bytes()).hexdigest() == pinned:
                    return candidate

    # Fallback: ask UniXNU's Ipsw helper to decompress/verify it cleanly
    sys.path.insert(0, str(framework / "scripts"))
    from unixnu.cli import parser as ux_parser  # type: ignore
    from unixnu.config import Context  # type: ignore
    from unixnu.ipsw import Ipsw, kernelcache  # type: ignore

    ctx_args = ux_parser().parse_args(
        ["build", "kernel", "-D", str(device), "--os", lock["os_profile"]]
    )
    ctx = Context(ctx_args)
    kc_path = kernelcache(ctx, Ipsw(ctx))
    if hashlib.sha256(kc_path.read_bytes()).hexdigest() != pinned:
        raise SystemExit(f"Kernelcache {kc_path} does not match pinned sha256 {pinned}")
    return kc_path


def emit_hid_slots(framework: Path, device: Path, lock: dict, out_header: Path) -> None:
    kc_path = find_kernelcache(framework, device, lock)
    sys.path.insert(0, str(framework / "kits/XnuPrelink"))
    import kc_image  # type: ignore

    data = kc_path.read_bytes()
    img = kc_image.Image(data)
    if "com.apple.iokit.IOHIDFamily" not in img.entries:
        raise SystemExit("com.apple.iokit.IOHIDFamily missing from kernelcache fileset")

    _, hid_off = img.entries["com.apple.iokit.IOHIDFamily"]
    hid = kc_image.Image(data, hid_off)

    # Build symbol lookup: name -> va (IOHIDFamily) and va -> name (all entries, kernel first)
    hid_syms_by_name: dict[str, int] = {}
    for va, names in hid.symbols().items():
        for name in names:
            hid_syms_by_name.setdefault(name, va)

    sym_of_va: dict[int, str] = {}
    ordered_entries = ["com.apple.kernel"] + [e for e in img.entries if e != "com.apple.kernel"]
    for ename in ordered_entries:
        if ename not in img.entries:
            continue
        _, eoff = img.entries[ename]
        eimg = kc_image.Image(data, eoff)
        for va, names in eimg.symbols().items():
            if va not in sym_of_va and names:
                sym_of_va[va] = names[0]

    for req_sym in (
        "__ZN11IOHIDDevice10gMetaClassE",
        "__ZTV11IOHIDDevice",
        "__ZN11IOHIDDeviceC2EPK11OSMetaClass",
        "__ZN11IOHIDDevice9MetaClassC2Ev",
    ):
        if req_sym not in hid_syms_by_name:
            raise SystemExit(f"Missing {req_sym} in IOHIDFamily")

    meta_va = hid_syms_by_name["__ZN11IOHIDDevice10gMetaClassE"]
    vtable_va = hid_syms_by_name["__ZTV11IOHIDDevice"] + 16
    c2_va = hid_syms_by_name["__ZN11IOHIDDeviceC2EPK11OSMetaClass"]
    meta_c2_va = hid_syms_by_name["__ZN11IOHIDDevice9MetaClassC2Ev"]

    # Decode instance size from IOHIDDevice::MetaClass::MetaClass(): movz w3, #imm16
    meta_c2_off = img.offset(meta_c2_va, 128)
    inst_size = 0
    for i in range(32):
        (word,) = struct.unpack_from("<I", data, meta_c2_off + 4 * i)
        if (word & 0xFFE0001F) == 0x52800003:
            inst_size = (word >> 5) & 0xFFFF
            break
    if not inst_size:
        raise SystemExit("Failed to decode IOHIDDevice instance size from MetaClass::C2")

    fixups = img.fixups()
    divs: list[int] = []
    slot_syms: list[str] = []
    for slot in range(512):
        site = vtable_va + 8 * slot
        entry = fixups.get(site)
        if entry is None:
            break
        target, auth, key, diversity, addr_div = entry
        if not (auth and addr_div and key == 0 and diversity is not None):
            raise SystemExit(
                f"IOHIDDevice slot {slot} at {site:#x} has unexpected fixup auth={auth} key={key} addr_div={addr_div}"
            )
        divs.append(diversity)
        slot_syms.append(sym_of_va.get(target, f"+{target:#x}"))

    if len(divs) < 280:
        raise SystemExit(f"IOHIDDevice vtable unexpectedly short: {len(divs)} slots")

    resolved: dict[str, int] = {}
    for macro, suffix in REQUIRED_SLOTS.items():
        matches = [idx for idx, s in enumerate(slot_syms) if s.endswith(suffix)]
        if len(matches) != 1:
            raise SystemExit(
                f"Expected 1 slot matching *{suffix} in IOHIDDevice, got {matches}: {[slot_syms[m] for m in matches]}"
            )
        resolved[macro] = matches[0]

    # newReportDescriptor() is the sole pure-virtual slot (= 0) in IOHIDDevice.
    pure_slots = [idx for idx, s in enumerate(slot_syms) if "cxa_pure_virtual" in s]
    if len(pure_slots) != 1:
        raise SystemExit(f"Expected 1 pure-virtual slot (newReportDescriptor) in IOHIDDevice, got {pure_slots}")
    resolved["BALDUR_HID_SLOT_NEW_DESC"] = pure_slots[0]

    # handleReport(IOMemoryDescriptor *, IOHIDReportType, IOOptionBits) sits right after newReportDescriptor().
    hr_matches = [idx for idx, s in enumerate(slot_syms) if "12handleReportEP18IOMemoryDescriptor" in s]
    if len(hr_matches) != 1:
        raise SystemExit(
            f"Expected 1 handleReport slot in IOHIDDevice, got {hr_matches}: {[slot_syms[m] for m in hr_matches]}"
        )
    resolved["BALDUR_HID_SLOT_HANDLE_REPORT"] = hr_matches[0]

    div_str = ", ".join(f"{d:#06x}" for d in divs)
    lines = [
        "#pragma once",
        "#include <stdint.h>",
        f"#define BALDUR_HID_METACLASS_VA {meta_va:#x}ULL",
        f"#define BALDUR_HID_VTABLE_VA {vtable_va:#x}ULL",
        f"#define BALDUR_HID_C2_VA {c2_va:#x}ULL",
        f"#define BALDUR_HID_INSTANCE_SIZE {inst_size:#x}U",
        f"#define BALDUR_HID_SLOT_COUNT {len(divs)}U",
    ]
    for macro, idx in resolved.items():
        lines.append(f"#define {macro} {idx}U")
    lines.append(f"static const uint16_t baldur_hid_slot_diversity[{len(divs)}] = {{ {div_str} }};")
    out_header.write_text("\n".join(lines) + "\n")
    print(
        f"Extracted 26C5035r IOHIDDevice ABI: {len(divs)} slots, size={inst_size:#x}, "
        f"handleReport=slot {resolved['BALDUR_HID_SLOT_HANDLE_REPORT']}, "
        f"newReportDescriptor=slot {resolved['BALDUR_HID_SLOT_NEW_DESC']}"
    )
