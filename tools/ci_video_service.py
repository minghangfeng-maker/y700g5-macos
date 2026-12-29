#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build and 4K arm64e ad-hoc sign the macOS 27.3 BaldurVideoService.bundle
VideoToolbox sandbox decoder plug-in (from userland/video-service/BaldurVideoService.cpp).

Produces under --out:
  - Library/Video/Plug-Ins/BaldurVideoService.bundle/Contents/Info.plist
  - Library/Video/Plug-Ins/BaldurVideoService.bundle/Contents/MacOS/BaldurVideoService (4K arm64e signed)
  - Library/Video/Plug-Ins/BaldurVideoService.bundle/Contents/_CodeSignature/CodeResources
  - report.json (CDHash + SHA-256 manifest)
  - baldur-video-service.tar.gz (ready for pack-m3-stage2-boot.py / pack-esp-payload.py --video-service-dir)
"""
from __future__ import annotations

import argparse
import hashlib
import json
import plistlib
import re
import shutil
import subprocess
import tarfile
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
VIDEO_DIR = ROOT / "package/BaldurMacos27Services/video"
VIDEO_VT_DIR = VIDEO_DIR / "vt"
SERVICE_DIR = ROOT / "userland/video-service"

NAME = "BaldurVideoService"
BUNDLE_ID = "org.unixnu.baldur.video.service"
FACTORY = "BaldurVideoServiceCreateInstance"
# Below the host paravirtualization driver's rating (400), so unsandboxed/in-process
# clients keep using the host directly while VTDecoderXPCService selects this plug-in.
RATING = 300


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def run(cmd: list[str], **kwargs) -> subprocess.CompletedProcess[str]:
    print("+", " ".join(str(c) for c in cmd), flush=True)
    return subprocess.run([str(c) for c in cmd], check=True, text=True, **kwargs)


def host_inventory(work: Path) -> list[dict]:
    """Compile and execute userland/video-service/inventory.cpp on the host to obtain
    the exact 4-codec inventory advertised by BaldurVideoVTHost.cpp."""
    work.mkdir(parents=True, exist_ok=True)
    tool = work / "baldur-video-service-inventory"
    subprocess.run(
        [
            "c++",
            "-std=c++17",
            "-O1",
            "-I",
            str(VIDEO_DIR),
            "-I",
            str(VIDEO_VT_DIR),
            str(SERVICE_DIR / "inventory.cpp"),
            "-o",
            str(tool),
        ],
        check=True,
    )
    raw = subprocess.run([str(tool)], check=True, stdout=subprocess.PIPE).stdout
    return plistlib.loads(raw)


def build_info_plist(inventory: list[dict], min_sys_ver: str = "27.0") -> dict:
    """Construct BaldurVideoService.bundle Contents/Info.plist (omitting VTAllowSandboxedDecode)."""
    implementations = [
        {
            "CMClassID": "com.apple.videotoolbox.videodecoder",
            "CMClassImplementationID": f"{BUNDLE_ID}.{item['Codec']}",
            "CMClassImplementationName": item["Entry"]["CMClassImplementationName"] + " service",
            "CMClassImplementationVersion": 1,
            "CMExecutableArchitectures": ["arm64e"],
            "CMFactoryFunction": FACTORY,
            "CMMatchingInfo": {
                "VTCodecType": item["Entry"]["VTCodecType"],
                "VTDecoderCapabilities": item["Entry"]["VTDecoderCapabilities"],
                "VTIsHardwareAccelerated": True,
                "VTRating": RATING,
            },
        }
        for item in inventory
    ]
    return {
        "CFBundleDevelopmentRegion": "en",
        "CFBundleExecutable": NAME,
        "CFBundleIdentifier": BUNDLE_ID,
        "CFBundleInfoDictionaryVersion": "6.0",
        "CFBundleName": NAME,
        "CFBundlePackageType": "BNDL",
        "CFBundleShortVersionString": "1.0",
        "CFBundleSupportedPlatforms": ["MacOSX"],
        "CFBundleVersion": "1",
        "CMClassImplementations": implementations,
        "LSMinimumSystemVersion": min_sys_ver,
    }


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True, help="Output staging directory")
    ap.add_argument("--target", default="arm64e-apple-macos27.0")
    ap.add_argument("--pagesize", type=int, default=4096)
    args = ap.parse_args()

    out = args.out.resolve()
    shutil.rmtree(out, ignore_errors=True)
    bundle_rel = Path(f"Library/Video/Plug-Ins/{NAME}.bundle")
    bundle = out / bundle_rel
    contents = bundle / "Contents"
    macos_dir = contents / "MacOS"
    macos_dir.mkdir(parents=True, exist_ok=True)

    m_ver = re.search(r"macos([0-9.]+)", args.target)
    min_sys_ver = m_ver.group(1) if m_ver else "27.0"

    with tempfile.TemporaryDirectory(prefix="baldur-video-service-") as tmp:
        inv = host_inventory(Path(tmp))
    if len(inv) != 4:
        raise SystemExit(f"ERROR: expected 4 video codecs in inventory, got {len(inv)}")

    info_path = contents / "Info.plist"
    info_path.write_bytes(plistlib.dumps(build_info_plist(inv, min_sys_ver=min_sys_ver)))
    info_path.chmod(0o644)

    mac_sdk = run(["xcrun", "--sdk", "macosx", "--show-sdk-path"], capture_output=True).stdout.strip()
    executable = macos_dir / NAME
    run(
        [
            "xcrun",
            "clang++",
            "-target",
            args.target,
            "-isysroot",
            mac_sdk,
            "-std=c++17",
            "-fno-exceptions",
            "-fno-rtti",
            "-I",
            str(VIDEO_DIR),
            "-I",
            str(VIDEO_VT_DIR),
            "-O2",
            "-g0",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-bundle",
            "-fvisibility=hidden",
            "-framework",
            "VideoToolbox",
            "-framework",
            "CoreFoundation",
            str(SERVICE_DIR / f"{NAME}.cpp"),
            "-o",
            str(executable),
        ]
    )
    executable.chmod(0o755)

    run(
        [
            "codesign",
            "--force",
            "--sign",
            "-",
            "--pagesize",
            str(args.pagesize),
            "--identifier",
            BUNDLE_ID,
            str(bundle),
        ]
    )
    run(["codesign", "--verify", "--strict", str(bundle)])
    detail = run(["codesign", "--display", "--verbose=4", str(bundle)], capture_output=True).stderr
    match = re.search(r"^CDHash=([0-9a-f]{40})$", detail, re.M)
    if not match:
        raise SystemExit(f"ERROR: signed {NAME}.bundle has no CDHash")
    cdhash = match.group(1)

    staged_rels = sorted(p.relative_to(out).as_posix() for p in bundle.rglob("*") if p.is_file())
    report = {
        "built": True,
        "target": args.target,
        "pagesize": args.pagesize,
        "cdhash": cdhash,
        "codecs": [item["Codec"] for item in inv],
        "files": {
            rel: {
                "size": (out / rel).stat().st_size,
                "sha256": sha256_bytes((out / rel).read_bytes()),
                **({"cdhash": cdhash} if rel.endswith(f"/MacOS/{NAME}") else {}),
            }
            for rel in staged_rels
        },
    }
    report_path = out / "report.json"
    report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    tar_path = out / "baldur-video-service.tar.gz"
    with tarfile.open(tar_path, "w:gz") as tf:
        for rel in [*staged_rels, "report.json"]:
            tf.add(out / rel, arcname=rel)

    print(
        f"[*] Staged macOS 27.3 VideoToolbox sandbox plug-in: {tar_path} "
        f"({tar_path.stat().st_size} B, CDHash {cdhash})",
        flush=True,
    )


if __name__ == "__main__":
    main()
