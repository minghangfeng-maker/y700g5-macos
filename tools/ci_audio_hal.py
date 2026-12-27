#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build and 4K ad-hoc sign the macOS 27.3 ShengAudio.driver CoreAudio HAL plug-in
(from package/BaldurMacos27Services/audio/hal/ShengAudioPlugIn.c).

Produces under --out:
  - Library/Audio/Plug-Ins/HAL/ShengAudio.driver/Contents/Info.plist
  - Library/Audio/Plug-Ins/HAL/ShengAudio.driver/Contents/MacOS/ShengAudio (4K arm64e signed)
  - report.json (CDHash + SHA-256 manifest)
  - baldur-audio-hal.tar.gz (ready for pack-m3-stage2-boot.py --audio-hal-dir)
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
AUDIO_DIR = ROOT / "package/BaldurMacos27Services/audio"
HAL_DIR = AUDIO_DIR / "hal"


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def run(cmd: list[str], **kwargs) -> subprocess.CompletedProcess[str]:
    print("+", " ".join(str(c) for c in cmd), flush=True)
    return subprocess.run([str(c) for c in cmd], check=True, text=True, **kwargs)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True, help="Output staging directory")
    ap.add_argument("--target", default="arm64e-apple-macos27.0")
    ap.add_argument("--pagesize", type=int, default=4096)
    args = ap.parse_args()

    out = args.out.resolve()
    shutil.rmtree(out, ignore_errors=True)
    bundle_rel = Path("Library/Audio/Plug-Ins/HAL/ShengAudio.driver")
    contents = out / bundle_rel / "Contents"
    macos_dir = contents / "MacOS"
    macos_dir.mkdir(parents=True, exist_ok=True)

    mac_sdk = run(["xcrun", "--sdk", "macosx", "--show-sdk-path"], capture_output=True).stdout.strip()
    executable = macos_dir / "ShengAudio"

    with tempfile.TemporaryDirectory(prefix="baldur-audio-hal-") as tmp:
        headers = Path(tmp) / "CoreAudio"
        headers.mkdir()
        for name in ("AudioServerPlugIn.h", "AudioHardwareBase.h", "AudioHardware.h"):
            (headers / name).symlink_to(
                Path(mac_sdk) / "System/Library/Frameworks/CoreAudio.framework/Headers" / name
            )
        run([
            "xcrun", "clang",
            "-target", args.target,
            "-isysroot", mac_sdk,
            "-I", tmp,
            "-I", str(AUDIO_DIR),
            "-O2", "-g0",
            "-Wall", "-Wextra", "-Werror",
            "-bundle", "-fvisibility=hidden",
            "-framework", "CoreFoundation",
            "-framework", "IOKit",
            str(HAL_DIR / "ShengAudioPlugIn.c"),
            "-o", str(executable),
        ])

    info = plistlib.loads((HAL_DIR / "Info.plist").read_bytes())
    info["CFBundleSupportedPlatforms"] = ["MacOSX"]
    info.pop("MinimumOSVersion", None)
    m_ver = re.search(r"macos([0-9.]+)", args.target)
    info["LSMinimumSystemVersion"] = m_ver.group(1) if m_ver else "27.0"
    info_path = contents / "Info.plist"
    info_path.write_bytes(plistlib.dumps(info))
    info_path.chmod(0o644)
    executable.chmod(0o755)

    bundle = out / bundle_rel
    run([
        "codesign", "--force", "--sign", "-",
        "--pagesize", str(args.pagesize),
        "--identifier", "org.unixnu.sheng.audio",
        str(bundle),
    ])
    run(["codesign", "--verify", "--strict", str(bundle)])
    detail = run(["codesign", "--display", "--verbose=4", str(bundle)], capture_output=True).stderr
    match = re.search(r"^CDHash=([0-9a-f]{40})$", detail, re.M)
    if not match:
        raise SystemExit("ERROR: signed ShengAudio.driver has no CDHash")
    cdhash = match.group(1)

    staged_rels = [
        f"{bundle_rel}/Contents/Info.plist",
        f"{bundle_rel}/Contents/MacOS/ShengAudio",
    ]
    report = {
        "built": True,
        "target": args.target,
        "pagesize": args.pagesize,
        "cdhash": cdhash,
        "files": {
            rel: {
                "size": (out / rel).stat().st_size,
                "sha256": sha256_bytes((out / rel).read_bytes()),
                **({"cdhash": cdhash} if rel.endswith("/ShengAudio") else {}),
            }
            for rel in staged_rels
        },
    }
    report_path = out / "report.json"
    report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    tar_path = out / "baldur-audio-hal.tar.gz"
    with tarfile.open(tar_path, "w:gz") as tf:
        for rel in [*staged_rels, "report.json"]:
            tf.add(out / rel, arcname=rel)

    print(
        f"[*] Staged macOS 27.3 CoreAudio HAL plug-in: {tar_path} "
        f"({tar_path.stat().st_size} B, CDHash {cdhash})",
        flush=True,
    )


if __name__ == "__main__":
    main()
