#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build and 4K ad-hoc sign the macOS 27.3 unixnu-wpa_supplicant userland bundle
from the pinned UniXNU/Ath12kWifi component (following wuji build-wifi-userspace.py).

Produces under --out:
  - bin/unixnu-wpa_supplicant                         (0755, 4K arm64e signed)
  - etc/wifi/wpa_supplicant.conf                      (0644)
  - Library/LaunchDaemons/org.unixnu.wifi.supplicant.plist (0644)
  - report.json                                       (CDHash + SHA-256 manifest)
  - baldur-wifi-userland.tar.gz                       (ready for pack-m3-stage2-boot.py)
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import plistlib
import re
import shutil
import subprocess
import sys
import tarfile
from pathlib import Path


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def run(cmd: list[str], **kwargs) -> subprocess.CompletedProcess[str]:
    print("+", " ".join(str(c) for c in cmd), flush=True)
    return subprocess.run([str(c) for c in cmd], check=True, text=True, **kwargs)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--component", type=Path, required=True, help="Path to Ath12kWifi checkout")
    ap.add_argument("--out", type=Path, required=True, help="Output staging directory")
    ap.add_argument("--jobs", type=int, default=max(1, os.cpu_count() or 4))
    args = ap.parse_args()

    component = args.component.resolve()
    out = args.out.resolve()
    if not (component / "tools/build-supplicant.py").is_file():
        raise SystemExit(f"ERROR: Ath12kWifi build-supplicant.py not found under {component}")

    shutil.rmtree(out, ignore_errors=True)
    for rel in ("bin", "etc/wifi", "Library/LaunchDaemons"):
        (out / rel).mkdir(parents=True, exist_ok=True)

    # Prefer Apple Xcode clang (for arm64e-apple-macos27.0) over Homebrew LLVM on PATH.
    build_env = os.environ.copy()
    xcrun_clang = run(["xcrun", "-f", "clang"], capture_output=True).stdout.strip()
    if xcrun_clang:
        xcode_bin = str(Path(xcrun_clang).parent)
        build_env["PATH"] = f"{xcode_bin}:/usr/bin:{build_env.get('PATH', '')}"

    run(
        [
            sys.executable,
            str(component / "tools/build-supplicant.py"),
            "--target",
            "macos",
            "--jobs",
            str(args.jobs),
        ],
        env=build_env,
    )

    built_bin = component / "out/wpa-macos/bin/wpa_supplicant"
    if not built_bin.is_file():
        raise SystemExit(f"ERROR: built wpa_supplicant missing at {built_bin}")

    binary = out / "bin/unixnu-wpa_supplicant"
    shutil.copy2(built_bin, binary)
    binary.chmod(0o755)
    run(["strip", "-S", str(binary)])

    entitlements = out / "entitlements.plist"
    entitlements.write_bytes(plistlib.dumps({}))
    run([
        "codesign",
        "--force",
        "--sign",
        "-",
        "--pagesize",
        "4096",
        "--identifier",
        "org.unixnu.wifi.supplicant",
        "--entitlements",
        str(entitlements),
        str(binary),
    ])
    run(["codesign", "--verify", "--strict", str(binary)])
    detail = run(
        ["codesign", "--display", "--verbose=4", str(binary)],
        capture_output=True,
    ).stderr
    match = re.search(r"^CDHash=([0-9a-f]{40})$", detail, re.M)
    if not match:
        raise SystemExit("ERROR: signed unixnu-wpa_supplicant has no CDHash")
    cdhash = match.group(1)

    conf = out / "etc/wifi/wpa_supplicant.conf"
    conf.write_text("# Networks arrive from the native Wi-Fi control channel.\nap_scan=1\n", encoding="utf-8")
    conf.chmod(0o644)

    job = {
        "Label": "org.unixnu.wifi.supplicant",
        "ProgramArguments": [
            "/private/var/ngpu/bin/unixnu-wpa_supplicant",
            "-Dsheng",
            "-ien0",
            "-c/private/var/ngpu/etc/wifi/wpa_supplicant.conf",
            "-q",
            "-s",
        ],
        "RunAtLoad": True,
        "KeepAlive": True,
        "ThrottleInterval": 3,
        "UserName": "root",
        "Umask": 0o77,
        "ProcessType": "Interactive",
    }
    plist_path = out / "Library/LaunchDaemons/org.unixnu.wifi.supplicant.plist"
    plist_path.write_bytes(plistlib.dumps(job))
    plist_path.chmod(0o644)

    staged_rels = [
        "bin/unixnu-wpa_supplicant",
        "etc/wifi/wpa_supplicant.conf",
        "Library/LaunchDaemons/org.unixnu.wifi.supplicant.plist",
    ]
    supplicant_report = json.loads((component / "out/wpa-macos/report.json").read_text(encoding="utf-8"))
    report = {
        "built": True,
        "target": "macos27",
        "pagesize": 4096,
        "cdhash": cdhash,
        "daemons_prefix": "Library/LaunchDaemons",
        "files": {
            rel: {
                "size": (out / rel).stat().st_size,
                "sha256": sha256_bytes((out / rel).read_bytes()),
                **({"cdhash": cdhash} if rel == "bin/unixnu-wpa_supplicant" else {}),
            }
            for rel in staged_rels
        },
        "supplicant": {
            "target": supplicant_report.get("target"),
            "binary_sha256": supplicant_report.get("binary_sha256"),
            "prepare_script_sha256": supplicant_report.get("prepare_script_sha256"),
        },
    }
    report_path = out / "report.json"
    report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    tar_path = out / "baldur-wifi-userland.tar.gz"
    with tarfile.open(tar_path, "w:gz") as tf:
        for rel in [*staged_rels, "report.json"]:
            tf.add(out / rel, arcname=rel)

    print(
        f"[*] Staged macOS 27.3 Wi-Fi supplicant userland: {tar_path} "
        f"({tar_path.stat().st_size} B, CDHash {cdhash})",
        flush=True,
    )


if __name__ == "__main__":
    main()
