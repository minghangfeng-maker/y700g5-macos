#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build signed macOS 27.3 (26C5035r) QcaBluetooth userland for baldur (TB323FU).

Runs on a macOS 26 host with Xcode 26.6 + pinned .work/UniXNU and .work/QcaBluetooth:
  1. configures + fetches the locked 26C5035r OS disk image via UniXNU;
  2. attaches the OS disk image read-only and extracts usr/sbin/bluetoothd;
  3. runs QcaBluetooth/tools/build-userland.py --os macos27 --pagesize 4096 to
     produce signed arm64e bin/bluetoothd, bin/BlueTool, lib/QcaBTType0.dylib;
  4. packages them + report.json into baldur-bt-userland.tar.gz for age
     encryption by the workflow (no plaintext Apple binary leaves the runner).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import plistlib
import shutil
import subprocess
import sys
import tarfile
import tempfile
from pathlib import Path

try:
    import tomllib
except ModuleNotFoundError:  # pragma: no cover
    import tomli as tomllib  # type: ignore

ROOT = Path(__file__).resolve().parents[1]
LOCK = json.loads((ROOT / "upstream.lock.json").read_text(encoding="utf-8"))
WORK_UX = ROOT / ".work/UniXNU"
WORK_QCA = ROOT / ".work/QcaBluetooth"


def run(cmd: list[str], *, cwd: Path | None = None) -> None:
    print("+", " ".join(str(c) for c in cmd), flush=True)
    subprocess.run([str(c) for c in cmd], cwd=cwd, check=True)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def extract_bluetoothd_from_dmg(dmg_path: Path, dst_path: Path) -> None:
    """Attach the OS disk image read-only and copy usr/sbin/bluetoothd."""
    with tempfile.TemporaryDirectory(prefix="baldur-os-mnt-") as td:
        mnt_root = Path(td)
        attached = plistlib.loads(subprocess.check_output([
            "hdiutil", "attach", "-readonly", "-nobrowse", "-noverify",
            "-mountrandom", str(mnt_root), "-plist", str(dmg_path),
        ]))
        entities = attached.get("system-entities", [])
        if not entities:
            raise SystemExit(f"hdiutil attach returned no entities for {dmg_path}")
        whole_dev = min((e["dev-entry"] for e in entities if e.get("dev-entry")), key=len)
        try:
            found: Path | None = None
            for entity in entities:
                mp = entity.get("mount-point")
                if not mp:
                    continue
                cand = Path(mp) / "usr/sbin/bluetoothd"
                if cand.is_file():
                    found = cand
                    break
            if found is None:
                raise SystemExit(f"usr/sbin/bluetoothd not found in mounted {dmg_path}")
            shutil.copyfile(found, dst_path)
            print(f"Extracted {found} -> {dst_path} ({dst_path.stat().st_size} B)")
        finally:
            subprocess.run(["hdiutil", "detach", "-force", whole_dev], check=False)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=ROOT / "out/bt-stage")
    ap.add_argument("--qca-dir", type=Path, default=WORK_QCA)
    ap.add_argument("--pagesize", choices=("4096", "16384"), default="4096")
    args = ap.parse_args()

    out_dir = args.out.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    qca_dir = args.qca_dir.resolve()
    build_tool = qca_dir / "tools/build-userland.py"
    if not build_tool.is_file():
        raise SystemExit(f"Missing QcaBluetooth build-userland.py at {build_tool}")
    if not (WORK_UX / "unixnu").is_file():
        raise SystemExit(f"Missing pinned UniXNU checkout at {WORK_UX}")

    board = tomllib.loads((ROOT / "board.toml").read_text(encoding="utf-8"))
    os_profile = LOCK["os_profile"]
    defconfig = board["kernel"]["defconfig"]

    run(["./unixnu", "defconfig", defconfig, "-D", str(ROOT), "--os", os_profile], cwd=WORK_UX)
    run(["./unixnu", "fetch", "-D", str(ROOT), "--os", os_profile], cwd=WORK_UX)

    sys.path.insert(0, str(WORK_UX / "scripts"))
    from unixnu.cli import parser as ux_parser  # type: ignore
    from unixnu.config import Context  # type: ignore
    from unixnu.ipsw import Ipsw  # type: ignore

    ctx_args = ux_parser().parse_args([
        "build", "userdata", "-D", str(ROOT), "--os", os_profile, "-j", "4",
    ])
    ctx = Context(ctx_args)
    ctx.tree.mkdir(parents=True, exist_ok=True)
    source = Ipsw(ctx)
    os_win = next((w for w in ctx.board["userdata"]["windows"] if w["name"] == "OS"), None)
    if os_win is None:
        raise SystemExit("OS window not found in board userdata config")

    dmg_path = source.disk_image(os_win["component"])
    print(f"Resolved OS disk image: {dmg_path} ({dmg_path.stat().st_size} B)")

    with tempfile.TemporaryDirectory(prefix="baldur-bt-in-") as td:
        orig_btd = Path(td) / "bluetoothd"
        extract_bluetoothd_from_dmg(dmg_path, orig_btd)

        userland_dir = out_dir / "userland"
        if userland_dir.exists():
            shutil.rmtree(userland_dir)
        run([
            sys.executable, str(build_tool), str(userland_dir),
            "--os", "macos27",
            "--bluetoothd", str(orig_btd),
            "--pagesize", args.pagesize,
        ])

    required_rels = ("bin/bluetoothd", "bin/BlueTool", "lib/QcaBTType0.dylib", "report.json")
    for rel in required_rels:
        p = userland_dir / rel
        if not p.is_file():
            raise SystemExit(f"Missing QcaBluetooth userland output: {p}")

    report = json.loads((userland_dir / "report.json").read_text(encoding="utf-8"))
    for rel in ("bin/bluetoothd", "bin/BlueTool", "lib/QcaBTType0.dylib"):
        entry = (report.get("files") or {}).get(rel) or {}
        cdhash = entry.get("cdhash", "")
        if len(cdhash) != 40 or any(c not in "0123456789abcdef" for c in cdhash):
            raise SystemExit(f"Invalid CDHash in report.json for {rel}: {cdhash!r}")

    tar_path = out_dir / "baldur-bt-userland.tar.gz"
    with tarfile.open(tar_path, "w:gz") as tf:
        for rel in required_rels:
            tf.add(userland_dir / rel, arcname=rel)

    safe_report = {
        "built": report.get("built"),
        "target": report.get("target"),
        "native_input_sha256": report.get("native_input_sha256"),
        "native_uuid": report.get("native_uuid"),
        "native_entitlements_preserved": report.get("native_entitlements_preserved"),
        "native_entitlement_count": report.get("native_entitlement_count"),
        "files": report.get("files"),
    }
    summary = {
        "os_profile": os_profile,
        "pagesize": int(args.pagesize),
        "tarball": tar_path.name,
        "tarball_bytes": tar_path.stat().st_size,
        "tarball_sha256": sha256_file(tar_path),
        "userland_report": safe_report,
    }
    summary_path = out_dir / "bt-userland-report.json"
    summary_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"Bluetooth userland bundle OK: {tar_path} ({summary['tarball_bytes']} B)")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
