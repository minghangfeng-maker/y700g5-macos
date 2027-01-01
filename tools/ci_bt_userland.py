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
import re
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


_DISK_SLICE_RE = re.compile(r"^(/dev/r?disk\d+)(?:s\d+)+$")


def _whole_disk_dev(dev: str) -> str:
    m = _DISK_SLICE_RE.match(dev)
    return m.group(1) if m else dev


def _attached_whole_devs(info: dict) -> set[str]:
    devs: set[str] = set()
    for entry in info.get("images", []) or []:
        if not isinstance(entry, dict):
            continue
        for entity in entry.get("system-entities", []) or []:
            if isinstance(entity, dict) and entity.get("dev-entry"):
                devs.add(_whole_disk_dev(str(entity["dev-entry"])))
    return devs


def _query_attached_devs_for_dmg(resolved_dmg: Path) -> set[str]:
    """Return whole-disk dev-entries currently attached for this exact DMG path."""
    info = plistlib.loads(subprocess.check_output(["hdiutil", "info", "-plist"]))
    devs: set[str] = set()
    for entry in info.get("images", []):
        img_path = entry.get("image-path")
        if not img_path:
            continue
        try:
            if Path(img_path).resolve() != resolved_dmg:
                continue
        except OSError:
            continue
        for entity in entry.get("system-entities", []):
            if isinstance(entity, dict) and entity.get("dev-entry"):
                devs.add(_whole_disk_dev(str(entity["dev-entry"])))
    return devs


def _extract_all_whole_devs(entities: list[dict], context: str) -> set[str]:
    devs = {
        _whole_disk_dev(str(e["dev-entry"]))
        for e in entities
        if isinstance(e, dict) and e.get("dev-entry")
    }
    if not devs:
        raise SystemExit(f"{context}: hdiutil attach returned entities with no dev-entry")
    return devs


def _claim_owned_whole_devs(
    entities: list[dict],
    before_devs: set[str],
    context: str,
    other_devs: set[str] | None = None,
) -> set[str]:
    """Return whole-disk devices from this attach; refuse if ownership is ambiguous."""
    devs = _extract_all_whole_devs(entities, context)
    overlap = devs & (before_devs | (other_devs or set()))
    if overlap:
        raise SystemExit(
            f"{context}: hdiutil returned already-attached device(s) "
            f"{', '.join(sorted(overlap))}; cannot prove ownership, refusing to mount or detach"
        )
    return devs


def _extract_whole_dev(entities: list[dict], context: str) -> str:
    dev_entries = [str(e["dev-entry"]) for e in entities if isinstance(e, dict) and e.get("dev-entry")]
    if not dev_entries:
        raise SystemExit(f"{context}: hdiutil attach returned entities with no dev-entry")
    return _whole_disk_dev(min(dev_entries, key=len))


def _detach_owned_devices(devs: set[str], before_devs: set[str]) -> list[tuple[str, str]]:
    """Unmount and force-detach only newly attached whole-disk devices not in before_devs.

    APFS DMG attachments expose both the backing disk (e.g. /dev/disk7) and a synthesized
    APFS container (e.g. /dev/disk8); detaching in reverse order and treating an already-gone
    device ("No such file or directory" / absent from `hdiutil info`) as cleanly detached
    prevents false failures when detaching the backing disk destroys the synthesized child.
    """
    failed: list[tuple[str, str]] = []
    for dev in sorted(devs - before_devs, reverse=True):
        subprocess.run(
            ["diskutil", "unmountDisk", "force", dev],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False,
        )
        res = subprocess.run(
            ["hdiutil", "detach", "-force", dev],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, check=False,
        )
        if res.returncode != 0:
            msg = (res.stdout or "").strip()
            if "no such file or directory" in msg.lower():
                continue
            try:
                still_present = _attached_whole_devs(
                    plistlib.loads(subprocess.check_output(["hdiutil", "info", "-plist"]))
                )
                if dev not in still_present:
                    continue
            except Exception:
                pass
            failed.append((dev, msg))
    return failed


def extract_bluetoothd_from_dmg(dmg_path: Path, dst_path: Path) -> None:
    """Attach the OS disk image read-only and copy usr/sbin/bluetoothd.

    Follows UniXNU ae0b6c4 scripts/build-boot-runtime.py os_mount():
    - reuse an already read-only mounted attachment if present (refuse writable);
    - otherwise record pre-existing attached whole-disk devices via `hdiutil info -plist`,
      attach with `hdiutil attach -nomount` and mount the APFS volume read-only via
      `diskutil mount readOnly -mountPoint`, which avoids macOS 26 hdiutil auto-mount
      failures on macOS 27 APFS OS DMGs (UniXNU #452);
    - track owned devices across all attach/parse/mount/copy errors and only detach
      devices newly created by this call, never pre-existing mounts.
    """
    resolved_dmg = dmg_path.resolve()
    info = plistlib.loads(subprocess.check_output(["hdiutil", "info", "-plist"]))
    for entry in info.get("images", []):
        img_path = entry.get("image-path")
        if not img_path or Path(img_path).resolve() != resolved_dmg:
            continue
        if entry.get("writeable", True):
            raise SystemExit(
                f"OS disk image {resolved_dmg} is already attached writable; require a read-only input"
            )
        for entity in entry.get("system-entities", []):
            mp = entity.get("mount-point")
            if not mp:
                continue
            cand = Path(mp) / "usr/sbin/bluetoothd"
            if cand.is_file():
                shutil.copyfile(cand, dst_path)
                print(f"Extracted (reused mount) {cand} -> {dst_path} ({dst_path.stat().st_size} B)")
                return

    before_devs = _attached_whole_devs(info)
    with tempfile.TemporaryDirectory(prefix="baldur-os-mnt-") as td:
        mnt_root = Path(td)
        whole_dev = ""
        owned_devs: set[str] = set()
        mounted_points: list[Path] = []
        try:
            attached = plistlib.loads(subprocess.check_output([
                "hdiutil", "attach", "-readonly", "-nobrowse", "-noverify",
                "-nomount", "-plist", str(resolved_dmg),
            ]))
            entities = attached.get("system-entities", [])
            if not entities:
                raise SystemExit(f"hdiutil attach -nomount returned no entities for {resolved_dmg}")
            attach_devs = _claim_owned_whole_devs(
                entities, before_devs, f"attach -nomount {resolved_dmg}"
            )
            whole_dev = _extract_whole_dev(entities, f"attach -nomount {resolved_dmg}")
            owned_devs.update(attach_devs)

            volumes = [
                e["dev-entry"] for e in entities
                if isinstance(e, dict) and e.get("potentially-mountable") and e.get("dev-entry")
            ]
            if not volumes:
                volumes = [
                    e["dev-entry"] for e in entities
                    if isinstance(e, dict) and e.get("dev-entry") and _whole_disk_dev(str(e["dev-entry"])) == whole_dev and str(e["dev-entry"]) != whole_dev
                ]
            if not volumes:
                raise SystemExit(f"No mountable APFS volume found in {resolved_dmg}")

            found: Path | None = None
            last_err: str = ""
            for idx, vol in enumerate(volumes):
                mp = mnt_root / f"vol-{idx}"
                mp.mkdir()
                res = subprocess.run(
                    ["diskutil", "mount", "readOnly", "-mountPoint", str(mp), str(vol)],
                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, check=False,
                )
                if res.returncode != 0:
                    last_err = res.stdout.strip()
                    continue
                mounted_points.append(mp)
                cand = mp / "usr/sbin/bluetoothd"
                if cand.is_file():
                    found = cand
                    break

            if found is None:
                # Fallback: retry direct hdiutil attach auto-mount only after Round 1 devices are confirmed detached.
                for mp in reversed(mounted_points):
                    subprocess.run(["diskutil", "unmount", str(mp), "force"],
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
                mounted_points.clear()

                cur_devs = _query_attached_devs_for_dmg(resolved_dmg)
                vanished = owned_devs - cur_devs
                if vanished:
                    print(
                        f"WARNING: owned device(s) {', '.join(sorted(vanished))} no longer attached "
                        f"for {resolved_dmg}; skipping detach to avoid touching a reused device number",
                        file=sys.stderr,
                    )
                    owned_devs.difference_update(vanished)
                round1_devs = owned_devs & cur_devs
                unverified = (cur_devs - before_devs) - round1_devs
                if unverified:
                    print(
                        f"WARNING: not detaching device(s) {', '.join(sorted(unverified))} for "
                        f"{resolved_dmg}: not returned by this attach (ownership unverified)",
                        file=sys.stderr,
                    )
                failed = _detach_owned_devices(round1_devs, before_devs)
                if failed:
                    detail = "; ".join(f"{d}: {msg or 'hdiutil detach failed'}" for d, msg in failed)
                    raise SystemExit(
                        f"Refusing to enter fallback attach for {resolved_dmg}: failed to detach {detail}"
                    )
                owned_devs.difference_update(round1_devs)
                whole_dev = ""

                # Another process may have attached the image during round-one
                # cleanup. Exclude those devices even if attach returns them.
                unverified.update(_query_attached_devs_for_dmg(resolved_dmg))
                fb_attached = plistlib.loads(subprocess.check_output([
                    "hdiutil", "attach", "-readonly", "-nobrowse", "-noverify",
                    "-mountrandom", str(mnt_root), "-plist", str(resolved_dmg),
                ]))
                fb_entities = fb_attached.get("system-entities", [])
                if fb_entities:
                    fb_devs = _claim_owned_whole_devs(
                        fb_entities,
                        before_devs,
                        f"fallback attach {resolved_dmg}",
                        other_devs=unverified,
                    )
                    # Reused mounts can also appear after the last snapshot.
                    # A fresh -mountrandom mount must be under our private root.
                    mounts = [
                        Path(e["mount-point"]).resolve() for e in fb_entities
                        if isinstance(e, dict) and e.get("mount-point")
                    ]
                    private_root = mnt_root.resolve()
                    if not mounts or any(private_root not in mp.parents for mp in mounts):
                        raise SystemExit(
                            f"Cannot prove fallback mount ownership for {resolved_dmg}; "
                            "refusing to copy or detach"
                        )
                    owned_devs.update(fb_devs)
                    for mp in mounts:
                        cand = mp / "usr/sbin/bluetoothd"
                        if cand.is_file():
                            found = cand
                            break
                if found is None:
                    raise SystemExit(
                        f"usr/sbin/bluetoothd not found in mounted {resolved_dmg}"
                        + (f" (last diskutil mount output: {last_err})" if last_err else "")
                    )

            shutil.copyfile(found, dst_path)
            print(f"Extracted {found} -> {dst_path} ({dst_path.stat().st_size} B)")
        finally:
            for mp in reversed(mounted_points):
                subprocess.run(["diskutil", "unmount", str(mp), "force"],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
            after_devs: set[str] | None = None
            query_err: Exception | None = None
            try:
                after_devs = _query_attached_devs_for_dmg(resolved_dmg)
            except Exception as exc:
                query_err = exc
                print(
                    f"WARNING: hdiutil info query failed during cleanup for {resolved_dmg}: {exc}",
                    file=sys.stderr,
                )
            if after_devs is None:
                if owned_devs:
                    print(
                        f"WARNING: not force-detaching owned device(s) "
                        f"{', '.join(sorted(owned_devs))} for {resolved_dmg}: "
                        "cannot verify current attachment state",
                        file=sys.stderr,
                    )
                if sys.exc_info()[0] is None:
                    raise SystemExit(
                        f"Failed to verify detachment of OS disk image {resolved_dmg}: {query_err}"
                    )
            else:
                # Only devices returned by our own attach calls AND still attached for this
                # image are proven ours. A vanished owned device may have had its /dev/diskN
                # reused by another image, so never force-detach on the stale number.
                to_detach = owned_devs & after_devs
                vanished = owned_devs - after_devs
                if vanished:
                    print(
                        f"WARNING: owned device(s) {', '.join(sorted(vanished))} no longer attached "
                        f"for {resolved_dmg}; skipping detach to avoid touching a reused device number",
                        file=sys.stderr,
                    )
                unverified = (after_devs - before_devs) - to_detach
                if unverified:
                    print(
                        f"WARNING: not detaching device(s) {', '.join(sorted(unverified))} for "
                        f"{resolved_dmg}: not returned by this attach (ownership unverified)",
                        file=sys.stderr,
                    )
                if to_detach:
                    final_failed = _detach_owned_devices(to_detach, before_devs)
                    if final_failed:
                        detail = "; ".join(f"{d}: {msg or 'hdiutil detach failed'}" for d, msg in final_failed)
                        print(
                            f"ERROR: failed to detach OS disk image {resolved_dmg}: {detail}",
                            file=sys.stderr,
                        )
                        if sys.exc_info()[0] is None:
                            raise SystemExit(f"Failed to detach OS disk image {resolved_dmg}: {detail}")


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
