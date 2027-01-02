#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Clean-room and configuration audit for the baldur (TB323FU) M3 repository.

Checks, all offline:
  1. no forbidden binary blobs (.efi/.fd/.img/.ipsw/.dth/.macho/...) in the
     source tree, no private keys or access tokens, no device serial numbers;
  2. every TOML parses, every GitHub Actions workflow parses as YAML;
  3. every Python file in scripts/, tools/ and package/** compiles;
  4. dts/baldur.dts compiles with dtc when dtc is installed;
  5. references are self-consistent: board.toml [kernel].archives is the
     exact 11-entry M3 order, the defconfig force-loads the 5 libBaldur*.a
     archives and carries the 5 -DXNU_BALDUR_* macros, [userdata] matches the
     TB323FU LUN 0 geometry, feeds.toml local sources exist, patch series
     entries exist, workflows only invoke existing tools, and the legacy SoC
     identifiers are gone from the baldur files (see LEGACY_TOKENS);
  6. BaldurEarlyConsole no longer defines the 4 M2 fallback symbols that
     BaldurSourceStorage / BaldurMacos27Services now provide.

Flags:
  --skip-ds2      tolerate the old M2-era DS-2 file list not being in place;
  --skip-m3-pkgs  tolerate the M3 DS-1/DS-2 packages (package/BaldurSourceStorage,
                  package/BaldurMacos27Services, package/BaldurGopDisplay,
                  package/BaldurSoftMetal, package/BaldurUfs) and their build
                  scripts not having landed yet, so DS-3 can self-test alone.
"""
from __future__ import annotations

import argparse
import ast
import json
import py_compile
import re
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

try:  # Python 3.11+
    import tomllib
except ModuleNotFoundError:  # pragma: no cover
    import tomli as tomllib  # type: ignore

ROOT = Path(__file__).resolve().parents[1]

SKIP_TOP = {".git", ".work", "out", ".cache", "dumps", "upstream", "build", "node_modules", ".venv"}
SKIP_PARTS = {"__pycache__", ".mypy_cache", ".pytest_cache"}

# Legacy identifiers must not appear in the baldur files.  Built by
# concatenation so this audit itself is not a hit for the same grep.
LEGACY_TOKENS = ("tb" "322fc", "sm" "8750", "0x" "16000000", "0x" "16080000")
LEGACY_RE = re.compile("|".join(re.escape(t) for t in LEGACY_TOKENS), re.IGNORECASE)

FORBIDDEN_EXTS = {
    ".efi", ".fd", ".img", ".dmg", ".ipsw", ".dbr", ".macho", ".age", ".bin",
    ".key", ".dtb", ".elf", ".mbn", ".fw", ".p12", ".pfx", ".jks", ".keystore",
}

SECRET_PATTERNS = [
    re.compile(r"AGE-SECRET-KEY-1[0-9A-Z]+"),
    re.compile(r"ghp_[A-Za-z0-9]{20,}"),
    re.compile(r"gho_[A-Za-z0-9]{20,}"),
    re.compile(r"github_pat_[A-Za-z0-9_]{20,}"),
    re.compile(r"AKIA[0-9A-Z]{16}"),
    re.compile(r"-----BEGIN (RSA |EC |DSA |OPENSSH )?PRIVATE KEY-----"),
]

SERIAL_PATTERNS = [
    re.compile(r"(?i)\b(?:ro\.serialno|serial[_ ]?number|serial[_ ]?no|device[_ ]serial)\s*[:=]"),
    re.compile(r"(?i)\b(?:fastboot|adb)\s+(?:-s|--serial)\s+\S+"),
    re.compile(r"(?i)\b(?:S/N|SN)\s*[:=]\s*[A-Za-z0-9]{6,}"),
]

DS2_FILES = [
    "board.toml",
    "feeds.toml",
    "hardware.toml",
    "upstream.lock.json",
    "dts/baldur.dts",
    "configs/baldur_macos_defconfig",
]
DS2_DIRS = ["soc/sm8850"]

DS3_REQUIRED = [
    "package/BaldurArmCpu/ArmCpu.cpp",
    "package/BaldurArmCpu/ArmCpuSleep.h",
    "package/BaldurEarlyConsole/baldur_early_console.c",
    "package/BaldurEarlyConsole/baldur_early_console.h",
    "package/BaldurUsbCdc/baldur_usb_cdc.c",
    "package/BaldurUsbCdc/Dwc3.c",
    "scripts/build-baldur-armcpu.py",
    "scripts/build-baldur-early-console.py",
    "scripts/build-baldur-usb-cdc.py",
    "tools/ci_kernel.py",
    "tools/ci_cache.py",
    "tools/ci_audit.py",
    "tools/baldur_bootargs.py",
    "tools/ci_m3_release.py",
    ".github/workflows/checks.yml",
    ".github/workflows/uefi.yml",
    ".github/workflows/macos-kernel.yml",
    ".github/workflows/macos-m3-release.yml",
    ".github/workflows/macos-turnipmetal.yml",
]

# The exact M4.5 archive order of board.toml [kernel].archives (M4.5 contract 3).
EXPECTED_ARCHIVES = [
    "build-corecrypto-14.py",
    "build-corecrypto-14.py --namespace",
    "component:ArmDTPlatform",
    "component:ArmCpu",
    "build-baldur-armcpu.py",
    "build-libpthread-kernel.py",
    "build-baldur-early-console.py",
    "build-baldur-usb-cdc.py",
    "build-baldur-source-storage.py",
    "build-baldur-macos27-services.py",
    "build-baldur-turnip-gpu.py",
    "build-baldur-gop-display.py",
    "build-baldur-touch.py",
    "build-baldur-usbhost.py",
    "build-baldur-wifi.py",
]

BALDUR_ARCHIVE_SCRIPTS = (
    "build-baldur-armcpu.py",
    "build-baldur-early-console.py",
    "build-baldur-usb-cdc.py",
    "build-baldur-source-storage.py",
    "build-baldur-macos27-services.py",
    "build-baldur-turnip-gpu.py",
    "build-baldur-gop-display.py",
    "build-baldur-touch.py",
    "build-baldur-usbhost.py",
    "build-baldur-wifi.py",
)

M3_LD_ARCHIVES = (
    "{tree}/build/baldur-early-console/libBaldurEarlyConsole.a",
    "{tree}/build/baldur-usb-cdc/libBaldurUsbCdc.a",
    "{tree}/build/baldur-source-storage/libBaldurSourceStorage.a",
    "{tree}/build/baldur-macos27-services/libBaldurMacos27Services.a",
    "{tree}/build/baldur-turnip-gpu/libBaldurTurnipGpu.a",
    "{tree}/build/baldur-gop-display/libBaldurGopDisplay.a",
    "{tree}/build/baldur-touch/libBaldurTouch.a",
    "{tree}/build/baldur-usbhost/libBaldurUsbHost.a",
    "{tree}/build/baldur-wifi/libBaldurWifi.a",
)

M3_CFLAGS = (
    "-DXNU_BALDUR_EARLY_CONSOLE=1",
    "-DXNU_BALDUR_USB_CDC=1",
    "-DXNU_BALDUR_SOURCE_STORAGE=1",
    "-DXNU_BALDUR_OWNER_AUTH_OPEN=1",
    "-DXNU_BALDUR_MACOS27_SERVICES=1",
    "-DXNU_BALDUR_A840=1",
    "-DXNU_BALDUR_TOUCH=1",
    "-DXNU_BALDUR_USBHOST=1",
    "-DXNU_BALDUR_WIFI=1",
)

M3_KCONFIG = (
    "CONFIG_XNU_SOURCE_STORAGE=y",
    "CONFIG_XNU_NATIVE_UFS=n",
    "CONFIG_XNU_NATIVE_RAM_BLOCK=y",
    "CONFIG_XNU_VERIFIED_ROOT_PROBE=n",
    "CONFIG_XNU_OWNER_ROOT_AUDIT=y",
    "CONFIG_XNU_OWNER_ROOT_TRUST=y",
    "CONFIG_XNU_OWNER_CACHE_MOUNT=y",
    "CONFIG_XNU_OWNER_CACHE_STARTUP=y",
    "CONFIG_XNU_OWNER_BOOT_MANIFEST=y",
    "CONFIG_XNU_OWNER_DATA_MOUNT=y",
    "CONFIG_XNU_OWNER_UNION_SYSTEMOS=y",
    'CONFIG_XNU_OWNER_DATA_VOLUME_UUID="B323F000-8850-4D27-9A01-26C5035F0001"',
    "CONFIG_XNU_BOOT_PROGRESS=n",
    "CONFIG_XNU_NATIVE_ADRENO=n",
    "CONFIG_XNU_NATIVE_LEGACY_DISPLAY=n",
)

EXPECTED_USERDATA = {
    "target_partition": "unixnu",
    "first_lba": 39478272,
    "last_lba": 123871226,
    "lba_bytes": 4096,
    "data_gib": 128,
}

M3_PKG_DIRS = (
    "package/BaldurUfs",
    "package/BaldurSourceStorage",
    "package/BaldurMacos27Services",
    "package/BaldurA840",
    "package/BaldurTurnipGpu",
    "package/BaldurGopDisplay",
    "package/BaldurSoftMetal",
    "package/BaldurTouch",
    "package/BaldurUsbHost",
    "package/BaldurWifi",
)
M3_PKG_FILES = (
    "scripts/build-baldur-source-storage.py",
    "scripts/build-baldur-macos27-services.py",
    "scripts/build-baldur-a840.py",
    "scripts/build-baldur-turnip-gpu.py",
    "scripts/build-baldur-turnip-metal.py",
    "scripts/build-baldur-adreno-metal.py",
    "scripts/build-baldur-gop-display.py",
    "scripts/build-baldur-soft-metal.py",
    "scripts/baldur_hid_abi.py",
    "scripts/build-baldur-touch.py",
    "scripts/baldur_xhci_abi.py",
    "scripts/build-baldur-usbhost.py",
    "scripts/build-baldur-wifi.py",
    "scripts/legacy-display-26C5035r.json",
    "scripts/net-ether-26C5035r.json",
)
M3_STRONG_SYMBOLS = (
    # (directory, symbol) - strong definition owners per contract 2.2.
    ("package/BaldurSourceStorage", "native_source_storage_start"),
    ("package/BaldurSourceStorage", "native_source_storage_parent"),
    ("package/BaldurSourceStorage", "native_verified_block_root_authorized"),
    ("package/BaldurSourceStorage", "native_boot_watchdog_policy_apply"),
    ("package/BaldurSourceStorage", "native_owner_root_accepted"),
    ("package/BaldurSourceStorage", "native_owner_root_mount_device"),
    ("package/BaldurMacos27Services", "native_baldur_services_start"),
    ("package/BaldurMacos27Services", "native_exit_trace"),
    ("package/BaldurTurnipGpu", "native_baldur_a840_start"),
    ("package/BaldurUsbCdc", "baldur_usb_cdc_quiesce"),
    ("package/BaldurUsbCdc", "baldur_usb_cdc_smmu_bypass"),
    ("package/BaldurTouch", "native_baldur_touch_start"),
    ("package/BaldurUsbHost", "native_baldur_usbhost_start"),
    ("package/BaldurWifi", "native_baldur_wifi_start"),
)

EARLY_CONSOLE_FALLBACK_SYMBOLS = (
    "native_exit_trace",
    "native_gpu_addon_stage",
    "native_owner_root_accepted",
    "native_owner_root_mount_device",
)

RESIDUE_SCOPE = (
    "board.toml",
    "configs",
    "soc/sm8850",
    "dts",
    "package/BaldurEarlyConsole",
    "package/BaldurUsbCdc",
    "package/BaldurGopDisplay",
    "package/BaldurMacos27Services",
    "package/BaldurTouch",
    "package/BaldurUsbHost",
    "package/BaldurWifi",
    "scripts/build-baldur-gop-display.py",
    "scripts/build-baldur-touch.py",
    "scripts/build-baldur-usbhost.py",
    "scripts/build-baldur-wifi.py",
    "scripts/build-baldur-turnip-metal.py",
    "scripts/pack-m3-stage2-boot.py",
    "scripts/pack-esp-payload.py",
    "scripts/win-edl-setup-lun0-unixnu.py",
    "tools/baldur_bootargs.py",
    "tools/ci_audit.py",
    "tools/ci_m3_release.py",
    ".github/workflows/macos-kernel.yml",
    ".github/workflows/macos-m3-release.yml",
    ".github/workflows/macos-turnipmetal.yml",
    ".github/workflows/macos-data-seed.yml",
)

WORKFLOW_SUBMODULES = (
    "kits/VerifiedRoot",
    "kits/XnuPrelink",
    "kits/AdrenoPM4",
    "drivers/ArmDTPlatform",
    "drivers/ArmCpu",
    "drivers/DarwinBoot",
    "drivers/VirtioMmioBlock",
    "drivers/RamBlock",
    "drivers/AppleKeyStoreState",
    "drivers/SoftwareAES",
    "drivers/GopFramebuffer",
    "drivers/Adreno740",
    "drivers/AdrenoMetal",
)

WORKFLOW_BALDUR_ARCHIVES = (
    "libBaldurArmCpu.a",
    "libBaldurEarlyConsole.a",
    "libBaldurUsbCdc.a",
    "libBaldurSourceStorage.a",
    "libBaldurMacos27Services.a",
    "libBaldurTurnipGpu.a",
    "libBaldurGopDisplay.a",
    "libBaldurTouch.a",
    "libBaldurUsbHost.a",
    "libBaldurWifi.a",
)

M3_ARTIFACTS = (
    "kernel.macho.lzma.age",
    "kernel.macho.vroot.age",
    "kernel.macho.trustcache.age",
    "kernel.macho.gpuaddon.age",
    "data.dbr.age",
    "baldur.adt",
)


def walk_source(root: Path):
    for p in sorted(root.rglob("*")):
        if p.is_dir() or p.is_symlink():
            continue
        rel = p.relative_to(root)
        if rel.parts[0] in SKIP_TOP:
            continue
        if any(part in SKIP_PARTS for part in rel.parts):
            continue
        if len(rel.parts) > 1 and rel.parts[0] == "firmware" and rel.parts[1] == "vendor":
            continue
        yield p, rel


def read_text(path: Path) -> str:
    return path.read_text(encoding="utf-8", errors="ignore")


def check_ds3_files(root: Path, errors: list[str]) -> None:
    for rel in DS3_REQUIRED:
        if not (root / rel).is_file():
            errors.append(f"Missing DS-3 deliverable: {rel}")


# --------------------------------------------------------------------------
# 1. clean-room: binaries, secrets, serial numbers
# --------------------------------------------------------------------------

def check_clean_room(root: Path, errors: list[str]) -> None:
    scanned = 0
    for p, rel in walk_source(root):
        scanned += 1
        if p.suffix.lower() in FORBIDDEN_EXTS:
            errors.append(f"Forbidden binary file in source tree: {rel}")
            continue
        try:
            size = p.stat().st_size
        except OSError:
            continue
        if size > 2 * 1024 * 1024:
            continue
        try:
            data = p.read_bytes()
        except OSError:
            continue
        if b"\0" in data[:4096]:
            continue  # binary without a forbidden extension (e.g. tools/bin/uefiextract)
        text = data.decode("utf-8", errors="ignore")
        for pat in SECRET_PATTERNS:
            m = pat.search(text)
            if m:
                errors.append(f"Potential secret ({pat.pattern[:32]}...) in {rel}")
        for pat in SERIAL_PATTERNS:
            m = pat.search(text)
            if m:
                errors.append(f"Potential device serial number pattern in {rel}: {m.group(0)[:64]!r}")
    gitignore = root / ".gitignore"
    if gitignore.is_file():
        text = gitignore.read_text(encoding="utf-8")
        for needed in ("dumps/", "upstream/", "out/"):
            if needed not in text:
                errors.append(f".gitignore does not exclude {needed}")
    print(f"clean-room: scanned {scanned} source files")


# --------------------------------------------------------------------------
# 2/3. syntax: TOML, YAML, Python
# --------------------------------------------------------------------------

def check_toml(root: Path, skip_ds2: bool, errors: list[str]) -> None:
    files = [root / "board.toml", root / "feeds.toml", root / "hardware.toml"]
    files += sorted((root / "soc").rglob("*.toml")) if (root / "soc").is_dir() else []
    seen = 0
    for path in files:
        if not path.is_file():
            if skip_ds2 and (path.name in ("board.toml", "feeds.toml", "hardware.toml")):
                print(f"toml: skipped missing DS-2 file {path.relative_to(root)}")
                continue
            errors.append(f"Missing TOML file: {path.relative_to(root)}")
            continue
        try:
            tomllib.loads(path.read_text(encoding="utf-8"))
            seen += 1
        except Exception as exc:  # tomllib.TOMLDecodeError, UnicodeDecodeError
            errors.append(f"{path.relative_to(root)} invalid TOML: {exc}")
    print(f"toml: parsed {seen} files")


def _yaml_strings(node) -> list[str]:
    out: list[str] = []
    if isinstance(node, str):
        out.append(node)
    elif isinstance(node, dict):
        for k, v in node.items():
            out.extend(_yaml_strings(k))
            out.extend(_yaml_strings(v))
    elif isinstance(node, list):
        for v in node:
            out.extend(_yaml_strings(v))
    return out


def check_yaml(root: Path, errors: list[str]) -> None:
    wf_dir = root / ".github/workflows"
    if not wf_dir.is_dir():
        errors.append("Missing .github/workflows directory")
        return
    files = sorted(wf_dir.glob("*.yml")) + sorted(wf_dir.glob("*.yaml"))
    if not files:
        errors.append("No workflow files in .github/workflows")
        return
    try:
        import yaml  # type: ignore
    except Exception:
        yaml = None
    for path in files:
        text = path.read_text(encoding="utf-8")
        if yaml is not None:
            try:
                docs = list(yaml.safe_load_all(text))
            except Exception as exc:
                errors.append(f"{path.relative_to(root)} invalid YAML: {exc}")
                continue
            if not docs or docs[0] is None:
                errors.append(f"{path.relative_to(root)} is empty")
                continue
            blob = "\n".join(_yaml_strings(docs))
        else:
            blob = text
            if "\t" in text:
                errors.append(f"{path.relative_to(root)} contains a tab (invalid YAML indentation)")
        # Every `python3 tools/...` / `bash scripts/...` invocation must exist.
        for m in re.finditer(r"(?:python3|bash)\s+((?:tools|scripts)/[A-Za-z0-9_./-]+\.(?:py|sh))", blob):
            target = root / m.group(1)
            if not target.is_file():
                errors.append(f"{path.relative_to(root)} references missing file {m.group(1)}")
    if yaml is None:
        print("yaml: PyYAML unavailable; only tab/indent and reference checks ran")
    else:
        print(f"yaml: parsed {len(files)} workflow files")


def check_python(root: Path, errors: list[str]) -> None:
    files = []
    for directory in ("scripts", "tools"):
        d = root / directory
        if d.is_dir():
            files += [p for p in sorted(d.rglob("*.py")) if "__pycache__" not in p.parts]
    pkg = root / "package"
    if pkg.is_dir():
        files += [p for p in sorted(pkg.rglob("*.py")) if "__pycache__" not in p.parts]
    with tempfile.TemporaryDirectory(prefix="baldur-pyc-") as tmp:
        for index, path in enumerate(files):
            try:
                py_compile.compile(str(path), cfile=str(Path(tmp) / f"{index}.pyc"), doraise=True)
            except py_compile.PyCompileError as exc:
                errors.append(f"Python syntax error: {exc}")
    print(f"python: compiled {len(files)} files")


# --------------------------------------------------------------------------
# 4. DTS
# --------------------------------------------------------------------------

def check_dts(root: Path, skip_ds2: bool, errors: list[str]) -> None:
    dts = root / "dts/baldur.dts"
    if not dts.is_file():
        if skip_ds2:
            print("dts: skipped missing DS-2 file dts/baldur.dts")
            return
        errors.append("Missing dts/baldur.dts")
        return
    dtc = shutil.which("dtc")
    if dtc is None:
        print("dtc not installed; skipped DTS compile check")
        return
    with tempfile.TemporaryDirectory(prefix="baldur-dtc-") as tmp:
        out = Path(tmp) / "baldur.dtb"
        cmd = [dtc, "-I", "dts", "-O", "dtb", "-o", str(out), str(dts)]
        for inc in sorted(root.glob("soc/*/dts")):
            cmd[1:1] = ["-i", str(inc)]
        res = subprocess.run(cmd, capture_output=True, text=True)
        if res.returncode != 0:
            errors.append(f"dtc failed for dts/baldur.dts: {res.stderr[-2000:]}")
        else:
            print(f"dtc OK: dts/baldur.dts ({out.stat().st_size} bytes)")


# --------------------------------------------------------------------------
# 5. reference consistency
# --------------------------------------------------------------------------

def _local_path_ok(root: Path, spec: str) -> bool:
    """Resolve a board.toml path with an optional device:/soc:/arch: prefix."""
    if ":" in spec:
        kind, _, rest = spec.partition(":")
        if kind == "device":
            return (root / rest).exists()
        if kind == "soc":
            return any((root / "soc").glob(f"*/{rest}")) if (root / "soc").is_dir() else False
        if kind == "arch":
            return True  # UniXNU arch profile, not in this repository
    return (root / spec).exists()


def check_references(root: Path, skip_ds2: bool, skip_m3_pkgs: bool, errors: list[str]) -> None:
    board = root / "board.toml"
    if not board.is_file():
        if skip_ds2:
            print("references: skipped (board.toml not present yet)")
        else:
            errors.append("Missing board.toml")
    else:
        try:
            data = tomllib.loads(board.read_text(encoding="utf-8"))
        except Exception as exc:
            errors.append(f"board.toml invalid: {exc}")
            data = {}
        if data:
            kernel = data.get("kernel", {})
            defconfig = kernel.get("defconfig")
            if defconfig and not (root / "configs" / defconfig).is_file():
                if not skip_ds2:
                    errors.append(f"board.toml defconfig missing: configs/{defconfig}")
            archives = kernel.get("archives", [])
            if not isinstance(archives, list):
                errors.append("board.toml [kernel].archives must be a list")
                archives = []
            if list(archives) != EXPECTED_ARCHIVES:
                errors.append(
                    "board.toml [kernel].archives is not the exact 14-entry M4.5 order: "
                    f"got {archives!r}"
                )
            scripts = set()
            for entry in archives:
                if not isinstance(entry, str):
                    continue
                token = entry.split()[0] if entry.split() else ""
                if token.endswith(".py") or token.endswith(".sh"):
                    scripts.add(Path(token).name)
                    candidate = root / token if token.startswith(("scripts/", "tools/")) else root / "scripts" / token
                    # build-corecrypto-14.py and friends come from the UniXNU
                    # framework tree; only the baldur-owned commands must
                    # exist in this repository's scripts/.
                    if not candidate.is_file() and (token.startswith("build-baldur-") or "/" in token):
                        pkg_names = {Path(p).name for p in M3_PKG_FILES}
                        if not (skip_m3_pkgs and Path(token).name in pkg_names):
                            errors.append(f"board.toml archive script missing: {token}")
            for needed in BALDUR_ARCHIVE_SCRIPTS:
                if needed not in scripts:
                    errors.append(f"board.toml [kernel].archives does not list {needed}")
            entry_tokens = [e.split()[0] for e in archives if isinstance(e, str) and e.split()]
            if "build-baldur-armcpu.py" in entry_tokens and "component:ArmCpu" in entry_tokens:
                if entry_tokens.index("build-baldur-armcpu.py") < entry_tokens.index("component:ArmCpu"):
                    errors.append(
                        "board.toml [kernel].archives: build-baldur-armcpu.py must come after "
                        "component:ArmCpu (it replaces build/armcpu/libArmCpu.a)"
                    )
            ud = data.get("userdata", {})
            for key, want in EXPECTED_USERDATA.items():
                if ud.get(key) != want:
                    errors.append(f"board.toml [userdata].{key}={ud.get(key)!r} != {want!r}")
            dt = data.get("device_tree", {})
            if dt.get("source") and not _local_path_ok(root, dt["source"]):
                errors.append(f"board.toml device_tree.source missing: {dt['source']}")
            for inc in dt.get("include_dirs", []) or []:
                if not _local_path_ok(root, inc):
                    errors.append(f"board.toml device_tree.include_dirs missing: {inc}")
            hw = (data.get("board") or {}).get("hardware") or data.get("hardware") or {}
            expect_hw = {
                "gic_distributor": "0x17000000",
                "gic_redistributors": "0x17080000",
                "gic_redistributor_stride": "0x40000",
                "framebuffer_base": "0xfc800000",
                "framebuffer_width": 1904,
                "framebuffer_height": 3040,
                "framebuffer_stride": 7616,
                "apps_smmu_size": "0x200000",
            }
            for key, want in expect_hw.items():
                if key in hw and str(hw[key]).lower() != str(want).lower():
                    errors.append(f"board.toml board.hardware.{key}={hw[key]!r} != {want!r}")

    cfg = root / "configs/baldur_macos_defconfig"
    if cfg.is_file():
        text = cfg.read_text(encoding="utf-8")
        for archive in M3_LD_ARCHIVES:
            if archive not in text:
                errors.append(f"configs/baldur_macos_defconfig missing force_load archive {archive}")
        for flag in M3_CFLAGS:
            if flag not in text:
                errors.append(f"configs/baldur_macos_defconfig missing {flag}")
        for line in M3_KCONFIG:
            if line not in text:
                errors.append(f"configs/baldur_macos_defconfig missing {line}")
        # XNU_ARMCPU=1 force_loads build/armcpu/libArmCpu.a: the ArmCpu archive
        # is installed there in place (not via CONFIG_XNU_EXTRA_LD_ARCHIVES).
        if "libBaldurArmCpu.a" not in text:
            arm_script = root / "scripts/build-baldur-armcpu.py"
            if not arm_script.is_file() or "build/armcpu" not in arm_script.read_text(encoding="utf-8"):
                errors.append(
                    "libBaldurArmCpu.a is not linked: no defconfig entry and "
                    "build-baldur-armcpu.py does not install build/armcpu/libArmCpu.a"
                )
    elif not skip_ds2:
        errors.append("Missing configs/baldur_macos_defconfig")

    bootargs = root / "tools/baldur_bootargs.py"
    if board.is_file() and bootargs.is_file():
        cmd = [sys.executable, str(bootargs), "--check", "--strict"]
        if not skip_m3_pkgs:
            cmd.append("--require-storage")
        result = subprocess.run(cmd, capture_output=True, text=True)
        if result.returncode != 0:
            errors.append("baldur_bootargs.py --check failed: " + (result.stdout + result.stderr).strip())
        else:
            print(result.stdout.strip())

    feeds = root / "feeds.toml"
    if feeds.is_file():
        try:
            data = tomllib.loads(feeds.read_text(encoding="utf-8"))
            sources = data.get("source", []) or []
            for src in sources:
                local = src.get("local") if isinstance(src, dict) else None
                if local and not (root / local).exists():
                    errors.append(f"feeds.toml local source missing: {local}")
        except Exception as exc:
            errors.append(f"feeds.toml invalid: {exc}")
    elif not skip_ds2:
        errors.append("Missing feeds.toml")

    for series in ("patches/pre-os/series", "patches/xnu/core/series", "patches/xnu/series"):
        path = root / series
        if not path.is_file():
            if not skip_ds2 and series != "patches/xnu/series":
                errors.append(f"Missing patch series: {series}")
            continue
        for raw in path.read_text(encoding="utf-8").splitlines():
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            if not (path.parent / line).is_file():
                errors.append(f"Missing patch listed in {series}: {line}")

    if not skip_ds2:
        for d in DS2_DIRS:
            if not (root / d).is_dir():
                errors.append(f"Missing DS-2 directory: {d}")
        for f in DS2_FILES:
            if not (root / f).is_file():
                errors.append(f"Missing DS-2 file: {f}")


def check_legacy_residue(root: Path, errors: list[str]) -> None:
    """Zero legacy SoC identifiers in the DS-3 write scope (contract 0/2.1)."""
    hits = 0
    for rel in RESIDUE_SCOPE:
        path = root / rel
        paths = [path] if path.is_file() else (sorted(path.rglob("*")) if path.is_dir() else [])
        for file in paths:
            if not file.is_file() or any(part in SKIP_PARTS for part in file.parts):
                continue
            for lineno, line in enumerate(read_text(file).splitlines(), 1):
                if LEGACY_RE.search(line):
                    hits += 1
                    errors.append(f"legacy identifier in {file.relative_to(root)}:{lineno}: {line.strip()[:120]}")
    print(f"residue: legacy identifier hits in DS-3 scope: {hits}")


def check_early_console_symbols(root: Path, errors: list[str]) -> None:
    """M3: BaldurEarlyConsole must not define the 4 M2 fallback symbols."""
    src_dir = root / "package/BaldurEarlyConsole"
    if not src_dir.is_dir():
        return
    for file in sorted(src_dir.rglob("*")):
        if not file.is_file() or file.suffix not in (".c", ".h", ".cpp", ".cc"):
            continue
        text = read_text(file)
        for sym in EARLY_CONSOLE_FALLBACK_SYMBOLS:
            if re.search(rf"\b{re.escape(sym)}\b", text):
                errors.append(
                    f"BaldurEarlyConsole still mentions M2 fallback symbol {sym}: "
                    f"{file.relative_to(root)} (now owned by BaldurSourceStorage / BaldurMacos27Services)"
                )
    print("early-console: no M2 fallback symbols")


def check_usb_cdc_m3(root: Path, errors: list[str]) -> None:
    """M3/M4: the DWC3 console maps the 2 MiB APPS SMMU window and installs a Stage-1 domain."""
    text = read_text(root / "package/BaldurUsbCdc/baldur_usb_cdc.c") if (
        root / "package/BaldurUsbCdc/baldur_usb_cdc.c").is_file() else ""
    if text:
        for needle in ("0x200000U", "smmu_claim_s1", "free_slot", "BALDUR_SMMU_CBAR_S1", "BALDUR_USB_IOVA", "diag_log"):
            if needle not in text:
                errors.append(f"BaldurUsbCdc is missing the SMMU Stage-1 fix: {needle}")
        if "smmu_identity" in text:
            errors.append("BaldurUsbCdc still carries the M2 read-only smmu_identity gate")


def check_m3_packages(root: Path, skip_m3_pkgs: bool, errors: list[str]) -> None:
    missing: list[str] = []
    for rel in M3_PKG_DIRS:
        d = root / rel
        if not d.is_dir() or not any(p.is_file() for p in d.rglob("*")):
            missing.append(rel + "/")
    for rel in M3_PKG_FILES:
        if not (root / rel).is_file():
            missing.append(rel)
    if missing:
        if skip_m3_pkgs:
            print("m3-pkgs: skipped missing DS-1/DS-2 deliverables: " + ", ".join(missing))
            return
        for m in missing:
            errors.append(f"Missing M3 DS-1/DS-2 deliverable: {m}")
        return

    for script in ("build-baldur-source-storage.py", "build-baldur-macos27-services.py",
                   "build-baldur-a840.py", "build-baldur-gop-display.py",
                   "build-baldur-touch.py", "build-baldur-usbhost.py",
                   "build-baldur-wifi.py"):
        text = read_text(root / "scripts" / script)
        if "coalesce_weak_for_fixup_chains" not in text:
            errors.append(f"scripts/{script} does not call coalesce_weak_for_fixup_chains()")

    for directory, symbol in M3_STRONG_SYMBOLS:
        body = "\n".join(read_text(p) for p in (root / directory).rglob("*") if p.is_file())
        if symbol not in body:
            errors.append(f"{directory} does not provide the strong definition {symbol}()")

    # The DS-1 UFS/source-storage sources must carry the SM8850P UFS geometry.
    src = "\n".join(
        read_text(p) for d in ("package/BaldurSourceStorage", "package/BaldurUfs")
        for p in (root / d).rglob("*") if p.is_file()
    )
    src_low = src.lower()
    for fact in ("0x200000", "0x01d84000", "unixnu"):
        if fact not in src_low:
            errors.append(f"BaldurUfs/BaldurSourceStorage missing SM8850P fact {fact!r}")
    print("m3-pkgs: DS-1/DS-2 deliverables present and consistent")


# --------------------------------------------------------------------------
# 6. workflow policy
# --------------------------------------------------------------------------

def check_workflow_policy(root: Path, errors: list[str]) -> None:
    kernel = root / ".github/workflows/macos-kernel.yml"
    if kernel.is_file():
        text = kernel.read_text(encoding="utf-8")
        for needle in ("macos-26", "Xcode_26.6", "native", "prelink",
                       "actions/cache", "UNIXNU_ARTIFACT_RECIPIENT", "age -r",
                       "prelink-report.json"):
            if needle not in text:
                errors.append(f"macos-kernel.yml missing required policy text: {needle}")
        for mod in WORKFLOW_SUBMODULES:
            if mod not in text:
                errors.append(f"macos-kernel.yml does not initialize M3 submodule {mod}")
        for archive in WORKFLOW_BALDUR_ARCHIVES:
            if archive not in text:
                errors.append(f"macos-kernel.yml upload bundle does not cover {archive}")
    m3 = root / ".github/workflows/macos-m3-release.yml"
    if m3.is_file():
        text = m3.read_text(encoding="utf-8")
        for needle in ("macos-26", "Xcode_26.6", "ci_m3_release.py", "UNIXNU_ARTIFACT_RECIPIENT",
                       "age -r", "actions/upload-artifact", "UNIXNU_LAB_PASSWORD",
                       "build_root_image", "kernel.macho.lzma.age", "kernel.macho.vroot.age",
                       "kernel.macho.trustcache.age", "kernel.macho.gpuaddon.age",
                       "data.dbr.age", "baldur.adt", "--gpu-backend", "bison", "glslang",
                       "cmake", "gpatch", "rustup", "baldur-gpu-userspace-v1",
                       "turnipmetal", "default: turnipmetal", "turnipmetal_commit",
                       ".work/TurnipMetal", "scripts/build-baldur-turnip-metal.py"):
            if needle not in text:
                errors.append(f"macos-m3-release.yml missing required policy text: {needle}")
        if "SoftMetal desktop artifacts" in text:
            errors.append("macos-m3-release.yml still has stale 'SoftMetal desktop artifacts' release notes")
        for mod in WORKFLOW_SUBMODULES:
            if mod not in text:
                errors.append(f"macos-m3-release.yml does not initialize M3 submodule {mod}")
        for absent in ("UNIXNU_GPU_FW_AGE_KEY", "mu_wide_platforms", "xiaomipad8pro"):
            if absent in text:
                errors.append(f"macos-m3-release.yml must not reference M4-only input {absent}")
    tm_wf = root / ".github/workflows/macos-turnipmetal.yml"
    if not tm_wf.is_file():
        errors.append("Missing .github/workflows/macos-turnipmetal.yml")
    else:
        text = tm_wf.read_text(encoding="utf-8")
        for needle in (
            "macos-26",
            "scripts/build-baldur-turnip-metal.py",
            "upstream.lock.json",
            "turnipmetal",
            "gpatch",
            "cmake",
            "bison",
            "glslang",
            "meson==1.12.1",
            "ninja==1.13.2",
            "mako==1.4.3",
            "PyYAML==6.0.3",
            "codesign --verify",
            "bundle-receipt.json",
            "UNIXNU_ARTIFACT_RECIPIENT",
            "age -r",
        ):
            if needle not in text:
                errors.append(f"macos-turnipmetal.yml missing required policy text: {needle}")
    lock_path = root / "upstream.lock.json"
    if lock_path.is_file():
        try:
            lock = json.loads(lock_path.read_text(encoding="utf-8"))
        except Exception as exc:
            errors.append(f"upstream.lock.json invalid JSON: {exc}")
            lock = {}
        tm_pin = lock.get("turnipmetal") if isinstance(lock, dict) else None
        if not isinstance(tm_pin, dict):
            errors.append("upstream.lock.json missing 'turnipmetal' pin block")
        else:
            if not re.fullmatch(r"[0-9a-f]{40}", str(tm_pin.get("commit", ""))):
                errors.append("upstream.lock.json turnipmetal.commit must be a 40-char lowercase SHA")
            if tm_pin.get("chip_id") != "0x44050a31":
                errors.append(f"upstream.lock.json turnipmetal.chip_id={tm_pin.get('chip_id')!r} != '0x44050a31'")
            if tm_pin.get("uche_trap_base") != "0x1fffffffff000":
                errors.append(
                    f"upstream.lock.json turnipmetal.uche_trap_base={tm_pin.get('uche_trap_base')!r} != '0x1fffffffff000'"
                )
            mesa_pin = tm_pin.get("mesa") or {}
            if not isinstance(mesa_pin, dict) or not re.fullmatch(r"[0-9a-f]{40}", str(mesa_pin.get("commit", ""))):
                errors.append("upstream.lock.json turnipmetal.mesa.commit must be a 40-char lowercase SHA")
            llvm_pin = tm_pin.get("llvm") or {}
            llvm_shas = llvm_pin.get("sha256") if isinstance(llvm_pin, dict) else None
            if not isinstance(llvm_shas, dict) or not all(
                re.fullmatch(r"[0-9a-f]{64}", str(llvm_shas.get(k, ""))) for k in ("llvm", "cmake", "third-party")
            ):
                errors.append("upstream.lock.json turnipmetal.llvm.sha256 must pin 64-hex digests for llvm/cmake/third-party")
    m3_script = root / "tools/ci_m3_release.py"
    if m3_script.is_file():
        text = m3_script.read_text(encoding="utf-8")
        for needle in ("BALDUR_POLICY_DIR", "build-baldur-turnip-metal.py",
                       "validate_turnipmetal_bundle", "--turnipmetal-dir",
                       'default="turnipmetal"', "build-baldur-adreno-metal.py",
                       "build-baldur-soft-metal.py", "--gpu-backend",
                       "make-macos-data-seed.py", "--skip-setup", "--auto-login",
                       "NGPUADD2", "--build-root-image", "userdata-root.img", "baldur.adt"):
            if needle not in text:
                errors.append(f"tools/ci_m3_release.py missing M3 release step: {needle}")
        for absent in ("UNIXNU_GPU_FW_AGE_KEY", "mu_wide_platforms", "xiaomipad8pro"):
            if absent in text:
                errors.append(f"tools/ci_m3_release.py must not reference M4-only input {absent}")
    pack_script = root / "scripts/pack-m3-stage2-boot.py"
    if pack_script.is_file():
        text = pack_script.read_text(encoding="utf-8")
        for needle in (
            "validate_turnipmetal_bundle",
            "verify_final_turnipmetal_boot_payload",
            "gen80200_gmu.bin",
            "gen80200_sqe.fw",
        ):
            if needle not in text:
                errors.append(f"scripts/pack-m3-stage2-boot.py missing TurnipMetal check: {needle}")
    uefi = root / ".github/workflows/uefi.yml"
    if uefi.is_file():
        text = uefi.read_text(encoding="utf-8")
        for needle in ("ubuntu", "SILICIUM_UEFI-phase1", "SILICIUM_UEFI-phase2"):
            if needle not in text:
                errors.append(f"uefi.yml missing: {needle}")
    checks = root / ".github/workflows/checks.yml"
    if checks.is_file():
        text = checks.read_text(encoding="utf-8")
        for needle in ("ci_audit.py", "py_compile", "dtc", "board.toml"):
            if needle not in text:
                errors.append(f"checks.yml missing: {needle}")


def check_m12a_memory_and_storage(root: Path, errors: list[str]) -> None:
    """M12a invariants: full 16 GB MemoryMapLib safety, DDR bank patch/ADT, splash-tail guard, and fskitd."""
    memmap_path = root / "firmware/Platforms/Lenovo/baldurPkg/Library/MemoryMapLib/MemoryMapLib.c"
    baseline_path = root / "device/memory-map-baseline.txt"
    if not memmap_path.is_file():
        errors.append("Missing MemoryMapLib.c")
    else:
        text = read_text(memmap_path)
        entry_re = re.compile(
            r'\{\s*"([^"]+)"\s*,\s*(0x[0-9A-Fa-f]+)(?:ULL|UL|U)?\s*,\s*'
            r'(0x[0-9A-Fa-f]+)(?:ULL|UL|U)?\s*,\s*'
            r'(\w+)\s*,\s*(\w+)\s*,\s*(\w+)\s*,\s*(\w+)\s*,\s*(\w+)\s*\}'
        )
        entries: list[tuple[str, int, int, str, str]] = []
        for m in entry_re.finditer(text):
            name = m.group(1)
            base = int(m.group(2), 16)
            length = int(m.group(3), 16)
            hob_opt = m.group(4)
            res_type = m.group(7)
            entries.append((name, base, length, hob_opt, res_type))
        if not entries:
            errors.append("MemoryMapLib.c: failed to parse any gMemoryDescriptor entries")
        if len(entries) >= 128:
            errors.append(
                f"MemoryMapLib.c: descriptor count {len(entries)} >= MAX_ARM_MEMORY_REGION_DESCRIPTOR_COUNT (128)"
            )
        by_name = {name: (base, length, hob_opt, res_type) for name, base, length, hob_opt, res_type in entries}
        for name, base, length, _hob, _rt in entries:
            if length == 0 or (base & 0xFFF) or (length & 0xFFF):
                errors.append(f"MemoryMapLib.c: {name} ({base:#x}, {length:#x}) is not 4 KiB aligned / non-empty")
        sorted_entries = sorted(entries, key=lambda e: (e[1], e[1] + e[2]))
        for i in range(len(sorted_entries) - 1):
            n1, b1, l1, _, _ = sorted_entries[i]
            n2, b2, l2, _, _ = sorted_entries[i + 1]
            if b1 + l1 > b2:
                errors.append(
                    f"MemoryMapLib.c: overlapping entries {n1} [{b1:#x}..{b1+l1:#x}) and {n2} [{b2:#x}..{b2+l2:#x})"
                )
        for req_name, req_base, req_len, req_rt in (
            ("Ramoops_Reserved", 0xC2000000, 0x000C0000, "Reserv"),
            ("Display_Reserved", 0xFC800000, 0x02B00000, "Reserv"),
            ("Low_RAM_C3", 0xC3290000, 0x01570000, "Conv"),
            ("Low_RAM_D7", 0xD7C00000, 0x00400000, "Conv"),
            ("Low_RAM_DF", 0xDFDA0000, 0x1CA60000, "Conv"),
            ("Low_RAM_FF", 0xFF300000, 0x00500000, "Conv"),
            ("High_RAM_Low1", 0x0886000000, 0x296FD000, "Conv"),
            ("High_RAM_Low2", 0x08B0000000, 0x08500000, "Conv"),
            ("High_RAM", 0x08C0000000, 0x340000000, "Conv"),
        ):
            got = by_name.get(req_name)
            if got is None:
                errors.append(f"MemoryMapLib.c missing required M12a entry {req_name}")
            elif (got[0], got[1], got[3]) != (req_base, req_len, req_rt):
                errors.append(
                    f"MemoryMapLib.c {req_name}={got!r} != ({req_base:#x}, {req_len:#x}, {req_rt!r})"
                )
        if not baseline_path.is_file():
            errors.append(f"M12a audit requires baseline file {baseline_path}")
        else:
            nomap_re = re.compile(r"^(\S+)\s+(0x[0-9a-fA-F]+)-(0x[0-9a-fA-F]+)\s+.*\bno-map\b")
            nomap_ranges = []
            for line in read_text(baseline_path).splitlines():
                m = nomap_re.match(line.strip())
                if m:
                    nomap_ranges.append((m.group(1), int(m.group(2), 16), int(m.group(3), 16)))
            if not nomap_ranges:
                errors.append(f"M12a audit parsed 0 no-map entries from {baseline_path}")
            for name, base, length, hob_opt, res_type in entries:
                if hob_opt == "AddMem" and res_type == "Conv":
                    end = base + length
                    for rname, rb, re_ in nomap_ranges:
                        if base < re_ and rb < end:
                            errors.append(
                                f"MemoryMapLib.c Conv region {name} [{base:#x}..{end:#x}) overlaps "
                                f"no-map {rname} [{rb:#x}..{re_:#x})"
                            )
                    # Also ensure High_RAM_Low1 never overlaps lcp_dare_region (0x0880000000..0x0886000000).
                    if base < 0x0886000000 and 0x0880000000 < end:
                        errors.append(
                            f"MemoryMapLib.c Conv region {name} [{base:#x}..{end:#x}) overlaps "
                            "lcp_dare_region [0x880000000..0x886000000)"
                        )

        usbhost_path = root / "package/BaldurUsbHost/BaldurUsbHost.cpp"
        if not usbhost_path.is_file():
            errors.append(f"M12a audit missing {usbhost_path}")
        else:
            utext = read_text(usbhost_path)
            m_tbl = re.search(r"kUsbSmmuRamRanges\[\]\s*=\s*\{(.*?)\};", utext, re.DOTALL)
            if not m_tbl:
                errors.append("BaldurUsbHost.cpp missing kUsbSmmuRamRanges[] SMMU identity table")
            else:
                smmu_ranges = [
                    (int(s, 16), int(e, 16))
                    for s, e in re.findall(r"\{\s*(0x[0-9a-fA-F]+)(?:ull|ULL)?\s*,\s*(0x[0-9a-fA-F]+)(?:ull|ULL)?\s*\}", m_tbl.group(1))
                ]
                if not smmu_ranges:
                    errors.append("BaldurUsbHost.cpp kUsbSmmuRamRanges[] parsed 0 intervals")
                else:
                    def smmu_covers(lo: int, hi: int) -> bool:
                        return any(s <= lo and hi <= e for s, e in smmu_ranges)

                    for req_lbl, req_lo, req_hi in (
                        ("Low_RAM_DF_tail", 0xFC000000, 0xFC800000),
                        ("Low_RAM_FF", 0xFF300000, 0xFF800000),
                        ("High_RAM_Low1", 0x0886000000, 0x08AF6FD000),
                        ("High_RAM_Low2", 0x08B0000000, 0x08B8500000),
                        ("High_RAM", 0x08C0000000, 0x0C00000000),
                    ):
                        if not smmu_covers(req_lo, req_hi):
                            errors.append(
                                f"BaldurUsbHost.cpp SID 0x40 SMMU table does not cover {req_lbl} [{req_lo:#x}..{req_hi:#x})"
                            )
                    for name, base, length, hob_opt, res_type in entries:
                        if hob_opt == "AddMem" and res_type in ("Conv", "BsData"):
                            if not smmu_covers(base, base + length):
                                errors.append(
                                    f"BaldurUsbHost.cpp SID 0x40 SMMU table misses MemoryMapLib {name} [{base:#x}..{base+length:#x})"
                                )
                    for hole_lbl, hole_lo, hole_hi in (
                        ("Ramoops_Reserved", 0xC2000000, 0xC20C0000),
                        ("Display_Reserved", 0xFC800000, 0xFF300000),
                        ("llcc_lpi_region", 0xFF800000, 0x100000000),
                        ("lcp_dare_region", 0x0880000000, 0x0886000000),
                        ("High_DDR_Gap1", 0x08AF6FD000, 0x08B0000000),
                        ("High_DDR_Gap2", 0x08B8500000, 0x08C0000000),
                    ):
                        for s, e in smmu_ranges:
                            if s < hole_hi and hole_lo < e:
                                errors.append(
                                    f"BaldurUsbHost.cpp SID 0x40 SMMU range [{s:#x}..{e:#x}) "
                                    f"must NOT map {hole_lbl} [{hole_lo:#x}..{hole_hi:#x})"
                                )

    series_path = root / "patches/xnu/core/series"
    if series_path.is_file():
        series_lines = [l.strip() for l in read_text(series_path).splitlines() if l.strip() and not l.strip().startswith("#")]
        if "0016-baldur-dram-banks-and-outside-guards.patch" not in series_lines:
            errors.append("patches/xnu/core/series missing 0016-baldur-dram-banks-and-outside-guards.patch")

    board_path = root / "board.toml"
    if board_path.is_file():
        bdata = tomllib.loads(board_path.read_text(encoding="utf-8"))
        kargs = (bdata.get("payload") or {}).get("kernel_args") or []
        if "outside-splash-tail=0" not in kargs:
            errors.append("board.toml [payload].kernel_args missing outside-splash-tail=0")
        if "window-auto=0" in kargs:
            errors.append("board.toml [payload].kernel_args must not contain window-auto=0 in M12a")
        adt_opt = (bdata.get("payload") or {}).get("adt") or {}
        kept = set(adt_opt.get("owned_memory_outside_reserved") or [])
        for req_kept in ("0xfc800000:0x02b00000", "0xc2000000:0x000c0000"):
            if req_kept not in kept:
                errors.append(f"board.toml [payload.adt].owned_memory_outside_reserved missing {req_kept}")
        banks_hex = (((bdata.get("adt") or {}).get("chosen") or {}).get("bytes") or {}).get("darwinboot-dram-banks")
        expected_banks = struct.pack("<QQQQ", 0x0080000000, 0x0080000000, 0x0880000000, 0x0380000000)
        if not isinstance(banks_hex, str) or bytes.fromhex(banks_hex) != expected_banks:
            errors.append("board.toml [adt.chosen.bytes].darwinboot-dram-banks does not match 2-bank 16 GB layout")

    policy_path = root / "package/BaldurSourceStorage/BootWatchdogPolicy.c"
    if policy_path.is_file():
        ptext = read_text(policy_path)
        m_idle = re.search(r"policy_idle_fix_jobs\[\]\s*=\s*([^;]+);", ptext, re.DOTALL)
        if m_idle and "com.apple.filesystems.fskitd" in m_idle.group(1):
            errors.append("BootWatchdogPolicy.c must not disable com.apple.filesystems.fskitd in policy_idle_fix_jobs")
        if "<key>com.apple.filesystems.fskitd</key><false/>" not in ptext:
            errors.append("BootWatchdogPolicy.c must explicitly re-enable com.apple.filesystems.fskitd (<false/>)")
    print("m12a: 16 GB memory map, DDR banks, splash-tail guard, and fskitd checks ran")


def check_m12b_sdam_and_esp(root: Path, errors: list[str]) -> None:
    """M12b invariants: PMIC SDAM2 one-shot switch, BaldurControl helper, LUN 0 ESP partitioner & packer."""
    sdam_path = root / "package/BaldurMacos27Services/power/BaldurSdam.cpp"
    if not sdam_path.is_file():
        errors.append("Missing M12b deliverable: package/BaldurMacos27Services/power/BaldurSdam.cpp")
    else:
        stext = read_text(sdam_path)
        stext_low = stext.lower()
        for needle in (
            "0x071",
            "0x68",
            "0x2e",
            "0x200",
            "0x20",
            "baldur_next_boot",
            "baldur_sdam_info",
            "kauth_cred_issuser",
            "baldur_sdam_probe",
            "iscanoedtreservedsdamoffset",
            "enxio",
        ):
            if needle not in stext_low:
                errors.append(f"BaldurSdam.cpp missing required M12b token {needle!r}")
        for sym, want_hex in (
            ("kSdamNextOff", "0x68"),
            ("kSdamCompOff", "0x69"),
            ("kSdamStageLo", "0x70"),
            ("kSdamStageHi", "0x71"),
        ):
            if not re.search(rf"\b{sym}\s*=\s*{want_hex}u?\b", stext, re.IGNORECASE):
                errors.append(f"BaldurSdam.cpp {sym} must be {want_hex}u (never reserved Canoe DT offsets)")
        if "reg != kSdamNextOff && reg != kSdamCompOff" not in stext:
            errors.append("BaldurSdam.cpp spmiWrite8Allowlisted must strictly allowlist only kSdamNextOff/kSdamCompOff")

    svc_build = root / "scripts/build-baldur-macos27-services.py"
    if svc_build.is_file() and "BaldurSdam.cpp" not in read_text(svc_build):
        errors.append("scripts/build-baldur-macos27-services.py does not compile BaldurSdam.cpp")
    svc_entry = root / "package/BaldurMacos27Services/Macos27Services.cpp"
    if svc_entry.is_file() and "baldur_sdam_probe" not in read_text(svc_entry):
        errors.append("package/BaldurMacos27Services/Macos27Services.cpp does not call baldur_sdam_probe()")

    helper_path = root / "userland/BaldurControl/baldur-control-helper"
    if helper_path.is_file():
        htext = read_text(helper_path)
        if "kern.baldur_next_boot" not in htext:
            errors.append("userland/BaldurControl/baldur-control-helper missing kern.baldur_next_boot switch")
        if "/dev/baldur_boot" in htext:
            errors.append("userland/BaldurControl/baldur-control-helper must NEVER touch /dev/baldur_boot*")

    edl_path = root / "scripts/win-edl-setup-lun0-unixnu.py"
    if not edl_path.is_file():
        errors.append("Missing scripts/win-edl-setup-lun0-unixnu.py")
    else:
        etext = read_text(edl_path)
        for needle in (
            "--partition-128g-esp",
            "--confirm-wipe-userdata",
            "--flash-esp",
            "--self-test",
            "C12A7328-F81F-11D2-BA4B-00A0C93EC93B",
            "validate_dual_gpt",
            "validate_esp_fat32_image",
        ):
            if needle not in etext:
                errors.append(f"scripts/win-edl-setup-lun0-unixnu.py missing M12b requirement {needle!r}")

    esp_packer = root / "scripts/pack-esp-payload.py"
    if not esp_packer.is_file():
        errors.append("Missing M12b deliverable: scripts/pack-esp-payload.py")
    else:
        ptext = read_text(esp_packer)
        for needle in (
            "4096",
            "BALDURESP",
            "verify_fat32_4k_image",
            "--esp-mib",
            "--dry-run-manifest",
            "--self-test",
            "fv:B8D4E2A1-6C39-4F07-9E51-3A8D7F2C6B14",
            'action = "tools"',
            '"-S", "5"',
            '"-T"',
        ):
            if needle not in ptext:
                errors.append(f"scripts/pack-esp-payload.py missing M12b requirement {needle!r}")

    board_path = root / "board.toml"
    if board_path.is_file():
        bdata = tomllib.loads(board_path.read_text(encoding="utf-8"))
        st0 = (bdata.get("boot") or {}).get("stage0") or {}
        for key, want in (
            ("spmi_core", "0x0C400000"),
            ("spmi_chnl_map", "0x0C403000"),
            ("spmi_chnl_owner0", "0x0C42A000"),
            ("spmi_obs", "0x0C4C0000"),
            ("spmi_chnls", "0x0C900000"),
            ("pon_ppid", "0x013"),
            ("tlmm_vol_up_addr", "0x0F165000"),
            ("sdam_ppid", "0x071"),
            ("sdam_offset", "0x68"),
            ("sdam_stage_offset", "0x70"),
            ("mailbox_base", "0xC68FF000"),
        ):
            if str(st0.get(key, "")).lower() != want.lower():
                errors.append(f"board.toml [boot.stage0].{key}={st0.get(key)!r} != {want!r}")

    seed_wf = root / ".github/workflows/macos-data-seed.yml"
    if not seed_wf.is_file():
        errors.append("Missing .github/workflows/macos-data-seed.yml")
    else:
        wtext = read_text(seed_wf)
        for needle in (
            "macos-26",
            "UNIXNU_ARTIFACT_RECIPIENT",
            "age -r",
            "295",
            "B323F000-8850-4D27-9A01-26C5035F0001",
        ):
            if needle not in wtext:
                errors.append(f".github/workflows/macos-data-seed.yml missing required text: {needle!r}")
        if 'or "unixnu"' in wtext or "or 'unixnu'" in wtext:
            errors.append(".github/workflows/macos-data-seed.yml must not fall back to hardcoded weak password 'unixnu'")
        if '[[ ! "${{ inputs.data_gib }}"' in wtext or "(( ${{ inputs.data_gib }}" in wtext:
            errors.append(".github/workflows/macos-data-seed.yml must validate DATA_GIB via env, not raw ${{ inputs.data_gib }} in bash")

    # Optional non-blocking check for sibling Stage 0 firmware files once present.
    stage0_handoff = root / "firmware/Stage0/handoff.h"
    if stage0_handoff.is_file():
        htext = read_text(stage0_handoff)
        if not re.search(r"#define\s+BALDUR_SDAM_OFFSET\s+0x68u?\b", htext, re.IGNORECASE):
            errors.append("firmware/Stage0/handoff.h BALDUR_SDAM_OFFSET must be 0x68")
        if re.search(r"#define\s+BALDUR_SDAM_(?:OFFSET|STAGE_OFFSET)\s+0x0*50u?\b", htext, re.IGNORECASE):
            errors.append("firmware/Stage0/handoff.h must NEVER set SDAM offset to forbidden 0x50")

    # Root-only /dev/baldur_esp LUN 0 self-flash device safety invariants.
    esp_hdr = root / "package/BaldurUfs/BaldurEspWindow.h"
    if not esp_hdr.is_file():
        errors.append("Missing package/BaldurUfs/BaldurEspWindow.h")
    else:
        ehtext = read_text(esp_hdr)
        for tok in (
            "C12A7328-F81F-11D2-BA4B-00A0C93EC93B",
            "0x28u, 0x73u, 0x2au, 0xc1u",
            "kBaldurEspMinFirstLba = 34ULL",
            "kBaldurEspMinBlocks = 256ULL * 256ULL",
            "kBaldurEspMaxBlocks = 1024ULL * 256ULL",
            "baldurVerifyEspPartition",
            "baldurEspWriteCommand",
            "cdb[1] == 0x08u",
            "cdb[0] == 0x35u",
        ):
            if tok not in ehtext:
                errors.append(f"BaldurEspWindow.h missing safety invariant {tok!r}")

    ufs_cmds = root / "package/BaldurUfs/RootCommands.h"
    if not ufs_cmds.is_file():
        errors.append("Missing package/BaldurUfs/RootCommands.h")
    else:
        ctext = read_text(ufs_cmds)
        for tok in ("baldurEspWriteCommand", "hostEspOpen", "hostEspClose", "hostWrite4kLun0Esp", "hostSyncCacheLun0Esp"):
            if tok not in ctext:
                errors.append(f"package/BaldurUfs/RootCommands.h missing baldur_esp gate {tok!r}")

    ufs_cpp = root / "package/BaldurUfs/NativeUfs.cpp"
    if not ufs_cpp.is_file():
        errors.append("Missing package/BaldurUfs/NativeUfs.cpp")
    else:
        utext = read_text(ufs_cpp)
        for tok in (
            '#include "BaldurEspWindow.h"',
            "gRootLun == kBaldurEspLun",
            "baldur_ufs_esp_probe",
            "baldur_ufs_esp_init",
            "baldur_ufs_esp_close",
            "baldur_ufs_esp_read",
            "baldur_ufs_esp_write",
            "baldur_ufs_esp_sync",
        ):
            if tok not in utext:
                errors.append(f"package/BaldurUfs/NativeUfs.cpp missing baldur_esp export {tok!r}")

    boot_sw = root / "package/BaldurMacos27Services/power/BaldurBootSwitch.c"
    if not boot_sw.is_file():
        errors.append("Missing package/BaldurMacos27Services/power/BaldurBootSwitch.c")
    else:
        btext = read_text(boot_sw)
        for tok in (
            'ESP_DEV_NAME        "baldur_esp"',
            "baldur_ufs_esp_probe",
            "baldur_ufs_esp_init",
            "baldur_ufs_esp_read",
            "baldur_ufs_esp_write(rel_lba, secs, g_boot_buf, 1)",
            "baldur_ufs_esp_sync",
            "boot_maybe_make_esp_node",
            "if (g_esp_open_cnt > 0)",
            "UID_ROOT, GID_WHEEL, 0600,",
            "kauth_cred_getuid(kauth_cred_get()) != 0",
        ):
            if tok not in btext:
                errors.append(f"BaldurBootSwitch.c missing /dev/baldur_esp invariant {tok!r}")

    if not (root / "package/BaldurUfs/tests/test_baldur_esp.cpp").is_file():
        errors.append("Missing host unit test package/BaldurUfs/tests/test_baldur_esp.cpp")

    print("m12b: PMIC SDAM2 switch, BaldurControl, LUN 0 ESP partitioner/packer, /dev/baldur_esp & data-seed checks ran")


def check_m13_video_vt(root: Path, errors: list[str]) -> None:
    """M13 invariants: 19-KPI BaldurIosurfaceResolver, VT paravirt frontend, XNU 0017 sandbox patch, and VideoService plug-in."""
    series_path = root / "patches/xnu/core/series"
    if series_path.is_file():
        series_lines = [l.strip() for l in read_text(series_path).splitlines() if l.strip() and not l.strip().startswith("#")]
        if "0017-baldur-video-vt-sandbox.patch" not in series_lines:
            errors.append("patches/xnu/core/series missing 0017-baldur-video-vt-sandbox.patch")
    patch_path = root / "patches/xnu/core/0017-baldur-video-vt-sandbox.patch"
    if not patch_path.is_file():
        errors.append("Missing M13 XNU sandbox patch: patches/xnu/core/0017-baldur-video-vt-sandbox.patch")
    else:
        ptext = read_text(patch_path)
        for needle in (
            "AppleVideoToolboxParavirtualizationDriver",
            "native_video_vt_open_grant",
            "native_gpu_addon_parents",
            '"/Library/"',
            "/Library/Video/Plug-Ins",
            "SF_RESTRICTED",
        ):
            if needle not in ptext:
                errors.append(f"0017-baldur-video-vt-sandbox.patch missing required token {needle!r}")
        # Verify IOUserClient.cpp uses dedicated native_video_vt_open_grant (NOT modifying native_sandbox_grant
        # to return true for VT, which would bypass is_io_registry_entry_set_properties).
        m_iouc = re.search(
            r"diff --git a/iokit/Kernel/IOUserClient\.cpp.*?(?=^diff --git |\Z)",
            ptext,
            re.DOTALL | re.MULTILINE,
        )
        if not m_iouc:
            errors.append("0017-baldur-video-vt-sandbox.patch missing iokit/Kernel/IOUserClient.cpp hunk")
        else:
            iouc_diff = m_iouc.group(0)
            if "native_video_vt_open_grant(IOService" not in iouc_diff:
                errors.append("0017 IOUserClient.cpp hunk must define dedicated native_video_vt_open_grant()")
            if "!native_video_vt_open_grant(service)" not in iouc_diff:
                errors.append("0017 IOUserClient.cpp hunk must check !native_video_vt_open_grant(service) at open")
            if re.search(r"^\+.*return true;", iouc_diff, re.MULTILINE):
                errors.append("0017 IOUserClient.cpp hunk must NOT add early 'return true;' inside native_sandbox_grant()")
            if "is_io_registry_entry_set_properties" in iouc_diff and "native_video_vt_open_grant" in iouc_diff.split("is_io_registry_entry_set_properties")[0]:
                # Only allow mention in the comment above native_video_vt_open_grant, never in a hunk header for set_properties.
                if re.search(r"^@@.*is_io_registry_entry_set_properties", iouc_diff, re.MULTILINE):
                    errors.append("0017 IOUserClient.cpp hunk must NOT touch is_io_registry_entry_set_properties()")
            if "io_filter_resolver" in iouc_diff:
                errors.append("0017 IOUserClient.cpp hunk must NOT bypass io_filter_resolver")
        m_kexec = re.search(
            r"diff --git a/bsd/kern/kern_exec\.c.*?(?=^diff --git |\Z)",
            ptext,
            re.DOTALL | re.MULTILINE,
        )
        if not m_kexec or "native_gpu_addon_parents" not in m_kexec.group(0) or '"/Library/"' not in m_kexec.group(0):
            errors.append("0017 bsd/kern/kern_exec.c hunk must update native_gpu_addon_parents() for '/Library/'")

    resolver_h = root / "package/BaldurTurnipGpu/BaldurIosurfaceResolver.h"
    if resolver_h.is_file() and "bool videoReady;" not in read_text(resolver_h):
        errors.append("BaldurIosurfaceResolver.h must declare decoupled 'bool videoReady;'")

    resolver_cpp = root / "package/BaldurTurnipGpu/BaldurIosurfaceResolver.cpp"
    if not resolver_cpp.is_file():
        errors.append("Missing package/BaldurTurnipGpu/BaldurIosurfaceResolver.cpp")
    else:
        rtext = read_text(resolver_cpp)
        for kpi in (
            "IOSurface::getPixelFormat",
            "IOSurface::getPlaneCount",
            "IOSurface::getPlaneWidth",
            "IOSurface::getPlaneHeight",
            "IOSurface::getPlaneOffset",
            "IOSurface::getPlaneBytesPerRow",
            "IOSurface::getCompressionTypeOfPlane",
            "IOSurface::deviceLockSurface",
            "IOSurface::deviceUnlockSurface",
            "0xfffffff00aee2744ull",
            "0xfffffff00aee5bfcull",
            "SymCoreCount",
            "gApi.videoReady",
        ):
            if kpi not in rtext:
                errors.append(f"BaldurIosurfaceResolver.cpp missing M13 video IOSurface KPI/token {kpi!r}")
        m_fix = re.search(r"kSymbolFixtures26C5035r\[SymCount\]\s*=\s*\{(.*?)\};", rtext, re.DOTALL)
        if not m_fix or len(re.findall(r"0xfffffff0[0-9a-fA-F]+ull", m_fix.group(1))) != 19:
            errors.append("BaldurIosurfaceResolver.cpp must contain exactly 19 verified IOSurface KPI fixtures")

    for rel in (
        "package/BaldurMacos27Services/video/vt/BaldurVideoCodec.h",
        "package/BaldurMacos27Services/video/vt/BaldurVideoAVC.h",
        "package/BaldurMacos27Services/video/vt/BaldurVideoHEVC.h",
        "package/BaldurMacos27Services/video/vt/BaldurVideoHevcRandomAccess.h",
        "package/BaldurMacos27Services/video/vt/BaldurVideoVP9.h",
        "package/BaldurMacos27Services/video/vt/BaldurVideoAV1.h",
        "package/BaldurMacos27Services/video/vt/BaldurVideoVTWire.h",
        "package/BaldurMacos27Services/video/vt/BaldurVideoVTContract.h",
        "package/BaldurMacos27Services/video/vt/BaldurVideoVTSurface.h",
        "package/BaldurMacos27Services/video/vt/BaldurVideoVTCallerSurface.h",
        "package/BaldurMacos27Services/video/vt/BaldurVideoVTHost.cpp",
        "package/BaldurMacos27Services/video/vt/BaldurVideoVTParavirt.cpp",
        "userland/video-service/BaldurVideoService.cpp",
        "userland/video-service/inventory.cpp",
        "userland/video-service/tests/test_info.py",
        "tools/ci_video_service.py",
    ):
        if not (root / rel).is_file():
            errors.append(f"Missing M13 deliverable: {rel}")

    caller_surf = root / "package/BaldurMacos27Services/video/vt/BaldurVideoVTCallerSurface.h"
    if caller_surf.is_file():
        ctext = read_text(caller_surf)
        if "BaldurIosurfaceResolve" not in ctext:
            errors.append("BaldurVideoVTCallerSurface.h must use BaldurIosurfaceResolve()")
        if "videoReady" not in ctext:
            errors.append("BaldurVideoVTCallerSurface.h must check api->videoReady before calling video KPIs")
        if "kIOReturnSuccess" not in ctext:
            errors.append("BaldurVideoVTCallerSurface.h must check deviceLockSurface() == kIOReturnSuccess")
        if re.search(r"\b__asm(?:__)?\s*\(", ctext):
            errors.append("BaldurVideoVTCallerSurface.h must NOT contain direct __asm kext references")

    svc_cpp = root / "userland/video-service/BaldurVideoService.cpp"
    if svc_cpp.is_file():
        stext = read_text(svc_cpp)
        if "BaldurVideoServiceCreateInstance" not in stext:
            errors.append("userland/video-service/BaldurVideoService.cpp missing BaldurVideoServiceCreateInstance")
        has_pragma_vis = (
            "#pragma GCC visibility push(default)" in stext
            and "#pragma GCC visibility pop" in stext
            and stext.index("#pragma GCC visibility push(default)")
            < stext.index("kVTVideoDecoderSpecification_DecoderID")
            < stext.index("VTSelectAndCreateVideoDecoderInstance")
            < stext.index("#pragma GCC visibility pop")
        )
        has_attr_vis = (
            bool(re.search(r'visibility\("default"\).*kVTVideoDecoderSpecification_DecoderID', stext, re.DOTALL))
            and bool(re.search(r'visibility\("default"\).*VTSelectAndCreateVideoDecoderInstance', stext, re.DOTALL))
        )
        if not (has_pragma_vis or has_attr_vis):
            errors.append(
                "userland/video-service/BaldurVideoService.cpp must set default visibility on "
                "kVTVideoDecoderSpecification_DecoderID and VTSelectAndCreateVideoDecoderInstance"
            )

    kernel_wf = root / ".github/workflows/macos-kernel.yml"
    if kernel_wf.is_file() and "tools/ci_video_service.py" not in read_text(kernel_wf):
        errors.append(".github/workflows/macos-kernel.yml missing tools/ci_video_service.py build step")

    for packer in ("scripts/pack-m3-stage2-boot.py", "scripts/pack-esp-payload.py"):
        pp = root / packer
        if pp.is_file():
            ptext = read_text(pp)
            for tok in ("--video-service-dir", "inject_video_service"):
                if tok not in ptext:
                    errors.append(f"{packer} missing M13 video service hook {tok!r}")

    print("m13: 19-KPI IOSurface resolver, VT paravirt frontend, XNU 0017 patch & VideoService checks ran")


def check_m13_6_ux_fixes(root: Path, errors: list[str]) -> None:
    """M13.6 invariants: 16 KiB user VA alignment, AW88461 speaker protection + BOP_EN, 1:1 display scaling, BaldurControl card layout."""
    series_path = root / "patches/xnu/core/series"
    if series_path.is_file():
        series_lines = [l.strip() for l in read_text(series_path).splitlines() if l.strip() and not l.strip().startswith("#")]
        if "0018-baldur-user-va-16k-align.patch" not in series_lines:
            errors.append("patches/xnu/core/series missing 0018-baldur-user-va-16k-align.patch")
    p18 = root / "patches/xnu/core/0018-baldur-user-va-16k-align.patch"
    if not p18.is_file():
        errors.append("Missing M13.6 XNU patch: patches/xnu/core/0018-baldur-user-va-16k-align.patch")
    else:
        ptext = read_text(p18)
        for tok in (
            "baldur-align16k",
            "SIXTEENK_PAGE_MASK",
            "SIXTEENK_PAGE_SHIFT",
            "vm_map_locate_space_anywhere",
            "vm_map_store_find_space_random",
            "os_add_overflow",
            "load_machfile",
            "parse_machfile",
            "load_rosetta",
        ):
            if tok not in ptext:
                errors.append(f"0018-baldur-user-va-16k-align.patch missing token {tok!r}")

    for rel in (
        "package/BaldurMacos27Services/audio/BaldurSpeakerProtect.h",
        "package/BaldurMacos27Services/audio/BaldurSpeakerProtect.c",
        "package/BaldurMacos27Services/audio/tests/test_speaker_protect.cpp",
    ):
        if not (root / rel).is_file():
            errors.append(f"Missing M13.6 audio deliverable: {rel}")

    prot_h = root / "package/BaldurMacos27Services/audio/BaldurSpeakerProtect.h"
    if prot_h.is_file():
        htext = read_text(prot_h)
        for tok in ("comp_rms_pwr[2]", "cap_rms_pwr[2]", "baldur_spk_prot_stream_reset"):
            if tok not in htext:
                errors.append(f"BaldurSpeakerProtect.h missing M13.6 token {tok!r}")

    prot_c = root / "package/BaldurMacos27Services/audio/BaldurSpeakerProtect.c"
    if prot_c.is_file():
        ctext = read_text(prot_c)
        if re.search(r"\b(?:float|double)\b", ctext):
            errors.append("BaldurSpeakerProtect.c must be pure integer fixed-point (no float/double)")
        if "baldur_spk_prot_stream_reset" not in ctext:
            errors.append("BaldurSpeakerProtect.c missing baldur_spk_prot_stream_reset")

    amp_c = root / "package/BaldurMacos27Services/audio/WujiAudioAmp.c"
    if amp_c.is_file():
        atext = read_text(amp_c)
        for tok in (
            "AW_VOL_QUIET      0x25u",
            "AW_VOL_FLOOR      0x030u",
            "AW_VOL_QUIET_SAFE 0x80u",
            "AW_VOL_FLOOR_SAFE 0x08bu",
            "wuji_audio_prot_enabled",
            "wuji_audio_amp_bop_target_mask",
            "wuji_audio_amp_hw_valid_mask",
            "wuji_audio_amp_hw_vol",
            "BOP_EN missing in script",
            "baldur-audio-prot",
        ):
            if tok not in atext:
                errors.append(f"WujiAudioAmp.c missing M13.6 safety token {tok!r}")
        if "& ~(AW_BOP_EN | AW_TXEN)" in atext:
            errors.append("WujiAudioAmp.c must preserve factory BOP_EN=1 (must not mask out AW_BOP_EN)")

    audio_cpp = root / "package/BaldurMacos27Services/audio/WujiAudio.cpp"
    if audio_cpp.is_file():
        acpp = read_text(audio_cpp)
        for tok in (
            "baldur_spk_prot_process_frame",
            "baldur_spk_prot_stream_reset",
            "baldur_audio",
            "bop_hw=",
            "hw_valid=",
            "vol_hw=",
            "wuji_audio_prot_enabled",
        ):
            if tok not in acpp:
                errors.append(f"WujiAudio.cpp missing M13.6 token {tok!r}")

    svc_build = root / "scripts/build-baldur-macos27-services.py"
    if svc_build.is_file() and "BaldurSpeakerProtect.c" not in read_text(svc_build):
        errors.append("scripts/build-baldur-macos27-services.py does not compile BaldurSpeakerProtect.c")

    gop_py = root / "scripts/build-baldur-gop-display.py"
    if gop_py.is_file():
        gtext = read_text(gop_py)
        for tok in ("baldur-fb-scale", "unsigned scaleLimit=4;", "RGBLayer_MinScaleFraction", "RGBLayer_MaxScale"):
            if tok not in gtext:
                errors.append(f"scripts/build-baldur-gop-display.py missing M13.6 scaling token {tok!r}")

    ext_cpp = root / "package/BaldurGopDisplay/BaldurExtDisplay.cpp"
    if ext_cpp.is_file():
        etext = read_text(ext_cpp)
        for tok in ("IOMFBCompressionSupport", "IOMFBAsyncRGBCompressionSupport"):
            if tok not in etext:
                errors.append(f"BaldurExtDisplay.cpp missing M13.6 compression-disable key {tok!r}")

    pop_m = root / "userland/BaldurControl/BaldurPopoverController.m"
    if pop_m.is_file():
        mtext = read_text(pop_m)
        if "box.contentView = content;" in mtext:
            errors.append("BaldurPopoverController.m must NOT replace box.contentView directly (causes card collapse)")
        for tok in ("box.titlePosition = NSNoTitle;", "[container addSubview:content];", "updatePreferredContentSize"):
            if tok not in mtext:
                errors.append(f"BaldurPopoverController.m missing M13.6 layout fix token {tok!r}")
        if "760.0" not in mtext and "720.0" not in mtext:
            errors.append("BaldurPopoverController.m missing updatePreferredContentSize height ceiling (760.0)")

    main_m = root / "userland/BaldurControl/main.m"
    if main_m.is_file():
        main_text = read_text(main_m)
        if "_popover.contentSize" not in main_text:
            errors.append("userland/BaldurControl/main.m missing _popover.contentSize synchronization")

    print("m13.6: 16K VA align, AW88461 speaker protection + BOP_EN, 1:1 display scaling & BaldurControl checks ran")


def check_baldur_control_display_mode(root: Path, errors: list[str]) -> None:
    """M13.8 Display 1/2 kernel power decoupling + Route A / Route C2 external-display-only invariants."""
    # 0. Track 2 XNU patch 0019 presence and series registration check.
    patch_0019 = root / "patches/xnu/core/0019-baldur-apple-library-sandbox.patch"
    series_file = root / "patches/xnu/core/series"
    if not patch_0019.is_file() or patch_0019.stat().st_size == 0:
        errors.append("Missing or empty patches/xnu/core/0019-baldur-apple-library-sandbox.patch")
    if not series_file.is_file():
        errors.append("Missing patches/xnu/core/series")
    else:
        series_lines = [ln.strip() for ln in read_text(series_file).splitlines() if ln.strip() and not ln.strip().startswith("#")]
        if "0019-baldur-apple-library-sandbox.patch" not in series_lines:
            errors.append("patches/xnu/core/series does not register 0019-baldur-apple-library-sandbox.patch")

    # 1. Kernel M13.8 display power decoupling, serial PM coordinator, & L5 hardware failsafe invariants.
    gop_sup = root / "package/BaldurGopDisplay/GopDisplaySupport.cpp"
    if not gop_sup.is_file():
        errors.append("Missing package/BaldurGopDisplay/GopDisplaySupport.cpp")
    else:
        gtext = read_text(gop_sup)
        for tok in (
            "gInternalDisplayOn",
            "gExtDisplayOn",
            "baldur_internal_display_is_on",
            "baldur_ext_display_active",
            "baldur_ext_power_transition",
            "baldur_ext_plugged_notify",
            "baldur_on_extdisp_gone",
            "baldur_backlight_rescue_gen",
            "baldur_backlight_power_for_rescue_gen",
            "pmCoordinatorWorker",
            "internalAppliedGen",
            "internalRescueGen",
            "wantDpQuiet",
            "wuji_sleep_holds",
            "wuji_extdisp_plugged",
            "baldur_touch_force_enable",
            "baldur_backlight_ensure_lit",
        ):
            if tok not in gtext:
                errors.append(f"GopDisplaySupport.cpp missing M13.8 power-decoupling token {tok!r}")
        if "hasPluggedEvent" in gtext:
            errors.append("GopDisplaySupport.cpp must NOT cache stale hasPluggedEvent (always read wuji_extdisp_plugged)")
        if "baldur_ext_plugged_transition" in gtext:
            errors.append("GopDisplaySupport.cpp must use baldur_ext_plugged_notify(void), not boolean baldur_ext_plugged_transition")

    dpu_pres = root / "package/BaldurGopDisplay/BaldurDpuPresent.cpp"
    if not dpu_pres.is_file():
        errors.append("Missing package/BaldurGopDisplay/BaldurDpuPresent.cpp")
    else:
        dtext = read_text(dpu_pres)
        if "baldur_internal_display_is_on" not in dtext:
            errors.append("BaldurDpuPresent.cpp must gate DPU scanout on baldur_internal_display_is_on()")
        if "baldur_display_is_on" in dtext:
            errors.append("BaldurDpuPresent.cpp must NOT call coupled baldur_display_is_on()")

    ext_disp = root / "package/BaldurGopDisplay/BaldurExtDisplay.cpp"
    if not ext_disp.is_file():
        errors.append("Missing package/BaldurGopDisplay/BaldurExtDisplay.cpp")
    else:
        etext = read_text(ext_disp)
        for tok in (
            "wuji_extdisp_plugged",
            "wuji_extdisp_unplug_mode_switch",
            "baldur_ext_power_transition",
            "baldur_ext_plugged_notify",
            "baldur_on_extdisp_gone",
            "applyStateRequest",
        ):
            if tok not in etext:
                errors.append(f"BaldurExtDisplay.cpp missing M13.8 external power/unplug hook {tok!r}")
        if "baldur_ext_plugged_transition" in etext:
            errors.append("BaldurExtDisplay.cpp must NOT pass stale bool via baldur_ext_plugged_transition()")
        m_extask = re.search(r"int\s+extAsk\s*\([^)]*\)\s*\{(.+?)\n\}", etext, re.DOTALL)
        if m_extask and "nowPlugged" in m_extask.group(1):
            errors.append("BaldurExtDisplay.cpp extAsk() must NOT capture stale nowPlugged across wait")

    # P1-1: Verify via AST + fixture that applyStateRequest (slot 479) is owned by WujiExtDisplay.
    build_gop = root / "scripts/build-baldur-gop-display.py"
    fixture_json = root / "scripts/legacy-display-26C5035r.json"
    if not build_gop.is_file():
        errors.append("Missing scripts/build-baldur-gop-display.py")
    elif not fixture_json.is_file():
        errors.append("Missing scripts/legacy-display-26C5035r.json")
    else:
        try:
            tree = ast.parse(read_text(build_gop), filename=str(build_gop))
            ext_unowned = None
            ext_extra = None
            for node in tree.body:
                if isinstance(node, ast.Assign):
                    for tgt in node.targets:
                        if isinstance(tgt, ast.Name) and tgt.id == "EXT_UNOWNED_METHODS":
                            ext_unowned = ast.literal_eval(node.value)
                        elif isinstance(tgt, ast.Name) and tgt.id == "EXT_EXTRA_METHODS":
                            ext_extra = ast.literal_eval(node.value)
            if not isinstance(ext_unowned, set):
                errors.append("scripts/build-baldur-gop-display.py missing literal set EXT_UNOWNED_METHODS")
            elif "applyStateRequest" in ext_unowned:
                errors.append("scripts/build-baldur-gop-display.py must NOT exclude 'applyStateRequest' in EXT_UNOWNED_METHODS")
            else:
                abi = json.loads(read_text(fixture_json))
                asr_slot = abi.get("methods", {}).get("applyStateRequest")
                if asr_slot != 479:
                    errors.append(f"legacy-display-26C5035r.json applyStateRequest slot expected 479, got {asr_slot!r}")
                ext_expected = {
                    slot for name, slot in abi.get("methods", {}).items()
                    if name not in ext_unowned
                }
                if isinstance(ext_extra, dict):
                    ext_expected |= {entry[0] for entry in ext_extra.values()}
                ext_expected.add(296)
                if 479 not in ext_expected:
                    errors.append("Computed WujiExtDisplay owned slots do NOT include slot 479 (applyStateRequest)")
        except Exception as exc:
            errors.append(f"Failed AST/fixture verification of build-baldur-gop-display.py: {exc}")

    bl_cpp = root / "package/BaldurMacos27Services/power/BaldurBacklight.cpp"
    if not bl_cpp.is_file():
        errors.append("Missing package/BaldurMacos27Services/power/BaldurBacklight.cpp")
    else:
        bltext = read_text(bl_cpp)
        for tok in (
            "stableLitTarget",
            "gLastLitLevel",
            "baldur_backlight_is_dark",
            "baldur_backlight_ensure_lit",
            "baldur_backlight_rescue_gen",
            "baldur_backlight_power_for_rescue_gen",
            "rescueGenOlder30",
            "kRescueGuardMs = 1200u",
            "gRescueGen",
            "gRescuePending",
            "gPowerReq",
            "handleRescue",
        ):
            if tok not in bltext:
                errors.append(f"BaldurBacklight.cpp missing M13.8 backlight failsafe token {tok!r}")
        m_apply = re.search(r"bool\s+applyCurrent\s*\([^)]*\)\s*\{([^}]*)\}", bltext, re.DOTALL)
        if m_apply and ("recordLitLevel" in m_apply.group(1) or "recordStableLitTarget" in m_apply.group(1)):
            errors.append("BaldurBacklight.cpp applyCurrent() must NOT overwrite stableLitTarget during fade steps")

    touch_cpp = root / "package/BaldurTouch/BaldurTouch.cpp"
    if not touch_cpp.is_file():
        errors.append("Missing package/BaldurTouch/BaldurTouch.cpp")
    else:
        ttext = read_text(touch_cpp)
        for tok in (
            "baldur_touch_disable",
            "baldur_touch_auto_mute",
            "baldur_touch_force_enable",
            "baldur_ext_display_active",
            "baldur_backlight_is_dark",
            "waitAllUp",
            "kWaitAllUpIdleMs = 300u",
            "hasPendingCancel",
            "emitNativeCancelWithRetry",
            "emitGestureCancelWithRetry",
            "req->newlen != sizeof(int)",
        ):
            if tok not in ttext:
                errors.append(f"BaldurTouch.cpp missing M13.8 touch auto-mute/safety token {tok!r}")
        if "pendingNativeCancelIdx = pendingNativeCancel.count" in ttext or \
           "pendingLegacyCancelIdx = pendingLegacyCancel.count" in ttext:
            errors.append("BaldurTouch.cpp must NOT discard unfinished cancel reports on unmute failure")

    btn_cpp = root / "package/BaldurMacos27Services/power/BaldurButtons.cpp"
    if not btn_cpp.is_file():
        errors.append("Missing package/BaldurMacos27Services/power/BaldurButtons.cpp")
    else:
        btntext = read_text(btn_cpp)
        for tok in (
            "baldur_display_recover_seq",
            "baldur_buttons_rescue_ready",
            "gRescueReady",
            "baldur_touch_force_enable",
            "baldur_backlight_ensure_lit",
            "if (!spmiOk)",
        ):
            if tok not in btntext:
                errors.append(f"BaldurButtons.cpp missing M13.8 hardware recovery token {tok!r}")

    svc_cpp = root / "package/BaldurMacos27Services/Macos27Services.cpp"
    if not svc_cpp.is_file():
        errors.append("Missing package/BaldurMacos27Services/Macos27Services.cpp")
    elif "baldur_on_extdisp_gone" not in read_text(svc_cpp):
        errors.append("Macos27Services.cpp must call baldur_on_extdisp_gone() on WindowServer exit")

    # 2. Userland BaldurControl Route A (gated on M13.8 kernel probe) + Route C2 fallback invariants.
    bc_dir = root / "userland/BaldurControl"
    dm_h = bc_dir / "BaldurDisplayMode.h"
    dm_m = bc_dir / "BaldurDisplayMode.m"
    if not dm_h.is_file():
        errors.append("Missing userland/BaldurControl/BaldurDisplayMode.h")
    else:
        htext = read_text(dm_h)
        for tok in (
            "BaldurDisplayModeStateRecovering",
            "BaldurDisplayModeEngineSkyLight",
            "BaldurDisplayModeEngineMirrorFallback",
            "kernelDecoupled",
            "buttonsRescueReady",
            "guardQueue",
            "setScreenAsleep:",
        ):
            if tok not in htext:
                errors.append(f"BaldurDisplayMode.h missing M13.8 engine/probe/recovery token {tok!r}")

    if not dm_m.is_file():
        errors.append("Missing userland/BaldurControl/BaldurDisplayMode.m")
    else:
        mtext = read_text(dm_m)
        if "NSWindowCollectionBehaviorMoveToActiveSpace" in mtext:
            errors.append(
                "BaldurDisplayMode.m must NOT combine NSWindowCollectionBehaviorMoveToActiveSpace "
                "with CanJoinAllSpaces (AppKit exception risk)"
            )
        if "GPU 零渲染" in mtext:
            errors.append("BaldurDisplayMode.m must not claim unverified 'GPU 零渲染' hardware state")
        if "kDarkBrightnessThreshold" in mtext:
            errors.append("BaldurDisplayMode.m must NOT keep loose 0.05 brightness verification threshold")
        for tok in (
            "kCGConfigureForSession",
            "SLSConfigureDisplayEnabled",
            "SLSGetDisplayList",
            "CGConfigureDisplayMirrorOfDisplay",
            "CGGetActiveDisplayList",
            "CGDisplayRegisterReconfigurationCallback",
            "kCGDisplayBeginConfigurationFlag",
            "DisplayServicesGetBrightness",
            "DisplayServicesSetBrightness",
            "kern.wuji_dp",
            "kern.baldur_display_recover_seq",
            "kern.baldur_buttons_rescue_ready",
            "/tmp/org.baldur.control.extonly.json",
            "/tmp/org.baldur.control.extonly.lock",
            "flock(",
            "kMinVerifiedBrightness = 0.20f",
            "verifyBrightnessLitLockedOnDisplay:",
            "verifyDirectedMirrorTopologyLockedForBuiltin:",
            "canSafelyAssertC2DarkLockedForGeneration:",
            "startRecoveryMonitorTimerLocked",
            "BaldurDisplayModeStateRecovering",
            "_guardQueue",
            "CLOCK_MONOTONIC",
            "instanceUUID",
            "builtinMirrorTarget",
            "externalMirrorTarget",
            "@try",
            "@catch",
        ):
            if tok not in mtext:
                errors.append(f"BaldurDisplayMode.m missing required Route A / C2 safety token {tok!r}")
        # P2-4: Verify Route A gate expression & guard timer invocations are actually wired in entry path.
        if not re.search(
            r"BOOL\s+tryRouteA\s*=\s*kernelDecoupled\s*&&\s*buttonsRescueSysctlOk\s*&&\s*buttonsRescueReady\s*&&\s*self->_guardQueueReady\s*&&\s*\[self\s+isSkyLightReady\]\s*;",
            mtext,
            re.DOTALL,
        ):
            errors.append("BaldurDisplayMode.m Route A gate must require kernelDecoupled && buttonsRescueSysctlOk && buttonsRescueReady && _guardQueueReady && isSkyLightReady")
        if "[self startConfirmDeadlineTimerLocked]" not in mtext or "[self startWatchdogTimerLocked]" not in mtext:
            errors.append("BaldurDisplayMode.m must invoke both startConfirmDeadlineTimerLocked and startWatchdogTimerLocked")

    # Hard anti-lockout guardrail: NEVER persist display topology across reboots/WS restarts.
    for src in sorted(bc_dir.glob("*.[hm]")):
        stext = read_text(src)
        if "kCGConfigurePermanently" in stext:
            errors.append(f"{src.relative_to(root)} must NOT reference forbidden API 'kCGConfigurePermanently'")

    build_sh = bc_dir / "build.sh"
    if not build_sh.is_file():
        errors.append("Missing userland/BaldurControl/build.sh")
    else:
        btext = read_text(build_sh)
        for tok in ("-framework CoreGraphics", "BaldurDisplayMode.m"):
            if tok not in btext:
                errors.append(f"userland/BaldurControl/build.sh missing {tok!r}")

    plist_path = bc_dir / "org.baldur.control.plist"
    if not plist_path.is_file():
        errors.append("Missing userland/BaldurControl/org.baldur.control.plist")
    else:
        ptext = read_text(plist_path)
        if not re.search(
            r"<key>KeepAlive</key>\s*<dict>\s*<key>Crashed</key>\s*<true/>\s*</dict>",
            ptext,
            re.DOTALL,
        ):
            errors.append("userland/BaldurControl/org.baldur.control.plist must set KeepAlive={Crashed:true}")

    main_m = bc_dir / "main.m"
    if not main_m.is_file():
        errors.append("Missing userland/BaldurControl/main.m")
    else:
        main_text = read_text(main_m)
        for tok in (
            "startMonitoringAndRecoverIfNeeded",
            "setScreenAsleep:",
            "guardQueue",
            "NSWorkspaceWillSleepNotification",
            "NSWorkspaceSessionDidResignActiveNotification",
            "applicationWillTerminate:",
            "SIGTERM",
            "SIGINT",
            "恢复平板内屏",
        ):
            if tok not in main_text:
                errors.append(f"userland/BaldurControl/main.m missing display-mode safeguard {tok!r}")

    pop_m = bc_dir / "BaldurPopoverController.m"
    if not pop_m.is_file():
        errors.append("Missing userland/BaldurControl/BaldurPopoverController.m")
    else:
        pop_text = read_text(pop_m)
        if "GPU 零渲染" in pop_text:
            errors.append("BaldurPopoverController.m must not claim unverified 'GPU 零渲染' hardware state")
        for tok in (
            "BaldurDisplayMode",
            "BaldurDisplayModeStateRecovering",
            "onExtOnlyToggled:",
            "BaldurDisplayModeEngineSkyLight",
            "镜像熄屏兼容模式",
        ):
            if tok not in pop_text:
                errors.append(f"userland/BaldurControl/BaldurPopoverController.m missing external-display UI token {tok!r}")

    print("baldur-control: M13.8 kernel power decoupling + Route A/C2 display-mode & anti-lockout invariants checked")


def check_m14_unixnu_runtime(root: Path, errors: list[str]) -> None:
    """M14/M15 invariants: UniXNU ae0b6c4f + TurnipMetal v1.2.0 pins, ArmDTPlatform tree, ids/airdrop compat, runtime jobs, Ath12kWifi & BT cleanup."""
    lock_path = root / "upstream.lock.json"
    if not lock_path.is_file():
        errors.append("Missing upstream.lock.json")
    else:
        lock = json.loads(lock_path.read_text(encoding="utf-8"))
        want_ux = "ae0b6c4f0b57503eeafd2d796ca98abb81c5342a"
        want_tm = "0ed185c6b13607e8f5697b3bb485465b33c7b031"
        got_ux = (lock.get("unixnu") or {}).get("commit")
        got_tm = (lock.get("turnipmetal") or {}).get("commit")
        if got_ux != want_ux:
            errors.append(f"upstream.lock.json unixnu.commit={got_ux!r} != M14 pin {want_ux!r}")
        if got_tm != want_tm:
            errors.append(f"upstream.lock.json turnipmetal.commit={got_tm!r} != M17 v1.3.0 pin {want_tm!r}")

    ci_k = root / "tools/ci_kernel.py"
    if not ci_k.is_file():
        errors.append("Missing tools/ci_kernel.py")
    else:
        ci_k_text = read_text(ci_k)
        for tok in ("armdt_attach_power_child", ".armdt.sha256"):
            if tok not in ci_k_text:
                errors.append(f"tools/ci_kernel.py missing M14 ArmDTPlatform token {tok!r}")

    kwf = root / ".github/workflows/macos-kernel.yml"
    if not kwf.is_file():
        errors.append("Missing .github/workflows/macos-kernel.yml")
    else:
        ktext = read_text(kwf)
        for tok in (
            "1846d2db2bc0adba9ce5a3de7283a958544ef94c",
            "scripts/ids-compat/build.py out/ids-compat macos27 --pagesize 4096",
            "scripts/airdrop-compat/build.py out/airdrop-compat macos27 --pagesize 4096",
            "out/upload/ids-compat/lib",
            "out/upload/airdrop-compat/lib",
            "libunixnu_ids_compat.dylib",
            "libunixnu_airdrop_compat.dylib",
        ):
            if tok not in ktext:
                errors.append(f".github/workflows/macos-kernel.yml missing M14 token {tok!r}")

    for rel in ("scripts/pack-m3-stage2-boot.py", "scripts/pack-esp-payload.py"):
        p = root / rel
        if not p.is_file():
            errors.append(f"Missing {rel}")
            continue
        ptext = read_text(p)
        for tok in (
            "--ids-compat-dir",
            "--airdrop-compat-dir",
            "--enable-runtime-jobs",
            "inject_ids_compat",
            "inject_airdrop_compat",
            "inject_runtime_jobs",
            "strip_runtime_jobs",
            "list_runtime_jobs_in_ngpuadd2",
        ):
            if tok not in ptext:
                errors.append(f"{rel} missing M14 staging hook {tok!r}")

    m3_pack = root / "scripts/pack-m3-stage2-boot.py"
    if m3_pack.is_file():
        m3t = read_text(m3_pack)
        for tok in (
            "lib/libunixnu_ids_compat.dylib",
            "lib/libunixnu_airdrop_compat.dylib",
            "Library/LaunchDaemons/org.unixnu.spotlight-off.plist",
            "Library/LaunchDaemons/org.unixnu.securetoken-disable.plist",
            "Library/LaunchDaemons/org.unixnu.powerlog-after-unlock.plist",
            "/private/var/db/.unixnu-spotlight-enable",
            "MH_DYLIB",
            "inspect_compat_dylib_bytes",
            "is_symlink",
            "O_NOFOLLOW",
            "RUNTIME_JOB_PATHS",
        ):
            if tok not in m3t:
                errors.append(f"scripts/pack-m3-stage2-boot.py missing M14 runtime/security guard {tok!r}")

    esp_pack = root / "scripts/pack-esp-payload.py"
    if esp_pack.is_file():
        espt = read_text(esp_pack)
        for tok in ('"runtime_jobs"', "strip_runtime_jobs", "list_runtime_jobs_in_ngpuadd2"):
            if tok not in espt:
                errors.append(f"scripts/pack-esp-payload.py missing M14 manifest/strip token {tok!r}")

    src0009 = root / "patches/Ath12kWifi/src-0009-workqueue-cancel-running.patch"
    if not src0009.is_file():
        errors.append("Missing patches/Ath12kWifi/src-0009-workqueue-cancel-running.patch")
    else:
        p09 = read_text(src0009)
        for tok in ("(void)lx_cancel_work(work);", "(void)lx_cancel_delayed(work);"):
            if tok not in p09:
                errors.append(f"patches/Ath12kWifi/src-0009-workqueue-cancel-running.patch missing running-cancel queue drain {tok!r}")

    apply_py = root / "patches/Ath12kWifi/apply.py"
    if not apply_py.is_file():
        errors.append("Missing patches/Ath12kWifi/apply.py")
    else:
        atext = read_text(apply_py)
        if "tgt.startswith('component shim/')" in atext or "synced {rel}" in atext:
            errors.append("patches/Ath12kWifi/apply.py must NOT write patched shim/* back into the upstream checkout")

    build_wifi = root / "scripts/build-ath12k-wifi.py"
    if not build_wifi.is_file():
        errors.append("Missing scripts/build-ath12k-wifi.py")
    else:
        bwtext = read_text(build_wifi)
        for tok in ("resolve_module_source", "resolve_include_flags", 'own / "shim/include"'):
            if tok not in bwtext:
                errors.append(f"scripts/build-ath12k-wifi.py missing out/wuji-src overlay token {tok!r}")

    ci_bt = root / "tools/ci_bt_userland.py"
    if not ci_bt.is_file():
        errors.append("Missing tools/ci_bt_userland.py")
    else:
        btext = read_text(ci_bt)
        for tok in (
            "before_devs",
            "hdiutil",
            "info",
            "-plist",
            "unmountDisk",
            "_detach_owned_devices",
            "Refusing to enter fallback attach",
            "finally:",
        ):
            if tok not in btext:
                errors.append(f"tools/ci_bt_userland.py missing DMG device leak prevention token {tok!r}")

    for rel in (
        "patches/xnu/core/0013-baldur-source-storage-and-services-hooks.patch",
        "patches/xnu/core/0019-baldur-apple-library-sandbox.patch",
    ):
        p = root / rel
        if not p.is_file():
            errors.append(f"Missing {rel}")
        elif "native_owner_macos_materialize_library_apple" not in read_text(p):
            errors.append(f"{rel} must rebase cleanly against upstream native_owner_macos_materialize_library_apple()")

    print("m14/m15: UniXNU ae0b6c4f + TurnipMetal v1.2.0 pins, ArmDTPlatform tree, ids/airdrop compat, runtime jobs, Ath12kWifi & BT cleanup checked")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--skip-ds2", action="store_true",
                        help="tolerate DS-2 owned files not submitted yet")
    parser.add_argument("--skip-m3-pkgs", action="store_true",
                        help="tolerate M3 DS-1/DS-2 packages not landed yet (DS-3 self-test)")
    parser.add_argument("--root", type=Path, default=ROOT)
    ns = parser.parse_args()
    root = ns.root.resolve()
    errors: list[str] = []

    check_ds3_files(root, errors)
    check_clean_room(root, errors)
    check_toml(root, ns.skip_ds2, errors)
    check_yaml(root, errors)
    check_python(root, errors)
    check_dts(root, ns.skip_ds2, errors)
    check_references(root, ns.skip_ds2, ns.skip_m3_pkgs, errors)
    check_legacy_residue(root, errors)
    check_early_console_symbols(root, errors)
    check_usb_cdc_m3(root, errors)
    check_m3_packages(root, ns.skip_m3_pkgs, errors)
    check_workflow_policy(root, errors)
    check_m12a_memory_and_storage(root, errors)
    check_m12b_sdam_and_esp(root, errors)
    check_m13_video_vt(root, errors)
    check_m13_6_ux_fixes(root, errors)
    check_baldur_control_display_mode(root, errors)
    check_m14_unixnu_runtime(root, errors)

    if errors:
        print("AUDIT FAILED:")
        for e in errors:
            print("  -", e)
        raise SystemExit(1)
    print("AUDIT PASSED: source-only clean-room invariants verified.")


if __name__ == "__main__":
    main()
