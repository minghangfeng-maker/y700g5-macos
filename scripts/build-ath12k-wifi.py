#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Compile the official UniXNU/Ath12kWifi module to arm64e kernel objects.

Usage:
  build-ath12k-wifi.py <module dir> <output dir> [--patches <dir>] [--triple <target>]

Prints one line "OBJ <path>" per compiled and symbol-prefixed object file.
"""
from __future__ import annotations

import hashlib
import json
import os
import shlex
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path


def find_llvm_tool(name: str) -> str:
    direct = shutil.which(name)
    if direct:
        return direct
    for base in (Path("/opt/homebrew/opt/llvm/bin"), Path("/usr/local/opt/llvm/bin")):
        cand = base / name
        if cand.is_file():
            return str(cand)
    try:
        prefix = subprocess.check_output(["brew", "--prefix", "llvm"], text=True).strip()
        cand = Path(prefix) / "bin" / name
        if cand.is_file():
            return str(cand)
    except Exception:
        pass
    raise SystemExit(f"Required LLVM tool not found: {name}")


def resolve_module_source(module: Path, own: Path, rel: str) -> Path:
    """Prefer patched files staged under out/wuji-src/ (src/, include/, shim/) over upstream module checkout."""
    if own != module:
        cand = own / rel
        if cand.is_file():
            return cand
    return module / rel


def resolve_include_flags(module: Path, own: Path, resource: str) -> list[str]:
    """Build include search flags preferring out/wuji-src/{shim,include,src} when patched."""
    inc: list[str] = ["-nostdinc"]
    if own != module and (own / "shim/libc").is_dir():
        inc += ["-isystem", str(own / "shim/libc")]
    inc += ["-isystem", str(module / "shim/libc"), "-isystem", resource, "-include", "lx_pci.h"]
    if own != module and (own / "shim/include").is_dir():
        inc += ["-I", str(own / "shim/include")]
    inc += ["-I", str(module / "shim/include")]
    if own != module and (own / "include").is_dir():
        inc += ["-I", str(own / "include")]
    inc += ["-I", str(module / "include")] if own == module or (module / "include").is_dir() else []
    inc += ["-I", str(module / "out/pinned"), "-I", str(own / "src")]
    if own != module and (module / "src").is_dir():
        inc += ["-I", str(module / "src")]
    inc += ["-I", str(module / "out")]
    return inc


def resolve_tree_include_flags(module: Path, own: Path) -> dict[str, list[str]]:
    crypto_inc = []
    if own != module and (own / "shim/crypto").is_dir():
        crypto_inc += ["-I", str(own / "shim/crypto")]
    crypto_inc += ["-I", str(module / "shim/crypto"), "-I", str(module / "out/crypto")]
    return {
        "ath12k": ["-I", str(module / "out/ath12k-src"), "-I", str(module / "out/ath12k-src/wifi7")],
        "mhi": ["-I", str(module / "out/mhi-src")],
        "qmi": ["-I", str(module / "out/os-src")],
        "mac80211": ["-I", str(module / "out/mac80211")],
        "cfg80211": ["-I", str(module / "out/cfg80211")],
        "generated": ["-I", str(module / "out/cfg80211")],
        "crypto": crypto_inc,
    }


def collect_compile_jobs(module: Path, own: Path, out: Path) -> list[tuple[Path, Path, list[str]]]:
    trees = resolve_tree_include_flags(module, own)
    jobs: list[tuple[Path, Path, list[str]]] = []
    for line in (module / "tools/sources.txt").read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        tree, _, name = line.partition(":") if ":" in line else ("", "", line)
        if tree == "ath12k":
            src = module / "out/ath12k-src" / name
        elif tree == "mhi":
            src = module / "out/mhi-src" / name
        elif tree == "qmi":
            src = module / "out/os-src" / name
        elif tree in ("mac80211", "cfg80211", "crypto"):
            src = module / "out" / tree / name
        elif tree == "generated":
            src = module / "out" / name
        else:
            src = resolve_module_source(module, own, name)
        obj = out / (("w7_" if "/wifi7/" in str(src) else (tree + "_" if tree else "")) + src.stem + ".o")
        extra = trees.get(tree, trees["ath12k"] if name.startswith("src/") else [])
        if name.startswith("src/nw_cfg80211_") or name == "src/nw_awdl_bridge.c":
            extra = trees["cfg80211"]
        if name == "src/nw_fils.c":
            extra = trees["mac80211"]
        if name == "src/nw_crypto_mac80211.c":
            extra = trees["crypto"] + trees["mac80211"]
        if tree == "crypto" and name == "aes-siv.c":
            extra = [*extra, "-Daes_siv_encrypt=nw_aes_siv_encrypt", "-Daes_siv_decrypt=nw_aes_siv_decrypt"]
        jobs.append((src, obj, extra))
    return jobs


def main() -> None:
    if len(sys.argv) < 3:
        raise SystemExit("Usage: build-ath12k-wifi.py <module dir> <output dir> [--patches <dir>] [--triple <target>]")
    module = Path(sys.argv[1]).resolve()
    out = Path(sys.argv[2]).resolve()
    patches = Path(sys.argv[sys.argv.index("--patches") + 1]).resolve() if "--patches" in sys.argv else None
    triple = sys.argv[sys.argv.index("--triple") + 1] if "--triple" in sys.argv else "arm64e-apple-macos27.0"

    out.mkdir(parents=True, exist_ok=True)
    (out / "build-report.json").unlink(missing_ok=True)
    raw = out / "raw"
    raw.mkdir(exist_ok=True)

    lock = json.loads((module / "tools/source-lock.json").read_text(encoding="utf-8"))
    for name in ("linux", "freebsd"):
        checkout = module / "deps" / name
        if checkout.exists():
            continue
        checkout.mkdir(parents=True)
        for step in (
            ["init", "-q"],
            ["remote", "add", "origin", lock[name]["url"]],
            ["sparse-checkout", "set", "--cone"],
            ["fetch", "-q", "--depth", "1", "--filter=blob:none", "origin", lock[name]["commit"]],
            ["checkout", "-q", "FETCH_HEAD"],
        ):
            subprocess.run(["git", "-C", str(checkout), *step], check=True, stdout=subprocess.DEVNULL)

    subprocess.run(["bash", str(module / "tools/fetch-sources.sh")], check=True, stdout=sys.stderr)
    subprocess.run(["bash", str(module / "tools/prepare.sh")], check=True, stdout=sys.stderr)
    if patches:
        subprocess.run([sys.executable, str(patches / "apply.py"), str(module)], check=True, stdout=sys.stderr)
    own = (module / "out/wuji-src") if patches else module

    clang = subprocess.check_output(["xcrun", "-f", "clang"], text=True).strip()
    resource = subprocess.check_output([clang, "-print-resource-dir"], text=True).strip() + "/include"
    flags = [
        "-target", triple, "-mkernel", "-Os", "-g0",
        "-ffreestanding", "-fno-builtin", "-fno-common", "-fno-strict-aliasing", "-fwrapv",
        "-fno-stack-protector", "-Wno-incompatible-pointer-types", "-Wno-error",
        "-fno-delete-null-pointer-checks", "-mgeneral-regs-only", "-momit-leaf-frame-pointer",
        "-std=gnu11", "-w",
        f"-fmacro-prefix-map={module}=Ath12kWifi",
        *([f"-fmacro-prefix-map={own}=Ath12kWifi"] if patches else []),
        "-DCONFIG_ATH12K_DEBUG", "-DCONFIG_CFG80211=1", "-DCONFIG_MAC80211=1",
        "-DCONFIG_MAC80211_STA_HASH_MAX_SIZE=0", '-DCONFIG_MAC80211_RC_DEFAULT=""',
        *resolve_include_flags(module, own, resource),
    ]
    flags += shlex.split(os.environ.get("BALDUR_ATH12K_FLAGS", ""))

    jobs = collect_compile_jobs(module, own, out)

    def build_one(job: tuple[Path, Path, list[str]]) -> Path:
        src, obj, extra = job
        raw_obj = raw / obj.name
        dependencies = raw_obj.with_suffix(".d")
        identity = raw_obj.with_suffix(".inputs.json")
        command = [clang, "-c", *extra, *flags, "-MD", "-MF", str(dependencies), str(src), "-o", str(raw_obj)]
        if raw_obj.exists() and identity.exists():
            record = json.loads(identity.read_text(encoding="utf-8"))
            if (
                record.get("schema") == 1
                and record.get("command") == command
                and record.get("object_sha256") == hashlib.sha256(raw_obj.read_bytes()).hexdigest()
                and all(
                    Path(path).is_file() and hashlib.sha256(Path(path).read_bytes()).hexdigest() == digest
                    for path, digest in record.get("dependencies", {}).items()
                )
            ):
                return raw_obj
        res = subprocess.run(command, capture_output=True, text=True)
        if res.returncode:
            sys.stderr.write(res.stderr)
            raise SystemExit(f"compile failed: {src}")
        header_paths = shlex.split(dependencies.read_text(encoding="utf-8").replace("\\\n", "").partition(":")[2])
        identity.write_text(
            json.dumps(
                {
                    "schema": 1,
                    "command": command,
                    "object_sha256": hashlib.sha256(raw_obj.read_bytes()).hexdigest(),
                    "dependencies": {
                        str(Path(path).absolute()): hashlib.sha256(Path(path).read_bytes()).hexdigest()
                        for path in header_paths
                    },
                },
                sort_keys=True,
            )
            + "\n",
            encoding="utf-8",
        )
        return raw_obj

    workers = max(1, int(os.environ.get("JOBS", "4")))
    with ThreadPoolExecutor(workers) as pool:
        raw_objects = list(pool.map(build_one, jobs))

    keep = {
        "_nw_wifi_start", "_nw_wifi_step", "_nw_wifi_stop", "_nw_wifi_stats", "_nw_wifi_set_events",
        "_nw_wifi_scan", "_nw_wifi_scan_frequencies", "_nw_wifi_bss_count", "_nw_wifi_bss_get",
        "_nw_wifi_connect", "_nw_wifi_disconnect", "_nw_wifi_teardown_pending", "_nw_wifi_tx",
        "_nw_wifi_status_get", "_nw_wifi_where", "_nw_wifi_power",
        "_nw_wifi_tx_packet", "_nw_wifi_tx_packet_ex", "_nw_wifi_link_state", "_nw_wifi_tx_reasons",
        "_nw_wifi_buffer_stats_get", "_nw_wifi_buffer_pool_configure", "_nw_wifi_buffer_pool_trim",
        "_nw_wifi_irq_mode", "_nw_wifi_irq_pending", "_nw_wifi_wait_ms", "_nw_wifi_poll",
        "_nw_wifi_control_transport_set", "_nw_wifi_control_attach", "_nw_wifi_control_detach",
        "_nw_wifi_control_receive", "_nw_wifi_control_writable", "_nw_wifi_control_stats_get",
        "_nw_wifi_awdl_set_events", "_nw_wifi_awdl_configure", "_nw_wifi_awdl_tx",
        "_nw_wifi_awdl_status_get", "_nw_wifi_awdl_set_chanseq", "_nw_wifi_awdl_sleep_quiesce",
        "_nw_wifi_awdl_tx_action", "_nw_wifi_awdl_set_service_tlvs", "_nw_awdl_diag_rxcfg",
        "_nw_wifi_set_platform", "_nw_ath12k_power_save", "_nw_wifi_tx_room", "_nw_wifi_set_tx_room",
        "_nw_control_held", "_nw_wifi_park_mgmt", "_nw_wifi_park_busy", "_nw_wifi_park",
        "_nw_wifi_park_still", "_nw_wifi_unpark", "_nw_wifi_awdl_diag_text", "_nw_wifi_awdl_admin",
        "_nw_awdl_diag_try", "_nw_wifi_awdl_country_get", "_nw_wifi_awdl_busy",
    }

    llvm_nm = find_llvm_tool("llvm-nm")
    llvm_objcopy = find_llvm_tool("llvm-objcopy")
    objs = [o for _, o, _ in jobs]
    names: set[str] = set()
    for o in raw_objects:
        r = subprocess.run([llvm_nm, "-g", "--defined-only", str(o)], check=True, capture_output=True, text=True)
        for line in r.stdout.splitlines():
            parts = line.split()
            if len(parts) == 3 and parts[2] not in keep:
                names.add(parts[2])
    mapping = out / "rename.txt"
    mapping.write_text("".join(f"{n} _nwk{n}\n" for n in sorted(names)), encoding="utf-8")
    for o in objs:
        shutil.copyfile(raw / o.name, o)
        subprocess.run([llvm_objcopy, f"--redefine-syms={mapping}", str(o)], check=True)

    (out / "build-report.json").write_text(
        json.dumps(
            {
                "runtime": "mainline",
                "object_count": len(objs),
                "triple": triple,
                "patches": json.loads((module / "out/wuji-ath12k-patches.json").read_text(encoding="utf-8"))
                if patches
                else [],
            },
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )
    for o in objs:
        print(f"OBJ {o}")


if __name__ == "__main__":
    main()
