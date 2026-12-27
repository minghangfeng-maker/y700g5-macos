#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Validate the canonical baldur (TB323FU) macOS 27.3 M3 kernel boot-args in board.toml.

Checks (always, exit 1 on failure):
  * [payload].kernel_args is a list of non-empty single-token strings;
  * no duplicates;
  * the joined command line is <= 1000 ASCII bytes (DarwinBoot's CommandLine
    hard cap is 1023 bytes);
  * no control characters;
  * the SM8850P cross-CPU IPI must stay on SGI 1: `armcpu-spi-ipi` is
    forbidden (it is the old Qualcomm Gunyah SPI-IPI path and would hang).

Advisory (printed; exit 1 only with --strict):
  * the M2 core console/SMP flags and the M3 soft-desktop flags.

`--require-storage` additionally makes the M3 verified-root storage boot-args
a hard requirement (use it once the storage path is built).
"""
from __future__ import annotations

import argparse
from pathlib import Path

try:  # Python 3.11+
    import tomllib
except ModuleNotFoundError:  # pragma: no cover
    import tomli as tomllib  # type: ignore

ROOT = Path(__file__).resolve().parents[1]
BOARD_TOML = ROOT / "board.toml"
MAX_COMMAND_LINE_BYTES = 1000  # DarwinBoot CommandLine hard cap is 1023 bytes

# The SM8850P CPU/GIC/console path: ArmCpu takes its cross-CPU IPI on SGI 1.
CORE_FLAGS = (
    "use_contiguous_hint=0",
    "smp=1",
    "armcpu-self-ipi=1",
    "disable-watchdogd=1",
    "no-lc=1",
    "baldur-early-console=1",
    "baldur-usb-cdc=1",
)
REQUIRED_PREFIXES = ("timebase-hz=", "vsync=")

# M3 software-rendered desktop: BaldurGopDisplay + BaldurMacos27Services.
DESKTOP_FLAGS = (
    "baldur-gop=1",
    "offline-legacy-gop=1",
    "offline-legacy-unit-scale=2",
    "offline-legacy-validate=1",
    "offline-legacy-transfer=1",
    "offline-legacy-pm=1",
    "offline-legacy-phase=4",
    "offline-legacy-register=1",
    "offline-legacy-cpu-present=1",
    "fb-half=2",
    "fb-bgra=1",
    "gpu-metal=1",
    "gpu-addon=1",
    "baldur-a840=2",
    "stderr-log=1",
    "vsync-fixed=1",
    "ml-timeout-sched-preemption=0",
    "sched_preemption_disable_debug_mode=0",
    "ml-timeout-interrupt-masked=0",
    "interrupt-masked-debug-mode=0",
)

# M3 verified-root storage: BaldurSourceStorage + owner root policy.
STORAGE_FLAGS = (
    "native-source-storage=1",
    "native-ufs-root=1",
    "baldur-root-partition=unixnu",
    "data-persist=2",
    "apfs-boot-shim=1",
    "aks=1",
    "aks-sls=3",
    "acm_fastsim=1",
    "kc-segment-release=0",
)

# Fatal: the SM8850P GIC cannot route the previous generation's Gunyah SPI-IPIs.
FORBIDDEN_FLAG = "armcpu" "-spi-ipi"


def load_bootargs() -> list[str]:
    if not BOARD_TOML.is_file():
        raise SystemExit(f"Missing {BOARD_TOML}")
    data = tomllib.loads(BOARD_TOML.read_text(encoding="utf-8"))
    args = data.get("payload", {}).get("kernel_args", [])
    if not isinstance(args, list) or not all(isinstance(x, str) for x in args):
        raise SystemExit("board.toml [payload].kernel_args must be a list of strings")
    return args


def missing_flags(args: list[str], required: tuple[str, ...], prefixes: tuple[str, ...] = ()) -> list[str]:
    missing = [flag for flag in required if flag not in args]
    for prefix in prefixes:
        if not any(arg.startswith(prefix) for arg in args):
            missing.append(prefix + "<value>")
    return missing


def check_bootargs(args: list[str], *, strict: bool = False, require_storage: bool = False) -> str:
    joined = " ".join(args)
    raw_len = len(joined.encode("ascii", errors="strict"))
    if raw_len > MAX_COMMAND_LINE_BYTES:
        raise SystemExit(f"boot-args too long: {raw_len} > {MAX_COMMAND_LINE_BYTES} bytes")
    if len(set(args)) != len(args):
        raise SystemExit("duplicate entries detected in [payload].kernel_args")
    for arg in args:
        if not arg or any(ord(ch) < 32 for ch in arg):
            raise SystemExit(f"invalid kernel_args entry: {arg!r}")
        if any(ch.isspace() for ch in arg):
            raise SystemExit(f"kernel_args entry contains whitespace: {arg!r}")
    for arg in args:
        if FORBIDDEN_FLAG in arg:
            raise SystemExit(f"forbidden boot-arg present (SM8850P must use SGI 1): {arg!r}")

    required = list(CORE_FLAGS) + list(DESKTOP_FLAGS)
    if require_storage:
        required += list(STORAGE_FLAGS)
    missing = missing_flags(args, tuple(required), REQUIRED_PREFIXES)
    if missing:
        message = "missing advisory boot-args: " + ", ".join(missing)
        if strict or require_storage:
            raise SystemExit(message)
        print("advisory: " + message)
    return joined


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="validate (default action)")
    parser.add_argument("--print", dest="do_print", action="store_true")
    parser.add_argument("--strict", action="store_true", help="missing M3 flags fail")
    parser.add_argument("--require-storage", action="store_true",
                        help="also require the M3 verified-root storage boot-args")
    ns = parser.parse_args()
    args = load_bootargs()
    joined = check_bootargs(args, strict=ns.strict, require_storage=ns.require_storage)
    if ns.do_print:
        print(joined)
    else:
        print(f"boot-args OK ({len(joined.encode('ascii'))} bytes, <= {MAX_COMMAND_LINE_BYTES} byte budget, "
              f"no {FORBIDDEN_FLAG})")


if __name__ == "__main__":
    main()
