#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Build 4 KiB arm64e TurnipMetal.bundle for TB323FU Adreno 840 (0x44050a31) on macOS.

Native Apple Silicon macOS (macos-26 + Xcode 26.6 + Homebrew llvm/cmake/bison/glslang +
Meson/Ninja) builder adapted from yzddmr6/TurnipMetal's metal_{backend,compiler,driver}.py
and AristraHane/AetherMetal's build.py, targeting macOS 27.3 arm64e with 4 KiB code-signature
pages.

Produces in --out:
  - TurnipMetal.bundle/
      Contents/Info.plist
      Contents/MacOS/TurnipMetal
      Contents/Resources/libAdrenoCompiler.dylib
      Contents/Resources/compiler.identity
      Contents/_CodeSignature/CodeResources
  - bundle-receipt.json
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import plistlib
import re
import shlex
import shutil
import struct
import subprocess
import sys
import tarfile
import tempfile
import urllib.request

try:  # Python 3.11+
    import tomllib
except ModuleNotFoundError:  # pragma: no cover
    import tomli as tomllib  # type: ignore

ROOT = Path(__file__).resolve().parents[1]
LOCK_PATH = ROOT / "upstream.lock.json"
DEFAULT_SOURCE = ROOT / ".work/TurnipMetal"
DEFAULT_WORK = ROOT / ".work/turnipmetal-build"

DEPLOYMENT = "26.0"
PAGE_SIZE = 4096
GENERATION = "<A8XX>"
PRINCIPAL_SYMBOL = "_OBJC_CLASS_$_TurnipMetalDevice"
MESA_LIBRARY = "src/freedreno/vulkan/libvulkan_freedreno.a"
MESA_TABLES = (
    "tu_entrypoints.cc",
    "vk_common_entrypoints.c",
    "vk_cmd_enqueue_entrypoints.c",
    "wsi_common_entrypoints.c",
)
MESA_BASE_OPTIONS = (
    "gallium-drivers=",
    "vulkan-drivers=freedreno",
    "platforms=",
    "glx=disabled",
    "egl=disabled",
    "gbm=disabled",
    "opengl=false",
    "gles1=disabled",
    "gles2=disabled",
    "llvm=disabled",
    "shared-glapi=disabled",
    "xmlconfig=disabled",
    "shader-cache=disabled",
    "tools=",
    "build-tests=false",
    "video-codecs=",
    "vulkan-layers=",
    "libunwind=disabled",
    "lmsensors=disabled",
    "valgrind=disabled",
    "expat=disabled",
    "zstd=disabled",
    "display-info=disabled",
    "xlib-lease=disabled",
    "default_library=static",
)
LLVM_LIBRARIES = (
    "BitReader",
    "ScalarOpts",
    "TransformUtils",
    "Analysis",
    "ProfileData",
    "Core",
    "Remarks",
    "BitstreamReader",
    "BinaryFormat",
    "TargetParser",
    "Support",
    "Demangle",
)
IOGPU_TBD = """--- !tapi-tbd
tbd-version:     4
targets:         [ arm64e-macos ]
install-name:    '/System/Library/PrivateFrameworks/IOGPU.framework/Versions/A/IOGPU'
exports:
  - targets:         [ arm64e-macos ]
    objc-classes:    [ IOGPUMetalDevice ]
...
"""
REQUIRED_COMPILER_EXPORTS = (
    "_MTLCompilerCreate",
    "_MTLCompilerDelete",
    "_MTLCompilerBuildRequestWithSerializedBitcode",
    "_MTLCompilerReleaseReply",
)
LC_CODE_SIGNATURE = 0x1D
CPU_TYPE_ARM64 = 0x0100000C
CPU_SUBTYPE_ARM64E = 2
CPU_SUBTYPE_MASK = 0x00FFFFFF
EXPECTED_MESA_SERIES_COUNT = 66  # yzddmr6/TurnipMetal v1.3.0 (0ed185c) mesa/series patch count
EXPECTED_BUNDLE_NAME = "TurnipMetal.bundle"
EXPECTED_EXECUTABLE = "TurnipMetal"
EXPECTED_PRINCIPAL_CLASS = "TurnipMetalDevice"
EXPECTED_MACHOS = (
    "Contents/MacOS/TurnipMetal",
    "Contents/Resources/libAdrenoCompiler.dylib",
)
EXPECTED_REQUIRED_BUNDLE_FILES = (
    "Contents/Info.plist",
    "Contents/MacOS/TurnipMetal",
    "Contents/Resources/libAdrenoCompiler.dylib",
    "Contents/Resources/compiler.identity",
    "Contents/_CodeSignature/CodeResources",
)
MACHO_MAGICS = (
    b"\xcf\xfa\xed\xfe",
    b"\xfe\xed\xfa\xcf",
    b"\xce\xfa\xed\xfe",
    b"\xfe\xed\xfa\xce",
    b"\xca\xfe\xba\xbe",
    b"\xbe\xba\xfe\xca",
    b"\xca\xfe\xba\xbf",
    b"\xbf\xba\xfe\xca",
)
HEX40_RE = re.compile(r"^[0-9a-f]{40}$")
HEX64_RE = re.compile(r"^[0-9a-f]{64}$")


def run(cmd: list[str | Path], *, cwd: Path | None = None, env: dict[str, str] | None = None,
        stdin=None, stdout=None) -> subprocess.CompletedProcess:
    rendered = [str(c) for c in cmd]
    print("+", " ".join(shlex.quote(c) for c in rendered), flush=True)
    return subprocess.run(rendered, cwd=cwd, env=env, stdin=stdin, stdout=stdout, check=True)


def output_of(cmd: list[str | Path], *, cwd: Path | None = None, env: dict[str, str] | None = None,
              stderr=None) -> str:
    return subprocess.run(
        [str(c) for c in cmd],
        cwd=cwd,
        env=env,
        stdout=subprocess.PIPE,
        stderr=stderr,
        text=True,
        check=True,
    ).stdout


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def mirror(sources: dict[Path, Path], target: Path) -> None:
    """Make target hold exactly sources ({rel_path: src_path}), updating only changed files."""
    target.mkdir(parents=True, exist_ok=True)
    wanted = {target / rel for rel in sources}
    for existing in list(target.rglob("*")):
        if (existing.is_file() or existing.is_symlink()) and existing not in wanted:
            existing.unlink()
    for rel, src in sources.items():
        dst = target / rel
        if not dst.is_file() or dst.read_bytes() != src.read_bytes():
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dst)
            os.utime(dst)


def resolve_llvm_bin(explicit: Path | None) -> Path:
    candidates: list[Path] = []
    if explicit is not None:
        candidates.append(explicit)
    env_llvm = os.environ.get("LLVM")
    if env_llvm:
        candidates.append(Path(env_llvm))
    brew = shutil.which("brew")
    if brew:
        res = subprocess.run([brew, "--prefix", "llvm"], capture_output=True, text=True)
        if res.returncode == 0 and res.stdout.strip():
            candidates.append(Path(res.stdout.strip()))
    candidates.extend([Path("/opt/homebrew/opt/llvm"), Path("/usr/local/opt/llvm")])
    for base in candidates:
        bin_dir = base / "bin" if (base / "bin").is_dir() else base
        if all((bin_dir / tool).is_file() for tool in ("clang", "clang++", "llvm-ar", "llvm-nm", "llvm-ranlib")):
            return bin_dir.resolve()
    raise SystemExit("Homebrew LLVM not found (need clang, clang++, llvm-ar, llvm-nm, llvm-ranlib); install with `brew install llvm`")


def resolve_bison_bin() -> Path | None:
    brew = shutil.which("brew")
    if brew:
        res = subprocess.run([brew, "--prefix", "bison"], capture_output=True, text=True)
        if res.returncode == 0 and res.stdout.strip():
            p = Path(res.stdout.strip()) / "bin"
            if (p / "bison").is_file():
                return p
    for p in (Path("/opt/homebrew/opt/bison/bin"), Path("/usr/local/opt/bison/bin")):
        if (p / "bison").is_file():
            return p
    return None


def resolve_gnu_patch() -> Path:
    """Resolve GNU patch (preferring Homebrew gpatch over macOS BSD /usr/bin/patch)."""
    candidates: list[Path] = []
    which_gpatch = shutil.which("gpatch")
    if which_gpatch:
        candidates.append(Path(which_gpatch))
    brew = shutil.which("brew")
    if brew:
        res = subprocess.run([brew, "--prefix", "gpatch"], capture_output=True, text=True)
        if res.returncode == 0 and res.stdout.strip():
            candidates.append(Path(res.stdout.strip()) / "bin/gpatch")
    candidates.extend([
        Path("/opt/homebrew/opt/gpatch/bin/gpatch"),
        Path("/usr/local/opt/gpatch/bin/gpatch"),
        Path("/opt/homebrew/bin/gpatch"),
        Path("/usr/local/bin/gpatch"),
    ])
    which_patch = shutil.which("patch")
    if which_patch:
        candidates.append(Path(which_patch))

    seen: set[Path] = set()
    for cand in candidates:
        if not cand.is_file():
            continue
        resolved = cand.resolve()
        if resolved in seen:
            continue
        seen.add(resolved)
        res = subprocess.run([str(resolved), "--version"], capture_output=True, text=True)
        if res.returncode == 0 and "GNU patch" in res.stdout:
            return resolved
    raise SystemExit(
        "GNU patch (gpatch) is required to apply Mesa series patches with --batch/--forward/--fuzz=0; "
        "install with `brew install gpatch`"
    )


def resolve_native_compilers() -> tuple[Path, Path]:
    """Resolve real macOS native clang/clang++ binaries (never ccache/sccache wrappers).

    Do NOT call .resolve() on the returned paths: Apple's clang++ is a symlink to clang
    and relies on argv[0] ending in ++ to link libc++ cleanly.
    """
    cc = Path(output_of(["xcrun", "-f", "clang"]).strip())
    cxx = Path(output_of(["xcrun", "-f", "clang++"]).strip())
    for label, path in (("native CC", cc), ("native CXX", cxx)):
        if not path.is_file():
            raise SystemExit(f"Missing {label} binary: {path}")
        target_name = path.resolve().name.lower()
        if "ccache" in path.name.lower() or "sccache" in path.name.lower() or "ccache" in target_name or "sccache" in target_name:
            raise SystemExit(f"Refusing wrapper binary for {label}: {path}")
    return cc, cxx


def verify_source_and_pins(src_dir: Path, pin: dict) -> str:
    expected_rev = pin.get("commit", "")
    if not expected_rev or len(expected_rev) != 40:
        raise SystemExit("upstream.lock.json must pin turnipmetal.commit (40-char SHA)")
    if (src_dir / ".git").exists():
        got = output_of(["git", "-C", src_dir, "rev-parse", "HEAD"]).strip()
    elif (src_dir / ".driver-rev").is_file():
        got = (src_dir / ".driver-rev").read_text(encoding="utf-8").strip()
    else:
        raise SystemExit(f"TurnipMetal checkout at {src_dir} lacks .git or .driver-rev")
    if got != expected_rev:
        raise SystemExit(f"TurnipMetal checkout at {src_dir} is {got}, expected pinned {expected_rev}")

    mesa_toml = tomllib.loads((src_dir / "pins/mesa.lock.toml").read_text(encoding="utf-8"))["source"]
    if mesa_toml["commit"] != pin["mesa"]["commit"]:
        raise SystemExit(
            f"Mesa pin mismatch: TurnipMetal/pins/mesa.lock.toml has {mesa_toml['commit']} != "
            f"upstream.lock.json {pin['mesa']['commit']}"
        )
    llvm_toml = tomllib.loads((src_dir / "pins/metal-compiler.lock.toml").read_text(encoding="utf-8"))["llvm"]
    if llvm_toml["version"] != pin["llvm"]["version"] or llvm_toml["sha256"] != pin["llvm"]["sha256"]:
        raise SystemExit("LLVM pin mismatch between TurnipMetal/pins/metal-compiler.lock.toml and upstream.lock.json")
    return got


def stage_a840_sources(src_dir: Path, staged_dir: Path, chip_id: str, uche_trap_base: str) -> Path:
    """Mirror TurnipMetal userland sources into staged_dir and apply exact TB323FU Adreno 840 adjustments."""
    files_to_mirror: dict[Path, Path] = {}
    for top in ("shader_abi.h", "gpu_abi.h", "nir_commands.h", "SurfacePixels.h"):
        p = src_dir / top
        if p.is_file():
            files_to_mirror[Path(top)] = p
    for subdir in ("backend", "compiler", "driver", "mesa"):
        d = src_dir / subdir
        if not d.is_dir():
            raise SystemExit(f"Missing TurnipMetal directory: {d}")
        for p in sorted(d.rglob("*")):
            if p.is_file():
                files_to_mirror[p.relative_to(src_dir)] = p
    mirror(files_to_mirror, staged_dir)

    # 1. shader_abi.h: switch chipID from upstream 0x44050001 to TB323FU Adreno 840 (0x44050a31),
    #    update the inline comment, and verify ucheTrapBase matches the kernel contract.
    abi_path = staged_dir / "shader_abi.h"
    abi_text = abi_path.read_text(encoding="utf-8")
    chip_re = re.compile(r"constexpr\s+uint32_t\s+chipID\s*=\s*0x[0-9a-fA-F]+;[^\n]*")
    if not chip_re.search(abi_text):
        raise SystemExit(f"Unexpected shader_abi.h layout: chipID definition not found in {abi_path}")
    new_abi = chip_re.sub(
        f"constexpr uint32_t chipID = {chip_id};                // SM8850P's Adreno 840 (TB323FU)",
        abi_text,
        count=1,
    )
    if f"constexpr uint64_t ucheTrapBase = {uche_trap_base};" not in new_abi:
        raise SystemExit(f"shader_abi.h ucheTrapBase does not match pinned {uche_trap_base}")
    if new_abi != abi_text:
        abi_path.write_text(new_abi, encoding="utf-8")

    # 2. driver/Capabilities.mm: report productName @"840" and update A830 comment to A840.
    cap_path = staged_dir / "driver/Capabilities.mm"
    cap_text = cap_path.read_text(encoding="utf-8")
    old_prod = '- (NSString *)productName { return @"830"; }'
    new_prod = '- (NSString *)productName { return @"840"; }'
    new_cap = cap_text
    if old_prod in new_cap:
        new_cap = new_cap.replace(old_prod, new_prod, 1)
    elif new_prod not in new_cap:
        raise SystemExit(f"driver/Capabilities.mm missing expected productName anchor in {cap_path}")
    new_cap = re.sub(
        r"(constexpr\s+uint32_t\s+threadgroupMemory\s*=\s*32768;\s*//\s*)the A830's(\s+cs_shared_mem_size)",
        r"\1the A840's\2",
        new_cap,
        count=1,
    )
    if new_cap != cap_text:
        cap_path.write_text(new_cap, encoding="utf-8")

    # 3. Ensure explicit C++20 <algorithm>/<iterator> includes for LLVM 23+ libc++
    #    where <vector>/<deque> no longer pull std::ranges::copy/fill/move transitively.
    header_fixes: list[tuple[str, str, str]] = [
        ("backend/device.h", "#include <atomic>\n", "#include <algorithm>\n#include <atomic>\n"),
        ("compiler/compiler.h", "#include <memory>\n", "#include <algorithm>\n#include <iterator>\n#include <memory>\n"),
        ("compiler/libraries.cpp", "#include <list>\n", "#include <algorithm>\n#include <list>\n"),
        ("driver/Upkeep.mm", "#include <algorithm>\n", "#include <algorithm>\n#include <iterator>\n"),
        ("driver/metal4/CommandBuffer4.mm", "#include <iterator>\n", "#include <algorithm>\n#include <iterator>\n"),
        ("driver/metal4/TextureViewPool.mm", "#include <map>\n", "#include <algorithm>\n#include <map>\n"),
    ]
    for rel, anchor, replacement in header_fixes:
        hp = staged_dir / rel
        if not hp.is_file():
            raise SystemExit(f"Missing expected TurnipMetal source file for header fix: {hp}")
        htxt = hp.read_text(encoding="utf-8")
        if replacement not in htxt:
            if anchor not in htxt:
                raise SystemExit(f"Unexpected include layout in {hp}: anchor {anchor!r} not found")
            hp.write_text(htxt.replace(anchor, replacement, 1), encoding="utf-8")

    # 3b. driver/Formats.mm: map Apple7/Metal3 private 10-bit P010 plane formats
    #     MTLPixelFormatR10Unorm_X6 (576) and MTLPixelFormatRG10Unorm_X12 (578)
    #     so CoreImage/AVFoundation rendering 10-bit 'x420' video IOSurfaces does not
    #     fail with green frames (P010 stores 10-bit samples in MSBs [15:6] of u16).
    fmt_path = staged_dir / "driver/Formats.mm"
    fmt_text = fmt_path.read_text(encoding="utf-8")
    r16_anchor = "    texel(MTLPixelFormatR16Unorm, VK_FORMAT_R16_UNORM, 2),\n"
    r10_patch = (
        "    texel(MTLPixelFormatR16Unorm, VK_FORMAT_R16_UNORM, 2),\n"
        "    texel(MTLPixelFormat(576), VK_FORMAT_R16_UNORM, 2),       // MTLPixelFormatR10Unorm_X6 (x420 Y plane)\n"
        "    texel(MTLPixelFormat(578), VK_FORMAT_R16G16_UNORM, 4),    // MTLPixelFormatRG10Unorm_X12 (x420 CbCr plane)\n"
    )
    if "MTLPixelFormat(576)" not in fmt_text:
        if r16_anchor not in fmt_text:
            raise SystemExit(f"driver/Formats.mm missing expected R16Unorm anchor in {fmt_path}")
        fmt_path.write_text(fmt_text.replace(r16_anchor, r10_patch, 1), encoding="utf-8")

    # 4. Validate driver/Info.plist contract.
    plist = plistlib.loads((staged_dir / "driver/Info.plist").read_bytes())
    if plist.get("CFBundleExecutable") != "TurnipMetal" or plist.get("NSPrincipalClass") != "TurnipMetalDevice":
        raise SystemExit(f"Unexpected driver/Info.plist contract: {plist}")

    print(f"[*] Staged TurnipMetal A840 sources at {staged_dir} (chipID={chip_id}, ucheTrapBase={uche_trap_base})")
    return staged_dir


class Symbols:
    """Defined symbol index matching TurnipMetal's metal_backend.py template resolution."""

    def __init__(self, names: set[str]):
        self.by_function: dict[str, set[str]] = {}
        for name in names:
            mangled = re.match(r"_Z(\d+)(.*)", name)
            function = mangled[2][: int(mangled[1])] if mangled else name
            self.by_function.setdefault(function, set()).add(name)

    def has(self, function: str, variant: str | None) -> bool:
        start = f"_Z{len(function)}{function}"
        instance = f"{start}IL4chip{variant[2]}E" if variant else None
        return any(
            name.startswith(instance) if instance else (name == function or not name.startswith(start + "I"))
            for name in self.by_function.get(function, ())
        )


class MesaBuild:
    """Meson build of patched Mesa on macOS (both native host and arm64e cross)."""

    def __init__(
        self,
        tree: Path,
        directory: Path,
        options: list[str],
        llvm_bin: Path,
        jobs: int,
        *,
        cross: Path | None = None,
        native: Path | None = None,
        toolchain_id: str,
    ):
        self.tree = tree
        self.directory = directory
        self.nm = llvm_bin / "llvm-nm"
        self.ar = llvm_bin / "llvm-ar"
        self.prefix = "_"  # Mach-O always prepends '_' on both macOS host and arm64e target.

        stamp = directory / ".options"
        wanted = "\n".join([
            toolchain_id,
            *MESA_BASE_OPTIONS,
            *options,
            cross.read_text(encoding="utf-8") if cross else "",
            native.read_text(encoding="utf-8") if native else "",
        ])
        if not stamp.is_file() or stamp.read_text(encoding="utf-8") != wanted:
            shutil.rmtree(directory, ignore_errors=True)
            cmd: list[str | Path] = ["meson", "setup", "--wrap-mode=nodownload", directory, tree]
            if cross is not None:
                cmd.extend(["--cross-file", cross])
            if native is not None:
                cmd.extend(["--native-file", native])
            cmd.extend("-D" + opt for opt in (*MESA_BASE_OPTIONS, *options))
            run(cmd)
            stamp.write_text(wanted, encoding="utf-8")
        run(["ninja", "-C", directory, f"-j{jobs}", MESA_LIBRARY])
        self.commands: dict[str, dict] = {}
        for entry in json.loads((directory / "compile_commands.json").read_text(encoding="utf-8")):
            self.commands.setdefault(Path(entry["file"]).name, entry)

    def symbols(self, which: str, *files: Path) -> set[str]:
        text = output_of([self.nm, which, "--format=posix", *files], cwd=self.directory, stderr=subprocess.DEVNULL)
        return {
            line.split()[0].removeprefix(self.prefix)
            for line in text.splitlines()
            if line and not line.endswith(":")
        }

    def compile(self, source: Path, like: str, output: Path, *extra_options: str) -> Path:
        command = shlex.split(self.commands[like]["command"])
        for opt, val in (("-o", str(output)), ("-MF", str(output.with_suffix(".d"))), ("-MQ", str(output)), ("-c", str(source))):
            command[command.index(opt) + 1] = val
        run([*command, *extra_options], cwd=self.directory)
        return output

    def flags(self) -> list[str]:
        command = shlex.split(self.commands["tu_shader.cc"]["command"])
        out: list[str] = []
        for arg in command:
            if arg.startswith("-I"):
                out.append(f"-isystem{(self.directory / arg[2:]).resolve()}")
            elif arg.startswith("-D"):
                out.append(arg)
        return out

    def archive(self, target: Path, *, vulkan: bool) -> Path:
        shutil.rmtree(target.parent, ignore_errors=True)
        generated = target.parent / "generated"
        generated.mkdir(parents=True)
        query_out = output_of(["ninja", "-C", self.directory, "-t", "query", MESA_LIBRARY])
        objects = [Path(line.strip()) for line in query_out.splitlines() if line.strip().endswith(".o")]
        tables = [o for o in objects if o.name.removesuffix(".o").endswith(MESA_TABLES)]
        rest = [self.directory / o for o in objects if o not in tables]
        defined = Symbols(self.symbols("--defined-only", *rest))

        made: list[Path] = []
        for table in MESA_TABLES:
            src_table = self.directory / self.commands[table]["file"]
            text = src_table.read_text(encoding="utf-8")
            text = re.sub(
                r"\.(\w+) = (\w+)(<A\dXX>)?,",
                lambda m: m[0] if defined.has(m[2], m[3]) else f".{m[1]} = NULL,",
                text,
            )
            gen_src = generated / table
            gen_src.write_text(text, encoding="utf-8")
            made.append(self.compile(gen_src, table, generated / (table + ".o")))
        if vulkan:
            made.append(self._build_vulkan_entrypoints(defined, generated / "vulkan.cc"))
        run([self.ar, "rcs", target, *rest, *made])
        return target

    def _build_vulkan_entrypoints(self, defined: Symbols, source: Path) -> Path:
        vk_util = str(self.tree / "src/vulkan/util")
        if vk_util not in sys.path:
            sys.path.insert(0, vk_util)
        from vk_entrypoints import get_entrypoints_from_xml  # type: ignore

        lines = ['#include "tu_common.h"', '#include "vk_common_entrypoints.h"', 'extern "C" {']
        for entry in get_entrypoints_from_xml([str(self.tree / "src/vulkan/registry/vk.xml")], False):
            if entry.alias or entry.guard or not (entry.is_device_entrypoint() or entry.is_physical_device_entrypoint()):
                continue
            names = [entry.name, *(alias.name for alias in entry.aliases)]
            for function, variant in [
                (f"{prefix}_{name}", variant)
                for prefix, variant in (("tu", GENERATION), ("tu", ""), ("vk_common", ""))
                for name in names
            ]:
                if defined.has(function, variant):
                    lines.append(
                        f"VKAPI_ATTR {entry.return_type} VKAPI_CALL vk{entry.name}({entry.decl_params()}) "
                        f"{{ return {function}{variant}({entry.call_params()}); }}"
                    )
                    break
        source.write_text("\n".join([*lines, "}", ""]), encoding="utf-8")
        return self.compile(source, "tu_entrypoints.cc", source.with_suffix(".o"))


def fetch_mesa(store: Path, mesa_pin: dict) -> None:
    if not store.is_dir():
        run(["git", "init", "--quiet", "--bare", store])
    check = subprocess.run(
        ["git", "-C", str(store), "cat-file", "-e", mesa_pin["commit"] + "^{commit}"],
        stderr=subprocess.DEVNULL,
    )
    if check.returncode != 0:
        run(["git", "-C", store, "fetch", "--quiet", "--depth=1", mesa_pin["repository"], mesa_pin["commit"]])


def prepare_mesa_tree(
    store: Path,
    tree: Path,
    staged_src: Path,
    mesa_commit: str,
    *,
    gnu_patch: Path | None = None,
) -> None:
    series = staged_src / "mesa/series"
    patches = [
        series.parent / line.strip()
        for line in series.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.strip().startswith("#")
    ]
    if len(patches) != EXPECTED_MESA_SERIES_COUNT:
        raise SystemExit(
            f"Unexpected TurnipMetal mesa/series patch count: got {len(patches)}, "
            f"expected {EXPECTED_MESA_SERIES_COUNT}"
        )
    for patch in patches:
        if not patch.is_file():
            raise SystemExit(f"Missing Mesa series patch: {patch}")
    stamp = tree.with_name(tree.name + ".series")
    wanted = mesa_commit + "".join(p.read_text(encoding="utf-8") for p in patches)
    if not stamp.is_file() or stamp.read_text(encoding="utf-8") != wanted:
        patch_bin = gnu_patch if gnu_patch is not None else resolve_gnu_patch()
        tree.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=tree.parent, prefix=".mesa-unpack-") as fresh_s:
            fresh = Path(fresh_s)
            with subprocess.Popen(
                ["git", "-C", str(store), "archive", mesa_commit],
                stdout=subprocess.PIPE,
            ) as proc:
                run(["tar", "-x", "-C", fresh], stdin=proc.stdout)
                if proc.wait() != 0:
                    raise SystemExit(f"git archive failed for Mesa commit {mesa_commit}")
            for patch in patches:
                run([patch_bin, "--batch", "--forward", "--fuzz=0", "-s", "-p1", "-d", fresh, "-i", patch])
            mirror({p.relative_to(fresh): p for p in fresh.rglob("*") if p.is_file()}, tree)
        stamp.write_text(wanted, encoding="utf-8")

    darwin_sources: dict[Path, Path] = {
        Path("shader_abi.h"): staged_src / "shader_abi.h",
        Path("nir_commands.h"): staged_src / "nir_commands.h",
        Path("backend/gpu_abi.h"): staged_src / "gpu_abi.h",
    }
    for f in sorted((staged_src / "backend").iterdir()):
        if f.is_file():
            darwin_sources[Path("backend", f.name)] = f
    mirror(darwin_sources, tree / "src/freedreno/vulkan/darwin")


def write_cross_file(path: Path, llvm_bin: Path, ld_path: str, target_flags: list[str]) -> Path:
    link_flags = [*target_flags, f"--ld-path={ld_path}"]
    text = (
        "[binaries]\n"
        f"c = ['{llvm_bin / 'clang'}']\n"
        f"cpp = ['{llvm_bin / 'clang++'}']\n"
        f"objc = ['{llvm_bin / 'clang'}']\n"
        f"ar = '{llvm_bin / 'llvm-ar'}'\n"
        "pkg-config = '/usr/bin/false'\n"
        "[host_machine]\n"
        "system = 'darwin'\n"
        "subsystem = 'macos'\n"
        "kernel = 'xnu'\n"
        "cpu_family = 'aarch64'\n"
        "cpu = 'arm64'\n"
        "endian = 'little'\n"
        "[properties]\n"
        "needs_exe_wrapper = true\n"
        "[built-in options]\n"
        f"c_args = {target_flags!r}\n"
        f"c_link_args = {link_flags!r}\n"
        f"cpp_args = {target_flags!r}\n"
        f"cpp_link_args = {link_flags!r}\n"
        f"objc_args = {target_flags!r}\n"
        f"objc_link_args = {link_flags!r}\n"
    )
    if not path.is_file() or path.read_text(encoding="utf-8") != text:
        path.write_text(text, encoding="utf-8")
    return path


def write_native_file(path: Path, native_cc: Path, native_cxx: Path) -> Path:
    text = (
        "[binaries]\n"
        f"c = ['{native_cc}']\n"
        f"cpp = ['{native_cxx}']\n"
        f"objc = ['{native_cc}']\n"
        f"objcpp = ['{native_cxx}']\n"
        "pkg-config = '/usr/bin/false'\n"
    )
    if not path.is_file() or path.read_text(encoding="utf-8") != text:
        path.write_text(text, encoding="utf-8")
    return path


def build_builtin_shaders(
    host_build: MesaBuild,
    host_library: Path,
    work_dir: Path,
    sdk: Path,
    native_cxx: Path,
) -> Path:
    source = host_build.tree / "src/freedreno/vulkan/darwin/backend/builtin_shaders.cc"
    obj = host_build.compile(source, "tu_shader.cc", work_dir / "builtin-shaders.o", "-std=c++20")
    program = work_dir / "builtin-shaders"
    run([native_cxx, "-isysroot", sdk, obj, host_library, "-lz", "-o", program])
    text = output_of([program])
    header = work_dir / "builtin_shaders.h"
    if not header.is_file() or header.read_text(encoding="utf-8") != text:
        header.write_text(text, encoding="utf-8")
    print(f"[*] Generated {header} ({header.stat().st_size} B)")
    return header


def fetch_and_unpack_llvm(downloads: Path, llvm_src: Path, llvm_pin: dict) -> None:
    downloads.mkdir(parents=True, exist_ok=True)
    llvm_src.mkdir(parents=True, exist_ok=True)
    version = llvm_pin["version"]
    url_tpl = llvm_pin["url"]
    for name, expected_sha in llvm_pin["sha256"].items():
        tree = llvm_src / name
        stamp = llvm_src / f"{name}.sha256"
        if tree.is_dir() and stamp.is_file() and stamp.read_text(encoding="utf-8").strip() == expected_sha:
            continue
        archive = downloads / f"{name}-{version}.src.tar.xz"
        if not archive.is_file() or sha256_file(archive) != expected_sha:
            url = url_tpl.format(name=name)
            print(f"[*] Downloading {url} -> {archive}", flush=True)
            partial = archive.with_name(archive.name + ".partial")
            with urllib.request.urlopen(url, timeout=180) as stream, partial.open("wb") as out:
                shutil.copyfileobj(stream, out)
            got_sha = sha256_file(partial)
            if got_sha != expected_sha:
                partial.unlink(missing_ok=True)
                raise SystemExit(f"SHA-256 mismatch for {archive.name}: got {got_sha} != expected {expected_sha}")
            partial.replace(archive)
        shutil.rmtree(tree, ignore_errors=True)
        tree.mkdir(parents=True)
        with tarfile.open(archive, mode="r:xz") as tf:
            members = tf.getmembers()
            prefix = f"{name}-{version}.src/"
            for m in members:
                if m.name == prefix.rstrip("/"):
                    continue
                if not m.name.startswith(prefix):
                    raise SystemExit(f"Unexpected tar member {m.name} in {archive.name}")
                rel = Path(m.name[len(prefix) :])
                if rel.is_absolute() or ".." in rel.parts:
                    raise SystemExit(f"Unsafe tar member {m.name} in {archive.name}")
                m.name = rel.as_posix()
                if m.issym() or m.islnk():
                    if m.linkname.startswith("/") or ".." in Path(m.linkname).parts:
                        raise SystemExit(f"Unsafe symlink {m.name} -> {m.linkname} in {archive.name}")
                tf.extract(m, path=tree, filter="data")
        stamp.write_text(expected_sha, encoding="utf-8")


def build_llvm_libraries(
    work_dir: Path,
    llvm_src: Path,
    llvm_bin: Path,
    sdk: Path,
    target_flags: list[str],
    jobs: int,
    toolchain_id: str,
) -> list[Path]:
    # 1. Host llvm-tblgen built from the exact pinned LLVM 21.1.8 source tree so tablegen
    #    never mismatches Homebrew's rolling LLVM version.
    host_build = work_dir / "llvm-host"
    host_stamp = host_build / ".options"
    host_opts = {
        "CMAKE_BUILD_TYPE": "MinSizeRel",
        "CMAKE_OSX_SYSROOT": str(sdk),
        "CMAKE_C_COMPILER": str(llvm_bin / "clang"),
        "CMAKE_CXX_COMPILER": str(llvm_bin / "clang++"),
        "CMAKE_CXX_FLAGS": "-include stdlib.h",
        "LLVM_TARGETS_TO_BUILD": "",
        "LLVM_INCLUDE_TESTS": "OFF",
        "LLVM_INCLUDE_BENCHMARKS": "OFF",
        "LLVM_INCLUDE_EXAMPLES": "OFF",
        "LLVM_ENABLE_ZSTD": "OFF",
        "LLVM_ENABLE_ZLIB": "OFF",
        "LLVM_ENABLE_LIBXML2": "OFF",
    }
    host_wanted = "\n".join([toolchain_id, *(f"{k}={v}" for k, v in host_opts.items())])
    if not host_stamp.is_file() or host_stamp.read_text(encoding="utf-8") != host_wanted:
        shutil.rmtree(host_build, ignore_errors=True)
        host_build.mkdir(parents=True)
        run(["cmake", "-G", "Ninja", "-S", llvm_src / "llvm", "-B", host_build, *(f"-D{k}={v}" for k, v in host_opts.items())])
        host_stamp.write_text(host_wanted, encoding="utf-8")
    run(["ninja", "-C", host_build, f"-j{jobs}", "llvm-tblgen"])
    tblgen = host_build / "bin/llvm-tblgen"
    if not tblgen.is_file():
        raise SystemExit(f"Host llvm-tblgen missing at {tblgen}")

    # 2. Target arm64e-apple-macos26.0 static LLVM bitcode reader libraries.
    target_build = work_dir / "llvm-target"
    flags_str = shlex.join(target_flags)
    archives_sig = [p.read_text(encoding="utf-8").strip() for p in sorted(llvm_src.glob("*.sha256"))]
    target_opts = {
        "CMAKE_SYSTEM_NAME": "Darwin",
        "CMAKE_SYSTEM_PROCESSOR": "arm64",
        "CMAKE_OSX_SYSROOT": str(sdk),
        "CMAKE_BUILD_TYPE": "MinSizeRel",
        "CMAKE_C_COMPILER": str(llvm_bin / "clang"),
        "CMAKE_CXX_COMPILER": str(llvm_bin / "clang++"),
        "CMAKE_ASM_COMPILER": str(llvm_bin / "clang"),
        "CMAKE_AR": str(llvm_bin / "llvm-ar"),
        "CMAKE_RANLIB": str(llvm_bin / "llvm-ranlib"),
        "CMAKE_C_FLAGS": flags_str,
        "CMAKE_CXX_FLAGS": flags_str + " -include stdlib.h",
        "CMAKE_TRY_COMPILE_TARGET_TYPE": "STATIC_LIBRARY",
        "LLVM_NATIVE_TOOL_DIR": str(host_build / "bin"),
        "LLVM_TABLEGEN": str(tblgen),
        "LLVM_HOST_TRIPLE": "arm64e-apple-darwin25",
        "LLVM_TARGETS_TO_BUILD": "",
        "LLVM_BUILD_TOOLS": "OFF",
        "LLVM_INCLUDE_TESTS": "OFF",
        "LLVM_INCLUDE_UTILS": "OFF",
        "LLVM_INCLUDE_EXAMPLES": "OFF",
        "LLVM_INCLUDE_BENCHMARKS": "OFF",
        "LLVM_INCLUDE_DOCS": "OFF",
        "LLVM_ENABLE_ZLIB": "OFF",
        "LLVM_ENABLE_ZSTD": "OFF",
        "LLVM_ENABLE_LIBXML2": "OFF",
        "LLVM_ENABLE_LIBEDIT": "OFF",
        "LLVM_ENABLE_LIBPFM": "OFF",
        "LLVM_ENABLE_ASSERTIONS": "OFF",
        "LLVM_ENABLE_CRASH_OVERRIDES": "OFF",
        "LLVM_ENABLE_BACKTRACES": "OFF",
    }
    target_stamp = target_build / ".options"
    target_wanted = "\n".join([toolchain_id, *archives_sig, *(f"{k}={v}" for k, v in target_opts.items())])
    if not target_stamp.is_file() or target_stamp.read_text(encoding="utf-8") != target_wanted:
        shutil.rmtree(target_build, ignore_errors=True)
        target_build.mkdir(parents=True)
        run(["cmake", "-G", "Ninja", "-S", llvm_src / "llvm", "-B", target_build, *(f"-D{k}={v}" for k, v in target_opts.items())])
        target_stamp.write_text(target_wanted, encoding="utf-8")
    run(["ninja", "-C", target_build, f"-j{jobs}", *(f"LLVM{n}" for n in LLVM_LIBRARIES)])
    return [target_build / f"lib/libLLVM{n}.a" for n in LLVM_LIBRARIES]


def compile_units_parallel(
    compiler: Path,
    sources: list[Path],
    base_dir: Path,
    obj_dir: Path,
    flags: list[str],
    jobs: int,
) -> list[Path]:
    obj_dir.mkdir(parents=True, exist_ok=True)
    pairs: list[tuple[Path, Path]] = []
    wanted: set[Path] = set()
    for src in sources:
        rel = src.relative_to(base_dir)
        obj_name = "__".join(rel.with_suffix(".o").parts)
        obj = obj_dir / obj_name
        pairs.append((src, obj))
        wanted.add(obj)
    for stale in obj_dir.glob("*.o"):
        if stale not in wanted:
            stale.unlink()

    def build_one(pair: tuple[Path, Path]) -> tuple[Path, int, str]:
        src, obj = pair
        res = subprocess.run(
            [str(compiler), *flags, "-c", str(src), "-o", str(obj)],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        return obj, res.returncode, res.stdout

    with ThreadPoolExecutor(max_workers=jobs) as pool:
        results = list(pool.map(build_one, pairs))
    for obj, rc, log in results:
        if rc != 0:
            raise SystemExit(f"Compilation failed for {obj.name} (rc={rc}):\n{log[-6000:]}")
    return [obj for obj, _, _ in results]


def inspect_macho_signature_bytes(data: bytes, label: str) -> tuple[bytes, int]:
    """Verify thin arm64e Mach-O bytes with SHA-256 CodeDirectory and return (20B cdhash, page_size)."""
    if len(data) < 32 or data[:4] != b"\xcf\xfa\xed\xfe":
        raise SystemExit(f"{label} is not a thin 64-bit Mach-O")
    _magic, cputype, cpusubtype, _filetype, ncmds = struct.unpack_from("<5I", data, 0)
    if (
        cputype != CPU_TYPE_ARM64
        or (cpusubtype & 0xFF) != CPU_SUBTYPE_ARM64E
        or (cpusubtype & CPU_SUBTYPE_MASK) != CPU_SUBTYPE_ARM64E
    ):
        raise SystemExit(
            f"{label} is not arm64e (cputype={cputype:#x}, cpusubtype={cpusubtype:#x})"
        )
    at = 32
    for _ in range(ncmds):
        if at + 8 > len(data):
            raise SystemExit(f"{label} has truncated Mach-O load commands")
        cmd, size = struct.unpack_from("<II", data, at)
        if size < 8 or at + size > len(data):
            raise SystemExit(f"{label} has invalid Mach-O load command size {size}")
        if cmd == LC_CODE_SIGNATURE:
            if size < 16:
                raise SystemExit(f"{label} has truncated LC_CODE_SIGNATURE")
            off, length = struct.unpack_from("<II", data, at + 8)
            if off + length > len(data) or length < 12:
                raise SystemExit(f"{label} has out-of-bounds LC_CODE_SIGNATURE ({off}+{length} > {len(data)})")
            blob = data[off : off + length]
            magic, _, count = struct.unpack_from(">III", blob, 0)
            if magic != 0xFADE0CC0 or 12 + 8 * count > len(blob):
                raise SystemExit(f"{label} has invalid code signature SuperBlob")
            for i in range(count):
                _, start = struct.unpack_from(">II", blob, 12 + 8 * i)
                if start + 40 > len(blob):
                    raise SystemExit(f"{label} has truncated CodeDirectory slot")
                cd_magic, cd_len = struct.unpack_from(">II", blob, start)
                if cd_magic == 0xFADE0C02 and blob[start + 37] == 2:
                    if cd_len < 40 or start + cd_len > len(blob):
                        raise SystemExit(f"{label} has invalid CodeDirectory length {cd_len}")
                    page_shift = blob[start + 39]
                    page_size = 1 << page_shift if page_shift else 0
                    cdhash = hashlib.sha256(blob[start : start + cd_len]).digest()[:20]
                    return cdhash, page_size
            raise SystemExit(f"{label} has no SHA-256 CodeDirectory")
        at += size
    raise SystemExit(f"{label} has no LC_CODE_SIGNATURE")


def inspect_macho_signature(path: Path) -> tuple[bytes, int]:
    """Verify thin arm64e Mach-O with SHA-256 CodeDirectory and return (20B cdhash, page_size)."""
    return inspect_macho_signature_bytes(path.read_bytes(), str(path))


def expected_gpu_abi_version(root: Path = ROOT) -> int:
    hdr = root / "package/BaldurTurnipGpu/gpu_abi.h"
    if not hdr.is_file():
        raise SystemExit(f"Missing kernel GPU ABI header: {hdr}")
    m = re.search(r"\bGpuAbiVersion\s*=\s*(\d+)\b", hdr.read_text(encoding="utf-8"))
    if not m:
        raise SystemExit(f"GpuAbiVersion not found in {hdr}")
    return int(m.group(1))


def validate_turnipmetal_bundle(
    tm_dir: Path,
    *,
    root: Path = ROOT,
    lock: dict | None = None,
    verify_codesign: bool = False,
    staged_shader_abi: Path | None = None,
) -> dict:
    """Single fail-closed validator shared by build-baldur-turnip-metal.py, ci_m3_release.py, and pack-m3-stage2-boot.py."""
    tm_dir = Path(tm_dir)
    if tm_dir.is_symlink() or not tm_dir.is_dir():
        raise SystemExit(f"ERROR: TurnipMetal bundle directory is invalid: {tm_dir}")

    if lock is None:
        lock = json.loads((root / "upstream.lock.json").read_text(encoding="utf-8"))
    pin = lock.get("turnipmetal")
    if not isinstance(pin, dict):
        raise SystemExit("ERROR: upstream.lock.json is missing the 'turnipmetal' pin block")
    expected_tm_rev = pin.get("commit", "")
    expected_mesa_rev = (pin.get("mesa") or {}).get("commit", "")
    expected_chip_id = pin.get("chip_id", "")
    expected_trap_base = pin.get("uche_trap_base", "")
    if not HEX40_RE.match(expected_tm_rev) or not HEX40_RE.match(expected_mesa_rev):
        raise SystemExit("ERROR: upstream.lock.json turnipmetal/mesa commit pins must be 40-char lowercase SHA-1")
    if expected_chip_id != "0x44050a31" or expected_trap_base != "0x1fffffffff000":
        raise SystemExit(
            f"ERROR: unexpected upstream.lock.json A840 pin (chip_id={expected_chip_id!r}, "
            f"uche_trap_base={expected_trap_base!r})"
        )
    expected_abi = expected_gpu_abi_version(root)
    if expected_abi != 3:
        raise SystemExit(f"ERROR: expected kernel GpuAbiVersion == 3, found {expected_abi}")

    bundle = tm_dir / EXPECTED_BUNDLE_NAME
    if bundle.is_symlink() or not bundle.is_dir():
        raise SystemExit(f"ERROR: missing real directory {EXPECTED_BUNDLE_NAME} in {tm_dir}")

    rel_files: list[str] = []
    for cur_root, dirs, files in os.walk(bundle, followlinks=False):
        cur_path = Path(cur_root)
        for dname in dirs:
            dp = cur_path / dname
            if dp.is_symlink():
                raise SystemExit(f"ERROR: forbidden symlink directory inside TurnipMetal.bundle: {dp.relative_to(bundle)}")
        for fname in files:
            fp = cur_path / fname
            if fp.is_symlink():
                raise SystemExit(f"ERROR: forbidden symlink file inside TurnipMetal.bundle: {fp.relative_to(bundle)}")
            if not fp.is_file():
                raise SystemExit(f"ERROR: non-regular entry inside TurnipMetal.bundle: {fp.relative_to(bundle)}")
            rel_files.append(fp.relative_to(bundle).as_posix())
    rel_files.sort()
    rel_set = set(rel_files)

    for req in EXPECTED_REQUIRED_BUNDLE_FILES:
        if req not in rel_set:
            raise SystemExit(f"ERROR: missing required TurnipMetal.bundle file: {req}")

    macos_entries = sorted(r for r in rel_files if r.startswith("Contents/MacOS/"))
    if macos_entries != ["Contents/MacOS/TurnipMetal"]:
        raise SystemExit(f"ERROR: unexpected Contents/MacOS entries in TurnipMetal.bundle: {macos_entries}")

    expected_macho_set = set(EXPECTED_MACHOS)
    for rel in rel_files:
        fp = bundle / rel
        if rel.endswith(".dylib") and rel not in expected_macho_set:
            raise SystemExit(f"ERROR: unexpected dylib inside TurnipMetal.bundle: {rel}")
        with fp.open("rb") as f:
            head = f.read(4)
        if head in MACHO_MAGICS and rel not in expected_macho_set:
            raise SystemExit(f"ERROR: unexpected Mach-O binary inside TurnipMetal.bundle: {rel}")

    plist = plistlib.loads((bundle / "Contents/Info.plist").read_bytes())
    if plist.get("CFBundleExecutable") != EXPECTED_EXECUTABLE:
        raise SystemExit(
            f"ERROR: TurnipMetal.bundle Info.plist CFBundleExecutable={plist.get('CFBundleExecutable')!r} "
            f"!= {EXPECTED_EXECUTABLE!r}"
        )
    if plist.get("NSPrincipalClass") != EXPECTED_PRINCIPAL_CLASS:
        raise SystemExit(
            f"ERROR: TurnipMetal.bundle Info.plist NSPrincipalClass={plist.get('NSPrincipalClass')!r} "
            f"!= {EXPECTED_PRINCIPAL_CLASS!r}"
        )

    identity_file = bundle / "Contents/Resources/compiler.identity"
    identity_bytes = identity_file.read_bytes()
    if len(identity_bytes) != 32:
        raise SystemExit(f"ERROR: compiler.identity must be exactly 32 bytes, got {len(identity_bytes)}")

    receipt_path = tm_dir / "bundle-receipt.json"
    if receipt_path.is_symlink() or not receipt_path.is_file():
        raise SystemExit(f"ERROR: missing required bundle-receipt.json in {tm_dir}")
    rep = json.loads(receipt_path.read_text(encoding="utf-8"))
    if not isinstance(rep, dict):
        raise SystemExit(f"ERROR: malformed bundle-receipt.json in {tm_dir}")

    checks = [
        ("backend", "turnipmetal"),
        ("target", "macos27"),
        ("bundle_name", EXPECTED_BUNDLE_NAME),
        ("metal_plugin_name", EXPECTED_EXECUTABLE),
        ("metal_plugin_class_name", EXPECTED_PRINCIPAL_CLASS),
        ("chip_id", expected_chip_id),
        ("uche_trap_base", expected_trap_base),
        ("gpu_abi_version", expected_abi),
        ("page_size", PAGE_SIZE),
        ("turnipmetal_rev", expected_tm_rev),
        ("mesa_rev", expected_mesa_rev),
        ("external_dylib_audit", "passed"),
        ("compiler_identity_sha256", identity_bytes.hex()),
    ]
    for field, want in checks:
        got = rep.get(field)
        if got != want:
            raise SystemExit(
                f"ERROR: TurnipMetal bundle-receipt.json field {field!r}={got!r} != expected {want!r}"
            )
    abi_sha = rep.get("staged_shader_abi_sha256")
    if not isinstance(abi_sha, str) or not HEX64_RE.match(abi_sha):
        raise SystemExit(
            f"ERROR: TurnipMetal bundle-receipt.json missing valid 64-hex staged_shader_abi_sha256: {abi_sha!r}"
        )

    macho_entries = rep.get("macho")
    if not isinstance(macho_entries, dict) or set(macho_entries.keys()) != expected_macho_set:
        raise SystemExit(
            f"ERROR: TurnipMetal bundle-receipt.json macho keys must be exactly {sorted(expected_macho_set)}, "
            f"got {sorted(macho_entries.keys()) if isinstance(macho_entries, dict) else macho_entries!r}"
        )

    cdhashes: list[bytes] = []
    cdhash_map: dict[str, bytes] = {}
    for rel in EXPECTED_MACHOS:
        path = bundle / rel
        cdh, page_sz = inspect_macho_signature(path)
        if page_sz != PAGE_SIZE:
            raise SystemExit(f"ERROR: {rel} CodeDirectory page size {page_sz} != {PAGE_SIZE}")
        file_sha = sha256_file(path)
        file_len = path.stat().st_size
        info = macho_entries.get(rel)
        if not isinstance(info, dict):
            raise SystemExit(f"ERROR: bundle-receipt.json missing macho entry for {rel}")
        if info.get("cdhash") != cdh.hex():
            raise SystemExit(
                f"ERROR: TurnipMetal CDHash mismatch for {rel}: computed {cdh.hex()} != receipt {info.get('cdhash')}"
            )
        if info.get("sha256") != file_sha:
            raise SystemExit(
                f"ERROR: TurnipMetal SHA-256 mismatch for {rel}: computed {file_sha} != receipt {info.get('sha256')}"
            )
        if info.get("page_size") != PAGE_SIZE:
            raise SystemExit(f"ERROR: bundle-receipt.json {rel} page_size={info.get('page_size')} != {PAGE_SIZE}")
        if info.get("bytes") is not None and info.get("bytes") != file_len:
            raise SystemExit(f"ERROR: bundle-receipt.json {rel} bytes={info.get('bytes')} != {file_len}")
        cdhashes.append(cdh)
        cdhash_map[rel] = cdh

    if staged_shader_abi is not None:
        actual_abi_sha = sha256_file(staged_shader_abi)
        if actual_abi_sha != abi_sha:
            raise SystemExit(
                f"ERROR: staged_shader_abi_sha256 mismatch: {actual_abi_sha} != receipt {abi_sha}"
            )
        expected_ident = hashlib.sha256(
            (bundle / "Contents/Resources/libAdrenoCompiler.dylib").read_bytes()
            + staged_shader_abi.read_bytes()
        ).digest()
        if expected_ident != identity_bytes:
            raise SystemExit("ERROR: compiler.identity does not match SHA-256(libAdrenoCompiler.dylib || shader_abi.h)")

    if verify_codesign and sys.platform == "darwin":
        run(["codesign", "--verify", "--strict", "--verbose=2", bundle / "Contents/Resources/libAdrenoCompiler.dylib"])
        run(["codesign", "--verify", "--deep", "--strict", "--verbose=2", bundle])

    return {
        "bundle": bundle,
        "receipt_path": receipt_path,
        "receipt": rep,
        "receipt_sha256": sha256_file(receipt_path),
        "cdhashes": cdhashes,
        "cdhash_map": cdhash_map,
        "files": rel_files,
    }


def audit_dylibs(path: Path, *, allow_self_id: str | None = None) -> list[str]:
    """Verify Mach-O links ONLY macOS system libraries (/System/Library/... or /usr/lib/...)."""
    out = output_of(["otool", "-L", path])
    deps: list[str] = []
    lines = out.splitlines()
    for idx, line in enumerate(lines[1:]):
        stripped = line.strip()
        if not stripped:
            continue
        dep = stripped.split(" (", 1)[0]
        if idx == 0 and allow_self_id is not None and dep == allow_self_id:
            continue
        if not (dep.startswith("/System/Library/") or dep.startswith("/usr/lib/")):
            raise SystemExit(f"Forbidden external dylib dependency in {path}: {dep}")
        deps.append(dep)
    return deps


def verify_exports(llvm_bin: Path, path: Path, required_symbols: tuple[str, ...]) -> None:
    out = output_of([llvm_bin / "llvm-nm", "-g", "--defined-only", path])
    defined = {line.split()[-1] for line in out.splitlines() if line.strip() and len(line.split()) >= 3}
    missing = [s for s in required_symbols if s not in defined]
    if missing:
        raise SystemExit(f"{path} missing required exported symbols: {missing}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", type=Path, default=DEFAULT_SOURCE,
                    help="Pinned yzddmr6/TurnipMetal checkout (default: .work/TurnipMetal)")
    ap.add_argument("--work", type=Path, default=DEFAULT_WORK,
                    help="Build/cache work directory (default: .work/turnipmetal-build)")
    ap.add_argument("--out", type=Path, default=None,
                    help="Output directory for TurnipMetal.bundle and bundle-receipt.json")
    ap.add_argument("--validate-only", type=Path, default=None,
                    help="Validate an existing TurnipMetal bundle output directory and exit")
    ap.add_argument("--jobs", type=int, default=int(os.environ.get("JOBS") or os.cpu_count() or 4))
    ap.add_argument("--llvm", type=Path, default=None, help="Homebrew LLVM prefix or bin dir")
    ap.add_argument("--sdk", type=Path, default=None, help="macOS SDK path (default: xcrun --sdk macosx)")
    args = ap.parse_args()

    if args.validate_only is not None:
        info = validate_turnipmetal_bundle(
            args.validate_only.resolve(),
            root=ROOT,
            verify_codesign=(sys.platform == "darwin"),
        )
        print(
            f"[+] Validated TurnipMetal.bundle OK: {info['bundle']} "
            f"(receipt_sha256={info['receipt_sha256'][:16]}...)"
        )
        return

    if args.out is None:
        raise SystemExit("--out is required unless --validate-only is given")

    if sys.platform != "darwin":
        raise SystemExit("scripts/build-baldur-turnip-metal.py must run on macOS (macos-26 + Xcode 26.6)")

    lock = json.loads(LOCK_PATH.read_text(encoding="utf-8"))
    pin = lock.get("turnipmetal")
    if not isinstance(pin, dict):
        raise SystemExit("upstream.lock.json is missing the 'turnipmetal' pin block")

    src_dir = args.source.resolve()
    if not src_dir.is_dir():
        raise SystemExit(f"Missing TurnipMetal checkout at {src_dir}")
    turnipmetal_rev = verify_source_and_pins(src_dir, pin)

    llvm_bin = resolve_llvm_bin(args.llvm)
    bison_bin = resolve_bison_bin()
    gnu_patch = resolve_gnu_patch()
    native_cc, native_cxx = resolve_native_compilers()
    sdk = args.sdk.resolve() if args.sdk else Path(output_of(["xcrun", "--sdk", "macosx", "--show-sdk-path"]).strip())
    sdk_version = output_of(["xcrun", "--sdk", "macosx", "--show-sdk-version"]).strip()
    ld_path = output_of(["xcrun", "-f", "ld"]).strip()
    if not (sdk / "SDKSettings.json").is_file():
        raise SystemExit(f"Invalid macOS SDK at {sdk}")

    # Clean compiler environment; ensure Homebrew bison is ahead of macOS BSD yacc/bison 2.3.
    path_parts = [os.environ.get("PATH", "")]
    if bison_bin is not None:
        path_parts.insert(0, str(bison_bin))
    os.environ["PATH"] = ":".join(p for p in path_parts if p)
    os.environ["SDKROOT"] = str(sdk)
    os.environ["LC_ALL"] = "C"
    os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
    os.environ["ZERO_AR_DATE"] = "1"
    for var in ("CFLAGS", "CXXFLAGS", "CPPFLAGS", "LDFLAGS", "CC", "CXX", "OBJC", "OBJCXX"):
        os.environ.pop(var, None)

    for tool in ("meson", "ninja", "cmake", "bison", "glslangValidator", "codesign", "otool"):
        if not shutil.which(tool):
            raise SystemExit(f"Missing required host tool '{tool}' in PATH")

    clang_ver = output_of([llvm_bin / "clang", "--version"]).splitlines()[0].strip()
    native_clang_ver = output_of([native_cc, "--version"]).splitlines()[0].strip()
    meson_ver = output_of(["meson", "--version"]).strip()
    ninja_ver = output_of(["ninja", "--version"]).strip()
    patch_ver = output_of([gnu_patch, "--version"]).splitlines()[0].strip()
    py_ver = sys.version.split()[0]
    toolchain_signature = (
        f"llvm={clang_ver} | native={native_clang_ver} | sdk={sdk_version} "
        f"({sha256_file(sdk / 'SDKSettings.json')[:16]}) | meson={meson_ver} | "
        f"ninja={ninja_ver} | python={py_ver} | patch={patch_ver}"
    )
    print(f"[*] Toolchain: {toolchain_signature}")
    print(f"[*] LLVM bin:  {llvm_bin}")
    print(f"[*] Native CC: {native_cc} / {native_cxx}")
    print(f"[*] GNU patch: {gnu_patch}")
    print(f"[*] Linker:    {ld_path}")

    work_dir = args.work.resolve()
    work_dir.mkdir(parents=True, exist_ok=True)
    out_dir = args.out.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    chip_id = pin["chip_id"]
    uche_trap_base = pin["uche_trap_base"]
    mesa_pin = pin["mesa"]
    llvm_pin = pin["llvm"]

    # 1. Stage A840-patched TurnipMetal sources (never mutate --source).
    staged_src = stage_a840_sources(src_dir, work_dir / "src-a840", chip_id, uche_trap_base)
    gpu_abi_match = re.search(r"GpuAbiVersion\s*=\s*(\d+)", (staged_src / "gpu_abi.h").read_text(encoding="utf-8"))
    gpu_abi_version = int(gpu_abi_match.group(1)) if gpu_abi_match else 0
    kernel_abi_version = expected_gpu_abi_version(ROOT)
    if gpu_abi_version != kernel_abi_version:
        raise SystemExit(
            f"GPU ABI mismatch: TurnipMetal gpu_abi.h has {gpu_abi_version} != kernel {kernel_abi_version}"
        )

    # 2. Fetch & prepare patched Mesa tree.
    mesa_store = work_dir / "mesa.git"
    mesa_tree = work_dir / "mesa"
    fetch_mesa(mesa_store, mesa_pin)
    prepare_mesa_tree(mesa_store, mesa_tree, staged_src, mesa_pin["commit"], gnu_patch=gnu_patch)

    target_flags = ["-target", f"arm64e-apple-macos{DEPLOYMENT}", "-isysroot", str(sdk), "-fstack-protector-strong"]
    cross_file = write_cross_file(work_dir / "macos-arm64e.cross", llvm_bin, ld_path, target_flags)
    native_file = write_native_file(work_dir / "macos-host.native", native_cc, native_cxx)

    # 3. Host Turnip compiler -> build-time A840 builtin_shaders.h.
    without_kernel = "freedreno-kmds=wsl"
    release_opts = ["buildtype=release", "b_ndebug=true"]
    host_build = MesaBuild(
        mesa_tree,
        work_dir / "build-host-compiler",
        [without_kernel, "buildtype=release", "b_ndebug=false"],
        llvm_bin,
        args.jobs,
        native=native_file,
        toolchain_id=toolchain_signature,
    )
    host_lib = host_build.archive(work_dir / "host-compiler/libturnip.a", vulkan=False)
    builtin_header = build_builtin_shaders(host_build, host_lib, work_dir, sdk, native_cxx)

    # 4. Target arm64e Turnip compiler archive (for libAdrenoCompiler.dylib) & driver archive (for TurnipMetal).
    compiler_mesa = MesaBuild(
        mesa_tree,
        work_dir / "build-compiler",
        [without_kernel, *release_opts],
        llvm_bin,
        args.jobs,
        cross=cross_file,
        toolchain_id=toolchain_signature,
    )
    turnip_lib = compiler_mesa.archive(work_dir / "compiler/libturnip.a", vulkan=False)
    compiler_mesa_flags = compiler_mesa.flags()

    driver_mesa = MesaBuild(
        mesa_tree,
        work_dir / "build-driver",
        ["freedreno-kmds=darwin", f"turnip-builtin-shaders={builtin_header}", *release_opts],
        llvm_bin,
        args.jobs,
        cross=cross_file,
        toolchain_id=toolchain_signature,
    )
    adreno_lib = driver_mesa.archive(work_dir / "driver/libadreno.a", vulkan=True)

    # 5. Fetch & build pinned LLVM 21.1.8 bitcode reader static libraries.
    llvm_src = work_dir / "llvm-src"
    fetch_and_unpack_llvm(work_dir / "downloads", llvm_src, llvm_pin)
    llvm_libs = build_llvm_libraries(work_dir, llvm_src, llvm_bin, sdk, target_flags, args.jobs, toolchain_signature)

    # 6. Compile & link libAdrenoCompiler.dylib (arm64e).
    compiler_sources = sorted((staged_src / "compiler").glob("*.cpp"))
    compiler_includes = [
        f"-isystem{llvm_src / 'llvm/include'}",
        f"-isystem{work_dir / 'llvm-target/include'}",
    ]
    compiler_flags = [
        *target_flags,
        "-std=c++20",
        "-O2",
        "-fno-rtti",
        "-fvisibility=hidden",
        "-Wall",
        *compiler_mesa_flags,
        *compiler_includes,
    ]
    compiler_objs = compile_units_parallel(
        llvm_bin / "clang++",
        compiler_sources,
        staged_src / "compiler",
        work_dir / "objects-compiler",
        compiler_flags,
        args.jobs,
    )
    unsigned_plugin = work_dir / "libAdrenoCompiler.dylib.unsigned"
    run([
        ld_path,
        "-dylib",
        "-arch", "arm64e",
        "-platform_version", "macos", DEPLOYMENT, sdk_version,
        "-syslibroot", sdk,
        "-dead_strip", "-S", "-x",
        "-install_name", "@rpath/libAdrenoCompiler.dylib",
        "-exported_symbol", "_MTLCompiler*",
        "-o", unsigned_plugin,
        *compiler_objs,
        turnip_lib,
        *llvm_libs,
        "-lc++", "-lz", "-lSystem",
    ])

    # 7. Compile & link TurnipMetal bundle executable (arm64e).
    driver_sources = sorted((staged_src / "driver").rglob("*.mm"))
    driver_flags = [
        *target_flags,
        "-std=c++20",
        "-O2",
        "-fobjc-arc",
        "-fno-exceptions",
        "-fvisibility=hidden",
        "-Wall",
        "-Wno-unguarded-availability-new",
        "-I", str(mesa_tree / "include"),
    ]
    driver_objs = compile_units_parallel(
        llvm_bin / "clang++",
        driver_sources,
        staged_src / "driver",
        work_dir / "objects-driver",
        driver_flags,
        args.jobs,
    )
    frameworks_dir = work_dir / "frameworks"
    iogpu_dir = frameworks_dir / "IOGPU.framework"
    iogpu_dir.mkdir(parents=True, exist_ok=True)
    (iogpu_dir / "IOGPU.tbd").write_text(IOGPU_TBD, encoding="utf-8")

    unsigned_driver = work_dir / "TurnipMetal.unsigned"
    framework_names = ("Foundation", "CoreFoundation", "Metal", "IOSurface", "IOKit", "IOGPU")
    run([
        ld_path,
        "-arch", "arm64e",
        "-platform_version", "macos", DEPLOYMENT, sdk_version,
        "-syslibroot", sdk,
        "-bundle",
        "-dead_strip", "-S",
        "-exported_symbol", PRINCIPAL_SYMBOL,
        "-F", frameworks_dir,
        "-o", unsigned_driver,
        *driver_objs,
        adreno_lib,
        *(arg for name in framework_names for arg in ("-framework", name)),
        "-lobjc", "-lc++", "-lz", "-lSystem",
    ])

    # 8. Assemble TurnipMetal.bundle, 4 KiB ad-hoc sign libAdrenoCompiler.dylib,
    #    compute compiler.identity from finalized libAdrenoCompiler.dylib + shader_abi.h,
    #    then 4 KiB ad-hoc sign the enclosing TurnipMetal.bundle.
    bundle = out_dir / "TurnipMetal.bundle"
    if bundle.exists():
        shutil.rmtree(bundle)
    contents = bundle / "Contents"
    macos_dir = contents / "MacOS"
    resources_dir = contents / "Resources"
    macos_dir.mkdir(parents=True)
    resources_dir.mkdir(parents=True)

    info_plist = contents / "Info.plist"
    driver_exe = macos_dir / "TurnipMetal"
    compiler_dylib = resources_dir / "libAdrenoCompiler.dylib"
    identity_file = resources_dir / "compiler.identity"

    shutil.copyfile(staged_src / "driver/Info.plist", info_plist)
    info_plist.chmod(0o644)
    shutil.copyfile(unsigned_driver, driver_exe)
    driver_exe.chmod(0o755)
    shutil.copyfile(unsigned_plugin, compiler_dylib)
    compiler_dylib.chmod(0o755)

    run(["codesign", "--force", "--sign", "-", "--pagesize", str(PAGE_SIZE), compiler_dylib])

    # Compute 32-byte raw SHA-256 cache UUID AFTER libAdrenoCompiler.dylib is finalized/signed
    # and BEFORE signing TurnipMetal.bundle so CodeResources seals both files intact.
    identity_digest = hashlib.sha256(
        compiler_dylib.read_bytes() + (staged_src / "shader_abi.h").read_bytes()
    ).digest()
    if len(identity_digest) != 32:
        raise SystemExit("Internal error: compiler.identity digest must be 32 bytes")
    identity_file.write_bytes(identity_digest)
    identity_file.chmod(0o644)

    run(["codesign", "--force", "--sign", "-", "--pagesize", str(PAGE_SIZE), bundle])

    # 9. Strict verification: codesign, 4 KiB page size, arm64e Mach-O, exports, zero external dylibs.
    run(["codesign", "--verify", "--strict", "--verbose=2", compiler_dylib])
    run(["codesign", "--verify", "--deep", "--strict", "--verbose=2", bundle])

    code_resources = contents / "_CodeSignature/CodeResources"
    if not code_resources.is_file():
        raise SystemExit(f"Missing sealed CodeResources: {code_resources}")

    driver_cdh, driver_pg = inspect_macho_signature(driver_exe)
    compiler_cdh, compiler_pg = inspect_macho_signature(compiler_dylib)
    if driver_pg != PAGE_SIZE:
        raise SystemExit(f"TurnipMetal CodeDirectory page size {driver_pg} != {PAGE_SIZE}")
    if compiler_pg != PAGE_SIZE:
        raise SystemExit(f"libAdrenoCompiler.dylib CodeDirectory page size {compiler_pg} != {PAGE_SIZE}")

    verify_exports(llvm_bin, driver_exe, (PRINCIPAL_SYMBOL,))
    verify_exports(llvm_bin, compiler_dylib, REQUIRED_COMPILER_EXPORTS)

    driver_dylibs = audit_dylibs(driver_exe)
    compiler_dylibs = audit_dylibs(compiler_dylib, allow_self_id="@rpath/libAdrenoCompiler.dylib")

    staged_shader_abi_path = staged_src / "shader_abi.h"
    staged_shader_abi_sha256 = sha256_file(staged_shader_abi_path)
    receipt = {
        "schema_version": 1,
        "backend": "turnipmetal",
        "target": "macos27",
        "bundle_name": EXPECTED_BUNDLE_NAME,
        "metal_plugin_name": EXPECTED_EXECUTABLE,
        "metal_plugin_class_name": EXPECTED_PRINCIPAL_CLASS,
        "chip_id": chip_id,
        "uche_trap_base": uche_trap_base,
        "gpu_abi_version": gpu_abi_version,
        "page_size": PAGE_SIZE,
        "turnipmetal_rev": turnipmetal_rev,
        "mesa_rev": mesa_pin["commit"],
        "llvm_version": llvm_pin["version"],
        "sdk_version": sdk_version,
        "toolchain_signature": toolchain_signature,
        "staged_shader_abi_sha256": staged_shader_abi_sha256,
        "compiler_identity_sha256": identity_digest.hex(),
        "macho": {
            "Contents/MacOS/TurnipMetal": {
                "bytes": driver_exe.stat().st_size,
                "sha256": sha256_file(driver_exe),
                "cdhash": driver_cdh.hex(),
                "page_size": driver_pg,
                "dylibs": driver_dylibs,
            },
            "Contents/Resources/libAdrenoCompiler.dylib": {
                "bytes": compiler_dylib.stat().st_size,
                "sha256": sha256_file(compiler_dylib),
                "cdhash": compiler_cdh.hex(),
                "page_size": compiler_pg,
                "dylibs": compiler_dylibs,
            },
        },
        "external_dylib_audit": "passed",
    }
    receipt_path = out_dir / "bundle-receipt.json"
    receipt_path.write_text(json.dumps(receipt, indent=2) + "\n", encoding="utf-8")
    validate_turnipmetal_bundle(
        out_dir,
        root=ROOT,
        lock=lock,
        verify_codesign=True,
        staged_shader_abi=staged_shader_abi_path,
    )
    print(
        f"[+] TurnipMetal A840 bundle ready: {bundle}\n"
        f"    TurnipMetal:             {driver_exe.stat().st_size} B, cdhash={driver_cdh.hex()}, page={driver_pg}\n"
        f"    libAdrenoCompiler.dylib: {compiler_dylib.stat().st_size} B, cdhash={compiler_cdh.hex()}, page={compiler_pg}\n"
        f"    compiler.identity:       {identity_digest.hex()}"
    )


if __name__ == "__main__":
    main()
