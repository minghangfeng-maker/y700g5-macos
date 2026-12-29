#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Pack Stage 0 + BaldurBootShim-esp + SILICIUM_UEFI-esp onto stock TB323FU boot_a.img.

Adapted from onepluspad-2pro-macos/tools/boot-hook.py and
tb323fu-linux/tools/boot-repack-kernel.py for Lenovo Legion Tab Y700 Gen 5
(TB323FU / baldur, SM8850P, 96 MiB boot_a/boot_b).

Image layout inside the hooked ARM64 kernel section of Android v4 boot_a.img:
  [0, orig_kernel_size)          stock Android 16 ARM64 Image (code1 -> b stage0,
                                 image_size -> total_img_size; restored cleanly on unhook)
  [stage0_off, stage0_off+len)   4 KiB-aligned stage0.bin with populated stage0_meta
  [uefi_off, uefi_off+len)       2 MiB-aligned BaldurBootShim-esp.bin + SILICIUM_UEFI-esp.fd

AVB sealing modes (--avb-mode):
  stock  (default, REQUIRED for TB323FU): preserves stock TB323FU GKI boot
                  signature + Lenovo-signed AVB0 vbmeta blob verbatim and updates
                  the 64-byte AVBf footer offsets (proven on TB323FU unlocked /
                  GBL-patched ABL in pack-phase1/phase2-boot.py).
  sha256          (EXPERIMENTAL / NOT FOR TB323FU): seals with a deterministic
                  self-contained unsigned AVB0 (algorithm=NONE) SHA-256 hash
                  descriptor carrying over stock AVB properties and rollback
                  metadata + 64-byte AVBf footer, dropping the stock GKI boot
                  signature. WARNING: TB323FU unlocked ABL expects stock signed
                  vbmeta (--avb-mode stock); do NOT flash sha256 images to TB323FU.

Running pack-stage0-boot.py again on an already-hooked boot_a.img cleanly unhooks
and produces byte-for-byte identical output for identical inputs.
"""
from __future__ import annotations

import argparse
import hashlib
import hmac
import os
import stat
import struct
import sys
import tempfile
import tomllib
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_BOARD = ROOT / "board.toml"
DEFAULT_STAGE0 = ROOT / "out" / "stage0" / "stage0.bin"
DEFAULT_SHIM = ROOT / "out" / "uefi" / "BaldurBootShim-esp.bin"
DEFAULT_FD = ROOT / "out" / "uefi" / "SILICIUM_UEFI-esp-RELEASE.fd"
DEFAULT_OUT = ROOT / "out" / "uefi" / "tb323fu-stage0-esp-2.0.12.088-RELEASE.img"

STOCK_BOOT_CANDIDATES = (
    ROOT / "dumps" / "backup-2.0.12.088" / "boot_a.img",
    Path("/home/xdedmi/ds-work/y700g5-macos/dumps/backup-2.0.12.088/boot_a.img"),
)

PAGE = 4096
SHIM_ALIGN = 2 << 20
BRANCH_LIMIT = 1 << 27
BOOT_PARTITION_MAX_BYTES = 100_663_296  # exact 96 MiB TB323FU boot_a / boot_b
V4_HEADER_BYTES = 1584
FOOTER_SIZE = 64
AVB_HEADER_SIZE = 256
STAGE0_LIMIT = 65536
STAGE0_META_MAGIC = b"STAGE0-META-V1\0\0"
STAGE0_META_BYTES = 272
STAGE0_BOOTARG_CAP = 64
STAGE0_STACK_BYTES = 8192

# Verified TB323FU SM8850P hardware constants (see firmware/Stage0/handoff.h).
TB323FU_DEFAULTS = dict(
    boot_bytes=BOOT_PARTITION_MAX_BYTES,
    spmi_core=0x0C400000,
    spmi_chnl_map=0x0C403000,
    spmi_cnfg=0x0C42A000,
    spmi_obsv=0x0C4C0000,
    spmi_chnl=0x0C900000,
    tlmm_vol_up_base=0x0F165000,
    mailbox_base=0xC68FF000,
    splash_base=0xFC800000,
    splash_size=0x02B00000,
    pon_ppid=0x013,
    gpio_ppid=0x000,
    sdam_ppid=0x071,
    sdam_offset=0x68,
    sdam_stage_offset=0x70,
    pon_power_bit=0x80,
    pon_vol_up_bit=0x00,
    pon_vol_down_bit=0x40,
    gpio_vol_up_bit=0x00,
    gpio_vol_down_bit=0x00,
    charger_bootargs=["androidboot.mode=charger"],
    recovery_bootargs=["androidboot.mode=recovery"],
)

# Complete stock Canoe DT / TB323FU PMK8850 SDAM2 reserved cells (matching handoff.h).
SDAM_FORBIDDEN_BYTES = (
    set(range(0x40, 0x45))
    | {0x48, 0x49, 0x4E, 0x50}
    | set(range(0x58, 0x68))
    | set(range(0x76, 0x7E))
    | {0x9A, 0x9C, 0x9F, 0xA2}
    | set(range(0xBC, 0xC0))
)

# struct stage0_meta after the 16-byte magic (256 bytes -> 272 total):
#   Q     stage0_offset
#   I     orig_code1
#   I     have_android
#   4Q    uefi_offset, uefi_size, orig_image_size, orig_kernel_size
#   7Q    spmi_core, spmi_cnfg, spmi_obsv, mailbox_base, splash_base, splash_size, spmi_chnl
#   3H    pon_ppid, gpio_ppid, sdam_ppid
#   7B    sdam_offset, pon_power_bit, pon_vol_up_bit, pon_vol_down_bit,
#         gpio_vol_up_bit, gpio_vol_down_bit, sdam_stage_offset
#   3x    reserved0[3]
#   2I    spmi_chnl_map, tlmm_vol_up_base
#   64s   charger_args
#   64s   recovery_args
META_TAIL = struct.Struct("<QII4Q7QHHH7B3x2I64s64s")
assert 16 + META_TAIL.size == STAGE0_META_BYTES


def fail(message: str) -> None:
    raise ValueError(message)


def need(condition: bool, message: str) -> None:
    if not condition:
        fail(message)


def align(size: int, boundary: int = PAGE) -> int:
    return (size + boundary - 1) // boundary * boundary


def u32(data: bytes | bytearray, offset: int) -> int:
    return struct.unpack_from("<I", data, offset)[0]


def u64(data: bytes | bytearray, offset: int) -> int:
    return struct.unpack_from("<Q", data, offset)[0]


def sha256_hex(data: bytes | bytearray) -> str:
    return hashlib.sha256(data).hexdigest()


def read_regular(path: Path, limit: int) -> bytes:
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
    with os.fdopen(fd, "rb") as handle:
        st = os.fstat(handle.fileno())
        need(stat.S_ISREG(st.st_mode), f"{path}: input must be a regular file")
        need(st.st_size <= limit, f"{path}: size ({st.st_size}) exceeds limit ({limit})")
        data = handle.read(limit + 1)
        need(len(data) <= limit, f"{path}: input exceeds limit ({limit})")
        return data


def _parse_int(val, name: str) -> int:
    if isinstance(val, str):
        val = int(val, 0)
    need(isinstance(val, int) and not isinstance(val, bool), f"{name}: expected integer, got {val!r}")
    return val


def encode_bootarg_tokens(tokens: list[str], field_name: str) -> bytes:
    need(
        isinstance(tokens, list)
        and all(isinstance(t, str) and t and not any(c.isspace() for c in t) for t in tokens),
        f"{field_name}: expected list of non-empty whitespace-free strings",
    )
    joined = " ".join(tokens).encode("ascii")
    need(
        len(joined) < STAGE0_BOOTARG_CAP,
        f"{field_name}: encoded tokens ({len(joined)} bytes) exceed {STAGE0_BOOTARG_CAP - 1} bytes",
    )
    return joined.ljust(STAGE0_BOOTARG_CAP, b"\0")


def load_board_config(board_path: Path | None) -> dict:
    cfg = dict(TB323FU_DEFAULTS)
    if board_path is not None and board_path.is_file():
        raw = tomllib.loads(board_path.read_text(encoding="utf-8"))
        fw = raw.get("firmware", {})
        if "boot_partition_max_bytes" in fw:
            cfg["boot_bytes"] = _parse_int(fw["boot_partition_max_bytes"], "firmware.boot_partition_max_bytes")
        stage0 = raw.get("boot", {}).get("stage0", {})
        if isinstance(stage0, dict):
            key_aliases = (
                ("boot_bytes", ("boot_bytes",)),
                ("spmi_core", ("spmi_core",)),
                ("spmi_chnl_map", ("spmi_chnl_map",)),
                ("spmi_cnfg", ("spmi_chnl_owner0", "spmi_cnfg")),
                ("spmi_obsv", ("spmi_obs", "spmi_obsv")),
                ("spmi_chnl", ("spmi_chnls", "spmi_chnl")),
                ("tlmm_vol_up_base", ("tlmm_vol_up_addr", "tlmm_vol_up_base")),
                ("mailbox_base", ("mailbox_base",)),
                ("splash_base", ("splash_base",)),
                ("splash_size", ("splash_size",)),
                ("pon_ppid", ("pon_ppid",)),
                ("gpio_ppid", ("gpio_ppid",)),
                ("sdam_ppid", ("sdam_ppid",)),
                ("sdam_offset", ("sdam_offset",)),
                ("sdam_stage_offset", ("sdam_stage_offset",)),
                ("pon_power_bit", ("pon_power_bit",)),
                ("pon_vol_up_bit", ("pon_vol_up_bit",)),
                ("pon_vol_down_bit", ("pon_vol_down_bit",)),
                ("gpio_vol_up_bit", ("gpio_vol_up_bit",)),
                ("gpio_vol_down_bit", ("gpio_vol_down_bit",)),
            )
            for dst_key, src_keys in key_aliases:
                for src_key in src_keys:
                    if src_key in stage0:
                        cfg[dst_key] = _parse_int(stage0[src_key], f"boot.stage0.{src_key}")
                        break
            for dst_key, src_keys in (
                ("charger_bootargs", ("charger_args", "charger_bootargs")),
                ("recovery_bootargs", ("recovery_args", "recovery_bootargs")),
            ):
                for src_key in src_keys:
                    if src_key in stage0:
                        cfg[dst_key] = stage0[src_key]
                        break

    need(cfg["boot_bytes"] == BOOT_PARTITION_MAX_BYTES,
         f"boot_bytes {cfg['boot_bytes']} != expected TB323FU 96 MiB ({BOOT_PARTITION_MAX_BYTES})")
    need(cfg["mailbox_base"] > 0 and cfg["mailbox_base"] % PAGE == 0,
         f"mailbox_base {cfg['mailbox_base']:#x} must be 4 KiB aligned")
    need(0 < cfg["sdam_ppid"] <= 0x1FFF, f"invalid sdam_ppid {cfg['sdam_ppid']:#x}")
    need(0x45 <= cfg["sdam_offset"] <= 0x78,
         f"sdam_offset {cfg['sdam_offset']:#x} must place 8 bytes inside 0x45..0x7f")
    need(not any(b in SDAM_FORBIDDEN_BYTES for b in range(cfg["sdam_offset"], cfg["sdam_offset"] + 8)),
         f"sdam_offset {cfg['sdam_offset']:#x}..{cfg['sdam_offset'] + 7:#x} overlaps reserved Canoe DT SDAM2 cell")
    need(0x45 <= cfg["sdam_stage_offset"] <= 0x7E,
         f"sdam_stage_offset {cfg['sdam_stage_offset']:#x} must place 2 bytes inside 0x45..0x7f")
    need(not any(b in SDAM_FORBIDDEN_BYTES for b in range(cfg["sdam_stage_offset"], cfg["sdam_stage_offset"] + 2)),
         f"sdam_stage_offset {cfg['sdam_stage_offset']:#x} overlaps reserved Canoe DT SDAM2 cell")
    need(
        not (cfg["sdam_stage_offset"] < cfg["sdam_offset"] + 8 and cfg["sdam_offset"] < cfg["sdam_stage_offset"] + 2),
        "sdam_stage_offset overlaps sdam_offset mailbox",
    )

    cfg["charger_args"] = encode_bootarg_tokens(cfg["charger_bootargs"], "charger_bootargs")
    cfg["recovery_args"] = encode_bootarg_tokens(cfg["recovery_bootargs"], "recovery_bootargs")
    return cfg


def validate_stage0_template(stage0: bytes) -> int:
    need(
        STAGE0_META_BYTES + STAGE0_STACK_BYTES < len(stage0) <= STAGE0_LIMIT and len(stage0) % 4 == 0,
        f"invalid stage0 binary length ({len(stage0)} bytes)",
    )
    pos = stage0.find(STAGE0_META_MAGIC)
    need(pos >= 0 and stage0.find(STAGE0_META_MAGIC, pos + 1) < 0, "stage0 metadata marker not found exactly once")
    need(pos % 16 == 0, "stage0 metadata block is not 16-byte aligned")
    need(pos + STAGE0_META_BYTES + STAGE0_STACK_BYTES <= len(stage0), "stage0 metadata/stack extends past binary")
    need(not any(stage0[pos + 16:pos + STAGE0_META_BYTES]), "stage0 template metadata is already populated")
    stack_off = pos + STAGE0_META_BYTES
    need(not any(stage0[stack_off:stack_off + STAGE0_STACK_BYTES]), "stage0 stack region is non-zero")
    return pos


def parse_avb_footer(data: bytes) -> dict | None:
    """Parse an AVB footer + AVB0 header when present; return None if unsealed."""
    if len(data) < FOOTER_SIZE or data[-FOOTER_SIZE:-FOOTER_SIZE + 4] != b"AVBf":
        return None
    footer = data[-FOOTER_SIZE:]
    major, minor, orig_size, vb_off, vb_size = struct.unpack_from(">IIQQQ", footer, 4)
    need(0 < orig_size <= vb_off and AVB_HEADER_SIZE <= vb_size and vb_off + vb_size <= len(data) - FOOTER_SIZE,
         "invalid AVB footer bounds")
    vb = data[vb_off:vb_off + vb_size]
    need(vb[:4] == b"AVB0", "AVB footer points to missing AVB0 header")
    fields = struct.unpack_from(">IIQQIQQQQQQQQQQQII", vb, 4)
    auth_size, aux_size, alg = fields[2], fields[3], fields[4]
    desc_off, desc_size = fields[13], fields[14]
    rollback, flags, rollback_loc = fields[15], fields[16], fields[17]
    need(AVB_HEADER_SIZE + auth_size + aux_size <= vb_size, "invalid AVB auth/aux bounds")
    need(desc_off + desc_size <= aux_size and desc_off % 8 == 0 and desc_size % 8 == 0,
         "invalid AVB descriptor table bounds")

    pos = AVB_HEADER_SIZE + auth_size + desc_off
    end = pos + desc_size
    props: dict[str, str] = {}
    partition_name = None
    digest_ok = False
    while pos < end:
        need(end - pos >= 16, "truncated AVB descriptor header")
        tag, num_bytes = struct.unpack_from(">QQ", vb, pos)
        pos += 16
        need(num_bytes % 8 == 0 and num_bytes <= end - pos, "invalid AVB descriptor size")
        body = vb[pos:pos + num_bytes]
        pos += num_bytes
        if tag == 0:  # AvbPropertyDescriptor
            need(num_bytes >= 16, "truncated AVB property descriptor")
            klen, vlen = struct.unpack_from(">QQ", body, 0)
            kend = 16 + klen
            vend = kend + 1 + vlen
            need(klen > 0 and vend < num_bytes and body[kend] == 0 and body[vend] == 0,
                 "malformed AVB property descriptor")
            key = body[16:kend].decode("utf-8")
            val = body[kend + 1:vend].decode("utf-8")
            props[key] = val
        elif tag == 2:  # AvbHashDescriptor
            need(num_bytes >= 116 and partition_name is None, "invalid or duplicate AVB hash descriptor")
            img_len = struct.unpack_from(">Q", body, 0)[0]
            hash_alg = body[8:40].split(b"\0", 1)[0].decode("ascii", errors="replace")
            nlen, slen, dlen = struct.unpack_from(">III", body, 40)
            nend = 116 + nlen
            send = nend + slen
            dend = send + dlen
            need(nlen > 0 and dend <= num_bytes and hash_alg in ("sha256", "sha512"),
                 "invalid AVB hash descriptor fields")
            partition_name = body[116:nend].decode("utf-8")
            hasher = hashlib.new(hash_alg, body[nend:send])
            need(dlen == hasher.digest_size, "unexpected AVB digest length")
            if img_len == orig_size:
                hasher.update(memoryview(data)[:orig_size])
                digest_ok = hmac.compare_digest(hasher.digest(), body[send:dend])

    need(partition_name == "boot", f"expected AVB partition 'boot', got {partition_name!r}")
    return dict(
        major=major,
        minor=minor,
        original_size=orig_size,
        vbmeta_offset=vb_off,
        vbmeta_size=vb_size,
        vbmeta=bytes(vb),
        footer_reserved=bytes(footer[36:]),
        partition_size=len(data),
        algorithm=alg,
        rollback_index=rollback,
        rollback_index_location=rollback_loc,
        flags=flags,
        props=props,
        digest_ok=digest_ok,
    )


def build_avb_sha256_vbmeta(
    payload: bytes,
    partition_name: str,
    rollback_index: int,
    rollback_index_location: int,
    flags: int,
    props: dict[str, str],
) -> bytes:
    """Build a self-contained deterministic AVB0 (algorithm=NONE) SHA-256 vbmeta blob."""
    salt_seed = bytearray(b"baldur-avb-salt\0" + partition_name.encode("utf-8") + b"\0")
    salt_seed += hashlib.sha256(payload).digest()
    for key in sorted(props):
        salt_seed += key.encode("utf-8") + b"\0" + props[key].encode("utf-8") + b"\0"
    salt = hashlib.sha256(salt_seed).digest()
    digest = hashlib.sha256(salt + payload).digest()

    descriptors = bytearray()

    # AvbHashDescriptor (tag = 2)
    pname_bytes = partition_name.encode("utf-8")
    halg_bytes = b"sha256".ljust(32, b"\0")
    hash_body = bytearray(
        struct.pack(">Q32sIIII60x", len(payload), halg_bytes, len(pname_bytes), len(salt), len(digest), 0)
    )
    hash_body += pname_bytes + salt + digest
    hash_body += b"\0" * ((-len(hash_body)) % 8)
    descriptors += struct.pack(">QQ", 2, len(hash_body)) + hash_body

    # AvbPropertyDescriptor (tag = 0)
    for key in sorted(props):
        kb = key.encode("utf-8")
        vb = props[key].encode("utf-8")
        prop_body = bytearray(struct.pack(">QQ", len(kb), len(vb)) + kb + b"\0" + vb + b"\0")
        prop_body += b"\0" * ((-len(prop_body)) % 8)
        descriptors += struct.pack(">QQ", 0, len(prop_body)) + prop_body

    aux = bytes(descriptors)
    aux_padded = aux + b"\0" * ((-len(aux)) % 64)
    # AvbVBMetaImageHeader (256 bytes, big-endian, version 1.0, algorithm NONE = 0)
    release_str = b"baldur-stage0-avb 1.0".ljust(48, b"\0")
    hdr = struct.pack(
        ">4sIIQQIQQQQQQQQQQQII48s80x",
        b"AVB0",
        1,  # required_libavb_version_major
        0,  # required_libavb_version_minor
        0,  # authentication_data_block_size
        len(aux_padded),  # auxiliary_data_block_size
        0,  # algorithm_type = NONE
        0, 0,  # hash_offset, hash_size
        0, 0,  # signature_offset, signature_size
        0, 0,  # public_key_offset, public_key_size
        0, 0,  # public_key_metadata_offset, public_key_metadata_size
        0, len(descriptors),  # descriptors_offset, descriptors_size
        rollback_index,
        flags,
        rollback_index_location,
        release_str,
    )
    assert len(hdr) == AVB_HEADER_SIZE
    vbmeta = hdr + aux_padded
    return vbmeta + b"\0" * ((-len(vbmeta)) % 64)


def inspect_arm64_kernel(kernel: bytes, label: str = "kernel") -> tuple[int, int, int]:
    need(len(kernel) >= 64 and kernel[56:60] == b"ARM\x64", f"{label}: not an uncompressed arm64 Image")
    code1, text_off, image_size, flags = struct.unpack_from("<IQQQ", kernel, 4)
    need((flags & 1) == 0, f"{label}: big-endian arm64 Image is unsupported")
    need(image_size >= len(kernel), f"{label}: image_size ({image_size:#x}) < file size ({len(kernel):#x})")
    return code1, text_off, image_size


def inspect_android_kernel(kernel: bytes) -> tuple[int, int]:
    code1, _, image_size = inspect_arm64_kernel(kernel, "Android kernel")
    need(code1 >> 26 == 0b000101, "Android kernel code1 is not an unconditional branch to primary_entry")
    imm = code1 & 0x03FFFFFF
    if imm & 0x02000000:
        imm -= 0x04000000
    target = 4 + imm * 4
    need(64 <= target <= len(kernel) - 4, f"Android kernel primary_entry branch target {target:#x} out of range")
    return code1, image_size


def unhook_kernel(kernel: bytes) -> tuple[int, bytes | None, bytes] | None:
    """If `kernel` already carries Stage 0, validate and return (have_android, orig_kernel, shim); else None."""
    pos = kernel.find(STAGE0_META_MAGIC)
    if pos < 0:
        return None
    need(kernel.find(STAGE0_META_MAGIC, pos + 1) < 0, "corrupt image: multiple Stage 0 metadata markers")
    need(len(kernel) >= pos + STAGE0_META_BYTES and len(kernel) >= 64 and kernel[56:60] == b"ARM\x64",
         "corrupt Stage 0 hooked kernel image")
    fields = META_TAIL.unpack_from(kernel, pos + 16)
    stage0_off, orig_code1, have_android, uefi_off, uefi_size, orig_img_size, orig_kern_size = fields[:7]
    code1 = u32(kernel, 4)
    need(code1 >> 26 == 0b000101 and 4 + ((code1 & 0x03FFFFFF) << 2) == stage0_off,
         "hooked kernel code1 does not branch to stage0_offset")
    need(stage0_off <= pos and uefi_size > 0 and uefi_off + uefi_size <= len(kernel),
         "hooked kernel Stage 0 / UEFI bounds are invalid")
    shim = bytes(kernel[uefi_off:uefi_off + uefi_size])
    if not have_android:
        need(orig_code1 == 0 and orig_kern_size == 0, "standalone Stage 0 image has unexpected Android fields")
        return 0, None, shim

    need(64 <= orig_kern_size <= orig_img_size <= stage0_off, "invalid original Android kernel bounds in metadata")
    need(not any(kernel[orig_kern_size:stage0_off]), "non-zero bytes between Android kernel and Stage 0")
    restored = bytearray(kernel[:orig_kern_size])
    struct.pack_into("<I", restored, 4, orig_code1)
    struct.pack_into("<Q", restored, 16, orig_img_size)
    need(STAGE0_META_MAGIC not in restored, "restored Android kernel still contains Stage 0 marker")
    return 1, bytes(restored), shim


def read_android_v4(data: bytes) -> dict:
    avb = parse_avb_footer(data)
    body = data[:avb["original_size"]] if avb else data
    need(len(body) >= PAGE and body[:8] == b"ANDROID!", "not an Android boot image")
    version = u32(body, 40)
    need(version == 4, f"expected Android boot image header v4, got v{version}")
    kernel_size, ramdisk_size, os_version, header_size = struct.unpack_from("<4I", body, 8)
    need(header_size == V4_HEADER_BYTES, f"expected v4 header size {V4_HEADER_BYTES}, got {header_size}")
    need(ramdisk_size == 0, f"expected ramdisk_size == 0 on TB323FU boot_a, got {ramdisk_size}")
    sig_size = u32(body, V4_HEADER_BYTES - 4)
    payload_end = PAGE + align(kernel_size) + align(ramdisk_size)
    need(payload_end + align(sig_size) <= len(body), "truncated Android v4 boot image sections")

    # Stock TB323FU boot_a carries a 16 KiB GKI boot signature between payload_end and original_image_size
    # even though header signature_size is 0 (matching tb323fu-linux/tools/boot-repack-kernel.py).
    trailing_sig = bytes(body[payload_end:])
    if trailing_sig:
        need(trailing_sig[:4] == b"AVB0", "unexpected trailing bytes after kernel (expected AVB0 GKI signature)")

    kernel = bytes(body[PAGE:PAGE + kernel_size])
    if kernel[:2] == b"\x1f\x8b":
        kernel = zlib.decompress(kernel, wbits=31)
    unhooked = unhook_kernel(kernel)
    already_hooked = unhooked is not None
    if unhooked is not None:
        have_android, orig_kernel, _ = unhooked
        need(have_android == 1 and orig_kernel is not None, "cannot hook a standalone no-Android image")
        kernel = orig_kernel
    elif avb is not None and avb["algorithm"] == 0:
        need(avb["digest_ok"], "input AVB SHA-256 digest mismatch")

    return dict(
        header=bytearray(body[:PAGE]),
        kernel=kernel,
        boot_signature=trailing_sig,
        os_version=os_version,
        avb=avb,
        already_hooked=already_hooked,
    )


def pack_meta(
    stage0: bytes,
    meta_pos: int,
    board: dict,
    *,
    stage0_off: int,
    orig_code1: int,
    have_android: int,
    uefi_off: int,
    uefi_size: int,
    orig_img_size: int,
    orig_kern_size: int,
) -> bytes:
    buf = bytearray(stage0)
    META_TAIL.pack_into(
        buf,
        meta_pos + 16,
        stage0_off,
        orig_code1,
        have_android,
        uefi_off,
        uefi_size,
        orig_img_size,
        orig_kern_size,
        board["spmi_core"],
        board["spmi_cnfg"],
        board["spmi_obsv"],
        board["mailbox_base"],
        board["splash_base"],
        board["splash_size"],
        board["spmi_chnl"],
        board["pon_ppid"],
        board["gpio_ppid"],
        board["sdam_ppid"],
        board["sdam_offset"],
        board["pon_power_bit"],
        board["pon_vol_up_bit"],
        board["pon_vol_down_bit"],
        board["gpio_vol_up_bit"],
        board["gpio_vol_down_bit"],
        board["sdam_stage_offset"],
        board["spmi_chnl_map"],
        board["tlmm_vol_up_base"],
        board["charger_args"],
        board["recovery_args"],
    )
    return bytes(buf)


def compose_with_android(
    kernel: bytes,
    stage0: bytes,
    meta_pos: int,
    uefi_image: bytes,
    board: dict,
) -> tuple[bytes, dict]:
    orig_code1, orig_img_size = inspect_android_kernel(kernel)
    inspect_arm64_kernel(uefi_image, "BootShim+FD")
    stage0_off = align(orig_img_size, PAGE)
    need(stage0_off - 4 < BRANCH_LIMIT, "Stage 0 placement exceeds arm64 128 MiB branch range")
    uefi_off = align(stage0_off + len(stage0), SHIM_ALIGN)
    end = uefi_off + len(uefi_image)
    total_img_size = align(end, PAGE)

    populated = pack_meta(
        stage0,
        meta_pos,
        board,
        stage0_off=stage0_off,
        orig_code1=orig_code1,
        have_android=1,
        uefi_off=uefi_off,
        uefi_size=len(uefi_image),
        orig_img_size=orig_img_size,
        orig_kern_size=len(kernel),
    )

    out = bytearray(end)
    out[:len(kernel)] = kernel
    out[stage0_off:stage0_off + len(populated)] = populated
    out[uefi_off:end] = uefi_image
    branch_insn = 0x14000000 | ((stage0_off - 4) >> 2)
    struct.pack_into("<I", out, 4, branch_insn)
    struct.pack_into("<Q", out, 16, total_img_size)
    info = dict(
        orig_code1=orig_code1,
        orig_img_size=orig_img_size,
        orig_kern_size=len(kernel),
        stage0_off=stage0_off,
        branch_insn=branch_insn,
        uefi_off=uefi_off,
        uefi_size=len(uefi_image),
        total_img_size=total_img_size,
    )
    return bytes(out), info


def seal_boot_image(
    header_page: bytes | bytearray,
    combined_kernel: bytes,
    boot_signature: bytes,
    avb_meta: dict | None,
    capacity: int,
    avb_mode: str,
) -> bytes:
    hdr = bytearray(header_page[:PAGE])
    struct.pack_into("<I", hdr, 8, len(combined_kernel))
    out = bytearray(hdr)
    out += combined_kernel
    out += b"\0" * (align(len(out), PAGE) - len(out))

    if avb_mode == "stock":
        need(avb_meta is not None and len(avb_meta["vbmeta"]) >= AVB_HEADER_SIZE,
             "avb-mode=stock requires an AVB-sealed stock boot_a.img")
        if boot_signature:
            out += boot_signature
            out += b"\0" * (align(len(out), PAGE) - len(out))
        orig_size = len(out)
        vbmeta_off = orig_size
        vbmeta = avb_meta["vbmeta"]
        out += vbmeta
        need(
            len(out) <= capacity - FOOTER_SIZE,
            f"repacked image ({len(out) + FOOTER_SIZE} B) exceeds 96 MiB ceiling ({capacity} B)",
        )
        out += b"\0" * (capacity - FOOTER_SIZE - len(out))
        out += struct.pack(
            ">4sIIQQQ",
            b"AVBf",
            avb_meta["major"],
            avb_meta["minor"],
            orig_size,
            vbmeta_off,
            len(vbmeta),
        )
        out += avb_meta["footer_reserved"]
        assert len(out) == capacity
        return bytes(out)

    if avb_mode == "sha256":
        struct.pack_into("<I", out, V4_HEADER_BYTES - 4, 0)
        orig_size = len(out)
        rollback = avb_meta["rollback_index"] if avb_meta else 0
        rollback_loc = avb_meta["rollback_index_location"] if avb_meta else 0
        flags = avb_meta["flags"] if avb_meta else 0
        props = avb_meta["props"] if avb_meta else {}
        vbmeta = build_avb_sha256_vbmeta(bytes(out), "boot", rollback, rollback_loc, flags, props)
        vbmeta_off = orig_size
        need(
            vbmeta_off + len(vbmeta) <= capacity - FOOTER_SIZE,
            f"repacked image ({vbmeta_off + len(vbmeta) + FOOTER_SIZE} B) exceeds 96 MiB ceiling ({capacity} B)",
        )
        out += vbmeta
        out += b"\0" * (capacity - FOOTER_SIZE - len(out))
        out += struct.pack(">4sIIQQQ28x", b"AVBf", 1, 0, orig_size, vbmeta_off, len(vbmeta))
        assert len(out) == capacity
        return bytes(out)

    fail(f"unknown avb_mode: {avb_mode!r}")
    return b""


def atomic_write(path: Path, data: bytes) -> None:
    if os.path.lexists(path):
        need(stat.S_ISREG(os.lstat(path).st_mode), f"{path}: refusing to overwrite non-regular file")
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=".pack-stage0.", dir=path.parent)
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(fd, "wb") as handle:
            handle.write(data)
        os.replace(tmp_path, path)
    except Exception:
        tmp_path.unlink(missing_ok=True)
        raise


def hook_boot_image(
    *,
    stock_data: bytes,
    stage0_data: bytes,
    uefi_image: bytes,
    board: dict,
    avb_mode: str = "stock",
) -> tuple[bytes, dict]:
    capacity = board["boot_bytes"]
    meta_pos = validate_stage0_template(stage0_data)
    android = read_android_v4(stock_data)
    if android["avb"] is not None:
        need(
            android["avb"]["partition_size"] == capacity,
            f"stock boot_a size ({android['avb']['partition_size']}) != expected {capacity}",
        )
    combined_kernel, info = compose_with_android(android["kernel"], stage0_data, meta_pos, uefi_image, board)
    sealed = seal_boot_image(
        android["header"],
        combined_kernel,
        android["boot_signature"],
        android["avb"],
        capacity,
        avb_mode,
    )
    info["avb_mode"] = avb_mode
    info["output_bytes"] = len(sealed)
    info["sha256"] = sha256_hex(sealed)
    return sealed, info


def resolve_default_stock_boot() -> Path | None:
    for candidate in STOCK_BOOT_CANDIDATES:
        if candidate.is_file():
            return candidate
    return None


def _make_synthetic_stage0() -> bytes:
    """Build a valid synthetic stage0.bin template for offline --self-test."""
    code = b"\x1f\x20\x03\xd5" * 16  # 64 bytes of ARM64 NOPs (16-byte aligned)
    meta = STAGE0_META_MAGIC + bytes(STAGE0_META_BYTES - len(STAGE0_META_MAGIC))
    stack = bytes(STAGE0_STACK_BYTES)
    return code + meta + stack


def _make_synthetic_uefi_image(fd_size: int = 0x300000) -> bytes:
    """Build a valid synthetic BaldurBootShim-esp + FD ARM64 Image for --self-test."""
    shim = bytearray(PAGE)
    total = PAGE + fd_size
    struct.pack_into("<IIQQQ", shim, 0, 0x10008001, 0x1400000F, 0, total, 0xA)
    shim[56:60] = b"ARM\x64"
    fd = bytes([0x5A]) * fd_size
    return bytes(shim) + fd


def _make_synthetic_stock_boot() -> bytes:
    """Build a minimal valid 96 MiB Android v4 stock boot_a.img with AVB0 + AVBf."""
    ksize = 0x20000
    kernel = bytearray(ksize)
    # code0 = MZ, code1 = b +0x1000, text_offset = 0, image_size = 0x30000, flags = 0xa, ARMd
    struct.pack_into("<IIQQQ", kernel, 0, 0xFA405A4D, 0x14000000 | ((0x1000 - 4) >> 2), 0, 0x30000, 0xA)
    kernel[56:60] = b"ARM\x64"
    hdr = bytearray(PAGE)
    struct.pack_into("<8sIIII", hdr, 0, b"ANDROID!", len(kernel), 0, 0, V4_HEADER_BYTES)
    struct.pack_into("<I", hdr, 40, 4)
    payload = bytes(hdr) + bytes(kernel)
    props = {
        "com.android.build.boot.os_version": "16",
        "com.android.build.boot.security_patch": "2025-06-05",
    }
    vbmeta = build_avb_sha256_vbmeta(payload, "boot", 1749081600, 0, 0, props)
    out = bytearray(payload) + vbmeta
    out += b"\0" * (BOOT_PARTITION_MAX_BYTES - FOOTER_SIZE - len(out))
    out += struct.pack(">4sIIQQQ28x", b"AVBf", 1, 0, len(payload), len(payload), len(vbmeta))
    assert len(out) == BOOT_PARTITION_MAX_BYTES
    return bytes(out)


def run_self_test(stock_path: Path | None, stage0_path: Path | None, uefi_path: Path | None, board: dict) -> None:
    print("[*] Running pack-stage0-boot.py --self-test ...")
    if stock_path is not None and stock_path.is_file():
        stock_data = read_regular(stock_path, BOOT_PARTITION_MAX_BYTES)
        print(f"  [INFO] Using real stock boot image: {stock_path}")
    else:
        stock_data = _make_synthetic_stock_boot()
        print("  [INFO] Using synthetic 96 MiB v4 stock boot image")

    if stage0_path is not None and stage0_path.is_file():
        stage0_data = read_regular(stage0_path, STAGE0_LIMIT)
        print(f"  [INFO] Using real stage0.bin: {stage0_path}")
    else:
        stage0_data = _make_synthetic_stage0()
        print("  [INFO] Using synthetic stage0.bin template")

    if uefi_path is not None and uefi_path.is_file():
        uefi_image = read_regular(uefi_path, BOOT_PARTITION_MAX_BYTES)
        print(f"  [INFO] Using real UEFI image: {uefi_path}")
    else:
        uefi_image = _make_synthetic_uefi_image()
        print("  [INFO] Using synthetic BaldurBootShim-esp + 3 MiB FD")

    orig_android = read_android_v4(stock_data)

    for mode in ("stock", "sha256"):
        hooked1, info1 = hook_boot_image(
            stock_data=stock_data,
            stage0_data=stage0_data,
            uefi_image=uefi_image,
            board=board,
            avb_mode=mode,
        )
        need(len(hooked1) == BOOT_PARTITION_MAX_BYTES, f"{mode}: output size != 96 MiB")
        need(info1["stage0_off"] % PAGE == 0, f"{mode}: stage0_off not 4 KiB aligned")
        need(info1["stage0_off"] - 4 < BRANCH_LIMIT, f"{mode}: branch exceeds 128 MiB")
        need(info1["uefi_off"] % SHIM_ALIGN == 0, f"{mode}: uefi_off not 2 MiB aligned")

        avb = parse_avb_footer(hooked1)
        need(avb is not None, f"{mode}: missing AVB footer")
        if mode == "sha256":
            need(avb["digest_ok"], "sha256 mode: AVB SHA-256 payload digest verification failed")
        else:
            need(avb["vbmeta"] == orig_android["avb"]["vbmeta"], "stock mode: vbmeta was altered")

        # Verify stage0_meta contents inside the hooked kernel
        ksize = u32(hooked1, 8)
        hk = hooked1[PAGE:PAGE + ksize]
        pos = hk.find(STAGE0_META_MAGIC)
        need(pos >= info1["stage0_off"], f"{mode}: stage0_meta not found inside Stage 0 region")
        fields = META_TAIL.unpack_from(hk, pos + 16)
        (
            s0_off, orig_c1, have_and, u_off, u_sz, o_isz, o_ksz,
            spmi_core, spmi_cnfg, spmi_obsv, mb_base, sp_base, sp_sz, spmi_chnl,
            pon_ppid, gpio_ppid, sdam_ppid,
            sdam_off, pon_pwr, pon_vu, pon_vd, gpio_vu, gpio_vd, sdam_st_off,
            spmi_map, tlmm_vu, chg_args, rec_args,
        ) = fields
        need(s0_off == info1["stage0_off"] and orig_c1 == info1["orig_code1"] and have_and == 1,
             f"{mode}: stage0_meta header fields mismatch")
        need(u_off == info1["uefi_off"] and u_sz == len(uefi_image), f"{mode}: uefi offset/size mismatch")
        need(spmi_core == 0x0C400000 and spmi_map == 0x0C403000 and spmi_cnfg == 0x0C42A000 and
             spmi_obsv == 0x0C4C0000 and spmi_chnl == 0x0C900000,
             f"{mode}: SPMI v8 bases mismatch")
        need(tlmm_vu == 0x0F165000 and mb_base == 0xC68FF000, f"{mode}: TLMM/mailbox bases mismatch")
        need(sdam_ppid == 0x071 and sdam_off == 0x68 and sdam_st_off == 0x70 and sdam_off != 0x50,
             f"{mode}: SDAM2 constants mismatch")
        need(pon_ppid == 0x013 and pon_pwr == 0x80 and pon_vd == 0x40, f"{mode}: PON constants mismatch")
        need(b"androidboot.mode=charger" in chg_args and b"androidboot.mode=recovery" in rec_args,
             f"{mode}: bootargs patterns missing")

        # Verify ARM64 branch at offset +4 decodes to stage0_off
        code1 = u32(hk, 4)
        need((code1 >> 26) == 0b000101 and 4 + ((code1 & 0x03FFFFFF) << 2) == info1["stage0_off"],
             f"{mode}: code1 branch decode mismatch")

        # Verify round-trip unhooking restores stock kernel byte-for-byte
        unhooked = unhook_kernel(hk)
        need(unhooked is not None and unhooked[0] == 1, f"{mode}: unhook failed")
        need(unhooked[1] == orig_android["kernel"], f"{mode}: unhooked Android kernel differs from stock!")
        need(unhooked[2] == uefi_image, f"{mode}: extracted UEFI image differs from input!")

        # Re-hooking the already-hooked image MUST produce byte-for-byte identical output
        hooked2, _ = hook_boot_image(
            stock_data=hooked1,
            stage0_data=stage0_data,
            uefi_image=uefi_image,
            board=board,
            avb_mode=mode,
        )
        need(hooked2 == hooked1, f"{mode}: re-hooking already-hooked image was NOT byte-for-byte idempotent!")
        print(
            f"  [OK] mode={mode:6s}: stage0@0x{info1['stage0_off']:x} uefi@0x{info1['uefi_off']:x} "
            f"total=0x{info1['total_img_size']:x} ({len(hooked1)} B) round-trip=EXACT"
        )

    # Negative test: verify 96 MiB ceiling rejects oversized UEFI payload
    oversized_uefi = _make_synthetic_uefi_image(fd_size=90 << 20)
    rejected = False
    try:
        hook_boot_image(
            stock_data=stock_data,
            stage0_data=stage0_data,
            uefi_image=oversized_uefi,
            board=board,
            avb_mode="stock",
        )
    except ValueError:
        rejected = True
    need(rejected, "96 MiB ceiling failed to reject oversized payload")
    print("  [OK] 96 MiB ceiling enforcement: oversized payload rejected")
    print("[+] pack-stage0-boot.py --self-test PASSED")


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stock-boot", type=Path, default=None, help="stock TB323FU boot_a.img (fresh or already hooked)")
    ap.add_argument("--stage0", type=Path, default=DEFAULT_STAGE0, help="Stage 0 flat binary (stage0.bin)")
    ap.add_argument("--shim", type=Path, default=DEFAULT_SHIM, help="BaldurBootShim-esp.bin")
    ap.add_argument("--fd", type=Path, default=DEFAULT_FD, help="SILICIUM_UEFI-esp-RELEASE.fd")
    ap.add_argument("--uefi", type=Path, default=None, help="pre-concatenated BootShim+FD ARM64 Image (overrides --shim/--fd)")
    ap.add_argument("--board", type=Path, default=DEFAULT_BOARD, help="optional board.toml")
    ap.add_argument(
        "--avb-mode",
        choices=("stock", "sha256"),
        default="stock",
        help=(
            "AVB sealing mode: 'stock' (mandatory default for TB323FU; preserves "
            "stock signed vbmeta + GKI boot signature) or 'sha256' (EXPERIMENTAL / "
            "NOT FOR TB323FU: unsigned AVB0 hash footer; TB323FU unlocked ABL "
            "expects stock signed vbmeta via --avb-mode stock)"
        ),
    )
    ap.add_argument("-o", "--output", type=Path, default=DEFAULT_OUT, help="output boot_a image path")
    ap.add_argument("--self-test", action="store_true", help="run comprehensive self-test and exit")
    args = ap.parse_args(argv)

    try:
        board = load_board_config(args.board if args.board and args.board.is_file() else None)
        stock_path = args.stock_boot or resolve_default_stock_boot()

        if args.self_test:
            uefi_opt = args.uefi
            run_self_test(
                stock_path=stock_path,
                stage0_path=args.stage0 if args.stage0 and args.stage0.is_file() else None,
                uefi_path=uefi_opt if uefi_opt and uefi_opt.is_file() else None,
                board=board,
            )
            return

        if args.avb_mode == "sha256":
            print(
                "pack-stage0-boot: WARNING: --avb-mode sha256 is experimental and NOT for TB323FU "
                "(TB323FU unlocked ABL expects stock signed vbmeta via --avb-mode stock).",
                file=sys.stderr,
            )

        need(stock_path is not None and stock_path.is_file(),
             "stock boot_a.img not found (pass --stock-boot dumps/backup-2.0.12.088/boot_a.img)")
        stock_data = read_regular(stock_path, board["boot_bytes"])
        stage0_data = read_regular(args.stage0, STAGE0_LIMIT)

        if args.uefi is not None:
            uefi_image = read_regular(args.uefi, board["boot_bytes"])
        else:
            shim_data = read_regular(args.shim, 1 << 20)
            fd_data = read_regular(args.fd, 16 << 20)
            need(len(shim_data) % PAGE == 0 and len(fd_data) % PAGE == 0,
                 f"shim ({len(shim_data):#x}) and FD ({len(fd_data):#x}) must be 4 KiB aligned")
            _, text_off, img_size = inspect_arm64_kernel(shim_data, "BaldurBootShim-esp")
            need(text_off == 0 and img_size == len(shim_data) + len(fd_data),
                 f"BaldurBootShim-esp header mismatch: text_off={text_off:#x} img_size={img_size:#x} want {len(shim_data) + len(fd_data):#x}")
            uefi_image = shim_data + fd_data

        sealed, info = hook_boot_image(
            stock_data=stock_data,
            stage0_data=stage0_data,
            uefi_image=uefi_image,
            board=board,
            avb_mode=args.avb_mode,
        )
        atomic_write(args.output, sealed)
        print(f"[+] Packed Stage 0 + ESP UEFI boot image: {args.output} ({info['output_bytes']} B)")
        print(f"    stage0_off     = 0x{info['stage0_off']:x} (branch 0x{info['branch_insn']:08x})")
        print(f"    uefi_off       = 0x{info['uefi_off']:x} (size 0x{info['uefi_size']:x}, 2 MiB aligned)")
        print(f"    total_img_size = 0x{info['total_img_size']:x}")
        print(f"    avb_mode       = {info['avb_mode']}")
        print(f"    SHA-256        = {info['sha256']}")
    except (OSError, ValueError, KeyError, zlib.error) as exc:
        sys.exit(f"pack-stage0-boot: ERROR: {exc}")


if __name__ == "__main__":
    main()
