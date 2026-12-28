#!/usr/bin/env python3
"""
Read-only Qualcomm EDL (9008) Sahara multi-image + UFS Firehose backup client for Windows.
Uses Qualcomm's installed libusb-1.0.dll (qcserlib.inf WinUSB driver).
STRICTLY READ-ONLY: implements ONLY configure, read, and power(reset). No write/erase commands exist.
"""
from __future__ import annotations

import argparse
import ctypes
import hashlib
import os
import re
import struct
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

VID_QCOM = 0x05C6
PID_EDL = 0x9008

LIBUSB_DLL = r"C:\Program Files\Qualcomm\Qualcomm USB Drivers\libusb\libusb-1.0.dll"

# Sahara commands
SAHARA_HELLO = 0x01
SAHARA_HELLO_RESP = 0x02
SAHARA_READ_DATA = 0x03
SAHARA_END_OF_IMAGE = 0x04
SAHARA_DONE = 0x05
SAHARA_DONE_RESP = 0x06
SAHARA_RESET = 0x07
SAHARA_RESET_RESP = 0x08
SAHARA_READ_DATA_64 = 0x12
SAHARA_RESET_STATE = 0x13

SECTOR_SIZE = 4096


class LibusbDeviceDescriptor(ctypes.Structure):
    _fields_ = [
        ("bLength", ctypes.c_uint8),
        ("bDescriptorType", ctypes.c_uint8),
        ("bcdUSB", ctypes.c_uint16),
        ("bDeviceClass", ctypes.c_uint8),
        ("bDeviceSubClass", ctypes.c_uint8),
        ("bDeviceProtocol", ctypes.c_uint8),
        ("bMaxPacketSize0", ctypes.c_uint8),
        ("idVendor", ctypes.c_uint16),
        ("idProduct", ctypes.c_uint16),
        ("bcdDevice", ctypes.c_uint16),
        ("iManufacturer", ctypes.c_uint8),
        ("iProduct", ctypes.c_uint8),
        ("iSerialNumber", ctypes.c_uint8),
        ("bNumConfigurations", ctypes.c_uint8),
    ]


class LibusbEndpointDescriptor(ctypes.Structure):
    _fields_ = [
        ("bLength", ctypes.c_uint8),
        ("bDescriptorType", ctypes.c_uint8),
        ("bEndpointAddress", ctypes.c_uint8),
        ("bmAttributes", ctypes.c_uint8),
        ("wMaxPacketSize", ctypes.c_uint16),
        ("bInterval", ctypes.c_uint8),
        ("bRefresh", ctypes.c_uint8),
        ("bSynchAddress", ctypes.c_uint8),
        ("extra", ctypes.c_void_p),
        ("extra_length", ctypes.c_int),
    ]


class LibusbInterfaceDescriptor(ctypes.Structure):
    _fields_ = [
        ("bLength", ctypes.c_uint8),
        ("bDescriptorType", ctypes.c_uint8),
        ("bInterfaceNumber", ctypes.c_uint8),
        ("bAlternateSetting", ctypes.c_uint8),
        ("bNumEndpoints", ctypes.c_uint8),
        ("bInterfaceClass", ctypes.c_uint8),
        ("bInterfaceSubClass", ctypes.c_uint8),
        ("bInterfaceProtocol", ctypes.c_uint8),
        ("iInterface", ctypes.c_uint8),
        ("endpoint", ctypes.POINTER(LibusbEndpointDescriptor)),
        ("extra", ctypes.c_void_p),
        ("extra_length", ctypes.c_int),
    ]


class LibusbInterface(ctypes.Structure):
    _fields_ = [
        ("altsetting", ctypes.POINTER(LibusbInterfaceDescriptor)),
        ("num_altsetting", ctypes.c_int),
    ]


class LibusbConfigDescriptor(ctypes.Structure):
    _fields_ = [
        ("bLength", ctypes.c_uint8),
        ("bDescriptorType", ctypes.c_uint8),
        ("wTotalLength", ctypes.c_uint16),
        ("bNumInterfaces", ctypes.c_uint8),
        ("bConfigurationValue", ctypes.c_uint8),
        ("iConfiguration", ctypes.c_uint8),
        ("bmAttributes", ctypes.c_uint8),
        ("MaxPower", ctypes.c_uint8),
        ("interface", ctypes.POINTER(LibusbInterface)),
        ("extra", ctypes.c_void_p),
        ("extra_length", ctypes.c_int),
    ]


class EdlUsb:
    def __init__(self, timeout_wait: float = 20.0) -> None:
        if not os.path.isfile(LIBUSB_DLL):
            raise RuntimeError(f"libusb not found: {LIBUSB_DLL}")
        self.lib = ctypes.CDLL(LIBUSB_DLL)
        self.lib.libusb_init.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
        self.lib.libusb_init.restype = ctypes.c_int
        self.lib.libusb_exit.argtypes = [ctypes.c_void_p]
        self.lib.libusb_open_device_with_vid_pid.argtypes = [ctypes.c_void_p, ctypes.c_uint16, ctypes.c_uint16]
        self.lib.libusb_open_device_with_vid_pid.restype = ctypes.c_void_p
        self.lib.libusb_close.argtypes = [ctypes.c_void_p]
        self.lib.libusb_get_device.argtypes = [ctypes.c_void_p]
        self.lib.libusb_get_device.restype = ctypes.c_void_p
        self.lib.libusb_get_active_config_descriptor.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.POINTER(LibusbConfigDescriptor))]
        self.lib.libusb_get_active_config_descriptor.restype = ctypes.c_int
        self.lib.libusb_free_config_descriptor.argtypes = [ctypes.POINTER(LibusbConfigDescriptor)]
        self.lib.libusb_claim_interface.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.lib.libusb_claim_interface.restype = ctypes.c_int
        self.lib.libusb_release_interface.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.lib.libusb_bulk_transfer.argtypes = [
            ctypes.c_void_p, ctypes.c_uint8, ctypes.c_void_p, ctypes.c_int,
            ctypes.POINTER(ctypes.c_int), ctypes.c_uint
        ]
        self.lib.libusb_bulk_transfer.restype = ctypes.c_int

        self.ctx = ctypes.c_void_p()
        rc = self.lib.libusb_init(ctypes.byref(self.ctx))
        if rc != 0:
            raise RuntimeError(f"libusb_init failed: {rc}")

        deadline = time.time() + timeout_wait
        self.handle = None
        while time.time() < deadline:
            h = self.lib.libusb_open_device_with_vid_pid(self.ctx, VID_QCOM, PID_EDL)
            if h:
                self.handle = h
                break
            time.sleep(0.5)
        if not self.handle:
            self.lib.libusb_exit(self.ctx)
            raise RuntimeError("No 05c6:9008 EDL device found within timeout")

        dev = self.lib.libusb_get_device(self.handle)
        cfg_ptr = ctypes.POINTER(LibusbConfigDescriptor)()
        rc = self.lib.libusb_get_active_config_descriptor(dev, ctypes.byref(cfg_ptr))
        if rc != 0:
            raise RuntimeError(f"get_active_config_descriptor failed: {rc}")

        self.intf_num = None
        self.ep_in = None
        self.ep_out = None
        self.max_pkt = 512
        cfg = cfg_ptr.contents
        for i in range(cfg.bNumInterfaces):
            alt = cfg.interface[i].altsetting[0]
            ep_in = ep_out = None
            mp = 512
            for j in range(alt.bNumEndpoints):
                ep = alt.endpoint[j]
                if (ep.bmAttributes & 0x03) == 0x02:  # Bulk
                    if ep.bEndpointAddress & 0x80:
                        ep_in = ep.bEndpointAddress
                        mp = ep.wMaxPacketSize
                    else:
                        ep_out = ep.bEndpointAddress
            if ep_in is not None and ep_out is not None:
                self.intf_num = alt.bInterfaceNumber
                self.ep_in = ep_in
                self.ep_out = ep_out
                self.max_pkt = mp
                break
        self.lib.libusb_free_config_descriptor(cfg_ptr)
        if self.intf_num is None:
            raise RuntimeError("Failed to locate Bulk IN/OUT endpoints on 9008 device")

        rc = self.lib.libusb_claim_interface(self.handle, self.intf_num)
        if rc != 0:
            raise RuntimeError(f"claim_interface({self.intf_num}) failed: {rc}")
        print(f"[USB] Claimed 05c6:9008 intf={self.intf_num} ep_in=0x{self.ep_in:02x} ep_out=0x{self.ep_out:02x} max_pkt={self.max_pkt}", flush=True)

    def write(self, data: bytes, timeout_ms: int = 5000, zlp: bool = False) -> None:
        buf = ctypes.create_string_buffer(data, len(data))
        sent = 0
        while sent < len(data):
            chunk = min(len(data) - sent, 1024 * 1024)
            transferred = ctypes.c_int(0)
            ptr = ctypes.c_void_p(ctypes.addressof(buf) + sent)
            rc = self.lib.libusb_bulk_transfer(self.handle, self.ep_out, ptr, chunk, ctypes.byref(transferred), timeout_ms)
            if rc != 0:
                raise RuntimeError(f"USB write failed rc={rc} at offset {sent}/{len(data)}")
            sent += transferred.value
        if zlp and len(data) > 0 and (len(data) % self.max_pkt) == 0:
            transferred = ctypes.c_int(0)
            self.lib.libusb_bulk_transfer(self.handle, self.ep_out, None, 0, ctypes.byref(transferred), timeout_ms)

    def read(self, max_len: int = 65536, timeout_ms: int = 5000) -> bytes | None:
        """Return bytes (possibly b'' on ZLP) or None on LIBUSB_ERROR_TIMEOUT."""
        buf = ctypes.create_string_buffer(max_len)
        transferred = ctypes.c_int(0)
        rc = self.lib.libusb_bulk_transfer(self.handle, self.ep_in, buf, max_len, ctypes.byref(transferred), timeout_ms)
        if rc == -7:  # LIBUSB_ERROR_TIMEOUT
            return None
        if rc != 0:
            raise RuntimeError(f"USB read failed rc={rc}")
        return buf.raw[:transferred.value]

    def read_nonempty(self, max_len: int = 65536, timeout_ms: int = 5000) -> bytes | None:
        """Read next non-ZLP bulk packet; skip 0-byte ZLPs cleanly."""
        deadline = time.time() + (timeout_ms / 1000.0)
        while True:
            rem_ms = max(50, int((deadline - time.time()) * 1000))
            data = self.read(max_len, timeout_ms=rem_ms)
            if data is None:
                return None
            if len(data) > 0:
                return data
            if time.time() >= deadline:
                return None

    def close(self) -> None:
        if self.handle:
            self.lib.libusb_release_interface(self.handle, self.intf_num)
            self.lib.libusb_close(self.handle)
            self.handle = None
        if self.ctx:
            self.lib.libusb_exit(self.ctx)
            self.ctx = None


def load_sahara_manifest(xml_path: Path) -> dict[int, bytes]:
    tree = ET.parse(xml_path)
    root = tree.getroot()
    images: dict[int, bytes] = {}
    for el in root.findall(".//image"):
        img_id = int(el.attrib["image_id"])
        img_file = xml_path.parent / el.attrib["image_path"]
        if not img_file.is_file():
            raise FileNotFoundError(f"Missing Sahara image {img_id}: {img_file}")
        images[img_id] = img_file.read_bytes()
    print(f"[Sahara] Loaded {len(images)} manifest images: {sorted(images.keys())}", flush=True)
    return images


def sahara_handshake(usb: EdlUsb, images: dict[int, bytes]) -> None:
    pkt = usb.read(4096, timeout_ms=2500)
    if not pkt:
        # Stale Sahara state from previous error: send SAHARA_RESET_STATE (0x13), fallback SAHARA_RESET (0x07)
        print("[Sahara] No initial HELLO; sending SAHARA_RESET_STATE (0x13) to restart Sahara cleanly...", flush=True)
        usb.write(struct.pack("<II", SAHARA_RESET_STATE, 8))
        pkt = usb.read(4096, timeout_ms=4000)
        if not pkt:
            print("[Sahara] No response to RESET_STATE; sending SAHARA_RESET (0x07)...", flush=True)
            usb.write(struct.pack("<II", SAHARA_RESET, 8))
            pkt = usb.read(4096, timeout_ms=5000)
    if not pkt:
        raise RuntimeError("Timed out waiting for Sahara HELLO after reset")
    if pkt.startswith(b"<?xml"):
        print("[Sahara] Device is already in Firehose mode!", flush=True)
        return
    cmd, length = struct.unpack_from("<II", pkt, 0)
    if cmd == SAHARA_RESET_RESP:
        print("[Sahara] Got RESET_RESP, waiting for fresh HELLO...", flush=True)
        pkt = usb.read(4096, timeout_ms=6000)
        if not pkt:
            raise RuntimeError("Timed out waiting for HELLO after RESET_RESP")
        cmd, length = struct.unpack_from("<II", pkt, 0)
    if cmd == SAHARA_END_OF_IMAGE:
        img_id, status = struct.unpack_from("<II", pkt, 8)
        print(f"[Sahara] Saw stale END_OF_IMAGE id={img_id} status={status}; sending SAHARA_RESET...", flush=True)
        usb.write(struct.pack("<II", SAHARA_RESET, 8))
        time.sleep(1.0)
        raise RuntimeError("Sahara reset issued; please re-run immediately to catch fresh HELLO")
    if cmd != SAHARA_HELLO:
        raise RuntimeError(f"Expected SAHARA_HELLO (1), got cmd=0x{cmd:x} len={length} raw={pkt[:24].hex()}")
    version, ver_compat, max_cmd_len, mode = struct.unpack_from("<IIII", pkt, 8)
    print(f"[Sahara] HELLO ver={version} compat={ver_compat} mode={mode}", flush=True)
    resp = struct.pack("<IIIIIIIIIIII", SAHARA_HELLO_RESP, 48, 2, 1, 0, 0, 0, 0, 0, 0, 0, 0)
    usb.write(resp)

    while True:
        pkt = usb.read(4096, timeout_ms=10000)
        if not pkt:
            raise RuntimeError("Timed out during Sahara transfer loop")
        if pkt.startswith(b"<?xml"):
            print("[Sahara] Received Firehose XML greeting!", flush=True)
            return
        cmd, length = struct.unpack_from("<II", pkt, 0)
        if cmd == SAHARA_READ_DATA:
            img_id, offset, req_len = struct.unpack_from("<III", pkt, 8)
            blob = images.get(img_id)
            if blob is None:
                raise RuntimeError(f"Device requested unknown Sahara image_id={img_id}")
            usb.write(blob[offset:offset + req_len])
        elif cmd == SAHARA_READ_DATA_64:
            img_id, offset, req_len = struct.unpack_from("<QQQ", pkt, 8)
            blob = images.get(img_id)
            if blob is None:
                raise RuntimeError(f"Device requested unknown Sahara64 image_id={img_id}")
            usb.write(blob[offset:offset + req_len])
        elif cmd == SAHARA_END_OF_IMAGE:
            img_id, status = struct.unpack_from("<II", pkt, 8)
            print(f"[Sahara] END_OF_IMAGE id={img_id} status={status}", flush=True)
            if status != 0:
                raise RuntimeError(f"Sahara END_OF_IMAGE error status={status} for id={img_id}")
            usb.write(struct.pack("<II", SAHARA_DONE, 8))
        elif cmd == SAHARA_DONE_RESP:
            img_tx_status = struct.unpack_from("<I", pkt, 8)[0]
            print(f"[Sahara] DONE_RESP status={img_tx_status} ({'more images' if img_tx_status == 0 else 'ALL COMPLETE'})", flush=True)
            if img_tx_status != 0:
                print("[Sahara] All manifest images uploaded! Entering Firehose...", flush=True)
                time.sleep(0.8)
                return
        elif cmd == SAHARA_HELLO:
            version, ver_compat, max_cmd_len, mode = struct.unpack_from("<IIII", pkt, 8)
            print(f"[Sahara] Next-stage HELLO ver={version} mode={mode}", flush=True)
            usb.write(struct.pack("<IIIIIIIIIIII", SAHARA_HELLO_RESP, 48, 2, 1, 0, 0, 0, 0, 0, 0, 0, 0))
        else:
            raise RuntimeError(f"Unexpected Sahara cmd=0x{cmd:x} len={length} raw={pkt[:24].hex()}")


def fh_recv_xml(usb: EdlUsb, timeout_ms: int = 5000) -> list[str]:
    msgs = []
    while True:
        chunk = usb.read(16384, timeout_ms=timeout_ms)
        if not chunk:
            break
        text = chunk.decode("utf-8", errors="replace")
        msgs.append(text)
        if 'value="ACK"' in text or 'value="NAK"' in text:
            break
    return msgs


def fh_send_and_ack(usb: EdlUsb, xml_str: str, timeout_ms: int = 10000) -> str:
    payload = ('<?xml version="1.0" encoding="UTF-8" ?>\n<data>\n' + xml_str + "\n</data>\n").encode("utf-8")
    usb.write(payload, timeout_ms=timeout_ms, zlp=True)
    full = ""
    deadline = time.time() + (timeout_ms / 1000.0)
    while time.time() < deadline:
        chunk = usb.read(16384, timeout_ms=2000)
        if not chunk:
            continue
        text = chunk.decode("utf-8", errors="replace")
        full += text
        if 'value="ACK"' in text:
            return full
        if 'value="NAK"' in text:
            raise RuntimeError(f"Firehose NAK for {xml_str}:\n{full}")
    raise RuntimeError(f"Firehose ACK timeout for {xml_str}:\n{full}")


def fh_configure(usb: EdlUsb) -> int:
    # Drain any leftover raw/log/ZLP bytes from a previous interrupted transfer
    drained = 0
    drained_bytes = 0
    while True:
        greet = usb.read_nonempty(65536, timeout_ms=800)
        if greet is None:
            break
        drained += 1
        drained_bytes += len(greet)
    if drained:
        print(f"[Firehose] Drained {drained} pending packet(s) ({drained_bytes} bytes).", flush=True)
    max_payload = 1048576
    for attempt in range(2):
        cmd = (
            f'<configure MemoryName="UFS" Verbose="0" AlwaysValidate="0" '
            f'MaxDigestTableSizeInBytes="8192" MaxPayloadSizeToTargetInBytes="{max_payload}" '
            f'ZlpAwareHost="1" SkipStorageInit="0" SkipWrite="0" />'
        )
        payload = ('<?xml version="1.0" encoding="UTF-8" ?>\n<data>\n' + cmd + "\n</data>\n").encode("utf-8")
        usb.write(payload, timeout_ms=10000, zlp=True)
        full = ""
        deadline = time.time() + 10.0
        got_ack = False
        got_nak = False
        while time.time() < deadline:
            chunk = usb.read(16384, timeout_ms=2000)
            if not chunk:
                continue
            txt = chunk.decode("utf-8", errors="replace")
            full += txt
            if 'value="ACK"' in txt:
                got_ack = True
                break
            if 'value="NAK"' in txt:
                got_nak = True
                break
        m = re.search(r'MaxPayloadSizeToTargetInBytes="(\d+)"', full)
        if got_ack:
            if m:
                max_payload = int(m.group(1))
            print(f"[Firehose] Configured UFS, MaxPayload={max_payload}", flush=True)
            return max_payload
        if got_nak and m and attempt == 0:
            max_payload = int(m.group(1))
            print(f"[Firehose] Renegotiating MaxPayload={max_payload}...", flush=True)
            continue
        raise RuntimeError(f"Firehose configure failed:\n{full}")
    raise RuntimeError("Firehose configure exhausted retries")


def fh_read_chunk(usb: EdlUsb, lun: int, start_sector: int, num_sectors: int, out_f, hasher) -> None:
    total_bytes = num_sectors * SECTOR_SIZE
    xml = (
        f'<read SECTOR_SIZE_IN_BYTES="{SECTOR_SIZE}" num_partition_sectors="{num_sectors}" '
        f'physical_partition_number="{lun}" start_sector="{start_sector}" />'
    )
    payload = ('<?xml version="1.0" encoding="UTF-8" ?>\n<data>\n' + xml + "\n</data>\n").encode("utf-8")
    usb.write(payload, timeout_ms=10000, zlp=True)

    # Wait for rawmode="true" ACK
    hdr = ""
    while True:
        chunk = usb.read_nonempty(16384, timeout_ms=5000)
        if chunk is None:
            raise RuntimeError(f"Timeout waiting for rawmode ACK on lun={lun} start={start_sector}")
        txt = chunk.decode("utf-8", errors="replace")
        hdr += txt
        if 'value="NAK"' in txt:
            raise RuntimeError(f"Firehose NAK on read lun={lun}: {hdr}")
        if 'rawmode="true"' in txt or 'value="ACK"' in txt:
            break

    # Receive raw data bytes (skipping 0-byte ZLPs cleanly)
    got = 0
    while got < total_bytes:
        want = min(total_bytes - got, 65536)
        chunk = usb.read_nonempty(want, timeout_ms=10000)
        if chunk is None:
            raise RuntimeError(f"Timeout receiving raw data at {got}/{total_bytes} (lun={lun} start={start_sector})")
        out_f.write(chunk)
        hasher.update(chunk)
        got += len(chunk)

    # Wait for final ACK after raw transfer
    tail = ""
    deadline = time.time() + 10.0
    while time.time() < deadline:
        chunk = usb.read_nonempty(16384, timeout_ms=2000)
        if chunk is None:
            continue
        txt = chunk.decode("utf-8", errors="replace")
        tail += txt
        if 'value="ACK"' in txt:
            return
        if 'value="NAK"' in txt:
            raise RuntimeError(f"Firehose post-read NAK: {tail}")
    raise RuntimeError(f"Timeout waiting for post-read ACK (lun={lun} start={start_sector}): {tail}")


def fh_read_sectors(usb: EdlUsb, lun: int, start_sector: int, num_sectors: int, out_path: Path) -> str:
    h = hashlib.sha256()
    chunk_sectors = 128  # 512 KiB per Firehose <read> (avoids 1 MiB WinUSB ZLP boundary)
    done = 0
    with out_path.open("wb") as f:
        while done < num_sectors:
            step = min(num_sectors - done, chunk_sectors)
            fh_read_chunk(usb, lun, start_sector + done, step, f, h)
            done += step
    return h.hexdigest()


def parse_gpt(gpt_bytes: bytes, strict: bool = True) -> list[tuple[str, int, int]]:
    """Return [(name, first_lba, last_lba)] from UFS 4K GPT dump with CRC32 & overlap checks."""
    import zlib

    if len(gpt_bytes) < 2 * SECTOR_SIZE or gpt_bytes[SECTOR_SIZE:SECTOR_SIZE + 8] != b"EFI PART":
        return []
    hdr = gpt_bytes[SECTOR_SIZE:2 * SECTOR_SIZE]
    hdr_size, hdr_crc = struct.unpack_from("<II", hdr, 12)
    if hdr_size < 92 or hdr_size > SECTOR_SIZE:
        raise RuntimeError(f"Invalid GPT header size: {hdr_size}")
    if strict:
        hdr_check = bytearray(hdr[:hdr_size])
        struct.pack_into("<I", hdr_check, 16, 0)
        calc_hdr_crc = zlib.crc32(bytes(hdr_check)) & 0xFFFFFFFF
        if calc_hdr_crc != hdr_crc:
            raise RuntimeError(f"GPT header CRC32 mismatch: got 0x{calc_hdr_crc:08x}, header 0x{hdr_crc:08x}")
    first_usable, last_usable = struct.unpack_from("<QQ", hdr, 40)
    part_entry_lba, num_entries, entry_size, entries_crc = struct.unpack_from("<QIII", hdr, 72)
    if entry_size < 128 or entry_size > 4096 or (entry_size % 128) != 0:
        raise RuntimeError(f"Invalid GPT entry size: {entry_size}")
    base = part_entry_lba * SECTOR_SIZE
    table_len = num_entries * entry_size
    if base + table_len > len(gpt_bytes):
        raise RuntimeError(
            f"Truncated GPT buffer: need {base + table_len} B for {num_entries}x{entry_size} entries, got {len(gpt_bytes)} B"
        )
    if strict:
        calc_ent_crc = zlib.crc32(gpt_bytes[base:base + table_len]) & 0xFFFFFFFF
        if calc_ent_crc != entries_crc:
            raise RuntimeError(f"GPT entries CRC32 mismatch: got 0x{calc_ent_crc:08x}, header 0x{entries_crc:08x}")
    out: list[tuple[str, int, int]] = []
    seen_names: set[str] = set()
    spans: list[tuple[int, int, str]] = []
    for i in range(num_entries):
        off = base + i * entry_size
        type_guid = gpt_bytes[off:off + 16]
        if type_guid == b"\x00" * 16:
            continue
        first_lba, last_lba = struct.unpack_from("<QQ", gpt_bytes, off + 32)
        if first_lba > last_lba or first_lba < first_usable or last_lba > last_usable:
            raise RuntimeError(
                f"GPT entry #{i} out of usable range [{first_usable}..{last_usable}]: [{first_lba}..{last_lba}]"
            )
        name_raw = gpt_bytes[off + 56:off + 128]
        name = name_raw.decode("utf-16-le", errors="ignore").split("\x00", 1)[0]
        if name:
            if strict and name in seen_names:
                raise RuntimeError(f"Duplicate GPT partition name: {name!r}")
            seen_names.add(name)
            out.append((name, first_lba, last_lba))
            spans.append((first_lba, last_lba, name))
    if strict:
        spans.sort()
        for idx in range(1, len(spans)):
            prev_s, prev_e, prev_n = spans[idx - 1]
            cur_s, cur_e, cur_n = spans[idx]
            if cur_s <= prev_e:
                raise RuntimeError(
                    f"Overlapping GPT partitions: {prev_n}[{prev_s}..{prev_e}] vs {cur_n}[{cur_s}..{cur_e}]"
                )
    return out


def fh_reset(usb: EdlUsb) -> None:
    print("[Firehose] Sending reset to boot back into Android...", flush=True)
    try:
        fh_send_and_ack(usb, '<power DelayInSeconds="0" value="reset" />', timeout_ms=5000)
    except Exception as e:
        print(f"[Firehose] Reset response note (expected if device rebooted immediately): {e}", flush=True)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--manifest", type=Path, required=True, help="Path to qsahara_device_programmer.xml")
    ap.add_argument("--out", type=Path, required=True, help="Backup output directory")
    ap.add_argument("--partitions", nargs="*", default=[
        "xbl_a", "xbl_config_a", "xbl_b", "xbl_config_b",
        "uefi_a", "uefi_b", "abl_a", "abl_b",
        "boot_a", "boot_b", "init_boot_a", "init_boot_b",
        "vendor_boot_a", "vbmeta_a", "vbmeta_system_a",
        "efisp", "uefivarstore", "persist",
        "modemst1", "modemst2", "fsg", "fsc",
    ])
    ap.add_argument("--no-reset", action="store_true")
    ap.add_argument("--firehose-only", action="store_true", help="Skip Sahara when programmer is already running")
    args = ap.parse_args()

    args.out.mkdir(parents=True, exist_ok=True)
    images = load_sahara_manifest(args.manifest)

    usb = EdlUsb(timeout_wait=25.0)
    in_firehose = False
    reset_sent = False
    try:
        if not args.firehose_only:
            sahara_handshake(usb, images)
            # Re-open USB handle after programmer jump (SM8850 may re-enumerate or reset endpoints)
            usb.close()
            time.sleep(2.0)
            usb = EdlUsb(timeout_wait=15.0)
        in_firehose = True
        fh_configure(usb)

        want_set = set(args.partitions)
        found_parts: dict[str, tuple[int, int, int]] = {}
        gpt_dir = args.out / "gpt"
        gpt_dir.mkdir(exist_ok=True)

        for lun in range(6):
            gpt_file = gpt_dir / f"lun{lun}_gpt_6sec.bin"
            try:
                digest = fh_read_sectors(usb, lun, 0, 6, gpt_file)
            except Exception as e:
                print(f"[GPT] LUN {lun}: skipped ({e})", flush=True)
                continue
            parts = parse_gpt(gpt_file.read_bytes())
            print(f"[GPT] LUN {lun}: {len(parts)} partitions (sha256={digest[:12]})", flush=True)
            for name, first_lba, last_lba in parts:
                found_parts[name] = (lun, first_lba, last_lba)

        manifest_lines = []
        for pname in args.partitions:
            if pname not in found_parts:
                print(f"[WARN] Partition not found in GPT: {pname}", flush=True)
                continue
            lun, first_lba, last_lba = found_parts[pname]
            n_sec = last_lba - first_lba + 1
            size_mb = (n_sec * SECTOR_SIZE) / (1024 * 1024)
            out_file = args.out / f"{pname}.img"
            t0 = time.time()
            digest = fh_read_sectors(usb, lun, first_lba, n_sec, out_file)
            dt = time.time() - t0
            print(f"[READ] {pname:18s} lun={lun} lba={first_lba}..{last_lba} ({size_mb:6.2f} MiB) {dt:4.1f}s sha256={digest[:16]}", flush=True)
            manifest_lines.append(f"{digest}  {pname}.img  lun={lun} start={first_lba} count={n_sec}")

        (args.out / "SHA256SUMS.txt").write_text("\n".join(manifest_lines) + "\n", encoding="utf-8")
        print(f"[+] Read-only backup complete: {len(manifest_lines)} partitions saved to {args.out}", flush=True)

        if not args.no_reset:
            fh_reset(usb)
            reset_sent = True
    finally:
        if in_firehose and not reset_sent and not args.no_reset:
            fh_reset(usb)
        usb.close()


if __name__ == "__main__":
    main()
