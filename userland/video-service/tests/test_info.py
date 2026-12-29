#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
"""Host unit test for BaldurVideoService.bundle Info.plist generated from the VT host contract."""
from __future__ import annotations

from pathlib import Path
import re
import runpy
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
SOURCE = Path(__file__).resolve().parents[1]
BUILDER = runpy.run_path(str(ROOT / "tools/ci_video_service.py"))


class InfoPlistTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        with tempfile.TemporaryDirectory(prefix="baldur-video-service-test-") as work:
            cls.inventory = BUILDER["host_inventory"](Path(work))
        cls.info = BUILDER["build_info_plist"](cls.inventory)
        cls.entries = cls.info["CMClassImplementations"]

    def test_one_entry_per_host_decoder(self) -> None:
        self.assertEqual(len(self.inventory), 4)
        ids = [e["CMClassImplementationID"] for e in self.entries]
        self.assertEqual(ids, ["org.unixnu.baldur.video.service." + c for c in ("avc", "hevc", "vp9", "av1")])
        for entry, host in zip(self.entries, self.inventory):
            self.assertEqual(entry["CMMatchingInfo"]["VTCodecType"], host["Entry"]["VTCodecType"])
            self.assertEqual(entry["CMMatchingInfo"]["VTDecoderCapabilities"], host["Entry"]["VTDecoderCapabilities"])

    def test_in_process_clients_keep_host_decoder(self) -> None:
        for entry, host in zip(self.entries, self.inventory):
            self.assertEqual(entry["CMMatchingInfo"]["VTRating"], 300)
            self.assertLess(entry["CMMatchingInfo"]["VTRating"], host["Entry"]["VTRating"])

    def test_sandbox_decode_service_may_select_it(self) -> None:
        for entry in self.entries:
            self.assertNotIn("VTAllowSandboxedDecode", entry["CMMatchingInfo"])
            self.assertNotIn("CMDependencies", entry)
            self.assertIs(entry["CMMatchingInfo"]["VTIsHardwareAccelerated"], True)

    def test_bundle_version_keys_present(self) -> None:
        self.assertEqual(self.info["CFBundleVersion"], "1")
        self.assertEqual(self.info["CFBundleShortVersionString"], "1.0")

    def test_factory_is_defined(self) -> None:
        source = (SOURCE / "BaldurVideoService.cpp").read_text(encoding="utf-8")
        body = source[source.index('extern "C" {'):]
        self.assertIn("#pragma GCC visibility push(default)", body)
        for entry in self.entries:
            self.assertRegex(body, r"\nOSStatus " + re.escape(entry["CMFactoryFunction"]) + r"\(")


if __name__ == "__main__":
    unittest.main()
