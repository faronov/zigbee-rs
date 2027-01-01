"""Host tests for tools/package-esp-ota.py. The signature needs imgtool and is
tested only where it is installed (ZRH_REQUIRE_IMGTOOL=1: required)."""

from __future__ import annotations

import contextlib
import hashlib
import importlib.util
import io
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parent.parent
PARTITIONS = ROOT / "products/esp32-zigbee-devkit/partitions"
sys.path.insert(0, str(PARTITIONS))


def load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


tool = load("package_esp_ota", ROOT / "tools/package-esp-ota.py")
fixtures = load("test_esp_app_image_fixtures", PARTITIONS / "test_esp_app_image.py")

TABLE = """\
# name,  type, subtype,   offset,   size
otadata, data, ota,       0x9000,   8K,
ota_0,   app,  ota_0,     0x10000,  0x1C0000,
ota_1,   app,  ota_1,     0x1D0000, 0x1C0000,
zigbee,  data, undefined, 0x390000, 64K,
config,  data, nvs,       0x3A0000, 0x6000,
"""


def rows(change=None) -> str:
    lines = TABLE.splitlines()
    if change:
        index, line = change
        lines[index:index + 1] = [line] if line else []
    return "\n".join(lines)


class PartitionTable(unittest.TestCase):
    def test_slots_of_a_foreign_table(self):
        self.assertEqual(tool.slots(TABLE), ((0x10000, 0x1C0000), (0x1D0000, 0x1C0000)))

    def test_the_devkit_table_is_accepted(self):
        csv = (PARTITIONS / "esp32-4mb-ota.csv").read_text()
        self.assertEqual(tool.slots(csv), ((0x10000, 0x1F0000), (0x200000, 0x1F0000)))

    def test_tables_the_firmware_would_refuse(self):
        for change in (
            (2, None),  # one slot
            (1, "nvs, data, nvs, 0x9000, 0x2000,"),
            (1, "otadata, data, ota, 0x9000, 0x1000,"),
            (2, "ota_0, app, ota_0, 0x11000, 0x1C0000,"),
            (2, "ota_0, app, ota_0, 0x10000, 0x1B0000,"),
            (2, "ota_0, app, ota_0, 0x10000, 0x1D0000,"),
            (2, "ota_0, app, ota_0, , 0x1C0000,"),
            (4, "zigbee, data, nvs, 0x390000, 64K,"),
            (4, "zigbee, data, undefined, 0xB000, 0x1000,"),
            (5, "ota_2, app, ota_2, 0x3A0000, 0x10000,"),
            (5, "again, data, ota, 0x3A0000, 0x2000,"),
            (5, "config, data, nvs, 0x398000, 0x6000,"),
        ):
            with self.subTest(change=change), self.assertRaises(SystemExit):
                tool.slots(rows(change))


class First(unittest.TestCase):
    BOOTLOADER = (ROOT / "esp-ota/bootloader/esp32c6-4mb.bin").read_bytes()

    def merge(self, csv=TABLE, bootloader=None, chip="esp32c6"):
        return tool.first_image(bootloader or self.BOOTLOADER, tool.esp.CHIP_IDS[chip],
                                tool.table(csv), fixtures.application("esp32c6"))

    def test_every_part_is_in_its_place(self):
        merged = self.merge()
        image = fixtures.application("esp32c6")
        self.assertEqual(merged[:len(self.BOOTLOADER)], self.BOOTLOADER)
        self.assertEqual(merged[0x9000:0x10000], b"\xff" * 0x7000)
        self.assertEqual(merged[0x10000:], image)
        rows = merged[0x8000:0x9000]
        self.assertEqual(rows[:16], bytes.fromhex("aa50010000900000002000006f746164"))
        self.assertEqual(rows[5 * 32:5 * 32 + 16], b"\xeb\xeb" + b"\xff" * 14)
        self.assertEqual(rows[5 * 32 + 16:6 * 32], hashlib.md5(rows[:5 * 32]).digest())
        self.assertEqual(rows[6 * 32:], b"\xff" * (0x1000 - 6 * 32))

    def test_the_devkit_table_is_the_one_of_espflash(self):
        rows = tool.table((PARTITIONS / "esp32-4mb-ota.csv").read_text())
        self.assertEqual(hashlib.sha256(tool.table_image(rows)).hexdigest(),
                         "ce9d913ba05598977289391cf77439f55a2d3c3bd65608e7d2d7eb719ce860ee")

    def test_what_is_refused(self):
        damaged = bytes([*self.BOOTLOADER[:-40], self.BOOTLOADER[-40] ^ 1, *self.BOOTLOADER[-39:]])
        for change in (
            {"chip": "esp32h2"},
            {"bootloader": damaged},
            {"csv": rows((5, "config, data, nvs, 0x3FF000, 0x2000,"))},
            {"csv": rows((5, "config, data, 0x99, 0x3A0000, 0x6000,"))},
            {"csv": rows((5, "a-name-too-long-for-it, data, nvs, 0x3A0000, 0x6000,"))},
            {"csv": rows((1, "otadata, data, ota, 0x7000, 8K,"))},
        ):
            with self.subTest(change=str(change)[:60]), self.assertRaises(SystemExit):
                self.merge(**change)

    def test_the_command(self):
        with tempfile.TemporaryDirectory() as name:
            directory = Path(name)
            (directory / "app.bin").write_bytes(fixtures.application("esp32c6"))
            (directory / "partitions.csv").write_text(TABLE)
            argv = ["package-esp-ota.py", "first", str(directory / "app.bin"), "--chip", "esp32c6",
                    "--partitions", str(directory / "partitions.csv"),
                    "--output", str(directory / "first.bin")]
            out = io.StringIO()
            with mock.patch.object(sys, "argv", argv), contextlib.redirect_stdout(out):
                tool.main()
            self.assertIn("espflash write-bin --chip esp32c6 0x0", out.getvalue())
            self.assertNotIn("erases", out.getvalue())
            self.assertEqual((directory / "first.bin").read_bytes(), self.merge())


class Pack(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.dir = Path(directory.name)
        self.image = fixtures.application("esp32c6")
        (self.dir / "app.bin").write_bytes(self.image)
        (self.dir / "partitions.csv").write_text(TABLE)

    def run_tool(self, *extra, version="0x01020003", manufacturer="0x1234", image_type="0x0007",
                 chip="esp32c6", signature=("--unsigned",)):
        argv = ["package-esp-ota.py", "pack", str(self.dir / "app.bin"), "--chip", chip,
                "--partitions", str(self.dir / "partitions.csv"), "--version", version,
                "--manufacturer", manufacturer, "--image-type", image_type,
                "--model", "Bridge", "--maker", "Me", "--output", str(self.dir / "ota"),
                *signature, *extra]
        out = io.StringIO()
        with mock.patch.object(sys, "argv", argv), contextlib.redirect_stdout(out):
            tool.main()
        return out.getvalue()

    def test_the_file_carries_the_products_identity(self):
        out = self.run_tool("--hardware-version", "3")
        self.assertIn("NOT SIGNED", out)
        blob = (self.dir / "ota/1234-0007-01020003.zigbee").read_bytes()
        parsed = tool.esp.parse_container(blob)
        self.assertEqual(parsed["payload"], self.image)
        self.assertEqual((parsed["manufacturer_code"], parsed["image_type"], parsed["file_version"]),
                         (0x1234, 7, 0x01020003))
        self.assertEqual(parsed["minimum_hardware_version"], 3)
        self.assertEqual(parsed["header_string"], "Bridge")

    def test_the_index_lists_every_version(self):
        self.run_tool()
        self.run_tool(version="0x01020004")
        index = json.loads((self.dir / "ota/index.json").read_text())["firmwares"]
        self.assertEqual([entry["file_version"] for entry in index], [0x01020003, 0x01020004])
        self.assertEqual(index[0]["model_names"], ["Bridge"])
        self.assertEqual(index[0]["manufacturer_id"], 0x1234)
        self.assertEqual(index[0]["path"], "1234-0007-01020003.zigbee")

    def test_what_is_refused(self):
        for change in (
            {"chip": "esp32h2"},
            {"manufacturer": "0x6D6B"},  # the code of this repository's images
            {"manufacturer": "0xFFFF"},
            {"image_type": "0xFFC0"},
            {"version": "0xFFFFFFFF"},
        ):
            with self.subTest(change=change), self.assertRaises(SystemExit):
                self.run_tool(**change)
        (self.dir / "app.bin").write_bytes(self.image[:-1] + b"\0")
        with self.assertRaises(SystemExit):
            self.run_tool()
        self.assertFalse((self.dir / "ota").exists())

    def test_a_signature_or_its_absence_has_to_be_asked_for(self):
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            self.run_tool(signature=())

    def test_a_signed_file_and_the_key_for_the_firmware(self):
        try:
            tool.esp.find_imgtool(None)
        except tool.esp.ToolError:
            if os.environ.get("ZRH_REQUIRE_IMGTOOL") == "1":
                raise
            self.skipTest("imgtool is not installed")
        key = self.dir / "key.pem"
        subprocess.run(["openssl", "ecparam", "-name", "prime256v1", "-genkey", "-noout",
                        "-out", str(key)], check=True, capture_output=True)
        out = self.run_tool(signature=("--sign-key", str(key)))
        self.assertNotIn("NOT SIGNED", out)
        self.assertEqual({p.name for p in (self.dir / "ota").iterdir()},
                         {"1234-0007-01020003.zigbee", "index.json"})
        blob = (self.dir / "ota/1234-0007-01020003.zigbee").read_bytes()
        payload = tool.esp.parse_container(blob)["payload"]
        self.assertEqual(tool.esp.envelope_image(payload), self.image)
        self.assertEqual(tool.esp.parse_mcuboot(payload).version, (1, 2, 3, 0))

        out = io.StringIO()
        with mock.patch.object(sys, "argv", ["package-esp-ota.py", "key", str(key)]), \
                contextlib.redirect_stdout(out):
            tool.main()
        self.assertTrue(out.getvalue().startswith("static KEYS: [TrustedKey; 1]"))
        self.assertEqual(out.getvalue().count("0x"), 64)
        self.assertNotIn("PRIVATE", out.getvalue())


if __name__ == "__main__":
    unittest.main()
