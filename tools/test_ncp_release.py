"""Release tooling of the ZRHP NCP (tools/ncp-release/esp_release.py):
version sources, Gecko bootloader images and the release manifest."""

import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest import mock
import zlib


ROOT = Path(__file__).resolve().parent.parent


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, ROOT / path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


REL = load("esp_release", "tools/ncp-release/esp_release.py")
SITE = load("flasher_site", "tools/flasher_site.py")
NRF = load("nrf_release", "tools/ncp-release/nrf_release.py")

APP_START = 0x0800_6000
NV_WINDOW = (0x0815_8000, 0x0818_0000)


def record(tag, body):
    return struct.pack("<II", tag, len(body)) + body


def gbl(*records, version=REL.GBL_VERSION, gbl_type=0, pad=True):
    """A plain GBL v3 file: header, `records`, END with its CRC, padded to a
    multiple of four bytes as tools/efr32-gbl and Commander do."""
    data = record(REL.GBL_TAG_HEADER, struct.pack("<II", version, gbl_type)) + b"".join(records)
    data += struct.pack("<II", REL.GBL_TAG_END, 4)
    data += struct.pack("<I", zlib.crc32(data))
    if pad:
        data += b"\xff" * (-len(data) % 4)
    return data


def application(version_word=0x0001_0300):
    # ApplicationData_t: type, version, capabilities, productId[16].
    return record(REL.GBL_TAG_APPLICATION, struct.pack("<III", 1 << 6, version_word, 0) + bytes(16))


def zrhp(fw="0.1.3", build_id=bytes(range(8))):
    text = fw.encode()
    return record(REL.GBL_TAG_METADATA, b"ZRHP" + bytes([1]) + build_id + bytes([len(text)]) + text)


def prog(start, data, tag=REL.GBL_TAG_ERASEPROG):
    return record(tag, struct.pack("<I", start) + data)


def app_gbl(fw="0.1.3", version_word=0x0001_0300, start=APP_START):
    return gbl(application(version_word), zrhp(fw), prog(start, b"\x00\x10\x00\x20" * 16))


def clear_gbl():
    return gbl(prog(NV_WINDOW[0], b"\xff" * (NV_WINDOW[1] - NV_WINDOW[0])))


def gecko_args(path, out, kind, expect="0.1.3", ident=None):
    return argparse.Namespace(
        gbl=str(path), id=ident or f"efr32mg24-{kind}", title=f"MG24 {kind}", kind=kind,
        chip_family="EFR32MG24", install="Gecko bootloader (XMODEM)", out=str(out),
        expect_version=expect)


class GblTest(unittest.TestCase):
    def test_application_gbl(self):
        data = app_gbl()
        unpadded = gbl(application(), zrhp(), prog(APP_START, b"\x00\x10\x00\x20" * 16), pad=False)
        # The ZRHP record's length makes the file need padding.
        self.assertNotEqual(len(unpadded) % 4, 0)
        self.assertEqual(data, unpadded + b"\xff" * (len(data) - len(unpadded)))
        self.assertEqual(len(data) % 4, 0)
        info = REL.read_gbl(data)
        self.assertEqual(info["application"]["version"], 0x0001_0300)
        self.assertEqual(info["zrhp"], {"build_id": "0001020304050607", "fw_version": "0.1.3"})
        self.assertEqual(info["programs"], [(APP_START, APP_START + 64)])
        self.assertEqual(REL.gecko_version(0x0001_0300), "0.1.3")

    def test_maintenance_gbl(self):
        info = REL.read_gbl(clear_gbl())
        self.assertIsNone(info["application"])
        self.assertIsNone(info["zrhp"])
        self.assertEqual(info["programs"], [NV_WINDOW])

    def test_damaged_or_foreign_files_are_refused(self):
        good = bytearray(app_gbl())
        cases = {
            "crc": bytes(good[:40]) + bytes([good[40] ^ 1]) + bytes(good[41:]),
            "truncated": bytes(good[:-20]),
            "trailing data": bytes(good) + b"\xff" * 4,
            "non-0xff padding": gbl(application(), zrhp(), pad=False) + b"\x00",
            "version 2 header": gbl(application(), version=0x0200_0000),
            "encrypted": gbl(application(), gbl_type=1),
            "signature record": gbl(application(), record(0xF70A0AF7, bytes(64))),
            "bootloader record": gbl(record(0xF50909F5, bytes(16))),
        }
        for name, data in cases.items():
            with self.subTest(name), self.assertRaises(REL.ReleaseError):
                REL.read_gbl(data)


class GeckoTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def write(self, name, data):
        path = self.dir / name
        path.write_bytes(data)
        return path

    def test_describes_the_ncp_and_the_nv_clear_image(self):
        out = self.dir / "gecko"
        ncp = self.write("efr32mg24-ncp-sonoff-dongle-m.gbl", app_gbl())
        clear = self.write("efr32mg24-nv-clear.gbl", clear_gbl())
        with mock.patch("builtins.print"):
            REL.cmd_gecko(gecko_args(ncp, out, "application", ident="sonoff-dongle-max-ncp"))
            REL.cmd_gecko(gecko_args(clear, out, "maintenance", ident="efr32mg24-nv-clear"))
            # Describing an image again replaces its entry.
            REL.cmd_gecko(gecko_args(clear, out, "maintenance", ident="efr32mg24-nv-clear"))
        entries = json.loads((out / "gecko.json").read_text())
        self.assertEqual([e["id"] for e in entries], ["sonoff-dongle-max-ncp", "efr32mg24-nv-clear"])
        app, nv = entries
        self.assertEqual(app["app_version"], "0.1.3")
        self.assertEqual(app["gecko_version"], "0.1.3")
        self.assertEqual(app["build_id"], "0001020304050607")
        self.assertEqual(app["program"], [{"start": "0x08006000", "end": "0x08006040"}])
        self.assertEqual(app["file"]["sha256"], hashlib.sha256(ncp.read_bytes()).hexdigest())
        self.assertNotIn("app_version", nv)
        self.assertEqual(nv["program"], [{"start": "0x08158000", "end": "0x08180000"}])
        self.assertEqual((out / clear.name).read_bytes(), clear.read_bytes())

    def test_refuses_what_the_release_must_not_carry(self):
        out = self.dir / "gecko"
        cases = [
            ("other version", app_gbl(fw="0.1.2", version_word=0x0001_0200), "application"),
            ("ZRHP and Gecko versions differ", app_gbl(fw="0.1.3", version_word=0x0001_0200), "application"),
            ("no ZRHP record", gbl(application(), prog(APP_START, bytes(8))), "application"),
            ("no application record", clear_gbl(), "application"),
            ("maintenance with an app", app_gbl(), "maintenance"),
            ("writes the bootloader", app_gbl(start=0x0800_0000), "application"),
            ("unknown kind", app_gbl(), "bootloader"),
        ]
        for name, data, kind in cases:
            with self.subTest(name), self.assertRaises(REL.ReleaseError):
                REL.cmd_gecko(gecko_args(self.write("image.gbl", data), out, kind))
        self.assertFalse((out / "gecko.json").exists())

    def test_pre_release(self):
        """The Gecko word has no room for `-rc.1` (gecko.rs drops it); the
        ZRHP record carries the full version."""
        out = self.dir / "gecko"
        rc = self.write("rc.gbl", app_gbl(fw="0.2.0-rc.1", version_word=0x0002_0000))
        with mock.patch("builtins.print"):
            REL.cmd_gecko(gecko_args(rc, out, "application", expect="0.2.0-rc.1"))
        entry = json.loads((out / "gecko.json").read_text())[0]
        self.assertEqual((entry["app_version"], entry["gecko_version"]), ("0.2.0-rc.1", "0.2.0"))
        cases = [
            ("final image for an rc tag", app_gbl(fw="0.2.0", version_word=0x0002_0000)),
            ("other rc", app_gbl(fw="0.2.0-rc.2", version_word=0x0002_0000)),
            ("Gecko word of another release", app_gbl(fw="0.2.0-rc.1", version_word=0x0001_0900)),
        ]
        for name, data in cases:
            with self.subTest(name), self.assertRaises(REL.ReleaseError):
                REL.cmd_gecko(gecko_args(self.write("image.gbl", data), out, "application",
                                         expect="0.2.0-rc.1"))
        # Without a release to compare with, the two records must still agree.
        with self.assertRaises(REL.ReleaseError):
            REL.cmd_gecko(gecko_args(self.write("image.gbl", app_gbl(fw="0.2.0-rc.1", version_word=0x0001_0900)),
                                     out, "application", expect=None))

    def test_core_version(self):
        self.assertEqual(REL.core_version("0.2.0-rc.1"), "0.2.0")
        self.assertEqual(REL.core_version("1.2.3+build.5"), "1.2.3")
        self.assertEqual(REL.core_version("0.1.3"), "0.1.3")
        for bad in ("0.2", "v0.2.0", "0.2.0rc1", ""):
            with self.subTest(bad), self.assertRaises(REL.ReleaseError):
                REL.core_version(bad)


P7_FLASH = 0xB0000
P7_CCFG = P7_FLASH - 88


def ccfg_words(bl_config=0xC5FE_0FC5, image_valid=0, protect=0xFFFF_FFFF):
    """The RF-BM-2652P4I / ZBDongle-P CCFG with optional damage."""
    words = [0x0180_0000, 0xFFC0_0010, 0x0058_FFFD, 0xF1BB_FFFF] + [0xFFFF_FFFF] * 8
    words += [bl_config, 0xFFFF_FFFF, 0xFFFF_FF00, 0xFFC5_C500, 0xFF00_0000, image_valid]
    words += [protect, 0xFFFF_FFFF, 0xFFFF_FFFF, 0xFFFF_FFFF]
    return struct.pack("<22I", *words)


def elf32(segments):
    """A minimal little-endian ELF32 with one PT_LOAD per `(paddr, bytes)`."""
    header_size, ph_size = 52, 32
    offset = header_size + ph_size * len(segments)
    headers, bodies = b"", b""
    for paddr, body in segments:
        headers += struct.pack("<IIIIIIII", 1, offset + len(bodies), paddr, paddr,
                               len(body), len(body), 5, 4)
        bodies += body
    ident = b"\x7fELF" + bytes([1, 1, 1]) + bytes(9)
    header = ident + struct.pack("<HHIIIIIHHHHHH", 2, 40, 1, 0, header_size, 0, 0,
                                 header_size, ph_size, len(segments), 40, 0, 0)
    return header + headers + bodies


def p7_elf(version="0.1.6", ccfg=None, extra=()):
    app = b"\x00\x40\x02\x20" + b"\x11" * 60 + f"zigbee-rs {version}".encode()
    return elf32([(0, app), (0x2000_0000, b"\x22" * 16), *extra,
                  (P7_CCFG, ccfg if ccfg is not None else ccfg_words())])


def ti_args(elf, out, version="0.1.6", ident="cc2652p7-rf-bm-2652p4i-ncp"):
    return argparse.Namespace(
        elf=str(elf), id=ident, title="RF-BM-2652P4I", stem=f"zrhp-ncp-{ident}-{version}",
        chip_family="CC2652P7", flash_size=P7_FLASH, application_end=0x86000, backdoor_dio=15,
        install="TI ROM bootloader", out=str(out), expect_version=version)


def parse_ihex(text):
    memory, upper = {}, 0
    for line in text.split():
        body = bytes.fromhex(line[1:])
        assert sum(body) & 0xFF == 0, line
        length, address, kind, data = body[0], (body[1] << 8) | body[2], body[3], body[4:-1]
        assert len(data) == length
        if kind == 4:
            upper = struct.unpack(">H", data)[0] << 16
        elif kind == 0:
            for i, byte in enumerate(data):
                memory[upper + address + i] = byte
    return memory


class TiImageTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def describe(self, elf_bytes, **kwargs):
        elf = self.dir / "cc26x2-ncp"
        elf.write_bytes(elf_bytes)
        out = self.dir / "ti"
        with mock.patch("builtins.print"):
            REL.cmd_ti(ti_args(elf, out, **kwargs))
        return out, json.loads((out / "ti.json").read_text())

    def test_hex_and_full_image_carry_the_application_and_the_ccfg(self):
        out, entries = self.describe(p7_elf())
        (entry,) = entries
        self.assertEqual(entry["ccfg"]["bl_config"], "0xC5FE0FC5")
        self.assertEqual((entry["ccfg"]["backdoor_dio"], entry["ccfg"]["backdoor_active_low"]), (15, True))
        image = (out / entry["files"]["bin"]["name"]).read_bytes()
        self.assertEqual(len(image), P7_FLASH)
        self.assertEqual(image[P7_CCFG:], ccfg_words())
        self.assertEqual(image[:4], b"\x00\x40\x02\x20")
        self.assertEqual(set(image[0x100:P7_CCFG]), {0xFF}, "NV windows erased")
        memory = parse_ihex((out / entry["files"]["hex"]["name"]).read_text())
        self.assertEqual(max(memory), P7_FLASH - 1)
        self.assertTrue(all(image[a] == v for a, v in memory.items()))
        self.assertNotIn(0x2000_0000, memory, "RAM segments are not flashed")
        self.assertEqual(entry["files"]["bin"]["offset"], 0)
        self.assertEqual(entry["files"]["bin"]["sha256"], hashlib.sha256(image).hexdigest())

    def test_a_ccfg_that_would_lock_the_bootloader_is_refused(self):
        for name, ccfg in [
            ("bootloader disabled", ccfg_words(bl_config=0x00FF_FFFF)),
            ("backdoor disabled", ccfg_words(bl_config=0xC5FE_0F00)),
            ("other backdoor pin", ccfg_words(bl_config=0xC5FE_0DC5)),
            ("backdoor active high", ccfg_words(bl_config=0xC5FF_0FC5)),
            ("image not valid at 0", ccfg_words(image_valid=0x1000)),
            ("write protection", ccfg_words(protect=0xFFFF_FFFE)),
        ]:
            with self.subTest(name), self.assertRaises(REL.ReleaseError):
                self.describe(p7_elf(ccfg=ccfg))
        with self.assertRaises(REL.ReleaseError):
            self.describe(elf32([(0, b"\x00" * 64)]))  # no CCFG
        self.assertFalse((self.dir / "ti" / "ti.json").exists())

    def test_application_inside_the_nv_windows_or_a_wrong_version_is_refused(self):
        with self.assertRaises(REL.ReleaseError):
            self.describe(p7_elf(extra=[(0x86000, b"\x33" * 16)]))
        with self.assertRaises(REL.ReleaseError):
            self.describe(p7_elf(version="0.1.5"))

    def test_ti_images_are_release_assets_but_not_boards(self):
        out, _ = self.describe(p7_elf())
        esp = ManifestTest.esp_board(self, "0.1.6")
        args = argparse.Namespace(
            dirs=[str(esp)], gecko=None, ti=[str(out)], out=str(self.dir / "dist"),
            tag="ncp-v0.1.6", version="0.1.6", commit="c" * 40, repository="faronov/zigbee-rs",
            date="2026-11-30T00:00:00Z", toolchain=None)
        with mock.patch("builtins.print"):
            REL.cmd_manifest(args)
        manifest = json.loads((self.dir / "dist/release-manifest.json").read_text())
        self.assertEqual([b["id"] for b in manifest["boards"]], ["esp32h2-devkit-ncp"])
        (ti,) = manifest["ti_images"]
        for item in ti["files"].values():
            self.assertTrue((self.dir / "dist" / item["name"]).exists())
        self.assertIn(ti["files"]["bin"]["name"], (self.dir / "dist/SHA256SUMS").read_text())
        # A TI image of another version (no ESP board in the way).
        args.dirs, args.version, args.tag = [], "0.1.7", "ncp-v0.1.7"
        with self.assertRaises(REL.ReleaseError) as refused:
            REL.cmd_manifest(args)
        self.assertIn("cc2652p7-rf-bm-2652p4i-ncp", str(refused.exception))


class ManifestTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def esp_board(self, version):
        """A board directory as `assemble` leaves it (unsigned)."""
        directory = self.dir / "esp"
        directory.mkdir()
        parts = {"merged": 0, "bootloader": 0, "partition_table": 0x8000, "otadata": 0xD000, "app": 0x20000}
        files = {}
        for role, offset in parts.items():
            path = directory / f"zrhp-ncp-{version}-h2-{role}.bin"
            path.write_bytes(role.encode() * 16)
            files[role] = REL.file_entry(path, offset)
        entry = {"id": "esp32h2-devkit-ncp", "title": "ESP32-H2 DevKit", "chip_family": "ESP32-H2",
                 "flash_size": "4MB", "layout": "esp32h2-ncp-4mb", "app_version": version,
                 "files": files, "flash": ["bootloader", "partition_table", "otadata", "app"],
                 "fw_update": None}
        (directory / "board.json").write_text(json.dumps(entry))
        return directory

    def gecko_dir(self, fw="0.1.3", word=0x0001_0300):
        out = self.dir / "gecko"
        ncp = self.dir / "efr32mg24-ncp-sonoff-dongle-m.gbl"
        ncp.write_bytes(app_gbl(fw=fw, version_word=word))
        clear = self.dir / "efr32mg24-nv-clear.gbl"
        clear.write_bytes(clear_gbl())
        with mock.patch("builtins.print"):
            REL.cmd_gecko(gecko_args(ncp, out, "application", expect=None, ident="sonoff-dongle-max-ncp"))
            REL.cmd_gecko(gecko_args(clear, out, "maintenance", expect=None, ident="efr32mg24-nv-clear"))
        return out

    def nrf_dir(self, version="0.1.3"):
        """A directory as `nrf_release.py package` leaves it (PCA10059)."""
        out = self.dir / "nrf"
        out.mkdir()
        stem = f"zrhp-ncp-nrf52840-pca10059-{version}"
        files = {}
        for role, suffix in (("hex", "hex"), ("dfu_zip", "zip")):
            path = out / f"{stem}.{suffix}"
            path.write_bytes(role.encode() * 8)
            files[role] = NRF.file_entry(path)
        entry = {"id": "nrf52840-pca10059-ncp", "board": "pca10059", "chip_family": "nRF52840",
                 "app_version": version, "build_id": "00" * 8, "files": files}
        (out / "nrf.json").write_text(json.dumps([entry]))
        return out

    def manifest(self, dirs, gecko, version="0.1.3", nrf=None):
        args = argparse.Namespace(
            dirs=[str(d) for d in dirs], gecko=[str(g) for g in gecko] if gecko else None,
            nrf=[str(n) for n in nrf] if nrf else None,
            out=str(self.dir / "dist"), tag=f"ncp-v{version}", version=version, commit="c" * 40,
            repository="faronov/zigbee-rs", date="2026-11-30T00:00:00Z", toolchain=None)
        with mock.patch("builtins.print"):
            REL.cmd_manifest(args)
        return json.loads((self.dir / "dist/release-manifest.json").read_text())

    def test_gecko_images_are_assets_but_not_boards(self):
        manifest = self.manifest([self.esp_board("0.1.3")], [self.gecko_dir()])
        self.assertEqual([b["id"] for b in manifest["boards"]], ["esp32h2-devkit-ncp"])
        self.assertFalse(manifest["boards"][0]["fw_update"]["signed"])
        self.assertEqual([g["id"] for g in manifest["gecko_images"]],
                         ["sonoff-dongle-max-ncp", "efr32mg24-nv-clear"])
        # The web flasher accepts the manifest and only sees the ESP board.
        SITE.validate_manifest(manifest, "ncp-v0.1.3")
        dist = self.dir / "dist"
        sums = dict(reversed(line.split("  ")) for line in (dist / "SHA256SUMS").read_text().splitlines())
        for name in ("efr32mg24-ncp-sonoff-dongle-m.gbl", "efr32mg24-nv-clear.gbl", "release-manifest.json"):
            self.assertEqual(sums[name], hashlib.sha256((dist / name).read_bytes()).hexdigest())
        for g in manifest["gecko_images"]:
            self.assertEqual(sums[g["file"]["name"]], g["file"]["sha256"])

    def test_without_gecko_images_the_manifest_is_unchanged(self):
        manifest = self.manifest([self.esp_board("0.1.3")], None)
        self.assertNotIn("gecko_images", manifest)
        self.assertNotIn("nrf_images", manifest)

    def test_nrf_images_are_assets_but_not_boards(self):
        manifest = self.manifest([self.esp_board("0.1.3")], None, nrf=[self.nrf_dir()])
        self.assertEqual([b["id"] for b in manifest["boards"]], ["esp32h2-devkit-ncp"])
        self.assertEqual([n["id"] for n in manifest["nrf_images"]], ["nrf52840-pca10059-ncp"])
        SITE.validate_manifest(manifest, "ncp-v0.1.3")
        dist = self.dir / "dist"
        sums = dict(reversed(line.split("  ")) for line in (dist / "SHA256SUMS").read_text().splitlines())
        for item in manifest["nrf_images"][0]["files"].values():
            self.assertEqual(sums[item["name"]], item["sha256"])

    def test_nrf_image_of_another_version_is_refused(self):
        with self.assertRaises(REL.ReleaseError):
            self.manifest([self.esp_board("0.1.3")], None, nrf=[self.nrf_dir("0.1.2")])

    def test_nrf_image_changed_after_packaging_is_refused(self):
        nrf = self.nrf_dir()
        (nrf / "zrhp-ncp-nrf52840-pca10059-0.1.3.zip").write_bytes(b"other")
        with self.assertRaises(REL.ReleaseError):
            self.manifest([self.esp_board("0.1.3")], None, nrf=[nrf])

    def test_gecko_image_of_another_version_is_refused(self):
        with self.assertRaises(REL.ReleaseError):
            self.manifest([self.esp_board("0.1.3")], [self.gecko_dir(fw="0.1.2", word=0x0001_0200)])

    def test_pre_release_manifest(self):
        manifest = self.manifest([self.esp_board("0.2.0-rc.1")],
                                 [self.gecko_dir(fw="0.2.0-rc.1", word=0x0002_0000)], version="0.2.0-rc.1")
        self.assertTrue(manifest["prerelease"])
        self.assertEqual(manifest["channel"], "prerelease")
        self.assertEqual([REL.channel(v) for v in ("0.2.0", "0.2.0-rc.1", "0.2.0-dev.3")], ["stable", "prerelease", "dev"])
        app = manifest["gecko_images"][0]
        self.assertEqual((app["app_version"], app["gecko_version"]), ("0.2.0-rc.1", "0.2.0"))
        SITE.validate_manifest(manifest, "ncp-v0.2.0-rc.1")

    def test_gecko_image_of_another_pre_release_is_refused(self):
        with self.assertRaises(REL.ReleaseError):
            self.manifest([self.esp_board("0.2.0-rc.2")],
                          [self.gecko_dir(fw="0.2.0-rc.1", word=0x0002_0000)], version="0.2.0-rc.2")

    def test_gecko_image_changed_after_description_is_refused(self):
        gecko = self.gecko_dir()
        (gecko / "efr32mg24-nv-clear.gbl").write_bytes(clear_gbl() + b"\xff\xff\xff\xff")
        with self.assertRaises(REL.ReleaseError):
            self.manifest([self.esp_board("0.1.3")], [gecko])


class LayoutTest(unittest.TestCase):
    """Each ESP board's image is assembled with its own partition table: the
    ZBBridge-PR2's H2 (2 MB) gets the 2 MB layout, the others the 4 MB one."""

    def test_boards_get_their_layout(self):
        for spec in REL.BOARDS:
            name, csv, size = REL.board_layout(spec)
            parts = REL.read_partitions(csv)
            end = max(off + length for off, length in parts.values())
            self.assertEqual(end, int(size.removesuffix("MB")) * 1024 * 1024, spec["name"])
        pr2 = REL.board("h2-pr2")
        self.assertEqual(REL.board_layout(pr2)[0], "esp32h2-ncp-2mb")
        self.assertIs(pr2["web_install"], False)
        # Its own RTS/CTS lines (zbbridge-pr2), never the Thread BR board's R19/R20.
        self.assertIn("zbbridge-pr2", pr2["features"].split(","))
        self.assertNotIn("rtscts-reserved-lines", pr2["features"])
        self.assertEqual(REL.board_layout(REL.board("h2-br"))[0], "esp32h2-ncp-4mb")

    def test_the_thread_br_h2_has_a_2mb_image_in_one_group(self):
        # The board ships with a 2 MB (-H2S) or 4 MB (-H4S) H2: the same pins and link, two layouts, one entry
        # of the web flasher (the image picked from the detected flash).
        br, br2 = REL.board("h2-br"), REL.board("h2-br-2mb")
        self.assertEqual(REL.board_layout(br2)[0], "esp32h2-ncp-2mb")
        self.assertEqual(br2["features"], br["features"] + ",flash-2mb")
        self.assertEqual((br2["wiring"], br2["chip"]), (br["wiring"], br["chip"]))
        self.assertEqual(REL.group_fields(br), {"size_group": "thread-br-h2-ncp"})
        self.assertEqual(REL.group_fields(br2), {"size_group": "thread-br-h2-ncp"})
        self.assertEqual(REL.group_fields(REL.board("h2-pr2")), {})
        self.assertEqual(REL.install_fields(br2), {"host_install": "zigbee-rs-hub"})

    def test_a_size_group_needs_boards_of_different_sizes(self):
        lone = {**REL.board("h2-usj"), "size_group": "lone"}
        with mock.patch.object(REL, "BOARDS", REL.BOARDS + [lone]), self.assertRaisesRegex(REL.ReleaseError, "size group"):
            REL.group_fields(lone)
        twin = {**REL.board("h2-br"), "name": "h2-br-twin", "id": "twin"}
        with mock.patch.object(REL, "BOARDS", REL.BOARDS + [twin]), self.assertRaisesRegex(REL.ReleaseError, "size group"):
            REL.group_fields(twin)

    def test_a_layout_must_match_the_flash_feature(self):
        br = REL.board("h2-br")
        with self.assertRaises(REL.ReleaseError):
            REL.board_layout({**br, "layout": "esp32h2-ncp-2mb"})
        with self.assertRaises(REL.ReleaseError):
            REL.board_layout({**br, "features": br["features"] + ",flash-2mb"})
        with self.assertRaises(REL.ReleaseError):
            REL.board_layout({**br, "layout": "esp32h2-ncp-8mb"})

    def test_the_app_must_keep_text_on_its_own_mmu_page(self):
        fixtures = load("esp_app_image_tests", "products/esp32-zigbee-devkit/partitions/test_esp_app_image.py")
        parts = REL.read_partitions(REL.board_layout(REL.board("h2-br"))[1])
        # The fixture's descriptor and code segments share one 64 KiB page.
        with self.assertRaisesRegex(REL.ReleaseError, "share the MMU page at 0x42000000"):
            REL.check_app_layout(fixtures.application("esp32h2"), "esp32h2", parts)
        with self.assertRaisesRegex(REL.ReleaseError, "ChipMismatch"):
            REL.check_app_layout(fixtures.application("esp32c6"), "esp32h2", parts)

    def test_uart_boards_state_their_wiring(self):
        # `wiring`: the NCP's host UART on its own chip (UART instance, TX, RX and, when wired, RTS/CTS GPIOs).
        # boards/esp-thread-br-h2's test checks the values against its constants; zigbee-rs-hub checks its board
        # definitions against this file (decision Q8 of its RFC 0001).
        for spec in REL.BOARDS:
            with self.subTest(board=spec["name"]):
                uart = "transport-uart" in spec["features"].split(",")
                self.assertEqual("wiring" in spec, uart)
                if not uart:
                    continue
                w = spec["wiring"]
                self.assertLessEqual({"uart", "tx", "rx"}, set(w))
                self.assertLessEqual(set(w), {"uart", "tx", "rx", "rts", "cts"})
                self.assertEqual("rts" in w, "cts" in w)
                self.assertTrue(all(type(v) is int and v >= 0 for v in w.values()))
                pins = [w[k] for k in ("tx", "rx", "rts", "cts") if k in w]
                self.assertEqual(len(pins), len(set(pins)))

    def test_boards_the_hub_installs_say_so(self):
        # zigbee-rs-hub downloads these from the flasher's site (which then keeps a copy of the app); the PR2's H2
        # has no USB port, so the web flasher lists it with its steps only.
        self.assertEqual(REL.install_fields(REL.board("h2-pr2")), {
            "web_install": False, "install_steps": [REL.board("h2-pr2")["connect"]], "host_install": "zigbee-rs-hub"})
        self.assertEqual(REL.install_fields(REL.board("h2-br")), {"host_install": "zigbee-rs-hub"})
        self.assertEqual(REL.install_fields(REL.board("h2-usj")), {})
        with self.assertRaisesRegex(REL.ReleaseError, "unknown host_install"):
            REL.install_fields({**REL.board("h2-br"), "host_install": "other-hub"})


class VersionsTest(unittest.TestCase):
    def test_the_tree_has_one_ncp_version(self):
        versions = set(REL.ncp_versions().values())
        self.assertEqual(len(versions), 1, REL.ncp_versions())

    def tree(self, root, version, mismatch=None):
        for directory, package, locks in REL.NCP_VERSION_SOURCES:
            manifest = root / directory / "Cargo.toml"
            manifest.parent.mkdir(parents=True, exist_ok=True)
            v = "9.9.9" if mismatch == f"{directory}/Cargo.toml" else version
            manifest.write_text(f'[package]\nname = "{package}"\nversion = "{v}"\n\n[dependencies]\nversion = "1"\n')
        locks = {}
        for _, package, files in REL.NCP_VERSION_SOURCES:
            for lock in files:
                locks.setdefault(lock, []).append(package)
        for lock, packages in locks.items():
            path = root / lock
            path.parent.mkdir(parents=True, exist_ok=True)
            body = "".join(f'[[package]]\nname = "{p}"\nversion = "{"9.9.9" if mismatch == lock else version}"\n\n'
                           for p in packages)
            path.write_text("version = 4\n\n" + body)

    def run_versions(self, root, expect=None):
        with mock.patch.object(REL, "ROOT", root), mock.patch("builtins.print") as out:
            REL.cmd_versions(argparse.Namespace(expect=expect))
        return out.call_args.args[0]

    def test_versions_must_agree(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self.tree(root, "0.1.3")
            self.assertEqual(self.run_versions(root), "0.1.3")
            self.assertEqual(self.run_versions(root, "0.1.3"), "0.1.3")
            with self.assertRaises(REL.ReleaseError):
                self.run_versions(root, "0.1.4")
        for source in ("products/efr32mg24/Cargo.toml", "examples/efr32mg24-router/Cargo.lock"):
            with self.subTest(source), tempfile.TemporaryDirectory() as tmp:
                root = Path(tmp)
                self.tree(root, "0.1.3", mismatch=source)
                with self.assertRaises(REL.ReleaseError):
                    self.run_versions(root)


if __name__ == "__main__":
    unittest.main()
