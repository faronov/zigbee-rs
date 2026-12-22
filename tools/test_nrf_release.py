"""nRF52840 NCP release packaging (tools/ncp-release/nrf_release.py):
ELF load image, Intel HEX, UF2, the nRF5 SDK DFU package and the board
windows."""

import hashlib
import importlib.util
import io
import json
from pathlib import Path
import struct
import tempfile
import unittest
import zipfile
import zlib

ROOT = Path(__file__).resolve().parent.parent
spec = importlib.util.spec_from_file_location("nrf_release", ROOT / "tools/ncp-release/nrf_release.py")
NRF = importlib.util.module_from_spec(spec)
spec.loader.exec_module(NRF)


def image_info(version="0.1.6-rc.1", board="dk", build_id=bytes(range(8))):
    def pad(text, n):
        return text.encode() + bytes(n - len(text))
    return b"ZRHPNRF1" + build_id + pad(version, 24) + pad(board, 16)


def elf(segments):
    """A minimal 32-bit little-endian ARM ELF with one PT_LOAD per
    (load address, bytes) and a zero-size .bss-like segment."""
    phoff, phentsize = 52, 32
    phnum = len(segments) + 1
    data_offset = phoff + phnum * phentsize
    header = struct.pack("<16sHHIIIIIHHHHHH", b"\x7fELF\x01\x01\x01" + bytes(9), 2, 40, 1, 0x101,
                         phoff, 0, 0x5000_0400, 52, phentsize, phnum, 40, 0, 0)
    phdrs, blobs, offset = b"", b"", data_offset
    for address, blob in segments:
        phdrs += struct.pack("<IIIIIIII", 1, offset, address, address, len(blob), len(blob), 5, 4)
        blobs += blob
        offset += len(blob)
    phdrs += struct.pack("<IIIIIIII", 1, offset, 0x2000_0000, 0x2000_0000, 0, 0x100, 6, 4)
    return header + phdrs + blobs


def firmware(start, board="dk", version="0.1.6-rc.1", size=1000, data_at=None):
    body = bytearray(struct.pack("<64I", 0x2004_0000, start + 0x101, *[0] * 62))
    body += bytes((i * 7) & 0xFF for i in range(size))
    body += image_info(version, board)
    segments = [(start, bytes(body))]
    # `.data` loaded right after `.text`/`.rodata`, as cortex-m-rt links it.
    segments.append((data_at or start + len(body), b"\x11\x22\x33\x44" * 4))
    return elf(segments)


class FormatTest(unittest.TestCase):
    def test_intel_hex_round_trip_across_64k(self):
        memory = {0xFFF8 + i: i for i in range(24)}
        memory.update({0x2_0000 + i: 0xA0 + i for i in range(3)})
        text = NRF.intel_hex(memory)
        self.assertEqual(NRF.parse_intel_hex(text), memory)
        self.assertTrue(text.endswith(":00000001FF\n"))
        self.assertIn(":020000040001F9", text)

    def test_intel_hex_segment_records(self):
        # llvm-objcopy writes type-02 (segment) records.
        text = ":020000021000EC\n:0100000042BD\n:00000001FF\n"
        self.assertEqual(NRF.parse_intel_hex(text), {0x10000: 0x42})

    def test_uf2_blocks(self):
        memory = {0x26000 + i: i & 0xFF for i in range(300)}
        memory[0x27010] = 0x5A
        data = NRF.uf2(memory)
        self.assertEqual(len(data), 3 * 512)
        family, back = NRF.parse_uf2(data)
        self.assertEqual(family, 0xADA52840)
        for address, byte in memory.items():
            self.assertEqual(back[address], byte)
        # Gaps inside a payload are erased flash.
        self.assertEqual(back[0x26000 + 300], 0xFF)
        addresses = [struct.unpack_from("<I", data, o + 12)[0] for o in range(0, len(data), 512)]
        self.assertEqual(addresses, [0x26000, 0x26100, 0x27000])

    def test_dfu_init_packet_fields(self):
        app = bytes(range(256)) * 5
        packet = NRF.parse_protobuf(NRF.dfu_init_packet(app, 0x000106))
        self.assertEqual([f for f, _, _ in packet], [1])  # Packet.command only: unsigned
        command = dict((f, v) for f, _, v in NRF.parse_protobuf(packet[0][2]))
        self.assertEqual(command[1], 1)  # OpCode INIT
        init = NRF.parse_protobuf(command[2])
        fields = {f: v for f, _, v in init}
        self.assertEqual(fields[1], 0x000106)  # fw_version
        self.assertEqual(fields[2], 52)  # hw_version
        self.assertEqual(fields[3], b"\x00")  # sd_req [0x00], packed
        self.assertEqual(fields[4], 0)  # APPLICATION
        self.assertEqual(fields[7], len(app))
        hash_msg = dict((f, v) for f, _, v in NRF.parse_protobuf(fields[8]))
        self.assertEqual(hash_msg[1], 3)  # SHA256
        self.assertEqual(hash_msg[2], hashlib.sha256(app).digest()[::-1])
        validation = dict((f, v) for f, _, v in NRF.parse_protobuf(fields[10]))
        self.assertEqual(validation[1], 1)  # VALIDATE_GENERATED_CRC

    def test_dfu_zip_is_reproducible_and_complete(self):
        app = b"\xAA" * 4100
        first, second = NRF.dfu_zip(app, "x", 0x106), NRF.dfu_zip(app, "x", 0x106)
        self.assertEqual(first, second)
        with zipfile.ZipFile(io.BytesIO(first)) as archive:
            self.assertEqual(sorted(archive.namelist()), ["manifest.json", "x.bin", "x.dat"])
            manifest = json.loads(archive.read("manifest.json"))
            self.assertEqual(manifest["manifest"]["application"], {"bin_file": "x.bin", "dat_file": "x.dat"})
            self.assertEqual(archive.read("x.bin"), app)

    def test_bootloader_settings_v1_match_nrfutil(self):
        # nrfutil `settings generate --family NRF52840 --application APP.hex
        # --application-version 0x106 --bootloader-version 0
        # --bl-settings-version 1` (pc-nrfutil `bl_dfu_sett.py`) for this
        # application at 0x1000: the same 92 bytes at 0xFF000 and 0xFE000.
        app = bytes(range(256)) * 5
        expected = bytes.fromhex(
            "499160b6010000000601000000000000000000000000000000050000246d7a1e01000000"
            + "00" * 56)
        settings = NRF.bootloader_settings_v1(app, 0x000106)
        self.assertEqual(settings, expected)
        # As the bootloader checks it: CRC-32 of bytes 4..0x5C, bank 0 valid
        # with the image's size and CRC-32.
        crc, version, _, _, _, _, size, image_crc, bank_code = struct.unpack_from("<9I", settings)
        self.assertEqual(crc, zlib.crc32(settings[4:0x5C]))
        self.assertEqual((version, size, image_crc, bank_code), (1, len(app), zlib.crc32(app), 1))

    def test_version_word(self):
        self.assertEqual(NRF.version_word("0.1.6-rc.1"), 0x000106)
        self.assertEqual(NRF.version_word("1.2.3"), 0x010203)


class PackageTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def package(self, board, image, expect="0.1.6-rc.1"):
        path = self.dir / f"{board}.elf"
        path.write_bytes(image)
        return NRF.package(board, path, f"zrhp-ncp-nrf52840-{board}", self.dir / "out", expect)

    def test_every_board_packages_its_formats(self):
        starts = {"dk": 0, "dk-usb": 0, "gtw360": 0, "gtw360-mcuboot": 0xC200,
                  "pca10059": 0x1000, "mdk-dongle": 0x1000, "mdk-dongle-open": 0x1000, "promicro": 0x26000}
        formats = {"dk": {"hex"}, "dk-usb": {"hex"}, "gtw360": {"hex"},
                   "gtw360-mcuboot": {"mcuboot"},
                   "pca10059": {"hex", "dfu_zip", "probe_hex"},
                   "mdk-dongle": {"hex", "uf2"}, "mdk-dongle-open": {"hex", "dfu_zip", "probe_hex"},
                   "promicro": {"hex", "uf2"}}
        for board, start in starts.items():
            with self.subTest(board):
                entry = self.package(board, firmware(start, board))
                self.assertEqual(set(entry["files"]), formats[board])
                self.assertEqual(entry["program"][0]["start"], f"0x{start:08x}")
                self.assertEqual((entry["app_version"], entry["build_id"]), ("0.1.6-rc.1", "0001020304050607"))
                if "mcuboot" in entry["files"]:
                    continue  # McubootTest
                hex_memory = NRF.parse_intel_hex((self.dir / "out" / entry["files"]["hex"]["name"]).read_text())
                self.assertEqual(min(hex_memory), start)
                # `.data`'s load image is part of every format.
                self.assertIn(b"\x11\x22\x33\x44", bytes(hex_memory[a] for a in sorted(hex_memory)))
                if "uf2" in entry["files"]:
                    _, uf2_memory = NRF.parse_uf2((self.dir / "out" / entry["files"]["uf2"]["name"]).read_bytes())
                    for address, byte in hex_memory.items():
                        self.assertEqual(uf2_memory[address], byte)
                if "dfu_zip" in entry["files"]:
                    with zipfile.ZipFile(self.dir / "out" / entry["files"]["dfu_zip"]["name"]) as archive:
                        app = archive.read(f"zrhp-ncp-nrf52840-{board}.bin")
                    self.assertEqual(app[:8], struct.pack("<II", 0x2004_0000, start + 0x101))
                if "probe_hex" in entry["files"]:
                    probe = NRF.parse_intel_hex((self.dir / "out" / entry["files"]["probe_hex"]["name"]).read_text())
                    # The DFU package's application, then the settings page
                    # and its backup; nothing in the NV journals or the
                    # bootloader.
                    self.assertEqual(bytes(probe[a] for a in range(start, start + len(app))), app)
                    pages = {a & ~0xFFF for a in probe if a >= start + len(app)}
                    self.assertEqual(pages, {0xFE000, 0xFF000})
                    settings = bytes(probe[0xFF000 + i] for i in range(0x5C))
                    self.assertEqual(settings, bytes(probe[0xFE000 + i] for i in range(0x5C)))
                    self.assertEqual(settings, NRF.bootloader_settings_v1(app, 0x000106))
                    self.assertEqual(len(probe), len(app) + 2 * 0x5C)
        listed = json.loads((self.dir / "out" / "nrf.json").read_text())
        self.assertEqual([e["board"] for e in listed], list(starts))

    def test_images_that_reach_kept_regions_or_mismatch_are_refused(self):
        cases = [
            ("pca10059", firmware(0x0000, "pca10059")),  # over the MBR
            ("dk", firmware(0, "dk", data_at=0xD8000)),  # into the NV journals
            ("gtw360", firmware(0, "dk")),  # the DK image: other UART pins, DC/DC on
            ("gtw360-mcuboot", firmware(0xC200, "gtw360-mcuboot", data_at=0x7EE00)),  # over the TLVs
            ("gtw360-mcuboot", firmware(0, "gtw360")),  # the SWD image
            ("gtw360", firmware(0x1000, "gtw360")),  # nothing would start it
            ("promicro", firmware(0x1000, "promicro")),  # over the S140
            ("mdk-dongle", firmware(0x1000, "dk")),  # another board's image
            # The UF2 image's journals (0xCC000..) overlap the Open Bootloader's
            # application window end: an Open Bootloader image may not reach them.
            ("mdk-dongle-open", firmware(0x1000, "mdk-dongle-open", data_at=0xB8000)),
            ("mdk-dongle-open", firmware(0x1000, "mdk-dongle")),  # the UF2 variant's image
            ("dk", firmware(0, "dk", version="0.1.5")),  # another version
        ]
        for board, image in cases:
            with self.subTest(board), self.assertRaises(NRF.ReleaseError):
                self.package(board, image)

    def test_a_board_without_a_hardware_run_says_so(self):
        self.assertEqual(self.package("gtw360", firmware(0, "gtw360"))["status"], "untested")
        self.assertNotIn("status", self.package("dk", firmware(0, "dk")))

    def test_the_promicro_install_names_the_softdevice_it_needs(self):
        self.assertIn("Check INFO_UF2.TXT on the UF2 drive first: SoftDevice S140 6.x only, not 7.x.",
                      self.package("promicro", firmware(0x26000, "promicro"))["install"])

    def test_one_identity_record(self):
        image = firmware(0, "dk") + image_info()
        twice = elf([(0, image_info() + b"\x00" * 8 + image_info())])
        with self.assertRaises(NRF.ReleaseError):
            self.package("dk", twice)
        self.package("dk", image)


class McubootTest(unittest.TestCase):
    """The GTW360 image for devbis/nrf-ncp's MCUboot (mcuboot_image.py)."""

    MCU = NRF.mcuboot_image

    def app(self, start=0xC200, size=4000):
        vectors = [0x2004_0000] + [start + 0x101 + 4 * i for i in range(63)]
        return struct.pack("<64I", *vectors) + bytes(i & 0xFF for i in range(size))

    def test_deterministic_signature_rfc6979(self):
        key = 0xC9AFA9D845BA75166B5C215767B1D6934E50C3DB36E89B127B8A622B120F6721
        digest = hashlib.sha256(b"sample").digest()
        r, s = self.MCU.sign(key, digest)
        self.assertEqual(r, 0xEFD48B2AACB6A8FD1140DD9CD45E81D69D2C877B56AAF991C34D0EA84EAF3716)
        self.assertEqual(s, 0xF7CB1C942D657C41D436C7A1B6E29F65F3E900DBB9AFF4064DC4AB2F843ACDA8)
        public = self.MCU.public_key(key)
        self.assertTrue(self.MCU.verify_signature(public, digest, r, s))
        self.assertFalse(self.MCU.verify_signature(public, hashlib.sha256(b"test").digest(), r, s))

    def test_image_round_trip(self):
        app = self.app()
        image = self.MCU.build(app, (0, 1, 11))
        self.assertEqual(image, self.MCU.build(app, (0, 1, 11)))
        self.assertEqual(image[0x200:0x200 + len(app)], app)
        described = self.MCU.verify(image)
        self.assertEqual((described["version"], described["reset"]), ("0.1.11+0", "0x0000c300"))
        # The TLV order and types of imgtool and of devbis's own images.
        tlvs = image[0x200 + len(app):]
        self.assertEqual(struct.unpack_from("<HH", tlvs), (0x6907, len(tlvs)))
        self.assertEqual((tlvs[4], tlvs[40], tlvs[76]), (0x10, 0x01, 0x22))

    def test_what_the_bootloader_would_refuse_or_not_survive(self):
        good = self.MCU.build(self.app(), (1, 0, 0))
        flipped = bytearray(good)
        flipped[0x300] ^= 1
        signature = bytearray(good)
        signature[-1] ^= 1
        over = self.app(size=self.MCU.MAX_SIGNED_IMAGE - 0x200 - 256)
        cases = {
            "SHA-256": bytes(flipped),
            "signature|DER": bytes(signature),
            "does not hold": self.MCU.build(self.app(), (1, 0, 0), key=12345),
            "TLV area": good + b"\xff" * 16,
            "truncated": good[:0x400],
            "magic": bytes(32) + good[32:],
            "not linked for this slot": self.MCU.build(self.app(start=0), (1, 0, 0)),
            "exceed the slot": self.MCU.build(over, (1, 0, 0)),
        }
        for message, image in cases.items():
            with self.subTest(message), self.assertRaisesRegex(self.MCU.McubootError, message):
                self.MCU.verify(image)


if __name__ == "__main__":
    unittest.main()
