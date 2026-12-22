#!/usr/bin/env python3
"""ZRHP NCP release images for nRF52840 boards (examples/nrf52840-ncp).

    nrf_release.py package --board dk --elf ELF --stem STEM --out DIR [--expect-version V]

Writes, from the linked ELF (its loadable segments at their load
addresses, `.data` included):

* every board but `gtw360-mcuboot`: `STEM.hex` (Intel HEX of the application alone; J-Link,
  nrfjprog, probe-rs for the DK; OpenOCD and an ST-Link for the GTW360; on
  a board with a bootloader see below);
* `gtw360-mcuboot`: `STEM.bin`, an MCUboot image for the bootloader of
  devbis/nrf-ncp release 2.9.2-20251110, uploaded over the gateway's UART
  (`mcuboot_image.py`: header, SHA-256, and a signature with MCUboot's public
  development key, the one that bootloader accepts; integrity, not
  authenticity). The written file is parsed and verified again. That
  bootloader is not part of a release;
* `mdk-dongle`, `promicro`: `STEM.uf2` (UF2, family 0xADA52840, 256-byte
  payloads; copy it to the bootloader's drive);
* `pca10059`, `mdk-dongle-open`: `STEM.zip`, an nRF5 SDK DFU package for
  the open USB bootloader (the PCA10059's stock one, Makerdiary's Open
  Bootloader on the MDK dongle; `nrfutil dfu usb-serial -pkg STEM.zip -p PORT`):
  the application binary from 0x1000 and an unsigned init packet
  (`dfu-cc.proto`: hardware version 52, no SoftDevice required, SHA-256 in
  the bootloader's byte order, boot validation by generated CRC);
* `pca10059`, `mdk-dongle-open`: `STEM-probe.hex`, for a debug probe. The
  open bootloader (nRF5 SDK 15.2) starts the application only if its
  settings page (0xFF000) marks bank 0 valid with the application's size
  and CRC-32, which a DFU writes but a probe does not: `STEM.hex` alone,
  programmed with a probe, leaves the board in the bootloader. This file is
  `STEM.hex` with the gaps filled (0xFF) plus a version 1 settings page and
  its backup in the MBR parameter page (0xFE000), byte for byte what
  `nrfutil settings generate --family NRF52840 --application STEM.hex
  --application-version V --bootloader-version 0 --bl-settings-version 1`
  writes (V: the version word of the DFU init packet).

and appends the image's description to `DIR/nrf.json` (the `nrf_images`
list of the release manifest, `esp_release.py manifest --nrf DIR`). The
image identity record (`ZRHPNRF1`: version, build ID, board) is read from
the image and checked against `--board` and `--expect-version`; every byte
must lie in the board's application window (products/nrf52840-ncp
`layout.rs`), never in the NV journals or the kept bootloader regions.

A board without a hardware run carries `"status": "untested"` in its
entry (`BOARDS[...]["status"]`), and the release notes say so.

The web flasher installs ESP images only and ignores `nrf_images`.
"""

from __future__ import annotations

import argparse
import hashlib
import io
import json
import re
import struct
import sys
import zipfile
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import mcuboot_image  # noqa: E402

FAMILY_NRF52840 = 0xADA52840
UF2_MAGIC_START0 = 0x0A324655
UF2_MAGIC_START1 = 0x9E5D5157
UF2_MAGIC_END = 0x0AB16F30
UF2_FLAG_FAMILY = 0x0000_2000
UF2_PAYLOAD = 256
IMAGE_INFO_MAGIC = b"ZRHPNRF1"
DFU_HW_VERSION = 52
# nRF5 SDK 12.0..15.2 bootloader settings, version 1 (`nrf_dfu_settings_t`
# up to `init_command`); nRF52840 addresses. The SDK >= 15.1 bootloader keeps
# a backup copy in the MBR parameter page below it.
BL_SETTINGS = 0xFF000
BL_SETTINGS_BACKUP = 0xFE000
BL_SETTINGS_V1_SIZE = 0x5C
NRF_DFU_BANK_VALID_APP = 0x01

# Board ID -> description. `window`: the application window
# (products/nrf52840-ncp/src/layout.rs); `nv`: the journals above it.
BOARDS = {
    "dk": {
        "title": "Nordic nRF52840 DK (PCA10056): ZRHP NCP on the J-Link VCOM",
        "window": (0x00000, 0xD8000), "nv": (0xD8000, 0x100000),
        "transport": "UART on the J-Link OB virtual COM port, 1 000 000 baud 8N1, no flow control",
        "bootloader": None, "formats": ["hex"],
        "install": "J-Link (nrfjprog --program FILE.hex --sectorerase --verify --reset, or J-Flash / "
                   "probe-rs download --chip nRF52840_xxAA). Keeps 0xD8000..0x100000 (the network) unless erased.",
    },
    "dk-usb": {
        "title": "Nordic nRF52840 DK (PCA10056): ZRHP NCP on the nRF USB port",
        "window": (0x00000, 0xD8000), "nv": (0xD8000, 0x100000),
        "transport": "USB CDC-ACM on the DK's \"nRF USB\" connector",
        "bootloader": None, "formats": ["hex"],
        "install": "J-Link as for the VCOM image; the host then uses the nRF USB port.",
    },
    "gtw360": {
        "title": "Geniatech GTW360 gateway (nRF52840 + AT2401C on an i.MX6ULL): ZRHP NCP",
        "window": (0x00000, 0xD8000), "nv": (0xD8000, 0x100000),
        "transport": "UART to the gateway's i.MX6ULL, 115 200 baud 8N1, no flow control",
        "bootloader": None, "formats": ["hex"],
        "status": "untested",
        "install": "SWD with an ST-Link (SWD, SWC, GND) and OpenOCD: back up the present firmware, then "
                   "nrf5 mass_erase (required once: it removes an MCUboot) and flash write_image FILE.hex. "
                   "Step by step, and the way back: "
                   "https://faronov.github.io/zigbee-rs/platform-guides/gtw360.html",
    },
    "gtw360-mcuboot": {
        "title": "Geniatech GTW360 gateway behind devbis/nrf-ncp's MCUboot (2.9.2-20251110): ZRHP NCP",
        "window": (0x0C200, 0x7EE00), "nv": (0xCD000, 0xF5000),
        "transport": "UART to the gateway's i.MX6ULL, 115 200 baud 8N1, no flow control",
        "bootloader": "MCUboot of devbis/nrf-ncp release 2.9.2-20251110 (0x0..0xC000), not included; "
                      "no other build of it",
        "formats": ["mcuboot"],
        "status": "untested",
        "install": "From the gateway's shell with mcumgr-client over the radio's UART at 1 000 000 baud, no SWD, "
                   "if that bootloader is on the chip. Signed with MCUboot's public development key: "
                   "integrity, not authenticity. Step by step: "
                   "https://faronov.github.io/zigbee-rs/platform-guides/gtw360.html",
    },
    "pca10059": {
        "title": "Nordic nRF52840 Dongle (PCA10059): ZRHP NCP",
        "window": (0x01000, 0xB8000), "nv": (0xB8000, 0xE0000),
        "transport": "USB CDC-ACM",
        "bootloader": "nRF5 SDK open USB bootloader (stock, 0xE0000)", "formats": ["hex", "zip", "probe-hex"],
        "install": "Press the side RESET button (red LED pulses), then "
                   "nrfutil dfu usb-serial -pkg FILE.zip -p PORT (nRF Connect Programmer also takes the zip). "
                   "With a debug probe on the SWD pads: program FILE-probe.hex (nrfjprog --program "
                   "FILE-probe.hex --sectorerase --verify --reset), not FILE.hex, which the bootloader "
                   "would not start.",
    },
    "mdk-dongle": {
        "title": "Makerdiary nRF52840 MDK USB Dongle: ZRHP NCP",
        "window": (0x01000, 0xCC000), "nv": (0xCC000, 0xF4000),
        "transport": "USB CDC-ACM",
        "bootloader": "UF2 bootloader (0xF4000)", "formats": ["hex", "uf2"],
        "install": "Hold the button while plugging in: a USB drive with INFO_UF2.TXT appears "
                   "(UF2 bootloader). Copy FILE.uf2 to it. If a serial port \"Open DFU Bootloader\" "
                   "(USB 1915:521F) appears instead, the dongle has the Open Bootloader: use the "
                   "mdk-dongle-open image.",
    },
    "mdk-dongle-open": {
        "title": "Makerdiary nRF52840 MDK USB Dongle with the Open Bootloader: ZRHP NCP",
        "window": (0x01000, 0xB8000), "nv": (0xB8000, 0xE0000),
        "transport": "USB CDC-ACM",
        "bootloader": "Makerdiary Open Bootloader (nRF5 SDK open USB bootloader, 0xE0000)",
        "formats": ["hex", "zip", "probe-hex"],
        "install": "Hold the button while plugging in: the red LED breathes and a serial port "
                   "\"Open DFU Bootloader\" (USB 1915:521F) appears. Then "
                   "nrfutil dfu usb-serial -pkg FILE.zip -p PORT. If a USB drive with INFO_UF2.TXT "
                   "appears instead, the dongle has the UF2 bootloader: use the mdk-dongle image. "
                   "With a debug probe: program FILE-probe.hex, not FILE.hex, which the bootloader "
                   "would not start.",
    },
    "promicro": {
        "title": "nRF52840 ProMicro / nice!nano / SuperMini (Adafruit UF2 + S140): ZRHP NCP",
        "window": (0x26000, 0xC8000), "nv": (0xC8000, 0xF0000),
        "transport": "USB CDC-ACM",
        "bootloader": "Adafruit nRF52 UF2 bootloader with S140 v6 (0xF4000, SoftDevice below 0x26000)",
        "formats": ["hex", "uf2"],
        "install": "Double-tap RESET (UF2 drive appears). Check INFO_UF2.TXT on the UF2 drive first: "
                   "SoftDevice S140 6.x only, not 7.x. Then copy FILE.uf2 to it.",
    },
}


class ReleaseError(Exception):
    pass


# ── ELF ──────────────────────────────────────────────────────────────

def load_segments(elf: bytes) -> dict[int, int]:
    """Bytes of every loadable segment at its load (physical) address."""
    if elf[:6] != b"\x7fELF\x01\x01":
        raise ReleaseError("not a 32-bit little-endian ELF")
    phoff, = struct.unpack_from("<I", elf, 28)
    phentsize, phnum = struct.unpack_from("<HH", elf, 42)
    memory: dict[int, int] = {}
    for index in range(phnum):
        p_type, p_offset, _, p_paddr, p_filesz, _ = struct.unpack_from(
            "<IIIIII", elf, phoff + index * phentsize)
        if p_type != 1 or p_filesz == 0:
            continue
        for i, byte in enumerate(elf[p_offset:p_offset + p_filesz]):
            memory[p_paddr + i] = byte
    if not memory:
        raise ReleaseError("ELF has no loadable bytes")
    return memory


def image_info(memory: dict[int, int]) -> dict:
    """The `ZRHPNRF1` identity record (products/nrf52840-ncp `ImageInfo`)."""
    start, end = min(memory), max(memory) + 1
    flat = bytes(memory.get(a, 0xFF) for a in range(start, end))
    at = flat.find(IMAGE_INFO_MAGIC)
    if at < 0 or flat.find(IMAGE_INFO_MAGIC, at + 1) >= 0:
        raise ReleaseError("expected exactly one ZRHPNRF1 image identity record")
    record = flat[at:at + 56]
    return {
        "build_id": record[8:16].hex(),
        "version": record[16:40].split(b"\0")[0].decode(),
        "board": record[40:56].split(b"\0")[0].decode(),
    }


# ── Output formats ───────────────────────────────────────────────────

def intel_hex(memory: dict[int, int], line: int = 16) -> str:
    out = []
    upper = None
    addresses = sorted(memory)
    i = 0
    while i < len(addresses):
        start = addresses[i]
        run = [memory[start]]
        while (i + len(run) < len(addresses) and addresses[i + len(run)] == start + len(run)
               and len(run) < line and (start + len(run)) % line != 0):
            run.append(memory[start + len(run)])
        if start >> 16 != upper:
            upper = start >> 16
            out.append(_hex_record(0, 4, struct.pack(">H", upper)))
        out.append(_hex_record(start & 0xFFFF, 0, bytes(run)))
        i += len(run)
    out.append(":00000001FF")
    return "\n".join(out) + "\n"


def _hex_record(address: int, kind: int, data: bytes) -> str:
    body = bytes([len(data)]) + struct.pack(">H", address) + bytes([kind]) + data
    return ":" + (body + bytes([(-sum(body)) & 0xFF])).hex().upper()


def parse_intel_hex(text: str) -> dict[int, int]:
    memory: dict[int, int] = {}
    base = 0
    for line in text.splitlines():
        record = bytes.fromhex(line.strip()[1:])
        if sum(record) & 0xFF:
            raise ReleaseError("Intel HEX checksum error")
        count, address, kind = record[0], struct.unpack_from(">H", record, 1)[0], record[3]
        data = record[4:4 + count]
        if kind == 0:
            for i, byte in enumerate(data):
                memory[base + address + i] = byte
        elif kind == 2:
            base = struct.unpack(">H", data)[0] << 4
        elif kind == 4:
            base = struct.unpack(">H", data)[0] << 16
        elif kind == 1:
            break
    return memory


def uf2(memory: dict[int, int], family: int = FAMILY_NRF52840) -> bytes:
    """UF2 blocks of 256 bytes for every 256-byte page with data (gaps 0xFF)."""
    pages = sorted({a - a % UF2_PAYLOAD for a in memory})
    blocks = []
    for number, page in enumerate(pages):
        payload = bytes(memory.get(page + i, 0xFF) for i in range(UF2_PAYLOAD))
        header = struct.pack("<IIIIIIII", UF2_MAGIC_START0, UF2_MAGIC_START1, UF2_FLAG_FAMILY,
                             page, UF2_PAYLOAD, number, len(pages), family)
        block = header + payload + bytes(476 - UF2_PAYLOAD) + struct.pack("<I", UF2_MAGIC_END)
        assert len(block) == 512
        blocks.append(block)
    return b"".join(blocks)


def parse_uf2(data: bytes) -> tuple[int, dict[int, int]]:
    memory: dict[int, int] = {}
    family = None
    if len(data) % 512:
        raise ReleaseError("UF2 size is not a multiple of 512")
    for offset in range(0, len(data), 512):
        m0, m1, flags, address, size, number, total, fam = struct.unpack_from("<IIIIIIII", data, offset)
        end, = struct.unpack_from("<I", data, offset + 508)
        if (m0, m1, end) != (UF2_MAGIC_START0, UF2_MAGIC_START1, UF2_MAGIC_END):
            raise ReleaseError(f"UF2 block {offset // 512}: bad magic")
        if number != offset // 512 or total != len(data) // 512 or not flags & UF2_FLAG_FAMILY:
            raise ReleaseError(f"UF2 block {offset // 512}: bad numbering or flags")
        family = fam if family is None else family
        for i in range(size):
            memory[address + i] = data[offset + 32 + i]
    return family, memory


def _varint(value: int) -> bytes:
    out = bytearray()
    while True:
        byte = value & 0x7F
        value >>= 7
        out.append(byte | (0x80 if value else 0))
        if not value:
            return bytes(out)


def _field(number: int, wire: int, payload: bytes | int) -> bytes:
    key = _varint(number << 3 | wire)
    if wire == 0:
        return key + _varint(payload)
    return key + _varint(len(payload)) + payload


def dfu_init_packet(app: bytes, fw_version: int, hw_version: int = DFU_HW_VERSION) -> bytes:
    """Unsigned `dfu.Packet{command: Command{op_code: INIT, init: ...}}`
    (nRF5 SDK `dfu-cc.proto`) for an application without SoftDevice."""
    sha = hashlib.sha256(app).digest()[::-1]  # the bootloader compares little-endian
    hash_msg = _field(1, 0, 3) + _field(2, 2, sha)  # SHA256
    boot_validation = _field(1, 0, 1) + _field(2, 2, b"")  # VALIDATE_GENERATED_CRC
    init = (_field(1, 0, fw_version) + _field(2, 0, hw_version)
            + _field(3, 2, _varint(0x00))  # sd_req [0x00]: no SoftDevice
            + _field(4, 0, 0)  # APPLICATION
            + _field(7, 0, len(app)) + _field(8, 2, hash_msg)
            + _field(9, 0, 0) + _field(10, 2, boot_validation))
    command = _field(1, 0, 1) + _field(2, 2, init)  # op_code INIT
    return _field(1, 2, command)


def parse_protobuf(data: bytes) -> list[tuple[int, int, bytes | int]]:
    """(field, wire type, value) of one message level (tests and checks)."""
    out = []
    i = 0
    while i < len(data):
        key, i = _read_varint(data, i)
        number, wire = key >> 3, key & 7
        if wire == 0:
            value, i = _read_varint(data, i)
        elif wire == 2:
            length, i = _read_varint(data, i)
            value, i = data[i:i + length], i + length
        else:
            raise ReleaseError(f"protobuf wire type {wire} not used here")
        out.append((number, wire, value))
    return out


def _read_varint(data: bytes, i: int) -> tuple[int, int]:
    value = shift = 0
    while True:
        byte = data[i]
        i += 1
        value |= (byte & 0x7F) << shift
        shift += 7
        if not byte & 0x80:
            return value, i


def dfu_zip(app: bytes, stem: str, fw_version: int) -> bytes:
    manifest = {"manifest": {"application": {"bin_file": f"{stem}.bin", "dat_file": f"{stem}.dat"}}}
    buffer = io.BytesIO()
    with zipfile.ZipFile(buffer, "w", zipfile.ZIP_DEFLATED) as archive:
        for name, data in ((f"{stem}.bin", app), (f"{stem}.dat", dfu_init_packet(app, fw_version)),
                           ("manifest.json", json.dumps(manifest, indent=4).encode())):
            info = zipfile.ZipInfo(name, date_time=(1980, 1, 1, 0, 0, 0))
            info.compress_type = zipfile.ZIP_DEFLATED
            info.external_attr = 0o644 << 16
            archive.writestr(info, data)
    return buffer.getvalue()


def bootloader_settings_v1(app: bytes, app_version: int, bootloader_version: int = 0) -> bytes:
    """A version 1 settings page (its first `BL_SETTINGS_V1_SIZE` bytes) that
    marks `app`, programmed from 0x1000, as the valid bank 0 application.

    Layout and CRC as nrfutil `settings generate --bl-settings-version 1`:
    settings version, application and bootloader versions, single bank,
    bank 0 = (size, CRC-32 of the image, valid application), no SoftDevice,
    and a CRC-32 of bytes 4..0x5C (the bootloader's `settings_crc_get`) in
    the first word."""
    page = bytearray(BL_SETTINGS_V1_SIZE)
    struct.pack_into("<IIIIIIII", page, 4,
                     1,                               # settings_version
                     app_version, bootloader_version,
                     0, 0,                            # bank_layout, bank_current
                     len(app), zlib.crc32(app),       # bank_0.image_size, .image_crc
                     NRF_DFU_BANK_VALID_APP)          # bank_0.bank_code
    struct.pack_into("<I", page, 0, zlib.crc32(bytes(page[4:])))
    return bytes(page)


def version_word(version: str) -> int:
    m = re.match(r"(\d+)\.(\d+)\.(\d+)", version)
    if m is None:
        raise ReleaseError(f"version {version!r} is not MAJOR.MINOR.PATCH")
    major, minor, patch = (int(x) for x in m.groups())
    return major << 16 | minor << 8 | patch


def file_entry(path: Path) -> dict:
    data = path.read_bytes()
    return {"name": path.name, "size": len(data), "sha256": hashlib.sha256(data).hexdigest()}


# ── Commands ─────────────────────────────────────────────────────────

def package(board: str, elf: Path, stem: str, out: Path, expect_version: str | None) -> dict:
    if board not in BOARDS:
        raise ReleaseError(f"unknown board {board!r}")
    spec = BOARDS[board]
    memory = load_segments(elf.read_bytes())
    start, end = spec["window"]
    low, high = min(memory), max(memory) + 1
    if low < start or high > end:
        raise ReleaseError(f"{board}: image 0x{low:05X}..0x{high:05X} leaves the application "
                           f"window 0x{start:05X}..0x{end:05X}")
    if low != start:
        raise ReleaseError(f"{board}: image starts at 0x{low:05X}, not at the vector table 0x{start:05X}")
    info = image_info(memory)
    if info["board"] != board:
        raise ReleaseError(f"image was built for board {info['board']!r}, not {board!r}")
    if expect_version and info["version"] != expect_version:
        raise ReleaseError(f"image version {info['version']} != release {expect_version}")
    out.mkdir(parents=True, exist_ok=True)
    files = {}
    if "hex" in spec["formats"]:
        hex_path = out / f"{stem}.hex"
        hex_path.write_text(intel_hex(memory))
        files["hex"] = file_entry(hex_path)
    if "uf2" in spec["formats"]:
        uf2_path = out / f"{stem}.uf2"
        uf2_path.write_bytes(uf2(memory))
        files["uf2"] = file_entry(uf2_path)
    app = bytes(memory.get(a, 0xFF) for a in range(low, high))
    if "mcuboot" in spec["formats"]:
        bin_path = out / f"{stem}.bin"
        word = version_word(info["version"])
        bin_path.write_bytes(mcuboot_image.build(app, (word >> 16, word >> 8 & 0xFF, word & 0xFF)))
        try:
            mcuboot_image.verify(bin_path.read_bytes())
        except mcuboot_image.McubootError as error:
            raise ReleaseError(f"{board}: {error}") from error
        files["mcuboot"] = file_entry(bin_path)
    if "zip" in spec["formats"]:
        zip_path = out / f"{stem}.zip"
        zip_path.write_bytes(dfu_zip(app, stem, version_word(info["version"])))
        files["dfu_zip"] = file_entry(zip_path)
    if "probe-hex" in spec["formats"]:
        if spec["nv"][1] > BL_SETTINGS_BACKUP:
            raise ReleaseError(f"{board}: the NV journals reach the bootloader settings")
        settings = bootloader_settings_v1(app, version_word(info["version"]))
        probe = {low + i: byte for i, byte in enumerate(app)}
        for base in (BL_SETTINGS_BACKUP, BL_SETTINGS):
            probe.update({base + i: byte for i, byte in enumerate(settings)})
        probe_path = out / f"{stem}-probe.hex"
        probe_path.write_text(intel_hex(probe))
        files["probe_hex"] = file_entry(probe_path)
    entry = {
        "id": f"nrf52840-{board}-ncp",
        "board": board,
        "title": spec["title"],
        "chip_family": "nRF52840",
        "transport": spec["transport"],
        "bootloader": spec["bootloader"],
        "install": spec["install"],
        "app_version": info["version"],
        "build_id": info["build_id"],
        "program": [{"start": f"0x{low:08x}", "end": f"0x{high:08x}"}],
        "nv": {"start": f"0x{spec['nv'][0]:08x}", "end": f"0x{spec['nv'][1]:08x}"},
        "files": files,
    }
    if "status" in spec:
        entry["status"] = spec["status"]
    listing = out / "nrf.json"
    entries = json.loads(listing.read_text()) if listing.exists() else []
    entries = [e for e in entries if e["id"] != entry["id"]] + [entry]
    listing.write_text(json.dumps(entries, indent=2) + "\n")
    return entry


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    p = sub.add_parser("package")
    p.add_argument("--board", required=True, choices=sorted(BOARDS))
    p.add_argument("--elf", required=True, type=Path)
    p.add_argument("--stem", required=True)
    p.add_argument("--out", required=True, type=Path)
    p.add_argument("--expect-version")
    args = parser.parse_args()
    try:
        entry = package(args.board, args.elf, args.stem, args.out, args.expect_version)
        print(json.dumps(entry))
    except (ReleaseError, OSError) as error:
        sys.exit(f"nrf_release: {error}")


if __name__ == "__main__":
    main()
