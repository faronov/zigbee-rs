#!/usr/bin/env python3
"""Zigbee updates for an ESP32-C6/H2/C5/S31 product of your own.

    tools/package-esp-ota.py key KEY.pem
    tools/package-esp-ota.py first APP.bin --chip esp32c6 --partitions partitions.csv \\
        --output first.bin
    tools/package-esp-ota.py pack APP.bin --chip esp32c6 --partitions partitions.csv \\
        --version 0x01020003 --manufacturer 0x1234 --image-type 0x0001 \\
        --model "Garage bridge" --sign-key KEY.pem --output ota/

`key` prints the public half of a P-256 key as the Rust constant the firmware
trusts. Make the key with

    openssl ecparam -name prime256v1 -genkey -noout -out KEY.pem

and keep it outside the repository. A device takes updates signed with it only,
so without the key it can only be updated over USB.

`first` makes the image for the first installation over USB, one file for
address 0: a bootloader with rollback, your partition table, an empty otadata
and `APP.bin`, the application image from `espflash save-image`, in `ota_0`.
The ESP32-C6 has its bootloader in `esp-ota/bootloader`; for another chip or
flash size build one and pass it with `--bootloader`. It replaces everything
from address 0 to the end of the application.

`pack` wraps `APP.bin` into a signed envelope and a Zigbee OTA file, checks both, and writes the index that
ZHA reads (`zigpy_local`):

* the image is for the chip, intact, and fits both application slots of your
  partition table, which is checked by the rules of the crate `esp-ota`;
* `--version` is the number the firmware reports as its OTA version
  (`0xMMmmrrrr`). The tool cannot see it in the image, so both have to come
  from one place in your build;
* the manufacturer code and the image type are the ones in the firmware's
  `OtaConfig`. The pair must be yours alone: a server offers the file to every
  device that asks with it.

`--unsigned` instead of `--sign-key` is for firmware with `unsigned_writer`,
which installs an image from anyone who answers its queries.

This repository's own images are packaged by `tools/create-esp32-ota.py`.
Needs imgtool for the signature (`pip install imgtool==2.4.0`).
"""

from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import pathlib
import struct
import sys
import tempfile

TOOLS = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS))


def _load_tool():
    """`create-esp32-ota.py`: the container, the envelope and their checks."""
    spec = importlib.util.spec_from_file_location("create_esp32_ota", TOOLS / "create-esp32-ota.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules["create_esp32_ota"] = module
    spec.loader.exec_module(module)
    return module


esp = _load_tool()

OTADATA_SIZE = 0x2000
APP, DATA = "app", "data"
TABLE_OFFSET, TABLE_SIZE = 0x8000, 0x1000
BOOTLOADERS = {"esp32c6": TOOLS.parent / "esp-ota/bootloader/esp32c6-4mb.bin"}
SUBTYPES = {
    APP: {"ota_0": 0x10, "ota_1": 0x11},
    DATA: {"ota": 0x00, "phy": 0x01, "nvs": 0x02, "coredump": 0x03, "nvs_keys": 0x04,
           "undefined": 0x06, "fat": 0x81, "spiffs": 0x82, "littlefs": 0x83},
}


def number(text: str) -> int:
    """A size or offset of a partition table: `0x1F0000`, `64K`, `2M`."""
    text = text.strip()
    scale = {"K": 1024, "M": 1024 * 1024}.get(text[-1:].upper(), 1)
    return int(text[:-1] if scale != 1 else text, 0) * scale


def table(csv: str) -> list[tuple[str, str, str, int, int]]:
    """The rows of a partition table that `esp_ota` accepts, by the rules of
    `esp_ota::writer::check_partition_table` and `OtaLayout::new`."""
    rows = []
    for line in csv.splitlines():
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        name, kind, subtype, offset, size, *_ = [field.strip() for field in line.split(",")] + [""]
        if not offset:
            raise SystemExit(f"partition {name}: write its offset into the table")
        rows.append((name, kind, subtype, number(offset), number(size)))
    kinds = [(kind, subtype) for _name, kind, subtype, _offset, _size in rows]
    expected = [(DATA, "ota"), (APP, "ota_0"), (APP, "ota_1"), (DATA, "undefined")]
    if kinds[:4] != expected:
        raise SystemExit("the partition table has to start with otadata (data, ota), "
                         "ota_0, ota_1 and one data partition (data, undefined)")
    for name, kind, subtype, _offset, _size in rows[4:]:
        if kind == APP or (kind, subtype) == (DATA, "ota"):
            raise SystemExit(f"partition {name}: no further application or otadata")
    if rows[0][4] != OTADATA_SIZE:
        raise SystemExit(f"otadata has to be 0x{OTADATA_SIZE:X} bytes")
    first, second = (rows[1][3], rows[1][4]), (rows[2][3], rows[2][4])
    if first[1] != second[1]:
        raise SystemExit("ota_0 and ota_1 have to be equally large")
    if first[0] % 0x10000 or second[0] % 0x10000:
        raise SystemExit("ota_0 and ota_1 have to start at a multiple of 0x10000")
    if sorted(row[3] for row in rows[:4]) != [row[3] for row in rows[:4]]:
        raise SystemExit("otadata, ota_0, ota_1 and the data partition have to lie in this order")
    end = 0
    for name, _kind, _subtype, offset, size in sorted(rows, key=lambda row: row[3]):
        if offset < end:
            raise SystemExit(f"partition {name} overlaps the one before it")
        end = offset + size
    return rows


def slots(csv: str) -> tuple[tuple[int, int], tuple[int, int]]:
    """Offset and size of both application slots."""
    rows = table(csv)
    return (rows[1][3], rows[1][4]), (rows[2][3], rows[2][4])


def table_image(rows: list[tuple[str, str, str, int, int]]) -> bytes:
    """The partition table as it is in flash: the rows and their MD5."""
    out = b""
    for name, kind, subtype, offset, size in rows:
        code = SUBTYPES.get(kind, {}).get(subtype)
        if code is None:
            raise SystemExit(f"partition {name}: the type {kind}, {subtype} is not known here")
        if len(name.encode()) > 15:
            raise SystemExit(f"partition {name}: the name is longer than 15 bytes")
        out += struct.pack("<HBBII16sI", 0x50AA, {APP: 0, DATA: 1}[kind], code, offset, size,
                           name.encode(), 0)
    out += b"\xeb\xeb" + b"\xff" * 14 + hashlib.md5(out).digest()
    if len(out) > 0xC00:
        raise SystemExit("the partition table has too many rows")
    return out.ljust(TABLE_SIZE, b"\xff")


def flash_size(bootloader: bytes) -> int:
    """The flash size a bootloader is built for, from its image header."""
    return 0x100000 << (bootloader[3] >> 4)


def first_image(bootloader: bytes, chip_id: int, rows, image: bytes) -> bytes:
    """Everything the chip needs from address 0 to the end of the application."""
    if (len(bootloader) < 64 or bootloader[0] != 0xE9 or bootloader[23] != 1
            or hashlib.sha256(bootloader[:-32]).digest() != bootloader[-32:]):
        raise SystemExit("the bootloader is damaged, or none")
    if int.from_bytes(bootloader[12:14], "little") != chip_id:
        raise SystemExit("the bootloader is for another chip")
    if len(bootloader) > TABLE_OFFSET:
        raise SystemExit("the bootloader reaches into the partition table")
    if rows[0][3] < TABLE_OFFSET + TABLE_SIZE:
        raise SystemExit("otadata overlaps the bootloader or the partition table")
    for name, _kind, _subtype, offset, size in rows:
        if offset + size > flash_size(bootloader):
            raise SystemExit(f"partition {name} ends behind the {flash_size(bootloader) >> 20} MB "
                             "the bootloader is built for")
    # The gaps are 0xFF, so otadata is empty and the chip starts ota_0.
    out = bootloader.ljust(TABLE_OFFSET, b"\xff") + table_image(rows)
    return out.ljust(rows[1][3], b"\xff") + image


def rust_key(xy: bytes) -> str:
    """The trusted key as `esp_ota::signed_writer` wants it."""
    lines = [", ".join(f"0x{byte:02x}" for byte in xy[at:at + 8]) for at in range(0, 64, 8)]
    body = "".join(f"    {line},\n" for line in lines)
    return ("static KEYS: [TrustedKey; 1] = [TrustedKey::new([\n" + body + "])];")


def index_entry(name: str, blob: bytes, model: str, maker: str) -> dict:
    parsed = esp.parse_container(blob)
    return {
        "path": name,
        "file_version": parsed["file_version"],
        "file_size": len(blob),
        "image_type": parsed["image_type"],
        "manufacturer_id": parsed["manufacturer_code"],
        "manufacturer_names": [maker] if maker else [],
        "model_names": [model] if model else [],
        "checksum": "sha3-256:" + hashlib.sha3_256(blob).hexdigest(),
        "min_hardware_version": parsed["minimum_hardware_version"],
        "max_hardware_version": parsed["maximum_hardware_version"],
        "changelog": f"version 0x{parsed['file_version']:08X}",
    }


def read_application(args: argparse.Namespace) -> bytes:
    """The application image, checked for the chip and both slots."""
    image = pathlib.Path(args.image).read_bytes()
    try:
        for offset, size in slots(pathlib.Path(args.partitions).read_text()):
            esp.validate_application(image, esp.CHIP_IDS[args.chip], offset, size)
    except ValueError as error:
        raise SystemExit(f"{args.image}: {error}") from error
    return image


def first(args: argparse.Namespace) -> None:
    image = read_application(args)
    rows = table(pathlib.Path(args.partitions).read_text())
    path = args.bootloader or BOOTLOADERS.get(args.chip)
    if path is None:
        raise SystemExit(f"no bootloader for {args.chip} here: build one with rollback and pass "
                         "it with --bootloader (see esp-ota/bootloader/README.md)")
    merged = first_image(pathlib.Path(path).read_bytes(), esp.CHIP_IDS[args.chip], rows, image)
    output = pathlib.Path(args.output)
    output.write_bytes(merged)
    print(f"{output}: {len(merged)} bytes. Install it with")
    print(f"  espflash write-bin --chip {args.chip} 0x0 {output}")
    for name, kind, _subtype, offset, _size in rows[3:]:
        if offset < len(merged):
            print(f"This erases the partition {name}.")


def pack(args: argparse.Namespace) -> None:
    version = esp.parse_version(args.version)
    manufacturer, image_type = int(args.manufacturer, 0), int(args.image_type, 0)
    if not 0 < manufacturer < 0xFFFF:
        raise SystemExit("--manufacturer: 0x0001 to 0xFFFE")
    if manufacturer == esp.MANUFACTURER_CODE:
        raise SystemExit(f"0x{manufacturer:04X} is the code of the zigbee-rs images: their "
                         "devices would be offered this file. Take another one")
    if not 0 <= image_type < 0xFFC0:
        raise SystemExit("--image-type: 0x0000 to 0xFFBF")
    image = read_application(args)
    image_path = pathlib.Path(args.image).resolve()
    (_offset, slot_size), _second = slots(pathlib.Path(args.partitions).read_text())
    chip_id = esp.CHIP_IDS[args.chip]

    output = pathlib.Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    stem = f"{manufacturer:04X}-{image_type:04X}-{version:08X}"
    payload = image
    if args.sign_key:
        try:
            with tempfile.TemporaryDirectory() as tmp:
                payload = esp.sign_image(
                    image_path, version, pathlib.Path(args.sign_key).resolve(),
                    esp.find_imgtool(args.imgtool), pathlib.Path(tmp) / f"{stem}.signed.bin",
                    untrusted_key=True, slot_size=slot_size)
        except esp.ToolError as error:
            raise SystemExit(str(error)) from error

    config = esp.ChipConfig(chip_id=chip_id, image_type=image_type, model_name=args.model,
                            header_string=args.model or stem, example_name=args.image)
    hardware = int(args.hardware_version, 0)
    blob = esp.build_container(payload, version, config, manufacturer, hardware)
    parsed = esp.parse_container(blob)
    if (parsed["payload"], parsed["file_version"], parsed["manufacturer_code"],
            parsed["image_type"]) != (payload, version, manufacturer, image_type):
        raise SystemExit("the OTA file does not read back as it was written")
    name = f"{stem}.zigbee"
    (output / name).write_bytes(blob)

    # One product per directory: the index has every version that is there.
    files = sorted(output.glob("*.zigbee"))
    entries = [index_entry(path.name, path.read_bytes(), args.model, args.maker) for path in files]
    (output / "index.json").write_text(json.dumps({"firmwares": entries}, indent=2) + "\n")
    print(f"{output / name}: {len(blob)} bytes, {'signed' if args.sign_key else 'NOT SIGNED'}, "
          f"{100 * len(image) / slot_size:.1f}% of a slot")
    print(f"{output / 'index.json'}: {len(entries)} file(s)")


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--imgtool", help="imgtool executable (default: on PATH)")
    commands = parser.add_subparsers(dest="command", required=True)
    key = commands.add_parser("key", help="print the public key as Rust")
    key.add_argument("key", help="P-256 PEM file")
    first_args = commands.add_parser("first", help="make the image for the first installation")
    first_args.add_argument("--bootloader", help="another one than esp-ota/bootloader has")
    first_args.add_argument("--output", default="first.bin", help="file (default: first.bin)")
    pack_args = commands.add_parser("pack", help="make the OTA file and the index")
    for each in (first_args, pack_args):
        each.add_argument("image", help="application image of `espflash save-image`")
        each.add_argument("--chip", required=True, choices=sorted(esp.CHIP_IDS))
        each.add_argument("--partitions", required=True, help="your partition table (CSV)")
    pack_args.add_argument("--version", required=True, help="0xMMmmrrrr, as in the firmware")
    pack_args.add_argument("--manufacturer", required=True, help="manufacturer code")
    pack_args.add_argument("--image-type", required=True)
    pack_args.add_argument("--hardware-version", default="1", help="as in the firmware (default 1)")
    pack_args.add_argument("--model", default="", help="Basic model identifier, for the index")
    pack_args.add_argument("--maker", default="", help="Basic manufacturer name, for the index")
    pack_args.add_argument("--output", default="ota", help="directory (default: ota)")
    signature = pack_args.add_mutually_exclusive_group(required=True)
    signature.add_argument("--sign-key", help="P-256 PEM file")
    signature.add_argument("--unsigned", action="store_true")
    args = parser.parse_args()
    if args.command == "key":
        try:
            xy = esp.imgtool_public_xy(esp.find_imgtool(args.imgtool), pathlib.Path(args.key))
        except esp.ToolError as error:
            raise SystemExit(str(error)) from error
        print(rust_key(xy))
    elif args.command == "first":
        first(args)
    else:
        pack(args)
    return 0


if __name__ == "__main__":
    sys.exit(main())
