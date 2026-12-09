#!/usr/bin/env python3
"""Check the flash MMU layout of ESP32-C5/C6/H2/S31 application images.

Every application is validated for every app slot of its partition table
(products/esp32-zigbee-devkit/partitions/esp_app_image.py, the validator OTA
packaging and the image-size check use; a MappingAlignment conflict fails),
and its flash-mapped segments (`.rodata` with the app descriptor, `.text`)
must not share an MMU page. Sharing is legal while both keep one
virtual-to-flash offset, but then a padding change of the image tool at the
boundary moves one of them to another flash page; the linker scripts keep
`.text` on a page of its own (vendor/esp-hal LOCAL-PATCHES.md,
examples/esp32c5-sensor/text-page.x).

Inputs are application images (`espflash save-image` output), ELF files
(converted here with `espflash save-image` next to the ELF, as
`<elf>.layout.app.bin`) or directories, searched for the ELF executables in
their `<target>/release/` directories. `--min-images` guards against a
search that finds nothing.
"""

from __future__ import annotations

import argparse
import pathlib
import struct
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "products/esp32-zigbee-devkit/partitions"))
from esp_app_image import (  # noqa: E402
    CHIP_IDS,
    CHIPS,
    HEADER_SIZE,
    IMAGE_MAGIC,
    SEGMENT_HEADER_SIZE,
    ImageValidationError,
    shared_mmu_pages,
    validate_application,
)

DEFAULT_TABLE = ROOT / "products/esp32-zigbee-devkit/partitions/esp32-4mb-ota.csv"
# Rust target of each chip's images (esp-metadata `target`): the ESP32-S31
# HP cores have the F extension, the others do not.
TARGETS = {"esp32s31": "riscv32imafc-unknown-none-elf"}
DEFAULT_TARGET = "riscv32imac-unknown-none-elf"
ELF_MAGIC = b"\x7fELF"
ET_EXEC = 2


def app_slots(csv: pathlib.Path) -> list[tuple[str, int, int]]:
    slots = []
    for raw in csv.read_text(encoding="utf-8").splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        cells = [cell.strip() for cell in line.split(",")]
        if cells[1] == "app":
            slots.append((cells[0], int(cells[3], 0), int(cells[4], 0)))
    if not slots:
        raise SystemExit(f"{csv}: no app partition")
    return slots


def is_elf_executable(path: pathlib.Path) -> bool:
    with path.open("rb") as file:
        header = file.read(18)
    return header[:4] == ELF_MAGIC and struct.unpack_from("<H", header, 16)[0] == ET_EXEC


def find_elves(directory: pathlib.Path, target: str) -> list[pathlib.Path]:
    found = []
    for release in sorted(directory.rglob(f"{target}/release")):
        found += [
            path for path in sorted(release.iterdir())
            if path.is_file() and not path.suffix and is_elf_executable(path)
        ]
    return found


def application(path: pathlib.Path, args: argparse.Namespace, slot: str) -> tuple[pathlib.Path, bytes]:
    if path.read_bytes()[:1] == bytes([IMAGE_MAGIC]):
        return path, path.read_bytes()
    if not is_elf_executable(path):
        raise SystemExit(f"{path}: neither an ESP application image nor an ELF executable")
    output = path.with_name(path.name + ".layout.app.bin")
    subprocess.run(
        [args.espflash, "save-image", "--skip-update-check", "--chip", args.chip,
         "--partition-table", str(args.partition_table), "--target-app-partition", slot,
         str(path), str(output)],
        check=True, stdout=subprocess.DEVNULL,
    )
    return output, output.read_bytes()


def segments(image: bytes) -> list[tuple[int, int]]:
    result, cursor = [], HEADER_SIZE
    for _ in range(image[1]):
        load, length = struct.unpack_from("<II", image, cursor)
        result.append((load, length))
        cursor += SEGMENT_HEADER_SIZE + length
    return result


def check(path: pathlib.Path, args: argparse.Namespace, slots: list[tuple[str, int, int]]) -> list[str]:
    source, image = application(path, args, slots[0][0])
    errors = []
    info = None
    for name, offset, size in slots:
        try:
            info = validate_application(image, CHIP_IDS[args.chip], offset, size)
        except ImageValidationError as error:
            errors.append(f"{source}: {name} @ 0x{offset:X}: {error}")
    if info is None:
        return errors
    page = info.mmu_page_size
    for first, second, address in shared_mmu_pages(image, page):
        errors.append(
            f"{source}: segments {first} and {second} share the MMU page at 0x{address:08X}"
            " (.text must start on a page of its own)"
        )
    mapped = [
        f"0x{load:08X}+0x{length:X}" for load, length in segments(image)
        if length and CHIPS[args.chip].mapped(load, page)
    ]
    status = "FAIL" if errors else "ok"
    print(f"{status} {source}: {len(image)} B, {info.segment_count} segments, "
          f"mapped {' '.join(mapped)} ({page // 1024} KiB pages)")
    return errors


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--chip", required=True, choices=sorted(CHIP_IDS))
    parser.add_argument("--partition-table", type=pathlib.Path, default=DEFAULT_TABLE)
    parser.add_argument("--espflash", default="espflash")
    parser.add_argument("--min-images", type=int, default=1)
    parser.add_argument("paths", nargs="+", type=pathlib.Path)
    args = parser.parse_args()

    slots = app_slots(args.partition_table)
    inputs = []
    for path in args.paths:
        target = TARGETS.get(args.chip, DEFAULT_TARGET)
        inputs += find_elves(path, target) if path.is_dir() else [path]
    if len(inputs) < args.min_images:
        raise SystemExit(f"found {len(inputs)} images, expected at least {args.min_images}")
    errors = [error for path in inputs for error in check(path, args, slots)]
    for error in errors:
        print(f"error: {error}", file=sys.stderr)
    if errors:
        raise SystemExit(1)
    print(f"{len(inputs)} {args.chip} images: every slot valid, .text on its own MMU page")


if __name__ == "__main__":
    main()
