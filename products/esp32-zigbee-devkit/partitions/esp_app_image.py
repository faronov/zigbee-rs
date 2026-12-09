"""Shared preflight for unsigned, plaintext ESP32-C6/H2/C5/S31 application images.

Mirrors products/esp32-zigbee-devkit/src/esp_image.rs, based on ESP-IDF
v5.5.1 esp_image_format.c, bootloader_common_loader.c and C6/H2/C5 soc.h,
and ESP-IDF v6.1.1 for the ESP32-S31 (soc.h, ext_mem_defs.h, esp_rom_caps.h).
Both artifact sizing and Zigbee OTA packaging must use this validator. The
Rust mirror has no ESP32-S31 map yet: it gains one with the first S31 image
that takes OTA, together with the shared corpus (CORPUS_CHIPS in the tests).

This is structural/integrity validation, NOT signature verification,
anti-rollback enforcement or proof of bootability. Offline tools do not know
the receiving device's silicon/eFuse revisions. Declared limits are returned;
actual compatibility remains the device's responsibility unless revisions are
explicitly supplied here. No revision is guessed from the image itself.
"""

from __future__ import annotations

import hashlib
import struct
from dataclasses import dataclass
from functools import reduce
from operator import xor

@dataclass(frozen=True)
class ChipMap:
    """Address map of one chip, as the second-stage bootloader checks it."""

    chip_id: int
    # Flash offset of the second-stage bootloader (ESP-IDF
    # CONFIG_BOOTLOADER_OFFSET_IN_FLASH = ESP_ROM_BOOTLOADER_OFFSET_FLASH).
    bootloader_offset: int
    # Virtual base of flash-mapped segments (SOC_MMU_FLASH_VADDR_BASE /
    # SOC_MMU_IBUS_VADDR_BASE; instruction and data share it).
    flash_vaddr: int
    # MMU entries (SOC_MMU_ENTRY_NUM): the mapped window is page size x this.
    mmu_entries: int
    # Mappable flash pages (SOC_MMU_(FLASH_)MAX_PADDR_PAGE_NUM).
    flash_pages: int
    # Loadable RAM: SOC_DRAM_LOW..SOC_DRAM_HIGH and SOC_RTC_DRAM_LOW..HIGH.
    ram: tuple[int, int]
    rtc_ram: tuple[int, int]

    def mapped(self, load: int, page_size: int) -> bool:
        return self.flash_vaddr <= load < self.flash_vaddr + page_size * self.mmu_entries


CHIPS = {
    # ESP-IDF v5.5.1 soc.h / ext_mem_defs.h.
    "esp32c6": ChipMap(0x000D, 0x0000, 0x42000000, 256, 256,
                       (0x40800000, 0x40880000), (0x50000000, 0x50004000)),
    "esp32h2": ChipMap(0x0010, 0x0000, 0x42000000, 256, 256,
                       (0x40800000, 0x40850000), (0x50000000, 0x50001000)),
    "esp32c5": ChipMap(0x0017, 0x2000, 0x42000000, 256, 256,
                       (0x40800000, 0x40860000), (0x50000000, 0x50004000)),
    # ESP-IDF v6.1.1: soc.h (SOC_DRAM_*, SOC_RTC_DRAM_*), ext_mem_defs.h
    # (SOC_MMU_FLASH_VADDR_BASE, SOC_MMU_ENTRY_NUM,
    # SOC_MMU_FLASH_MAX_PADDR_PAGE_NUM), esp_rom_caps.h
    # (ESP_ROM_BOOTLOADER_OFFSET_FLASH). The PSRAM window (0x50000000) is not
    # a load address here: these images keep no segment in PSRAM.
    "esp32s31": ChipMap(0x0020, 0x2000, 0x40000000, 1024, 32768,
                        (0x2F000000, 0x2F080000), (0x2E000000, 0x2E008000)),
}
CHIP_IDS = {name: chip.chip_id for name, chip in CHIPS.items()}
BOOTLOADER_OFFSETS = {name: chip.bootloader_offset for name, chip in CHIPS.items()}
_BY_ID = {chip.chip_id: chip for chip in CHIPS.values()}
HEADER_SIZE = 24
DIGEST_SIZE = 32
IMAGE_MAGIC = 0xE9
SEGMENT_HEADER_SIZE = 8
APP_DESC_SIZE = 256
APP_DESC_MAGIC = 0xABCD5432
MAX_SEGMENTS = 16
MIN_IMAGE_SIZE = (HEADER_SIZE + SEGMENT_HEADER_SIZE + APP_DESC_SIZE + 16 + DIGEST_SIZE) & ~15


class ImageValidationError(ValueError):
    def __init__(self, code: str, detail: str):
        self.code = code
        super().__init__(f"{code}: {detail}")


@dataclass(frozen=True)
class ImageInfo:
    segment_count: int
    mmu_page_size: int
    chip_revision_range: tuple[int, int]
    efuse_block_revision_range: tuple[int, int]
    digest: bytes


def _revision_range(
    minimum: int, maximum: int, actual: int | None, code: str
) -> None:
    if maximum not in (0, 0xFFFF) and minimum > maximum:
        raise ImageValidationError(code, f"empty revision range {minimum}..{maximum}")
    if actual is not None:
        if not 0 <= actual <= 0xFFFF:
            raise ValueError("actual revision must be in 0..65535 (major * 100 + minor)")
        if actual < minimum or (maximum not in (0, 0xFFFF) and actual > maximum):
            raise ImageValidationError(
                code, f"revision {actual} is outside {minimum}..{maximum}"
            )


def validate_application(
    image: bytes,
    chip_id: int,
    partition_offset: int,
    slot_size: int,
    *,
    chip_revision: int | None = None,
    efuse_block_revision: int | None = None,
) -> ImageInfo:
    """Check complete image bytes against the physical destination partition.

    An unset maximum (0 or 0xffff) means no upper bound. The descriptor's
    0xffff eFuse minimum is also unset; the image header's chip minimum is not.
    Explicit revisions use IDF's major * 100 + minor encoding and, like the
    Rust validator, conservatively enforce maxima even if an eFuse waiver
    could disable the bootloader's maximum-revision check.
    """
    if not 0 <= partition_offset <= 0xFFFFFFFF or not 0 < slot_size <= 0xFFFFFFFF:
        raise ValueError("invalid physical partition offset/size")
    size = len(image)
    if size > slot_size or partition_offset + size > 0xFFFFFFFF:
        raise ImageValidationError(
            "ImageLength", f"{size} bytes exceed the physical slot at 0x{partition_offset:X}"
        )
    if size < MIN_IMAGE_SIZE:
        raise ImageValidationError("TooSmall", f"application image is only {size} bytes")
    if image[0] != IMAGE_MAGIC:
        raise ImageValidationError("BadMagic", "not an ESP application image")
    count = image[1]
    if count == 0:
        raise ImageValidationError("NoSegments", "image declares no segments")
    if count > MAX_SEGMENTS:
        raise ImageValidationError("TooManySegments", f"{count} exceeds {MAX_SEGMENTS}")
    found_chip = struct.unpack_from("<H", image, 12)[0]
    if found_chip != chip_id or chip_id not in CHIP_IDS.values():
        raise ImageValidationError(
            "ChipMismatch", f"chip ID 0x{found_chip:04X}, expected 0x{chip_id:04X}"
        )
    if image[23] != 1:
        raise ImageValidationError("NoAppendedHash", "appended SHA-256 is required")
    chip = _BY_ID[chip_id]
    entry = struct.unpack_from("<I", image, 4)[0]
    chip_range = struct.unpack_from("<HH", image, 15)
    _revision_range(*chip_range, chip_revision, "ChipRevision")
    hash_end = size - DIGEST_SIZE
    cursor = HEADER_SIZE
    checksum = 0xEF
    page_size = 0
    block_range = (0, 0)
    segments: list[tuple[int, int, int, bool]] = []
    entry_found = False
    data = memoryview(image)

    for index in range(count):
        data_offset = cursor + SEGMENT_HEADER_SIZE
        if data_offset > hash_end:
            raise ImageValidationError("SegmentBounds", f"missing segment {index} header")
        load, length = struct.unpack_from("<II", image, cursor)
        if length % 4 or length >= 0x1000000:
            raise ImageValidationError("SegmentLength", f"segment {index} length 0x{length:X}")
        end = data_offset + length
        if end > hash_end:
            raise ImageValidationError("SegmentBounds", f"segment {index} exceeds image data")
        load_end = load + length
        if load_end > 0xFFFFFFFF:
            raise ImageValidationError("LoadAddress", f"segment {index} load range overflows")
        if index == 0:
            if length < APP_DESC_SIZE:
                raise ImageValidationError("AppDescriptor", "first segment is too short")
            magic, secure_version = struct.unpack_from("<II", image, data_offset)
            if magic != APP_DESC_MAGIC:
                raise ImageValidationError("AppDescriptor", "missing application descriptor")
            if secure_version != 0:
                raise ImageValidationError(
                    "UnsupportedSecureVersion", "secure-version policy is not supported"
                )
            minimum, maximum = struct.unpack_from("<HH", image, data_offset + 176)
            block_range = (0 if minimum == 0xFFFF else minimum, maximum)
            _revision_range(*block_range, efuse_block_revision, "EfuseBlockRevision")
            page_log2 = image[data_offset + 180]
            if page_log2 not in (0, 13, 14, 15, 16):
                raise ImageValidationError(
                    "UnsupportedMmuPageSize", f"descriptor page-size exponent {page_log2}"
                )
            page_size = 1 << (page_log2 or 16)

        mapped = chip.mapped(load, page_size)
        if index == 0 and not mapped:
            raise ImageValidationError("AppDescriptor", "first segment must be flash-mapped")
        if load != 0 and length != 0:
            valid = (
                load_end <= chip.flash_vaddr + page_size * chip.mmu_entries if mapped else
                (chip.ram[0] <= load and load_end <= chip.ram[1])
                or (chip.rtc_ram[0] <= load and load_end <= chip.rtc_ram[1])
            )
            if not valid or load % 4:
                raise ImageValidationError("LoadAddress", f"invalid segment {index} load range")
            if mapped and (
                load % page_size != (partition_offset + data_offset) % page_size
                or partition_offset + end > page_size * chip.flash_pages
            ):
                raise ImageValidationError("MappingAlignment", f"invalid segment {index} mapping")
            for previous, previous_end, previous_offset, previous_mapped in segments:
                if previous == 0 or previous == previous_end:
                    continue
                if load < previous_end and previous < load_end:
                    raise ImageValidationError("OverlappingSegments", f"segment {index} overlaps")
                if (
                    mapped and previous_mapped
                    and load // page_size <= (previous_end - 1) // page_size
                    and previous // page_size <= (load_end - 1) // page_size
                    and load - data_offset != previous - previous_offset
                ):
                    raise ImageValidationError(
                        "MappingAlignment", f"segment {index} conflicts on a shared MMU page"
                    )
            executable_start = load + (APP_DESC_SIZE if index == 0 else 0)
            entry_found |= executable_start <= entry < load_end and entry % 2 == 0
        segments.append((load, load_end, data_offset, mapped))
        checksum = reduce(xor, data[data_offset:end], checksum)
        cursor = end

    if not entry_found:
        raise ImageValidationError("EntryAddress", "entry is outside loaded/mapped program data")
    digest_offset = (cursor + 16) & ~15
    if digest_offset != hash_end:
        raise ImageValidationError("ImageLength", "checksum/hash trailer or image length is invalid")
    if image[digest_offset - 1] != checksum:
        raise ImageValidationError("Checksum", "segment XOR checksum does not match")
    digest = hashlib.sha256(data[:digest_offset]).digest()
    if digest != image[digest_offset:]:
        raise ImageValidationError("Hash", "appended SHA-256 does not match")
    return ImageInfo(count, page_size, chip_range, block_range, digest)


def shared_mmu_pages(image: bytes, page_size: int) -> list[tuple[int, int, int]]:
    """Pairs of flash-mapped segments that share an MMU page.

    Returns (first segment, second segment, page address) per pair. Call it
    on an image validate_application() accepted, with its mmu_page_size.
    Sharing is legal when both segments keep the same virtual-to-flash
    offset, which validate_application() checks; this reports it at all, for
    builds that keep `.rodata` and `.text` on pages of their own. Shared,
    a padding change by the image tool at the boundary can move one of them
    to a different flash page (MappingAlignment).
    """
    chip = _BY_ID[struct.unpack_from("<H", image, 12)[0]]
    mapped: list[tuple[int, int, int]] = []
    cursor = HEADER_SIZE
    for index in range(image[1]):
        load, length = struct.unpack_from("<II", image, cursor)
        cursor += SEGMENT_HEADER_SIZE + length
        if length and chip.mapped(load, page_size):
            mapped.append((index, load // page_size, (load + length - 1) // page_size))
    return [
        (first, second, max(first_lo, second_lo) * page_size)
        for n, (first, first_lo, first_hi) in enumerate(mapped)
        for second, second_lo, second_hi in mapped[n + 1:]
        if first_lo <= second_hi and second_lo <= first_hi
    ]
