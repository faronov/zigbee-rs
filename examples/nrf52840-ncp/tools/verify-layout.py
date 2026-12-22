#!/usr/bin/env python3
"""Verify an nRF52840 ZRHP NCP image against its board's memory map
(products/nrf52840-ncp/link/memory-<board>.x, src/layout.rs):

* every loaded byte lies in the application window: nothing in the MBR /
  SoftDevice below it, the NV journals above it, or the kept bootloader,
  MBR parameters and settings at the top of flash;
* the 48-IRQ nRF52840 vector table at the application start, the reset
  vector inside the image, the product HardFault handler (records the
  fault and resets, src/fatal.rs) instead of cortex-m-rt's spinning
  default, and the bound RADIO, RNG and host-link handlers (UARTE0, or
  USBD and POWER_CLOCK for USB);
* RAM from the board's origin to the top of the 256 KiB SRAM, the fatal
  record in `.uninit`, and at least 32 KiB of linked stack above it.

    verify-layout.py --board dk [--usb] ELF
"""

import argparse
import struct
from pathlib import Path

# (application start, NV start, NV end, RAM origin)
BOARDS = {
    "dk": (0x00000, 0xD8000, 0x100000, 0x20000000),
    "gtw360": (0x00000, 0xD8000, 0x100000, 0x20000000),
    # Behind devbis/nrf-ncp's MCUboot: header, TLVs and slot tail around it.
    "gtw360-mcuboot": (0x0C200, 0xCD000, 0xF5000, 0x20000000),
    "pca10059": (0x01000, 0xB8000, 0xE0000, 0x20000000),
    "mdk-dongle": (0x01000, 0xCC000, 0xF4000, 0x20000000),
    # The MDK dongle with the Open Bootloader at 0xE0000: the PCA10059 map.
    "mdk-dongle-open": (0x01000, 0xB8000, 0xE0000, 0x20000000),
    "promicro": (0x26000, 0xC8000, 0xF0000, 0x20002000),
}
# Where the application window ends before the NV journals start.
APP_END = {"gtw360-mcuboot": 0x7EE00}
RAM_END = 0x20040000
MIN_STACK_BYTES = 32 * 1024
# nRF52840: 48 external interrupts (PS 6.x, instantiation table).
VECTOR_BYTES = (16 + 48) * 4
IRQ_POWER_CLOCK, IRQ_RADIO, IRQ_UARTE0, IRQ_RNG, IRQ_USBD = 0, 1, 2, 13, 39

SHT_SYMTAB = 2
SHF_ALLOC = 1 << 1


class LayoutError(Exception):
    pass


def fail(message: str) -> None:
    raise LayoutError(message)


def parse(data: bytes):
    if data[:6] != b"\x7fELF\x01\x01":
        fail("expected a 32-bit little-endian ELF")
    header = struct.unpack_from("<16sHHIIIIIHHHHHH", data, 0)
    entry, shoff = header[4], header[6]
    shentsize, shnum, shstrndx = header[11], header[12], header[13]
    sections = []
    for index in range(shnum):
        f = struct.unpack_from("<IIIIIIIIII", data, shoff + index * shentsize)
        sections.append({"name_offset": f[0], "type": f[1], "flags": f[2], "address": f[3],
                         "offset": f[4], "size": f[5], "link": f[6], "entry_size": f[9]})

    def string(table_index: int, offset: int) -> str:
        table = sections[table_index]
        start = table["offset"] + offset
        return data[start:data.index(b"\0", start)].decode("ascii", "replace")

    for section in sections:
        section["name"] = string(shstrndx, section["name_offset"])
    symbols = {}
    for section in sections:
        if section["type"] != SHT_SYMTAB:
            continue
        step = section["entry_size"] or 16
        for offset in range(section["offset"], section["offset"] + section["size"], step):
            name_offset, value, size, _, _, _ = struct.unpack_from("<IIIBBH", data, offset)
            name = string(section["link"], name_offset)
            if name:
                symbols.setdefault(name, (value, size))
    return entry, sections, symbols


def verify(data: bytes, board: str, usb: bool) -> list[str]:
    app_start, nv_start, nv_end, ram_start = BOARDS[board]
    app_end = APP_END.get(board, nv_start)
    entry, sections, symbols = parse(data)

    def symbol(name: str) -> int:
        if name not in symbols:
            fail(f"required symbol {name} is missing")
        return symbols[name][0]

    vector = next((s for s in sections if s["name"] == ".vector_table"), None)
    if vector is None or vector["address"] != app_start or vector["size"] != VECTOR_BYTES:
        fail(f"48-IRQ vector table is not at 0x{app_start:05X}")
    table = data[vector["offset"]:vector["offset"] + vector["size"]]

    def word(index: int) -> int:
        return struct.unpack_from("<I", table, 4 * index)[0]

    def require_handler(index: int, name: str) -> None:
        handler, expected = word(index), symbol(name)
        if handler & 1 == 0 or (handler & ~1) != (expected & ~1):
            fail(f"vector {index} does not point to {name}: 0x{handler:08X} != 0x{expected:08X}")

    stack_start, stack_end, reset = symbol("_stack_start"), symbol("_stack_end"), symbol("Reset")
    if word(0) != stack_start or stack_start != RAM_END:
        fail(f"initial SP 0x{word(0):08X} is not the top of SRAM 0x{RAM_END:08X}")
    if entry != reset or word(1) != reset or not (app_start <= (reset & ~1) < app_end):
        fail(f"reset vector 0x{word(1):08X} / entry 0x{entry:08X} is not Reset in the image")
    require_handler(3, "HardFault")
    default = symbols.get("HardFault_")
    if default is not None and (default[0] & ~1) == (symbol("HardFault") & ~1):
        fail("HardFault is cortex-m-rt's spinning default, not the product handler")
    require_handler(16 + IRQ_RADIO, "RADIO")
    require_handler(16 + IRQ_RNG, "RNG")
    if usb:
        require_handler(16 + IRQ_USBD, "USBD")
        require_handler(16 + IRQ_POWER_CLOCK, "CLOCK_POWER")
    else:
        require_handler(16 + IRQ_UARTE0, "UARTE0")
    stack_bytes = stack_start - stack_end
    if stack_bytes < MIN_STACK_BYTES:
        fail(f"linked stack is {stack_bytes} bytes, below {MIN_STACK_BYTES}")
    if symbol("__euninit") > stack_end:
        fail("static storage reaches into the stack")

    flash_end = 0
    ram_low, ram_high = RAM_END, ram_start
    fatal_record = False
    for section in sections:
        if not section["flags"] & SHF_ALLOC or section["size"] == 0:
            continue
        start, end = section["address"], section["address"] + section["size"]
        if start < 0x20000000:
            if start < app_start or end > app_end:
                fail(f"{section['name']} 0x{start:05X}..0x{end:05X} leaves the application "
                     f"window 0x{app_start:05X}..0x{app_end:05X}")
            flash_end = max(flash_end, end)
        else:
            if start < ram_start or end > RAM_END:
                fail(f"{section['name']} 0x{start:08X}..0x{end:08X} leaves RAM 0x{ram_start:08X}..")
            ram_low, ram_high = min(ram_low, start), max(ram_high, end)
            if section["name"] == ".uninit":
                fatal_record = True
    if not fatal_record:
        fail("no .uninit section: the fatal record (src/fatal.rs) is missing")
    # `.data` is loaded from flash: its load image counts too.
    data_section = next((s for s in sections if s["name"] == ".data"), None)
    data_bytes = data_section["size"] if data_section else 0
    image_bytes = flash_end - app_start + data_bytes
    if app_start + image_bytes > app_end:
        fail(f"image with .data ({image_bytes} B) overruns the application window at 0x{app_end:05X}")
    return [
        f"{board}{' usb' if usb else ' uart'}: flash 0x{app_start:05X}..0x{app_start + image_bytes:05X} "
        f"({image_bytes} B of {app_end - app_start} B, {app_end - app_start - image_bytes} B free), "
        f"NV 0x{nv_start:05X}..0x{nv_end:05X} untouched",
        f"RAM static 0x{ram_low:08X}..0x{symbol('__euninit'):08X} "
        f"({symbol('__euninit') - ram_low} B), stack {stack_bytes} B",
    ]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("elf", type=Path)
    parser.add_argument("--board", choices=sorted(BOARDS), required=True)
    parser.add_argument("--usb", action="store_true", help="USB CDC-ACM host link")
    args = parser.parse_args()
    try:
        for line in verify(args.elf.read_bytes(), args.board, args.usb):
            print(line)
    except LayoutError as error:
        raise SystemExit(f"{args.elf}: {error}")


if __name__ == "__main__":
    main()
