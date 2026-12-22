#!/usr/bin/env python3
"""The real MCUboot of devbis/nrf-ncp with a GTW360 image, in an emulator.

    emu.py check --release DIR --image FILE.bin     # every scenario, exit 1 on a failure
    emu.py serve --release DIR --image FILE.bin     # serial recovery on a pseudo terminal, for mcumgr-client

DIR holds the files of https://github.com/devbis/nrf-ncp/releases/tag/2.9.2-20251110
(`ncp-r22-…-mcuboot-1000000.hex` and `ncp-r22-….bin`, checked by SHA-256;
they are not part of this repository). FILE.bin is `nrf_release.py package
--board gtw360-mcuboot`. Needs `pip install unicorn cryptography`.

The bootloader's own code runs: swap decision, hash (through the modelled
CryptoCell), serial recovery, clean-up and jump. Only its P-256 verification
is computed here, from the hash, key and signature it passes to the
CryptoCell library. The image's code runs until it talks on its UART. This
shows what both do to flash, clocks, interrupts and pins; it is not a
hardware run: no radio, no timing, no electrical behaviour.
"""

import argparse
import base64
import binascii
import hashlib
import os
import random
import struct
import sys
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
import mcuboot_image  # noqa: E402
import nrf_release  # noqa: E402
from chip import (UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_PRIMASK, UC_ARM_REG_R0, UC_ARM_REG_R1,  # noqa: E402
                  UC_ARM_REG_R2, Chip)

HEX_NAME = "ncp-r22-nrf52840dk_nrf52840-v2.9.2-115200-mcuboot-1000000.hex"
BIN_NAME = "ncp-r22-nrf52840dk_nrf52840-v2.9.2-115200.bin"
# Functions of that build.
LOG, ECDSA_VERIFY = 0x7340, 0x141C
PRIMARY, SECONDARY, NV, KEPT = 0xC000, 0x81000, 0xCD000, 0xF5000
POWER_ON, PIN_RESET, SOFT_RESET = 0, 1, 4
BAUD_115200, BAUD_1M = 0x01D60000, 0x10000000
HELLO = bytes.fromhex("0002430101010102")  # ZRHP RESET_REQ


class Failure(Exception):
    pass


def expect(condition, message):
    if not condition:
        raise Failure(message)


class Gateway(Chip):
    # FICR's factory trims for a front end; erased on chips before date code 2139.
    trims = (0xFFFFFFFF,) * 3

    def __init__(self, flash, **kwargs):
        super().__init__(flash, **kwargs)
        self.log, self.entries = [], []
        self.hooks = {LOG: Gateway._log, ECDSA_VERIFY: Gateway._ecdsa}

    def _start(self):
        super()._start()
        self.radio = []  # (register offset, value), in order
        self.uc.mem_write(0x10000330, struct.pack("<3I", *self.trims))

    def _write(self, uc, offset, size, value, base):
        if 0x40001000 <= base + offset < 0x40002000:
            self.radio.append((base + offset - 0x40001000, value))
        super()._write(uc, offset, size, value, base)

    def _log(self):
        text = bytes(self.uc.mem_read(self.reg(UC_ARM_REG_R0), 120)).split(b"\0")[0]
        self.log.append(text.decode("latin1").strip())

    def _ecdsa(self):
        digest, key, signature = (bytes(self.uc.mem_read(self.reg(r), n))
                                  for r, n in ((UC_ARM_REG_R0, 32), (UC_ARM_REG_R1, 64), (UC_ARM_REG_R2, 64)))
        x, y, r, s = (int.from_bytes(b, "big") for b in (key[:32], key[32:], signature[:32], signature[32:]))
        self.reg(UC_ARM_REG_R0, 0 if mcuboot_image.verify_signature((x, y), digest, r, s) else 1)
        self.reg(UC_ARM_REG_PC, self.reg(UC_ARM_REG_LR))

    def watch(self, image):
        """Record the bootloader's jump into `image`."""
        reset = struct.unpack_from("<I", image, 0x204)[0] & ~1
        self.hooks[reset] = lambda chip: chip.entries.append((chip.reg(UC_ARM_REG_PRIMASK), chip.vtor))

    def logged(self, text):
        return any(text in line for line in self.log)

    def touched(self):
        return sorted({op[1] & ~0xFFF for op in self.flash_ops})


def until_hello(chip):
    return HELLO in chip.uart_out[0]


def ours_runs(chip, what, limit=3_000_000_000):
    result = chip.run(limit=limit, until=until_hello)
    expect(result == "until", f"{what}: {result}; bootloader log {chip.log[-3:]}, faults {chip.faults}")
    expect(chip.uart_baud[0] == BAUD_115200, f"{what}: UART rate register 0x{chip.uart_baud[0]:x}")
    expect(chip.vtor == 0xC200, f"{what}: VTOR 0x{chip.vtor:x}")
    expect(chip.reg(UC_ARM_REG_PRIMASK) == 0 or chip.active, f"{what}: interrupts masked")
    # After the hand-over: LDO regulators, only this board's pins driven or set up.
    expect(not chip.r.get(0x40000578) and not chip.r.get(0x40000580), f"{what}: DC/DC left on")
    for pin in range(32):
        for port, known in ((0x50000700, (14, 16)), (0x50000A00, (2, 4))):
            value = chip.r.get(port + 4 * pin, 2)
            expect(pin in known or value == 2, f"{what}: PIN_CNF of an unknown pin at 0x{port + 4 * pin:x}: {value}")


# ── SMP over the serial recovery ─────────────────────────────────────

def cbor_head(major, value):
    if value < 24:
        return bytes([major << 5 | value])
    if value < 256:
        return bytes([major << 5 | 24, value])
    if value < 65536:
        return bytes([major << 5 | 25]) + struct.pack(">H", value)
    return bytes([major << 5 | 26]) + struct.pack(">I", value)


def cbor_map(**items):
    out = cbor_head(5, len(items))
    for key, value in items.items():
        out += cbor_head(3, len(key)) + key.encode()
        out += cbor_head(0, value) if isinstance(value, int) else cbor_head(2, len(value)) + value
    return out


def smp(op, group, command, body, sequence):
    packet = struct.pack(">BBHHBB", op, 0, len(body), group, sequence & 0xFF, command) + body
    packet += struct.pack(">H", binascii.crc_hqx(packet, 0))
    text = base64.b64encode(struct.pack(">H", len(packet)) + packet)
    lines = [text[i:i + 124] for i in range(0, len(text), 124)]
    return b"".join((b"\x06\x09" if i == 0 else b"\x04\x14") + line + b"\n" for i, line in enumerate(lines))


def smp_response(raw):
    text = b"".join(line[2:] for line in raw.split(b"\n") if line[:2] in (b"\x06\x09", b"\x04\x14"))
    data = base64.b64decode(text)
    return data[10:-2]


class Uploader:
    """Drives an upload from the emulator's `until` callback."""

    def __init__(self, image, slot=1, chunk=240, stop_at=None):
        self.image, self.slot, self.chunk, self.stop_at = image, slot, chunk, stop_at
        self.offset, self.sequence, self.seen, self.waiting, self.error = 0, 0, 0, False, None

    def __call__(self, chip):
        # The recovery drains its receiver once before it listens.
        if not self.waiting and not (chip.inten.get(0x40028000, 0) and chip.rx[1] and chip.event == "sleep"):
            return False
        if self.waiting:
            answer = bytes(chip.uart_out[1][self.seen:])
            if not answer.endswith(b"\n"):
                return False
            self.seen, self.waiting = len(chip.uart_out[1]), False
            body = smp_response(answer)
            if b"\x62rc\x00" not in body or b"\x63off" not in body:
                self.error = body.hex()
                return True
            at = body.index(b"\x63off") + 4
            head = body[at]
            size = {24: 1, 25: 2, 26: 4}.get(head & 31, 0)
            self.offset = int.from_bytes(body[at + 1:at + 1 + size], "big") if size else head
        if self.offset == len(self.image) or (self.stop_at is not None and self.offset >= self.stop_at):
            return True
        data = self.image[self.offset:self.offset + self.chunk]
        items = {"image": self.slot, "off": self.offset, "data": data}
        if self.offset == 0:
            items = {"image": self.slot, "off": 0, "len": len(self.image), "data": data}
        chip.uart_in[1] += smp(2, 1, 1, cbor_map(**items), self.sequence)
        self.sequence, self.waiting = self.sequence + 1, True
        return False


def recover(chip, image, stop_at=None):
    """Pin reset with the entry pin low, then an upload to the primary slot."""
    chip.entry_pin_low, chip.resetreas, chip.flash_ops = True, PIN_RESET, []
    chip.uart_out[1].clear()
    upload = Uploader(image, stop_at=stop_at)
    result = chip.run(until=upload, limit=20_000_000_000)
    expect(chip.logged("Enter the serial recovery mode"), "the bootloader did not enter its serial recovery")
    expect(result == "until" and upload.error is None, f"upload: {result}, {upload.error}, at {upload.offset}")
    expect(chip.uart_baud[1] == BAUD_1M, f"recovery rate register 0x{chip.uart_baud[1]:x}")
    pages = chip.touched()
    expect(pages and pages[0] >= PRIMARY and pages[-1] < SECONDARY,
           f"the upload touched 0x{pages[0]:x}..0x{pages[-1]:x}, not only the primary slot")


# ── Scenarios ────────────────────────────────────────────────────────

def installed(boot, image):
    chip = Gateway(boot + image)
    chip.uicr[0x200:0x208] = struct.pack("<2I", 18, 18)
    chip.watch(image)
    return chip


def scenario_first_start(boot, ours, _):
    """blank chip, first start: the UICR restart, our image runs"""
    chip = Gateway(boot + ours)
    chip.watch(ours)
    ours_runs(chip, "first start")
    expect(chip.entries[-1] == (1, 0), f"assumed hand-over state (masked, VTOR 0): {chip.entries}")
    expect(struct.unpack_from("<2I", chip.uicr, 0x200) == (18, 18), "P0.18 is not the reset pin")


def scenario_dirty_flash(boot, ours, _):
    """random bytes in the secondary slot, its trailer and the ZBOSS areas"""
    chip = installed(boot, ours)
    chip.flash[SECONDARY:] = random.Random(1).randbytes(0x100000 - SECONDARY)
    before = bytes(chip.flash)
    ours_runs(chip, "dirty flash")
    pages = chip.touched()
    expect(pages == list(range(NV, KEPT, 0x1000)), "our image did not erase exactly its journal region")
    expect(chip.flash[KEPT:] == before[KEPT:], "the trailer sector or the ZBOSS areas changed")
    expect(chip.flash[:NV] == before[:NV], "something below the journals changed")


def scenario_journals_survive_the_bootloader(boot, ours, _):
    """every byte value over the journals: the bootloader neither swaps nor erases"""
    chip = installed(boot, ours)
    for seed in range(8):
        chip.flash[NV:KEPT] = (random.Random(seed).randbytes(KEPT - NV) if seed < 6
                               else bytes([0, 0x5A][seed - 6:seed - 5]) * (KEPT - NV))
        before, chip.flash_ops, chip.log, chip.entries = bytes(chip.flash), [], [], []
        chip.resetreas = POWER_ON
        result = chip.run(until=lambda c: bool(c.entries))
        expect(result == "until" and chip.logged("Swap type: none"), f"pattern {seed}: {result} {chip.log}")
        expect(not chip.flash_ops and chip.flash == before, f"pattern {seed}: the bootloader wrote flash")


def scenario_soft_reset_ignores_the_entry_pin(boot, ours, _):
    """the entry pin counts only at a pin reset or power-on"""
    chip = installed(boot, ours)
    chip.entry_pin_low, chip.resetreas = True, SOFT_RESET
    ours_runs(chip, "soft reset with the pin low")
    expect(not chip.logged("serial recovery"), "recovery entered after a soft reset")


def scenario_front_end_trims(boot, ours, _):
    """FICR's front-end trims reach the RADIO right after its power cycle, +6 dBm at the antenna"""
    power, mode, txpower = 0xFFC, 0x510, 0x50C
    for trims in ((0xFFFFFFFF,) * 3, (0x11, 0x22, 0x33), (0xFFFFFFFF, 0x55, 0xFFFFFFFF)):
        chip = installed(boot, ours)
        chip.trims = trims
        ours_runs(chip, "trims")
        written = [(r, v) for r, v in zip((0x74C, 0x584, 0x588), trims) if v != 0xFFFFFFFF]
        start = [(power, 0), (power, 1), *written, (mode, 15)]
        expect(chip.radio[:len(start)] == start, f"trims {trims}: RADIO writes {chip.radio[:8]}")
        expect([v for r, v in chip.radio if r == power] == [0, 1], "the RADIO was power-cycled again")
        expect([v for r, v in chip.radio if r == txpower][-1] == 0xF0, "TXPOWER is not -16 dBm")


def scenario_install_and_return(boot, ours, theirs):
    """devbis's firmware -> ours -> devbis's, over the UART"""
    chip = installed(boot, theirs)
    chip.watch(ours)
    nvram = random.Random(7).randbytes(0x100000 - 0xF6000)
    chip.flash[0xF6000:] = nvram
    recover(chip, ours)
    expect(chip.flash[PRIMARY:PRIMARY + len(ours)] == ours, "the slot does not hold our image")
    chip.entry_pin_low, chip.resetreas, chip.log = False, PIN_RESET, []
    ours_runs(chip, "after the upload")
    chip.flash[NV:KEPT] = journals = random.Random(8).randbytes(KEPT - NV)
    recover(chip, ours)
    expect(chip.flash[NV:KEPT] == journals, "an update changed the journals")
    recover(chip, theirs)
    expect(chip.flash[NV:KEPT] == journals, "the way back changed the journals")
    expect(chip.flash[0xF6000:] == nvram, "the ZBOSS areas changed")
    chip.entry_pin_low, chip.resetreas, chip.log, chip.entries = False, PIN_RESET, [], []
    expect(chip.run(until=lambda c: bool(c.entries)) == "until", "devbis's firmware does not start again")


def power_cut(boot, ours, theirs, stop_at):
    chip = installed(boot, theirs)
    chip.watch(ours)
    recover(chip, ours, stop_at=stop_at)
    chip.entry_pin_low, chip.resetreas, chip.log, chip.entries = False, POWER_ON, [], []
    chip.run(limit=400_000_000, until=lambda c: bool(c.entries) or c.logged("Unable to find"))
    expect(not chip.entries and chip.logged("Unable to find bootable image"),
           f"a partial image was started or the bootloader hung: {chip.log}")
    chip.log = []
    recover(chip, ours)
    chip.entry_pin_low, chip.resetreas = False, PIN_RESET
    ours_runs(chip, "after the repeated upload")


def scenario_power_cut_early(boot, ours, theirs):
    """power lost at the start of the upload, then the upload repeated"""
    power_cut(boot, ours, theirs, 0x1000)


def scenario_power_cut_late(boot, ours, theirs):
    """power lost just before the end of the upload, then the upload repeated"""
    power_cut(boot, ours, theirs, len(ours) - 300)


def load(args):
    text = (args.release / HEX_NAME).read_bytes()
    theirs = (args.release / BIN_NAME).read_bytes()
    for name, data, digest in ((HEX_NAME, text, HEX_SHA256), (BIN_NAME, theirs, BIN_SHA256)):
        if hashlib.sha256(data).hexdigest() != digest:
            sys.exit(f"{name}: not the file of release 2.9.2-20251110")
    memory = nrf_release.parse_intel_hex(text.decode())
    boot = bytes(memory.get(a, 0xFF) for a in range(PRIMARY))
    ours = args.image.read_bytes()
    mcuboot_image.verify(ours)
    mcuboot_image.verify(theirs)
    return boot, ours, theirs


HEX_SHA256 = "3cdb1b5c6c244b5f49ce78ce2a0f0dcb7a4b8d7b6ab444165502f6b7ac9ebce9"
BIN_SHA256 = "b1968b2f5d8f92feb168e1d58bd7e426cdeecd8bafb459ee972cc4a15edc0f65"


def run_scenario(name, images):
    scenario = globals()[name]
    try:
        scenario(*images)
        return True, f"ok    {scenario.__doc__}"
    except Failure as error:
        return False, f"FAIL  {scenario.__doc__}: {error}"


def check(args):
    """An upload takes minutes (every byte is an interrupt): in parallel."""
    images = load(args)
    names = [name for name in globals() if name.startswith("scenario_")]
    passed = True
    with ProcessPoolExecutor(args.jobs) as pool:
        for future in as_completed([pool.submit(run_scenario, name, images) for name in names]):
            good, line = future.result()
            passed &= good
            print(line, flush=True)
    sys.exit(not passed)


def serve(args):
    """P0.22 low at a pin reset; the recovery UART on a pseudo terminal."""
    import pty
    import tty
    boot, ours, theirs = load(args)
    chip = installed(boot, theirs)
    chip.watch(ours)
    master, slave = pty.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    print(os.ttyname(slave), flush=True)
    chip.entry_pin_low, chip.resetreas = True, PIN_RESET
    sent = [0]

    def pump(c):
        try:
            c.uart_in[1] += os.read(master, 4096)
        except BlockingIOError:
            pass
        if len(c.uart_out[1]) > sent[0]:
            os.write(master, bytes(c.uart_out[1][sent[0]:]))
            sent[0] = len(c.uart_out[1])
        return bool(c.entries)

    def boot_again():
        # The reset command: the gateway has set the entry pin high by then.
        chip.entry_pin_low = False
        return chip.boot(until=pump, limit=1 << 60)

    result = chip.boot(until=pump, limit=1 << 60)
    while result == "sysreset" and not chip.entries:
        result = boot_again()
    expect(chip.entries, f"stopped: {result} {chip.log[-3:]}")
    print("our image started" if chip.flash[PRIMARY:PRIMARY + len(ours)] == ours else "another image started",
          "touched 0x%x..0x%x" % (chip.touched()[0], chip.touched()[-1]), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("command", choices=("check", "serve"))
    parser.add_argument("--release", type=Path, required=True)
    parser.add_argument("--image", type=Path, required=True)
    parser.add_argument("--jobs", type=int, default=6)
    args = parser.parse_args()
    {"check": check, "serve": serve}[args.command](args)


if __name__ == "__main__":
    main()
