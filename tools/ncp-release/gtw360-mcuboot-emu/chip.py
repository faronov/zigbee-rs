"""A small nRF52840 for the GTW360 bootloader checks (emu.py): the Cortex-M4
of Unicorn plus the peripherals that MCUboot and the NCP's start-up use.

Modelled: NVIC (priorities, PRIMASK, BASEPRI, tail exceptions one by one),
SVC/PendSV, NVMC with AND-only writes, page and partial erase, every access
checked and logged; UICR, FICR, CLOCK, POWER (RESETREAS), WDT presence,
RTC0/1, TIMER0/1 capture, UARTE0/1 with EasyDMA, RNG, ECB, GPIO inputs, the
CryptoCell's SHA-256 engine (its ECDSA is computed in Python by emu.py).
Not modelled: RADIO beyond its DISABLED state, PPI except UARTE0 RXDRDY ->
TIMER1 COUNT, timing (one instruction is one cycle-ish tick).
"""

import hashlib
import struct

from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes
from unicorn import (UC_ARCH_ARM, UC_HOOK_CODE, UC_HOOK_INTR, UC_HOOK_MEM_INVALID, UC_HOOK_MEM_WRITE,
                     UC_MODE_MCLASS, UC_MODE_THUMB, Uc, UcError)
from unicorn.arm_const import (
    UC_ARM_REG_BASEPRI, UC_ARM_REG_CONTROL, UC_ARM_REG_LR, UC_ARM_REG_MSP, UC_ARM_REG_PC, UC_ARM_REG_PRIMASK,
    UC_ARM_REG_PSP, UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_R12, UC_ARM_REG_SP,
    UC_ARM_REG_XPSR, UC_CPU_ARM_CORTEX_M4)

FLASH, RAM = 0x100000, 0x40000
SLICE = 400
SHA_IV = [0x6A09E667, 0xBB67AE85, 0x3C6EF372, 0xA54FF53A, 0x510E527F, 0x9B05688C, 0x1F83D9AB, 0x5BE0CD19]
CALLER = [UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_R12, UC_ARM_REG_LR]


class Chip:
    def __init__(self, flash: bytes, resetreas: int = 0, entry_pin_low: bool = False):
        self.flash = bytearray(flash.ljust(FLASH, b"\xff"))
        self.uicr = bytearray(b"\xff" * 0x1000)
        self.ram = bytes(RAM)
        self.resetreas = resetreas
        self.entry_pin_low = entry_pin_low
        self.flash_ops = []      # ("erase", page) / ("write", address, size)
        self.hooks = {}          # address -> callback(chip)
        self.uart_out = {0: bytearray(), 1: bytearray()}
        self.uart_baud = {}
        self.uart_in = {0: bytearray(), 1: bytearray()}
        self.gpio_writes = set()
        self.writes = {}         # last value of every peripheral register
        self.boots = 0
        self.faults = []

    # ── Core ─────────────────────────────────────────────────────────

    def _start(self):
        self.boots += 1
        self.r, self.ev, self.inten = {}, {}, {}
        self.enabled, self.pending, self.prio = set(), set(), {}
        self.active, self.stop, self.wen, self.fix, self.partial = [], None, 0, [], {}
        self.rtc = {0x4000B000: [False, 0.0], 0x40011000: [False, 0.0]}
        self.ticks, self.count1, self.sha_total, self.shcsr = 0, 0, b"", 0
        self.rx = {0: None, 1: None}
        self.lfclk = self.hfclk = self.slept = False
        uc = self.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        uc.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        uc.mem_map(0, FLASH)
        uc.mem_write(0, bytes(self.flash))
        uc.mem_map(0x20000000, RAM)
        uc.mem_write(0x20000000, self.ram)
        ficr = bytearray(b"\xff" * 0x1000)
        struct.pack_into("<2I", ficr, 0x10, 4096, 256)
        struct.pack_into("<2I", ficr, 0x60, 0x01020304, 0x05060708)
        struct.pack_into("<5I", ficr, 0x100, 0x52840, 0x41414430, 0x2004, 256, 1024)
        struct.pack_into("<2I", ficr, 0x130, 8, 3)
        uc.mem_map(0x10000000, 0x2000)
        uc.mem_write(0x10000000, bytes(ficr))
        uc.mem_write(0x10001000, bytes(self.uicr))
        for base, size in ((0x40000000, 0x30000), (0x50000000, 0x1000), (0x5002A000, 0x2000),
                           (0xE0000000, 0x100000)):
            uc.mmio_map(base, size, self._read, base, self._write, base)
        uc.hook_add(UC_HOOK_MEM_WRITE, self._nvm_write, None, 0, FLASH - 1)
        uc.hook_add(UC_HOOK_MEM_WRITE, self._nvm_write, None, 0x10000000, 0x10001FFF)
        uc.hook_add(UC_HOOK_MEM_INVALID, self._invalid)
        uc.hook_add(UC_HOOK_INTR, self._interrupt)
        # WFI halts Unicorn's CPU for good. The bootloader's become NOPs that
        # end the slice (nothing reads its code as data; the image, which it
        # hashes, waits with WFE).
        at = -1
        while (at := self.flash.find(b"\x30\xbf", at + 1, 0xC000)) >= 0:
            if at % 2 == 0:
                uc.mem_write(at, b"\x00\xbf")
                uc.hook_add(UC_HOOK_CODE, self._wfi, None, at + 2, at + 2)
        for address, callback in self.hooks.items():
            uc.hook_add(UC_HOOK_CODE, lambda *_, cb=callback: cb(self), None, address, address)

    def _wfi(self, uc, _address, _size, _):
        if not self.slept:
            self.event, self.slept = "sleep", True
            uc.emu_stop()

    def reg(self, which, value=None):
        if value is None:
            return self.uc.reg_read(which)
        self.uc.reg_write(which, value)
        return value

    def halt(self, why):
        self.stop = self.stop or why
        self.uc.emu_stop()

    def boot(self, limit=2_000_000_000, until=None):
        """Run from reset until `until(chip)`, a stop or `limit` instructions."""
        self._start()
        self.vtor = 0
        sp, pc = struct.unpack_from("<2I", self.flash)
        self.reg(UC_ARM_REG_MSP, sp)
        self.reg(UC_ARM_REG_SP, sp)
        done = 0
        while self.stop is None and done < limit:
            self.event = None
            try:
                # Something is pending but masked (WFI under PRIMASK): it must
                # preempt right where the mask goes, not a slice later.
                masked = self.pending and self._deliverable(ignore_primask=True) is not None
                self.uc.emu_start(pc | 1, 0xFFFFFFFE, count=1 if masked else SLICE)
            except UcError as error:
                at = self.reg(UC_ARM_REG_PC)
                # WFE ends emu_start with an error behind the instruction.
                if bytes(self.uc.mem_read((at & ~1) - 2, 2)) == b"\x20\xbf":
                    self.event = "sleep"
                if self.event is None and self.stop is None:
                    self.stop = f"{error} at 0x{self.reg(UC_ARM_REG_PC):x}, lr 0x{self.reg(UC_ARM_REG_LR):x}"
                    break
            if self.event != "sleep":
                self.slept = False
            done += SLICE
            self._advance(SLICE)
            pc = self.reg(UC_ARM_REG_PC)
            if self.stop:
                break
            if self.event == "exit":
                pc = self._leave()
            elif self.event == "svc":
                pc = self._enter(11, pc)
                continue
            elif self.event == "sleep":
                while not self._deliverable(ignore_primask=True) and self.stop is None and done < limit:
                    self._advance(2000)
                    done += 2000
                    if until and until(self):
                        self.stop = "until"
            number = self._deliverable()
            if number is not None and self.stop is None:
                self.pending.discard(number)
                pc = self._enter(number, pc)
            if until and until(self):
                self.stop = self.stop or "until"
        self.ram = bytes(self.uc.mem_read(0x20000000, RAM))
        if self.stop == "sysreset":
            self.resetreas |= 4
        return self.stop or "limit"

    def run(self, max_resets=6, **kwargs):
        for _ in range(max_resets):
            result = self.boot(**kwargs)
            if result != "sysreset":
                return result
        return "reset loop"

    # ── Exceptions ───────────────────────────────────────────────────

    def _priority(self, number):
        return self.prio.get(number, 0) & 0xE0

    def _deliverable(self, ignore_primask=False):
        for base in (0x40000000,):
            self._levels(base)
        if self.reg(UC_ARM_REG_PRIMASK) & 1 and not ignore_primask:
            return None
        limit = min([self._priority(n) for n in self.active], default=0x100)
        basepri = self.reg(UC_ARM_REG_BASEPRI) & 0xE0
        if basepri:
            limit = min(limit, basepri)
        ready = [n for n in self.pending if n < 16 or n in self.enabled]
        ready = [n for n in ready if self._priority(n) < limit]
        return min(ready, key=lambda n: (self._priority(n), n), default=None)

    def _levels(self, _):
        """Pend every interrupt whose event and enable bit are both set."""
        for base, bits in self.inten.items():
            number = 16 + ((base >> 12) & 0x3F)
            if any(self.ev.get(base + 0x100 + 4 * bit) for bit in range(32) if bits >> bit & 1):
                if number not in self.active:
                    self.pending.add(number)

    def _enter(self, number, pc):
        control = self.reg(UC_ARM_REG_CONTROL)
        thread_psp = not self.active and control & 2
        sp = self.reg(UC_ARM_REG_PSP) if thread_psp else self.reg(UC_ARM_REG_SP)
        xpsr = self.reg(UC_ARM_REG_XPSR)
        padded = sp & 4
        frame = [self.reg(r) for r in CALLER] + [pc & ~1, (xpsr & ~0x3FF) | 1 << 24 | (0x200 if padded else 0)
                                                 | (self.active[-1] if self.active else 0)]
        sp = (sp - 32 - (4 if padded else 0)) & 0xFFFFFFFF
        self.uc.mem_write(sp, struct.pack("<8I", *frame))
        if thread_psp:
            self.reg(UC_ARM_REG_PSP, sp)
            msp = self.reg(UC_ARM_REG_MSP)
        else:
            msp = sp
        code = 0xFFFFFFF1 if self.active else (0xFFFFFFFD if thread_psp else 0xFFFFFFF9)
        self.active.append(number)
        self.reg(UC_ARM_REG_XPSR, 1 << 24 | number)
        self.reg(UC_ARM_REG_MSP, msp)
        self.reg(UC_ARM_REG_SP, msp)
        self.reg(UC_ARM_REG_LR, code)
        return struct.unpack("<I", self.uc.mem_read(self.vtor + 4 * number, 4))[0]

    def _leave(self):
        code = self.exit_code
        self.active.pop()
        psp = code & 4
        sp = self.reg(UC_ARM_REG_PSP) if psp else self.reg(UC_ARM_REG_SP)
        frame = struct.unpack("<8I", self.uc.mem_read(sp, 32))
        msp = self.reg(UC_ARM_REG_SP)
        sp = sp + 32 + (4 if frame[7] & 0x200 else 0)
        self.reg(UC_ARM_REG_XPSR, frame[7] & ~0x3FF | (self.active[-1] if self.active else 0))
        if psp:
            self.reg(UC_ARM_REG_MSP, msp)
            self.reg(UC_ARM_REG_PSP, sp)
            self.reg(UC_ARM_REG_CONTROL, self.reg(UC_ARM_REG_CONTROL) | 2)
        else:
            self.reg(UC_ARM_REG_MSP, sp)
        self.reg(UC_ARM_REG_SP, sp)
        for register, value in zip(CALLER, frame):
            self.reg(register, value)
        return frame[6]

    def _interrupt(self, _uc, number, _):
        pc = self.reg(UC_ARM_REG_PC)
        if number == 2:
            self.event = "svc"
        elif number == 8:
            self.event, self.exit_code = "exit", pc | 0xFFFFFF01 if pc < 0xFFFFFF00 else pc | 1
            self.exit_code = self.reg(UC_ARM_REG_LR) if self.reg(UC_ARM_REG_LR) >= 0xFFFFFF00 else self.exit_code
        elif number in (0x10001, 0x10002, 0x10003):
            self.event = "sleep"
        else:
            self.faults.append((number, pc))
            self.stop = f"exception {number} at 0x{pc:x}, lr 0x{self.reg(UC_ARM_REG_LR):x}"
        self.uc.emu_stop()

    def _invalid(self, _uc, _kind, address, _size, _value, _):
        if address >= 0xFFFFFF00:
            self.event, self.exit_code = "exit", address | 1
            return False
        self.stop = f"bad access to 0x{address:x} at 0x{self.reg(UC_ARM_REG_PC):x}"
        return False

    # ── Non-volatile memory ──────────────────────────────────────────

    def _nvm_write(self, _uc, _kind, address, size, value, _):
        if self.wen != 1:
            self.halt(f"flash write to 0x{address:x} without WEN at 0x{self.reg(UC_ARM_REG_PC):x}")
            return
        acl = self.r.get(0x4001E808, 0) & 2 and address < self.r.get(0x4001E804, 0)
        if acl:
            self.halt(f"write into the protected bootloader at 0x{address:x}")
            return
        store, base = (self.flash, 0) if address < FLASH else (self.uicr, 0x10001000)
        at = address - base
        old = int.from_bytes(store[at:at + size], "little")
        data = (old & value & (1 << 8 * size) - 1).to_bytes(size, "little")
        store[at:at + size] = data
        self.fix.append((address, data))
        if address < FLASH:
            self.flash_ops.append(("write", address, size))

    def _settle(self):
        for address, data in self.fix:
            self.uc.mem_write(address, data)
        self.fix.clear()

    def _erase(self, page):
        if self.r.get(0x4001E808, 0) & 2 and page < self.r.get(0x4001E804, 0):
            self.halt(f"erase of the protected bootloader at 0x{page:x}")
            return
        self.flash[page:page + 4096] = b"\xff" * 4096
        self.uc.mem_write(page, b"\xff" * 4096)
        self.flash_ops.append(("erase", page))

    # ── Peripherals ──────────────────────────────────────────────────

    def _advance(self, instructions):
        self.ticks += instructions
        for base, state in self.rtc.items():
            if state[0]:
                before = int(state[1])
                state[1] += instructions * 32768 / 64e6 * 8
                after = int(state[1])
                for index in range(4):
                    compare = self.r.get(base + 0x540 + 4 * index)
                    if compare is not None and before < compare <= after:
                        self.ev[base + 0x140 + 4 * index] = 1
                if after >= 1 << 24:
                    state[1] -= 1 << 24
                    self.ev[base + 0x104] = 1
        for index, base in ((0, 0x40002000), (1, 0x40028000)):
            # MCUboot's recovery loop reads, then sleeps with WFI: a last byte
            # between the two would wait for the client's retry. The host here
            # is slower than that loop.
            if index == 0 or self.event == "sleep":
                self._receive(index, base)

    def _receive(self, index, base):
        while self.rx[index] and self.uart_in[index]:
            pointer, size, got = self.rx[index]
            self.uc.mem_write(pointer + got, bytes(self.uart_in[index][:1]))
            del self.uart_in[index][:1]
            got += 1
            self.ev[base + 0x108] = 1
            if index == 0:
                self.count1 += 1
            if got < size:
                self.rx[index] = (pointer, size, got)
                continue
            self.r[base + 0x53C] = got
            self.ev[base + 0x110] = 1
            self.rx[index] = None
            if self.r.get(base + 0x200, 0) & 1 << 5:
                self._start_rx(index, base)
            break

    def _start_rx(self, index, base):
        self.rx[index] = (self.r.get(base + 0x534, 0), self.r.get(base + 0x538, 0), 0)
        self.ev[base + 0x14C] = 1

    def _read(self, _uc, offset, size, base):
        address = base + offset
        word = address & ~3
        block = word & ~0xFFF
        value = self.r.get(word, 0)
        if word in (0x4001E400, 0x4001E408):
            self._settle()
            value = 1
        elif word == 0x40000400:
            value = self.resetreas
        elif word == 0x4000040C:
            value = 0x10001 if self.hfclk else 0
        elif word == 0x40000418:
            value = (0x10000 if self.lfclk else 0) | self.r.get(0x40000518, 0)
        elif block in self.rtc and word & 0xFFF == 0x504:
            self.rtc[block][1] += 0.02 if self.rtc[block][0] else 0
            value = int(self.rtc[block][1])
        elif word == 0x50000510:
            value = 0 if self.entry_pin_low else 1 << 22
        elif word == 0x4000D508:
            value = hashlib.sha256(struct.pack("<I", self.ticks + len(self.writes))).digest()[self.ticks % 32]
            self.ticks += 1
        elif word == 0x4000D100:
            value = 1
        elif word == 0x40001550:
            value = 0
        elif word == 0x5002BA00:
            value = 0xFFFFFFFF
        elif word == 0xE000ED08:
            value = self.vtor
        elif word == 0xE000ED04:
            value = self.active[-1] if self.active else 0
        elif word == 0xE000ED90:
            value = 0x800
        elif 0x100 <= word & 0xFFF < 0x180 and word < 0x50000000:
            value = self.ev.get(word, 0)
        elif word & 0xFFF in (0x304, 0x308) and word < 0x50000000:
            value = self.inten.get(block, 0)
        elif 0xE000E100 <= word < 0xE000E180:
            value = sum(1 << i for i in range(32) if 16 + 8 * (word - 0xE000E100) + i in self.enabled)
        return value >> 8 * (address & 3) & (1 << 8 * size) - 1

    def _write(self, _uc, offset, size, value, base):
        address = base + offset
        block, register = address & ~0xFFF, address & 0xFFF
        self.writes[address] = value
        if base == 0xE0000000:
            self._write_core(address, size, value)
            return
        if base == 0x5002A000:
            self._write_cryptocell(address, value)
            return
        if base == 0x50000000:
            self.gpio_writes.add((address, value))
            self.r[address] = value
            return
        if 0x100 <= register < 0x180:
            self.ev[address] = value
            return
        if register == 0x304 and block != 0x4001E000:
            self.inten[block] = self.inten.get(block, 0) | value
            return
        if register == 0x308 and block != 0x4001E000:
            self.inten[block] = self.inten.get(block, 0) & ~value
            return
        if register < 0x100:
            self._task(block, register)
            return
        if address == 0x40000400:
            self.resetreas &= ~value
            return
        if block == 0x4001E000:
            self._settle()
            if register == 0x504:
                self.wen = value
            elif register in (0x508, 0x510, 0x518):
                if self.wen != 2:
                    self.halt(f"erase of 0x{value:x} without EEN")
                elif register == 0x518:
                    self.partial[value] = self.partial.get(value, 0) + self.r.get(0x4001E51C, 10)
                    if self.partial[value] >= 85:
                        del self.partial[value]
                        self._erase(value)
                else:
                    self._erase(value)
        self.r[address] = value

    def _task(self, block, register):
        if block == 0x40000000:
            if register == 0x000:
                self.hfclk, self.ev[0x40000100] = True, 1
            elif register == 0x004:
                self.hfclk = False
            elif register == 0x008:
                # A start while LFCLK runs gives no event: the worst case.
                if not self.lfclk:
                    self.lfclk, self.ev[0x40000104] = True, 1
            elif register == 0x00C:
                self.lfclk = False
        elif block in self.rtc:
            state = self.rtc[block]
            if register == 0:
                state[0] = True
            elif register == 4:
                state[0] = False
            elif register == 8:
                state[1] = 0.0
        elif block in (0x40002000, 0x40028000):
            index = int(block == 0x40028000)
            if register == 0x008:
                size = self.r.get(block + 0x548, 0)
                self.uart_out[index] += self.uc.mem_read(self.r.get(block + 0x544, 0), size)
                self.uart_baud[index] = self.r.get(block + 0x524)
                self.r[block + 0x54C] = size
                # ENDTX -> STOPTX is a short in Zephyr's driver.
                for event in (0x150, 0x120, 0x11C, 0x158):
                    self.ev[block + event] = 1
            elif register == 0x00C:
                self.ev[block + 0x158] = 1
            elif register == 0x000:
                self._start_rx(index, block)
            elif register == 0x004:
                self.rx[index], self.ev[block + 0x144] = None, 1
        elif block in (0x40008000, 0x40009000) and 0x40 <= register < 0x58:
            self.r[block + 0x540 + register - 0x40] = (self.ticks if block == 0x40008000 else self.count1) & 0xFFFFFFFF
        elif block == 0x40009000 and register == 0x00C:
            self.count1 = 0
        elif block == 0x4000E000 and register == 0:
            pointer = self.r.get(0x4000E504, 0)
            data = bytes(self.uc.mem_read(pointer, 32))
            cipher = Cipher(algorithms.AES(data[:16]), modes.ECB()).encryptor()
            self.uc.mem_write(pointer + 32, cipher.update(data[16:]))
            self.ev[0x4000E100] = 1

    def _write_core(self, address, size, value):
        if address == 0xE000ED0C:
            if value >> 16 == 0x5FA and value & 4:
                self.halt("sysreset")
        elif address == 0xE000ED08:
            self.vtor = value
        elif address == 0xE000ED04:
            if value & 1 << 28:
                self.pending.add(14)
            if value & 1 << 27:
                self.pending.discard(14)
        elif 0xE000E100 <= address < 0xE000E120 or 0xE000E180 <= address < 0xE000E1A0 \
                or 0xE000E200 <= address < 0xE000E220 or 0xE000E280 <= address < 0xE000E2A0:
            kind = address & 0x380
            for bit in range(32):
                if value >> bit & 1:
                    number = 16 + 8 * (address & 0x1C) + bit
                    if kind == 0x100:
                        self.enabled.add(number)
                    elif kind == 0x180:
                        self.enabled.discard(number)
                    elif kind == 0x200:
                        self.pending.add(number)
                    else:
                        self.pending.discard(number)
        elif 0xE000E400 <= address < 0xE000E500:
            for i in range(size):
                self.prio[16 + address - 0xE000E400 + i] = value >> 8 * i & 0xFF
        elif 0xE000ED18 <= address < 0xE000ED24:
            for i in range(size):
                self.prio[4 + address - 0xE000ED18 + i] = value >> 8 * i & 0xFF
        else:
            self.r[address] = value

    def _write_cryptocell(self, address, value):
        self.r[address] = value
        if address == 0x5002B7C8 and value == 4:
            # HASH_PAD_CFG.DO_PAD: the driver finishes a message that ended
            # with a full block, as it does for every image of n * 64 bytes.
            for i, word in enumerate(struct.unpack(">8I", hashlib.sha256(self.sha_total).digest())):
                self.r[0x5002B640 + 4 * i] = word
            self.sha_total = b""
            return
        if address != 0x5002BC2C:
            return
        state = [self.r.get(0x5002B640 + 4 * i, 0) for i in range(8)]
        if state == SHA_IV:
            self.sha_total = b""
        self.sha_total += bytes(self.uc.mem_read(self.r[0x5002BC28], value & 0xFFFF))
        if self.r.get(0x5002B684) == 1:  # hardware padding: the last chunk
            state = struct.unpack(">8I", hashlib.sha256(self.sha_total).digest())
            self.sha_total = b""
        else:
            # Not the real intermediate state, only a value that is not the IV.
            state = [len(self.sha_total) & 0xFFFFFFFF or 1] * 8
        for i, word in enumerate(state):
            self.r[0x5002B640 + 4 * i] = word
