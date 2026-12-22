#!/usr/bin/env python3
"""Run the UART installation of the GTW360 guide against the emulated board.

    guide.py --release DIR --image FILE.bin --client mcumgr-client --openwrt default.config

The shell blocks of section 2a are taken from the guide and run in busybox's
ash, with only the applets that the public OpenWrt image has
(`default.config` of a release of mrnman66/gtw360-openwrt-build). Only two
paths are replaced: /sys/class/gpio by a copy of its GPIO tree, /dev/ttymxc3
by the emulator's UART. The story: devbis's
firmware is on the chip; the bootloader is identified; the power fails in the
middle of the upload; everything is typed again; the image is uploaded,
checked and started.

Two things differ from a gateway, both because the emulator is slow: the
client gets longer timeouts (`list` hashes the whole image before it answers),
and waits until the bootloader listens.
`--client` is mcumgr-client v0.0.7 built for this computer (the release's
binary is for ARM). Linux only; needs busybox and emu.py's needs.
"""

import argparse
import fcntl
import multiprocessing
import os
import re
import signal
import struct
import subprocess
import sys
import tempfile
import termios
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import emu  # noqa: E402

GUIDE = HERE.parents[2] / "docs/book/src/platform-guides/gtw360.md"
IMAGE_NAME = "zrhp-ncp-nrf52840-gtw360-mcuboot.bin"
END = "--guide-block-done--"


def blocks(guide):
    """(install steps, steps after an interruption) of section 2a."""
    text = guide.read_text()
    section = text[text.index("## 2a. Install over the UART"):text.index("## 3. Is it alive?")]
    install, interrupted = section.split("### The upload was interrupted")

    def shell(part):
        return [re.sub(r"(?m)^   ", "", block) for block in re.findall(r"(?ms)^   ```sh\n(.*?)^   ```$", part)]

    return shell(install), shell(interrupted)


def applets(config):
    """busybox applets of an OpenWrt configuration that keeps the defaults."""
    text = config.read_text()
    assert "# CONFIG_BUSYBOX_CUSTOM is not set" in text
    enabled = {name.lower() for name in re.findall(r"(?m)^CONFIG_BUSYBOX_DEFAULT_(\w+)=y$", text)}
    host = subprocess.run(["busybox", "--list"], capture_output=True, text=True, check=True).stdout.split()
    return [name for name in host if name in enabled or name in ("[", "ash") or name == "test" and "test1" in enabled]


def board(root, release, image, pty_master, events):
    """The nRF52840: follows the GPIO files and the power file."""
    os.set_blocking(pty_master, False)
    boot, ours, theirs = emu.load(argparse.Namespace(release=release, image=image))
    chip = emu.installed(boot, theirs)
    gpio, ready, power = root / "gpio", root / "ready", root / "power"
    reset_line, entry = gpio / "zigbee-reset/value", gpio / "gpio644/direction"
    was_powered, progress, sent, checked = False, 0, 0, 0.0

    def running():
        return power.exists() and reset_line.read_text().strip() == "1"

    def step(c):
        nonlocal progress, sent, checked
        try:
            c.uart_in[1] += os.read(pty_master, 4096)
        except BlockingIOError:
            pass
        if len(c.uart_out[1]) > sent:
            os.write(pty_master, bytes(c.uart_out[1][sent:]))
            sent = len(c.uart_out[1])
        if not ready.exists() and c.inten.get(0x40028000, 0) and c.rx[1] and c.event == "sleep":
            ready.touch()
            events.put(("recovery", c.uart_baud[1]))
        if time.monotonic() - checked < 0.05:
            return False
        checked = time.monotonic()
        written = max((op[1] for op in c.flash_ops if op[0] == "write"), default=0)
        if written >= progress + 0x4000:
            progress = written
            events.put(("written", written))
        return not running() or emu.until_hello(c)

    while True:
        while not running():
            was_powered = was_powered and power.exists()
            time.sleep(0.02)
        chip.resetreas = emu.PIN_RESET if was_powered else emu.POWER_ON
        if not was_powered:
            chip.ram = bytes(len(chip.ram))
        was_powered = True
        chip.entry_pin_low = entry.read_text().strip() == "low"
        chip.log, chip.flash_ops, progress, sent = [], [], 0, 0
        chip.uart_out = {0: bytearray(), 1: bytearray()}
        chip.uart_in[1].clear()
        ready.unlink(missing_ok=True)
        result = chip.boot(until=step, limit=1 << 60)
        while result == "sysreset":
            chip.resetreas = emu.SOFT_RESET
            result = chip.boot(until=step, limit=1 << 60)
        ready.unlink(missing_ok=True)
        if emu.until_hello(chip):
            same = chip.flash[emu.PRIMARY:emu.PRIMARY + len(ours)] == ours
            events.put(("hello", same and chip.uart_baud[0] == emu.BAUD_115200))
            while running():
                time.sleep(0.05)
        elif result != "until":
            events.put(("stopped", f"{result} {chip.log[-2:]}"))
            while running():
                time.sleep(0.05)


class Shell:
    """One login on the gateway."""

    def __init__(self, root, pts):
        self.paths = {"/sys/class/gpio": str(root / "gpio"), "/dev/ttymxc3": pts}
        self.process = subprocess.Popen([str(root / "bin/ash")], cwd=root / "gateway", env={"PATH": str(root / "bin")},
                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                        text=True, start_new_session=True)

    def start(self, block):
        print("".join(f"$ {line}\n" for line in block.splitlines()), end="", flush=True)
        for path, stand_in in self.paths.items():
            block = block.replace(path, stand_in)
        self.process.stdin.write(block + f"echo {END}\n")
        self.process.stdin.flush()

    def finish(self):
        output = []
        for line in self.process.stdout:
            if END in line:
                break
            output.append(line)
        text = "".join(output).replace("\r", "\n")
        shown = [line for line in text.splitlines() if line.strip()]
        print("\n".join(shown[-24:]), flush=True)
        return text

    def run(self, block):
        self.start(block)
        return self.finish()

    def cut(self):
        os.killpg(self.process.pid, signal.SIGKILL)
        self.process.wait()


def expect(condition, message):
    if not condition:
        print(f"FAIL: {message}", flush=True)
        sys.exit(1)


def versions(output):
    return re.findall(r'"version": "([^"]*)"', output)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in ("release", "image", "client", "openwrt"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--guide", type=Path, default=GUIDE)
    args = parser.parse_args()
    install, interrupted = blocks(args.guide)
    expect(len(install) == 5 and len(interrupted) == 1, f"the guide's shell blocks changed: {install} {interrupted}")
    helpers, identify, upload, check, start = install
    expect(all(word in block for word, block in zip(("restart()", "boot low", "upload", " list", "boot high"), install)),
           "the guide's steps changed order")
    version = "%d.%d.%d" % struct.unpack_from("<BBH", args.image.read_bytes(), 20)

    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as directory:
        root = Path(directory)
        (root / "bin").mkdir()
        (root / "gateway").mkdir()
        for applet in applets(args.openwrt):
            (root / "bin" / applet).symlink_to("/usr/bin/busybox")
        (root / "gateway" / IMAGE_NAME).write_bytes(args.image.read_bytes())
        wrapper = root / "gateway/mcumgr-client"
        wrapper.write_text(f"#!{root}/bin/ash\nn=0\nwhile [ ! -e {root}/ready ] && [ $n -lt 120 ]; do\n"
                           f"  sleep 1; n=$((n+1))\ndone\n"
                           f"[ $1 = -t ] && shift 2\nexec {args.client.resolve()} -t 600 -u 20000 \"$@\"\n")
        wrapper.chmod(0o755)
        for name, label, base in (("gpiochip512", "209c000.gpio", 512), ("gpiochip640", "20ac000.gpio", 640)):
            (root / "gpio" / name).mkdir(parents=True)
            (root / "gpio" / name / "label").write_text(label + "\n")
            (root / "gpio" / name / "base").write_text(f"{base}\n")
        (root / "gpio/zigbee-reset").mkdir()
        # A file tree cannot create a line on export: it is exported already.
        (root / "gpio/gpio644").mkdir()

        def gateway_boots():
            (root / "gpio/zigbee-reset/value").write_text("1\n")
            (root / "gpio/gpio644/direction").write_text("in\n")
            (root / "power").touch()

        import pty
        import tty
        master, slave = pty.openpty()
        tty.setraw(slave)
        events = multiprocessing.get_context("fork").Queue()
        gateway_boots()
        chip = multiprocessing.get_context("fork").Process(
            target=board, args=(root, args.release, args.image, master, events), daemon=True)
        chip.start()
        # Fork first, threads later: this one only stops a run that hangs.
        watchdog = threading.Timer(7200, lambda: os._exit(2))
        watchdog.daemon = True
        watchdog.start()

        shell = Shell(root, os.ttyname(slave))
        shell.run(helpers)
        expect(versions(shell.run(identify)) == ["2.9.2"], "devbis's firmware was not listed")
        shell.start(upload)
        while True:
            kind, value = events.get()
            expect(kind in ("recovery", "written"), f"{kind} {value} during the upload")
            if kind == "written" and value > 0x40000:
                break
        (root / "power").unlink()
        shell.cut()
        # The killed client had the port exclusively; a gateway forgets that.
        fcntl.ioctl(slave, termios.TIOCNXCL)
        print(f"\n*** power cut with the image written up to 0x{value:x} ***\n", flush=True)
        time.sleep(1)
        gateway_boots()

        shell = Shell(root, os.ttyname(slave))
        shell.run(helpers)
        output = shell.run(interrupted[0])
        expect(re.search(r'"images": \[\s*\]', output) and not versions(output), "expected an empty list")
        shell.run(upload)
        expect(versions(shell.run(check)) == [version], f"version {version} was not listed after the upload")
        while not events.empty():
            events.get()
        shell.run(start)
        kind, value = events.get(timeout=1800)
        expect((kind, value) == ("hello", True), f"the image did not start: {kind} {value}")
        shell.cut()
        chip.terminate()
        print(f"ok    the guide's commands, with a power cut: zigbee-rs {version} runs", flush=True)


if __name__ == "__main__":
    main()
