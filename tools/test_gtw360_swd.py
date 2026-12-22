"""tools/ncp-release/gtw360-swd.sh against a stub OpenOCD: whatever is wrong
beforehand, the chip is never erased nor written."""

import hashlib
import os
import shutil
import stat
import subprocess
import tempfile
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parent / "ncp-release/gtw360-swd.sh"
DESTRUCTIVE = ("mass_erase", "nrf52_recover", "write_image", "fillw", "flash erase")

# Logs every command, plays a chip from $STUB/{flash,uicr}, and fails, like
# OpenOCD, at the first command that contains $STUB_FAIL.
STUB = r'''#!/usr/bin/env python3
import os, sys
from pathlib import Path
stub = Path(os.environ["STUB"])
flash, uicr = (stub / "flash").read_bytes(), (stub / "uicr").read_bytes()
mode = os.environ.get("STUB_MODE", "")
ficr = os.environ.get("STUB_FICR", "00052840")
args, log = sys.argv[1:], open(stub / "log", "a")
for flag, command in zip(args[::2], args[1::2]):
    print(flag, command, file=log, flush=True)
    if os.environ.get("STUB_FAIL") and os.environ["STUB_FAIL"] in command:
        sys.exit(f"Error: {command}")
    word = command.split()
    if command == "init" and mode == "locked":
        print("nRF52 device has AP lock engaged (see UICR APPROTECT register)", file=sys.stderr)
        if "nrf52_recover" not in " ".join(args):
            sys.exit(1)
    elif word[0] == "mdw":
        value = {"0x10000100": ficr + " 41414430", "0x40000640": "00000001",
                 "0x10001304": uicr[0x304:0x308][::-1].hex()}[word[1]]
        print(f"{word[1]}: {value} ", file=sys.stderr)
    elif word[0] == "dump_image":
        data = {0: flash, 0x10001000: uicr}[int(word[2], 16)][:int(word[3], 16)]
        if mode == "short" and "flash" in word[1] or mode == "short-uicr" and "uicr" in word[1]:
            data = data[:-4]
        if mode == "differ" and "-2" in word[1]:
            data = data[:100] + b"\x55" + data[101:]
        Path(word[1]).write_bytes(data)
    elif word[:2] == ["flash", "write_image"]:
        name = word[3] if word[2] == "erase" else word[2]
        (stub / f"written-{name}").write_bytes(Path(name).read_bytes())
    elif word[0] == "verify_image" and mode != "unverified":
        print("verified 100 bytes in 0.1s (100 KiB/s)", file=sys.stderr)
    elif command == "exit":
        sys.exit(0)
'''


def shells():
    found = [["sh"]] + [[s] for s in ("dash", "bash") if shutil.which(s)]
    return found + ([["busybox", "sh"]] if shutil.which("busybox") else [])


class Swd(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory(prefix="gtw360 swd ")  # with spaces
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name).resolve()
        self.shell = ["sh"]
        (self.root / "bin").mkdir()
        openocd = self.root / "bin/openocd"
        openocd.write_text(STUB)
        openocd.chmod(0o755)
        self.flash = bytes.fromhex("00040020 01020000") + os.urandom(4096) + b"\xff" * (0x100000 - 4104)
        self.uicr = b"\xff" * 0x304 + bytes.fromhex("fdffffff")
        (self.root / "flash").write_bytes(self.flash)
        (self.root / "uicr").write_bytes(self.uicr)
        self.hex = self.root / "image file.hex"
        self.hex.write_text(":00000001FF\n")
        self.digest = hashlib.sha256(self.hex.read_bytes()).hexdigest()
        self.hash = ["--sha256", self.digest]

    def run_script(self, *args, **env):
        (self.root / "log").write_text("")
        env = {**os.environ, "STUB": str(self.root), "PATH": f"{self.root / 'bin'}:{os.environ['PATH']}",
               **{key: str(value) for key, value in env.items()}}
        env.pop("INTERFACE", None)
        result = subprocess.run([*self.shell, str(SCRIPT), *map(str, args)], cwd=self.root, env=env,
                                capture_output=True, text=True)
        self.log = (self.root / "log").read_text()
        return result

    def make_backup(self):
        result = self.run_script("backup")
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        backup = self.root / result.stdout.strip().splitlines()[-1].removeprefix("BACKUP OK: ")
        self.assertTrue(backup.is_dir())
        # The next one must not fall into the same second.
        moved = self.root / f"backup {len(list(self.root.glob('backup *')))}"
        backup.rename(moved)
        return moved

    def refused(self, *args, erased=False, **env):
        result = self.run_script(*args, **env)
        with self.subTest(shell=self.shell, args=args, env=env):
            self.assertNotEqual(result.returncode, 0, result.stdout)
            self.assertIn("STOP:", result.stderr)
            self.assertNotIn("OK:", result.stdout)
            self.assertNotIn("INSTALLED", result.stdout)
            self.assertNotIn("RESTORED", result.stdout)
            if not erased:
                self.assertIn("Nothing was erased", result.stderr)
                for command in DESTRUCTIVE:
                    self.assertNotIn(command, self.log)
        return result

    def every_shell(self):
        for self.shell in shells():
            yield

    def damaged(self, backup, change):
        copy = Path(tempfile.mkdtemp(dir=self.root)) / "copy"
        shutil.copytree(backup, copy)
        for path in copy.iterdir():
            path.chmod(path.stat().st_mode | stat.S_IWUSR)
        change(copy)
        return copy

    def bad_backups(self, backup):
        def flip(name):
            def change(d):
                data = bytearray((d / name).read_bytes())
                data[0x200] ^= 1
                (d / name).write_bytes(data)
            return change

        def both(content):
            return lambda d: [(d / f"flash-{i}.bin").write_bytes(content) for i in (1, 2)]

        def shorten(name):
            return lambda d: (d / name).write_bytes((d / name).read_bytes()[:-1])

        changes = [flip("flash-2.bin"), flip("uicr-2.bin"), shorten("flash-1.bin"), shorten("flash-2.bin"),
                   shorten("uicr-1.bin"), shorten("uicr-2.bin"), both(b"\xff" * 0x100000), both(bytes(0x100000)),
                   both(self.flash[:-1]), both(self.flash[:-1] + b"\0"), lambda d: (d / "COMPLETE").unlink(),
                   lambda d: (d / "COMPLETE").write_text("")]
        changes += [lambda d, n=n: (d / n).unlink() for n in ("flash-1.bin", "flash-2.bin", "uicr-1.bin", "uicr-2.bin")]
        if os.geteuid():
            changes += [lambda d: (d / "flash-1.bin").chmod(0)]
        return [self.damaged(backup, change) for change in changes]

    def test_backup_install_and_restore(self):
        for _ in self.every_shell():
            backup = self.make_backup()
            self.assertEqual((backup / "flash-1.bin").read_bytes(), self.flash)
            self.assertEqual((backup / "uicr-2.bin").read_bytes(), self.uicr)
            result = self.run_script("install", self.hex, backup, *self.hash)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual((self.root / "written-image.hex").read_bytes(), self.hex.read_bytes())
            # The I/O voltage goes back between the erase and the image.
            order = [self.log.index(c) for c in ("nrf5 mass_erase", "fillw 0x10001304 0xfffffffd 1", "write_image")]
            self.assertEqual(order, sorted(order))
            result = self.run_script("restore", backup)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual((self.root / "written-flash.bin").read_bytes(), self.flash)
            self.assertEqual((self.root / "written-uicr.bin").read_bytes(), self.uicr)
            self.assertIn("verify_image uicr.bin 0x10001000 bin", self.log)
            result = self.run_script("update", self.hex, *self.hash)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertNotIn("mass_erase", self.log)
            self.assertEqual(list(self.root.glob("*.tmp")), [])

    def test_the_default_io_voltage_needs_no_write(self):
        (self.root / "uicr").write_bytes(b"\xff" * 0x308)
        result = self.run_script("install", self.hex, self.make_backup(), *self.hash)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn("fillw", self.log)

    def test_after_a_failed_install_the_voltage_comes_from_the_backup(self):
        backup = self.make_backup()
        self.refused("install", self.hex, backup, *self.hash, erased=True, STUB_FAIL="write_image")
        (self.root / "uicr").write_bytes(b"\xff" * 0x308)  # what the erase left
        result = self.run_script("install", self.hex, backup, *self.hash)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("fillw 0x10001304 0xfffffffd 1", self.log)

    def test_no_erase_without_a_good_backup(self):
        backup = self.make_backup()
        bad = [self.root / "gtw360-backup-DATE", self.root / "backup 9", self.root / "flash", "", self.root]
        bad += self.bad_backups(backup)
        for _ in self.every_shell():
            for directory in bad:
                self.refused("restore", directory)
                self.refused("install", self.hex, directory, *self.hash)
            self.refused("restore")
            self.refused("restore", backup, "extra")
            self.refused("install", self.hex, *self.hash)
            self.refused("install", self.hex, backup, "--accept-loss", *self.hash)

    def test_no_erase_without_the_right_image(self):
        backup = self.make_backup()
        other = self.root / "other.hex"
        other.write_text(":00000001FF\n:00000001FF\n")
        not_hex = self.root / "image.bin"
        not_hex.write_bytes(b"MZ")
        for _ in self.every_shell():
            for loss in ([backup], ["--accept-loss"]):
                self.refused("install", self.root / "no.hex", *loss, *self.hash)
                self.refused("install", other, *loss, *self.hash)
                self.refused("install", self.hex, *loss)  # no SHA256SUMS
                self.refused("install", self.hex, *loss, "--sha256", "HASH")
                self.refused("install", self.hex, *loss, "--sha256")
                self.refused("install", not_hex, *loss, "--sha256", hashlib.sha256(b"MZ").hexdigest())
            self.refused("update", other, *self.hash)
            self.refused("install")

    def test_the_hash_from_sha256sums(self):
        image = self.root / "image.hex"
        image.write_bytes(self.hex.read_bytes())
        sums = self.root / "SHA256SUMS"
        for _ in self.every_shell():
            sums.write_text(f"{'0' * 64}  image.hex.old\n{self.digest}  image.hex\n")
            self.assertEqual(self.run_script("install", image, "--accept-loss").returncode, 0)
            sums.write_text(f"{'0' * 64}  image.hex\n")
            self.refused("install", image, "--accept-loss")
            sums.write_text(f"{self.digest}  another.hex\n")
            self.refused("install", image, "--accept-loss")

    def test_no_erase_on_another_or_a_silent_chip(self):
        backup = self.make_backup()
        for _ in self.every_shell():
            for env in ({"STUB_FICR": "00052832"}, {"STUB_FAIL": "init"}, {"STUB_FAIL": "reset halt"},
                        {"STUB_FAIL": "0x10000100"}, {"STUB_FAIL": "reset run"}, {"OPENOCD": self.root / "no-openocd"}):
                self.refused("restore", backup, **env)
                self.refused("install", self.hex, backup, *self.hash, **env)
                self.refused("install", self.hex, "--accept-loss", *self.hash, **env)
                self.refused("update", self.hex, *self.hash, **env)
                self.refused("backup", **env)

    def test_a_failed_backup_is_none(self):
        for _ in self.every_shell():
            for env in ({"STUB_FAIL": "flash-1.bin"}, {"STUB_FAIL": "uicr-2.bin"}, {"STUB_FAIL": "exit"},
                        {"STUB_MODE": "short"}, {"STUB_MODE": "short-uicr"}, {"STUB_MODE": "differ"}):
                before = set(self.root.glob("gtw360-backup-*"))
                self.refused("backup", **env)
                for left in set(self.root.glob("gtw360-backup-*")) - before:
                    self.refused("restore", left)
                    shutil.rmtree(left)

    def test_a_failed_mkdir_stops_even_with_an_older_backup_there(self):
        """The directory exists already, with a good backup in it (`date`
        frozen); and nothing can be created next to that backup."""
        fake = self.root / "bin/date"
        fake.write_text("#!/bin/sh\necho 20261222-120000\n")
        fake.chmod(0o755)
        self.assertEqual(self.run_script("backup").returncode, 0)
        old = self.root / "gtw360-backup-20261222-120000"
        before = {path.name: path.read_bytes() for path in old.iterdir()}

        def refused_and_untouched():
            self.refused("backup")
            self.assertEqual(self.log, "")
            self.assertEqual({path.name: path.read_bytes() for path in old.iterdir()}, before)

        for _ in self.every_shell():
            if self.shell[0] != "busybox":  # it has a `date` of its own
                refused_and_untouched()
            if os.geteuid():
                self.root.chmod(0o555)
                try:
                    refused_and_untouched()
                finally:
                    self.root.chmod(0o755)

    def test_openocd_failures_after_the_erase_are_reported(self):
        backup = self.make_backup()
        for _ in self.every_shell():
            for args in (("restore", backup), ("install", self.hex, backup, *self.hash)):
                for env in ({"STUB_FAIL": "mass_erase"}, {"STUB_FAIL": "write_image"}, {"STUB_FAIL": "verify_image"},
                            {"STUB_MODE": "unverified"}):
                    self.assertIn("may be erased", self.refused(*args, erased=True, **env).stderr)

    def test_a_protected_chip_needs_its_own_command_and_consent(self):
        for _ in self.every_shell():
            self.refused("backup", STUB_MODE="locked")
            self.refused("install", self.hex, "--accept-loss", *self.hash, STUB_MODE="locked")
            self.refused("unlock-and-install", self.hex, *self.hash, STUB_MODE="locked")
            self.refused("unlock-and-install", self.hex, self.root, *self.hash, STUB_MODE="locked")
            self.refused("unlock-and-install", self.hex, "--accept-loss", STUB_MODE="locked")
            # A readable chip is not unlocked: it can be backed up.
            self.refused("unlock-and-install", self.hex, "--accept-loss", *self.hash)
            result = self.run_script("unlock-and-install", self.hex, "--accept-loss", *self.hash, STUB_MODE="locked")
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertLess(self.log.index("nrf52_recover"), self.log.index("write_image"))
            self.assertIn("1.8 V", result.stdout)


if __name__ == "__main__":
    unittest.main()
