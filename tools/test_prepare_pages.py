import importlib.util
import itertools
import json
from pathlib import Path
import tempfile
import unittest


ROOT = Path(__file__).resolve().parent.parent
SPEC = importlib.util.spec_from_file_location("prepare_pages", ROOT / "tools/prepare-pages.py")
PAGES = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(PAGES)
REVISION = "a" * 40


class PagesTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.book = self.root / "book"
        self.book.mkdir()
        (self.book / "index.html").write_text("documentation")
        self.firmware = self.root / "firmware"
        self.firmware.mkdir()
        for name in ("esp32c6-sensor.bin", "esp32h2-sensor.bin"):
            (self.firmware / name).write_bytes(b"artifact")
        self.template = ROOT / "docs/flasher"
        self.releases = self.root / "releases"
        (self.releases / "releases" / "ncp-v0.1.0").mkdir(parents=True)
        (self.releases / "releases" / "ncp-v0.1.0" / "app.bin").write_bytes(b"release")
        (self.releases / "releases.json").write_text('{"schema": 1, "products": []}')
        self.vendor = self.root / "vendor"
        (self.vendor / "esp-web-tools").mkdir(parents=True)
        (self.vendor / "esp-web-tools" / "install-button.js").write_text("// bundle")
        (self.vendor / "esptool-js").mkdir()
        (self.vendor / "esptool-js" / "bundle.js").write_text("// bundle")

    def prepare(self, output, results):
        PAGES.prepare(
            self.book, self.template, self.firmware, output, REVISION, 123, results,
            self.releases, self.vendor,
        )

    def test_firmware_of_another_commit_names_it(self):
        output = self.root / "site-other"
        PAGES.prepare(self.book, self.template, self.firmware, output, REVISION, 123,
                      dict.fromkeys(("esp32c6", "esp32h2", "bl702"), "success"), self.releases, self.vendor, "b" * 40)
        sensor = output / "flasher" / "sensor"
        status = json.loads((sensor / "status.json").read_text())
        self.assertEqual((status["revision"], status["firmware_revision"]), (REVISION, "b" * 40))
        self.assertEqual(json.loads((sensor / "manifest.json").read_text())["version"], "b" * 40)
        self.assertIn("b" * 7, (sensor / "index.html").read_text())
        self.assertIn(REVISION, (output / "flasher" / "index.html").read_text())

    def test_all_result_combinations_fail_closed(self):
        for index, values in enumerate(itertools.product(PAGES.RESULTS, repeat=3)):
            results = dict(zip(("esp32c6", "esp32h2", "bl702"), values))
            with self.subTest(results=results):
                output = self.root / f"site-{index}"
                self.prepare(output, results)
                site = output / "flasher"
                flasher = site / "sensor"
                available = all(value == "success" for value in values)
                manifest = json.loads((flasher / "manifest.json").read_text())
                metadata = json.loads((flasher / "status.json").read_text())
                html = (flasher / "index.html").read_text()
                self.assertEqual((output / "index.html").read_text(), "documentation")
                self.assertIn(REVISION, (site / "index.html").read_text())
                self.assertEqual((site / "dmax.js").read_text(), (self.template / "dmax.js").read_text())
                self.assertEqual((site / "gate.js").read_text(), (self.template / "gate.js").read_text())
                # The English/Russian strings, which the console and sensor pages import from ../.
                for module in ("i18n.js", "strings.en.js", "strings.ru.js"):
                    self.assertEqual((site / module).read_text(), (self.template / module).read_text())
                self.assertIn('data-i18n="sen.revision"', html)
                self.assertIn('data-i18n="sen.passed"' if available else 'data-i18n="sen.unavailable"', html)
                self.assertIn("Set up Wi-Fi", (site / "console/index.html").read_text())
                self.assertEqual((site / "releases/ncp-v0.1.0/app.bin").read_bytes(), b"release")
                self.assertTrue((site / "vendor/esp-web-tools/install-button.js").is_file())
                self.assertTrue((site / "vendor/esptool-js/bundle.js").is_file())
                self.assertTrue((site / "releases.json").is_file())
                self.assertEqual(metadata["firmware_available"], available)
                self.assertEqual(metadata["firmware_jobs"], results)
                self.assertEqual(manifest["version"], REVISION)
                self.assertEqual(len(manifest["builds"]), 2 if available else 0)
                self.assertEqual((flasher / "firmware").exists(), available)
                self.assertEqual('<button slot="activate">' in html, available)
                self.assertEqual("<button disabled>" in html, not available)
                if available:
                    self.assertEqual(
                        {item["chipFamily"] for item in manifest["builds"]},
                        {"ESP32-C6", "ESP32-H2"},
                    )
                    for item in manifest["builds"]:
                        part = item["parts"][0]
                        self.assertEqual(part["offset"], 0)
                        self.assertEqual((flasher / part["path"]).read_bytes(), b"artifact")

    def test_qualified_publication_requires_both_artifacts(self):
        for contents in (None, b""):
            with self.subTest(contents=contents):
                missing = self.firmware / "esp32h2-sensor.bin"
                missing.unlink(missing_ok=True)
                if contents is not None:
                    missing.write_bytes(contents)
                output = self.root / "missing-site"
                with self.assertRaisesRegex(ValueError, "missing or empty"):
                    self.prepare(output, dict.fromkeys(("esp32c6", "esp32h2", "bl702"), "success"))
                self.assertFalse(output.exists())

    def test_existing_destination_is_never_reused(self):
        output = self.root / "old-site"
        output.mkdir()
        (output / "stale.bin").write_bytes(b"old")
        with self.assertRaisesRegex(ValueError, "refusing to reuse"):
            self.prepare(output, dict.fromkeys(("esp32c6", "esp32h2", "bl702"), "failure"))
        self.assertEqual((output / "stale.bin").read_bytes(), b"old")

    def test_missing_or_unknown_results_are_rejected(self):
        for results in ({}, {"esp32c6": "success", "esp32h2": "success", "bl702": "unknown"}):
            with self.subTest(results=results), self.assertRaises(ValueError):
                self.prepare(self.root / "invalid-site", results)

    def test_template_slots_are_required(self):
        with self.assertRaisesRegex(ValueError, "template slot"):
            PAGES.replace_slot("no marker", "PREBUILT_INSTALL", "button")


if __name__ == "__main__":
    unittest.main()
