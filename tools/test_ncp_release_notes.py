"""tools/ncp-release/release_notes.py: the short text on the release page."""

import pathlib
import sys
import tomllib
import unittest

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools/ncp-release"))
import release_notes  # noqa: E402

DOC = "# ZRHP NCP 1.2.3\n\nIntro.\n\n## What's new\n\n- One thing\n\n## Details\n\nSizes and tests.\n"


class ReleaseNotes(unittest.TestCase):
    def test_short_text_then_install_then_link(self):
        text = release_notes.notes("1.2.3", "stable", DOC)
        self.assertTrue(text.startswith("Intro.\n"))
        self.assertLess(text.index("- One thing"), text.index("## Install"))
        self.assertTrue(text.endswith("/docs/releases/ncp-v1.2.3.md)\n"))
        self.assertNotIn("Sizes", text)

    def test_development_build(self):
        text = release_notes.notes("1.2.3-dev.1", "dev", None)
        self.assertIn("unsigned", text)
        self.assertNotIn("**Update:**", text)

    def test_long_or_unmarked_text_is_refused(self):
        with self.assertRaisesRegex(ValueError, "Details"):
            release_notes.notes("1.2.3", "stable", DOC.replace("## Details", "## More"))
        with self.assertRaisesRegex(ValueError, "at most"):
            release_notes.notes("1.2.3", "stable", DOC.replace("One thing", "word " * release_notes.MAX_WORDS))

    def test_the_document_of_the_version_in_the_tree(self):
        version = tomllib.loads((ROOT / "examples/esp32-ncp/Cargo.toml").read_text())["package"]["version"]
        document = ROOT / f"docs/releases/ncp-v{version}.md"
        if document.exists():
            release_notes.notes(version, "stable", document.read_text())


if __name__ == "__main__":
    unittest.main()
