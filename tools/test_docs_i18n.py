"""Tests of the bilingual docs tooling (tools/docs_i18n_check.py, tools/book_ru.py)."""

import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import book_ru  # noqa: E402
import docs_i18n_check as check  # noqa: E402


class Scratch:
    """A temporary directory inside tools/ (cleaned up)."""

    def __enter__(self) -> Path:
        self._dir = tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent)
        return Path(self._dir.name)

    def __exit__(self, *exc) -> None:
        self._dir.cleanup()


class HeadingIds(unittest.TestCase):
    def test_mdbook_ids(self):
        self.assertEqual(check.slug("3.6 GPD app (`apps/gpd` plus `products/<board>-gpd`)"),
                         "36-gpd-app-appsgpd-plus-productsboard-gpd")
        self.assertEqual(check.slug("Transmit power (`NWK_SET_TX_POWER`)"), "transmit-power-nwk_set_tx_power")
        self.assertEqual(check.slug("Как это **работает** [здесь](x.md)"), "как-это-работает-здесь")

    def test_duplicates_and_fences(self):
        with Scratch() as d:
            page = d / "p.md"
            page.write_text("# A\n```\n# not a heading\n```\n## A\n### B\n", encoding="utf-8")
            self.assertEqual(check.headings(page), [(1, "a"), (2, "a-1"), (3, "b")])


class Links(unittest.TestCase):
    def test_multiline_text_code_and_refdefs(self):
        text = "x\n```\n[a](in-fence.md)\n```\n[two\nlines](t.md#h) `[no](code.md)`\n[r]: ref.md\n"
        self.assertEqual(list(check.links(text)), [(5, "t.md#h"), (7, "ref.md")])


class FixAnchors(unittest.TestCase):
    def test_position_mapping_and_english_fallback(self):
        with Scratch() as d:
            (d / "a.md").write_text("# Title\n## Setup\n", encoding="utf-8")
            (d / "a.ru.md").write_text("# Заголовок\n## Настройка\n", encoding="utf-8")
            (d / "b.md").write_text("# B\n## Long section\n## Other\n", encoding="utf-8")
            (d / "b.ru.md").write_text("# Б\n", encoding="utf-8")  # condensed
            src = d / "c.ru.md"
            src.write_text("[x](a.ru.md#setup) [y](b.ru.md#long-section)\n", encoding="utf-8")
            check.fix_anchors([str(src)])
            self.assertEqual(src.read_text(encoding="utf-8"),
                             "[x](a.ru.md#настройка) [y](b.md#long-section)\n")


class RussianBook(unittest.TestCase):
    def test_page_links(self):
        text = ("[English](ota.md) | **Русский**\n"
                "[a](../core-concepts/mac.ru.md#x) [b](host-protocol.md#7-command-set-v1)\n"
                "[c](../../../../README.ru.md) [d](host-protocol-vectors/generate.py)\n"
                "```\n[e](ota.ru.md)\n```\n")
        self.assertEqual(book_ru.rewrite_page(text, "advanced/ota.md"),
                         "[English](../../advanced/ota.html) | **Русский**\n"
                         "[a](../core-concepts/mac.md#x) [b](../../advanced/host-protocol.html#7-command-set-v1)\n"
                         f"[c]({book_ru.REPO_URL}README.ru.md) [d](host-protocol-vectors/generate.py)\n"
                         "```\n[e](ota.ru.md)\n```\n")

    def test_summary_titles(self):
        with Scratch() as d:
            (d / "guide").mkdir()
            (d / "guide/a.ru.md").write_text("[English](a.md) | **Русский**\n\n# Глава `A`\n", encoding="utf-8")
            saved, book_ru.SRC = book_ru.SRC, d
            try:
                out = book_ru.summary("# Summary\n\n# Reference\n\n- [A](./guide/a.md)\n- [B](./guide/b.md)\n")
            finally:
                book_ru.SRC = saved
            self.assertEqual(out, "# Содержание\n\n# Справочник\n\n- [Глава A](./guide/a.md)\n- [B](./guide/b.md)\n")

    def test_english_pages_link_to_ru(self):
        with Scratch() as d:
            (d / "advanced").mkdir()
            (d / "advanced/ota.html").write_text('<a href="ota.ru.html#x">Русский</a>', encoding="utf-8")
            (d / "index.html").write_text('<a href="introduction.ru.html">Русский</a>', encoding="utf-8")
            self.assertEqual(book_ru.link_english(d), 2)
            self.assertEqual((d / "advanced/ota.html").read_text(encoding="utf-8"),
                             '<a href="../ru/advanced/ota.html#x">Русский</a>')
            self.assertEqual((d / "index.html").read_text(encoding="utf-8"),
                             '<a href="ru/introduction.html">Русский</a>')


if __name__ == "__main__":
    unittest.main()
