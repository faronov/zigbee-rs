#!/usr/bin/env python3
"""Build the Russian book next to the English one (docs/TRANSLATING.md).

The English book (docs/book) stays the source of truth; every page `X.md`
has its translation `X.ru.md` beside it. This script

* `generate`s docs/book/ru/src: each `X.ru.md` as `X.md` (so the Russian
  pages keep the English URLs under /ru/), the other non-Markdown files as
  they are, and a SUMMARY.md mapped from the English SUMMARY.md (chapter
  titles from each translation's first heading, part titles below);
* `link`s the English HTML to the Russian pages: the switch line's
  `X.ru.html` becomes `ru/X.html`, relative to each page;
* `build`s both: generate, `mdbook build docs/book/ru` (into
  docs/book/book/ru), link. Run it after `mdbook build docs/book`.

    mdbook build docs/book && python3 tools/book_ru.py build
"""

from __future__ import annotations

import argparse
import posixpath
import re
import shutil
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from docs_i18n_check import prose_segments  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
BOOK = ROOT / "docs/book"
SRC = BOOK / "src"
RU_BOOK = BOOK / "ru"
RU_SRC = RU_BOOK / "src"
OUT = BOOK / "book"
REPO_URL = "https://github.com/faronov/zigbee-rs/blob/master/"
RU = ".ru.md"

PART_TITLES = {
    "Summary": "Содержание",
    "Getting Started": "Начало работы",
    "Core Concepts": "Основные понятия",
    "ZCL Clusters": "Кластеры ZCL",
    "Platform Guides": "Платформы",
    "Advanced Topics": "Углублённые темы",
    "Reference": "Справочник",
}

FENCE_RE = re.compile(r"^\s{0,3}(```|~~~)")
# [text](target) with an optional title; the target has no spaces or ')'.
LINK_RE = re.compile(r"(!?\[(?:[^\[\]]|\[[^\]]*\])*\]\()(\s*<?)([^)\s>]+)(>?(?:\s+\"[^\"]*\")?\s*\))")
SUMMARY_LINK_RE = re.compile(r"^(\s*(?:- )?)\[([^\]]*)\]\(([^)]+)\)\s*$")
HREF_RE = re.compile(r'href="([^"#]+?)\.ru\.html(#[^"]*)?"')


def is_external(target: str) -> bool:
    return bool(re.match(r"^[a-z][a-z0-9+.-]*:", target, re.I)) or target.startswith(("//", "#"))


def first_heading(path: Path) -> str | None:
    fence = False
    for line in path.read_text(encoding="utf-8").splitlines():
        if FENCE_RE.match(line):
            fence = not fence
            continue
        m = re.match(r"^#\s+(.+?)\s*#*\s*$", line)
        if m and not fence:
            text = re.sub(r"`([^`]*)`", r"\1", m.group(1))
            return re.sub(r"\[([^\]]*)\]\([^)]*\)", r"\1", text)
    return None


def rewrite_page(text: str, rel: str) -> str:
    """Links of the translation `rel` (book-relative path of its English
    page, e.g. advanced/ota.md) as seen from the generated Russian book."""
    page_dir = posixpath.dirname(rel)
    to_site_root = "../" * (rel.count("/") + 1)  # from /ru/<dir>/ to /

    def target(raw: str) -> str:
        if is_external(raw):
            return raw
        path, sep, anchor = raw.partition("#")
        if not path:
            return raw
        joined = posixpath.normpath(posixpath.join(page_dir, path))
        if joined.startswith("../"):
            repo_path = posixpath.normpath(posixpath.join("docs/book/src", joined))
            return f"{REPO_URL}{repo_path}{sep}{anchor}"
        if path.endswith(RU):
            return path[: -len(RU)] + ".md" + sep + anchor
        if path.endswith(".md"):
            # An English page: on the site, outside /ru/.
            return f"{to_site_root}{joined[:-3]}.html{sep}{anchor}"
        if (SRC / joined).is_dir() or (SRC / joined).is_file():
            return raw  # copied next to the Russian page as well
        return raw

    def fix(m: re.Match) -> str:
        return m.group(1) + m.group(2) + target(m.group(3)) + m.group(4)

    return "".join(chunk if code else LINK_RE.sub(fix, chunk) for _, chunk, code in prose_segments(text))


def summary(english: str) -> str:
    lines = []
    for line in english.splitlines():
        part = re.match(r"^(#+)\s+(.*?)\s*$", line)
        if part:
            lines.append(f"{part.group(1)} {PART_TITLES.get(part.group(2), part.group(2))}")
            continue
        m = SUMMARY_LINK_RE.match(line)
        if m and m.group(3).endswith(".md"):
            page = posixpath.normpath(m.group(3))
            ru = SRC / (page[:-3] + RU)
            title = first_heading(ru) if ru.is_file() else None
            lines.append(f"{m.group(1)}[{title or m.group(2)}]({m.group(3)})")
            continue
        lines.append(line)
    return "\n".join(lines) + "\n"


def generate() -> None:
    if RU_SRC.exists():
        shutil.rmtree(RU_SRC)
    RU_SRC.mkdir(parents=True)
    for path in sorted(SRC.rglob("*")):
        if path.is_dir():
            continue
        rel = path.relative_to(SRC).as_posix()
        if rel == "SUMMARY.md":
            continue
        if rel.endswith(RU):
            english = rel[: -len(RU)] + ".md"
            dest = RU_SRC / english
            dest.parent.mkdir(parents=True, exist_ok=True)
            dest.write_text(rewrite_page(path.read_text(encoding="utf-8"), english), encoding="utf-8")
        elif rel.endswith(".md"):
            if not (SRC / (rel[:-3] + RU)).exists():
                # No translation yet: the English page, so the book stays whole.
                dest = RU_SRC / rel
                dest.parent.mkdir(parents=True, exist_ok=True)
                dest.write_text(rewrite_page(path.read_text(encoding="utf-8"), rel), encoding="utf-8")
        else:
            dest = RU_SRC / rel
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, dest)
    (RU_SRC / "SUMMARY.md").write_text(
        summary((SRC / "SUMMARY.md").read_text(encoding="utf-8")), encoding="utf-8"
    )


def link_english(out: Path = OUT) -> int:
    """Point the English pages' `X.ru.html` links at /ru/X.html."""
    changed = 0
    for page in out.rglob("*.html"):
        rel = page.relative_to(out).as_posix()
        if rel.startswith("ru/"):
            continue
        page_dir = posixpath.dirname(rel)

        def fix(m: re.Match) -> str:
            target = posixpath.normpath(posixpath.join(page_dir, m.group(1)))
            href = posixpath.relpath(f"ru/{target}.html", page_dir or ".")
            return f'href="{href}{m.group(2) or ""}"'

        text = page.read_text(encoding="utf-8")
        new = HREF_RE.sub(fix, text)
        if new != text:
            page.write_text(new, encoding="utf-8")
            changed += 1
    return changed


def build() -> int:
    if not (OUT / "index.html").is_file():
        print("build the English book first: mdbook build docs/book", file=sys.stderr)
        return 1
    generate()
    subprocess.run(["mdbook", "build", str(RU_BOOK)], check=True)
    print(f"linked {link_english()} English pages to /ru/")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("command", choices=["generate", "link", "build"])
    args = parser.parse_args()
    if args.command == "generate":
        generate()
        return 0
    if args.command == "link":
        print(f"linked {link_english()} English pages to /ru/")
        return 0
    return build()


if __name__ == "__main__":
    sys.exit(main())
