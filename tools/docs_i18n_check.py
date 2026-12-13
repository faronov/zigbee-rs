#!/usr/bin/env python3
"""Check the English/Russian documentation pairs (docs/TRANSLATING.md).

In scope (tracked files only): every page of the book (docs/book/src/**.md),
every README.md and docs/TRANSLATING.md, minus the globs in
docs/i18n-exclude.txt. For each English `X.md` in scope:

* `X.ru.md` exists, and every `X.ru.md` has its `X.md`;
* the first line of `X.md` is `**English** | [Русский](X.ru.md)`, the first
  line of `X.ru.md` is `[English](X.md) | **Русский**`, and the second line of
  `X.ru.md` is `<!-- source: X.md sha256:<12 hex> -->`;
* the source hash is the first 12 hex digits of the SHA-256 of the current
  `X.md`; a mismatch is a stale translation and only a warning;
* relative links (and their `#anchors` into Markdown files) in both files
  resolve.

Errors exit 1. Warnings are printed as GitHub `::warning::` annotations.

    python3 tools/docs_i18n_check.py            # check
    python3 tools/docs_i18n_check.py --stamp F  # write the current hash into F.ru.md
"""

from __future__ import annotations

import argparse
import fnmatch
import hashlib
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
EXCLUDE_FILE = "docs/i18n-exclude.txt"
BOOK_SRC = "docs/book/src/"
RU = ".ru.md"

SOURCE_RE = re.compile(r"^<!-- source: (?P<name>\S+) sha256:(?P<hash>[0-9a-f]{12}) -->$")
FENCE_RE = re.compile(r"^\s{0,3}(```|~~~)")
INLINE_CODE_RE = re.compile(r"(`+)(?:(?!\1).)+?\1")
LINK_RE = re.compile(r"!?\[(?:[^\[\]]|\[[^\]]*\])*\]\(\s*<?([^)\s>]+)>?(?:\s+\"[^\"]*\")?\s*\)")
REFDEF_RE = re.compile(r"^\s{0,3}\[[^\]]+\]:\s*<?(\S+?)>?(?:\s+.*)?$")
HTML_LINK_RE = re.compile(r"""<(?:a|img)\s[^>]*?(?:href|src)=["']([^"']+)["']""", re.I)
HEADING_RE = re.compile(r"^\s{0,3}(#{1,6})\s+(.*?)\s*#*\s*$")
EXPLICIT_ID_RE = re.compile(r"\s*\{#([^}\s]+)[^}]*\}\s*$")
FIX_LINK_RE = re.compile(r"(!?\[(?:[^\[\]]|\[[^\]]*\])*\]\()(\s*<?)([^)\s>]+)(>?(?:\s+\"[^\"]*\")?\s*\))")
HTML_ID_RE = re.compile(r"""<a\s+(?:name|id)=["']([^"']+)["']""", re.I)


def en_header(name: str) -> str:
    return f"**English** | [Русский]({name[:-3]}{RU})"


def ru_header(name: str) -> str:
    return f"[English]({name}) | **Русский**"


def source_hash(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()[:12]


def tracked_markdown() -> list[str]:
    out = subprocess.run(
        ["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard", "*.md"],
        cwd=ROOT, check=True, capture_output=True,
    ).stdout.decode()
    return sorted(p for p in out.split("\0") if p and (ROOT / p).is_file())


def exclusions() -> list[str]:
    path = ROOT / EXCLUDE_FILE
    if not path.is_file():
        return []
    return [
        line.strip() for line in path.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]


def excluded(path: str, patterns: list[str]) -> bool:
    return any(fnmatch.fnmatchcase(path, pat) for pat in patterns)


def english_of(path: str) -> str:
    return path[: -len(RU)] + ".md" if path.endswith(RU) else path


def in_scope(path: str, patterns: list[str]) -> bool:
    en = english_of(path)
    name = en.rsplit("/", 1)[-1]
    scoped = en.startswith(BOOK_SRC) or name == "README.md" or en == "docs/TRANSLATING.md"
    return scoped and not excluded(en, patterns)


def strip_inline(text: str) -> str:
    """Heading text as rendered: code spans keep their content, link,
    HTML and emphasis markup outside them is dropped."""
    parts = re.split(r"(`+[^`]*`+)", text)
    out = []
    for i, part in enumerate(parts):
        if i % 2:
            out.append(part.strip("`"))
            continue
        part = re.sub(r"!?\[([^\]]*)\]\([^)]*\)", r"\1", part)
        part = re.sub(r"<[^>]+>", "", part)
        out.append(re.sub(r"(\*+|~~)", "", part))
    return "".join(out)


def slug(text: str) -> str:
    """mdBook 0.5 / GitHub heading id."""
    out = []
    for ch in strip_inline(text).strip().lower():
        if ch.isalnum() or ch in "_-":
            out.append(ch)
        elif ch.isspace():
            out.append("-")
    return "".join(out)


def code_free_lines(text: str, keep_code_spans: bool = False):
    """Yield (line number, line) outside fenced code; inline code removed
    unless `keep_code_spans`."""
    fence = None
    for no, line in enumerate(text.splitlines(), 1):
        m = FENCE_RE.match(line)
        if m:
            if fence is None:
                fence = m.group(1)
            elif m.group(1) == fence:
                fence = None
            continue
        if fence is None:
            yield no, line if keep_code_spans else INLINE_CODE_RE.sub("", line)


def prose_segments(text: str) -> list[tuple[int, str, bool]]:
    """Split `text` at fenced code: (first line number, text, is_code). The
    pieces joined give `text` back."""
    segments: list[tuple[int, str, bool]] = []
    fence = None
    start, buf, kind = 1, [], False
    for no, line in enumerate(text.splitlines(keepends=True), 1):
        m = FENCE_RE.match(line)
        code = fence is not None or m is not None
        if m:
            fence = m.group(1) if fence is None else (None if m.group(1) == fence else fence)
        if buf and code != kind:
            segments.append((start, "".join(buf), kind))
            start, buf = no, []
        kind = code
        buf.append(line)
    if buf:
        segments.append((start, "".join(buf), kind))
    return segments


def blank_code_spans(text: str) -> str:
    return INLINE_CODE_RE.sub(lambda m: re.sub(r"[^\n]", " ", m.group(0)), text)


_heading_cache: dict[Path, list[tuple[int, str]]] = {}


def headings(path: Path) -> list[tuple[int, str]]:
    """(level, id) of every heading, in order, with mdBook's -1, -2 suffixes."""
    if path not in _heading_cache:
        found: list[tuple[int, str]] = []
        counts: dict[str, int] = {}
        for _, line in code_free_lines(path.read_text(encoding="utf-8"), keep_code_spans=True):
            h = HEADING_RE.match(line)
            if not h:
                continue
            title = h.group(2)
            explicit = EXPLICIT_ID_RE.search(title)
            if explicit:
                found.append((len(h.group(1)), explicit.group(1)))
                continue
            base = slug(title)
            n = counts.get(base, 0)
            counts[base] = n + 1
            found.append((len(h.group(1)), base if n == 0 else f"{base}-{n}"))
        _heading_cache[path] = found
    return _heading_cache[path]


def anchors(path: Path) -> set[str]:
    ids = {hid for _, hid in headings(path)}
    for _, line in code_free_lines(path.read_text(encoding="utf-8")):
        ids.update(m.group(1) for m in HTML_ID_RE.finditer(line))
    return ids


def links(text: str):
    """(line number, target) of every link outside code; link text may span
    lines."""
    for start, chunk, code in prose_segments(text):
        if code:
            continue
        prose = blank_code_spans(chunk)
        for rx in (LINK_RE, HTML_LINK_RE):
            for m in rx.finditer(prose):
                yield start + prose.count("\n", 0, m.start()), m.group(1)
        for offset, line in enumerate(prose.splitlines()):
            m = REFDEF_RE.match(line)
            if m:
                yield start + offset, m.group(1)


def check_links(rel: str, errors: list[str]) -> None:
    path = ROOT / rel
    for no, target in links(path.read_text(encoding="utf-8")):
        if re.match(r"^[a-z][a-z0-9+.-]*:", target, re.I) or target.startswith("//"):
            continue
        file_part, _, anchor = target.partition("#")
        file_part = file_part.split("?", 1)[0]
        dest = path if not file_part else (path.parent / file_part).resolve()
        if file_part and file_part.startswith("/"):
            errors.append(f"{rel}:{no}: absolute link {target}")
            continue
        if not dest.exists():
            errors.append(f"{rel}:{no}: broken link {target}")
            continue
        if anchor and dest.is_file() and dest.suffix == ".md" and anchor not in anchors(dest):
            errors.append(f"{rel}:{no}: missing anchor {target}")


def check(args: argparse.Namespace) -> int:
    patterns = exclusions()
    files = [p for p in tracked_markdown() if in_scope(p, patterns)]
    present = set(files)
    errors: list[str] = []
    stale: list[str] = []
    for rel in files:
        lines = (ROOT / rel).read_text(encoding="utf-8").splitlines()
        first = lines[0].strip() if lines else ""
        name = rel.rsplit("/", 1)[-1]
        if rel.endswith(RU):
            en = english_of(rel)
            en_name = en.rsplit("/", 1)[-1]
            if en not in present:
                errors.append(f"{rel}: no English source {en}")
                continue
            if first != ru_header(en_name):
                errors.append(f"{rel}:1: expected header `{ru_header(en_name)}`")
            m = SOURCE_RE.match(lines[1].strip()) if len(lines) > 1 else None
            if not m or m.group("name") != en_name:
                errors.append(f"{rel}:2: expected `<!-- source: {en_name} sha256:<12 hex> -->`")
            elif m.group("hash") != source_hash(ROOT / en):
                stale.append(f"{rel} (translated from {m.group('hash')}, {en_name} is now {source_hash(ROOT / en)})")
        else:
            ru = rel[:-3] + RU
            if ru not in present:
                errors.append(f"{rel}: no Russian translation {ru}")
            if first != en_header(name):
                errors.append(f"{rel}:1: expected header `{en_header(name)}`")
        check_links(rel, errors)
    for line in errors:
        print(f"::error::{line}")
    for line in stale:
        print(f"::warning::stale translation: {line}")
    print(f"docs i18n: {len(files)} files, {len(errors)} errors, {len(stale)} stale translations")
    return 1 if errors else 0


def check_links_only(paths: list[str]) -> int:
    errors: list[str] = []
    for rel in paths:
        check_links(rel, errors)
    for line in errors:
        print(f"::error::{line}")
    print(f"links: {len(paths)} files, {len(errors)} errors")
    return 1 if errors else 0


def fix_anchors(paths: list[str]) -> int:
    """In translations, replace an English `#anchor` into a translated page
    by the id of the heading at the same position, when both pages have the
    same heading levels; otherwise link the English page instead."""
    total = 0
    for arg in paths:
        ru = (ROOT / arg).resolve() if not Path(arg).is_absolute() else Path(arg)
        text = ru.read_text(encoding="utf-8")

        def fix(m: re.Match) -> str:
            nonlocal total
            target = m.group(3)
            if re.match(r"^[a-z][a-z0-9+.-]*:", target, re.I) or "#" not in target:
                return m.group(0)
            file_part, _, anchor = target.partition("#")
            dest = ru if not file_part else (ru.parent / file_part).resolve()
            if not dest.name.endswith(RU) or not dest.is_file() or anchor in anchors(dest):
                return m.group(0)
            en = dest.with_name(dest.name[: -len(RU)] + ".md")
            en_h, ru_h = headings(en), headings(dest)
            en_ids = [hid for _, hid in en_h]
            if anchor in en_ids and [lv for lv, _ in en_h] == [lv for lv, _ in ru_h]:
                new = f"{file_part}#{ru_h[en_ids.index(anchor)][1]}"
            elif anchor in anchors(en):
                rel = Path(file_part).with_name(en.name).as_posix() if file_part else en.name
                new = f"{rel}#{anchor}"
            else:
                return m.group(0)
            total += 1
            return m.group(1) + m.group(2) + new + m.group(4)

        out = [chunk if code else FIX_LINK_RE.sub(fix, chunk) for _, chunk, code in prose_segments(text)]
        ru.write_text("".join(out), encoding="utf-8")
    print(f"{total} anchors fixed")
    return 0


def stamp(paths: list[str]) -> int:
    for arg in paths:
        ru = Path(arg)
        if not ru.name.endswith(RU):
            ru = ru.with_name(ru.name[:-3] + RU)
        ru = ru.resolve()
        en = ru.with_name(ru.name[: -len(RU)] + ".md")
        lines = ru.read_text(encoding="utf-8").split("\n")
        line = f"<!-- source: {en.name} sha256:{source_hash(en)} -->"
        if len(lines) > 1 and lines[1].startswith("<!-- source:"):
            lines[1] = line
        else:
            lines.insert(1, line)
        ru.write_text("\n".join(lines), encoding="utf-8")
        print(f"{ru.relative_to(ROOT)}: {line}")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--stamp", nargs="+", metavar="FILE",
                        help="write the current source hash into these translations")
    parser.add_argument("--links-only", nargs="+", metavar="FILE",
                        help="check only the relative links of these files")
    parser.add_argument("--fix-anchors", nargs="+", metavar="FILE",
                        help="map English #anchors in these translations to the translated headings")
    args = parser.parse_args()
    if args.stamp:
        return stamp(args.stamp)
    if args.links_only:
        return check_links_only(args.links_only)
    if args.fix_anchors:
        return fix_anchors(args.fix_anchors)
    return check(args)


if __name__ == "__main__":
    sys.exit(main())
