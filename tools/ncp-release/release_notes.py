#!/usr/bin/env python3
"""The GitHub release notes of an NCP release (`ncp-release.yml`): a short text
for the people who install it. It is the beginning of the hand-written
`docs/releases/ncp-v<X.Y.Z>.md`, from the title to the line `## Details`, then
how to install and a link to the document. Sizes, tests, known issues and what
a host has to know stay in the document.

    tools/ncp-release/release_notes.py dist/release-manifest.json > notes.md
"""

import json
import pathlib
import re
import sys

REPO = "https://github.com/faronov/zigbee-rs"
MAX_WORDS = 130
END = "\n## Details\n"

INSTALL = """## Install

- **Update:** *Settings › Zigbee radio firmware* in the hub, or in Home Assistant
- **First installation:** [web flasher](https://faronov.github.io/zigbee-rs/flasher/)
"""
DEV = f"""**Development build, unsigned.** It is not offered as an update: upload it by hand, or flash it.
([Release signing]({REPO}-hub/blob/main/docs/release-signing.md))
"""


def short_text(document: str) -> str:
    title, _, rest = document.partition("\n")
    if not title.startswith("# ") or END not in rest:
        raise ValueError("it must start with a title and the short text, then the line `## Details`")
    return rest.partition(END)[0].strip() + "\n"


def words(text: str) -> int:
    """Words a reader sees: the targets of links do not count."""
    return len(re.findall(r"\w[\w.'-]*", re.sub(r"\]\([^)]*\)", "]", text)))


def notes(version: str, channel: str, document: str | None) -> str:
    parts = [DEV] if channel == "dev" else []
    if document is not None:
        parts.append(short_text(document))
    if channel != "dev":
        parts.append(INSTALL)
    if document is not None:
        parts.append(f"[All changes in detail]({REPO}/blob/master/docs/releases/ncp-v{version.split('-')[0]}.md)\n")
    text = "\n".join(parts)
    if words(text) > MAX_WORDS:
        raise ValueError(f"the release notes have {words(text)} words, at most {MAX_WORDS}: move text below `## Details`")
    return text


def main() -> None:
    manifest = json.loads(pathlib.Path(sys.argv[1]).read_text())
    path = pathlib.Path(f"docs/releases/ncp-v{manifest['version'].split('-')[0]}.md")
    try:
        print(notes(manifest["version"], manifest["channel"], path.read_text() if path.exists() else None), end="")
    except ValueError as e:
        sys.exit(f"::error::{path}: {e}")


if __name__ == "__main__":
    main()
