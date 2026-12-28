#!/usr/bin/env python3
"""Web flasher content from tagged GitHub releases.

The flasher (https://faronov.github.io/zigbee-rs/flasher/) serves firmware
only from GitHub releases that carry a `release-manifest.json` (written by
`tools/ncp-release/esp_release.py` here and by zigbee-rs-hub's release
workflow). Release downloads have no CORS headers, so the browser cannot
fetch them: the Pages workflow copies the images onto the site.

    flasher_site.py fetch   [--repo OWNER/NAME:TAG_PREFIX ...] [--keep N] --out DIR
    flasher_site.py check   DIR
    flasher_site.py resolve [--site URL] [--repo ...] [--keep N] [--force] [--revision SHA]
    flasher_site.py live    [--site URL]

Defaults: faronov/zigbee-rs:ncp-v and faronov/zigbee-rs-hub:hub-v, the newest
5 releases of each, site https://faronov.github.io/zigbee-rs/.

`fetch` downloads the newest `--keep` releases per repository, verifies every
image against the release manifest (size and SHA-256), and writes
`DIR/releases.json` plus `DIR/releases/<tag>/` with the images and one ESP
Web Tools manifest per board and mode (`<board>.update.json` keeps the data
partitions, `<board>.erase.json` erases the chip first). A board marked
`"web_install": false` gets neither: the page lists it with its install steps
and the release's download links, and no ESP Web Tools manifest exists for
it. Its images are not copied, except for the SONOFF Dongle Max of the hub
releases (`dongle_max_flow`: SONOFF's stock layout, `sonoff-dongle-m-stock`,
on a 16 MB ESP32; ESP Web Tools' erase would wipe its stock firmware): the
page installs it with its own flow (docs/flasher/dmax.js: a verified backup
of the whole flash first (optional in its expert mode), then the app into
the slot that boots, or into ota_1 plus otadata sector 1 on a stock unit, or
the full install of SONOFF's layout on a unit with another table; never a
chip erase), so its `app` and `otadata_ota1` parts are copied, and its
`bootloader` when the release has one at 0x1000 (`site` in their file
entries, `"guided": "dongle-max"`). A board with `"host_install"` (a host firmware
that writes the image itself: `zigbee-rs-hub` downloads the H2 NCP's app,
bootloader and partition table from this site, as its page cannot fetch
release assets either) gets the parts
that host downloads copied too (`HOST_INSTALL_PARTS`, `site` in their file
entries), with or without web install: the SONOFF ZBBridge-PR2's H2 (no USB
port: `web_install` false) and the Thread BR board's. A release's
`gecko_images` (the SONOFF Dongle Max's EFR32MG24: the ZRHP NCP GBL and the
NV clear GBL, never installed by the page, which cannot reach that chip) are
copied too and listed per release in releases.json (`gecko_images`: id,
title, kind, chip_family, app_version, file, download, `site`, and the
signed `statement` and `statement_signature` of role `file`), for the hub's
web UI, which installs them through the MG24's Gecko bootloader. A board with
`"usb_erase": true` whose `flash` is the full image at 0x0 (the hub's
HMG-01 Plus lite images) installs **with an erase only**: whatever its
`web_install` (0.5.0's manifest says false, from before this rule), it gets
the erase manifest alone (`erase_only` in releases.json; the page forces
the erase and keeps its backup advice), its USB lines erase the chip after
the backup. A release with a compatibility passport (`compat-passport.json`, zigbee-rs-hub releases
after 0.5.0: per image its updater's trust, its backends with their evidence level, the ways back)
has it checked against the manifest's `extra_files` entry (signed releases list it there, so the
manifest's signature covers it) or else the release's `SHA256SUMS` (a mismatch leaves the release off
the site, with a warning: its assets cannot be trusted) and read against its manifest (one this tool cannot read is
left out, the release stays, `passport_error` says why); each board gets its image's entry
(`passport`), which the page shows before the install; releases without one say so. `resolve` decides
whether the site must be rebuilt (the release set changed) and on which base
(the revision and CI run of the live site); `live` prints the live base.
The CI sensor firmware comes from the live site's run while that has it. A run started again loses its
artifacts until its jobs are done, and artifacts expire: then `resolve` takes the newest run on master that
has them, finished or not, without a failed job, and says why. With no such run the site goes out without
that firmware: a release does not wait for it.

**Two manifests** (zigbee-rs-hub from 0.7.1): a signed `release-manifest.json`
that names `release-manifest-full.json` in `extra_files` (role `full release
manifest`, its size and SHA-256) keeps only what the hub's updaters read whole;
the site reads the boards from the full one once it matches that entry (else
the build fails), mirrors both, and the page checks the full one against the
signed entry again.

**Signatures** (faronov/zigbee-rs-hub docs/release-signing.md): `fetch`
checks each release's `release-manifest.json.sig` and `image-signatures.json`
against the release keys committed here (`keys/release-manifest-ed25519.pub.pem`,
`-2.pub.pem`; `--keys DIR`) before it mirrors anything: a signature that does
not verify, an unknown key, or statements that do not match the manifest
fail the build (the live site stays as it was), and so does an unsigned
production release from after signing (above `UNSIGNED_UNTIL`: ncp-v0.1.8,
hub-v0.6.0, or newer than the repository's newest signed release; a
`-dev.N` tag published as a GitHub pre-release is listed as a development
build). Version and channel come from the tag (and GitHub's pre-release
flag), never from the manifest: a manifest whose version is not its tag's
fails the build. `releases.json` says per
release `signature` {`state`: `verified` (with `key_id`), `unsigned`, or
`unchecked` while no key is committed} and `channel`, per file its signed
`statement` and `statement_signature` (the hub's web UI passes them on with
an upload), and `trust.release_keys` (id, raw public key) for the page, which
verifies the mirrored manifest and the board's files again in the browser
before it offers the install.
"""

from __future__ import annotations

import argparse
import datetime
import functools
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import re
import sys
import tempfile
import time
import urllib.error
import urllib.request

SCHEMA = 1
API = "https://api.github.com"
SAFE_NAME = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._+-]*$")
CHIP_FAMILIES = {"ESP32", "ESP32-C2", "ESP32-C3", "ESP32-C5", "ESP32-C6", "ESP32-H2", "ESP32-S2", "ESP32-S3"}
SENSOR_JOBS = ("esp32c6", "esp32h2", "bl702")
# The CI sensor firmware of one run of ci.yml: per result above, its job's name and the artifact it uploads
# (.github/workflows/ci.yml; tools/test_flasher_site.py checks the names).
SENSOR_ARTIFACTS = {
    "esp32c6": ("Build ESP32-C6 sensor", "esp32c6-sensor-firmware"),
    "esp32h2": ("Build ESP32-H2 sensor", "esp32h2-sensor-firmware"),
    "bl702": ("Build BL702 sensor", "bl702-sensor-firmware"),
}
SENSOR_REPO = "faronov/zigbee-rs"
SENSOR_RUNS = 20
# Repositories and tag prefixes the flasher serves, and how many releases of each.
DEFAULT_REPOS = ["faronov/zigbee-rs:ncp-v", "faronov/zigbee-rs-hub:hub-v"]
DEFAULT_KEEP = 5
SITE = "https://faronov.github.io/zigbee-rs/"
# The compatibility passport of a hub release (zigbee-rs-hub tools/passport.py).
PASSPORT = "compat-passport.json"
# The SONOFF Dongle Max's own install flow on the page (docs/flasher/dmax.js): SONOFF's stock layout and the two
# parts it may write, the app (written into the slot that boots, or ota_1) and otadata sector 1.
DONGLE_MAX_LAYOUT = "sonoff-dongle-m-stock"
DONGLE_MAX_PARTS = {"app": 0x660000, "otadata_ota1": 0x5D000}
# A part the flow copies when the release has it: the bootloader its full install writes (on another table than
# SONOFF's; without it the page keeps the chip's bootloader), at 0x1000 and at most 28 KiB (up to the table).
DONGLE_MAX_OPTIONAL = {"bootloader": (0x1000, 0x7000)}
# Per `host_install`, the parts that host downloads from this site
# (zigbee-rs-hub's web UI: `releases/<tag>/<name>`, Settings › Zigbee radio
# firmware): the app, and the bootloader and partition table its ROM-loader
# install writes with it when the H2 holds another layout (the Thread BR
# board's H2 with 2 MB flash taking `h2-br-2mb` after the 4 MB image). Such a board's in-band update file (`fw_update.file`, ZRHP
# `FW_*`) goes onto the site too, with its statement (`fw_update.site`,
# `statement`, `statement_signature`): the hub's web UI hands it to a hub
# without TLS.
HOST_INSTALL_PARTS = {"zigbee-rs-hub": ("app", "bootloader", "partition_table")}
ROOT = Path(__file__).resolve().parent.parent
# The release keys (slot 0 current, slot 1 next), as in faronov/zigbee-rs-hub keys/.
KEY_FILES = ("keys/release-manifest-ed25519.pub.pem", "keys/release-manifest-ed25519-2.pub.pem")
SIG_ASSET = "release-manifest.json.sig"
# The last release of each tag prefix published before signing (faronov/zigbee-rs-hub docs/release-signing.md):
# with committed keys an unsigned production release above it, or newer than the newest signed release of its
# repository, is refused (someone who can publish releases but has no key).
UNSIGNED_UNTIL = {"ncp-v": "0.1.8", "hub-v": "0.6.0"}
IMAGES_ASSET = "image-signatures.json"
# The full manifest a signed one names (faronov/zigbee-rs-hub releases from 0.7.1 on, tools/release-images.py
# FULL_MANIFEST): `release-manifest.json` keeps what the hub's updaters can hold (they read it whole: 0.7.0's
# 84 KB restarted the classic ESP32's) and names `release-manifest-full.json` by its size and SHA-256 in an
# `extra_files` entry of this role; the full one has the boards' files, offsets, steps and notes.
FULL_ROLE = "full release manifest"


class SiteError(Exception):
    pass


class PassportUnreadable(SiteError):
    """A passport that matches SHA256SUMS but not the shape this tool reads (a newer format)."""


def http_get(url: str, *, api: bool = False, attempts: int = 4) -> bytes:
    headers = {"User-Agent": "zigbee-rs-flasher-site"}
    if api:
        headers["Accept"] = "application/vnd.github+json"
        token = os.environ.get("GITHUB_TOKEN") or os.environ.get("GH_TOKEN")
        if token:
            headers["Authorization"] = f"Bearer {token}"
    for attempt in range(attempts):
        try:
            with urllib.request.urlopen(urllib.request.Request(url, headers=headers), timeout=60) as rsp:
                return rsp.read()
        except urllib.error.HTTPError as error:
            if error.code < 500 or attempt == attempts - 1:
                raise SiteError(f"GET {url}: HTTP {error.code}") from None
        except (urllib.error.URLError, TimeoutError) as error:
            if attempt == attempts - 1:
                raise SiteError(f"GET {url}: {error}") from None
        time.sleep(2 ** attempt)
    raise AssertionError


def parse_repo(spec: str) -> tuple[str, str]:
    repo, sep, prefix = spec.partition(":")
    if not sep or not re.fullmatch(r"[\w.-]+/[\w.-]+", repo) or not prefix:
        raise SiteError(f"--repo expects OWNER/NAME:TAG_PREFIX, got {spec!r}")
    return repo, prefix


def list_releases(repo: str, prefix: str, keep: int) -> list[dict]:
    releases = json.loads(http_get(f"{API}/repos/{repo}/releases?per_page=100", api=True))
    picked = [r for r in releases if not r["draft"] and r["tag_name"].startswith(prefix)]
    picked.sort(key=lambda r: r["published_at"] or "", reverse=True)
    return picked[:keep]


def asset(release: dict, name: str) -> dict | None:
    return next((a for a in release["assets"] if a["name"] == name), None)


def check_file(item: dict, what: str, *, offset: bool) -> None:
    if not isinstance(item, dict) or not SAFE_NAME.match(str(item.get("name", ""))):
        raise SiteError(f"{what}: bad file entry {item!r}")
    if not re.fullmatch(r"[0-9a-f]{64}", str(item.get("sha256", ""))) or not isinstance(item.get("size"), int):
        raise SiteError(f"{what}: {item['name']} needs sha256 and size")
    if offset and (not isinstance(item.get("offset"), int) or item["offset"] < 0 or item["offset"] % 0x1000):
        raise SiteError(f"{what}: {item['name']} needs a 4 KiB aligned offset")


def tag_version(tag: str) -> str | None:
    """The version of a release tag (`0.2.0-rc.1` of `ncp-v0.2.0-rc.1`); None: not `<prefix>-vX.Y.Z[-PRE]`."""
    m = re.fullmatch(r"[A-Za-z0-9]+(?:-[A-Za-z0-9]+)*-v(\d+\.\d+\.\d+(?:-[0-9A-Za-z.]+)?)", tag)
    return m.group(1) if m else None


def validate_manifest(manifest: dict, tag: str) -> None:
    if manifest.get("schema") != SCHEMA:
        raise SiteError(f"{tag}: release-manifest.json schema {manifest.get('schema')!r}, expected {SCHEMA}")
    if manifest.get("tag") != tag:
        raise SiteError(f"{tag}: release-manifest.json is for {manifest.get('tag')!r}")
    for key in ("product", "name", "version", "commit"):
        if not isinstance(manifest.get(key), str) or not manifest[key]:
            raise SiteError(f"{tag}: release-manifest.json lacks {key}")
    # The version is the tag's: what the site and the signing checks compare is never the manifest's own word.
    version = tag_version(tag)
    if version is None:
        raise SiteError(f"{tag}: not a <prefix>-vMAJOR.MINOR.PATCH[-PRE] tag")
    if manifest["version"] != version:
        raise SiteError(f"{tag}: release-manifest.json says version {manifest['version']!r}, its tag {version}")
    if not manifest.get("boards"):
        raise SiteError(f"{tag}: no boards")
    for board in manifest["boards"]:
        bid = board.get("id", "")
        if not SAFE_NAME.match(bid):
            raise SiteError(f"{tag}: bad board id {bid!r}")
        if board.get("chip_family") not in CHIP_FAMILIES:
            raise SiteError(f"{tag}/{bid}: unknown chip family {board.get('chip_family')!r}")
        files = board.get("files", {})
        for role, item in files.items():
            check_file(item, f"{tag}/{bid}/{role}", offset="offset" in item)
        if not board.get("flash") or any(role not in files or "offset" not in files[role] for role in board["flash"]):
            raise SiteError(f"{tag}/{bid}: `flash` must list file roles with offsets")
        offsets = sorted((files[r]["offset"], files[r]["offset"] + files[r]["size"], r) for r in board["flash"])
        for (_, end, a), (start, _, b) in zip(offsets, offsets[1:]):
            if start < end:
                raise SiteError(f"{tag}/{bid}: {a} overlaps {b}")
        fw = board.get("fw_update")
        if fw is not None:
            check_file(fw.get("file"), f"{tag}/{bid}/fw_update", offset=False)
        if not isinstance(board.get("web_install", True), bool):
            raise SiteError(f"{tag}/{bid}: web_install must be true or false")
        # Whether a unit of the board ran the firmware (zigbee-rs-hub RFC 0001 decision Q2): the page asks
        # before it installs an image with `false`; absent (older releases) means it does not ask.
        if not isinstance(board.get("hardware_tested", True), bool):
            raise SiteError(f"{tag}/{bid}: hardware_tested must be true or false")
        host = board.get("host_install")
        if host is not None and (host not in HOST_INSTALL_PARTS
                                 or any(role not in files for role in HOST_INSTALL_PARTS[host])):
            raise SiteError(f"{tag}/{bid}: host_install {host!r} unknown or without its parts")
        # A board without web install whose USB install erases the chip after the backup (the page's lines).
        if not isinstance(board.get("usb_erase", False), bool):
            raise SiteError(f"{tag}/{bid}: usb_erase must be true or false")
        steps = board.get("install_steps")
        if steps is not None and (not isinstance(steps, list) or not all(isinstance(x, str) for x in steps)):
            raise SiteError(f"{tag}/{bid}: install_steps must be a list of strings")
        improv = board.get("improv")
        if improv is not None and (not isinstance(improv, dict) or not isinstance(improv.get("wait_time", 0), int)
                                   or not isinstance(improv.get("firmware", ""), str)):
            raise SiteError(f"{tag}/{bid}: improv must be {{firmware, wait_time}}")
    gecko = manifest.get("gecko_images", [])
    if not isinstance(gecko, list):
        raise SiteError(f"{tag}: gecko_images must be a list")
    for image in gecko:
        gid = image.get("id", "") if isinstance(image, dict) else ""
        if not SAFE_NAME.match(gid):
            raise SiteError(f"{tag}: bad gecko image id {gid!r}")
        check_file(image.get("file"), f"{tag}/{gid}/file", offset=False)


def sha256sums(text: str) -> dict[str, str]:
    """`SHA256SUMS` lines (`<hex>  <name>`, sha256sum's text or binary mode) by file name."""
    out = {}
    for line in text.splitlines():
        digest, _, name = line.partition(" ")
        name = name.lstrip(" *")
        if re.fullmatch(r"[0-9a-f]{64}", digest) and name:
            out[name] = digest
    return out


def validate_passport(passport: dict, manifest: dict, tag: str) -> None:
    """A passport of this release, for its boards, in the shape the page reads (an evidence level it
    does not know is shown as it is)."""
    if passport.get("schema") != 1:
        raise PassportUnreadable(f"{tag}: {PASSPORT} schema {passport.get('schema')!r}, this tool reads 1")
    if passport.get("tag") != tag or passport.get("commit") != manifest["commit"]:
        raise SiteError(f"{tag}: {PASSPORT} is another release's (tag or commit)")
    if passport.get("release_signature") not in ("signed", "unsigned"):
        raise PassportUnreadable(f"{tag}: {PASSPORT} release_signature must be signed or unsigned")
    boards = {b["id"] for b in manifest["boards"]}
    images = passport.get("images")
    if not isinstance(images, list):
        raise PassportUnreadable(f"{tag}: {PASSPORT} has no images")
    for image in images:
        what = f"{tag}/{image.get('board')}: {PASSPORT}"
        if image.get("board") not in boards:
            raise SiteError(f"{what}: no such board in the release")
        updater = image.get("updater") or {}
        if not isinstance(updater.get("kind"), str) or not isinstance(updater.get("trust"), str):
            raise PassportUnreadable(f"{what}: updater needs kind and trust")
        backends = image.get("backends")
        if not isinstance(backends, list) or not backends:
            raise PassportUnreadable(f"{what}: no backends")
        for backend in backends:
            level = (backend.get("evidence") or {}).get("level")
            if not isinstance(level, str) or not level:
                raise PassportUnreadable(f"{what}: evidence level of {backend.get('backend')!r}")
            known = backend.get("known_issue")
            if known is not None and (not isinstance(known, dict) or not isinstance(known.get("summary"), str)
                                      or not isinstance(known.get("affects"), list)):
                raise PassportUnreadable(f"{what}: known_issue of {backend.get('backend')!r}")
        for path in image.get("recovery") or []:
            if not isinstance(path.get("available"), bool) or not isinstance(path.get("how"), str):
                raise PassportUnreadable(f"{what}: recovery entries need available and how")


def fetch_passport(release: dict, manifest: dict) -> dict | None:
    """The release's passport, checked against its manifest's `extra_files` entry (a signed release lists it
    there, so its signature covers it) or else its SHA256SUMS, and read against its manifest; None without
    one."""
    tag = release["tag_name"]
    item = asset(release, PASSPORT)
    if item is None:
        return None
    raw = http_get(item["browser_download_url"])
    listed = next((f for f in manifest.get("extra_files") or [] if isinstance(f, dict) and f.get("name") == PASSPORT),
                  None)
    if listed is not None:
        if len(raw) != listed.get("size") or hashlib.sha256(raw).hexdigest() != listed.get("sha256"):
            raise SiteError(f"{tag}: {PASSPORT} does not match release-manifest.json")
    else:
        sums = asset(release, "SHA256SUMS")
        if sums is None:
            raise SiteError(f"{tag}: {PASSPORT} without SHA256SUMS")
        want = sha256sums(http_get(sums["browser_download_url"]).decode(errors="replace")).get(PASSPORT)
        if want is None or hashlib.sha256(raw).hexdigest() != want:
            raise SiteError(f"{tag}: {PASSPORT} does not match SHA256SUMS")
    try:
        passport = json.loads(raw)
    except json.JSONDecodeError as error:
        raise PassportUnreadable(f"{tag}: {PASSPORT}: {error}") from error
    validate_passport(passport, manifest, tag)
    return passport


def erase_only(board: dict) -> bool:
    """Installed only with an erase: the whole flash image at 0x0 after the backup (`usb_erase`, a
    `flash` of the full image alone: the hub's HMG-01 Plus lite images)."""
    files = board.get("files", {})
    return (board.get("usb_erase") is True and board.get("flash") == ["full"]
            and files.get("full", {}).get("offset") == 0)


def web_install(board: dict) -> bool:
    """False: listed with its install steps, never installed through ESP Web Tools. An erase-only board
    is installed whatever its `web_install`."""
    return board.get("web_install", True) is not False or erase_only(board)


def dongle_max_flow(board: dict) -> bool:
    """Installed by the page's SONOFF Dongle Max flow, never by ESP Web Tools: a board without web install on
    SONOFF's stock layout (16 MB ESP32) with the app for ota_1, the 4 KiB otadata sector 1 and the SHA-256 of
    the stock partition table (the page compares the chip's)."""
    files = board.get("files", {})
    table = board.get("stock_partition_table") or {}
    return (not web_install(board) and board.get("layout") == DONGLE_MAX_LAYOUT
            and board.get("chip_family") == "ESP32" and board.get("flash_size") == "16MB"
            and all((files.get(role) or {}).get("offset") == offset for role, offset in DONGLE_MAX_PARTS.items())
            and files["otadata_ota1"].get("size") == 0x1000
            and table.get("offset") == 0x8000 and table.get("size") == 0xC00
            and re.fullmatch(r"[0-9a-f]{64}", str(table.get("sha256", ""))) is not None)


def dongle_max_parts(board: dict) -> list[str]:
    """The roles the Dongle Max flow copies onto the site: its two parts and an optional part the release has at
    its place."""
    files = board.get("files", {})
    optional = [role for role, (offset, limit) in DONGLE_MAX_OPTIONAL.items()
                if role in files and files[role].get("offset") == offset and 0 < files[role].get("size", 0) <= limit]
    return [*DONGLE_MAX_PARTS, *optional]


def host_parts(board: dict) -> tuple[str, ...]:
    """The roles of the parts the board's `host_install` firmware downloads from the site."""
    return HOST_INSTALL_PARTS.get(board.get("host_install"), ())


def copy_image(release: dict, item: dict, directory: Path) -> None:
    """A release asset into the site, checked against the release manifest (size and SHA-256)."""
    target = directory / item["name"]
    if target.exists():
        return
    source = asset(release, item["name"])
    if source is None:
        raise SiteError(f"{release['tag_name']}: asset {item['name']} missing")
    data = http_get(source["browser_download_url"])
    if len(data) != item["size"] or hashlib.sha256(data).hexdigest() != item["sha256"]:
        raise SiteError(f"{release['tag_name']}: {item['name']} does not match release-manifest.json")
    target.write_bytes(data)


def esp_web_tools_manifest(manifest: dict, board: dict, erase: bool) -> dict:
    improv = board.get("improv") or {}
    name = improv.get("firmware") or manifest["name"]
    return {
        # A different name than the running Improv firmware reports makes ESP
        # Web Tools treat the install as new, so the erase manifest always
        # erases; the update manifest asks (unticked by default) instead.
        "name": f"{name} (erase)" if erase else name,
        "version": manifest["version"],
        "new_install_prompt_erase": not erase,
        "new_install_improv_wait_time": improv.get("wait_time", 0),
        "builds": [{
            "chipFamily": board["chip_family"],
            "parts": [{"path": board["files"][role]["name"], "offset": board["files"][role]["offset"]}
                      for role in board["flash"]],
        }],
    }


def flash_bytes(size: str) -> int:
    m = re.fullmatch(r"(\d+)\s*([KM])B", str(size).strip().upper())
    if m is None:
        raise SiteError(f"bad flash size {size!r}")
    return int(m.group(1)) << (10 if m.group(2) == "K" else 20)


def psram_match(board: dict) -> list[int] | None:
    match = (board.get("match") or {}).get("embedded_psram_mb")
    if match is not None and (not isinstance(match, list) or not all(isinstance(n, int) for n in match)):
        raise SiteError(f"{board.get('id')}: match.embedded_psram_mb must be a list of MB")
    return match


def mark_size_groups(boards: list[dict], product_name: str) -> None:
    """Boards of one release that differ only in flash size and/or PSRAM
    (same product, firmware, chip and host link) form a size group: the page
    reads the chip's flash ID and embedded PSRAM and offers only images that
    fit, the largest flash first. A board's `match.embedded_psram_mb` lists
    the PSRAM sizes it is for (absent: any). A release manifest may name the
    group itself (`size_group`, `size_group_title`)."""
    keyed: dict[str, list[dict]] = {}
    for board in boards:
        if not web_install(board):
            continue
        # A feature *string* is a different build (the NCP's Cargo features per transport); a feature
        # *list* (hub: ["mqtt"] on 8 MB only) describes what an image of the group includes.
        features = board.get("features") if isinstance(board.get("features"), str) else ""
        key = board.get("size_group") or "|".join(
            [str(board.get(k) or "") for k in ("product", "firmware", "chip_family", "transport")] + [features])
        keyed.setdefault(key, []).append(board)
    for members in keyed.values():
        sizes = {flash_bytes(b["flash_size"]) for b in members}
        variants = {(flash_bytes(b["flash_size"]), tuple(sorted(psram_match(b) or ()))) for b in members}
        if len(members) < 2 or len(variants) != len(members):
            continue
        ids = os.path.commonprefix([b["id"] for b in members]).rstrip("-")
        titles = os.path.commonprefix([b["title"] for b in members]).rstrip(" (:,")
        label = " / ".join(f"{n >> 20} MB" for n in sorted(sizes))
        psram = sorted({b["psram"] for b in members if b.get("psram")})
        if psram:
            label += ", " + "/".join(psram) + " PSRAM"
        group = members[0].get("size_group") or ids or members[0]["id"]
        title = members[0].get("size_group_title") or f"{titles} ({label}, detected): {product_name}"
        for board in members:
            board["size_group"] = group
            board["size_group_title"] = title
    for board in boards:
        board["flash_bytes"] = flash_bytes(board["flash_size"])


def fingerprint(entries: list[tuple[str, str, str]]) -> str:
    """Identity of the published release set: (repo, tag, manifest SHA-256)."""
    return hashlib.sha256(json.dumps(sorted(entries)).encode()).hexdigest()


def fetch_full(release: dict, signed: dict) -> bytes | None:
    """The full manifest the signed one names (FULL_ROLE), checked against that entry's size and SHA-256 (so the
    signature covers it) and against the signed one's tag and repository; None when it names none."""
    tag = release["tag_name"]
    entry = next((f for f in signed.get("extra_files") or [] if isinstance(f, dict) and f.get("role") == FULL_ROLE),
                 None)
    if entry is None:
        return None
    name = str(entry.get("name", ""))
    if not SAFE_NAME.match(name):
        raise SiteError(f"{tag}: bad full manifest name {name!r}")
    item = asset(release, name)
    if item is None:
        raise SiteError(f"{tag}: release-manifest.json names {name}, which the release does not have")
    data = http_get(item["browser_download_url"])
    if len(data) != entry.get("size") or hashlib.sha256(data).hexdigest() != entry.get("sha256"):
        raise SiteError(f"{tag}: {name} does not match release-manifest.json")
    full = json.loads(data)
    if full.get("tag") != signed.get("tag") or full.get("repository") != signed.get("repository"):
        raise SiteError(f"{tag}: {name} is another release's")
    return data


def collect(repos: list[str], keep: int, signatures: bool = False) -> list[tuple]:
    """(repo, release, manifest, its bytes, full manifest bytes, signature bytes, statements bytes) per release.
    `manifest` is what the site reads: the full manifest when the signed one names one (FULL_ROLE), else the
    signed one; `its bytes` are always the signed manifest's (the signature's and the fingerprint's). The last
    two only with `signatures` and when the release has them."""
    out = []
    for spec in repos:
        repo, prefix = parse_repo(spec)
        for release in list_releases(repo, prefix, keep):
            item = asset(release, "release-manifest.json")
            raw = http_get(item["browser_download_url"]) if item else None
            manifest = json.loads(raw) if raw else None
            full_raw = fetch_full(release, manifest) if manifest is not None else None
            if full_raw is not None:
                manifest = json.loads(full_raw)
            if manifest is not None:
                validate_manifest(manifest, release["tag_name"])
            extra = [None, None]
            if signatures and manifest is not None:
                for i, name in enumerate((SIG_ASSET, IMAGES_ASSET)):
                    a = asset(release, name)
                    extra[i] = http_get(a["browser_download_url"]) if a else None
            out.append((repo, release, manifest, raw, full_raw, *extra))
    return out


@functools.lru_cache(maxsize=None)
def signing_tool():
    """tools/ncp-release/sign_manifest.py, loaded on use: `resolve` and `live` run from a sparse checkout of
    this file alone."""
    spec = importlib.util.spec_from_file_location("sign_manifest", Path(__file__).resolve().parent / "ncp-release/sign_manifest.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def release_keys(root: Path) -> list[Path]:
    """The committed release keys (none yet: every release `unchecked` or `unsigned`)."""
    return [root / name for name in KEY_FILES if (root / name).is_file()]


def trust_keys(keys: list[Path]) -> list[dict]:
    """The page's anchors: each key's id and raw public key (hex)."""
    if not keys:
        return []
    sm = signing_tool()
    return [{"id": sm.key_id(raw), "public_key": raw.hex()} for raw in (sm.raw_public_key(k, public=True) for k in keys)]


def channel(tag: str, prerelease: bool) -> str:
    """From the tag and GitHub's pre-release flag, never from the manifest (an unsigned one is anyone's):
    `dev` only for a `-dev…` tag published as a pre-release; any other suffix `prerelease`."""
    pre = (tag_version(tag) or "").partition("-")[2]
    if not pre:
        return "stable"
    return "dev" if prerelease and pre.split(".")[0].startswith("dev") else "prerelease"


def check_signature(tag: str, manifest: dict, raw: bytes, sig_raw: bytes | None, images_raw: bytes | None,
                    keys: list[Path], prerelease: bool = False, full_raw: bytes | None = None) -> tuple[dict, dict]:
    """The release's signature for releases.json and its file statements by (board, role). With committed
    keys a signature or a statement that does not verify is an error (nothing of the release is published).
    `raw` is the signed manifest's bytes, `full_raw` the full manifest's it names (statements cover the files of
    both)."""
    sm = signing_tool()
    info = {"state": "unsigned" if sig_raw is None else "unchecked", "channel": channel(tag, prerelease)}
    statements = {}
    if images_raw is not None:
        try:
            doc = json.loads(images_raw)
            wanted = {s["statement"] for s in sm.statements(manifest)}
            if full_raw is not None:
                wanted |= {s["statement"] for s in sm.statements(json.loads(raw))}
            statements = {(e["board"], e["role"]): e for e in doc.get("images", [])
                          if isinstance(e, dict) and e.get("statement") in wanted}
        except (ValueError, KeyError, TypeError, sm.SignError) as error:
            raise SiteError(f"{tag}: {IMAGES_ASSET}: {error}") from None
    if not keys:
        return info, statements
    if sig_raw is None:
        if images_raw is not None:
            raise SiteError(f"{tag}: {IMAGES_ASSET} without {SIG_ASSET}")
        return info, {}
    with tempfile.TemporaryDirectory() as d:
        mpath = Path(d, "release-manifest.json")
        mpath.write_bytes(raw)
        if full_raw is not None:
            # Beside it, as in the release: the statements' check reads it (sign_manifest.full_manifest).
            entry = next(f for f in json.loads(raw)["extra_files"] if f.get("role") == FULL_ROLE)
            Path(d, entry["name"]).write_bytes(full_raw)
        try:
            info["key_id"] = sm.verify_bytes(keys, raw, json.loads(sig_raw), f"{tag}: {SIG_ASSET}")
            if images_raw is not None:
                Path(d, IMAGES_ASSET).write_bytes(images_raw)
                sm.verify_images(keys, mpath, Path(d, IMAGES_ASSET))
        except (sm.SignError, ValueError) as error:
            raise SiteError(f"{tag}: {error}") from None
    info["state"] = "verified"
    return info, statements


def version_key(version: str) -> tuple | None:
    """A sortable `MAJOR.MINOR.PATCH[-PRE]` (a pre-release before its release); None: not one."""
    m = re.fullmatch(r"(\d+)\.(\d+)\.(\d+)(?:-([0-9A-Za-z.]+))?", str(version))
    if m is None:
        return None
    pre = m.group(4)
    parts = tuple((0, int(p), "") if p.isdigit() else (1, 0, p) for p in pre.split(".")) if pre else ()
    return (int(m.group(1)), int(m.group(2)), int(m.group(3)), 0 if pre else 1, parts)


def check_unsigned(repo: str, tag: str, manifest: dict, signature: dict, newest_signed: tuple | None,
                   keys: list[Path]) -> None:
    """With committed keys, an unsigned production release must be one from before signing: at most its tag
    prefix's `UNSIGNED_UNTIL` and not newer than its repository's newest signed release, by the tag's version
    (validate_manifest: the manifest's is the same). A development build (a `-dev.N` tag published as a GitHub
    pre-release, never signed) is listed as such; without keys nothing is checked."""
    if not keys or signature["state"] != "unsigned" or signature["channel"] == "dev":
        return
    version = version_key(tag_version(tag))
    until = next((v for prefix, v in UNSIGNED_UNTIL.items() if tag.startswith(prefix)), None)
    if version is None or (until is not None and version > version_key(until)) \
            or (newest_signed is not None and version > newest_signed):
        limit = f"{tag.split('v', 1)[0]}v{until}" if until else "the newest signed release"
        raise SiteError(f"{repo} {tag}: unsigned, and newer than {limit}: a production release from after signing "
                        f"must be signed (docs/release-signing.md); refused")


def cmd_fetch(args: argparse.Namespace) -> None:
    out = Path(args.out)
    if out.exists():
        raise SiteError(f"{out} exists; refusing to mix stale images in")
    (out / "releases").mkdir(parents=True)
    products: dict[str, dict] = {}
    entries = []
    keys_dir = getattr(args, "keys", None)
    keys = release_keys(Path(keys_dir) if isinstance(keys_dir, str) else ROOT)
    checked = []
    newest_signed: dict[str, tuple] = {}
    for repo, release, manifest, raw, full_raw, sig_raw, images_raw in collect(args.repo, args.keep, signatures=True):
        tag = release["tag_name"]
        if manifest is None:
            print(f"skip {repo} {tag}: no release-manifest.json", file=sys.stderr)
            continue
        signature, statements = check_signature(tag, manifest, raw, sig_raw, images_raw, keys,
                                                prerelease=bool(release["prerelease"]), full_raw=full_raw)
        print(f"{repo} {tag}: signature {signature['state']}{' ' + signature.get('key_id', '') if 'key_id' in signature else ''}, "
              f"{len(statements)} statement(s)", file=sys.stderr)
        version = version_key(tag_version(tag))
        if signature["state"] == "verified" and version is not None:
            newest_signed[repo] = max(version, newest_signed.get(repo, version))
        checked.append((repo, release, manifest, raw, full_raw, sig_raw, signature, statements))
    for repo, release, manifest, raw, full_raw, sig_raw, signature, statements in checked:
        tag = release["tag_name"]
        check_unsigned(repo, tag, manifest, signature, newest_signed.get(repo), keys)
        passport, passport_error = None, None
        try:
            passport = fetch_passport(release, manifest)
        except PassportUnreadable as error:
            passport_error = str(error)
            print(f"warning: {passport_error}; {tag} is listed without its passport", file=sys.stderr)
        except SiteError as error:
            # SHA256SUMS or the release itself disagree with it: nothing of this release is served.
            print(f"skip {repo} {tag}: {error}", file=sys.stderr)
            continue
        passports = {image["board"]: image for image in (passport or {}).get("images", [])}
        entries.append((repo, tag, hashlib.sha256(raw).hexdigest()))
        directory = out / "releases" / tag
        directory.mkdir()
        # The page verifies the manifest it reads here, in the browser, before it offers an install.
        (directory / "release-manifest.json").write_bytes(raw)
        if sig_raw is not None:
            (directory / SIG_ASSET).write_bytes(sig_raw)
        full_name = None
        if full_raw is not None:
            # The full manifest the signed one names by its SHA-256: the page checks it against that entry.
            full_name = next(f["name"] for f in json.loads(raw)["extra_files"] if f.get("role") == FULL_ROLE)
            (directory / full_name).write_bytes(full_raw)
        boards = []
        downloads = {a["name"]: a["browser_download_url"] for a in release["assets"]}
        # Gecko bootloader images (the SONOFF Dongle Max's EFR32MG24: the ZRHP NCP and the NV clear): never installed
        # by the page, which cannot reach that chip, but copied onto the site with their statements for the hub's web
        # UI, which installs them through the MG24's Gecko bootloader and cannot fetch release assets (no CORS).
        gecko_images = []
        for image in manifest.get("gecko_images") or []:
            copy_image(release, image["file"], directory)
            stmt = statements.get((image["id"], "file"))
            gecko_images.append({
                "id": image["id"], "title": image.get("title"), "kind": image.get("kind"),
                "chip_family": image.get("chip_family"), "app_version": image.get("app_version"),
                "file": {k: image["file"][k] for k in ("name", "size", "sha256")},
                "download": downloads.get(image["file"]["name"]),
                "site": f"releases/{tag}/{image['file']['name']}",
                **({"statement": stmt["statement"], "statement_signature": stmt["signature"]} if stmt else {}),
            })
        for board in manifest["boards"]:
            manifests = {}
            on_site = {}
            guided = dongle_max_flow(board)
            if not web_install(board):
                # Only linked: the page offers no ESP Web Tools install, so nothing of it goes onto the site
                # but the Dongle Max parts its own flow writes and the parts its host downloads.
                for item in board["files"].values():
                    if item["name"] not in downloads:
                        raise SiteError(f"{tag}: asset {item['name']} missing")
                for role in dongle_max_parts(board) if guided else ():
                    copy_image(release, board["files"][role], directory)
                    on_site[role] = f"releases/{tag}/{board['files'][role]['name']}"
            else:
                for role in board["flash"]:
                    copy_image(release, board["files"][role], directory)
                for mode in ("erase",) if erase_only(board) else ("update", "erase"):
                    name = f"{board['id']}.{mode}.json"
                    (directory / name).write_text(json.dumps(
                        esp_web_tools_manifest(manifest, board, mode == "erase"), indent=2) + "\n")
                    manifests[mode] = f"releases/{tag}/{name}"
            for role in host_parts(board):
                copy_image(release, board["files"][role], directory)
                on_site[role] = f"releases/{tag}/{board['files'][role]['name']}"
            files = []
            for role, item in board["files"].items():
                entry = {"role": role, **item, "download": downloads.get(item["name"]),
                         **({"site": on_site[role]} if role in on_site else {})}
                stmt = statements.get((board["id"], role))
                if stmt is not None:
                    entry["statement"] = stmt["statement"]
                    entry["statement_signature"] = stmt["signature"]
                files.append(entry)
            fw = board.get("fw_update")
            fw_entry = fw and {**fw, "download": downloads.get(fw["file"]["name"])}
            if fw_entry and host_parts(board):
                # The host also installs it over the NCP's own link (ZRHP `FW_*`): a hub without TLS gets it
                # through the browser, from the site, with its statement.
                copy_image(release, fw["file"], directory)
                fw_entry["site"] = f"releases/{tag}/{fw['file']['name']}"
                stmt = statements.get((board["id"], "fw_update"))
                if stmt is not None:
                    fw_entry["statement"] = stmt["statement"]
                    fw_entry["statement_signature"] = stmt["signature"]
            boards.append({
                **{k: v for k, v in board.items() if k not in ("files", "fw_update")},
                "web_install": web_install(board),
                "erase_only": erase_only(board),
                "guided": "dongle-max" if guided else None,
                "files": files,
                "fw_update": fw_entry,
                "manifests": manifests,
                "passport": passports.get(board["id"]),
            })
        mark_size_groups(boards, manifest["name"])
        product = products.setdefault(manifest["product"], {
            "product": manifest["product"], "name": manifest["name"], "repository": repo, "releases": []})
        product["releases"].append({
            "tag": tag,
            "version": manifest["version"],
            "prerelease": bool(release["prerelease"]),
            "channel": signature["channel"],
            "signature": {k: v for k, v in signature.items() if k != "channel"},
            "date": manifest.get("date") or release["published_at"],
            "published": release["published_at"],
            "commit": manifest["commit"],
            "build_id": manifest.get("build_id"),
            "zrhp": manifest.get("zrhp"),
            "components": manifest.get("components"),
            "url": release["html_url"],
            "manifest_download": downloads.get("release-manifest.json"),
            "full_manifest_download": downloads.get(full_name) if full_name else None,
            "signature_download": downloads.get(SIG_ASSET),
            "sha256sums_download": downloads.get("SHA256SUMS"),
            # Release-wide parts of the passport; None: the release has none.
            "passport": passport and {
                "release_signature": passport["release_signature"],
                "levels": passport.get("levels"),
                "release_gates": passport.get("release_gates"),
                "download": downloads.get(PASSPORT),
            },
            "passport_error": passport_error,
            "gecko_images": gecko_images,
            "boards": boards,
        })
    index = {
        "schema": SCHEMA,
        "generated": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "keep": args.keep,
        "fingerprint": fingerprint(entries),
        "trust": {"release_keys": trust_keys(keys)},
        "products": list(products.values()),
    }
    (out / "releases.json").write_text(json.dumps(index, indent=2) + "\n")
    print(f"{len(entries)} release(s): " + ", ".join(tag for _, tag, _ in entries) if entries else "no releases yet")


def cmd_check(args: argparse.Namespace) -> None:
    """Every ESP Web Tools manifest resolves to files whose SHA-256 is the
    one the release manifest promised; so do the SONOFF Dongle Max flow's parts
    and the parts a host firmware downloads (`host_install`), and the Gecko
    bootloader images (`gecko_images`)."""
    root = Path(args.dir)
    index = json.loads((root / "releases.json").read_text())
    count = guided = hosted = gecko = 0
    for product in index["products"]:
        for release in product["releases"]:
            for image in release.get("gecko_images") or []:
                where = f"{release['tag']}/{image['id']}"
                if image.get("site") != f"releases/{release['tag']}/{image['file']['name']}":
                    raise SiteError(f"{where}: not on the site as the release has it")
                if hashlib.sha256((root / image["site"]).read_bytes()).hexdigest() != image["file"]["sha256"]:
                    raise SiteError(f"{where}: {image['file']['name']} SHA-256 mismatch")
                gecko += 1
            for board in release["boards"]:
                sums = {f["name"]: f["sha256"] for f in board["files"]}
                where = f"{release['tag']}/{board['id']}"
                # The copies on the site: the Dongle Max flow's (exactly the app and otadata sector 1, at the
                # release's places) and the host's, as the release has them; nothing else.
                dongle = board.get("guided") == "dongle-max" and board.get("web_install") is False
                host = set(host_parts(board))
                on_site = {f["role"]: f for f in board["files"] if f.get("site")}
                # The flow's optional parts are copied when the release has them at their place.
                optional = {r for r, (offset, limit) in DONGLE_MAX_OPTIONAL.items()
                            if any(f["role"] == r and f.get("offset") == offset and 0 < f["size"] <= limit
                                   for f in board["files"])} if dongle else set()
                want = (set(DONGLE_MAX_PARTS) | optional if dongle else set()) | host
                if set(on_site) != want:
                    raise SiteError(f"{where}: site copies {sorted(on_site)}, expected {sorted(want)}")
                for role, f in on_site.items():
                    if (f["site"] != f"releases/{release['tag']}/{f['name']}"
                            or dongle and role in DONGLE_MAX_PARTS and f.get("offset") != DONGLE_MAX_PARTS[role]
                            or dongle and role in DONGLE_MAX_OPTIONAL and f.get("offset") != DONGLE_MAX_OPTIONAL[role][0]):
                        raise SiteError(f"{where}: {f['name']} is not the release's {role}")
                    if hashlib.sha256((root / f["site"]).read_bytes()).hexdigest() != f["sha256"]:
                        raise SiteError(f"{where}: {f['name']} SHA-256 mismatch")
                fw = board.get("fw_update")
                if host and fw:
                    # The in-band update file a host installs: on the site as the release has it.
                    if fw.get("site") != f"releases/{release['tag']}/{fw['file']['name']}":
                        raise SiteError(f"{where}: fw_update not on the site for its host")
                    if hashlib.sha256((root / fw["site"]).read_bytes()).hexdigest() != fw["file"]["sha256"]:
                        raise SiteError(f"{where}: {fw['file']['name']} SHA-256 mismatch")
                elif fw and fw.get("site"):
                    raise SiteError(f"{where}: fw_update on the site without a host that installs it")
                guided += dongle
                hosted += bool(host)
                if board.get("web_install") is False:
                    stray = [p.name for p in (root / "releases" / release["tag"]).glob(f"{board['id']}.*.json")]
                    if board["manifests"] or stray:
                        raise SiteError(f"{where}: ESP Web Tools manifest for a board without web install")
                    continue
                if board.get("erase_only") and set(board["manifests"]) != {"erase"}:
                    raise SiteError(f"{release['tag']}/{board['id']}: an erase-only board with an update manifest")
                for mode, rel in board["manifests"].items():
                    path = root / rel
                    manifest = json.loads(path.read_text())
                    if not isinstance(manifest.get("name"), str) or not manifest.get("builds"):
                        raise SiteError(f"{rel}: not an ESP Web Tools manifest")
                    if manifest["new_install_prompt_erase"] != (mode == "update"):
                        raise SiteError(f"{rel}: wrong erase policy")
                    for build in manifest["builds"]:
                        if build["chipFamily"] not in CHIP_FAMILIES or not build["parts"]:
                            raise SiteError(f"{rel}: bad build")
                        for part in build["parts"]:
                            data = (path.parent / part["path"]).read_bytes()
                            if hashlib.sha256(data).hexdigest() != sums[part["path"]]:
                                raise SiteError(f"{rel}: {part['path']} SHA-256 mismatch")
                            if not isinstance(part["offset"], int):
                                raise SiteError(f"{rel}: offset must be a number")
                    count += 1
    print(f"{count} ESP Web Tools manifest(s) verified, {guided} SONOFF Dongle Max part set(s), "
          f"{hosted} host download set(s), {gecko} Gecko image(s)")


def live_status(site: str) -> dict | None:
    for rel in ("flasher/sensor/status.json", "flasher/status.json"):
        try:
            return json.loads(http_get(f"{site.rstrip('/')}/{rel}?t={int(time.time())}", attempts=2))
        except (SiteError, json.JSONDecodeError):
            continue
    return None


def live_fingerprint(site: str) -> str | None:
    try:
        return json.loads(http_get(f"{site.rstrip('/')}/flasher/releases.json?t={int(time.time())}", attempts=2))["fingerprint"]
    except (SiteError, json.JSONDecodeError, KeyError):
        return None


def api_items(path: str, key: str) -> list[dict]:
    items: list[dict] = []
    for page in range(1, 11):
        sep = "&" if "?" in path else "?"
        batch = json.loads(http_get(f"{API}/repos/{SENSOR_REPO}/actions/{path}{sep}per_page=100&page={page}", api=True))[key]
        items += batch
        if len(batch) < 100:
            break
    return items


def missing_firmware(run_id: str) -> str | None:
    """Why the site cannot take the sensor firmware of this CI run now (its latest attempt), or None."""
    have = {a["name"] for a in api_items(f"runs/{run_id}/artifacts", "artifacts") if not a["expired"]}
    lacks = [name for _, name in SENSOR_ARTIFACTS.values() if name not in have]
    if lacks:
        return "has no " + ", ".join(lacks)
    jobs = api_items(f"runs/{run_id}/jobs?filter=latest", "jobs")
    results = {job["name"]: job["conclusion"] or job["status"] for job in jobs}
    for name, _ in SENSOR_ARTIFACTS.values():
        if results.get(name) != "success":
            return f"{name}: {results.get(name, 'not in the run')}"
    return None


def failed_job(run_id: str) -> str | None:
    for job in api_items(f"runs/{run_id}/jobs?filter=latest", "jobs"):
        if job["conclusion"] in ("failure", "timed_out"):
            return job["name"]
    return None


def pick_firmware(live_run: str) -> tuple[str, str]:
    """The CI run whose sensor firmware the site takes, and its commit ("" for the live site's own run);
    ("0", "") when there is none. The log says why."""
    if live_run != "0":
        try:
            why = missing_firmware(live_run)
        except SiteError as error:
            why = str(error)
        if why is None:
            print(f"sensor firmware: run {live_run}, as on the live site")
            return live_run, ""
        print(f"sensor firmware: not run {live_run} (the live site's): {why}")
    runs = json.loads(http_get(f"{API}/repos/{SENSOR_REPO}/actions/workflows/ci.yml/runs"
                               f"?branch=master&event=push&per_page={SENSOR_RUNS}", api=True))["workflow_runs"]
    for run in runs:
        run_id, state = str(run["id"]), run["conclusion"] or run["status"]
        if run_id == live_run:
            continue
        why = missing_firmware(run_id)
        if why is None and (failed := failed_job(run_id)):
            why = f"failed: {failed}"
        if why is None:
            print(f"sensor firmware: run {run_id} ({state}, {run['head_sha'][:8]}), the newest on master that has it")
            return run_id, run["head_sha"]
        print(f"sensor firmware: not run {run_id} ({state}, {run['head_sha'][:8]}): {why}")
    print(f"::warning::none of the last {len(runs)} CI runs on master has the sensor firmware: the site goes out without it")
    return "0", ""


def cmd_live(args: argparse.Namespace) -> None:
    status = live_status(args.site) or {}
    print(status.get("revision", ""))


def cmd_resolve(args: argparse.Namespace) -> None:
    status = live_status(args.site)
    revision, run_id, jobs = "", "0", dict.fromkeys(SENSOR_JOBS, "skipped")
    firmware_revision = ""
    if status and re.fullmatch(r"[0-9a-f]{40}", status.get("revision", "")):
        revision = status["revision"]
        match = re.search(r"/actions/runs/(\d+)", status.get("workflow_run", ""))
        if match and status.get("firmware_available"):
            run_id = match.group(1)
            jobs.update({k: v for k, v in status.get("firmware_jobs", {}).items() if k in jobs})
            firmware_revision = status.get("firmware_revision", revision)
    if args.revision:
        revision = args.revision
    if not revision:
        raise SiteError("no live site status and no --revision")
    entries = [(repo, release["tag_name"], hashlib.sha256(raw).hexdigest())
               for repo, release, manifest, raw, *_ in collect(args.repo, args.keep) if manifest is not None]
    wanted = fingerprint(entries)
    live = live_fingerprint(args.site)
    changed = args.force or live != wanted
    if changed:
        try:
            picked, commit = pick_firmware(run_id)
        except SiteError as error:
            picked, commit = run_id, ""
            print(f"::warning::sensor firmware: {error}; staying with run {run_id}")
        if picked != run_id:
            run_id, firmware_revision = picked, commit
            jobs = dict.fromkeys(SENSOR_JOBS, "success" if picked != "0" else "skipped")
    outputs = {"revision": revision, "sensor_run_id": run_id,
               "firmware_revision": firmware_revision or revision, **{f"{k}_result": v for k, v in jobs.items()},
               "changed": str(changed).lower(), "fingerprint": wanted}
    print(json.dumps({**outputs, "live_fingerprint": live}, indent=2))
    if os.environ.get("GITHUB_OUTPUT"):
        with open(os.environ["GITHUB_OUTPUT"], "a") as f:
            f.writelines(f"{k}={v}\n" for k, v in outputs.items())


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    p = sub.add_parser("fetch")
    p.add_argument("--repo", action="append")
    p.add_argument("--keep", type=int, default=DEFAULT_KEEP)
    p.add_argument("--out", required=True)
    p.add_argument("--keys", help="the repository root whose keys/ has the release keys (default: this checkout)")
    p.set_defaults(func=cmd_fetch)
    p = sub.add_parser("check")
    p.add_argument("dir")
    p.set_defaults(func=cmd_check)
    p = sub.add_parser("resolve")
    p.add_argument("--site", default=SITE)
    p.add_argument("--repo", action="append")
    p.add_argument("--keep", type=int, default=DEFAULT_KEEP)
    p.add_argument("--force", action="store_true")
    p.add_argument("--revision", default="")
    p.set_defaults(func=cmd_resolve)
    p = sub.add_parser("live")
    p.add_argument("--site", default=SITE)
    p.set_defaults(func=cmd_live)
    args = parser.parse_args()
    if getattr(args, "repo", False) is None:
        args.repo = DEFAULT_REPOS
    try:
        args.func(args)
    except (SiteError, OSError, KeyError, ValueError) as error:
        sys.exit(f"flasher_site: {error}")


if __name__ == "__main__":
    main()
