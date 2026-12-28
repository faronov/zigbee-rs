#!/usr/bin/env python3
"""Assemble the Pages site: the book, the release web flasher and the CI
sensor flasher, publishing sensor firmware only when every required job passes.

Layout of the site:
  /                     the mdBook
  /flasher/             release flasher (docs/flasher/index.html, its SONOFF
                        Dongle Max module dmax.js, the English/Russian strings
                        i18n.js and strings.*.js), images of tagged releases
                        (tools/flasher_site.py fetch) and a vendored ESP Web
                        Tools and esptool-js
  /flasher/console/     Web Serial console with Wi-Fi setup (docs/flasher/console.html)
  /flasher/sensor/      CI sensor flasher (docs/flasher/sensor.html)
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import re
import shutil


CHIPS = ("ESP32-C6", "ESP32-H2")
RESULTS = ("success", "failure", "cancelled", "skipped")


def replace_slot(template: str, name: str, content: str) -> str:
    start = f"<!-- {name}_START -->"
    end = f"<!-- {name}_END -->"
    if template.count(start) != 1 or template.count(end) != 1:
        raise ValueError(f"expected one {name} template slot")
    before, rest = template.split(start)
    _, after = rest.split(end)
    return before + start + "\n" + content + "\n" + end + after


def prepare(
    book: Path,
    flasher: Path,
    firmware: Path,
    output: Path,
    revision: str,
    run_id: int,
    results: dict[str, str],
    releases: Path,
    vendor: Path,
    firmware_revision: str = "",
) -> None:
    # The sensor firmware's commit, when it is not of the site's (`flasher_site.py resolve`).
    firmware_revision = firmware_revision or revision
    if any(re.fullmatch(r"[0-9a-f]{40}", r) is None for r in (revision, firmware_revision)) or run_id <= 0:
        raise ValueError("expected a full commit SHA and positive workflow run ID")
    if set(results) != {"esp32c6", "esp32h2", "bl702"}:
        raise ValueError("all three firmware job results are required")
    if any(result not in RESULTS for result in results.values()):
        raise ValueError("unknown firmware job result")
    if output.exists():
        raise ValueError("refusing to reuse a site directory with potentially stale firmware")
    if not (book / "index.html").is_file() or (book / "flasher").exists():
        raise ValueError("expected a built book without the reserved flasher directory")
    if not (releases / "releases.json").is_file():
        raise ValueError("expected fetched releases (tools/flasher_site.py fetch)")
    if not (vendor / "esp-web-tools" / "install-button.js").is_file() or \
            not (vendor / "esptool-js" / "bundle.js").is_file():
        raise ValueError("expected vendor/esp-web-tools (dist/web) and vendor/esptool-js (bundle.js)")

    available = all(result == "success" for result in results.values())
    files = [f"{chip.lower().replace('-', '')}-sensor.bin" for chip in CHIPS]
    if available:
        for name in files:
            if not (firmware / name).is_file() or (firmware / name).stat().st_size == 0:
                raise ValueError(f"qualified firmware artifact is missing or empty: {name}")

    run_url = f"https://github.com/faronov/zigbee-rs/actions/runs/{run_id}"
    # English, and the keys of docs/flasher/strings.*.js the page translates them with.
    status = (
        '<span data-i18n="sen.passed">Prebuilt firmware passed the required CI checks.</span>'
        if available else
        '<span data-i18n="sen.unavailable">Prebuilt firmware is unavailable: required firmware checks did not all pass.</span>'
    )
    status += (
        f' <span data-i18n="sen.revision">Revision</span> <code>{firmware_revision[:7]}</code>. '
        f'<a href="{run_url}" data-i18n="sen.ci_results">View CI results</a>. '
        '<span data-i18n="sen.not_hw">Build checks do not replace hardware qualification.</span>'
    )
    button = (
        '<esp-web-install-button manifest="./manifest.json">'
        '<button slot="activate"><span data-i18n="sen.install_button">Install Zigbee Sensor</span></button>'
        "</esp-web-install-button>"
        if available else
        '<button disabled><span data-i18n="sen.unavailable_button">Prebuilt firmware unavailable</span></button>'
    )
    template = replace_slot((flasher / "sensor.html").read_text(), "PREBUILT_INSTALL", button)
    template = replace_slot(template, "PREBUILT_STATUS", status)
    manifest = {
        "name": "Zigbee-RS Sensor Firmware",
        "version": firmware_revision,
        "builds": [
            {"chipFamily": chip, "parts": [{"path": f"./firmware/{name}", "offset": 0}]}
            for chip, name in zip(CHIPS, files)
        ] if available else [],
    }
    metadata = {
        "revision": revision,
        "firmware_revision": firmware_revision,
        "workflow_run": run_url,
        "firmware_available": available,
        "firmware_jobs": results,
    }
    shutil.copytree(book, output)
    site = output / "flasher"
    site.mkdir()
    page = (flasher / "index.html").read_text()
    page = page.replace("@REVISION@", revision).replace("@RUN_URL@", run_url)
    (site / "index.html").write_text(page)
    # The ES modules the pages import: the SONOFF Dongle Max flow's decisions (dmax.js), the untested-hardware gate
    # (gate.js), the English/Russian strings (i18n.js, strings.*.js; the console and sensor pages import them
    # from ../).
    for module in sorted(flasher.glob("*.js")):
        shutil.copyfile(module, site / module.name)
    (site / "console").mkdir()
    shutil.copyfile(flasher / "console.html", site / "console" / "index.html")
    shutil.copyfile(releases / "releases.json", site / "releases.json")
    shutil.copytree(releases / "releases", site / "releases")
    shutil.copytree(vendor, site / "vendor")
    destination = site / "sensor"
    destination.mkdir()
    (destination / "index.html").write_text(template)
    (destination / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    (destination / "status.json").write_text(json.dumps(metadata, indent=2) + "\n")
    if available:
        (destination / "firmware").mkdir()
        for name in files:
            shutil.copyfile(firmware / name, destination / "firmware" / name)
    print(f"Site assembled: revision={revision}, firmware_available={available}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("book", "flasher", "firmware", "output", "releases", "vendor"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--revision", required=True)
    parser.add_argument("--run-id", type=int, required=True)
    parser.add_argument("--firmware-revision", default="")
    for chip in ("esp32c6", "esp32h2", "bl702"):
        parser.add_argument(f"--{chip}-result", choices=RESULTS, required=True)
    args = parser.parse_args()
    try:
        prepare(
            args.book, args.flasher, args.firmware, args.output,
            args.revision, args.run_id,
            {chip: getattr(args, f"{chip}_result") for chip in ("esp32c6", "esp32h2", "bl702")},
            args.releases, args.vendor, args.firmware_revision,
        )
    except (OSError, ValueError) as error:
        parser.exit(1, f"Cannot assemble Pages site: {error}\n")


if __name__ == "__main__":
    main()
