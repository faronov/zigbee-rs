#!/usr/bin/env python3
"""The GitHub release notes of an NCP release (`ncp-release.yml`) from its
`release-manifest.json`: the hand-written `docs/releases/ncp-v<X.Y.Z>.md`,
the boards' files, how to install them, and whether the release is signed
(`release-manifest.json.sig` next to the manifest) or a development build
(faronov/zigbee-rs-hub docs/release-signing.md).

    tools/ncp-release/release_notes.py dist/release-manifest.json > notes.md
"""

import json
import pathlib
import sys

SIGNING = "https://github.com/faronov/zigbee-rs-hub/blob/main/docs/release-signing.md"


def signature_line(m: dict, manifest: pathlib.Path) -> str | None:
    sig = manifest.with_name(manifest.name + ".sig")
    if sig.exists():
        key = json.loads(sig.read_text()).get("key_id", "?")
        return (f"**Signed:** `release-manifest.json.sig` (Ed25519, release key `{key}`) signs the manifest, which names "
                "every file's SHA-256; `image-signatures.json` signs each file for the hub's NCP updaters; the `FW_*` "
                f"files carry the NCP's own signature. ([release signing]({SIGNING}))\n")
    if m.get("channel") == "dev":
        return ("**Development build, unsigned:** no manifest signature, no image statements; the hub, Home Assistant "
                "and the web flasher do not offer it as an update. Flash it over USB or upload it by hand "
                f"(labelled `unauthenticated`). ([release signing]({SIGNING}))\n")
    return None


def notes(m: dict, manifest: pathlib.Path) -> None:
    line = signature_line(m, manifest)
    if line:
        print(line)
    written = pathlib.Path(f"docs/releases/ncp-v{m['version'].split('-')[0]}.md")
    if written.exists():
        print(written.read_text().rstrip() + "\n\n---\n")
    print(f"ZRHP NCP {m['version']} (ZRHP {m['zrhp']['protocol']}), commit `{m['commit'][:12]}`, build_id `{m['build_id']}`.\n")
    print("**Web flasher:** https://faronov.github.io/zigbee-rs/flasher/ (Chrome or Edge; updates keep the Zigbee network unless you choose to erase).\n")
    print("| Board | Chip | Full flash image (offset 0x0, erases the network) | App (update, offset 0x10000) | FW_* update |")
    print("|---|---|---|---|---|")
    for b in m["boards"]:
        fw = b["fw_update"]
        print(f"| {b['title']} | {b['chip_family']} | `{b['files']['merged']['name']}` | `{b['files']['app']['name']}` | "
              f"`{fw['file']['name']}` ({'signed' if fw['signed'] else 'unsigned: dev firmware only'}) |")
    print("\nWith esptool (v5: `write-flash`; v4: `write_flash`). Factory-new NCP, wipes the stored network:")
    print("```\nesptool --chip <esp32h2|esp32c6> --port <PORT> write-flash 0x0 <...-merged.bin>\n```")
    print("Update keeping the network (also resets `otadata` so the new app in ota_0 boots):")
    print("```\nesptool --chip <chip> --port <PORT> write-flash 0x0 <...-bootloader.bin> 0x8000 <...-partition-table.bin> 0x9000 <...-otadata-blank.bin> 0x10000 <...-app.bin>\n```")
    gecko = m.get("gecko_images", [])
    if gecko:
        print("\n**SONOFF Dongle Max (EFR32MG24):** Gecko bootloader images, not in the web flasher (the browser cannot reach that chip). "
              "Install them through the Gecko bootloader (UART XMODEM), e.g. the hub's NCP update.\n")
        print("| Image | File | Writes | Version / build ID |")
        print("|---|---|---|---|")
        for g in gecko:
            writes = ", ".join(f"{p['start']}..{p['end']}" for p in g["program"])
            ident = f"{g['app_version']} / `{g['build_id']}`" if g["kind"] == "application" else "maintenance (no application)"
            print(f"| {g['title']} | `{g['file']['name']}` | {writes} | {ident} |")
    ti = m.get("ti_images", [])
    if ti:
        print("\n**CC2652P7 gateways (RF-BM-2652P4I: HamGeek HMG-01 Plus, ZigStar UZG-01 v0.2+):** "
              "images for the TI ROM bootloader, not in the web flasher. Flashing, TX power and the way "
              "back to Z-Stack: https://faronov.github.io/zigbee-rs/platform-guides/cc26x2.html "
              "(\"RF-BM-2652P4I gateways\"). Not yet run on hardware.\n")
        print("| Image | Full flash image (from 0x0, erases the network) | Intel HEX (application + CCFG) | CCFG bootloader |")
        print("|---|---|---|---|")
        for t in ti:
            c = t["ccfg"]
            print(f"| {t['title']} | `{t['files']['bin']['name']}` | `{t['files']['hex']['name']}` | "
                  f"`BL_CONFIG {c['bl_config']}`, backdoor DIO{c['backdoor_dio']} active low |")
    nrf = m.get("nrf_images", [])
    if nrf:
        print("\n**nRF52840 (DK, GTW360, PCA10059, MDK dongle, ProMicro):** not in the web flasher. "
              "J-Link for the DK (`.hex`), an ST-Link for the GTW360 (`.hex`), UF2 drag-and-drop for the MDK dongle and ProMicro boards (`.uf2`), "
              "`nrfutil dfu usb-serial -pkg FILE.zip -p PORT` for the PCA10059 and the MDK dongle with the Open Bootloader (`.zip`); "
              "with a debug probe on those two, `*-probe.hex` (application + bootloader settings page), not the `.hex`. "
              "The NV journals (the network) stay where they are.\n")
        print("| Board | Host link | Files | Install |")
        print("|---|---|---|---|")
        for n in nrf:
            files = ", ".join(f"`{f['name']}`" for f in n["files"].values())
            title = n["title"] + (f" (**{n['status']}**)" if "status" in n else "")
            print(f"| {title} | {n['transport']} | {files} | {n['install']} |")
    print("\nVerify downloads with `SHA256SUMS`. `release-manifest.json` describes every image (offsets, layout, versions).\n")


def main() -> None:
    manifest = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else "dist/release-manifest.json")
    notes(json.loads(manifest.read_text()), manifest)


if __name__ == "__main__":
    main()
