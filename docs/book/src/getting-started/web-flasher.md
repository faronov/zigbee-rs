# Web Flasher

**<https://faronov.github.io/zigbee-rs/flasher/>** installs released firmware
from the browser: pick the board, the version, keep or erase, click Install.
It needs Chrome or Edge on a desktop (Web Serial); Firefox and Safari cannot
flash. It uses [ESP Web Tools](https://esphome.github.io/esp-web-tools/),
which checks the chip before writing anything, so an image for the wrong chip
is refused.

Every image comes from a tagged GitHub release, never from a CI artifact:

| Board | Firmware | Release tag | Notes |
|---|---|---|---|
| ESP32-H2 DevKit | ZRHP NCP (`examples/esp32-ncp`, USB-Serial-JTAG) | `ncp-v*` (zigbee-rs) | the DevKit's "USB" port |
| ESP32-C6 DevKit | ZRHP NCP (USB-Serial-JTAG) | `ncp-v*` | the DevKit's "USB" port |
| Espressif Thread Border Router board, H2 | ZRHP NCP (UART 921 600, RTS/CTS on R19/R20) | `ncp-v*` | flash through the H2's own port USB1 |
| Espressif Thread Border Router board, S3 (4 MB or 8 MB, detected) | `tbr-hub`: A/B production layout on 8 MB, dev layout without OTA on 4 MB | `hub-v*` (zigbee-rs-hub) | one entry; the image follows the chip's flash size |
| Espressif Thread Border Router board, S3 (8 MB, detected): **Developer edition** | `tbr-hub` with feature `dev` (the web UI's developer tools always on), 8 MB layout | `hub-v*` (once built) | its own entry, labelled; same layout as the 8 MB image, so switching keeps the data |
| SONOFF Dongle Max (experimental) | `zrh-donglem`: the hub on SONOFF's EmberZNet NCP, in `ota_1` of SONOFF's partition table | `hub-v*` (since 0.3.0) | **listed only, no install button** (below) |

There is no ESP32-C5 NCP image (the C5 port has router and sensor examples
only).

## Before you install: the compatibility passport

A hub release after 0.5.0 carries `compat-passport.json` (zigbee-rs-hub
`tools/passport.py`; the same table is in its release notes and in the
hub's `docs/compatibility.md`). For the chosen image the page shows it
before anything is written:

- **Known failures** first: a backend that is broken in this release (in
  red) or in another one, field-reported or found by analysis, with its
  fix and the way out.
- **Tested**: per radio backend and radio firmware, the evidence level:
  *built* (CI only), *simulated* (the hub's backend code against a
  simulated radio; for ZRHP the zigbee-rs NCP's own code), *field-reported*
  (a unit ran it, no complete checklist) or *HIL-qualified* (the release's
  hardware checklist passed), with the release it was seen on.
- **Updates**: what the image's updater checks. An updater without the
  release key installs releases unchecked (SHA-256 only), and an installed
  updater is never updated in the field, so this is fixed by the USB
  install; an unsigned release says so.
- **Ways back**: online through the updater, a local upload, USB, and the
  board's own warnings (a Dongle Max backup before any USB write).
- **Release gates**: whether the commit's ZRHP version-skew check passed and
  whether the last nightly fuzz run was clean, crashed or did not run.

`flasher_site.py fetch` checks the passport against the release's
`SHA256SUMS` and its manifest (tag, commit, board IDs): a mismatch leaves
that release off the site (the other releases are served). A passport in a
format the tool does not read (a newer schema) leaves the release listed
without it, and the page says so; a hub release without one (0.5.0 and
earlier) shows that it has none.

## Boards listed without an install button

A board whose release manifest says `"web_install": false` is shown with its
files, SHA-256, install steps and the esptool commands, but the page offers
no ESP Web Tools install for it and the site has no ESP Web Tools manifest
or copy of its images (the files link to the GitHub release). ESP Web Tools
cannot write a few regions *without* the option to erase the chip: for a
firmware that does not answer Improv Serial its install dialog either always
erases (`new_install_prompt_erase: false`) or asks with an *Erase device*
checkbox. On the **SONOFF Dongle Max** an erase removes SONOFF's bootloader,
partition table, `nvs` and factory data, and the two hub parts alone do not
boot. Its install is therefore SONOFF's own web console (*Upload & Flash
Firmware* with `zrh-donglem-<version>-app.bin`) or esptool over USB:
`zrh-donglem-<version>-app.bin` at 0x660000 (`ota_1`), then
`zrh-donglem-<version>-otadata-ota1.bin` at 0x5D000 (`otadata` sector 1,
selecting `ota_1`), each with its own `write-flash`, never an erase.

## Boards installed with an erase only

A board with `"usb_erase": true` whose `flash` is the full image at 0x0
(the hub's **HamGeek HMG-01 Plus** lite images, `hmg01-plus` and
`hmg01-plus-znp`) gets an install button with the erase only: the site
writes the erase manifest alone (`erase_only` in `releases.json`, whatever
the release manifest's `web_install`: 0.5.0's says `false`, from before
this rule), the page ticks and locks *Erase the whole chip first* and shows,
instead of the keep/erase text, the backup to make first over USB
(`esptool … read-flash 0 ALL backup.bin`, twice) and the board's install
steps. The erase removes the gateway's previous firmware (XZG) and its
settings; the radio and the Zigbee network on it are not touched. A
release whose firmware speaks Improv Serial (`improv` in the manifest)
then offers *Connect to Wi-Fi*.

## Boards with several flash sizes

An image for a larger flash than the chip has does not boot at all (the
Thread Border Router board's S3 ships with 4 MB on early samples and 8 MB on
retail boards), and other S3 modules differ in PSRAM. Boards of one release
that differ only in flash size and/or PSRAM (same product, firmware, chip
and host link) therefore appear as **one entry**,
and installing takes one more step:

1. *Connect and read the flash size*: the page opens the port with
   esptool-js (vendored, pinned), checks the chip family, reads the SPI flash
   ID (`RDID`; size = 2^((ID >> 16) & 0xFF): `0x16` = 4 MB, `0x17` = 8 MB,
   `0x18` = 16 MB) and the partition table at `0x8000`.
2. It reads the embedded PSRAM from eFuse (`getChipFeatures()`:
   "Embedded PSRAM 2MB" / "8MB"; none listed = 0) and keeps only images whose
   `match.embedded_psram_mb` contains it (hub: quad build for 0/2/4 MB, octal
   `-opi` build for 8/16 MB; ESP-IDF fixes the PSRAM mode at build time and a
   wrong build runs without PSRAM). Of those it selects the largest whose
   flash size fits. Other images are disabled; a smaller fitting one can be
   chosen by hand. An unreadable ID
   (all 0 or all 1, implausible size) or a flash smaller than every image
   blocks the install.
3. If the chip's partition table differs from the chosen image's (another
   layout, e.g. 4 MB dev → 8 MB A/B, other firmware, or an erased chip), the
   install is forced to erase, with a warning to back up first (for the hub:
   its network backup in the web UI or the `network/backup` API call).
4. *Install* hands the same port to ESP Web Tools (no second port prompt), so
   the measured chip is the one written. After the install the chip reboots;
   the next install reads the flash again.

`tools/flasher_site.py` marks these groups (`size_group`,
`size_group_title`; a release manifest may set them itself). For checking
the selection without hardware, `?board=<group>&selftest=<MB>&table=<4MB|8MB|erased|other>`
simulates a detection, `&psram=<MB>` the embedded PSRAM (installing stays
blocked).

## Serial console and Wi-Fi setup

**<https://faronov.github.io/zigbee-rs/flasher/console/>** is a Web Serial
terminal (Chrome or Edge, no other dependencies) for the hub's USB console:

- **Port.** After tbr-hub starts, the S3's USB port shows two serial ports
  ("Thread BR H2 bridge", 303A:4002); the console is the **second** one
  (Windows: "Thread BR H2 bridge" or "USB Serial Device" / "Устройство с
  последовательным интерфейсом USB", usually the higher `COM`; macOS
  `cu.usbmodem…3`; Linux the higher `ttyACM`). The picker lists Espressif
  devices and the usual USB-serial bridges of ESP32 gateways (WCH CH340 and
  CH9102, Silicon Labs CP210x, FTDI: the HMG-01 Plus's CH340C, the Dongle
  Max's CP2102N, whose single port is the console) unless *all ports* is
  ticked, which hides the PC's own "Communications Port (COM1)". On a
  bridge the page releases RTS, then DTR (esptool's auto-reset lines), so
  the ESP32 runs. "USB JTAG/serial debug unit" (303A:1001) is
  the S3's USB-Serial-JTAG: the chip is booting (ROM banner
  `ESP-ROM:esp32s3-…`), waits in its ROM loader, or the hub handed the port
  over; the page says so and asks to reconnect to the hub's second port once
  it appears.
- **Probe.** The page sends empty lines for about ten seconds and expects the
  prompt `> `, so a booting board has time; without a prompt it names the
  kind of port it got (hub's first port, USB-Serial-JTAG, other). It always
  opens at 115 200 baud: 1 200 baud on the console port is the touch that
  hands the USB port to USB-Serial-JTAG. It never toggles DTR/RTS on the
  hub's ports (the first one maps them to the H2's EN/BOOT in bridge mode);
  on USB-Serial-JTAG it releases RTS first and then DTR, since RTS without
  DTR resets the chip there (opening such a port may still reset it,
  depending on the OS driver). The NCP DevKits speak binary ZRHP and have no
  text console.
- **Terminal:** input line with history (↑/↓, session only), quick buttons
  (`help`, `mode`, `hub status`, `wifi`, *Read token* = `token`, *Reboot S3*
  = `s3 reset`), clear, download of the log.
- **Set up Wi-Fi:** sends `wifi set <ssid> <password>`; reads `mode`
  (e.g. `mode Bridge, persisted Some(Bridge)`) and, unless the hub runs in
  hub mode, explains and sends `mode hub` (persisted; the S3 reboots and the
  page reopens the console by itself, or asks to reconnect if the browser
  needs the port picked again); *Switch to hub mode* does the same alone; polls `wifi` until `up, ws://<ip>/api`; reads `token`; shows
  `http://<ip>/#token=<token>`, which the hub's web UI takes over. The
  console takes printable ASCII only and splits on spaces, so SSIDs with
  spaces and passwords with leading, trailing or double spaces are refused.
  On a gateway's console (the hub's lite edition on the HMG-01 Plus, the
  Dongle Max: `mode` is an unknown command there) there is no mode switch:
  the form polls `wifi` until `wifi: up <ip>`, or takes Ethernet's
  `ethernet: up <ip>` (Wi-Fi is the gateway's fallback, off while Ethernet
  has an address), and *Reboot* sends `restart` instead of `s3 reset`. A
  gateway whose firmware speaks Improv Serial is set up more simply in the
  install dialog's *Connect to Wi-Fi*.
- **The password** stays in the form field until it is sent, then the field
  is cleared. It is never stored (no localStorage, no history) and is masked
  in the terminal and the downloaded log, including the console's echo of a
  hand-typed `wifi set`.

## Keep or erase

**Default: keep.** The flasher writes the bootloader, the partition table, a
blank `otadata` and the application; everything else stays:

- **NCP:** the `zbnv` partition (network key, PAN ID, channel, Trust Center
  link keys, frame counters, NCP identity, IEEE override). The blank
  `otadata` makes the new application in `ota_0` boot even if an earlier
  `FW_*` update over ZRHP had switched the NCP to `ota_1`. In the ESP Web
  Tools dialog, leave *Erase device* unticked.
- **Hub:** `nvs` (Wi-Fi credentials, boot mode, API token) and `hubdata`
  (device registry, ZRHP host store with the network backup).

Keep works only when the chip already runs the same firmware with the same
partition layout. For a first install over anything else (Espressif's stock
firmware, an older layout), and to start from scratch, tick **Erase the whole
chip**: ESP Web Tools then erases the flash before writing. On an NCP this
forgets the network; zigpy/ZHA and Zigbee2MQTT can restore their network
backup onto it, otherwise every device must be paired again. On the hub it
loses Wi-Fi, the token and the device registry; the H2 keeps its network.

Downgrading an NCP below the format of the stored network makes it start
factory-new (the journal version check fails closed), so the host restores
from its backup.

## Connecting

- **DevKits:** the "USB" port (native USB-Serial-JTAG), not the "UART" port.
  On Windows 10/11 the built-in driver handles it.
- **Thread Border Router board, H2:** its own port USB1.
- **Thread Border Router board, S3:** while tbr-hub or tbr-bridge runs, the
  S3's USB port shows the bridge's two serial ports. The flasher's *Switch
  the S3 to USB-Serial-JTAG* button opens the second (console) port at
  1200 bps, the same as the console command `s3 usj`; the S3's own
  USB-Serial-JTAG port appears and the flash-size detection can use it.
- If no port shows up or the connection fails: hold BOOT, press and release
  RESET, release BOOT, try again.
- Close other programs on the port first (Zigbee2MQTT, Home Assistant, serial
  monitors).

## Versions

The flasher lists the newest five releases of each repository; pre-releases
are marked and the newest stable release is preselected. Each version shows
its date, commit, `build_id`, ZRHP protocol version, the release notes
(changelog) and the SHA-256 of every image. Links can pin a board and a
version: `…/flasher/?board=esp32h2-devkit-ncp&version=ncp-v0.1.0` (for a size group
the group id, e.g. `thread-br-s3-hub`; a member id preselects that image if
it fits).

## Without a browser

Each release has the same images for esptool (v5 `write-flash`, v4
`write_flash`):

```sh
# factory-new NCP (wipes the stored network)
esptool --chip esp32h2 --port <PORT> write-flash 0x0 zrhp-ncp-h2-usj-<v>-merged.bin
# update keeping the network
esptool --chip esp32h2 --port <PORT> write-flash \
  0x0 zrhp-ncp-h2-usj-<v>-bootloader.bin 0x8000 zrhp-ncp-h2-usj-<v>-partition-table.bin \
  0x9000 zrhp-ncp-h2-usj-<v>-otadata-blank.bin 0x10000 zrhp-ncp-h2-usj-<v>-app.bin
```

Check downloads against the release's `SHA256SUMS`. Mixing esptool versions
or offsets from older instructions is the usual cause of a board that does
not boot; the release notes list the commands for that release.

## Release assets

`ncp-release.yml` (zigbee-rs, tag `ncp-v*`) and `hub-release.yml`
(zigbee-rs-hub, tag `hub-v*`) build from the tag and attach, per board:

| File | Use |
|---|---|
| `…-merged.bin` | full flash image at offset 0 (NCP: all 4 MB, so it erases `zbnv`; hub: bootloader to the end of the app) |
| `…-bootloader.bin`, `…-partition-table.bin`, `…-otadata-blank.bin`, `…-app.bin` | the parts the flasher writes |
| `…-fw-signed.bin` (NCP) | `FW_*` update over ZRHP, signed for the NCP's trusted key |
| `efr32mg24-ncp-sonoff-dongle-m.gbl` (NCP, 0.1.3 on) | ZRHP NCP for the SONOFF Dongle Max's EFR32MG24, for its Gecko bootloader (UART XMODEM, e.g. the hub's NCP update); not on this page |
| `efr32mg24-nv-clear.gbl` (NCP, 0.1.3 on) | erases the NCP's NV window `0x08158000..0x08180000` (no application record): installed before the stock EmberZNet GBL on the way back |
| `zrhp-ncp-cc2652p7-rf-bm-2652p4i-<version>.bin` / `.hex` (NCP, 0.1.7 on) | ZRHP NCP for the CC2652P7 radio (RF-star RF-BM-2652P4I) of HamGeek HMG-01 Plus, ZigStar UZG-01 v0.2+ and similar gateways, for the TI ROM bootloader: the full 704 KiB flash image from `0x0` (NV erased, CCFG at the end) and the Intel HEX (application + CCFG); not on this page ([flashing](../platform-guides/cc26x2.md#rf-bm-2652p4i-gateways-hamgeek-hmg-01-plus-zigstar-uzg-01)) |
| `release-manifest.json` | machine-readable description (below) |
| `SHA256SUMS` | SHA-256 of every asset |

The version in the tag must equal the firmware's version. For the NCP,
`tools/ncp-release/esp_release.py versions` checks every source and CI
runs it on every push: the `[package]` version of `examples/esp32-ncp`,
`examples/cc26x2-ncp`, `examples/efr32mg24-ncp` and `products/efr32mg24`
(the Gecko application version), and their `Cargo.lock` entries. For the
hub the sources are `firmware/hub/Cargo.toml` and `CONFIG_APP_PROJECT_VER`.
The workflow also reads the version back from every built image (the ESP
app descriptor; the GBL's application record and ZRHP record) and fails on
a mismatch. A tag with a suffix (`ncp-v0.2.0-rc.1`) makes a pre-release.
A stable NCP release needs its notes in `docs/releases/ncp-v<version>.md`;
the release text starts with them, followed by the generated list of
merged pull requests.

**Dry run.** `ncp-release.yml` also runs without a tag, from *Run
workflow* and on pull requests that touch the workflow, `tools/ncp-release`,
`docs/releases` or an NCP version. Such a run builds, checks and describes
every image under the version the tree carries. It uploads the release
directory and the notes as the `ncp-release-dry-run` artifact. It signs,
publishes and deploys nothing.

Builds are reproducible from the tag: pinned toolchains and tools,
`--locked`, no build cache, `SOURCE_DATE_EPOCH` from the commit, and on the
ESP NCP `ZRHP_BUILD_ID` = the first 8 bytes of the commit, which the NCP
reports as `SYS_GET_INFO.build_id` (zero in other builds, which stay
byte-identical). The EFR32MG24 build ID is the first 8 bytes of the image's
SHA-256, which `tools/efr32-gbl` writes into the image.

**NCP update files.** Shipped NCP firmware accepts only signed `FW_*`
images. The release signs them when the repository secret
`NCP_FW_SIGNING_KEY` holds the PEM private key behind
`bootloaders/keys/own-ec-p256.xy.hex` (the workflow refuses any other key).
Without the secret, the update file is the plain app image and the manifest
says `"signed": false`: only development builds (`dev-unsigned-fw`) accept it
over ZRHP; flashing over USB is not affected.

### `release-manifest.json`

```json
{
  "schema": 1,
  "product": "zrhp-ncp",                  // or "zigbee-rs-hub"
  "name": "zigbee-rs ZRHP NCP",
  "repository": "faronov/zigbee-rs",
  "tag": "ncp-v0.1.0", "version": "0.1.0", "prerelease": false,
  "commit": "<40 hex>", "build_id": "<16 hex>", "date": "<commit time, UTC>",
  "zrhp": {"protocol": "1.0"},
  "toolchain": {"rust": "nightly-2026-08-01", "espflash": "4.5.0"},
  "boards": [{
    "id": "esp32h2-devkit-ncp", "title": "…", "chip": "esp32h2", "chip_family": "ESP32-H2",
    "flash_size": "4MB", "layout": "esp32h2-ncp-4mb", "transport": "…", "connect": "…",
    "app_version": "0.1.0",
    "files": {"merged": {"name": "…", "offset": 0, "size": 4194304, "sha256": "…"},
              "bootloader": {…}, "partition_table": {…}, "otadata": {…}, "app": {…}},
    "flash": ["bootloader", "partition_table", "otadata", "app"],
    "preserved": [{"name": "zbnv", "offset": 4005888, "size": 196608, "what": "…"}],
    "fw_update": {"signed": true, "file": {"name": "…", "size": …, "sha256": "…"},
                  "version_word": "0x00010000"}
  }],
  "gecko_images": [{                      // NCP only, 0.1.3 on; the page ignores it
    "id": "sonoff-dongle-m-mg24-ncp", "title": "…", "chip_family": "EFR32MG24",
    "kind": "application",                // or "maintenance" (nv-clear: no application record)
    "install": "Gecko bootloader (UART XMODEM), …",
    "program": [{"start": "0x08006000", "end": "0x08076cf0"}],
    "file": {"name": "efr32mg24-ncp-sonoff-dongle-m.gbl", "size": …, "sha256": "…"},
    "app_version": "0.1.3",               // application images only: the ZRHP firmware version,
    "gecko_version": "0.1.3",             // and the Gecko word (MAJOR.MINOR.PATCH, no suffix)
    "build_id": "<16 hex>"
  }],
  "ti_images": [{                         // NCP only; the page ignores it
    "id": "cc2652p7-rf-bm-2652p4i-ncp", "title": "…", "chip_family": "CC2652P7",
    "kind": "application", "app_version": "0.1.7", "install": "TI ROM bootloader (backdoor DIO15): …",
    "flash_size": "0xb0000", "application_end": "0x709cc",
    "ccfg": {"bl_config": "0xC5FE0FC5", "backdoor_dio": 15, "backdoor_active_low": true,
             "mode_conf": "0xF1BBFFFF"},
    "files": {"hex": {"name": "….hex", "size": …, "sha256": "…"},
              "bin": {"name": "….bin", "offset": 0, "size": 720896, "sha256": "…"}}
  }],
  "nrf_images": [{                        // NCP only, from 0.1.7; the page ignores it
    "id": "nrf52840-pca10059-ncp", "board": "pca10059", "title": "…", "chip_family": "nRF52840",
    "transport": "USB CDC-ACM", "bootloader": "nRF5 SDK open USB bootloader (stock, 0xE0000)",
    "install": "…", "app_version": "0.1.7", "build_id": "<16 hex>",
    "program": [{"start": "0x00001000", "end": "0x00074e40"}],
    "nv": {"start": "0x000b8000", "end": "0x000e0000"},   // kept by every update path
    "files": {"hex": {"name": "….hex", "size": …, "sha256": "…"},
              "dfu_zip": {…}}                             // "uf2" for the UF2 boards
  }]
}
```

`flash` lists the parts the flasher writes, in order; their offsets must not
overlap. `gecko_images` lists EFR32 GBL files (plain, unsigned GBL v3). A
browser cannot reach a chip that only its Gecko bootloader can install, so
they are kept out of `boards`, and the page neither lists nor installs
them. `nrf_images` lists the nRF52840 images for the same reason (the
page flashes ESP chips only): an Intel HEX for J-Link on the DK, a UF2 for
the boards with a UF2 bootloader and an nRF5 SDK DFU zip for the
PCA10059's stock bootloader (`tools/ncp-release/nrf_release.py`, which
refuses an image that reaches the NV journals or a kept bootloader region,
or whose identity record names another board or version). Hosts and the hub's NCP update use them. The release tooling refuses
a GBL with a bad CRC, any signature, encryption or bootloader record, or a
write below `0x08006000`. For application images it also checks the
versions against the release. The ZRHP record's firmware version must
equal the release version, pre-release suffix included. The Gecko
application version word (`0xMMmmpp00`) has no room for a suffix, so it
must equal the release's `MAJOR.MINOR.PATCH`: a `0.2.0-rc.1` image carries
`0.2.0` there. The Gecko bootloader therefore cannot tell a release
candidate from its final release. `ti_images` lists TI CC26x2 images for
the chip's serial ROM bootloader, also kept out of `boards`. The tooling
builds both files from the ELF and refuses an image whose CCFG would
disable that bootloader or its backdoor, uses another backdoor pin than the
board's (DIO15, active low), write-protects a sector or is not valid at
address 0, and an application that reaches the NV windows. Hub manifests add `components` (e.g. the bundled bridge version)
and, once the hub speaks Improv Serial, `improv` (`firmware` name and wait
time) for ESP Web Tools. A board with `"web_install": false` (default
`true`) is never installed through ESP Web Tools (unless it is erase-only,
above); `flash` then lists the
parts in their USB write order, `install_steps` the instructions the page
shows, `experimental` and `hardware_status` its state, and
`stock_partition_table` (offset, size, SHA-256) the table the parts are
for. `edition: "devtools"` marks a developer edition: it names its own
`size_group`, so it is a separate, labelled entry and never joins (or
replaces) the standard images' group.

## How the site gets the images

GitHub release downloads carry no CORS headers, so a page cannot fetch them.
The Pages build copies them onto the site instead:

- `.github/workflows/site.yml` builds the whole site: the book, the CI
  sensor flasher (`/flasher/sensor/`), and the release flasher.
  `tools/flasher_site.py fetch` takes the newest five releases of each
  repository that carry a `release-manifest.json`, downloads the parts,
  verifies size and SHA-256, and writes one ESP Web Tools manifest per board
  and mode plus `releases.json` for the page. ESP Web Tools itself is
  vendored from npm (pinned version, integrity-checked), and so is
  esptool-js for the flash-size detection.
- `ci.yml` calls it on every run: deployed on master pushes, a preview
  artifact (`github-pages`) on pull requests.
- `site-refresh.yml` rebuilds the live site's revision with the current
  release set. `ncp-release.yml` starts it after publishing; a release
  published by hand starts it through the `release` event; the hub's release
  workflow sends a `repository_dispatch` (`flasher-release`) when
  zigbee-rs-hub has the secret `FLASHER_DISPATCH_TOKEN` (a fine-grained token
  with *Contents: read and write* on zigbee-rs); without it, the six-hourly
  schedule picks the release up. The schedule compares a fingerprint of the
  release set with the live `releases.json` and does nothing when it is
  unchanged; *Run workflow* with *force* rebuilds by hand.
- A refresh deploys only while the live site still has the revision it
  started from, so it never replaces a newer CI deploy.
