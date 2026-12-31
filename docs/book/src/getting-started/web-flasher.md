**English** | [Русский](web-flasher.ru.md)

# Web Flasher

**<https://faronov.github.io/zigbee-rs/flasher/>** installs released firmware
from the browser: pick the board, the version, keep or erase, click Install.
It needs Chrome or Edge on a desktop (Web Serial); Firefox and Safari cannot
flash. It uses [ESP Web Tools](https://esphome.github.io/esp-web-tools/),
which checks the chip before writing anything, so an image for the wrong chip
is refused.

The flasher, its serial console and the CI sensor page are in English and
Russian: the **EN | RU** switch at the top of each page changes the language
and remembers the choice in the browser. A link can choose it with `?lang=en`
or `?lang=ru` (for example `…/flasher/?lang=ru`); otherwise the page follows
the browser's language. Only the page's own words change: release notes,
install steps and hardware status come from the release as written, and the
loader log stays in English for bug reports.

Every image comes from a tagged GitHub release, never from a CI artifact:

| Board | Firmware | Release tag | Notes |
|---|---|---|---|
| ESP32-H2 DevKit | ZRHP NCP (`examples/esp32-ncp`, USB-Serial-JTAG) | `ncp-v*` (zigbee-rs) | the DevKit's "USB" port |
| ESP32-C6 DevKit | ZRHP NCP (USB-Serial-JTAG) | `ncp-v*` | the DevKit's "USB" port |
| Espressif Thread Border Router board, H2 (4 MB or 2 MB, detected) | ZRHP NCP (UART 921 600, RTS/CTS on R19/R20): `h2-br` for the 4 MB H2 (`-H4S`), `h2-br-2mb` (feature `flash-2mb`) for the 2 MB one (`-H2S`) | `ncp-v*` (`h2-br-2mb` from 0.1.11) | one entry; the image follows the H2's flash size. Flash through the H2's own port USB1 |
| SONOFF Zigbee Bridge Pro Gen2 (ZBBridge-PR2), H2 | ZRHP NCP for its 2 MB H2 (`h2-pr2`: the Thread BR board's UART pins, 921 600 with RTS/CTS on the PR2's spare lines, features `zbbridge-pr2,flash-2mb`) | `ncp-v*` | listed only (`web_install: false`): the H2 has no USB port; zigbee-rs-hub on the PR2's S3 writes it (Settings › Zigbee radio firmware), downloading the app from this site (`host_install`) |
| Espressif Thread Border Router board, S3 (4 MB or 8 MB, detected) | `tbr-hub`: safeboot layout with online updates on both sizes | `hub-v*` (zigbee-rs-hub) | one entry; the image follows the chip's flash size |
| Espressif Thread Border Router board, S3 (8 MB, detected): **Developer edition** | `tbr-hub` with feature `dev` (the web UI's developer tools always on), 8 MB layout | `hub-v*` | its own entry, labelled; same layout as the 8 MB image, so switching keeps the data |
| SONOFF Zigbee Bridge Pro Gen2 (ZBBridge-PR2), S3 | `zrh-pr2`: zigbee-rs-hub for its ESP32-S3 (16 MB safeboot layout, octal PSRAM) | `hub-v*` (zigbee-rs-hub) | the full image with an erase, after the backup its page asks for |
| SONOFF Zigbee Bridge Pro Gen2 (ZBBridge-PR2), S3, **with the Matter bridge** (experimental: Matter, test certificates; HA needs test-net DCL) | `zrh-pr2-matter`: `zrh-pr2` with the hub's Matter bridge, test attestation | `hub-v*` | its own entry, labelled (`edition: "matter"`); the same layout as `zrh-pr2`; its own update channel (board id `sonoff-zbbridge-pr2-matter`) |
| SONOFF Dongle Max (experimental) | `zrh-donglem`: the hub on SONOFF's EmberZNet NCP, in `ota_1` of SONOFF's partition table | `hub-v*` (since 0.3.0) | **the page's own USB flow**, never ESP Web Tools: backup first (optional in its expert mode), no chip erase; another table gets the full install (below) |
| HamGeek HMG-01 Plus, AVATTO GW90-TI, Egony S3-MG21, SONOFF Dongle-MP10 | zigbee-rs-hub's image for the board | `hub-v*` | the full image with an erase |
| SONOFF Zigbee Bridge Pro, eWeLink ZB-GW03 | zigbee-rs-hub's image for the board | `hub-v*` | listed only (`web_install: false`): esptool, with the steps on the page |

There is no ESP32-C5 NCP image (that port has router and sensor examples
only). The ESP32-S31 NCP (`examples/esp32s31-ncp`, USB-Serial-JTAG) is
lab-tested on hardware (see the ESP32 platform guide) but not released
here; its firmware update is disabled until an S31 rollback bootloader
exists, so install it over USB with espflash/esptool.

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
  release key installs releases unchecked (SHA-256 only); a hub after 0.7.1
  replaces its updater online, an older one needs the USB install. An
  unsigned release says so.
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

## Boards no unit has run yet

A hub release's manifest says `"hardware_tested": false` for an image whose
board no unit has run the firmware on yet (zigbee-rs-hub's board registry:
the board's status is neither `hil-qualified` nor `field-tested`). The page
marks it *untested on hardware* and installs it only after a confirmation
(a backup, own risk), on every install path, including the SONOFF Dongle
Max's own flow. One confirmation covers one board in one release: another
board or another release asks again. A release from before the field asks
the same for its `experimental` entries (nothing records a unit running
them, e.g. the HMG-01 Plus images of zigbee-rs-hub v0.6.0) and installs its
other entries as before; a value other than `true` or `false` keeps the
release off the site.

## Boards listed without an install button

A board whose release manifest says `"web_install": false` is shown with its
files, SHA-256, install steps and the esptool commands, but the page offers
no ESP Web Tools install for it and the site has no ESP Web Tools manifest
for it (the files link to the GitHub release). ESP Web Tools
cannot write a few regions *without* the option to erase the chip: for a
firmware that does not answer Improv Serial its install dialog either always
erases (`new_install_prompt_erase: false`) or asks with an *Erase device*
checkbox. On the **SONOFF Dongle Max** an erase removes SONOFF's bootloader,
partition table, `nvs` and factory data, and the two hub parts alone do not
boot. The Dongle Max is therefore installed by the page's own flow (next
section); SONOFF's web console (*Upload & Flash Firmware* with
`zrh-donglem-<version>-app.bin`) and esptool over USB
(`zrh-donglem-<version>-app.bin` at 0x660000, then
`zrh-donglem-<version>-otadata-ota1.bin` at 0x5D000, each with its own
`write-flash`, never an erase) stay listed below it as the alternatives.

## SONOFF Dongle Max: install, update and recovery over USB

For the Dongle Max (`sonoff-dongle-max` and its developer edition, firmware
`zrh-donglem`; classic ESP32, 16 MB flash, CP2102N with DTR/RTS auto-reset)
the page has a third step of its own, *Install over USB from this page (no
chip erase)*. It drives the vendored esptool-js directly and never ESP Web
Tools; the decisions are a small pure module, `docs/flasher/dmax.js`,
tested with Node. The rules are zigbee-rs-hub's
[`docs/dongle-max.md`](https://github.com/faronov/zigbee-rs-hub/blob/main/docs/dongle-max.md)
("Slots, installation and the way back", "No trial boot", "0.5.0 on
SONOFF's EmberZNet NCP: boot loop").

1. **Connect.** The port picker lists Silicon Labs CP210x ports only. The
   page resets the ESP32 into its ROM loader (DTR/RTS), starts the flasher
   stub and raises the baud rate to 921 600 (460 800, 230 400, 115 200 if a
   rate does not hold). It refuses, before reading anything else, a chip
   other than the ESP32, a flash ID other than 16 MiB, and a chip with
   flash encryption on (eFuse BLK0 word 0, `FLASH_CRYPT_CNT` bits 20..26
   with an odd number of bits set: the flash reads as ciphertext, and the
   page's plaintext writes would not boot; a release-mode unit could not be
   reflashed at all) or secure boot (word 6, `ABS_DONE_0` bit 4 or
   `ABS_DONE_1` bit 5: the hub's images are not signed with the unit's key),
   or whose eFuses cannot be read; in either mode. Another partition
   table is no reason to stop: the decision (4.) offers the full install.
2. **Backup, mandatory** (except in the expert mode, below). It reads all 16 MiB in 64 KiB reads. Every read
   is checked against the MD5 the stub sends after it, and every MiB against
   the chip's `SPI_FLASH_MD5`; a failed MiB is read again after a reconnect,
   one baud rate lower from the second failure on. Progress, speed and the
   time left are shown (about 5 minutes at 921 600 Bd). The file
   `dongle-max-backup-<mac>-<date>.bin` is then saved with the browser's
   save dialog and read back from disk (or downloaded, with a tick that it
   was saved). It holds the dongle's credentials (Wi-Fi and SONOFF's
   passwords in `nvs`, the MG24's factory data in `files`, the hub's token
   and network data once it ran): keep it private. *Install* stays disabled
   until the backup is saved.
3. **What is on the dongle.** From the backup: the bootloader at 0x1000
   (an ESP32 image: header, segments, checksum, SHA-256; the flash size its
   header was built for), the partition table (parsed
   entry by entry: `nvs` 0x1C000, `otadata` 0x5C000 (2 × 4 KiB), `phy_init`
   0x5E000, `ota_0` 0x60000, `ota_1` 0x660000, `files` 0xC60000; its MD5
   entry; and its SHA-256 against the release manifest's
   `stock_partition_table`), both `otadata` sectors
   (`esp_ota_select_entry_t`, the CRC `esp_rom_crc32_le(UINT32_MAX,
   &ota_seq, 4)`; valid = seq not 0xFFFFFFFF, state not INVALID/ABORTED,
   CRC right; the slot that boots is `(seq - 1) % 2` of the valid entry
   with the highest seq, as ESP-IDF's bootloader picks it), and both app
   slots (image header, segments, checksum, appended SHA-256, and
   `esp_app_desc_t` at image offset 0x20: version at +0x10, project name at
   +0x30). A slot holds the hub when its version starts with `zrh-donglem-`,
   SONOFF's application when its project is `Dongle-M`.
4. **The decision**, for the release chosen in step 2 (its app must be a
   valid `zrh-donglem` ESP32 image for the chip's revision):
   - *The slot that boots holds the hub* (an update; also the recovery of
     0.5.0, which restarts at every boot on SONOFF's EmberZNet NCP with
     "stack overflow in task main"): the release's app goes into **that
     slot**; `otadata` is not written.
   - *SONOFF's application boots from `ota_0` with the stock `otadata`*
     (sector 0: SONOFF's seq 1, sector 1 blank; the first install): the app
     goes into `ota_1`, is verified, and only then the release's
     `otadata-ota1` sector (seq 2, checked to be exactly that) goes to
     0x5D000.
   - *Any other state on SONOFF's table* (SONOFF's own update in `ota_1`,
     whose seq 2 entry is byte-identical to the release's; `stock confirm`
     or a hub self-update, seq 3 and up; a sector 1 that is not blank;
     another or damaged application in the slot that boots; no valid
     `otadata` entry): the app goes into the slot that does **not** boot
     (`other-slot`), is verified, and only then the next entry (the active
     seq + 1, VALID) goes into the `otadata` sector that does not hold the
     active one; with no valid entry both sectors are written fresh (seq 1,
     plus seq 2 when the hub goes into `ota_1`; a hub already in `ota_0` is
     updated there). An interrupted write leaves the dongle starting what it
     starts now. The hub's `stock confirm` returns only to SONOFF's
     application in `ota_0`; otherwise the way back is the backup.
   - *Another partition table* (another firmware's layout, a changed or
     erased table, or one that is not byte-identical to the release's
     `stock_partition_table`): the **full install** (`relayout`) of
     SONOFF's layout, which the hub is built for. Written in this order: the
     app into `ota_0`; each data region (`nvs`, `phy_init`, `files`) the old
     table did not have exactly so (label, type, offset, size, no flags) is
     erased (`ESP_ERASE_REGION` of the stub, checked against the chip's MD5
     of as many 0xFF bytes; a region the old table had stays, e.g. SONOFF's
     `nvs` under a changed `files`); `otadata` both sectors (seq 1 in sector
     0: `ota_0`); the release's bootloader when its manifest has one at
     0x1000 (copied onto the site, at most 28 KiB), else the chip's stays,
     which must be a valid ESP32 image (refused otherwise: code
     `bootloader`; a bootloader built for less than 16 MB starts `ota_0`
     but not a self-update in `ota_1`, which the plan says); the table last,
     generated from SONOFF's layout and checked against
     `stock_partition_table`. The hub's first boot then claims the blank
     `files`.
   - *Another chip or flash size*: refused.

   Before writing, the page lists the slots and versions it found, each
   region it will write (offset, size, what) and everything it keeps, the
   known failures of the chosen version and of the installed one (from the
   releases' compatibility passports), a downgrade, and the risk of an
   interrupted write while SONOFF's application is in the other slot. It
   also checks that the bootloader would start the release's app after the
   writes, and asks for a tick.
5. **Writing.** First the chip's MD5 of all 16 MiB must still equal the
   backup's. Then each part through the stub's compressed write, which
   erases exactly the 4 KiB sectors it covers: no `eraseAll`, flash mode,
   frequency and size `keep` (the image header is written as it is), and
   only after the module's check (`checkWrite`) that the write is an app
   slot, an `otadata` sector or both, a data region of SONOFF's layout
   (erased), the bootloader region (0x1000 up to 0x8000) or the table (0x8000,
   0xC00 B). Each part is verified by the chip's MD5 before the next one;
   the table and `otadata` are read back and must be SONOFF's table and
   select the slot written. On SONOFF's table only one app slot and one
   `otadata` sector are written; the bootloader, the table and the data
   regions only by a full install, never the whole chip.
6. **First boot.** *Reset and watch the boot* closes the loader, opens the
   port at 115 200 Bd and resets the chip (RTS with GPIO0 released). The
   hub's first boot claims SONOFF's `files` for its data, then logs
   `hub: started on its own thread, … B of its 12288 B stack used` (its
   `hub-start` thread); the page marks that line, and `stack overflow in
   task main` as a failure. The [serial console](#serial-console-and-wi-fi-setup)
   then sets up Wi-Fi and shows the API token.

While the page holds the port, the dongle waits in its ROM loader (offline).
The page restarts it into its firmware (RTS pulse, GPIO0 released) after
the install, at once on a refusal that comes from the dongle's state (no
other version would be accepted), with *Disconnect and restart the dongle*
after a declined plan, and when another board is picked. Closing the tab
leaves it in the loader until it is unplugged. It is **never restarted**
(`dmax.js` `resetHazard`) while a write the page started has not completed
and been verified, nor while the slot `otadata` selects holds no valid image
or `otadata` selects none: its bootloader would start the other slot, and
SONOFF's application there reformats the hub's data in `files`. The page
then leaves it in the loader and says so.

If a write fails, the page says what state the chip is in: before the
`otadata` sector of an install, the dongle still starts what it started; an
app slot or a layout cut short is written again with the same button (do not
unplug). Until
that write completes, the board, the version and *Start again* stay locked;
*Disconnect* then leaves the dongle in its ROM loader. The saved backup is
the way back (`esptool write-flash 0 <file>`).

### Expert mode: just flash

A tick above step a, *Expert: just flash, without the mandatory backup*,
for a dongle backed up by other means or one whose contents do not matter.
*Connect without a backup* then reads only the partition table, `otadata`,
the bootloader and the first 4 KiB of each app slot (each checked against
the chip's MD5; seconds instead of 5 minutes), and *Install* needs no saved
backup (a backup read but not saved does not block it either). The
decision is the same (4.): the app slots' images are then known by their
`esp_app_desc_t` only, not verified, so the restart rule does not hold the
dongle for them. What stays: the chip and flash size check, the release's
signature and SHA-256, the chip revision, `checkWrite`, the MD5 check of
every write, and before the first write the chip's MD5 of every range read
(changed since: nothing is written); after the writes the table and
`otadata` are read back. The confirmation says that what the writes replace
does not come back from the page: without a backup SONOFF's firmware, its
settings and the MG24's factory data in `files` (which a full install
erases) are gone.

The MG24 (EFR32) is never written by this page: it sits behind the ESP32's
UART, and the page only talks to the ESP32's ROM loader. Its firmware is
replaced by the hub (zigbee-rs-hub's Gecko bootloader updater, *Settings*
in its web UI) or with SONOFF's tools.

`tools/flasher_site.py` copies the two parts of these boards onto the site
(`"guided": "dongle-max"`, a `site` path per part; also the `bootloader`
when the release has one at 0x1000) when the release
manifest has SONOFF's stock layout (`sonoff-dongle-m-stock`, a 16 MB
ESP32), the app at 0x660000, the 4 KiB `otadata` sector at 0x5D000 and
`stock_partition_table`; `check` verifies their SHA-256. Every hub release
with a Dongle Max entry (0.3.0 on) qualifies as published; no release needs
to change. Tests:
`node --test tools/test_flasher_dmax.mjs` (the module, on flash images
built from ESP-IDF's formats: stock unit, hub in `ota_1` after a USB
install, hub in `ota_0` after a self-update, the 0.5.0 boot-loop unit,
SONOFF's own update, `stock confirm`, damaged `otadata` and INVALID/ABORTED
entries (the other-slot install), another table (the full install: which
regions are erased, the bootloader kept, the release's or none), another
chip, flash size or revision, the expert mode's partial read, the read-back
check, the restart rule) and `test_flasher_site.py`. The browser itself
has not been driven on hardware (Web Serial needs a person at the browser);
the expert mode's esptool-js calls, copied from the page (quick read with the
stub's read digests, `ESP_ERASE_REGION` and its MD5 check, the compressed
writes, the read-back, the reset), ran on a lab unit in Node through a Web
Serial shim (node-serialport), on the vendored esptool-js 0.7.1: the full
install over another firmware's table (Arduino's `default_16MB`) took 41 s
at 921 600 Bd and the hub started from `ota_0` and claimed the blank
`files`. The other-slot install (SONOFF's own update in `ota_1`) ran there
with esptool performing the module's plan: seq 3 in sector 0, the hub
started from `ota_0`.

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
`size_group_title`; a release manifest may set them itself). The NCP
release names its group for the Thread BR board's H2 (`thread-br-h2-ncp`:
`h2-br` and `h2-br-2mb`, whose builds differ in the feature `flash-2mb`).
The group has the 4 MB image's board id, so the releases before the 2 MB
image join the same entry and are offered by the detected flash too: on a
2 MB H2 their 4 MB image is disabled. A 4 MB image on a 2 MB H2 starts,
but its NCP refuses to start the stack ("layout mismatch"). For checking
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

Older NCP firmware may not read everything that newer firmware has stored. It
then starts from an older state of the network. Before a downgrade take a
network backup with the host, and restore it afterwards.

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
| `release-manifest-full.json` (hub, 0.7.1 on) | the full description; `release-manifest.json` names it by its SHA-256 (below) |
| `release-manifest.json.sig` | Ed25519 signature of the manifest's bytes with the release key (production releases) |
| `image-signatures.json` | one signed statement per file, for the hub's updaters that take uploads (production releases) |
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
A stable NCP release needs `docs/releases/ncp-v<version>.md`. What stands
there before the line `## Details` becomes the text of the release, with how
to install it and a link to the document. It is for the people who install
the release: one line per change, about 100 words. A longer text is refused.

**Dry run.** `ncp-release.yml` also runs without a tag, from *Run
workflow* and on pull requests that touch the workflow, `tools/ncp-release`,
`docs/releases` or an NCP version. Such a run builds, checks and describes
every image under the version the tree carries. It uploads the release
directory and the notes as the `ncp-release-dry-run` artifact. It
publishes and deploys nothing, and only rehearses the signing on a copy
with throwaway keys made in the job: the `FW_*` envelopes (imgtool, P-256),
the release set again, the manifest and statements (Ed25519) and their
verification.

**Signing** ([design: faronov/zigbee-rs-hub docs/release-signing.md](https://github.com/faronov/zigbee-rs-hub/blob/main/docs/release-signing.md)).
A `-dev.N` tag is a development build: published unsigned, as a
pre-release titled so, and never offered as an update. Every other tag is
a production release and fails closed: `keys/release-manifest-ed25519.pub.pem`
must be committed, and the job `sign`, in the protected environment
`release-signing` (a required reviewer), signs the `FW_*` files, the
manifest and the image statements with that environment's secrets, then
verifies them with the committed keys; `publish` verifies them again.

Builds are reproducible from the tag: pinned toolchains and tools,
`--locked`, no build cache, `SOURCE_DATE_EPOCH` from the commit, and on the
ESP NCP `ZRHP_BUILD_ID` = the first 8 bytes of the commit, which the NCP
reports as `SYS_GET_INFO.build_id` (zero in other builds, which stay
byte-identical). The EFR32MG24 build ID is the first 8 bytes of the image's
SHA-256, which `tools/efr32-gbl` writes into the image.

**NCP update files.** Shipped NCP firmware accepts only signed `FW_*`
images. The `sign` job signs them with the environment secret
`NCP_FW_SIGNING_KEY`, the PEM private key behind
`bootloaders/keys/own-ec-p256.xy.hex` (the workflow refuses any other key);
a production release fails without it. A development build's update file
is the plain app image and its manifest says `"signed": false`: only
development NCP builds (`dev-unsigned-fw`) accept it over ZRHP; flashing
over USB is not affected.

**On this page.** The site build verifies each release's manifest
signature and statements with the keys in `keys/` (a signature that does
not verify fails the build) and lists every release as **signed** (with
the key id), **unsigned** (from before signing) or **development build,
unsigned**. Before it offers the install of a signed release, the page
verifies the mirrored manifest's signature again in the browser
(WebCrypto Ed25519) and the SHA-256 of every file it is about to write
(the SONOFF Dongle Max flow: its app and otadata parts, before it plans
the writes); a failure blocks the install. A browser without Ed25519 in
WebCrypto relies on the site build's check and still compares the files'
SHA-256s. Releases from before signing (up to NCP 0.1.8 and hub 0.6.0)
stay installable, marked **unsigned**; an unsigned production release
after them (or newer than the newest signed release) fails the site build,
so a release published without the key never reaches this page. The
recommended version is the newest signed stable release.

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
    // "status": "untested" on a board without a hardware run (gtw360)
    "program": [{"start": "0x00001000", "end": "0x00074e40"}],
    "nv": {"start": "0x000b8000", "end": "0x000e0000"},   // kept by every update path
    "files": {"hex": {"name": "….hex", "size": …, "sha256": "…"},
              "dfu_zip": {…}}                             // "uf2" for the UF2 boards
  }]
}
```

**Two manifests (zigbee-rs-hub from 0.7.1).** The hub's updaters read
the signed `release-manifest.json` whole, and the classic ESP32's could not
hold hub 0.7.0's 84 KB one. So a hub release keeps that one small (the
release, each board's id, versions and app file; within 32 KiB) and puts
everything above into `release-manifest-full.json`. The signed manifest
names the full one in `extra_files` (role `full release manifest`, its size
and SHA-256), so the signature covers it. The site build and this page
read the boards from the full manifest after checking it against that
entry; the statements cover the files of both.

`flash` lists the parts the flasher writes, in order; their offsets must not
overlap. `gecko_images` lists EFR32 GBL files (plain, unsigned GBL v3). A
browser cannot reach a chip that only its Gecko bootloader can install, so
they are kept out of `boards`, and the page neither lists nor installs
them. The site still copies them (`releases/<tag>/<name>`, checked against
the manifest's size and SHA-256) and lists them per release in
`releases.json` (`gecko_images`: `id`, `title`, `kind`, `chip_family`,
`app_version`, `file`, `download`, `site`, and the signed `statement` and
`statement_signature` of role `file` from `image-signatures.json`): the
hub's web UI downloads them from there for the SONOFF Dongle Max's MG24,
whose Gecko bootloader the hub drives. `nrf_images` lists the nRF52840 images for the same reason (the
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
shows, `experimental`, `hardware_tested` and `hardware_status` its state, and
`stock_partition_table` (offset, size, SHA-256) the table the parts are
for (the SONOFF Dongle Max flow compares the chip's table with it). `host_install` names a host
firmware that writes the image itself and downloads it from this site, as
its page cannot fetch release assets either: for `zigbee-rs-hub` (the
Thread BR board's H2 and the ZBBridge-PR2's) the site keeps a copy of the
board's `app`, `bootloader` and `partition_table` (`site` in their file
entries, `releases/<tag>/<name>`) whether or not the page installs the
board: the hub's ROM-loader install writes the bootloader and the table
when the H2 holds another layout (a 2 MB H2 moving from `h2-br` to
`h2-br-2mb`). `edition: "devtools"` marks a developer edition: it names its own
`size_group`, so it is a separate, labelled entry and never joins (or
replaces) the standard images' group. `edition: "matter"` marks the
hub's experimental Matter image (`zrh-pr2-matter`): its own firmware name
keeps it out of the standard image's group, and the page labels it with
its test certificates and what the controllers need.

## How the site gets the images

GitHub release downloads carry no CORS headers, so a page cannot fetch them.
The Pages build copies them onto the site instead:

- `.github/workflows/site.yml` builds the whole site: the book, the CI
  sensor flasher (`/flasher/sensor/`), and the release flasher.
  `tools/flasher_site.py fetch` takes the newest five releases of each
  repository that carry a `release-manifest.json`, downloads the parts,
  verifies size and SHA-256, and writes one ESP Web Tools manifest per board
  and mode plus `releases.json` for the page (for the SONOFF Dongle Max no
  manifest, its two parts for the page's own flow; for a board with
`host_install`, the parts that host downloads; every release's
  `gecko_images` for the hub's MG24 update). ESP Web Tools itself is
  vendored from npm (pinned version, integrity-checked), and so is
  esptool-js for the flash-size detection and the Dongle Max flow.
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
  unchanged; *Run workflow* rebuilds by hand.
- A refresh is one job, so a release waits for a runner once: hubs see it only
  after the deploy. The build steps (`.github/actions/build-site`, which
  `site.yml` uses too) therefore run with the deploy's rights (`pages: write`,
  `id-token: write`), from `master` only and for a commit of `master` only.
  The previews of pull requests build without them.
- A refresh takes the CI sensor firmware from the run the live site names. When
  that run no longer has it (it was started again, or the artifacts expired),
  the newest run on master that has it is taken, finished or not, unless one of
  its jobs failed; with none, the site goes out without that firmware. The
  refresh's log says why, and the sensor page names the firmware's own commit.
- A refresh keeps CI's deploy waiting until it is done, so it never replaces a
  newer one.
