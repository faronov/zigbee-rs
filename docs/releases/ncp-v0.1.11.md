# ZRHP NCP 0.1.11

Changes since `ncp-v0.1.10`. ZRHP stays at protocol 1.0, and hosts written
for 0.1.10 keep working. This release adds an image for one board and
one ZDO fix:

- **Match_Desc with the wildcard profile (#119).** A `Match_Desc_req` for
  profile 0xFFFF is now matched against the NCP's endpoints' clusters
  (R22 §2.4.4.2.7: "exact profile or 0xFFFF"), as Z-Stack and EmberZNet
  do. Before, only an exact profile matched, so devices that look for an
  IAS CIE or OTA server with the wildcard profile (several IAS zones) got
  no answer. A broadcast request with no match still gets no reply.

- **An image for the Thread BR board with a 2 MB H2.** The Espressif
  Thread Border Router board comes with an ESP32-H2-MINI-1 of 2 MB
  (`-H2S`) or 4 MB (`-H4S`) flash. Until now the release had only the
  4 MB image (`h2-br`). On a 2 MB H2 that image starts, but the NCP
  refuses to start the stack ("layout mismatch"), so the board had no
  working release image.
  - The new release board `h2-br-2mb` (`thread-br-h2-ncp-2mb`, files
    `zrhp-ncp-h2-br-2mb-<version>-*`) is the same build as `h2-br` (UART0
    to the S3 at 921,600, RTS/CTS on R19/R20) with the 2 MB layout
    (feature `flash-2mb`, the ZBBridge-PR2 image's partition table):
    two 896 KiB app slots and the same 192 KiB `zbnv` with every NV
    journal. It reports the same board name, so zigbee-rs-hub on the S3
    takes it as the Thread BR board's image.
  - **Web flasher:** one entry for the Thread BR board's H2. The page reads
    the H2's flash ID and offers the image that fits (2 MB or 4 MB, the
    largest first). Earlier releases join the same entry, and on a 2 MB H2
    their 4 MB image is disabled.
  - **zigbee-rs-hub on the S3:** "Install from GitHub" picks the 2 MB
    image by the flash size the NCP reports only from the hub version that
    includes zigbee-rs-hub #323 (not yet released when this was written).
    Older hubs ask for the 4 MB board. With them, install the `h2-br-2mb`
    image by hand (zigbee-rs-hub 0.6.0 or later):
    1. Download `zrhp-ncp-h2-br-2mb-<version>-merged.bin`.
    2. In the hub's web UI, Settings › Zigbee radio firmware: choose the
       file, then **Upload**. The page splits the whole-flash image and
       uploads its app, bootloader and partition table (the note says
       "whole-flash image: its app, bootloader and partition table
       uploaded"). The card then shows a zigbee-rs NCP 0.1.x for this
       board, `unauthenticated` without its release statement.
    3. **Flash…**, then confirm. The hub backs up the network the NCP runs
       (an NCP that refused its stack runs none), writes the parts through
       the H2's ROM loader with a blank `otadata`, and restarts. The NCP's
       network storage (`zbnv`) is never written.
    4. Settings › Zigbee radio firmware then shows the new version and
       "flashed and running". Without a network yet, form one (Settings ›
       New network).

    On a 2 MB H2, do not use "Install from GitHub" of a hub without
    zigbee-rs-hub #323: it installs the 4 MB image again.

## Hardware validation

The `h2-br-2mb` image of this source (version 0.1.10 at the time), on a
2 MB ESP32-H2 (v1.2) with the Thread BR board's H2 UART pins (the
ZBBridge-PR2's H2; its R19/R20 lines are not wired, so the H2's CTS input
was held by its pull-down and the link ran without flow control). Every
step went through hwlab, with a full flash backup first.

- **Install through the ROM loader** (a local build of this source, the
  whole-flash image at 0x0): `SYS_GET_INFO` reported firmware 0.1.10 and
  2,097,152 B of flash; the NCP started its stack (no layout mismatch).
- **Session, form, join.** `hubctl serve` formed a network, and a
  zigbee-rs EFR32MG24 Router joined and was interviewed.
- **Reset.** An EN pulse: a new cookie, `NWK_INIT` with the host's floors,
  resumed in 94 ms; a ZCL command to the Router was answered.
- **zigbee-rs-hub's radio firmware update** (the CI dry run's
  `-merged.bin`, unsigned, uploaded as the web UI does): the hub split it
  into the app, bootloader and partition table (`kind` `zrhp`, board
  `esp-thread-br-zigbee-gw`, `unauthenticated`), backed up the network,
  flashed and restarted. The NCP came up as 0.1.10 with the network kept,
  and a ZCL command to the joined Router was answered.
- The H2 was restored from its backup afterwards. Because that rolled its
  NV back after the network had been used, the hub's forced
  `network/restore` was needed so the coordinator's frame counters were
  above what the Router had seen.

The other images are built from the 0.1.10 NCP source plus the ZDO change
(#119); the 0.1.10 hardware results are in the `ncp-v0.1.10` notes.

- **Not run:** a Thread BR board with a 2 MB H2 (the lab's has 4 MB), and
  RTS/CTS on R19/R20 with a 2 MB H2.

## Other changes

- **Web flasher site (#121):** for boards zigbee-rs-hub installs itself,
  the site now mirrors the bootloader and partition table with the app, so
  the hub can move a 2 MB H2 to the `h2-br-2mb` layout through the ROM
  loader.
- **Release tooling (#116, #118):** a pull request's superseded release
  dry run is cancelled (#118);** a release manifest board can name its
  `size_group`; `esp_release.py` checks that the group's boards differ in
  flash size on one chip and host link.
- **Not in the NCP images:** #111 (esp-idf-radio event-driven waits) is
  used by zigbee-rs-hub's ESP-IDF images and the ESP32-S31 radio lab only.

## Validation

- **Host-tested:** wildcard and exact-profile Match_Desc, cluster
  direction and broadcast silence (`zigbee-zdo` tests); the new board and
  its layout, the size group check
  (`tools/test_ncp_release.py`), and the web flasher site's NCP group
  (`tools/test_flasher_site.py`).
- **Lab-tested on hardware:** see [Hardware validation](#hardware-validation).

## Images

| Image | Size |
|---|---|
| ESP32-H2 Thread BR, 2 MB (app, of 917,504 B) | 784,384 B (85.5 %) |

The other images change by the ZDO fix (a few bytes) and their version string.

## Upgrade notes

- **Hosts.** No change is needed.
- **Thread BR board with a 2 MB H2 running `h2-br`.** That NCP does not
  start its stack, so it holds no network and cannot take `FW_*`. Install
  `h2-br-2mb` through the H2's ROM loader: the hub's radio firmware update
  (above), the web flasher on the H2's own port USB1, or esptool.
- **Signed `FW_*` files.** Signed with the same key as 0.1.10.

