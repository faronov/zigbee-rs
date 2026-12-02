# ZRHP NCP 0.1.7

Changes since `ncp-v0.1.6`. ZRHP stays at protocol 1.0, and hosts written
for 0.1.6 keep working. New: the nRF52840 NCP and the CC2652P7 NCP for
RF-BM-2652P4I gateways; every NCP drops repeated MAC frames instead of
counting them as replays.

## Hardware validation

Tested on two lab coordinators with the release candidate `0.1.7-rc.1`,
built from the same source as this release: the images differ only in the
version string, the build ID and the build date.

- **nRF52840 DK** (`dk` image over the J-Link VCOM, on a Linux PC; every
  probe access through hwlab):
  - **Update keeping the network.** The release `.hex` was programmed over
    the commissioned 0.1.6 NCP after a verified flash backup: 114 pages
    from `0x00000`, the NV window `0xD8000..0x100000` untouched. The NCP
    logged "NV journals preserved" and resumed its network on its channel.
    Its NWK frame counter moved to the next reservation (after 41 minutes
    it was still below the reservation's limit) and was never reused.
  - **Hosts.** `tools/zrhp-host` smoke before and after the update, 0 bad
    frames. zigbee-rs-hub with `write_chunk` (#149 of the hub, 64-byte
    writes) resumed the network in 130 ms, moved it to another channel and back.
  - **End device.** A factory-new TI CC2530 (LG-ESL29, cc2530-zigbee
    firmware) joined while the network was on the other channel and was
    interviewed. It answered 300 of
    300 ZCL reads in 13 minutes (667 secured frames) and confirmed its
    removal (Mgmt_Leave). `nwk_replay_rejects` (`0x0304`) stayed 0. So did
    `mac_rx_retransmissions` (`0x0230`): the link was good this time (LQI
    164) and the device repeated no frame, so the filter has not yet
    dropped a frame on hardware (see [Validation](#validation)).
  - **Stability.** 41 minutes without an NCP reset; the painted stack's
    high water 33,072 B of 76,156 B.
- **SONOFF Dongle Max** (EFR32MG24 Dongle-M image, hub 0.4.4):
  - **Update** from `0.1.6-rc.1` through the hub's NCP update (Gecko
    bootloader) in 100 s. The network and its sleepy ESP32-C6
    child were kept; no restore was needed.
  - **Stability.** 32 minutes without a hub or NCP restart; the child
    stayed available, the host link error counters did not move, and
    `0x0230` and `nwk_replay_rejects` stayed 0.
- **Not run in this round:** the ESP32-H2 and ESP32-C6 images (the lab's
  ESP32-S3 + H2 was busy), the CC2652P7 images and the nRF52840 USB images
  (see [Validation](#validation)).

## The NCP never leaves or rejoins on a remote request (#49)

- **Mgmt_Leave for the NCP itself.** A `Mgmt_Leave_req` asking the NCP to
  leave (its own IEEE address or zero, with or without rejoin) is now
  answered `NOT_SUPPORTED` and not executed. Before, any joined node could
  take the coordinator off its own network: without rejoin the NCP left and
  wiped its network state; with rejoin it tried to rejoin as if it had a
  parent. A PAN coordinator ignores Leave requests (R22 §3.6.1.10.3.1), as
  the NCP already did for the NWK Leave command. `NWK_LEAVE_RESET` from the
  host is unchanged.
- **No parent to lose.** A Leave indication claiming source `0xFFFF` (the
  "no parent" address of a coordinator) no longer counts as the parent
  leaving.
- **No rejoin code in the coordinator tick.** The coordinator's tick no
  longer contains the secured-rejoin sequence at all (ESP32, EFR32MG24 and
  CC26x2 NCPs). A queued rejoin is refused and a pending one is dropped with
  an error log. This removes the worst stack path of the CC2652P7 NCP
  (below).

## CC2652P7 NCP: RF-BM-2652P4I gateways, stack and TX power (#49)

- **New image for HamGeek HMG-01 Plus, ZigStar UZG-01 v0.2+ and similar
  gateways** (RF-star RF-BM-2652P4I radio, CC2652P7): UART on DIO12/DIO13 at
  115 200 baud (the ESP32 bridge's default), ROM bootloader backdoor DIO15
  active low (kept; checked at build time and by the release tooling), the
  module's RF switch on DIO28/DIO29. Assets
  `zrhp-ncp-cc2652p7-rf-bm-2652p4i-<version>.bin` (full flash image) and
  `.hex`, for the TI ROM bootloader; not in the web flasher. Flashing (the
  gateway's ESP32 or USB-C), the way back to Z-Stack and the risks: CC26x2
  platform guide, "RF-BM-2652P4I gateways". **Not yet run on hardware.**
- **TX power.** The CC2652P7 NCP now takes `NWK_SET_TX_POWER` (capability
  bit 18): −20…+5 dBm and 14…20 dBm on the dongle image; −20…+20 dBm on
  the gateway image, which also has the +20 dBm PA's 10 dBm setting for
  6…10 dBm (TI `LP-CC1352P7-4_10dBm`, as Koenkk's Z-Stack for this
  module). Gateway default +8 dBm (EU note in the guide).
- **Stack.** The CC2652P7 NCP's resolved static stack bound fell from
  27,984 B (1,584 B more than its stack) to 23,844 B of 26,336 B, a 2,492 B
  margin; CI now requires the resolved bound to fit with at least 2 KiB.
- **Stack high-water report.** The CC2652P7 NCP paints its stack at reset
  and reports the deepest use since boot in `DIAG_GET_COUNTERS` group bit 6:
  `stack_high_water` (`0x0709`) and `stack_size` (`0x070A`), and logs the
  boot's use. The counters are new IDs in an existing group; hosts that do
  not know them ignore them.

## MAC: a repeated frame is not a replay

When a sender misses the NCP's Imm-Ack, it sends the same frame again with
the same MAC sequence number (DSN). The NCP acknowledged the repeat but
also passed it up. The NWK layer then rejected the copy's frame counter,
counted a replay (`nwk_replay_rejects`, `0x0304`) and logged the warning
"Frame counter replay". A CC2530 end device at the edge of the DK's range
produced 55 such warnings in three hours.

- **Retransmissions dropped in the MAC.** Every NCP image's software MAC
  (`SoftMacCore`, parent role, new `zigbee-mac` feature
  `rx-retransmission-filter`, enabled by `apps/ncp-coordinator`) remembers
  the last acknowledged data frame of four recent senders. A data frame
  addressed to the NCP, with an ACK request, the same source and the same
  DSN within 500 ms is acknowledged again and dropped. MAC commands (a
  repeated Data Request still gets its pending frame) and frames without an
  ACK request are never dropped. A sender evicted from the four slots is
  still caught later by the NWK check, as before.
- **Router and end-device images are unchanged.** The feature is off by
  default. With it on, the TLSR8258 router's one-shot boot frame
  (`build_device`, which holds the MAC by value) grew from under its
  reviewed 5,120 B cap to 5,328 B (CI `build-tc32`), so routers keep the
  previous behaviour (NWK drops the repeat as a replay) until one opts in.
- **New counter** `mac_rx_retransmissions` (`0x0230`, `DIAG_GET_COUNTERS`
  group bit 1) on every NCP image. `nwk_replay_rejects` now counts real
  replays (and the rare evicted sender), not lost ACKs.

## New: nRF52840 NCP

ZRHP NCP images for nRF52840 boards (`examples/nrf52840-ncp`), at the full
capacity of the ESP32-H2 NCP (256 Trust Center devices):

- **nRF52840 DK** (PCA10056) over the J-Link virtual COM port, 1 000 000
  baud without flow control (`.hex`), or over its "nRF USB" port (`.hex`);
- **Nordic nRF52840 Dongle** (PCA10059) over USB CDC-ACM, an nRF5 SDK DFU
  package for its stock bootloader (`.zip`, `nrfutil dfu usb-serial`);
- **Makerdiary MDK USB Dongle** over USB CDC-ACM, in two variants
  because Makerdiary shipped it with two bootloaders: `mdk-dongle`
  (`.uf2`) for the UF2 bootloader (newer units) and `mdk-dongle-open`
  (`.zip`, `nrfutil dfu usb-serial`) for the Open Bootloader, Nordic's nRF5
  SDK open USB bootloader at `0xE0000` (older units). The UF2 image's
  network journals (`0xCC000..0xF4000`) would lie over the Open Bootloader,
  so `mdk-dongle-open` uses the PCA10059's map. To tell them apart, hold
  the button while plugging in: a USB drive with `INFO_UF2.TXT` is UF2, a
  serial port "Open DFU Bootloader" (`1915:521F`, red LED breathing) is the
  Open Bootloader (nRF platform guide, "Which bootloader?");
- **nice!nano-compatible ProMicro / SuperMini** boards over USB CDC-ACM
  (`.uf2`).
- **Debug probe on the Open Bootloader boards** (`pca10059`,
  `mdk-dongle-open`): program `*-probe.hex`, not the `.hex`. The nRF5 SDK
  15.2 open bootloader starts an application only if its settings page
  (`0xFF000`) marks it valid with its size and CRC-32. A DFU writes that
  page; a probe does not, so the bare `.hex` leaves the dongle in the
  bootloader. `*-probe.hex` is the application plus that settings page and
  its backup (`0xFE000`), byte for byte what `nrfutil settings generate
  --family NRF52840 --application FILE.hex --application-version V
  --bootloader-version 0 --bl-settings-version 1` merged into the `.hex`
  gives (`V`: the release as `0xMMmmpp`). The `.zip` remains the normal
  way to install.

They are listed under `nrf_images` in `release-manifest.json`; the web
flasher does not install them (installation: nRF platform guide, "ZRHP
network co-processor"). The network lives in a 160 KiB NV window below the
board's bootloader, which no application update touches. The nRF radio
gained energy detection (`NWK_ENERGY_SCAN`, formation's channel choice),
the platform reports TX power steps (−40…+8 dBm), radio counters
(`0x0201`/`0x0203`/`0x0207`) and the painted stack's high-water mark
(`0x0709`/`0x070A`, as the CC2652P7 NCP).

- **J-Link VCOM.** The DK's J-Link OB corrupts host → NCP USB transfers
  longer than 64 bytes while its mass storage (the "JLINK" USB drive) is
  enabled. Hosts must write at most 64 bytes per transfer:
  `tools/zrhp-host --write-chunk 64`, and zigbee-rs-hub 0.5.0 or later
  with its `write_chunk` serial option. The hub sets it to 64 by itself
  only on Linux, where it recognises the J-Link VCOM by its
  `/dev/serial/by-id` name or USB vendor (`0x1366`); on other systems set
  it (`--write-chunk 64`, `write_chunk = 64` in the configuration file, or
  `ZRH_WRITE_CHUNK=64`). The alternative is to disable the probe's mass
  storage once: run J-Link Commander (`JLinkExe`), enter `MSDDisable`,
  then power-cycle the DK (`MSDEnable` undoes it); then any host works.
  The probe's hardware flow control can stay stuck after a host closes the
  port with NCP output pending, so the DK image runs without it.

## Validation

- **Host-tested:**
  - the coordinator's refusal of Mgmt_Leave and rejoin (ZDO, NWK, runtime
    tick);
  - the TX power steps of both CC2652P7 boards;
  - the stack paint scan and its counters;
  - the TI release images (CCFG checks, HEX and full image);
  - the MAC's retransmission rejection (repeat dropped and ACKed again,
    other sender, window, no ACK request, eviction, MAC reset) and its NCP
    counter;
  - the `mdk-dongle-open` packaging and layout checks.
- **Tested on hardware (nRF52840 DK, VCOM image, ncp `98123108`):** on a
  Linux PC with `tools/zrhp-host` and zigbee-rs-hub (0.4.4, then the Linux
  daemon of hub PR #129):
  - ZRHP sessions and echo floods at 1 Mbaud (0 bad frames);
  - formation with the energy scan, permit join;
  - reset/resume with advancing frame counters, and an update keeping the
    network;
  - the hub's backup, re-formation, scans and TX power.
- **A real end device joined through it** (TI CC2530, cc2530-zigbee
  firmware; checked with a decrypting nRF52840 sniffer):
  - the hub took over the NCP's network;
  - association and the Trust Center link-key exchange (Request Key →
    Verify Key → Confirm Key `SUCCESS`), End Device Timeout;
  - interview, binds, Configure Reporting, periodic reports, Identify
    answered;
  - two secured rejoins, one End Device Timeout ageing with a
    self-rejoin, and Mgmt_Leave through the indirect queue;
  - channel changes 19 → 25 → 11 → 19;
  - a hub restart, after which the NWK frame counter moved forward by the
    hub's floor (37,254 → 47,106);
  - a 2 h 20 min soak with no NCP reset, 0 host-link retransmissions or
    drops (about 28,700 frames each way) and the painted stack's high
    water unchanged at 33,064 B of 76,252 B. The Imm-Ack turnaround
    matches the CC2530's own hardware auto-ACK.
- **Not yet run on hardware:**
  - the CC2652P7 NCP (dongle and RF-BM-2652P4I gateway images); the first
    run is planned on a HamGeek HMG-01 Plus;
  - every nRF52840 USB CDC-ACM image (every dongle, the DK's nRF USB
    port), the PCA10059 and MDK (Open Bootloader) DFU and `-probe.hex`
    installs, and the UF2 installs;
  - on the nRF52840: an NCP firmware update with a device joined, and a
    channel change with a sleepy child joined (the Dongle Max update above
    kept its sleepy child);
  - the AT2401C front end;
  - the MAC retransmission rejection dropping a frame: host-tested. The
    lab run above used the 0.1.6-based image, where repeats still reached
    NWK; in the `0.1.7-rc.1` run the end device repeated no frame
    (`0x0230` and `0x0304` both 0).
- **Known issues:**
  - zigbee-rs-hub before PR #141 can mark a new device's interview
    `partial` (node descriptor) when the device's own ZDO request uses
    the hub's sequence number. A re-interview or rejoin completes it.
  - zigbee-rs-hub before 0.5.0 writes each frame at once: on the DK's
    J-Link VCOM with mass storage on, a host → NCP frame over 64 bytes is
    corrupted. None occurred in the lab run, but use hub 0.5.0 or later
    (automatic on Linux, `--write-chunk 64` elsewhere) or `MSDDisable`.
  - In the same lab the NCP's frames reached the CC2530 end device less
    reliably (66 % acknowledged) than the device's frames reached the NCP
    (96–97 %), on a Zigbee channel next to the lab's Wi-Fi channel. Not attributed yet:
    a comparison with a reference coordinator is pending.
- **Images** (release candidate against the 0.1.6 release, with the MAC
  retransmission filter): ESP32-C6 app −1,168 B, ESP32-H2 Thread BR
  −1,024 B, ESP32-H2 USJ −1,152 B, MG24 Dongle-M −96 B. Local builds,
  against 0.1.6:
  - CC2652P7 NCP +1,340 B flash (461,088 B; gateway image 461,104 B),
    +64 B static RAM (121,120 B; the stack is 26,336 B). The CC2652P
    router image is 88 B smaller.
  - nRF52840 NCP (new): DK 464,280 B flash, 185,892 B static RAM, 76,252 B
    stack; USB images 474,480–474,536 B flash, 175,332 B static RAM.
  - MAC retransmission rejection, NCP images only (feature
    `rx-retransmission-filter`): nRF52840 NCP DK 464,608 B flash, 185,988 B
    static RAM, 76,156 B stack; +432 B flash and +96 B RAM over master
    `98123108` built the same way (about 80 B of the flash is the machine
    outliner reshuffling, not new code). Router, end-device and sensor
    images (BL702, CC2340, EFR32MG1, nRF52840, PHY6222; `tools/mac-footprint.py`):
    the MAC's code is byte-identical and the images move by −120…0 B; the
    TLSR8258 images and the CC2652P router: CI.
  - `mdk-dongle-open` (new): 474,944 B flash of 749,568 B
    (`0x1000..0xB8000`), NV `0xB8000..0xE0000`, 175,428 B static RAM,
    86,716 B stack.

## Upgrade notes

- **Hubs.** No change is needed. The new counters (`0x0230`, and
  `0x0709`/`0x070A` on the CC2652P7 and nRF52840 NCPs) are new IDs in
  existing `DIAG_GET_COUNTERS` groups; hosts that do not know them ignore
  them. On the nRF52840 DK's J-Link VCOM, use zigbee-rs-hub 0.5.0 or later
  (or `MSDDisable`, see above).
- **From the release candidate.** The pre-release `0.1.7-rc.1` shares the
  firmware version word 0.1.7 with this release, in the `FW_*` update, the
  Gecko image and the nRF5 SDK DFU package. An NCP that runs it therefore
  accepts 0.1.7 as an update (and the other way round). Its firmware is the
  same apart from the version string; the ZRHP version string tells them
  apart.
- **Going back to 0.1.6.** No stored data format changed (ESP32, CC26x2
  and EFR32MG24 NCPs; the nRF52840 NCP is new in 0.1.7).
