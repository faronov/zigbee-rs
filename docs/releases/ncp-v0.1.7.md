# ZRHP NCP 0.1.7

Changes since `ncp-v0.1.6` (not released yet). ZRHP stays at protocol 1.0,
and hosts written for 0.1.6 keep working.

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

## New: nRF52840 NCP

ZRHP NCP images for nRF52840 boards (`examples/nrf52840-ncp`), at the full
capacity of the ESP32-H2 NCP (256 Trust Center devices):

- **nRF52840 DK** (PCA10056) over the J-Link virtual COM port, 1 000 000
  baud without flow control (`.hex`), or over its "nRF USB" port (`.hex`);
- **Nordic nRF52840 Dongle** (PCA10059) over USB CDC-ACM, an nRF5 SDK DFU
  package for its stock bootloader (`.zip`, `nrfutil dfu usb-serial`);
- **Makerdiary MDK USB Dongle** and **nice!nano-compatible ProMicro /
  SuperMini** boards over USB CDC-ACM (`.uf2`).

They are listed under `nrf_images` in `release-manifest.json`; the web
flasher does not install them (installation: nRF platform guide, "ZRHP
network co-processor"). The network lives in a 160 KiB NV window below the
board's bootloader, which no application update touches. The nRF radio
gained energy detection (`NWK_ENERGY_SCAN`, formation's channel choice),
the platform reports TX power steps (−40…+8 dBm), radio counters
(`0x0201`/`0x0203`/`0x0207`) and the painted stack's high-water mark
(`0x0709`/`0x070A`, as the CC2652P7 NCP).

- **J-Link VCOM.** The DK's J-Link OB corrupts host → NCP USB transfers
  longer than 64 bytes while its mass storage is enabled. Hosts write at
  most 64 bytes per transfer, or disable the probe's mass storage once
  (J-Link Commander `MSDDisable`). Its hardware flow control can stay
  stuck after a host closes the port with NCP output pending, so the DK
  image runs without it.

## Validation

- **Host-tested:** the coordinator's refusal of Mgmt_Leave and rejoin (ZDO,
  NWK, runtime tick), the TX power steps of both CC2652P7 boards, the stack
  paint scan and its counters, the TI release images (CCFG checks, HEX and
  full image).
- **Tested on hardware (nRF52840 DK, VCOM image):** on a Linux PC with
  `tools/zrhp-host` and zigbee-rs-hub 0.4.4: ZRHP sessions and echo floods
  at 1 Mbaud (0 bad frames), formation with the energy scan, permit join,
  reset/resume with advancing frame counters, an update keeping the
  network, the hub's backup, re-formation, scans and TX power; the painted
  stack: 33,064 B of 76,252 B used. No device has joined through it yet.
- **Not yet run on hardware:** the CC2652P7 NCP (dongle and RF-BM-2652P4I
  gateway images); the first run is planned on a HamGeek HMG-01 Plus. The
  nRF52840 USB CDC-ACM images (every dongle, the DK's nRF USB port), the
  PCA10059 DFU and the UF2 installs, the AT2401C front end.
- **Images** (local build, against 0.1.6): CC2652P7 NCP +1,340 B flash
  (461,088 B; gateway image 461,104 B), +64 B static RAM (121,120 B; the
  stack is 26,336 B). The CC2652P router image is 88 B smaller. nRF52840
  NCP (new): DK 464,280 B flash, 185,892 B static RAM, 76,252 B stack;
  USB images 474,480–474,536 B flash, 175,332 B static RAM.
