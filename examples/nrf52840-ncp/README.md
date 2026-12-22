**English** | [Русский](README.ru.md)

# nRF52840 ZRHP network co-processor

zigbee-rs coordinator, Trust Center and Green Power combo speaking ZRHP v1
to a host (Zigbee2MQTT/zigpy adapters, `zigbee-rs-hub`), for nRF52840
boards. The composition root; the product (`products/nrf52840-ncp`) owns
the memory maps, the NV journals, the host transports, transmit power, the
watchdog and the fault record. See the platform guide,
`docs/book/src/platform-guides/nrf.md` ("ZRHP network co-processor").

| feature | board | host link | image |
|---|---|---|---|
| `dk` (default) | nRF52840 DK (PCA10056) | J-Link VCOM, 1 000 000 baud, no flow control | `.hex` (J-Link) |
| `dk-usb` | nRF52840 DK | USB CDC-ACM on "nRF USB" | `.hex` (J-Link) |
| `gtw360` | Geniatech GTW360 gateway (i.MX6ULL), AT2401C front end; **untested**: [tester's guide](../../docs/book/src/platform-guides/gtw360.md) | UART to the i.MX6ULL, 115 200 baud, no flow control | `.hex` (ST-Link, OpenOCD) |
| `gtw360-mcuboot` | the same behind devbis/nrf-ncp's MCUboot (2.9.2-20251110); **untested** | as `gtw360` | MCUboot `.bin` (gateway's UART, `mcumgr-client`) |
| `pca10059` | Nordic nRF52840 Dongle | USB CDC-ACM | DFU `.zip` (stock open bootloader); debug probe: `-probe.hex` |
| `mdk-dongle` | Makerdiary nRF52840 MDK USB Dongle, UF2 bootloader | USB CDC-ACM | `.uf2` |
| `mdk-dongle-open` | Makerdiary nRF52840 MDK USB Dongle, Open Bootloader (older units) | USB CDC-ACM | DFU `.zip` (`nrfutil dfu usb-serial`); debug probe: `-probe.hex` |
| `promicro` | nice!nano-compatible ProMicro / SuperMini | USB CDC-ACM | `.uf2` |

`fem-at2401c` adds the DK's AT2401C front-end add-on (hardware-unverified);
`gtw360` always drives its fitted one. Both give at most +6 dBm at the antenna.
`fem-bench-power` raises the add-on to +18 dBm: for a cable or a dummy load,
never with an antenna.

```bash
cargo +nightly-2026-03-23 build --release --locked
cargo +nightly-2026-03-23 build --release --locked --no-default-features \
  --features mdk-dongle --target-dir target/mdk-dongle
python3 tools/verify-layout.py --board mdk-dongle --usb \
  target/mdk-dongle/thumbv7em-none-eabihf/release/nrf52840-ncp
python3 ../../tools/ncp-release/nrf_release.py package --board mdk-dongle \
  --elf target/mdk-dongle/thumbv7em-none-eabihf/release/nrf52840-ncp \
  --stem zrhp-ncp-nrf52840-mdk-dongle --out out
```

**MDK dongle: two bootloaders.** Hold the button while plugging it in: a
USB drive with `INFO_UF2.TXT` is the UF2 bootloader (`mdk-dongle`); a
serial port "Open DFU Bootloader" (USB `1915:521F`, red LED breathing) is
the Open Bootloader (`mdk-dongle-open`). The `mdk-dongle` map would put the
network journals over an Open Bootloader at `0xE0000`; see the platform
guide, "Which bootloader?".

**Open Bootloader boards and a debug probe.** The open bootloader starts
an application only if its settings page (`0xFF000`) marks it valid with
its CRC-32; a DFU writes it, a probe does not. With a probe, program the
packaged `*-probe.hex` (application + settings page), not the `.hex`.

**ProMicro: S140 6.x only.** Before copying the `.uf2`, check
`INFO_UF2.TXT` on the UF2 drive: it must name S140 6.x. The image starts at
`0x26000` and is not for boards with S140 7.x (applications from `0x27000`).

**PCA10059 LEDs** (seen on hardware, 2026-12-10): LD2 red = no host session,
blue = session without a network, green = network up, blinking white =
joining permitted; LD1 flashes on radio frames received or transmitted
(rate limited). See the platform guide, "Status LEDs (PCA10059)".

**DK host link.** The J-Link OB VCOM corrupts host → NCP USB transfers
longer than 64 bytes while its mass storage is enabled: write at most 64
bytes per transfer (`tools/zrhp-host --write-chunk 64`; zigbee-rs-hub 0.5.0
or later, `write_chunk`, automatic on Linux only) or disable the probe's
mass storage once: J-Link Commander, `MSDDisable`, then power-cycle the DK
(`MSDEnable` undoes it).

Status: the `dk` image is lab-tested on a PCA10056 (ZRHP, formation,
scans, reset/resume, the Linux hub, a CC2530 end device joined, interviewed
and kept for a 2 h soak). The `pca10059` image is lab-tested on a PCA10059
(installed through its Open DFU bootloader; as the USB-host NCP of a
zigbee-rs-hub ESP32-S31: formation, resume after restarts and re-plug, a
sleepy ESP32-C5 joined, status LEDs). The `promicro` image is lab-tested on
a nice!nano-compatible board with S140 6.1.1 (2026-12-22, UF2 install, the
Linux hub, a sleepy IKEA STYRBAR joined, resume after a hub restart and
re-plug; details in the platform guide). The other USB images (`dk-usb`,
MDK dongles) are build/layout-tested only.
