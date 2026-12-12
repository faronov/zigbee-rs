**English** | [Русский](README.ru.md)

# ESP32-S31 radio lab (sniffer, raw transmitter, self-test)

Lab firmware for the ESP32-S31: bring-up gate 2 of the S31 port. It covers
raw IEEE 802.15.4 TX and RX with a valid FCS, ACK wait, hardware auto-ACK,
energy detection and the TX power table.

It runs on esp-hal 1.2.3 with esp-radio 1.0.0-beta.1, the first release
train with S31 802.15.4 support (esp-radio 1.0.0-beta.1 requires
`esp-hal ~1.2.0`). Its 802.15.4 driver is the **local driver** of zigbee-rs,
the C6/H2/C5 driver ported to esp-radio 1.0
([`vendor/esp-radio-1.0`](../../vendor/esp-radio-1.0/LOCAL-PATCHES.md)).
The lab uses it the way `zigbee-mac`'s ESP backend does.

It is a test instrument, not a shipped image. It is not part of any product
and does not run the Zigbee stack. CI builds it, lints it and creates its
application image. See [Validation](#validation) for what has run on
hardware.

A second binary, `esp32s31-mac-check`, checks `zigbee-mac`'s ESP backend
(feature `esp32s31`) on the chip: see [MAC backend check](#mac-backend-check).

## Console

The console is the chip's USB-Serial/JTAG port (`303a:1001`). It speaks the
text protocol of [`tools/nrf52840-radio-lab`](../nrf52840-radio-lab/README.md)
(`radio-lab-protocol`), so the commands `channel`, `receive`, `sleep`,
`transmit <hex> [cca] [ack] [repeat <n> <ms>]`, `stats`, `version`, `help`
and `shell echo` keep their syntax and output lines.

Output is written by the lab itself ([`src/console.rs`](src/console.rs)),
not by esp-println.
- **Why.** esp-println gives up on a full USB FIFO after a busy-wait that is
  much shorter than the host's 1 ms polling interval at 320 MHz, and then
  drops output. Under load (`received:` lines every 10 ms) lines were lost
  while the counters went on.
- **This writer** waits up to 50 ms per packet for a host that reads, and
  drops only when no host is reading.
- **`console_dropped_lines`** in `info` counts the dropped lines.

Behaviour that differs from the nRF52840 radio lab:

- **TX power.** `power` takes any dBm within the PHY library's TX power
  table (`info` prints it). The driver picks the highest table entry not
  above the request, as ESP-IDF v6.1 does.
- **Received frames.** `received:` prints the FCS recomputed by the lab.
  The radio only queues frames whose FCS checked out, and overwrites the FCS
  with RSSI and a quality byte.
  - `power:` is that RSSI byte. The S31 needs no compensation: ESP-IDF
    v6.1.1 `ieee802154_ll.h` sets it to 0.
  - `lqi:` is esp-radio's `rssi_to_lqi`.
- **`time:` stamps.** These are microseconds since boot, taken when the lab
  takes the frame from the driver or sees TX-done. They are **not** SFD time
  stamps.
- **`transmit ... cca`.** The driver has no CCA-gated transmission. The lab
  takes one energy-detect sample (128 µs) just before the frame and reports
  `cca_busy` above −60 dBm (ESP-IDF's default CCA threshold). On
  `cca_busy` it also prints a `cca_energy: <dBm>` line. This is not the
  MAC's atomic CCA: the frame starts some 100 µs after the sample.
- **`transmit ... ack`.** The Imm-Ack is received like any frame and matched
  by sequence number in a 1 ms window after TX-done, as `zigbee-mac` does.
  Other frames received in that window are printed afterwards.

ESP32-S31 extensions:

| Command | Reply |
|---|---|
| `filter <pan> <short>` (hex) | `filter: pan: .. short: .. extended: ..`. Address filter on, hardware auto-ACK for frames addressed to the lab, receiver on. The extended address is the base MAC with FF:FE inserted. This is a lab address, not the product's IEEE address. |
| `filter off` | Back to promiscuous receive. |
| `ed [11..26\|all] [n]` | One `ed: channel: .. samples: .. timeouts: .. min: .. mean: .. max: ..` line per channel, from `n` samples (default 16) of 128 µs each, about 1 ms apart. `timeouts` counts samples the driver refused for longer than 6 ms or did not finish. |
| `info` | Chip revision, base MAC, lab EUI-64, `MAC_DATE`, channel, power, mode, `rx_dropped`, `console_dropped_lines` and the `txpower_table`. |
| `selftest` | The checks that need no second radio, ending with `selftest_done: pass: N fail: M`: `MAC_DATE`; a non-empty ascending TX power table; an ED sweep of 11..26 (16 samples each, a plausible range); an energy check + TX of a MAC beacon request on 11..26; the ACK-wait window ending in `no_ack`. |

## Why the local driver

The first version of this lab (#82) ran esp-radio 1.0.0-beta.1's own
driver and found four problems. The local driver addresses each:

| Upstream 1.0.0-beta.1 | Local driver |
|---|---|
| The PIB is not reloaded while receiving (`start_receive` returns early). A new channel or filter never reached the MAC; on hardware, `filter` gave no ACKs. | `apply_config` loads the PIB at once, also while receiving. It refuses (`Busy`) during a transmission, an automatic ACK or a reception. |
| `raw_received` writes RX_START on every call, restarting a reception in progress. | `ensure_receive_enabled` restarts the receiver only when no event is pending and no frame is on the air. |
| No energy-detect call. A raw STOP from outside the driver under a running auto-ACK would leave the driver in `TxAck`. | `start_energy_detect` runs inside the driver's state machine and refuses while a transmission, an automatic ACK or a reception is in progress. |
| TX power mapped with the ESP32-C6 constants (−15..20 dBm, index 3..15). | The S31 maps with the PHY library's table (`bt_bb_get_tx_pwr_table`), as ESP-IDF v6.1.1 does. |

## Optimisation level

esp-hal 1.3.0 requires esp-hal at `opt-level` 2 or 3 for S31 flash and
sleep operations. Those functions run while flash cannot be read, and at
`s` the link can fail with a cross-reference error.

esp-hal 1.2.3 has no such check, but the code it describes is the same.
Product images that write flash will set
`[profile.release.package.esp-hal] opt-level = 2`. The lab writes no flash
and never sleeps, so it keeps `s`.

Measured on this lab (application image size from `espflash save-image`):

| esp-hal `opt-level` | app image | `.text` | `.rwtext` |
|---|---:|---:|---:|
| `s` (lab default) | 113,200 B | 83,420 B | 2,440 B |
| 2 | 114,720 B (+1,520 B) | 85,968 B | 1,192 B |

## Build and flash

```sh
cd tools/esp32s31-radio-lab
cargo build --release          # riscv32imafc-unknown-none-elf, build-std
espflash flash --chip esp32s31 target/riscv32imafc-unknown-none-elf/release/esp32s31-radio-lab
```

espflash ≥ 4.5.0 knows the S31. espflash 4.5.0's bundled S31 bootloader is
built for 32 KiB MMU pages. It logs `MMU page size mismatch, configured:
0x8000, found: 0x10000` and still boots this image. espflash 4.7.0 builds it
for 64 KiB pages (espflash #1093).

The MAC backend check is the other binary:

```sh
cargo build --release --bin esp32s31-mac-check
espflash flash --chip esp32s31 target/riscv32imafc-unknown-none-elf/release/esp32s31-mac-check
```

**Back up the factory flash before the first write.** For example:
`esptool read-flash 0 0x1000000 backup.bin`, then `verify-flash`.
esptool ≥ 5.2.0 is required for the S31.

## Validation

**Hardware:** ESP32-S31 Function CoreBoard 1.

| Item | Value |
|---|---|
| Chip | ESP32-S31NRV16, revision v0.0 |
| PSRAM | 16 MB, embedded |
| Flash | 16 MB, JEDEC 46/4018 |
| `MAC_DATE` | 0x02508180 |

**Peer:** the nRF52840 radio lab dongle (hwlab `nrf802154`), on channel 20,
on a bench next to live Zigbee networks.

Local driver, 2026-12-09:

| Check | Result |
|---|---|
| `selftest` | 35/35. TX power table −24..21 dBm (16 entries, 3 dB steps); ED 16 × 16 samples, no refusal; energy check + TX on 11..26; ACK window `no_ack` after 1.8 ms. |
| TX power on air | 5 frames per level, sniffer RSS: 3.0 dB steps from −15 to +18 dBm. +21 dBm is +1.8 dB over +18 dBm. −24, −21 and −18 dBm arrived at the same level (−60 dBm): this chip did not go below the −18 dBm step. |
| Sniffer TX → S31 (`receive`) | 100/100 frames at 10 ms intervals, same FCS. `stats` rx equals the printed lines. |
| HW auto-ACK during ED (`filter 1234 5678`, `ed 20 10` repeated) | 100 AR frames at 10 ms during 383 ED runs: 91 acknowledged and 91 received; the other 9 arrived while the receiver was off for an ED sample. 0 ED refusals, no error. |
| S31 ACK wait (`transmit ... ack`) | 10/10 `acked`. These were MAC data-request commands to the coordinator of a neighbouring network, which ignores them. |

Upstream driver (first lab version, #82, 2026-12-09):

| Check | Result |
|---|---|
| S31 TX → sniffer | 20/20 FCS OK. |
| HW auto-ACK | 30/30 (data SFD → ACK SFD median 851 µs, about 243 µs turnaround); 0/10 for another short address. |
| ED during auto-ACK traffic | No error once the ED path went through an idle driver. |

### MAC backend check

`esp32s31-mac-check` (`src/bin/mac_check.rs`) prints one `mac-check:` line
per item and `mac-check-done: pass: N fail: M`. It checks:

| Item | What it proves |
|---|---|
| `rng_words` | `EspRadioPhy::new` enabled the TRNG and `esp_entropy`'s start-up test passed; four words differ. |
| `aes_kat` | Hardware AES known-answer test, after the S31 coupled-reset release (`HP_SYS_CLKRST.CRYPTO_CTRL0`). |
| `tx_power_range` | `RadioPhy::capabilities` reports the PHY library's table range. |
| `rssi_compensation_db` | 0, as ESP-IDF v6.1.1's S31 `ieee802154_ll.h`. |
| `mac_ext` | The eFuse words the EUI-64 comes from (`EFUSE.RD_MAC_SYS0/1`) are programmed. |
| `flash_mmu` | The SPI0 flash MMU entry of the running code is valid, not encrypted, and maps the application at 0x10000. |
| `soft_mac` | `into_soft_mac` read the EUI-64 and built the MAC. |

Result, 2026-12-09: 7/7, on four resets. Page code 2 (64 KiB pages), raw
entry 0x1001 (page 1 + `FLASH_VALID`). The TRNG words differed on every
reset.

Before the TRNG enable, the start-up test failed: every word was the same.
esp-hal 1.2.3 reads `TRNG.CRC_SYNC_DATA` but never starts the generator, and
the second-stage bootloader stops it before the application starts
(`Disabling RNG early entropy source`). `zigbee-mac` now starts it with
ESP-IDF v6.1.1's `rng_ll_enable()` sequence.

**Not covered:**
- RSSI calibration.
- TX power accuracy (the levels above are relative).
- SFD time stamps.
- Operation next to Wi-Fi or BLE (esp-radio has no 802.15.4 coexistence).
- Long-duration stability.
- The S31's other core and low-power modes.
- The Zigbee stack itself (a later PR).
