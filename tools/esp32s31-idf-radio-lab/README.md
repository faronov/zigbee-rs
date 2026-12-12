**English** | [Русский](README.ru.md)

# ESP32-S31 IDF radio lab (esp-idf-radio on the chip)

Lab firmware that proves [`esp-idf-radio`](../../esp-idf-radio) on the
ESP32-S31 before the hosted hub uses it. It is an ESP-IDF v6.1.1 `std`
application (target `riscv32imafc-esp-espidf`) that drives
`esp_idf_radio::IdfRadioPhy` — zigbee-mac's `RadioPhy` over the ESP-IDF
802.15.4 driver — through the text protocol of
[`tools/nrf52840-radio-lab`](../nrf52840-radio-lab/README.md) and
[`tools/esp32s31-radio-lab`](../esp32s31-radio-lab/README.md)
(`radio-lab-protocol`). The host scripts and the nRF52840 radio-lab workflow
work unchanged.

It is a test instrument: not a shipped image, no Zigbee stack. It is built
locally only (see [CI](#ci-why-local-only)); the hardware results are under
[Results](#results).

## How it is put together

| Part | Source |
|---|---|
| ESP-IDF setup (esp-idf-svc 0.54.2 / esp-idf-sys 0.39.0, `nightly-2026-07-27`, `-Zbuild-std`, picolibc cfg, custom partition table through `ESP_IDF_GLOB_*`, `ESP_IDF_INSTALL_CLANG=false`, octal PSRAM at 250 MHz) | zigbee-rs-hub `firmware/s31hub` (step H0, boots on the board) |
| 802.15.4 sdkconfig | the list in the ESP32 platform guide, "sdkconfig the application must set" (`CONFIG_IEEE802154_PENDING_TABLE_SIZE=64`, …) |
| Radio, AES, RNG, EUI-64 | `esp-idf-radio` (`IdfRadioPhy`, `IdfAesEngine`, `factory_eui64`) |
| Time | `esp-idf-radio`'s `time-driver` (`embassy-time` over `esp_timer`). esp-idf-svc's own embassy-time driver is a non-default feature and stays off, so exactly one driver links |
| Executor | `src/executor.rs`: `block_on` on the lab thread, which parks while a future is pending; the `esp_timer` task's wake-up unparks it |
| Console | output through stdout (ESP-IDF's default VFS); input polled from the USB-Serial-JTAG RX FIFO (`src/console.rs`). The USB-Serial-JTAG driver is **never installed**: on the S31 (ESP-IDF v6.1.1, revision v0.0) it causes an interrupt storm and an interrupt-watchdog reset loop (proven on the board in the hub) |

One thread (`radio-lab`, 16 KiB stack) runs everything: it reads console
bytes, executes a complete line, and otherwise listens to the radio for
20 ms (printing frames) or sleeps 20 ms while the radio sleeps.

## Build

Needs `ldproxy` on `PATH`, espup's libclang (`~/.espup/esp-clang`; or
`LIBCLANG_PATH`) and ESP-IDF v6.1.1 in `.embuild` (about 3.5 GB). To reuse
an existing install instead of downloading another, link it:

```sh
cd tools/esp32s31-idf-radio-lab
ln -s <path to an existing>/.embuild .embuild   # e.g. zigbee-rs-hub's firmware/s31hub/.embuild
cargo build --release                             # rust-toolchain.toml: nightly-2026-07-27
./images.sh                                       # bootloader.bin, partition-table.bin, app image + flash command
```

`.embuild` is git-ignored. Without the link, the first build installs
ESP-IDF v6.1.1 there. Do not set `LIBCLANG_PATH` to a path without
`libclang.dylib`/`.so`: it overrides the espup link.

`images.sh` copies the build's `bootloader.bin` and `partition-table.bin`
(`partitions.csv`'s) to `target/images/` and makes the app image with
ESP-IDF's esptool (5.7.0) and the build's flash settings (DIO, 80 MHz,
16 MB, revision v0.0..v0.99), as zigbee-rs-hub's `tools/make-app-image.sh`.

## Flash

Back up the factory flash first (`esptool read-flash 0 0x1000000
backup.bin`). Then, with `PY` the ESP-IDF Python environment
(`.embuild/espressif/python_env/idf6.1_py3.11_env/bin/python`):

```sh
$PY -m esptool --chip esp32s31 -p $PORT -b 921600 write-flash \
  0x2000  target/images/bootloader.bin \
  0x8000  target/images/partition-table.bin \
  0x10000 target/images/esp32s31-idf-radio-lab.bin
```

| Partition | Offset | Size |
|---|---|---|
| bootloader | 0x2000 | (S31 second stage bootloader) |
| partition table | 0x8000 | |
| nvs (also the PHY calibration) | 0x9000 | 24 KiB |
| factory (the app) | 0x10000 | 3 MiB |

The console is the board's USB-Serial/JTAG port (`303a:1001`). After boot
the lab prints its `version:` line; the radio starts asleep (as Nordic's
sniffer), on channel 11 at 0 dBm.

## Commands and what each proves

Shared protocol (same syntax and output lines as the other radio labs):

| Command | What it proves on the IDF backend |
|---|---|
| `receive` | Promiscuous reception through the driver's `rx_done` callback, the 32-frame ring and `receive_handle_done`. `received:` lines: PSDU with the FCS recomputed by the lab (the driver delivers only frames whose FCS checked and overwrites it), `power:` the driver's RSSI (`frame_info.rssi`), `lqi:` zigbee-mac's RSSI-based LQI, `time:` µs since boot when the lab took the frame (not an SFD time stamp). |
| `sleep` | `esp_ieee802154_sleep` through `RadioPhy::sleep` (vetoes avoided: rx-on-when-idle off, filter on). |
| `channel [11..26]` | `set_channel`: the next reception/transmission is on the new channel (PIB applied by `esp_ieee802154_receive`). |
| `power [dBm]` | `set_tx_power` within the PHY library's table (`info` prints the range; the driver takes the highest entry not above the request). |
| `transmit <hex> [cca] [ack] [repeat <n> <ms>]` | `try_transmit` / `try_transmit_acknowledged`: one CCA + TX (`cca_busy` from the driver's `TX_ERR_CCA_BUSY`, an abort while receiving/ACKing, or a coexistence refusal). With `ack`, the hardware ACK wait: `acked` (plus `ack: frame_pending: 0/1`, the ACK's Frame Pending bit) or `no_ack`. **Every transmission includes CCA**: the IDF backend has no CCA-less transmit; without `cca` the lab prints a `note:` and still performs it. **`ack` outside `filter` mode** switches to the filter for the transmission (the driver receives ACKs only with the filter on). `transmitted:` `time:` is when the result arrived, not the SFD. |
| `stats` | `rx` = printed frames, `tx` = frames on the air, `overflow` = frames the ring dropped (`radio_stats().rx_ring_full`); `crc_error` stays 0 (the driver drops bad-FCS frames without counting). |
| `version`, `help`, `shell echo on\|off`, `shell colors` | As the other labs. |

Extensions (as `tools/esp32s31-radio-lab` where it has them):

| Command | What it proves |
|---|---|
| `filter <pan> <short>` (hex) / `filter off` | `set_address_filter`: PAN ID, short address and the **factory EUI-64** (in over-the-air order) programmed, hardware auto-ACK on. A peer's AR frames to that short address or EUI-64 are ACKed by the S31. Prints `filter: pan: .. short: .. extended: <EUI-64, display order>`. In `filter` mode each received Data Request is followed by `poll: seq: .. configured_frame_pending: 0/1`: the Frame Pending the driver **configured** for that frame's auto-ACK (`frame_info.pending`), its intent. ESP-IDF v6.1.1 delivers the frame the same way when it abandoned the ACK (TX-ACK timeout, coexistence break, a stop by ED/sleep), so the line does not prove the ACK went on air or carried that bit; `esp-idf-radio` reports polls as `PollAckReport::Unknown` for this reason. Only a capture of the ACK proves the bit on air. |
| `pending <pan> <short\|eui64> on\|off`, `pending clear` | The parent role's Frame Pending source table (`set_ack_frame_pending`, `clear_ack_frame_pending`): armed sources get FP = 1 in the hardware ACK to their Data Requests (`AUTO_PENDING_ENABLE`), others FP = 0. The EUI-64 is typed most significant octet first. A full table answers `error: pending: source table full`. |
| `ed [11..26\|all] [n]` | `energy_detect` (8 symbols = 128 µs per sample, about 1 ms apart): `ed: channel: .. samples: .. timeouts: .. min: .. mean: .. max: ..` in dBm, converted back from the IEEE 0..255 level (0.4 dB steps). `timeouts`: measurements without an ED_DONE. |
| `info` | Chip revision and cores (`esp_chip_info`), factory EUI-64, channel, power, mode, TX power range, and the `idf_radio:` counters (`rx_frames`, `rx_ring_full`, `rx_invalid`, `handle_done_failed`, `tx_started`, `tx_done`, `tx_failed`, `tx_timeouts`, `ed_timeouts`). |
| `aes` | `aes: kat:` — the two AES-128 KATs on a second `IdfAesEngine` (`esp_aes_crypt_ecb`, the hardware lock taken per block); `aes: blocks:` — 16 random key/block pairs through `IdfRadioPhy::forward_cipher` (what CCM*/MMO use) compared with the software AES; `aes_done: pass: .. fail: ..`. |
| `rng [n]` | `rng: health:` — the RNG start-up test that ran in `IdfRadioPhy::new` with the RF on; `rng: words:` — `n` words (default 4) through `fill_random` (`esp_fill_random` + repetition count test). After a failure: `rng: refused`. |
| `eui64` | `factory_eui64()`: `esp_read_mac(ESP_MAC_IEEE802154)` in display order and the over-the-air order the stack uses. |
| `selftest` | The checks that need no second radio, ending with `selftest_done: pass: N fail: M`: TX power range and hardware auto-ACK capability; `aes`; `rng`; `eui64`; an ED sweep of 11..26 (16 samples each, −100..+5 dBm); CCA + TX of a MAC beacon request on 11..26 (`sent`, retried on `cca_busy`); the hardware ACK wait to an unused PAN/address ending `no_ack`; no `handle_done` failure, TX or ED timeout. |
| `cca`, `transmit_at`, `timed` | Answered explicitly as unsupported: the IDF backend assesses the channel only as part of a transmission and has no timed transmission. |

## Two-radio checks (with the nRF52840 radio lab)

These are the hardware gates of `esp-idf-radio` (ESP32 platform guide,
"Hardware gates"):

1. **RX:** nRF `transmit <hex> repeat 100 10` → S31 `receive`: 100
   `received:` lines with the same PSDU and FCS; `stats` rx = 100,
   overflow 0; `info` `handle_done_failed: 0`.
2. **TX:** S31 `transmit <hex> cca repeat 20 10` → nRF `receive`: 20 frames,
   FCS valid.
3. **Hardware auto-ACK and filter:** S31 `filter 1234 5678`; nRF
   `transmit <AR frame to 1234/5678> ack` → `acked`; to another short
   address → `no_ack`; to the S31's EUI-64 (`eui64`, extended destination)
   → `acked`.
4. **S31 ACK wait:** S31 `transmit <AR frame> ack` to a device that
   acknowledges (the nRF radio lab does not; as for `tools/esp32s31-radio-lab`,
   e.g. a MAC Data Request to a neighbouring coordinator) → `acked` with
   `ack: frame_pending:` as that device set it, the nRF capturing both
   frames; to nobody → `no_ack`.
5. **Frame Pending:** S31 `filter 1234 0000`, `pending 1234 <child short> on`;
   the nRF sends a MAC Data Request (AR, PAN ID compression, source = that
   short address) to 1234/0000 with `transmit .. ack`: `acked`, and the
   S31 prints `poll: .. configured_frame_pending: 1`; `pending .. off` →
   the next poll prints `configured_frame_pending: 0`. These are the
   driver's intent; the FP bit on the air needs a capture
   of the ACK (a second sniffer, or the nRF's `received:` output if it
   prints the ACK).
6. **CCA:** nRF `transmit .. repeat 1000 5` on the channel; S31
   `transmit .. cca repeat 20 10` reports some `cca_busy`.
7. **ED:** `ed 11..26` against a known interferer (the nRF transmitting).
8. **AES / RNG / EUI-64:** `aes`, `rng 16`, `eui64` (also in `selftest`).
9. **Flash erase vs radio (H4):** not exercised by this lab (it writes no
   flash).

## Results

| Gate | Result (ESP32-S31 Function CoreBoard 1, 2026-12-10) |
|---|---|
| `selftest` | 38/38. TX power −24..21 dBm; AES KATs and 16 random blocks equal to software AES; RNG health test; EUI-64 from eFuse; ED on 11..26 (16 samples each, no timeout); CCA + TX on 11..26 (`sent` first try); the ACK wait to nobody ends `no_ack` after 2.8 ms; 0 `handle_done` failures, TX or ED timeouts. |
| TX | S31 `transmit` ×20 on channel 20: the nRF52840 sniffer captured 20/20 with a valid FCS. |
| RX | nRF → S31 `receive`, 20 frames 50 ms apart per burst: 20/20 unicast and 20/20 broadcast, also after 20 s idle; overflow 0, `crc_error` 0. |
| Filter and auto-ACK | `filter 1234 5678`: AR frames to 0x5678 20/20 `acked` by the S31; to 0x5679 0/10 (`no_ack`). |
| Frame Pending | MAC Data Requests from 0xABCD: without a pending entry 10/10 FP = 0 configured; with `pending 1234 abcd on` 10/10 FP = 1 configured (the driver's per-frame intent, printed then as `ack_frame_pending:`, now `configured_frame_pending:`; the requests were `acked`, but the FP bit on the air was not captured: the nRF was the transmitter). |
| S31 ACK wait | MAC Data Requests to a neighbouring network's coordinator: 10/10 `acked`, `frame_pending: 0`; the sniffer saw 10 requests and 10 ACKs. |

Not covered: CCA against a jammer, ED against a known interferer, long runs,
coexistence with Wi-Fi, and flash erase while receiving (H4; this lab writes
no flash).

## CI: why local only

The lab is built locally (`cargo fmt --check` runs in CI). A CI build would
need ESP-IDF v6.1.1 in this repository's Actions cache: about 1.0 GB even
without esp-clang and the download archives, plus about 0.35 GB of build
tree, as zigbee-rs-hub caches for its S31 image. zigbee-rs has no ESP-IDF
cache to share, so every cache miss would download and install 3.5 GB and
the entry would crowd the 10 GB repository cache that the esp-hal and
Cortex-M jobs use. `esp-idf-radio` itself stays covered in CI (host tests,
the S31-target check and the IRAM placement check).

Measured (2026-12-10, release, opt-level `s`, fat LTO): app image 289,536 B
(3 MiB partition), `bootloader.bin` 19,728 B, `partition-table.bin` 3,072 B;
`.iram0.text` 53,166 B, `.dram0.data` 13,552 B, `.dram0.bss` 11,112 B. The
radio callbacks link at 0x2F00_03xx–0x2F00_04xx (`.iram0.text`) and their
state at 0x2F00_D8FC / 0x2F00_E934 (`.dram0.data`, internal SRAM).
