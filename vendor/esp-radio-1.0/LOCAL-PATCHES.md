# esp-radio 1.0.0-beta.1 for the ESP32-S31, with the local IEEE 802.15.4 driver

This directory is used only by ESP32-S31 images (today
`tools/esp32s31-radio-lab`). The ESP32-C6/H2 images keep `vendor/esp-radio`
(0.17.0) and the ESP32-C5 images keep `vendor/esp-radio-0.18`; neither is
affected by this directory.

## Provenance

| Item | Value |
|---|---|
| Base | the published `esp-radio-1.0.0-beta.1.crate` |
| SHA-256 | `50247f4e91000fc87661e77254126c74acc4535f822ee247f7778807202dc938` (crates.io checksum) |
| Upstream commit | `f769fcd27056b0837febe4209f3bae78ed764561`, directory `esp-radio` (from the published VCS metadata) |
| Licences | `LICENSE-MIT` and `LICENSE-APACHE` are byte-identical to the repository root licences at that commit (the archive omits them); MIT/Apache-2.0 apply unchanged |
| Removed | the archive's `Cargo.lock` |

esp-radio 1.0.0-beta.1 is the first release with ESP32-S31 IEEE 802.15.4
support (upstream PR #6296). It requires esp-hal `~1.2.0`, esp-phy 0.3 and
`esp-wifi-sys-esp32s31` 0.3. Its S31 support outside the 802.15.4 driver is
used as published:

- `radio_clocks` (`clocks_ll/esp32s31.rs`);
- the PHY initialisation and calibration in `esp-phy`;
- the `esp-wifi-sys-esp32s31` libraries (`libphy.a`, `libbtbb.a`,
  `libcoexist.a`);
- the linker fragments in `ld/`.

## What is local

`src/ieee802154/` is **not** upstream 1.0's driver. It is the C6/H2 driver
from `vendor/esp-radio`: upstream 0.17.0 plus every patch documented in
`vendor/esp-radio/LOCAL-PATCHES.md`. It is adapted to 1.0's crate internals
exactly as the C5 copy (`vendor/esp-radio-0.18`) adapts it to 0.18's, because
0.18 and 1.0 have the same internals here.

Upstream 1.0's own driver changes the behaviour the MAC above it relies on:
- TX deferral;
- hardware ACK reception with a 200 ms Timer0 timeout;
- `tx_failed`;
- an ACK frame kept out of the receive queue.

Its Timer0 use also collides with the local triggered transmission. On
hardware it showed further defects (`tools/esp32s31-radio-lab/README.md`,
"Upstream driver behaviour", first lab version):
- the PIB is not reloaded while receiving;
- `raw_received` writes RX_START unconditionally;
- there is no energy-detect call.

The local driver has none of these:
- `apply_config` loads the PIB at once, also while receiving;
- `ensure_receive_enabled` restarts the receiver only when no event is
  pending and no frame is on the air;
- `start_energy_detect` refuses (`Busy`) while a transmission, an automatic
  ACK or a reception is in progress, and stops the receiver inside the
  driver's own state machine.

| File | Origin | Change for 1.0 |
| --- | --- | --- |
| `mod.rs` | `vendor/esp-radio` | as the 0.18 copy: `PhyClockGuard`/`PhyInitGuard` and `enable_phy()` from `esp_phy`, `#![allow(missing_docs)]`. Plus `tx_power_table()` and `mod txpower` for the S31, appended at the end |
| `raw.rs` | `vendor/esp-radio` | as the 0.18 copy: imports from `crate::radio_clocks` and `crate::sys`; `esp_phy` PHY enable; ZB_MAC bound by `IEEE802154::bind_mac_interrupt`. The C6 `coex_pti_tab_ptr` fix-up also runs on the C5 and **S31** (`cfg(any(esp32c6, esp32c5, esp32s31))`; upstream 1.0 does it for every chip with Wi-Fi) |
| `hal.rs`, `frame.rs`, `fcf.rs`, `suspend.rs`, `rx_queue.rs`, `stall.rs`, `modem_reset.rs`, `energy.rs` | `vendor/esp-radio` | none |
| `pib.rs` | the C6/H2 driver's (upstream 0.17/0.18) | `cfg_select!` instead of `cfg_if!` (esp-radio 1.0 has no `cfg-if`), and the S31 TX power below |
| `txpower.rs` | new | S31 TX power (below); host tests |

The patch features of `vendor/esp-radio` are declared in `Cargo.toml` and
`Cargo.toml.orig`, with the same meaning:
- `ieee802154-ack-pending`
- `ieee802154-tx-when-rx-full`
- `ieee802154-rx-timestamp`
- `ieee802154-triggered-tx`
- `ieee802154-energy-detect`
- `ieee802154-extcoex`
- `ieee802154-tx-ack-watchdog`

Kept from the C6/H2 driver, unlike upstream 1.0:
- the extended-address byte order of 0.17 (`zigbee-mac` relies on it on
  every chip);
- Frame Pending from the `ieee802154-ack-pending` hook rather than set in
  every ACK (upstream #6090);
- the modem clocks stay on when the driver is dropped (upstream #6074 gates
  them; zigbee-rs never drops the driver).

`tools/check-esp-radio-sync.sh` (CI) checks the copy against
`vendor/esp-radio`. The shared files must be identical, and `mod.rs`/`raw.rs`
may differ only by the recorded `ieee802154-port.diff`. Regenerate the record
with `--update` after porting a change.

## ESP32-S31 TX power (`ieee802154-s31-txpower`)

- **Before.** esp-radio 1.0.0-beta.1 maps dBm to the `TXPOWER` register
  index with the ESP32-C6 constants (−15..20 dBm, index 3..15) for the S31.
- **ESP-IDF v6.1.1.** `components/ieee802154/driver/esp_ieee802154_pib.c`,
  `ieee802154_txpower_convert` asks the PHY library for its table instead
  (`bt_bb_get_tx_pwr_table`, dBm per index, ascending). It takes the highest
  index whose power does not exceed the request: index 0 at or below the
  first entry, the last index at or above the last entry.
- **Patch.** `txpower::index_for` implements exactly that.
  - `txpower::phy_table` calls `bt_bb_get_tx_pwr_table`, which the S31
    `libbtbb.a` of `esp-wifi-sys-esp32s31` 0.3.0 exports.
  - `pib.rs` uses both on the S31.
  - `tx_power_table()` exposes the table, so a MAC can report and clamp the
    supported range.
  - Other chips keep their constants.
- **Table on hardware** (ESP32-S31NRV16 rev v0.0): −24, −21, …, 18, 21 dBm in
  3 dB steps, 16 entries. From −15 to +18 dBm the old C6 mapping picks the
  same index. It differs below −15 dBm (clamped) and at index 15 (21 dBm, not
  20).
- **On air.** nRF52840 sniffer, 5 frames per level:
  - 3 dB steps from −15 to +18 dBm;
  - +21 dBm gave +1.8 dB more than +18 dBm;
  - −24, −21 and −18 dBm arrived at the same level. The PHY table lists
    them, but this chip did not go below the −18 dBm step. This is
    unexplained and recorded as found.

## Validation level

- Compiles for `riscv32imafc-unknown-none-elf` with esp-hal 1.2.3, also
  with every patch feature enabled.
- `txpower.rs` host tests (`rustc --test`, CI).
- **Hardware:** the ESP32-S31 radio lab on this driver. Results are in
  `tools/esp32s31-radio-lab/README.md`.
- Not yet run under the Zigbee stack: that needs `zigbee-mac`'s S31 feature
  (a later PR).
