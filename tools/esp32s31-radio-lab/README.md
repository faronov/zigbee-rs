# ESP32-S31 radio lab (sniffer, raw transmitter, self-test)

Lab firmware for the ESP32-S31. It is bring-up gate 2 of the S31 port: raw
IEEE 802.15.4 TX and RX with a valid FCS, CCA, ACK wait, hardware auto-ACK
and energy detection.

It runs on esp-hal 1.2.3 with esp-radio 1.0.0-beta.1, the first release
train with S31 802.15.4 support. esp-radio 1.0.0-beta.1 requires
`esp-hal ~1.2.0`. The lab uses esp-radio's own 802.15.4 driver unmodified,
which makes it a measurement of that upstream driver.

It is a test instrument, not a shipped image. It is not part of any product
and does not run the Zigbee stack. CI builds it, lints it and creates its
application image. See [Validation](#validation) for what has run on
hardware.

## Console

The console is the chip's USB-Serial/JTAG port (`303a:1001`). It speaks the
text protocol of [`tools/nrf52840-radio-lab`](../nrf52840-radio-lab/README.md)
(`radio-lab-protocol`), so the commands `channel`, `receive`, `sleep`,
`transmit <hex> [cca] [ack] [repeat <n> <ms>]`, `stats`, `version`, `help`
and `shell echo` keep their syntax and output lines.

Behaviour that differs from the nRF52840 radio lab:

- **TX power.** `power` takes −15..20 dBm, esp-radio's mapping in 3 dB
  steps.
- **Received frames.** `received:` prints the FCS recomputed by the lab.
  The radio only queues frames whose FCS checked out, and overwrites the FCS
  with RSSI and a quality byte.
  - `power:` is that RSSI byte without the board's RSSI compensation.
  - `lqi:` is esp-radio's `rssi_to_lqi`.
- **`time:` stamps.** These are microseconds since boot, taken when the lab
  reads the frame or when the driver reports the end of a transmission. They
  are **not** SFD time stamps.
- **`transmit ... ack`.** The frame must request an acknowledgement (FCF
  octet 0 bit 0x20); otherwise the driver would not wait for one. The ACK
  must carry the frame's sequence number.
- **Failed transmissions.** If a transmission ends in `error` with a MAC
  abort reason, a `tx_abort_reason: <n>` line is printed. The reason codes
  are ESP-IDF's `ieee802154_ll_tx_abort_reason_t`.

ESP32-S31 extensions:

| Command | Reply |
|---|---|
| `filter <pan> <short>` (hex) | `filter: pan: .. short: .. extended: ..`. Address filter on, hardware auto-ACK for frames addressed to the lab, receiver on. The extended address is the base MAC with FF:FE inserted. This is a lab address, not the product's IEEE address. |
| `filter off` | Back to promiscuous receive. |
| `ed [11..26\|all] [n]` | One `ed: channel: .. samples: .. timeouts: .. min: .. mean: .. max: ..` line per channel, from `n` samples (default 16) of 128 µs each, about 1 ms apart. |
| `info` | Chip revision, base MAC, lab EUI-64, `MAC_DATE`, channel, power, mode and `pib_reload_escapes`. |
| `selftest` | The checks that need no second radio: `MAC_DATE`; an ED sweep of 11..26 (16 samples each, a plausible range); CCA + TX of a MAC beacon request on 11..26; the ACK-wait timeout; no PIB-reload escape. Ends with `selftest_done: pass: N fail: M`. |

## Upstream driver behaviour

These are properties of esp-radio 1.0.0-beta.1's driver. The lab works
around them; the local driver port (a later PR) is expected to remove them.

1. **The PIB is not reloaded while receiving.** `start_receive` returns
   early while the driver is in its receive state. Neither a new channel
   nor a new filter or auto-ACK setting reaches the MAC until a
   transmission, and the driver has no stop call.
   - The first lab build showed this on hardware. After `filter`, the radio
     stayed promiscuous and sent no ACKs, because the frame filter never
     reached the MAC.
   - The lab now reloads the PIB with a transmission that cannot leave the
     radio: CCA in energy mode with a threshold of −128 dBm, aborted as CCA
     busy, after which the driver starts its next operation from the new
     PIB.
   - `pib_reload_escapes` counts reloads whose dummy frame was not refused.
     It must stay 0. The dummy frame is a broadcast beacon request with
     sequence number 0.
2. **`raw_received` writes `RX_START` whenever it is called in the receive
   state** (`ensure_receive_enabled`, marked FIXME upstream). Polling it
   would restart receptions in progress. The lab only takes a frame after
   an `rx_available` callback.
3. **No energy-detect call.** [`src/ed.rs`](src/ed.rs) runs ESP-IDF's
   sequence (STOP, `ED_SCAN_DURATION`, `ED_START`, wait for `ED_DONE`, read
   `ED_SCAN_CFG.ed_rss`) in a critical section.
   - **Driver idle first.** Before that, the driver is made idle on the
     channel by a CCA-refused PIB reload with the receiver off. That
     transmission goes through the driver, so an automatic ACK in progress
     completes first.
   - **Why.** A raw STOP under a running auto-ACK would leave the driver in
     its `TxAck` state for good. It leaves that state only on ACK_TX_DONE;
     transmissions are deferred and `start_receive` returns early.
   - **Afterwards.** The previous channel and receiver state are restored
     the same way.
   - **Refusal.** If the driver cannot be confirmed idle, `ed` reports an
     error and measures nothing.
   - **Missed frames.** The receiver is off during a measurement, so frames
     sent then are not received or acknowledged.
4. **The TX power table is the ESP32-C6's** (−15..20 dBm, index 3..15).
   ESP-IDF v6.1 takes the S31 table from the PHY library instead
   (`bt_bb_get_tx_pwr_table`). That table is −24..21 dBm in 3 dB steps, so
   the C6 mapping picks the same index from −15 to +18 dBm. It differs in
   two places:
   - it clamps requests below −15 dBm;
   - it reports index 15 as 20 dBm instead of 21.

   The single-frame −15 dBm reading below (only 6 dB under 0 dBm) was not
   confirmed with 5 frames per level (the local-driver lab, next PR).
5. **ACK wait.** The ACK-wait timeout is reported by the MAC (`RxAckTimeout`,
   abort reason 16) about 2.5 ms after the transmission started. The
   driver's 200 ms Timer0 fallback did not fire in these runs.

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
| `s` (lab default) | 107,696 B | 78,336 B | 2,436 B |
| 2 | 109,056 B (+1,360 B) | 80,726 B | 1,192 B |
| 3 | 109,280 B (+1,584 B) | 81,070 B | 1,184 B |

## Build and flash

```sh
cd tools/esp32s31-radio-lab
cargo build --release          # riscv32imafc-unknown-none-elf, build-std
espflash flash --chip esp32s31 target/riscv32imafc-unknown-none-elf/release/esp32s31-radio-lab
```

espflash ≥ 4.5.0 knows the S31. espflash 4.5.0's bundled S31 bootloader
is built for 32 KiB MMU pages. It logs `MMU page size mismatch,
configured: 0x8000, found: 0x10000` and still boots this image. espflash
4.7.0 builds it for 64 KiB pages (espflash #1093).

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
on a bench next to live Zigbee networks. Results from 2026-12-09:

| Check | Result |
|---|---|
| `selftest` | 35/35. TX with CCA on 11..26, ED 16 × 16 samples with no timeout, ACK-wait timeout after about 2.5 ms (abort reason 16), 0 PIB-reload escapes. |
| S31 TX → sniffer | 20/20 beacon requests at 0 dBm, FCS OK, received at −38/−39 dBm. One frame each at +20 dBm (−21 dBm) and −15 dBm (−45 dBm); single frames, not a power measurement. Neighbouring routers answered the beacon requests with beacons. |
| Sniffer TX → S31 (`receive`) | 50/50 frames, FCS identical to the sender's, at −41/−42 dBm, 49.6 ms apart as sent. |
| HW auto-ACK (`filter 1234 5678`) | 30/30 frames with AR acknowledged (sniffer `acked`, ACKs in the capture). The data-frame SFD to ACK SFD time had a median of 851 µs, which implies a turnaround of about 243 µs (from the sniffer's time stamps). |
| Frame filter, negative | 10/10 frames to another short address were not acknowledged and not received. Other PANs' broadcasts were dropped. |
| S31 ACK wait (`transmit ... ack`) | 10/10 `acked`. These were MAC data-request commands to the coordinator of a neighbouring network, which ignores them. |
| ED (`ed all 32`) | Noise floor −83..−88 dBm. Up to −40 dBm on channels with traffic. No timeout. |
| ED during auto-ACK traffic (`filter 1234 5678`, `ed 20 20` repeated) | 270 ED runs while the sniffer sent 100 frames with AR at 10 ms intervals. 84 were acknowledged; the 16 others arrived while the receiver was off for ED. Auto-ACK kept working, a later TX and an `ed all` worked, 0 PIB-reload escapes, no error. |
| PIB reloads on air | None: the 40 s capture held no sequence-0 beacon request. |

**Not covered:**
- RSSI compensation and calibration.
- TX power accuracy (the −15 dBm step above is suspect).
- SFD time stamps.
- Operation next to Wi-Fi or BLE (esp-radio has no 802.15.4 coexistence).
- Long-duration stability.
- The ESP32-S31's other cores and low-power modes.
