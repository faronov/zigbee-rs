**English** | [Русский](esp32.ru.md)

# ESP32-C6 / ESP32-H2 / ESP32-C5 / ESP32-S31

The ESP32-C5 joins later and differs in its HAL release train, board pins and
missing sleep/temperature paths; see [ESP32-C5](#esp32-c5). The ESP32-S31
follows the C5 pattern on a newer train; its always-on End Device, Router
and ZRHP NCP images are lab-tested; see [ESP32-S31](#esp32-s31-bring-up). Everything else on this page applies
to all chips unless it names one. To run the stack inside an ESP-IDF
application instead of on esp-hal, see
[ESP-IDF radio backend](#esp-idf-radio-backend-esp-idf-radio).

The ESP products share a board flash resource, product profile/storage/OTA
implementation, and the platform-independent sleepy-sensor lifecycle.

## Layering

```text
environmental OTA profile
        ↓
products/esp32-zigbee-devkit (identity, policy, partitions, OTA keys)
        ↓
esp-ota (staging, slot selection, trial boot and rollback)
        ↓
boards/esp32-zigbee-devkit (physical flash resource)
        ↓
esp-hal + esp-radio + EspRadioPhy
        ↓
zigbee-mac SoftMacCore (EspSoftMac)
```

The example root owns chip startup, radio resources and button/LED/temperature
adapters. The product supplies the shared interrupt-driven time driver and
single-future executor, button wake and optional retained PMU sleep.
`SensorApp` owns commissioning, parent polling, reporting, persistence
checkpoints, and OTA-first event routing.

Both targets use the Rust `esp-radio` IEEE 802.15.4 backend, with the existing
Espressif PHY binaries underneath; the Zigbee stack is not ESP-IDF/ZBOSS.
Local, version-pinned HAL/radio sources live in `vendor/`; their
`LOCAL-PATCHES.md` files record provenance and sleep changes.

The MAC is the shared `SoftMacCore` over `EspRadioPhy` (`EspSoftMac`):
scan, association, polling, CSMA-CA backoff and retries are the common
implementation. The radio supplies raw TX, hardware auto-ACK with frame-pending
control and a software Imm-Ack wait (`type Tx = AckWaitTx`; esp-radio has no
usable CCA/retry engine), and 10 dBm through
`RadioPhy::DEFAULT_TX_POWER_DBM`. Hardware evidence below that names an
image older than this migration predates it; the C5 and S31 results, the
NCP results and the later C6/H2 runs are on `SoftMacCore`.

### Device identity (EUI-64)

The IEEE address equals ESP-IDF `esp_read_mac(ESP_MAC_IEEE802154)`, the
value `esp-zigbee-sdk` uses: base-MAC OUI, the two eFuse `MAC_EXT` bytes,
then the base-MAC NIC (`zigbee_mac::esp_identity`). With base MAC
`A0:B1:C2:D3:E4:F5` (illustrative) and `MAC_EXT` `ff:fe` a coordinator shows
`a0:b1:c2:ff:fe:d3:e4:f5`. `MAC_EXT` is copied verbatim like ESP-IDF does;
a part with the field unprogrammed (the C6 lab board reads `00:00`) shows
`a0:b1:c2:00:00:d3:e4:f5`. The U/L bit is not changed. The stack stores
the address in over-the-air order (least-significant octet first).

Images before `esp-ieee-order` byte-reversed this address and flipped the
U/L bit (ZHA showed `f5:e4:d3:fe:ff:c2:b1:a2` for the example above). After the update every ESP
binary, including the default SED, compares the persisted EUI-64 with the
eFuse one before the node starts. On a mismatch it clears the network
state, keeps the outgoing frame-counter reservations, and joins as a new
device. Remove the old entry from the coordinator and re-pair.

Lab evidence (ESP32-C6 v0.0, `MAC_EXT`
`00:00`): the old, byte-reversed ZHA entry was removed, and the
fixed default SED, flashed into `ota_0` over its retained journal, joined
with the eFuse-order EUI-64 (OUI, `00:00`, NIC). The ZHA interview and reporting
setup completed, and after a reset the node resumed under the same EUI-64
without clearing its state. The ESP32-H2 images share the code path but have
not been re-paired on hardware.

## Node roles

Each example crate has one bin per role, following the
[role template](../advanced/soft-mac-porting.md#role-template-one-example-crate-per-board):

| bin | feature | app | MAC | model |
|---|---|---|---|---|
| `esp32c6-sensor` / `esp32h2-sensor` | `sed` (default) | `sensor-sed-app` | `EspSoftMac` (`EndDevice`) | `ESP32-{C6,H2}-Sensor` |
| `esp32c6-ed` / `esp32h2-ed` | `ed` | `AlwaysOnEndDeviceApp` | `EspSoftMac` (`EndDevice`) | `ESP32-{C6,H2}-ED` |
| `esp32c6-ed` | `ed-ota` | the same with [signed updates](#always-on-end-device-with-updates) | the same | the same |
| `esp32c6-router` / `esp32h2-router` | `router` | `ParentRouterApp` | `EspRouterMac` = `SoftMacCore<EspRadioPhy, Parent<8, 8, 0>>` | `ESP32-{C6,H2}-Router` |

```bash
cargo +nightly-2026-08-01 build --release --locked -Z build-std=core,alloc \
  --no-default-features --features ed --bin esp32c6-ed
cargo +nightly-2026-08-01 build --release --locked -Z build-std=core,alloc \
  --no-default-features --features router --bin esp32c6-router
```

The ED and router images expose only Basic and Identify (the DevKit has no
fitted sensor besides the on-chip temperature, which stays with the SED
image). They have no OTA client, except the ESP32-C6 End Device built with
`ed-ota`. The product enables their modules through
its `roles` feature; the SED-only modules (policy, wake, OTA) sit behind
`sed`, so the existing SED images do not change.

### Always-on End Device with updates

`examples/esp32c6-sensor` built with `--no-default-features --features ed-ota`
takes updates over Zigbee, and only signed ones. It is also the example for a
product outside this repository: its OTA code is in `src/ed_ota.rs`, the writer
and the OTA client in `products/esp32-zigbee-devkit/src/profile.rs`.

| when | what the image does |
|---|---|
| at the start, before the network state is opened | `check_boot`: an image that was started before and never confirmed goes back to the previous one |
| first boot of a new image | on trial, until the OTA server answers a query or 15 minutes have passed ([rules](../advanced/ota.md#always-on-end-devices-and-routers)) |
| panic, CPU exception or a start that cannot go on, during the trial | restarts the chip, and the boot check brings the previous image back. Outside the trial it stops, as without `ed-ota` |
| main loop stands still for two minutes during the trial | the watchdog restarts the chip, with the same result. It is off after the confirmation |
| a new image is downloaded and verified | saves the network state and restarts. A product decides here whether now is a good moment |
| another partition table on the chip | stops at the start with the reason on the console |

**What does not bring the previous image back:** an image that hangs before its
own boot check, and, with the bootloader of espflash, one that crashes there.
[Another bootloader](../advanced/ota-own-product.md#5-the-first-installation-over-usb)
covers the crash; it has to be there from the first installation. Try a new
image on a board within reach first.

```bash
tools/create-esp32-ota.py 0x25000200 --chip esp32c6 --variant end-device \
  --toolchain nightly-2026-08-01 --sign-key KEY.pem
```

The key must be one the running image trusts
(`products/esp32-zigbee-devkit/boot/app-verify.conf`). To use your own, set
`ESP32_DEVKIT_OTA_KEY_XY` to its public half for both builds. The first image
goes onto the chip over USB, with the same variable:

```bash
cargo +nightly-2026-08-01 run --release --locked -Z build-std=core,alloc \
  --no-default-features --features ed-ota --bin esp32c6-ed
```

A device that ZHA already knows from an image without OTA has to be paired
again: ZHA reads the cluster list only then. The updates have their own image
type, `0x00E1`, so a sensor is never offered this image or the other way
round.

Tried on an ESP32-C6 with 4 MB, with zigpy's OTA server (the one in ZHA) and a
CC2652P coordinator:

| tried | result |
|---|---|
| update of 481 KB | 11 minutes. The device answered reads and Identify all the time, was back 0.2 s after the restart with the same address, and confirmed the image 5 s later |
| image that panics 3 s after its start | the previous image ran again 3 s later |
| image that hangs 3 s after its start | restarted by the watchdog after two minutes, previous image back |
| image whose product check stays `false` | previous image back after 15 minutes |
| file signed with another key | downloaded and refused, `otadata` unchanged |
| reset in the middle of a download | the running image stays, the next attempt starts from the beginning |
| reset during the trial | previous image back |

Not tried: Home Assistant itself, and a real power cut (a reset stood in for
it).

**Status LED (`status-led`, mains roles only).** All three boards (C6
DevKitC-1, H2 DevKitM-1, Waveshare H2-Zero) fit a WS2812-class RGB LED with
DIN on GPIO8; a plain GPIO level cannot light it. The router image
(`--no-default-features --features router`) always enables `status-led`;
the ED takes it on request (`--features ed,status-led`). Such an image
drives the LED from RMT channel 0:

- `router_app::StatusIndicator` (shared, host tested) maps the
  `RouterStatus` lifecycle, the NIB permit-join flag and OTA events to an
  indication: error > identify > OTA > permit join > joined > searching >
  booting. Joined is shown for `joined_hold_ms`, then the LED goes dark.
- The product (`esp32_zigbee_devkit_product::status_led`) owns the palette:
  dim white booting, amber 1 Hz searching, green for 30 s after joining,
  blue 0.5 Hz permit join, magenta 2 Hz identify, cyan OTA flash, red
  error; no channel above 24/255.
- The board (`esp32_zigbee_devkit::status_led`) owns GPIO8 and the RMT
  backend: 16 MHz RMT ticks, 0.31/0.88 µs bit halves, a 300 µs latch, one
  25-symbol frame that fits a single channel memory block. A frame is
  written only when the colour changes (about 330 µs busy wait, interrupts
  enabled).
- The colour byte order, the bit encoding and the ns-to-tick timing come
  from the platform-neutral `zigbee-ws2812` crate in
  [zigbee-rs-drivers](https://github.com/faronov/zigbee-rs-drivers)
  (`drivers/ws2812`, git dependency pinned to an exact rev, pulled in only
  by `status-led`). It also has an SPI byte-pattern encoder for future
  nRF52/EFR32/BL702 backends.
- The byte order is a board fact (`esp32_zigbee_devkit::BOARD`, fixed at
  build time): the Espressif devkits take GRB, the Waveshare ESP32-H2-Zero
  takes RGB. Build H2-Zero images with the `waveshare-h2-zero` feature,
  e.g. `--no-default-features --features router,waveshare-h2-zero`; a GRB
  image on the H2-Zero shows green as red. The lab-only
  `status-led-selftest` feature shows red, green and blue for 3 s each at
  start (logged), to check the order on a new board; it is never part of
  a shipped image. Both were confirmed on an H2-Zero (red, green, blue,
  joined green, identify magenta).

It is default-on only for the router (about 3.8 KB of app image, 32 B of
`.bss`). The ED keeps it opt-in, and sleepy images reject it at build time
and keep GPIO8 isolated; without it the ED logs status on the console only. The
router has no OTA client, so the OTA indication does not occur there yet.

**Frame Pending.** The radio auto-ACKs in hardware, and the core is too late
to influence that ACK, so the router keeps the core's `PENDING` capacity at
0. The `esp-parent` feature of `zigbee-mac` enables the local esp-radio patch
`ieee802154-ack-pending`: in the RX_DONE interrupt, before the ACK is sent,
a hook looks up the source of a MAC Data Request in the
`zigbee_mac::ack_pending` table (16 entries, short or extended addresses)
and sets the ACK's Frame Pending bit. The core fills the table through
`RadioPhy::set_ack_frame_pending`. A full table fails the request with
`PhyError::Hardware` instead of dropping a child silently. The hook also
logs each decision with the poll's source and sequence number
(`ack_pending::PollAckLog`, in reception order); when the PHY dequeues that
poll it marks it `acked_without_frame_pending` if its ACK carried FP = 0,
and the NWK then holds back a frame queued after that ACK for the next
poll. A poll whose decision the log no longer holds, or cannot tell from a
retransmission of it acknowledged the other way, is dropped like a poll the
receive queue dropped (the child polls again); so is a poll whose ACK had
already begun when the interrupt ran (a flash erase masks it), because that
ACK did not carry the hook's decision. Every delivered poll's decision is
therefore exact (`PollAckReport::Exact`, reported to a ZRHP host in
`EVT_CHILD_POLL`). The decision travels with the poll: the earlier per-child record
(16 entries, never evicted) stopped working once more sleepy children had
polled without data than it held.
`EspRadioPhy::parent_stats()` counts Data Requests, FP ACKs, raw
transmissions, TX errors, acknowledged transmissions and missing ACKs; the
router logs them every 60 s.

Every ESP image enables the local esp-radio patch
`ieee802154-tx-when-rx-full`. Upstream esp-radio refuses to transmit while
its receive queue is full, and nothing else drains that queue. On the C6 a
router relaying a broadcast burst then failed RREQ forwarding and link status
with `RouteError`. An always-on end device whose parent never acknowledged
its polls stopped being able to send any Beacon or Association Request.

A sleepy end device drops the frames its radio queued while it was idle.
esp-radio keeps the receiver on between operations, so between two polls the
SED's receive queue filled with broadcasts it was not receiving, and no room
was left for the answer to the next poll. `EspRadioPhy` therefore clears the
queue,
inside the critical section that esp-radio already takes, before each
acknowledged transmission and before suspend, but only while
`macRxOnWhenIdle` is false. Routers and always-on end devices keep every
frame.

The driver allocates its receive queue (32 frames) once and never exceeds it;
what a full queue drops is counted (`EspParentStats::rx_dropped`, NCP counter
`mac_rx_dropped`). The Imm-Ack a transmission waits for has a place of its
own in the driver, so neither a backlog nor a full queue hides it, and an ACK
received before the transmission does not confirm it. A beacon that completes
after a scan has moved on to the next channel is dropped, not attributed to
that channel.

All images
convert RSSI to the IEEE 0–255 LQI scale (`zigbee_mac::lqi`) for neighbour
and link-cost decisions. The radio's raw LQI byte (about 7–11) maps every
router to link cost 7, which made end-device rejoin parent selection reject
every beacon ("none suitable as parent").

**RSSI compensation (ESP32-H2).** The RSSI byte the radio writes over the
first FCS octet is not the received power on every ESP32-H2 part. ESP-IDF
v5.5.1 adds `IEEE802154_RSSI_COMPENSATION_VALUE` to it for every received
frame (`esp_ieee802154_dev.c` `ieee802154_rx_frame_info_update`); on the H2
that is `bt_bb_get_rssi_comp()` from `libbtbb`, 10 dB unless the PHY reports
chip version 5 (H2 v1.2: then 0), and 0 on the C6/C5. `EspRadioPhy` reads the same
library value once the radio is enabled and adds it before deriving RSSI and
LQI (`zigbee-mac/src/esp_rssi.rs`, `EspRadioPhy::rssi_compensation_db`; the
NCP logs it at boot as `[RADIO] RSSI compensation … dB`). Energy-detect
results get the same correction, as in ESP-IDF since v5.5.2; up to NCP 0.1.16
a scan on such a chip showed every channel 10 dB too quiet. Before this, every H2 image
reported received frames 10 dB too weak (LQI about 32 too low), which
looked like a poor radio although the RF path was normal; see the Thread BR
measurements below.

**Modem reset at the start.** Every image resets the modem once, before the
radio starts (`vendor/esp-radio/src/ieee802154/modem_reset.rs`). ESP-IDF does
this at each restart, esp-hal does not. Without it an ESP32-H2 that restarted
itself (after an update, a panic, a watchdog or a flash over USB) received
almost nothing below about -60 dBm until its next power cycle, and its energy
scans read about -40 dBm on every quiet channel. NCP 0.1.15 and older are
affected: unplug the device for a moment after an update.

**PHY temperature tracking.** ESP-IDF v5.5.1
(`components/esp_phy/src/phy_common.c`, `phy_init.c`) corrects the RF PLL
capacitor and the TX gain for the die temperature: `esp_phy_enable` starts
a periodic `esp_timer` (`CONFIG_ESP_PHY_PLL_TRACK_PERIOD_MS`, 1000 ms) whose
callback, in the `esp_timer` task and under the PHY access lock that
`esp_phy_enable`/`esp_phy_disable` hold, calls
`phy_param_track_tot(en_wifi, en_ble_154)` from `libphy`; every
`esp_phy_enable` also tracks at once when the last track is older than the
period, because a light-sleeping device releases the PHY before the timer
fires. With `en_ble_154` the library reads the PHY temperature sensor and
corrects the PLL capacitor (`bt_track_pll_cap`) and the TX gain
(`bt_track_tx_power`). The 802.15.4 driver (`esp_ieee802154_dev.c`) never
calls it and does not coordinate with it. esp-phy and esp-radio (0.17 and
0.18) never call it at all, so every image kept the PLL capacitor and TX
gain of its boot-time calibration however far the temperature moved.

`EspRadioPhy` now makes the same call, `phy_param_track_tot(false, true)`
(`zigbee-mac/src/esp_phy_track.rs` for the schedule, all images and roles):

- one period after the radio is enabled and then every 1 s, from its
  receive poll (`RadioPhy::receive`, between two 200 µs queue polls), and
  after a wake from retained light sleep when the last track is at least a
  period old (ESP-IDF's track on enable): a sleepy device tracks once per
  wake, before its poll;
- in task context, by the PHY owner: the same `&mut self` suspends and
  resumes the PHY, so a track never overlaps a PHY enable or disable (the
  job of ESP-IDF's PHY lock). Wi-Fi is never enabled in these images, so
  `en_wifi` is false;
- only while the radio is receiving with nothing in flight
  (`Ieee802154::can_transmit`: no transmission or automatic ACK, no frame
  being received, no pending interrupt work, no armed timed transmission).
  ESP-IDF's timer tracks whatever the radio is doing; here a busy radio
  defers the track to the next poll;
- with interrupts enabled: the library masks them itself around its
  register sequences (`enter_critical_phy`), as under ESP-IDF.

The cost is one comparison per receive poll and one library call per
second (per wake on a sleepy device). `zigbee_mac::esp::phy_track_stats()`
counts the calls and deferrals and keeps the last and longest call duration
and the largest delay past the due time; the NCP logs them 60 s after boot
and then every 10 minutes (`[RADIO] phy-track N deferred D last L us max M
us late-max T us`). `EspRadioPhy::with_phy_tracking(false)` turns tracking
off for lab A/B comparisons only. Host-tested (schedule, deferral, wake);
the H2/C6 NCP and H2/C6/C5 sensor images link and lint with it. The H2
Thread BR NCP grows by 1,260 B of flash (the library's tracking code and
the wrapper) and 56 B of RAM. **Not run on hardware yet**: the
call duration, and the effect on frequency offset and TX power, are open
hardware gates (see [Hardware validation](#phy-temperature-tracking-hardware-gate)).

**Persistence.** The role images write a role tag (ROUTER `0x5201`,
END_DEVICE `0x5202`) in the security journal. The SED image writes none, so
its journal records are unchanged. The router keeps its child and APS tables
in `zbnv` at `0x3F0000..0x3F4000`, below the security journal at
`0x3FE000`. After a ZHA leave, the router and ED rejoin when the BOOT button
is pressed or after 5 minutes. Remove the device from the network before
flashing the SED image back.

## Application parts and policy

Both images provide a concrete
`esp32_zigbee_devkit_product::ota_transport::OtaTransport` paired with an
`WithOta` profile.

| build selection (both chips) | fast wait | slow wait | slow parent poll |
|---|---|---|---|
| default | `Active` | `Active` | 30 s |
| `light-sleep` (experimental; H2 `--features light-sleep`, C6 `--no-default-features --features sed,light-sleep`) | `Active` | retained `Idle` | 5 s |

The SED images show no lifecycle status: the H2 sensor's active-low GPIO8
output cannot light the board's WS2812 (kept unchanged so the validated
image stays byte-identical), and the C6/C5 sensors light theirs for
Identify only (below); the `status-led` palette is for the mains roles.

**Identify on the C6/C5 sensors (`identify-led`, default).** The stack's
Identify cluster always runs (IdentifyTime countdown, Identify Query
response, Trigger Effect); the lifecycle keeps the radio on the fast poll
while it identifies and records each Identify command as
`DiagnosticEvent::Identify`. The default sensor images drive the board's
WS2812 (GPIO8 on the C6, GPIO27 on the C5) through RMT: magenta blinks while
the device identifies or shows a Trigger Effect (blink 1 s, breathe 15 s,
okay 2 s, channel change 8 s; Finish/Stop end it), dark otherwise. The C6
`light-sleep` image is built without it (`--no-default-features --features
sed,light-sleep`; its pads stay isolated, no RMT links, the pair is not
measured) and is byte-identical to the image before the LED.

`Active`/`Active` describes the radio/SoC policy, not a continuously spinning
CPU. The executor uses `WFI` while its root future is pending. SYSTIMER alarm 0
wakes expired Embassy timers and is rearmed for the next deadline; the
check-to-idle transition masks interrupts to avoid losing a wakeup. The HAL
monotonic counter is not reset at startup.

The default is **CPU idle only**, with radio RX enabled. Button and long-press
waits now use GPIO interrupts rather than a 10 ms polling timer.

The opt-in path stops a quiet MAC, disables the PHY and enters actual PMU
light sleep, retaining CPU state, RAM, flash power and digital/register
domains. GPIO9 uses digital low-level wake, not RTC EXT1. After wake, measured
LP-timer time corrects only the missing SYSTIMER ticks, overdue Embassy alarms
are serviced, and PHY/RX are restored before the application continues.
This is not reset-on-wake deep sleep, and it does not promise minimum-current
operation while so many domains remain retained.

Queued/raced RX, active TX/auto-ACK and pending interrupts veto suspension.
The application services that activity and checks the idle policy again.
Commissioning/TCLK, APS acknowledgements, queued protocol responses, rejoin,
interview/identify and active OTA keep short, radio-on waits. Sub-20 ms waits
remain active; a rejected PMU request is reported as rejection, not as sleep.
Pending UART transmission also vetoes entry. A native USB session observed
since boot keeps the device radio-on with an explicit warning: the existing
auto console does not own a sleep-safe USB suspend/restore protocol. For power
measurements, cold-boot from a power-only supply (or use the separate UART
console). Unplugging native USB without resetting is not enough; its console
selection latch is deliberately preserved.
Unexpected wake/restoration failures are fatal rather than silently falling
back to WFI. Five-second polling leaves margin under a typical parent queue
lifetime, but still needs verification with the actual coordinator/parent.

**Hardware acceptance is pending:** timer/button and simultaneous wakes,
rejected sleep, repeated sleep/wake, parent loss/rejoin, downlink commands,
reports, OTA, long-press reset, and measured current/temperature on both chips.
No hardware was flashed by this change. Defaults and the web-flasher image
remain radio-on until qualification; do not infer battery suitability from
successful compilation.

The reported temperature is the on-chip sensor reading, not ambient
temperature. Real self-heating is possible. No guessed temperature offset is
applied. Both chips select ESP-IDF's default −10…80 °C TSENS range (DAC 15,
offset 0) before every sample, verify it by read-back, and subtract the
per-chip sign-magnitude `TEMP_CALIB` eFuse delta exactly as ESP-IDF v5.5
does (`products/esp32-zigbee-devkit/src/chip_temperature.rs`). Earlier C6
builds used esp-hal's hard-coded offset −1 without programming the DAC,
which over-reports by 27.88 °C when the DAC is in the default range. C6,
like H2, powers its temperature sensor only around samples. Accuracy against
a reference thermometer is still a hardware gate, separate from measuring the
effect of sleep.

OTA cluster events reach `OtaTransport` before generic application handling.
When the image is ready, `SensorApp` checkpoints Zigbee security state before
the product writer changes `otadata` and resets.

### ESP32-H2 thermometer SED (`thermometer`, `quiet`)

`esp32h2-thermometer` is a temperature-only Sleepy End Device for battery and
current measurements on boards whose status hardware it does not drive (the
Waveshare ESP32-H2-Zero; its WS2812 on GPIO8 stays dark and untouched).
Endpoint 1 carries Basic, Identify, Poll Control (0x0020) and
Temperature Measurement (0x0402) fed by the eFuse-calibrated die sensor.
Every policy value — identity, reporting defaults, poll/fast-poll periods,
sampling cadence, Poll Control limits, rejoin backoff, the Active-time
bound, the oscillator power-down and the USB pad policy — comes from
`examples/esp32h2-sensor/thermometer.toml` through `build.rs` (override per
build with `H2_THERMO_<KEY>` or `H2_THERMO_CONFIG`).

```bash
cd examples/esp32h2-sensor
cargo +nightly-2026-08-01 build --release --locked -Z build-std=core,alloc \
  --bin esp32h2-thermometer --features thermometer,light-sleep,quiet
```

- `quiet` sets `log` to `max_level_off`; the bin links no console.
- `reporting-persist` (enabled by `thermometer`) journals the coordinator's
  Configure Reporting in the product's two-sector `0x3F4000..0x3F6000`
  window (keyed by extended PAN ID, CRC + commit marker, alternating
  sectors) and restores it after a reset on the same network. About 4.5 KB
  of flash: journal scan/commit/erase ≈2.4 KB, snapshot capture/encode
  ≈0.6 KB, record parse ≈0.4 KB, the rest flash-window glue.
- Poll Control: periodic Check-in to the bound client, Check-in Response
  fast poll bounded by `fast_poll_timeout_max_ms`, Fast Poll Stop, and
  Set Long/Short Poll Interval range-checked against the profile. With
  `reporting-persist`, CheckInInterval, FastPollTimeout and the
  Long/Short Poll Interval a coordinator changed are journalled in the
  same snapshot (same window and extended-PAN binding) and restored after a
  reset only if they still fit the profile's limits.
- Keep-awake limits and the anomaly record: `thermometer.toml` sets
  `max_active_ms`, `max_ota_awake_ms`, `max_identify_awake_ms`,
  `max_fast_poll_ms`, the hourly `fast_poll_budget_ms`, the network
  activity window `activity_fast_ms` and `missed_report_grace_ms` (see the
  power guide).
  `anomaly-record` (enabled by `thermometer`) journals the record in the
  two-sector `0x3F6000..0x3F8000` window only when it changes (at most
  `anomaly_max_writes_per_boot` writes per boot) and serves it from a
  minimal Diagnostics (0x0B05) server on the endpoint, each attribute with
  its standard data type:
  `0x0000` (`NumberOfResets`, uint16) = total anomalies;
  `0x0001` (`PersistentMemoryWrites`, uint16) = summary: bits 0-7 last
  reason code, bits 8-15 reasons seen (bit `code - 1`);
  `0x0100` (`MacRxBcast`, uint32) = last cause word (below);
  `0x0101`/`0x0102` (`MacTxBcast`/`MacRxUcast`, uint32) = per-reason
  counts, one saturating byte per reason, reasons 1-4 / 5-8, LE.
  Reason codes: 1 pending work, 2 OTA, 3 Identify, 4 fast-poll windows,
  5 missed report, 6 parent-loss rejoin, 7 unplanned reset of the previous
  boot, 8 light sleep disabled. The standard IDs are reused with this
  meaning; `0x0000` reports on change only. Read them from ZHA
  (Manage Zigbee device → Clusters → Diagnostic → Read attribute).
- Cause word (reasons 7 and 8): bits 28-31 kind, 0-27 payload. Kind 1 wake
  error, payload = variant << 24 | detail (1 unsupported depth, 2 sleep not
  configured, 3 GPIO wake config, 4 HAL sleep error: 1 UnsupportedClock,
  2 UnsupportedConfiguration, 4 InvalidDuration, 5 InvalidCounter, and
  InvalidCalibration as 6 RTC slow-clock period 0, 7 RC_FAST calibration
  timeout, 8 RC_FAST result out of range (3 = unspecified calibration
  failure, written only by older firmware); 5 unexpected PMU wake cause, 6 repeated
  PMU rejection with the reject cause, 7 radio wake failure); kind 2 panic,
  payload = flash-code offset from `0x4200_0000` of the first return
  address on the stack (the panicking function's caller; 0 if none),
  resolve with `addr2line -f -e <elf> 0x4200_0000+offset` against the exact
  ELF; kind 3 profile failure; kind 5 security journal failure;
  kind 4 hardware reset without a software cause, payload = the raw ROM
  SoC reset reason (e.g. 0x0F brownout, 0x07-0x12 watchdogs). Software,
  USB and debugger resets (0x03, 0x05, 0x0C, 0x15, 0x16, 0x18 CPU0_JTAG)
  are planned and never produce kind 4; the code is read from the ROM, not
  through esp-hal's `SocResetReason`, which has no 0x18 variant.
- Sleep/reset resilience: before a software reset the cause is left in four
  words of RTC fast memory (`.rtc_fast.persistent`, survives resets, not
  power-on); the next boot notes it as reason 7 and logs one `[boot]` line
  in non-quiet builds. A failed light sleep is retried as an active wait;
  after `sleep_failure_limit` consecutive failures the boot stays awake and
  records reason 8 with the wake error. After `rapid_reset_limit` boots in a
  row shorter than `rapid_reset_window_ms`, the next boot keeps light sleep
  off and records reason 8 once (cause = carried reset cause).
- Light sleep stops XTAL and RC_FAST (`sleep_xtal_off`,
  `sleep_rc_fast_off`) and applies ESP-IDF's light-sleep analog settings.
  The H2 PMU sequence is the repository's own RAM-resident
  `esp32h2-sleep` crate (`esp32h2-sleep/README.md`), a port of
  ESP-IDF v5.5.1 that replaces the H2 entry of the vendor esp-hal backport
  (`vendor/esp-hal/LOCAL-PATCHES.md`; C6 still uses the backport). With
  `sleep_mode = "retained"` (default) CPU, top, modem and flash domains
  stay powered. `sleep_mode = "top_pd"` (`--features top-pd`,
  **experimental**) powers TOP, CPU and modem off and retains ~5.3 KiB of
  registers in RAM, aiming at the datasheet ~25 µA light-sleep floor; the
  BOOT button then wakes through EXT1. With TOP off the PMU leaves
  `dig_pad_slp_sel` clear and IO_MUX/GPIO lose power, so the isolated pads
  are also latched with the always-on `LP_AON_GPIO_HOLD0` pad hold (below).
  A TOP power-down also resets the USB Serial/JTAG (the host sees a
  detach and the start-of-frame latch behind the USB veto is cleared), and
  ~17 ms wakes are too short for the host to enumerate again. The
  thermometer therefore takes no PMU sleep during `usb_host_wait_ms` after
  boot (`SensorWake::with_usb_host_wait`); a host seen in that window keeps
  the device awake and reflashable for the power cycle, in either mode, and
  `top_pd` refuses `usb_host_wait_ms = 0` at build time. Images before this
  gate (e.g. `1b0a72c`, `c53ca91`, `a8f849b5`) can lose that race and then
  drop off USB even with a host attached; they are recovered through ROM
  download mode (BOOT + plug), where hwlab `9c75594` or later attaches the
  SPI flash through the ROM first (before it, JEDEC read `ffffff`). The gate
  is hardware-proven on the H2-Zero (`90ef338`, image `d93a205e`): a plain
  replug without BOOT keeps a stable USB Serial/JTAG port, hwlab reads the
  chip, and the device rejoins.
  `tools/esp32h2-sleep-ram-check.py` checks in CI that the sleep/restore
  path never reaches flash.
- CPU clock: the ESP-IDF bootloader leaves the H2 CPU on FLASH_PLL
  (64 MHz from BBPLL, source 3). Earlier HAL code rejected that source, so
  every sleep failed with `UnsupportedClock` (cause `0x14000001`, reason 8)
  and the device drew a constant ~26 mA. The HAL now saves source and
  dividers, sleeps on XTAL and restores FLASH_PLL after recalibrating BBPLL,
  as IDF's `rtc_clk_cpu_freq_set_config` does. The code from the sleep
  request to the clock restore runs entirely from RAM/ROM.
- RC_FAST calibration: H2 ECO2+ (wafer v1.2 on the test board) measures
  RC_FAST through the REF_TICK /32 divider, which needs
  `PCR.ctrl_tick_conf.fosc_tick_num = 255` (IDF `REG_FOSC_TICK_NUM`). The
  reset value 7 made every sleep fail with `InvalidCalibration`; the HAL
  now sets it at init and before each RC_FAST calibration, and switches
  RC_FAST/RC32K back off afterwards when it had to enable them. XTAL32K and
  RC32K are no longer kept running (the slow clock is RC_SLOW).
- Boot self-test: `sleep_selftest = true` (non-`quiet` builds with
  `light-sleep`, e.g. `H2_THERMO_SLEEP_SELFTEST=true cargo build --release
  --bin esp32h2-thermometer --features thermometer,light-sleep`) runs
  `sleep_selftest_count` timer-only light sleeps of `sleep_selftest_ms`
  through the production backend before the radio starts, even with USB
  attached, and logs chip revision, `ctrl_tick_conf`, the slow period and
  per sleep OK/cause word, the RTC-measured duration and the wake cause.

- Poll-response window: `poll_response_wait_ms` (default 32, range
  10..=1000) bounds how long a data poll listens after an ACK with Frame
  Pending. 32 ms covers 802.15.4 macMaxFrameTotalWaitTime (1986 symbols,
  31.8 ms); the ESP backend default stays 250 ms for association. A frame
  the parent sends later stays queued there and is fetched by the next poll;
  pending APS/ZDO work keeps the 250 ms fast poll. On the WSTK capture of
  `573f44f` each report spent ~250 ms in RX after an empty FP=1 ACK
  (~6 mC of the ~8.2 mC report event); `014d77b` (32 ms window) still held
  the CPU awake for the 250 ms until the poll that fetches the report's APS
  ACK. Since then a wait for APS ACKs only light-sleeps at the fast-poll
  depth (`fast_poll_light_sleep`), keeping the 250 ms cadence and the
  fetching poll; ZDO responses, key exchanges, rejoins and fragmented
  transfers still wait awake.
- OTA: an active session (query, download, verify, activation wait) holds
  the fast poll awake, bounded by `max_ota_awake_ms`. A NO_IMAGE_AVAILABLE
  or failed Query Next Image Response, or the runtime's 120 s response
  timeout, ends the session and the slow poll resumes at once; the former
  fixed 120 s `OTA_KEEP_AWAKE_MS` tail (~213 mC on the `014d77b` capture,
  triggered by ZHA's Image Notify) is gone. Device_annce retries are
  `announce_retry_ms`/`announce_retries` in `thermometer.toml`.
- Sleep-floor lab: `esp32h2-floor-lab` (`--no-default-features --features
  floor-lab`, `floor_lab.toml`) starts no radio. With a USB host it dumps
  the PMU sleep, pad, USB and clock registers before and after one light
  sleep; without a host it disables the USB pad and cycles light sleep
  (LED DIN untouched, isolated, driven low) and an LP-timer deep sleep, so a
  power trace separates board quiescent current from chip sleep
  configuration. Light and deep sleep go through `esp32h2-sleep`
  (`light_mode = "retained"` or, with `--features floor-lab,top-pd`,
  `"top_pd"`); deep sleep is timer wake only. Production images do not
  link deep sleep. The measurements below used the earlier esp-hal
  backport path. On the H2-Zero (WSTK AEM, 3.3 V) the lab measured light sleep
  1.10 mA (= the production floor), 0.97 mA with GPIO8 isolated, 1.18 mA
  with GPIO8 driven low and 0.73 mA in deep sleep.
- **Known board limit (Waveshare ESP32-H2-Zero):** ~0.73 mA flows even in
  deep sleep, so it is board quiescent current, not chip configuration. The
  WS2812 sits on the unswitched 3V3 rail and the LDO may be back-fed from
  VMCU; the two cannot be told apart without rework, and no rework is
  planned (the parts are too small). Battery estimates for this board must
  include it. Firmware work on the light-sleep configuration is measured as
  **B − D** (lab phase B, light sleep with GPIO8 isolated, minus phase D,
  deep sleep), which cancels the board current: ≈240 µA at `22674da`
  against ~80 µA expected from the datasheet light/deep difference.
- Sleep pad isolation: `sleep_isolate_gpio_mask` (bit n = GPIOn) lists the
  pads the thermometer does not use. Once at boot they are switched to
  GPIO function, output/input/pulls disabled in both the active and the
  sleep pad configuration, and `SLP_SEL` set, like ESP-IDF's
  `esp_sleep_config_gpio_isolate()` + `esp_sleep_enable_gpio_switch()` but
  limited to an explicit mask. The default `0x02407DFF` covers GPIO0-8,
  10-14, 22 and 25 on the H2-Zero (GPIO8 = WS2812 DIN, isolated like lab
  phase B). The build refuses GPIO9 (BOOT/Poll Control button), the flash
  pads GPIO15-20 and USB GPIO26/27 (also checked in
  `products/esp32-zigbee-devkit::pad_isolation`), and UART0 GPIO23/24
  unless `quiet`. A driver that claims a pad later reconfigures it. After
  isolating, the same pads are latched with the per-pad hold
  (`LP_AON_GPIO_HOLD0`, ESP-IDF `gpio_ll_hold_en`), the only pad state that
  survives TOP power-down; without it the `top_pd` floor on the H2-Zero was
  1.00-1.02 mA instead of the retained 0.80 mA (`1b0a72c`, WSTK AEM), with
  it 0.895 mA (`90ef338`), still above retained (status below). The
  hold survives every reset except power-on, so an image that drives one of
  these pads must release its hold bit first (`esp-hal` does not).
- HP_SLEEP PMU parity with ESP-IDF v5.5.1: the H2 init writes the
  `PMU_HP_SLEEP_*_CONFIG_DEFAULT` values IDF sets once and its sleep path
  never rewrites (HP APB clock gates closed, the dedicated sleep memory and
  logic regulators off), and light sleep gates the HP function clocks
  (`icg_func = 0`, IDF `get_sleep_clock_icg_flags()`). The reset values
  kept both sleep regulators on and every clock gate open. The modem ICG
  code IDF leaves unconfigured on H2 is not written. Effect on B − D is a
  **hardware gate**.

Status: join, interview, temperature reporting, the anomaly record and
retained light sleep with XTAL/RC_FAST off are lab-tested on one H2 board
through the esp-hal backport path (WSTK AEM, `61b0f8a`: polls every
29.75 s at ~557 µC, a 0.802 mA sleep floor and ~823 µA average; 0.73 mA of
it is the H2-Zero board limit above). The retained mode through
`esp32h2-sleep` (`3aa3ffa`, quiet image `694fb656`, WSTK AEM, 1 h from a
VMCU power cycle) matches it: the restored-state fast window ends ~103 s
after power-on, then polls every ~29.8 s at a median ~511 µC above the
floor, reports ~1.6-1.9 mC, a 0.80 mA floor (0.801-0.805 mA in four quiet
windows across the hour, peaks ≤0.99 mA) and ~824 µA average after the
fast window (~848 µA over the whole hour including it). Diagnostics read
`0x0000` = 5 and `0x0001` = `0xE008` before and after, so no keep-awake
limit fired. `top_pd` (`1b0a72c`) is lab-tested
on the WSTK AEM for 1 h: no boot loop, every 29.8 s poll answered after
TOP/modem power-down, reports delivered, polls ~514 µC and reports ~2.0 mC
(as retained), but a 1.023 mA floor and ~1,057 µA average because the pad
isolation was not held. With the pad hold and the USB gate (`90ef338`,
image `d93a205e`, WSTK AEM, 1 h) `top_pd` again ran without a boot loop,
kept a regular 29.76 s poll with retained-size pulses, delivered reports (ZHA's 900 s maximum) and
answered Diagnostics reads (`0x0000` = 5 and `0x0001` = `0xE008` before
and after, so no keep-awake limit fired), with polls at a median ~524 µC
above the floor and reports ~1.7-2.0 mC, but a 0.895 mA floor (stable
over the hour, against 0.802 mA retained) and ~929 µA average. On this
board `top_pd` therefore costs ~93 µA more floor than retained: its chip
excess above the 0.73 mA board limit is ~165 µA against ~72 µA retained,
and its quiet windows peak at ~1.4 mA against ≤0.95 mA retained (not
yet characterised). Retained stays the default;
`top_pd` remains experimental until that excess is explained. A
tens-of-uA floor needs a different board; on the H2-Zero the target is
B − D near 80 µA. Reporting persistence across a power cycle and Poll
Control check-in remain **hardware gates**.

## Product-owned flash layout

The checked 4 MiB table is:

```text
0x000000..0x008000  second-stage bootloader
0x008000..0x008C00  partition table
0x009000..0x00B000  redundant otadata sectors
0x010000..0x200000  ota_0
0x200000..0x3F0000  ota_1
0x3F0000..0x400000  zbnv
0x3F0000..0x3F2000  router child table within zbnv (router image only)
0x3F2000..0x3F4000  router APS table within zbnv (router image only)
0x3F4000..0x3F6000  reporting journal within zbnv (reporting-persist)
0x3F6000..0x3F8000  anomaly journal within zbnv (anomaly-record)
0x3FE000..0x400000  security journal within zbnv
```

The board crate exposes raw physical flash. The product checks the table,
bounds writes, selects the inactive slot, owns `otadata`, and constructs the
security journal.

If the on-device table is missing or incompatible, or the running application
cannot be identified safely, startup fails explicitly.
These OTA-capable images always advertise the OTA client cluster and do not
pretend an unsafe staging path exists.

The writer:

- identifies the executing slot from the live flash MMU translation, not the
  preferred `otadata` entry, which can remain stale after bootloader fallback;
- stages only in the other slot and rejects missing or changed running-image
  evidence;
- erases staging sectors lazily;
- pads the final 4-byte write with `0xFF`;
- validates segment count, lengths, load ranges, mapping alignment, descriptor,
  chip/revision compatibility, entry address, XOR checksum, exact image length,
  and appended SHA-256;
- rechecks staged flash before activation;
- writes one redundant `otadata` entry in the `ESP_OTA_IMG_NEW` state for
  activation, and refuses to stage while the running image is unconfirmed,
  because the other slot is then the rollback target.

### Pending verification and rollback

The espflash-bundled ESP-IDF bootloader is built without
`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`. It still honours the entry states
and sequence numbers, so rollback is application-driven
(`esp_ota::{check_boot, confirm_boot, roll_back}` and
the `ota_boot` policy):

1. Before persistence opens, `ota_boot::begin()` checks `otadata`. The first
   boot of a `NEW` image programs a boot-attempt mark into the entry's unused
   `seq_label` bytes, which only clears bits and needs no erase.
2. A fresh join, a secured rejoin, or an inbound decrypted ZCL frame confirms
   the image: its entry is rewritten as `VALID`.
3. A silent resume has no radio exchange. It confirms only after the image has
   run for 15 minutes without a failed rejoin, commissioning or wake.
4. A boot that finds its own mark without confirmation (crash, watchdog or
   power loss), the 15-minute deadline without evidence, a reached
   secure-rejoin limit (before the application wipes network state), or a
   security-store failure selects the previous slot. A `VALID` entry with a
   higher sequence is written to the spare sector first, then the abandoned
   entry is marked `ABORTED`, and the chip resets.
5. If the bootloader itself fell back from an invalid new image, the running
   slot is recorded as `VALID`.

Confirmation erases and rewrites the active sector. A power loss inside that
window boots the previous image. Any deliberate reset before confirmation also
rolls back.

`esp_ota::signed_writer()` and `unsigned_writer()` return an initialization
error if the flash implementation cannot supply running-slot and
image-compatibility evidence, or if the partition table is another one.
The standard sensor profile propagates this error instead of guessing a slot.

These checks cover unsigned plaintext image structure and integrity, not
secure-boot signatures, anti-rollback (version downgrade) policy, or program
correctness. The
offline size checker and OTA packager share the same Python structural
validator; on-device revision compatibility is checked by the writer rather
than guessed by offline tooling.

## Build and flash

Use the fixed `nightly-2026-08-01` and `espflash 4.5.0`:

```bash
cd examples/esp32c6-sensor
cargo +nightly-2026-08-01 build --release --locked -Z build-std=core,alloc

cd ../esp32h2-sensor
cargo +nightly-2026-08-01 build --release --locked -Z build-std=core,alloc
```

To build the retained-sleep variant, add `--features light-sleep` in the H2
example; in the C6 example use `--no-default-features --features
sed,light-sleep` (the default Identify LED is not combined with it;
`create-esp32-ota.py` does this itself). This feature does not change partitions, OTA identity
or network persistence. CI links both opt-in images and runs the real-image
OTA corpus separately from the default images. Size reports measure the
artifacts without enforcing artificial regression budgets; physical OTA-slot
and other layout checks remain mandatory.

Lab C6 sensor and router images can restrict steering to one channel with
`ZIGBEE_LAB_CHANNEL=<channel> cargo +nightly-2026-08-01 build …`. Then a factory-new
bench sensor cannot join another network that is open for joining on an
earlier channel. A value outside 11–26 fails the build. Without the variable
the image scans all 2.4 GHz channels, as before.

`--no-default-features --features combo-light` builds a lab GP Combo light
on the C6 router: an HA On/Off Light endpoint on the WS2812 and a GP sink
with the Translation Table, provisioned only remotely (GP Pairing
Configuration; there is no BOOT commissioning window). It is the lab sink
for remote GP provisioning through the ZRHP NCP and never a shipped image
(see the Green Power design, 6.12).

Documentation can be published after its core/code checks pass even when a
required firmware job fails a build, physical limit, or other check. In that
case the site includes no prebuilt ESP binaries, its firmware manifest has no
builds, and one-click installation is
disabled with a link to the failing CI run. The existing ESP32-C6, ESP32-H2 and
BL702 jobs must all succeed before prebuilt ESP firmware is published.
Exceeding a former regression budget no longer fails those jobs; binaries and
one-click installation can become available when all remaining checks pass.
The flasher's custom-file mode remains an explicit user-supplied operation,
not a qualification of that file or automatic flashing.

The configured runner installs the product partition table, writes `ota_0`,
and clears `otadata`:

```bash
cargo +nightly-2026-08-01 run --release --locked -Z build-std=core,alloc
```

Back up commissioned state before the first partition-table migration.

Local integrated snapshot (2026-09-10), not remote CI or hardware results:

| image | application | former regression budget | merged flash | Zigbee OTA v1 | static `.data + .bss` |
|---|---:|---:|---:|---:|---:|
| ESP32-C6 default | 381,056 | 368,640 | 446,592 | 381,122 | 53,796 |
| ESP32-C6 `light-sleep` | 392,080 | 368,640 | 457,616 | 392,146 | 53,992 |
| ESP32-H2 default | 365,920 | 356,352 | 431,456 | 365,986 | 53,448 |
| ESP32-H2 `light-sleep` | 376,640 | 356,352 | 442,176 | 376,706 | 53,696 |

Each physical OTA slot is 2,031,616 B.
The RAM totals include `.data.wifi` (80 B on C6 and 84 B on H2), but exclude
RAM-resident code. Linked default/light stack regions are 390,696/390,504 B
for C6 and 201,312/200,640 B for H2, not measured high-water marks.
The applications passed structural/layout and host flash-mock staging,
verification, and activation checks. The hardware results below are earlier
path evidence, not exact-image reruns.
All four snapshots exceeded their then-enforced regression budgets:
default/light C6 by 12,416/23,440 B and H2 by 9,568/20,288 B. Those historical
failures remain recorded, but the former budgets are no longer build blockers.
The physical slot and other image/layout checks remain mandatory.
These sizes include the combined idle, OTA, reporting, and runtime changes;
their differences from earlier snapshots are not isolated per-fix costs.

## OTA packaging

From the selected example:

```bash
tools/create-ota.py 2 --toolchain nightly-2026-08-01
```

For the retained-sleep variant, use a separate output directory and explicitly
pass its feature again; a previous feature-selected build does not select the
OTA build's features:

```bash
tools/create-ota.py 2 target/ota-light-sleep \
  --toolchain nightly-2026-08-01 --features light-sleep
```

The tool builds the locked application with `ESP32_OTA_VERSION=2`, creates the Zigbee
OTA container, and updates a `zigpy_local` index. C6 and H2 use distinct image
types, so a server cannot offer one chip's image to the other.
Default and retained-sleep variants share the same chip-specific OTA identity:
do not publish both variants with the same version to one server index.
`--elf` packages an already selected image without rebuilding and cannot be
combined with `--features`.

Ordinary product host tests leave the artifact-dependent tests ignored.
Each CI firmware build explicitly enables them with `--include-ignored`,
using its freshly generated application and the shared Python/Rust validation
corpus alongside size reporting and physical image/layout checks. These
exercise flash mocks, not the physical device.

## ESP32-C5

Target: ESP32-C5-DevKitC-1 (v1.2 pinout), ESP32-C5 revision v1.0 (ECO2),
`riscv32imac-unknown-none-elf`. Example crate: `examples/esp32c5-sensor`
with the same bins and role features as the C6 (`esp32c5-sensor` /
`esp32c5-ed` / `esp32c5-router`, models `ESP32-C5-{Sensor,ED,Router}`,
OTA image type `0x0003`, image chip ID `0x0017`).

### Release train

The first esp-rs releases with ESP32-C5 IEEE 802.15.4 support are
esp-radio 0.18.0 (PR #5070) with esp-hal 1.1, esp-phy 0.2 and
`esp-wifi-sys-esp32c5` 0.2.0 (PHY/BTBB/coex libraries). The C6/H2 images
stay on esp-hal 1.0.0 / esp-radio 0.17.0; each example's lockfile selects
one train:

| | C6 / H2 | C5 |
|---|---|---|
| esp-hal | 1.0.0 (`vendor/esp-hal`, retained-sleep patches) | 1.1.2 (crates.io, unmodified) |
| esp-radio | 0.17.0 (`vendor/esp-radio`) | 0.18.0 (`vendor/esp-radio-0.18`) |
| esp-storage / esp-alloc / esp-sync | 0.7 / 0.9 / 0.1 | 0.9 / 0.10 / 0.2 |
| esp-bootloader-esp-idf / esp-println / esp-backtrace | 0.4 / 0.12 / 0.14 | 0.5 / 0.17 / 0.19 |

`zigbee-mac`, the board and the product accept both trains through version
ranges; the C5 example enables the `esp32c5` chip features of the shared
esp-* crates itself, because the 1.0 train has no such feature. The C6/H2
images do not change (see [image sizes](#esp32-c5-and-the-c6h2-images)).

The C5's 802.15.4 driver is **not** upstream 0.18's rewrite: it is the
C6/H2 driver with every local patch (TX preemption, interrupt-started
triggered TX, Frame Pending hook, TxAck-abort fix, FCF offsets, retained
suspend, …) ported to 0.18's internals; `tools/check-esp-radio-sync.sh`
(CI) keeps the two in step. See `vendor/esp-radio-0.18/LOCAL-PATCHES.md`.

### Flash layout

Every C5/C6/H2 image starts `.text` 0x20 bytes into its own 64 KiB MMU
page, so `.rodata` and `.text` never share a page. With esp-hal's former
0x24-byte gap they did. When `.rodata` ends less than 0x24 bytes past a
page boundary, espflash pads it (an ESP-IDF bootloader workaround), the gap
is gone and `.text` is pushed to a different flash page: one virtual page
then needs two flash pages and the image validator rejects it
(`MappingAlignment: segment N conflicts on a shared MMU page`).

- C6/H2 (esp-hal 1.0.0, `vendor/esp-hal`): the 1.1.2 linker scripts'
  `.text_gap` (esp-hal #4847, #4865; LOCAL-PATCHES.md).
- C5 (esp-hal 1.1.2, which keeps the old gap for the C5):
  `examples/esp32c5-sensor/text-page.x`.
- S31 (esp-hal 1.2.3, which keeps the old gap for the S31):
  `examples/esp32s31-sensor/text-page.x`.

espflash fills the file gap with RAM segments and up to one page of zero
padding. An image grows by up to 64 KiB minus its RAM data, and only when
`.rodata` does not end within that much of a page boundary. CI runs
`tools/check-esp-image-layout.py` over every image (all app slots
valid, no shared page); `esp_release.py assemble` checks the NCP images.

The image tools (`esp_app_image.py`, the layout and size checks) and the
product's Rust validator (`esp_image::ChipMap`) also know the ESP32-S31's
map. Its values come from ESP-IDF v6.1.1:

| Property | ESP32-S31 value |
|---|---|
| Chip ID | `0x0020` |
| Bootloader offset | `0x2000` |
| Flash window | `0x40000000` + 1024 MMU entries |
| SRAM | `0x2F000000..0x2F080000` |
| LP RAM | `0x2E000000..0x2E008000` |
| Rust target | `riscv32imafc` |

Without `text-page.x`, the S31 sensor image (esp-hal 1.2.3) fails the layout
check: `.rodata` (0x40000020+0x103D8) and `.text` share the MMU page at
0x40010000.

### Board

| resource | C5 DevKitC-1 | source |
|---|---|---|
| WS2812 status LED | GPIO27 (RMT channel 0, GRB) | Espressif user guide v1.2: "Addressable RGB LED, driven by GPIO27" |
| BOOT button | GPIO28 (active low, pull-up) | DevKitC-1 schematic v1.1: the BOOT key and the auto-program circuit drive IO28, the boot-mode strap |
| flash | on-module (8 MiB on the N8R8); the product uses the same 4 MiB layout | |
| second-stage bootloader | flash `0x2000` (ROM requirement) | ESP-IDF `CONFIG_BOOTLOADER_OFFSET_IN_FLASH` |

GPIO27 and GPIO28 are strapping pins; the images only drive GPIO27 after
boot (router, ED with `status-led`). The LED colour order is the WS2812B
GRB of the other Espressif devkits and has **not** been checked on the
board yet (`status-led-selftest` does that).

### What the C5 does not have yet

- **Retained light sleep:** the C6/H2 PMU sequences are chip ports; none
  exists for the C5. `light-sleep` is rejected at compile time, the sleepy
  image idles in WFI between polls. It is a functional SED, not a
  low-power one.
- **Die temperature:** esp-hal 1.1 has no C5 TSENS driver and the product's
  calibrated path is not ported, so `esp32c5-sensor` reports every
  temperature sample as failed (`NoTemperatureSource`) instead of an
  invented value.
- The OTA writer, running-image MMU check (C5: fixed 64 KiB pages, 512
  entries, VALID bit 10) and image validator (C5 RAM bounds) are host-tested
  only; no C5 OTA has run.

### ESP32-C5 and the C6/H2 images

The C6/H2 lockfiles are unchanged. Eight C6/H2 images (C6 sensor/ED/router,
H2 sensor/ED/router/combo-light/thermometer) were built with `--locked` from
`e07de1c` and from the C5 commit in the same directory (the crate hashes,
and with them the RISC-V link order and relaxation, depend on the path):
every application image has the same size, `.text`, `.data`, `.rwtext` and
`.trap` are byte-identical, and `.rodata` differs only in 11–16 panic-location
line numbers of edited source files. The thermometer image is byte-identical.

### ESP32-C5 hardware results

hwlab, ESP32-C5-DevKitC-1, C5 v1.0 (ROM `esp32c5-eco2-20250121`, XMC 8 MiB),
flashed over the built-in USB-JTAG (`espusbjtag`) after a full verified
flash backup; the original application can be restored from it.

| check | result | hwlab session |
|---|---|---|
| boot | the espflash 4.5.0 C5 bootloader at `0x2000` loaded the router from `ota_0` (`chip revision: v1.0`, `ota_seq=1`); the image printed its EUI-64 (eFuse `MAC_EXT` `ff:fe`) and opened a factory-new journal | `2026-11-18T181417Z-esp32c5-router-boot` |
| 802.15.4 TX/RX | network steering sent Beacon Requests and received the beacons of 14 routers of the lab ZHA network (LQI 31–175) and 3 of another lab network; every candidate was rejected only because permit-join was closed | same |
| join and interview | joined the ZHA network as a Router under an IKEA parent while permit join was open; ZHA shows `Zigbee-RS ESP32-C5-Router`, Router, Mains, endpoint 1 Range Extender (Basic, Identify), node descriptor complete. Secured NWK frames decrypt, so Transport-Key was received. No console capture was running during the join itself (the image joined on its own retry), so the association and key exchange are inferred from the outcome | ZHA device registry, read-only |
| router operation before the reset | `neighbours 19 children 0 routes 3`, `tx 848 tx-err 9 deferred 92 ack-tx 23 no-ack 10`; relayed NWK broadcasts and sent one GP Commissioning Notification as proxy | `2026-11-18T190024Z-esp32c5-router-join` (tail before the reset) |
| reset/resume | after a debug-module system reset: `persistence migration: JournalPresent`, `Resume: addr=… PAN=… ch=… parent=…`, `Router operation restored`, online without rejoin; ZHA `last_seen` advanced (21:02:03) with the same NWK address; 22 neighbours within 3 min | `2026-11-18T190024Z-esp32c5-router-join`, `2026-11-18T190533Z-esp32c5-router-after-resume2` |
| TxAck watchdog image (default-on `ieee802154-tx-ack-watchdog`, branch `esp-radio-ack-watchdog`) | `ota_0` reprogrammed over the joined state (after a full backup): `JournalPresent`, `Resume: addr=… PAN=… ch=… parent=…`, `Router operation restored`, no rejoin; over ~5 min 16 neighbours, `tx 62 tx-err 1 no-ack 0`, 67 frames from the router on air (all broadcasts). No unicast reached the router in the window, so the auto-ACK path itself — and a watchdog recovery — was not exercised | `2026-11-19T145709Z-esp32c5-router-ackwd-flash-resume` |

Not yet shown on the C5: a captured association/Transport-Key exchange,
children and Frame Pending (`data-req 0`), unicast relaying for another
node, GP TempMaster timing, the status LED colours, OTA and any power
measurement. Observation: repeated copies of one GPDF-tunnel broadcast
from a GPD alias are logged as `[NWK] Frame counter replay` and dropped
(not yet compared with the C6/H2 routers).

## ESP32-S31 (bring-up)

**Status: the always-on End Device and Router images are lab-tested on
hardware** against a zigbee-rs hub (ZRHP NCP coordinator). Join, security,
interview, secured commands, journal writes, resume after reset and leave
all passed. The status LED colour order is verified on the board (GRB).
The sleepy sensor, router children, Green Power, OTA and power are still
open (see
[open gates](#what-is-open-on-the-s31)).

Board: ESP32-S31-Function-CoreBoard-1 (ESP32-S31-WROOM-3 module; the lab
board is an ESP32-S31NRV16, revision v0.0, 16 MB flash, 16 MB embedded
PSRAM). Target `riscv32imafc-unknown-none-elf`. Example crate:
`examples/esp32s31-sensor` with the C5's bins and role features
(`esp32s31-sensor` / `esp32s31-ed` / `esp32s31-router`, models
`ESP32-S31-{Sensor,ED,Router}`, OTA image type `0x0004`, image chip ID
`0x0020`).

### Release train

| Item | ESP32-S31 |
|---|---|
| HAL release train | esp-hal 1.2.3 with esp-radio 1.0.0-beta.1 (`vendor/esp-radio-1.0`). This is the first train with S31 802.15.4 support, and esp-radio 1.0.0-beta.1 requires `esp-hal ~1.2.0`. |
| esp-storage / esp-alloc / esp-sync | 0.10 / 0.11 / 0.3 |
| esp-bootloader-esp-idf / esp-println / esp-backtrace | 0.6 / 0.18 / 0.20 |
| Flash tooling | espflash ≥ 4.5.0 (4.7.0 builds the bundled bootloader for 64 KiB MMU pages); esptool ≥ 5.2.0 |

As for the C5, `zigbee-mac`, the board and the product take the esp-* crates
as version ranges (esp-hal `<1.3`, esp-storage `<0.11`), and the S31 image
enables their `esp32s31` features itself. The C6/H2/C5 lockfiles are
unchanged and still build with `--locked`.

esp-storage 0.10 differs from 0.9 in ways that matter here:

- **Trait impls:** its `embedded-storage` trait impls are behind an opt-in
  `embedded-storage` feature that 0.7 and 0.9 lack. The S31 image enables it
  next to `esp32s31`.
- **Inherent `read`/`write`:** it adds inherent `read` and `write` methods,
  and its `write` erases and rewrites each whole 4 KiB sector. Method
  resolution prefers inherent methods, so the board calls the NOR methods
  by name (`read_nor`, `write_nor`, `erase`). A sector rewrite under a
  security-journal append would break its power-loss guarantee. The S31
  instance never leaves the board's `flash::shared` module, which exposes
  only NOR `read`/`write`/`erase`, so no code outside it can reach the
  inherent methods. CI enforces it: the S31 jobs lint every path crate as
  built for the S31 with `tools/clippy-esp32s31/clippy.toml`, which
  disallows `esp_storage::FlashStorage::{new, write, read}`. The one allowed
  `new` is in `flash::shared`.
- **Flash size:** it sizes every `FlashStorage` with a hardware RDID
  command when it is constructed, and documents that `new` may be called
  only once. On the S31 that RDID is valid only before the application's
  first ROM flash operation. On hardware it read `0x184046` (16 MiB) at
  start-up, but after the persistence migration's reads it returned other
  bytes, the capacity became 0, and every access failed with `OutOfBounds`
  (the journal reported `Hardware`). The board therefore builds one
  instance at the first `RawFlash::new`, checks its capacity against the
  fitted 16 MiB (`FLASH_SIZE`), and shares it between all views. A view that
  finds it in use gets an error, never a second instance. The C6, H2 and C5
  keep one instance per view.

Like 0.9, it takes the `FLASH` token. On a dual-core chip its default
multi-core strategy is `Error`: a write or erase while core 1 runs fails
with `OtherCoreRunning` rather than racing core 1's instruction fetches.
esp-hal parks and gates core 1 at start-up. These images never start it,
because of esp-hal issue #6573 (the second core faults during flash
operations), so everything runs on core 0.

esp-hal's S31 flash and sleep paths need `opt-level` 2 or 3 (esp-hal 1.3.0
release notes; 1.2.3 does not check it). The S31 image writes flash, so
`examples/esp32s31-sensor` builds esp-hal at `opt-level = 2` and every
other crate at `s`. Cost, measured on these images: sensor `.text`
+1,842 B, `.rodata` +240 B, `.rwtext` +120 B (application image +1,840 B);
router `.text` +1,684 B, `.rodata` +232 B, `.rwtext` −812 B (image
+1,680 B).

The 802.15.4 driver is the local C6/H2/C5 driver, ported to esp-radio 1.0
in `vendor/esp-radio-1.0`. `tools/check-esp-radio-sync.sh` checks it
against the C6/H2 driver, as for the C5. On the S31 it maps TX power with
the PHY library's table (`bt_bb_get_tx_pwr_table`), as ESP-IDF v6.1 does.
On this chip the table is −24..21 dBm in 3 dB steps.

### Flash layout and OTA

The product uses the C5's 4 MiB partition table unchanged (bootloader at
`0x2000`, the ROM's offset on both chips; `otadata`, `ota_0`, `ota_1`,
`zbnv` with the security journal in its last 8 KiB at `0x3FE000`). The
module's other 12 MiB stay unused: nothing S31-specific needs them, and one
table keeps the size, OTA and layout checks common. The merged image is
made with `--flash-size 4mb`, as on the other chips.

- Running image: `running_image::detect` reads the flash MMU entry of its
  own code from SPI0 (`SPI_MEM_C`) — page size from
  `MMU_POWER_CTRL.MMU_PAGE_SIZE` (code 0/1/2/3 = 256/128/64/32 KiB), 1024
  entries from `0x4000_0000`, page number in bits 0..10 (mask `0x7ff`),
  `FLASH_VALID` bit 12, `FLASH_SENSITIVE` bit 13 (encrypted flash is
  refused), bit 11 and bits 14.. reserved (refused). PSRAM has its own MMU
  (`SPI_MEM_S`), so a flash entry has no PSRAM bit. The decoder is
  host-tested, including the entry the lab's `esp32s31-mac-check` read on
  hardware (page code 2, raw `0x1001` for an image at `0x10000`).
- Flash encryption: `esp_hal::efuse::flash_encryption()` (esp-hal 1.2.3,
  `SPI_BOOT_CRYPT_CNT`); raw-flash OTA refuses encrypted flash.
- Image compatibility: `efuse::chip_revision().combined()` and
  `efuse::block_version()`, as on the C5.
- The Rust image validator and the Python preflight share the S31
  `ChipMap`. CI writes the shared corpus with the real S31 sensor image and
  runs the Rust differential test and the OTA writer's real-image test
  (stage and activate in both slots) on the host.

### Board

| resource | S31-Function-CoreBoard-1 | source |
|---|---|---|
| status LED | WS2812 (D7) on GPIO60 through a BSS138 level shifter to 5 V (RMT channel 0); colour order **GRB, verified on the board** | Espressif user guide: "Addressable RGB LED, driven by GPIO60"; schematic V1.0 |
| BOOT button | GPIO61 (active low, pull-up) | user guide, header J2: "BOOT, GPIO61" |
| console | USB Serial/JTAG (esp-println) | |
| flash | 16 MiB on the ESP32-S31-WROOM-3; the product uses the 4 MiB layout | user guide ordering information |
| second-stage bootloader | flash `0x2000` | ESP-IDF v6.1.1 `ESP_ROM_BOOTLOADER_OFFSET_FLASH` |
| USB host | USB 2.0 HS OTG Type-A (the module's HS PHY, `USB_DP`/`USB_DM`); VBUS through a TPS2051C 500 mA switch, EN pulled up to 5 V (no GPIO), FLG only to test point TP1. Present, not driven by zigbee-rs | user guide; schematic V1.0 |
| USB-to-UART | CP2102N (a CH9102X variant is noted) on UART0, TX GPIO58 / RX GPIO59, DTR/RTS auto-download | user guide header J2; schematic V1.0 |
| audio | ES8311 codec with the on-board microphone (I2C SDA GPIO51, SCL GPIO50; I2S MCLK GPIO52, SCLK GPIO53, ASDOUT GPIO54, LRCK GPIO55, DSDIN GPIO56), NS4150B 3 W class-D amplifier (`PA_CTRL` GPIO57), 1.25 mm speaker connector. Present, not driven | user guide; schematic V1.0 |
| Ethernet | YT8531 10/100/1000 PHY on RGMII, RJ45. Present, not driven by zigbee-rs (the zigbee-rs-hub S31 image uses it) | user guide |
| other | Reset button; header J2 with the free GPIOs; J5 jumper to measure the module's current | user guide |

The RMT default clock on the S31 is the 80 MHz PLL, so the 16 MHz LED tick
of the other boards is exact. The schematic fits a WS2812. Its colour byte
order was checked on the lab board on 2026-12-10: GRB frames for red, green,
blue and white (sent through the ESP-IDF RMT driver from the S31 hub image)
showed exactly those colours. zigbee-rs's encoder sends the same GRB frame;
its own `status-led-selftest` run was not watched.

### What the S31 does not have yet

- **Retained light sleep:** none; `light-sleep` is rejected at compile
  time and the sleepy image idles in WFI between polls (a functional SED,
  not a low-power one). esp-hal 1.2 also replaced the GPIO wake API
  (`wakeup_enable` → `WakeupConfig`); the product's wake path skips the
  button wake arming on the S31, which no sleep can reach.
- **Die temperature:** esp-hal 1.2.3 has no S31 TSENS driver, so
  `esp32s31-sensor` reports every sample as failed
  (`NoTemperatureSource`), as the C5 does.
- **Second core:** never started.

### Lab results (2026-12-10)

The coordinator was a zigbee-rs hub with a zigbee-rs ZRHP NCP (ESP32-H2).
For these runs only, a local edit limited the channel mask to the lab
network's channel.

| Image | Result |
|---|---|
| always-on End Device (`ed`) | **Join:** first attempt, unique TCLK, Verify-Key → Confirm-Key SUCCESS; the ED Timeout was accepted after security was up. **Interview:** complete (`ESP32-S31-ED`). **Commands:** Identify confirmed by the device, before and after a reset. **Journal:** records appended, earlier records unchanged byte for byte. **Reset:** resumed from the journal (same address, no association or key transport). **Leave:** Mgmt_Leave, then a factory reset that keeps the counter reservations. |
| Router (`router`) | **Role guard:** cleared the ED's network state (`role changed`). **Join and security:** as for the ED; the router started. **Interview:** complete (`ESP32-S31-Router`). **Routing:** route discovery to the coordinator; a Mgmt_Lqi read of its neighbour table by the hub. **Commands:** Identify confirmed before and after a reset. **Reset:** resumed with router operation restored. **Leave:** works. **LED:** the RGB self-test ran (the colour order was verified separately, see Board). |

### What is open on the S31

Hardware gates still open:
- the sleepy sensor image;
- the router's children and Frame Pending (no child joined through the S31);
- Green Power;
- a real OTA upgrade with reboot into the new image and retained network
  state;
- long-duration stability, and operation next to Wi-Fi or BLE;
- any power measurement.

### ZRHP NCP (`s31-usj`)

`examples/esp32s31-ncp` is the C6 `c6-usj` NCP on the S31: ZRHP v1 over
USB-Serial-JTAG, coordinator and Trust Center with the GP combo, the same
`zigbee-mac` set (`esp-parent` with Frame Pending in the hardware auto-ACK,
`pan-coordinator`, `energy-detect`, `ncp-capacity`). It builds
`examples/esp32-ncp/src/main.rs` (binary `esp32-ncp`, version checked equal to
that package's) with its own lockfile on the S31 train, so the H2/C6 NCP
lockfile and images stay as they are. **Lab-tested on hardware**: host
session, network formation, a device join with the hub's interview and
commands, and resume after reset (below).

| item | S31 NCP |
|---|---|
| identity | model `ESP32-S31-NCP`, `SYS_NEGOTIATE.chip` 13, board `esp32-s31-function-coreboard-1` |
| transport | USB-Serial-JTAG only (`esp-serial-stream` feature `esp32s31`: esp-hal 1.2.3's driver under `esp_hal::usb`; the S31 `USB_DEVICE` registers have the C6's fields). No UART stream, no Thread BR board, no PTA (`PTA_COEX` is not claimed) |
| flash layout | the NCP's own 4 MB table (`esp32h2-ncp-4mb.csv`: `ota_0`/`ota_1` 1.875 MiB, `zbnv` 192 KiB at `0x3D0000`), as on the C6, in the first 4 MiB of the 16 MiB flash; bootloader at `0x2000`. Not the devkit product's table: an NCP never resumes a devkit image's `zbnv` |
| flash access | every journal window and the `FW_*` slot writer go through the board's shared `RawFlash` (NOR only); the product constructs no esp-storage instance on the S31 |
| fitted flash | `SYS_GET_INFO.flash_size` from the board's start-up RDID check (16 MiB), not a second RDID; a failed check reports 0 and every flash access fails |
| session cookie | esp-hal 1.2.3 has no S31 `TrngSource`: the NCP starts the TRNG with `zigbee_mac::esp::enable_s31_trng` (ESP-IDF `rng_ll_enable`) and takes a word once two in a row differ |
| TX power | −24…+21 dBm in 3 dB steps (the PHY table read on the lab board) |
| firmware update | **disabled** until an ESP-IDF 6.1 S31 bootloader with `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE` is built and proven (`products/esp32-zigbee-ncp/bootloader` has H2/C6 builds from IDF 5.5.1 only). Without it a signed image that crashed before its own boot check would boot-loop with no rollback. So the S31 build (`platform::FW_DISABLED` = `NoRollbackBootloader`) runs no `otadata` boot check, does not report the `FW_UPDATE` capability, and answers every `FW_*` with `UNSUPPORTED_COMMAND`. Install and recover the NCP over USB: espflash/esptool through the USB-Serial-JTAG port |
| opt-level | esp-hal at 2, the rest at `s` (as the sensor) |

CI job `Build ESP32 ZRHP NCP (s31-usj)` runs the `c6-usj` checks: build and
clippy, ota_0 fit, the layout check (`text-page.x`), no `esp_println`,
hardware AES only, and the stack gate (`tools/esp32-ncp-stack-gate.args`).

Lab results (2026-12-10), with `hubctl --serial` over the board's
USB-Serial-JTAG port:

| Gate | Result |
|---|---|
| Host session | ZRHP session up at once. `SYS_GET_INFO`: fw 0.1.9, chip 13, the board string, 16 MiB flash. The session cookie came from the TRNG (a different value after every reset). |
| Formation | Factory-new `zbnv` (erased): formed a network on an empty channel; the coordinator was at `0x0000` and the host owned the network. |
| Reset → resume | `SYS_RESET`: the NCP came back with the same PAN, EPID and channel from its own journal. The NWK and APS frame counters started above the previous reservation, so none was reused. |
| Firmware update | `FW_GET_SLOTS` → `UNSUPPORTED_COMMAND`, as designed. |
| Device join | An EFR32MG24 Router (EK2703A) joined through the S31 by association: `EVT_DEVICE_JOINED` (parent `0x0000`, capability `0x8E`, admitted), `EVT_DEVICE_AUTHORIZED` result 0 (network key used), then result 1 with link-key type 1: **unique TCLK verified**. |
| Hub over the NCP | `hubctl serve` (the hub application) imported the device from the NCP's tables and interviewed it (`EK2703A-Router`, interview complete). Identify was confirmed by the device. The topology scan read both neighbour tables: the S31 lists the Router as its child, the Router lists the S31 as its parent. |
| Reset with a device | `SYS_RESET`: the NCP resumed with the device in its tables. The frame counters started above the previous reservation, and Identify was again confirmed by the device. `devices/remove`: the Router left (Mgmt_Leave). |

Hardware gates still open for the NCP:
- end-device children through the S31 (Frame Pending, indirect delivery);
- flow control under load;
- long-run stability.

`FW_*` update and trial/rollback follow once the S31 rollback bootloader
exists.

### Already proven on hardware (lab tool)

Gate 2 (raw IEEE 802.15.4) passed on hardware with
[`tools/esp32s31-radio-lab`](https://github.com/faronov/zigbee-rs/tree/master/tools/esp32s31-radio-lab)
on the local driver:

- TX on channels 11–26;
- RX with a valid FCS;
- hardware auto-ACK behind the address filter;
- ACK wait;
- energy detection while the auto-ACK runs;
- TX power steps.

These checks ran against the nRF52840 radio lab. The lab's README lists the
results, and the problems of upstream esp-radio 1.0.0-beta.1's own driver
that led to using the local one.

`zigbee-mac`'s ESP backend has an `esp32s31` feature. Its chip register
access goes through the S31 PAC:

- **AES:** the S31 holds AES in a coupled reset with the digital-signature
  block. The backend releases `HP_SYS_CLKRST.CRYPTO_CTRL0` `CRYPTO_RST_EN`
  and `CRYPTO_DS_RST_EN` before the known-answer test, as ESP-IDF v6.1.1's
  `aes_ll.h` does.
- **EUI-64:** from `EFUSE.RD_MAC_SYS0/1`, as on the C5.
- **TX power range:** from the PHY library's table.
- **Entropy:** esp-hal 1.2.x reads the TRNG (`TRNG.CRC_SYNC_DATA`) but never
  enables it, and the second-stage bootloader stops it before the
  application. Every word was then the same, and `esp_entropy`'s start-up
  test refused all keys. The backend starts the TRNG with ESP-IDF v6.1.1's
  `rng_ll_enable()` sequence before that test. esp-hal 1.3 has its own S31
  TRNG driver.

The lab's `esp32s31-mac-check` binary checked these and the flash MMU entry
of the running code on hardware.

## ESP-IDF radio backend (`esp-idf-radio`)

**Validation: radio primitives lab-tested on an ESP32-S31** with
`tools/esp32s31-idf-radio-lab`:
- TX and RX against the nRF52840 radio lab;
- hardware auto-ACK behind the address filter;
- the per-poll Frame Pending the driver configures (the bit on the air not
  captured yet);
- the ACK wait, cross-checked by the sniffer;
- AES, the RNG and the EUI-64.

See the lab's README for the numbers. The Zigbee stack has not run on this
backend yet (H4), and flash erase while receiving is not measured yet.

`esp-idf-radio` is a platform crate for running the zigbee-rs stack *inside
an ESP-IDF (`std`) application* instead of on esp-hal: the hosted ESP32-S31
hub (zigbee-rs-hub's S31 image), where Wi-Fi, TLS and the web UI are ESP-IDF
and the Zigbee coordinator is zigbee-rs. It is the same split as everywhere
else, with ESP-IDF's C driver in place of esp-radio underneath:

```text
zigbee-rs stack (NWK / APS / ZDO / BDB / ZCL, zigbee-runtime)
        ↓
zigbee-mac SoftMacCore (IdfSoftMac / IdfParentMac)
        ↓
esp-idf-radio IdfRadioPhy (RadioPhy + PlatformServices + AES)
        ↓
ESP-IDF v6.1.1 C API: esp_ieee802154_*, esp_aes_*, esp_fill_random, esp_timer
```

| Concern | ESP-IDF API | Notes |
|---|---|---|
| TX | `esp_ieee802154_transmit(frame, cca = true)` | one CCA + TX; the radio waits for the Imm-Ack (auto-ACK RX) and the driver reports it, so `type Tx = AckWaitTx` with real CCA (the esp-hal backend has none) |
| RX | `rx_done` callback → 32-frame ring → `esp_ieee802154_receive_handle_done` | the driver keeps the receiver on (`rx_when_idle`) and auto-ACKs in hardware |
| Address filter | `set_panid`/`set_short_address`/`set_extended_address`, `set_promiscuous` | the EUI-64 in over-the-air order, as `IeeeAddress` stores it; promiscuous mode turns auto-ACK off |
| Frame Pending (parent) | `set_pending_mode(ENABLE)`, `add/clear_pending_addr`, `reset_pending_table` | mirror of zigbee-mac's `AckPendingTable` (64 sources); each Data Request is marked with the FP the driver configured for its ACK (`frame_info.pending`), which holds frames back; `POLL_ACK_REPORT = Unknown`, because the driver delivers a poll whose ACK it abandoned (TX-ACK timeout, coexistence break, `stop_tx_ack`) the same way |
| ED | `esp_ieee802154_energy_detect` + `ed_done` | windows of at most 65 535 symbols (16-bit register), highest reported, `lqi::ed_from_dbm` scale |
| Sleep | `esp_ieee802154_sleep` / `receive` | vetoed while `macRxOnWhenIdle` or promiscuous |
| AES | `esp_aes_setkey` + `esp_aes_crypt_ecb` | start-up KATs as the esp-hal backend (fail closed); the driver takes the AES lock per block (shared with mbedTLS/TLS), task context only |
| Entropy | `esp_fill_random` | through zigbee-mac's RNG health test (start-up + repetition count), refused after a failure |
| Time | `esp_timer_get_time`; optional `embassy-time` driver over an `esp_timer` one-shot (feature `time-driver`) | the PHY's deadlines are `embassy_time::Timer`s; radio events wake it through a second `esp_timer` (below); zigbee-runtime itself needs no embassy-time |
| Identity | `esp_read_mac(ESP_MAC_IEEE802154)` reversed | same EUI-64 as the esp-hal backend |

Not supported (explicit): timed transmission (`timed-tx`'s `transmit_at`
and GP triggered replies), software `send_ack`, acknowledged transmission
in promiscuous mode (reported as no ACK).

The crate is `no_std` and depends on no `esp-idf-*` crate: `src/sys.rs`
declares each function and type by hand, citing the ESP-IDF v6.1.1 header
and line it mirrors, so zigbee-rs CI never builds ESP-IDF. Host tests link
`#[no_mangle]` fakes of the same symbols (signatures checked at compile
time) that model the driver: callbacks after the call returns, synchronous
TX failure, abort by `receive`, buffer return, source-match table.

### Interrupt context, IRAM and PSRAM

The driver calls the callbacks from its 802.15.4 interrupt, and sometimes
synchronously inside its own calls under its spinlock. They do bounded work
only: copy the frame into the ring and return the driver buffer, or publish
a TX/ED result in an atomic. No logging, allocation, waker or lock. The radio
DMA reads the TX frame from a static buffer; a dropped transmit future
aborts the transmission (`esp_ieee802154_receive`) before the buffer can be
reused.

The async PHY methods do not poll. A method that waits (a received frame,
a TX result, an ED result) parks its future until its deadline, after
setting its event bit and checking once more. A callback that publishes an
event someone waits for clears the bit and starts the PHY's wake
`esp_timer` with a zero timeout (`esp_timer_start_once`: ISR-safe, in IRAM
with the default `CONFIG_ESP_TIMER_IN_IRAM`). That timer's callback runs in
the `esp_timer` task and wakes the future's waker there, never in the
interrupt (a waker may unpark a thread or take a lock). Two `SeqCst` fences
exclude a lost wake-up between the PHY's check and its arming. An idle
receiver costs one wake-up per receive deadline instead of one every
200 µs; `RadioStats::wakes` counts the event wake-ups and
`RadioStats::wake_errors` the ones that could not be started (the waiter
then resumes at its deadline). The esp-hal backend still polls.

Placement rules (checked in CI by `tools/check-idf-radio-iram.sh` on the
S31 target's object code):

- every callback is in its own `.iram1.zrs_idf_*` section (ESP-IDF's
  `IRAM_ATTR` input section);
- the ring, the TX/ED state and the TX frame are in `.dram1.zrs_idf_*`
  (`DRAM_ATTR`): internal RAM, never PSRAM or flash (about 4.2 KiB);
- the callbacks reference nothing but those statics,
  `esp_ieee802154_receive_handle_done` and `esp_timer_start_once`: no
  `memcpy`, no panic path.

ESP-IDF v6.1.1 allocates the 802.15.4 interrupt without
`ESP_INTR_FLAG_IRAM`, so it is held off while the flash cache is disabled
(flash erase/write), and `esp_ieee802154_receive_handle_done` itself is a
flash function. The IRAM placement removes cache-miss latency and keeps the
callbacks valid should ESP-IDF make the interrupt IRAM-safe. **Open (H4):**
measure what a flash erase costs the radio (frames, ACKs, Frame Pending
decisions while the interrupt is held off).

### sdkconfig the application must set

| Option | Value | Why |
|---|---|---|
| `CONFIG_IEEE802154_ENABLED` | `y` | the driver |
| `CONFIG_IEEE802154_PENDING_TABLE_SIZE` | `64` (≥ `ACK_PENDING_SOURCES`) | default 20: the 21st sleepy child with queued data fails as a transaction overflow |
| `CONFIG_IEEE802154_RX_BUFFER_SIZE` | default `20` | frames are copied out and returned in the callback |
| `CONFIG_IEEE802154_TIMING_OPTIMIZATION` | `y` (default) | TX/RX/stop paths of the driver in IRAM |
| `CONFIG_IEEE802154_MULTI_PAN_ENABLE` | `n` (default) | the PHY programs interface 0 |
| `CONFIG_IEEE802154_CCA_MODE` / `_CCA_THRESHOLD` | defaults (ED, -75 dBm) | the CCA before every transmission |
| `CONFIG_IEEE802154_SLEEP_ENABLE` | `n` | a coordinator keeps its receiver on |
| `CONFIG_MBEDTLS_HARDWARE_AES` | `y` (default) | `esp_aes_*` on the accelerator |
| `CONFIG_MBEDTLS_AES_HW_SMALL_DATA_LEN_OPTIM` | `y` (default) | single blocks in block mode, no DMA bounce buffers |
| `CONFIG_OPENTHREAD_ENABLED`, ESP Zigbee SDK | off | `IdfRadioPhy::new` must be the radio's only owner (callbacks register only while it is disabled) |

The hardware RNG gives true random numbers while the RF subsystem is on
(ESP-IDF Programming Guide, "Random Number Generation"); `IdfRadioPhy::new`
runs the health test after `esp_ieee802154_enable`.

### Hardware gates (open)

`tools/esp32s31-idf-radio-lab` runs `IdfRadioPhy` on the S31 inside an
ESP-IDF v6.1.1 application (the hub's setup) behind the radio-lab console
protocol, so the nRF52840 radio-lab workflow drives it; its README maps
each command to the gate it proves. It is built locally (ESP-IDF in CI
would need a cache of about 1.35 GB this repository does not have).

1. Raw TX/RX and Imm-Ack timing against the nRF52840 radio lab: CCA busy,
   ACK with and without Frame Pending, no-ACK, ACK sequence filtering.
2. Address filtering (PAN ID, short, EUI-64 byte order) and promiscuous
   scans.
3. ED results against a known interferer.
4. Parent role: a sleepy child polls, Frame Pending from the source-match
   table, per-poll marks.
5. AES KAT and secured traffic on the chip, concurrently with TLS.
6. Entropy health test with the RF on.
7. Flash erase/write while receiving (H4).
8. Long-duration coordinator stability next to Wi-Fi.

## Hardware validation

### ESP32-H2

An earlier 4 MiB ESP32-H2 revision 1.2 image demonstrated:

- migration to the security journal;
- secure reset/resume and reporting;
- complete v1→v2 ZHA OTA transfer;
- verification, activation, reboot into `ota_1`;
- retained IEEE address, PAN, parent, network credentials, and counters.

Fresh factory-reset commissioning and long-duration power behavior remain
separate gates. Pending verification and confirmation were exercised on
hardware only by the signed TEST-ONLY runs below and in the
[bootloader results](../advanced/bootloader.md#esp32-h2-signed-zha-ota-2026-11-10);
rollback is host-tested only. Neither current H2 variant above has hardware execution
evidence. Removing artificial size budgets does not close those hardware gates.

#### RF link figures on the Thread BR board (2026-11-27)

ESP32-H2-MINI-1 rev v0.1 (PCB antenna, no RF switch or FEM) running the
ZRHP NCP, coordinator of the lab hub's network, hub `tbr-hub` 0.4.0.
Reference: the hwlab nRF52840 dongle (zigbee-rs radio lab) at a fixed spot.
It transmitted a beacon (PAN `0xABCD`) at a set power while the hub ran an
active scan of its channel (the H2 reports the beacon's RSSI), and it
received the H2's Link Status and beacons (the H2 answered its Beacon
Requests). Nothing was moved between the runs.

| measurement | NCP 0.1.2 release | with RSSI compensation | sessions |
|---|---|---|---|
| H2-reported RSSI of the nRF beacon at −20 / −8 / 0 / +8 dBm | −75 / −63 / −57 / −48 dBm (LQI 79 / 117 / 137 / 165) | −65 / −53 / −47 / −38 dBm (LQI 111 / 149 / 168 / 197) | `2026-11-27T203145Z-h2rf-before-sweep`, `2026-11-27T205138Z-h2rf-after-sweep` |
| nRF RSSI of the H2 at 20 / 9 / 0 / −12 dBm (`network/set_tx_power`, index 15 / 11 / 8 / 4) | −32 / −41 / −49 / −60.5 dBm | 9 dBm: −41 dBm (TX path unchanged) | same |
| compensation applied | — | 10 dB: all four points moved by exactly +10 dB (the hub did not forward the NCP's boot log line) | same |

Both directions use the same antennas and path, so the difference of the
two received powers is the difference of the two transmit powers: −41 −
(−47) = 6 dB for the H2's nominal 9 dBm against the nRF's 0 dBm (3 dB
below nominal, inside the nRF52840's RSSI and output tolerances). The
receive response is linear (−20…+8 dBm in, slope 0.96) and the transmit
steps follow ESP-IDF's 3 dB table (the top step 20 → 9 dBm measured 9 dB).
The radio and antenna are normal; the 0.1.2 images under-reported every
received frame by 10 dB. NCP 0.1.2 and current master have the same RF
code apart from PTA arbitration. The fixed image (current master plus the
compensation) was programmed into `ota_0` in place through the S3 bridge
(`hub rom`, hwlab `esprom`; full H2 backup
first); the hub resumed its network with its device record.

These figures predate the PHY temperature tracking (they were taken at
room temperature on an image that never tracked). The H2's
`register_chipv7_phy` ignores the init-data and
calibration-data pointers (ESP-IDF passes `NULL, NULL, PHY_RF_CAL_FULL`;
esp-phy passes a buffer and the same full calibration), so there is no
calibration data to store on the H2.

#### PHY temperature tracking (hardware gate)

Open. What a run has to show, in increasing cost:

1. **Smoke and latency** (any H2/C6 NCP, 15 minutes): the
   `[RADIO] phy-track` line counts about one call per second of uptime,
   few deferrals and a late-max well under a second; `max` is the longest
   call, which is time the task cannot poll the radio (review anything
   above about 1 ms). The `[RADIO]` TX counters (`no-ack`, `tx-err`) and
   `DIAG_GET_COUNTERS` should not differ from a run of the previous image.
   On a sleepy H2/C6 device the hwlab power analyzer shows the extra awake
   time per wake.
2. **Warm-up A/B** (same board, same position, a fixed reference radio):
   one image as built and one with `with_phy_tracking(false)`, each from a
   cold start (unpowered for 30 minutes). Record for 30 minutes the RSSI and
   LQI the reference reports for the device's frames (TX power drift) and,
   with an SDR or a sniffer that reports it, the per-frame carrier frequency
   offset (IEEE 802.15.4 allows ±40 ppm, about ±98 kHz at 2.45 GHz).
3. **Temperature sweep** (heat gun or chamber on the device only, for
   example 0–60 °C, with a thermocouple on the module shield): the same
   quantities against temperature. With tracking, TX power and frequency
   offset should stay near their room-temperature values; without it they
   follow the temperature.

The quickest non-disruptive run is step 1 on a C6 DevKit with the `c6-usj`
NCP image (`cargo run -p zrhp-host -- --hwlab uart/<port> smoke --form`,
then the LOG endpoint). The Thread BR board's H2 is the lab hub's
coordinator; reflashing it interrupts that network, so it belongs to the
release regression run, after the C6 smoke.

### ESP32-C6

Earlier C6 hardware runs demonstrated commissioning/reporting and OTA transfer
to 18.3% before intentional cancellation. The former regression budgets are
not live build gates.

On 2026-11-13 a signed TEST-ONLY sensor (`light-sleep,signed-ota`) completed
a ZHA upgrade from 0.2.0 to 0.2.1 on one DevKit
([results](../advanced/bootloader.md#esp32-c6-signed-zha-ota-2026-11-13)):

- about 43 min download of a 419,640 B container; two parent-loss rejoins
  during the download kept its address and the staged data;
- verification, `otadata` switch, reboot into `ota_1`;
- `PendingVerify`, then `running image confirmed` after resuming without a
  rejoin;
- forward-only outgoing NWK frame counter.

An earlier attempt was aborted by zigpy when the parent was reflashed. A
second failed because downlink to the device was missing for about 15 min
after a parent change; that recovered without intervention, and the cause
was not established. Sleep current, power loss during staging or install,
and rollback remain open. Wrong-key and downgrade refusal were shown on the
H2 only.

Observations from the run, tracked separately:

- ZHA shows the IEEE address byte-reversed (see the IEEE address section
  above); the H2 shows the same pattern.
- Rejoin picks the shallowest parent and does not avoid the parent that
  just failed.
- A MAC `NoAck` to the parent is logged as `ZCL frame send failed:
  NoShortAddress`.

Role images on an ESP32-C6 DevKit (hwlab, ZHA coordinator, lab network):

| role | result | hwlab sessions |
|---|---|---|
| router | joined ZHA as a Router, interview complete, 14–15 neighbours with LQI, 4–5 routes; ran more than 16 minutes without a restart. A router on another platform routed through it. Counters at the end: 982 raw TX attempts, 90 refused by the radio or never completed (the core retried them as a busy channel), 47 acknowledged TX with 25 missing ACKs (mostly one neighbour that never acknowledges); 0 Data Requests, so the Frame Pending hook has not yet run on hardware | `2026-11-01T103101Z-esp32c6-router-v2`, `2026-11-01T104229Z-esp32c6-router-v2-run` |
| always-on ED | fresh join, Transport-Key, ED Timeout accepted, ZHA interview (`ESP32-C6-ED`, EndDevice); a system reset resumed from the journal without a rejoin | `2026-11-01T110710Z-esp32c6-ed-v3-join` |
| SED (light sleep) | fresh join and interview (`ESP32-C6-Sensor`, EndDevice); humidity/temperature reports and ZHA attribute reads through 5 s polls; no failed-poll rejoin in 18 minutes; a system reset resumed from the journal | `2026-11-01T113839Z-esp32c6-sed-ls-v4-join`, `2026-11-01T115656Z-esp32c6-sed-ls-v4-reset-resume` |

The router run used the image from before the receive-queue discard. That
change passes `false` on router and ED paths, and those images were rebuilt
and checked but not rerun on hardware.

The `0 Data Requests` above was not only a lack of children. Until the
`ieee802154-fcf-offsets` patch (see `vendor/esp-radio/LOCAL-PATCHES.md`),
the ACK-request bit was read from the wrong FCF octet. As a result, no
received frame took the auto-ACK path. The Frame Pending hook never ran, and
the receive path restarted RX during the hardware ACK turnaround.

ESP32-H2 router (4 MiB DevKit, joined to the lab ZHA network), with the
`ieee802154-fcf-offsets` patch:

| check | result | hwlab sessions |
|---|---|---|
| before the patch | a ZBT-1 (EFR32MG21) router picked the H2 as parent. Association succeeded, but the H2 never acknowledged the first Data Request (`Join failed: DeviceNotFound`); the H2 counted `data-req 0` | `2026-11-03T061048Z-h2assoc-repro2` |
| joins through the H2 | 3 of 3 fresh ZBT-1 joins associated on the first attempt via the H2. Each received Transport-Key on the first poll, then ZDO descriptors, Basic/Identify reads and TCLK Verify/Confirm-Key. The H2 counters reached `data-req 3 fp-acks 3` with `tx-err 0` | `2026-11-03T063725Z-h2assoc-fix-verify1`, `2026-11-03T064553Z-h2assoc-fix-verify2`, `2026-11-03T065319Z-h2assoc-fix-verify3` |
| Identify | a ZHA Identify (5 s) toggled `identifying` true→false | `2026-11-03T065319Z-h2assoc-fix-verify3` |
| reset/resume | after a SoC reset the H2 resumed with 15 neighbours and its child restored; the child stayed online without rejoining | `2026-11-03T070153Z-h2assoc-fix-resume`, `2026-11-03T070425Z-h2assoc-fix-resume2` |

ESP32-C6 sensor (SED, 30 s long poll) joining the ESP32-H2 ZRHP NCP on the
Thread BR board (the lab hub's network, 2026-11-19, branch
`sed-join-fixes`):

| check | result | hwlab sessions |
|---|---|---|
| halt after Confirm-Key (before) | from erased `zbnv`: the NCP stopped acknowledging for about 250 ms after Request-Key (Trust Center flash commit). Three unacknowledged polls armed the keepalive secure-rejoin retry; 5 s later, still inside the unique-TCLK window, it found the staged uncommissioned record and the sensor halted (`SecurityFailure(Corrupt)`, `app.rs:642`). Not a vendor assert | `2026-11-19T151258Z-c6-panic-repro-3-factory-new` |
| 7 factory-new joins (after) | every join committed, no halt. In 3 joins the NCP stall still armed the keepalive retry; each time a poll was acknowledged again and the retry was cancelled (`Parent answered again — keepalive secure rejoin cancelled`) | `2026-11-19T170413Z-sed-join-fixes-c6-joins`, `2026-11-19T171833Z-sed-join-fixes-c6-5-joins` |
| replies after an FP = 0 poll ACK | before the NWK fix the NCP sent replies queued after its auto-ACK (FP = 0) to a child that had switched off: the first Confirm-Key was lost in every join (2 Verify-Key, 2 `EVT_DEVICE_AUTHORIZED`), as were all 3 End Device Timeout Responses. After the fix, 5 of 6 joins had one Verify-Key, and every ED Timeout Request was answered at once. The remaining retransmission came during an NCP flash stall | same |
| Device_annce | no retry once the coordinator had sent Configure Reporting (before: initial + post-auth + 5 retries) | same |
| long-poll delivery | the Mgmt_Leave sent to the sensor in its 30 s long poll was acknowledged after 27.7 s in 5 of 5 cycles (before: `NO_ACK` after ~6 s). A ZCL Read Basic outside the fast-poll window was answered at the next poll | `2026-11-19T171833Z-sed-join-fixes-c6-5-joins` |

The NCP radio stopped acknowledging while it wrote flash. On ESP32 every ROM
flash call masks interrupts, the 802.15.4 driver's included. Branch
`ncp-radio-flash` (2026-11-19) moved that work out of the join. The
measurements come from the NCP's log of flash calls that masked
interrupts for 2 ms or more, the C6 console and the NCP `[RADIO]` counters.
The sniffer was in use by another session.

| image | result | hwlab sessions |
|---|---|---|
| before (master) | per join about eight 4 KiB Trust Center snapshot writes at 5.1 ms each, and a 32 KiB rollover erase inside the join: 8 × 26–37 ms back to back (≈ 240 ms). One of three joins had `Polls to parent failing` (retry cancelled) | `2026-11-19T184424Z-ncp-radio-flash-before-c6log` |
| pre-erase in quiet windows only | writes split into 256-byte pages (none ≥ 2 ms). Erases moved after the joins, but a join stores about ten snapshots: one of three still rolled over a second time with a back-to-back 32 KiB erase and a stuck automatic ACK | `2026-11-19T191008Z-ncp-radio-flash-after-c6log-2`, `2026-11-19T193122Z-ncp-radio-flash-after2-c6log-b` (first half) |
| urgent erases between frames (rejected) | when the current sector was a quarter used, one 4 KiB erase every 100 ms even during a join. A frame arriving during an erase left the driver in `TxAck` until the watchdog (18 recoveries in 6 joins). One join lost its Transport-Key (128 empty polls, join failed), others their first TCLK Transport-Key (5 s retry) | `2026-11-19T193122Z-ncp-radio-flash-after2-c6log-b` (second half), `2026-11-19T195505Z-ncp-radio-flash-urgent-c6log` |
| quiet-window pre-erase + compaction (kept) | 4 of 4 factory-new joins with no flash call of 2 ms or more from Association to the end of the interview, one Verify-Key each, no failed polls, no `TxAck` recovery. All erases (26–37 ms each, 250 ms apart) started 180–430 ms after the last frame | `2026-11-19T200603Z-ncp-radio-flash-compact-c6log` |

The C6's steady-state polling with the old image (extended-source fallback
after every empty poll) was measured on the same NCP: 10.4 Data Requests per
minute, 3.6 of them answered with frame pending (7 minutes, reporting 10–60 s,
`2026-11-19T202000Z-ncp-radio-flash-dr-old-c6`). The new image (one Data
Request per empty joined poll), with the same reporting configuration
(10–60 s), made 6.6 Data Requests per minute, 3.6 of them answered with
frame pending (5 minutes, `2026-11-19T215526Z-ncp-br-flow-dr-new-c6`).
Empty polls fell from 6.8 to 3.0 per minute.
The same run showed recovery: while the NCP was unreachable (bridge
reflash), the sensor's polls failed and it fell back to secure rejoins
(extended-source fallback on). After the NCP came back, a reset sensor
rejoined at once and kept reporting.

Restored sleepy child after an NCP restart (branch
`ncp-poll-estimate-restore`, 2026-11-20). In 4 rounds: a factory-new C6
joined, settled into its 30 s long poll, and the NCP was reset (`h2 reset`,
`NWK_INIT`). The host then sent a Read Basic and a Mgmt_Leave. Both were
delivered at the child's next poll, 15–16 s and 12–13 s after the request,
one copy each, with no poll failures
(`2026-11-20T082149Z-ncp-poll-seed-restart-rounds-2`).
A control round on the master image also passed: an APS retry happened to
land in the poll. The earlier NO_ACK after 38 s needs a poll phase that
misses all four 8 s copies, and these rounds could not force that. The
host tests are the discriminating evidence.

Network-activity fast poll (2026-11-28, `df05d3c0`, the activity windows
of `SensorPolicy::activity_fast_ms`, see the power guide). The ESP32-C6
light-sleep sensor (5 s long poll, OTA version 3) is a sleepy child
of the EFR32MG24 ZRHP NCP on the SONOFF Dongle Max (hub 0.4.1). Each image went into `ota_0` only (network state
kept, verified esprom backups first), the sensor was reset and resumed
silently, and the hub reinterviewed it 150 s later (8 requests; its
configure step was unchanged and skipped):

| image | hub: reinterview → done | first request delivered after | first request → last answer (air) | 30 s after the last answer | sniffer sessions |
|---|---|---|---|---|---|
| `65e7f8ed` (before) | 20.19 s | 4.62 s | 15.44 s (gaps 0.27, 0.01, 0.03, 5.03, 0.03, 5.03, 5.04 s) | 6 polls (5 s) | `2026-11-28T114044Z-sniffer-capture` |
| `df05d3c0` (after) | 6.30 s | 4.99 s | 1.17 s (gaps 0.03–0.28 s) | 120 polls (4.0/s), then 5 s again | `2026-11-28T114814Z-sniffer-capture` |
| `df05d3c0` (after) | 4.17 s | 2.88 s | 1.17 s (gaps 0.03–0.27 s) | 120 polls (4.0/s), then 5 s again | `2026-11-28T115418Z-sniffer-capture` |

The current was not measured (no meter for this board; the USB console
vetoes light sleep). The radio-on estimate is in the power guide. The
sensor stays on `df05d3c0`, joined.

Open hardware gates:

- The C6 router uses the same patch but has not been rerun on hardware.
- No sleepy child has polled an ESP router for a long run, so Frame Pending
  delivery of queued indirect data is still unproven on hardware.
- No packet sniffer has confirmed the turnaround timing of individual ACKs.
- Light sleep is vetoed while the native USB Serial/JTAG session is
  attached. Sleep power needs a cold boot from a power-only supply.
- Light-sleep current in normal operation has not been measured. An H2
  SED that had lost end-to-end delivery through its parent was measured
  stuck in `Active` at ~26.4 mA (WSTK AEM); the shared recovery changes
  (bounded Active time, staged rejoin with slept backoff) target that
  defect and still need an AEM rerun.
- The H2 ED and sensor role images are build-, layout- and symbol-checked
  only.
