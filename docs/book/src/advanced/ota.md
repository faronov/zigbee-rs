**English** | [Русский](ota.ru.md)

# OTA Updates

OTA is split into independently owned concerns:

```text
Zigbee OTA cluster transport and retry policy   zigbee-runtime
image identity/version/profile composition      product
staging storage and verification                product FirmwareWriter
bootloader activation                           product
security/persistence checkpoint                 shared application/runtime
physical flash or bootloader connection         board/HAL
```

The board never chooses image identity, partitions, or upgrade policy.

## OTA-first sensor routing

`SensorApp` gives every stack event to the selected `OtaLifecycle` before
generic application matching:

```rust,ignore
match ota.handle_event(&mut node, event).await {
    OtaEventOutcome::NotHandled => { /* generic event match */ }
    OtaEventOutcome::Handled { activation_pending } => { /* ... */ }
    OtaEventOutcome::Unexpected => { /* diagnose invalid pairing */ }
}
```

The OTA implementation reports `activation_pending`; it must not reset from
`handle_event` or `service`. The shared application:

1. checkpoints network keys and security counters;
2. calls `OtaLifecycle::activate`.

This keeps a reset-causing bootloader transition behind the durable security
checkpoint.

OTA has no timed keep-awake window. The fast poll (with the CPU awake) is
held exactly while `OtaLifecycle::is_active` reports a session: query sent,
download, verification or activation wait. The session itself is bounded by
`RecoveryPolicy::max_ota_awake_ms` (abort plus anomaly reason 2) and by the
runtime's response timeout. A Query Next Image Response with
NO_IMAGE_AVAILABLE or any other non-success status, an Image Notify declined
by QueryJitter, a response timeout, a failure or an abort ends the session,
and the device returns to its slow poll on the next service iteration. An
OTA event never opens, extends or shortens the generic commissioning or
interview window, and neither the frames of a session nor the notify that
starts one open a network-activity window (`SensorPolicy::activity_fast_ms`,
see the power guide), so no fast-poll tail follows the session and a long
download does not use up the hourly fast-poll budget. Periodic OTA service
uses the same checkpoint/activation path.
If reading or writing the security checkpoint fails, the application records
the persistence fault and stops before invoking activation.

The shared sensor host regressions cover both event-driven and service-driven
activation, failed checkpoint reads and counter-reservation writes, recovery
with non-reused counters, an Image Notify answered with NO_IMAGE_AVAILABLE
(no fast-poll tail), and OTA events that leave the interview window intact. These use a real `ZigbeeNode` with `MockMac` and an
instrumented store; they do not qualify a physical flash writer or bootloader.

## Always-on End Devices and routers

`router-app` (feature `ota`) has `RouterOta`, an object of the composition
root and not a part of the application type. `main` calls it after every step:

```rust,ignore
let events = app.step().await?;
if ota.after_step(app.node_mut(), &events).await == OtaStep::RestartReady
    && product_may_restart_now()
{
    let prepared = app.prepare_restart().await?;
    let error = ota.restart(app.node_mut(), prepared); // returns only on failure
}
```

- **Queries.** `RouterOtaPolicy::coordinator`: the first query 5 minutes after
  joining plus up to 10 minutes, then daily. The extra delay is derived from
  the IEEE address, because mains-powered devices start together after a power
  failure. If the server misses the query, a matching Image Notify from
  that server can trigger one retry within the original timeout.
- **Download.** The same client as on the sensors. The application goes on
  with its work: every block is one application step.
- **Restart.** A verified image waits until no joining is open and the stack
  has no transaction for a child or a peer, at most `max_quiet_wait_secs`
  (one hour). Before that limit, a busy step can return `Active` again
  after `RestartReady`. Keep calling `after_step` and call `restart` only
  when ready. A new Image Notify does not disturb the waiting image.
- **State.** `prepare_restart` saves the child table, the APS tables and the
  security state. `restart` takes its result, so an image cannot be activated
  without it. It refuses while a factory reset is pending.

After an update the bootloader starts the new image on trial, and any reset
before the confirmation brings the previous one back. A product whose boot
check reports a trial calls `ota.begin_trial(ImageTrial::WINDOW_MS)` once and
acts on the verdict after every step:

```rust,ignore
match ota.trial_verdict(product_works()) {
    TrialVerdict::Wait => {}
    TrialVerdict::Confirm => {
        ota.confirm_image(app.node_mut()); // on a flash error: again later
    }
    TrialVerdict::RollBack => product::roll_back_and_reset(),
}
```

| what happens | verdict |
|---|---|
| the OTA server answers a query of this device, with any status; a Default Response to any of its frames; a completed rejoin | confirm at once: sending, receiving, keys and routes work |
| frames of the network are heard, but nobody answers | confirm after 15 minutes: an image that cannot transmit hears them too |
| nothing is heard, or the network is lost and not found again | roll back after 15 minutes |
| `product_works` is `false` | never confirm; roll back after 15 minutes |

The device sends the query itself, 5 seconds after the start and then every
minute until something proves the image. Until the confirmation nothing is
staged, because the free slot may hold the previous image: an offer is
declined, and the server has to make it again. Keep
`RouterPolicy::secure_rejoin_failure_limit` at 0 on such products: with a
limit the new image would erase the network state before the previous image
returns. An image that hangs is not covered: the product needs a watchdog
during the trial. A panic has to restart the chip, not stop it.

Host-tested as an End Device and as a parent router over the mock MAC; on
hardware only as an End Device. The first image with it is the [ESP32-C6 always-on End
Device](../platform-guides/esp32.md#always-on-end-device-with-updates).

## Profile pairing

`NoOta` implements `OtaLifecycle` only for `NonOtaProfile`. A profile owner
must explicitly declare that its component does not advertise the OTA client.
An OTA-decorated profile therefore cannot accidentally compile with `NoOta`.

ESP OTA images use `WithOta<BaseProfile, FirmwareWriter>`, so cluster `0x0019`
is part of the compile-time endpoint descriptor. A missing or incompatible
checked partition table is an explicit startup failure; it cannot turn an
OTA image into a differently described non-OTA device.

## Shared runtime pieces

| API | responsibility |
|---|---|
| `OtaManager` | Zigbee OTA client state machine and image-header policy |
| `OtaSession` | server lock, request/retry bookkeeping, APS delivery, session cleanup |
| `ImageOtaClient` (`ota_client`) | query schedule, Image Notify, offer gating, activation and reset, confirmation; for every device role, knows nothing about sleep |
| `ImageTrial` (`image_trial`) | when an image on trial is confirmed or rolled back; shared by `RouterOta` and the ESP32 sensors, which classify their own evidence |
| `OtaLifecycle` | application-facing event/service/activation contract |
| `FirmwareWriter` | erase, write, verify, activate, abort, and slot bounds |

The product writer owns format validation beyond the Zigbee header, staging
geometry, boot selection, and reset.

## Lost blocks and interrupted downloads

`OtaManager` re-sends the outstanding Image Block Request until a response
arrives or the 120 s response timeout expires. The first retry is after 2 s,
the interval grows by 1 s per retry, and it is capped at 5 s, so a server that
aborts after 30 s without progress (zigpy) sees several retries first. Late or
mismatched blocks never consume the retry copy. A server that sets a
MinimumBlockPeriod gets no two block requests closer than that, and finds the
period in each of them.

A response timeout, a server ABORT or the end of the session by the application
(`max_ota_awake_ms`) during a download that has already staged data suspends
the session instead of discarding it: the writer is not aborted, and the server
is not sent an Upgrade End. A download that takes longer than
`max_ota_awake_ms` so goes on with the next query. When the next Query Next Image
response offers the same manufacturer code, image type, file version and size,
the download continues at the saved offset without erasing the slot. Any other
offer, an explicit abort, or a verification failure discards the staged data
and starts again at offset 0. One BL702 hardware run resumed after a ZHA
server abort at offset 12,720 (commit `8aeee49`); the other products have
host tests only.

### Resume after a reset

The suspended state lives in RAM. A writer that reports a non-zero
`FirmwareWriter::checkpoint_interval` also keeps progress across a reset or
power cut:

- `OtaManager` calls `FirmwareWriter::checkpoint` with the offer identity
  and the staged length each time the staged payload crosses a multiple of
  the interval. It never records per block, and not for the block that
  completes the payload.
- `OtaManager::new` asks the writer for its record
  (`FirmwareWriter::resume`). A record for this client's manufacturer code and
  image type restores a suspended download. The next offer of the same file
  version and size continues at the offset the writer reports, which may be
  earlier than the last checkpoint. Any other offer erases the slot as usual.
- The default trait methods keep no progress and compile away, so products
  without a resumable writer are unchanged; a reset restarts at offset 0.

`mcuboot-image::SlotWriter::with_resume_checkpoints` (overwrite mode only)
keeps the records at the start of the secondary slot's trailer sector: one
32-byte header (identity and CRC-32) and append-only 8-byte entries
(`staged`, `!staged`). A torn entry fails its complement and is skipped.
The writer resumes at the last entry rounded down to an erase sector and
erases that sector again before writing it. The loader reads only the
request magic at the end of that sector and erases the whole sector after an
install or a dropped request; `erase_slot` and `abort` erase it too. The
records therefore cost no erase of their own, never touch the NV journal,
and disappear with the download they describe. The final signature check
still covers the whole image.

| product | interval | status |
|---|---|---|
| BL702 XT-ZB1 | 8 KiB (`OTA_RESUME_CHECKPOINT_BYTES`, about 30 entries per image) | hardware-proven through ZHA (2026-11-09/10): reset at 30 % resumed at 90174, a second reset at 98366, and a 10 s USB power cut resumed at 57406 |
| ESP32-C6/H2, EFR32MG1 | none (writer defaults) | a reset restarts the download |

On hardware the resumed download needs the install started again: the reset
interrupts zigpy's `update.install`, so press install again within the 120 s
fast-poll window after the boot. The boot log shows
`[OTA] Resumable download <version> at offset <n>`, and the first offer of
the same file continues with `[OTA] Resuming download at offset <n>`.

## A server that postpones the upgrade

An Upgrade End Response with upgrade time `0xFFFFFFFF` means "wait for my
signal". The device then waits for a second Upgrade End Response, which may be
for all manufacturers, image types and versions (`0xFFFF`, `0xFFFF`,
`0xFFFFFFFF`, ZCL r8 §11.13.9.6). It repeats its Upgrade End Request every hour
in case the signal was lost. A server that does not answer it within the
response timeout ends the session, and the device can query again.

## Reaching a sleepy device

ZHA (zigpy) serves an image only while `update.install` is running. That
call starts with a unicast Image Notify and fails immediately if the notify
gets no APS acknowledgement. Outside an install, zigpy answers a device's own
Query Next Image with NO_IMAGE_AVAILABLE, so periodic queries cannot start
an update. A sleepy device is therefore reachable for OTA only when:

- its slow poll fetches the queued notify before the parent drops it
  (`SensorPolicy::slow_poll_within_parent_hold`: the slow poll is at most
  `PARENT_INDIRECT_HOLD_MIN_MS`, the shortest common parent indirect hold,
  6 s; the IEEE 802.15.4 default `macTransactionPersistenceTime` is 7.68 s);
  or
- a user action opens a fast-poll window (`ForceReportAction`) before the
  install is started.

`SensorPolicy::ota_reachable` combines both; a product can assert it at
compile time. A product that fails it can still be updated: the sensor polls
fast for a bounded window after a boot with a restored network
(`restored_fast_ms`) and after a join or rejoin (`fresh_join_fast_ms`), so
start the install inside that window.

| product | slow poll | short press | reachable while idle |
|---|---|---|---|
| BL702 XT-ZB1 | 10 s | none | no: only in the 120 s window after a reset or rejoin |
| EFR32MG1 TRADFRI | 30 s | force report (fast-poll window) | after a button press |
| ESP32-C6/H2 devkit | 30 s | join toggle | no (open) |
| EFR32MG22 devkit (`zrs-boot`) | 30 s | join toggle | no: only in the 120 s window after a reset or rejoin |

ZHA builds a device's update entity from the cluster list it read when the
device was interviewed, and it does not re-read that list on a rejoin, a
reconfigure or a firmware change. A device that joined with firmware
without the OTA client cluster (`0x0019`, client side) keeps no update
entity after an upgrade that adds it. Remove it in ZHA and re-pair it so
the interview records `0x0019`. The re-pair gives it a new NWK address and
may rename its entities.

On a marginal link, zigpy's Image Notify can fail right after a reset
before the device's first poll; the install then fails at once with
`Status.FAILURE`. Start the install after HA has logged a frame from the
device following the reset.

## Platform implementations

| product | staging/activation | status |
|---|---|---|
| ESP32-C6 | same product writer/layout as H2; optional `signed-ota` | signed sensor (TEST-ONLY): ZHA upgrade 0.2.0→0.2.1 (about 43 min, two parent-loss rejoins during the download) activated, rebooted into `ota_1`, confirmed and kept its NWK address with forward-only frame counters ([results](./bootloader.md#esp32-c6-signed-zha-ota-2026-11-13)). Refusal runs were done on the H2 only. Default builds have no signature check and no exact-image OTA run. |
| ESP32-H2 | same product writer/layout; optional `signed-ota` (`SignedEspWriter`: MCUboot envelope, ECDSA P-256, version check against the container) | prior H2 run demonstrated v1→v2 activation/reboot/network retention. Signed thermometer (TEST-ONLY): ZHA upgrade 0.2.0→0.2.1 (about 44 min) activated, rebooted, confirmed and kept its network; wrong-key and disguised-downgrade images were downloaded and refused at verify, `otadata` unchanged ([results](./bootloader.md#esp32-h2-signed-zha-ota-2026-11-10)). Default builds have no signature check. |
| ESP32-C6 always-on End Device (`ed-ota`) | `esp-ota` with `SignedEspWriter`, `RouterOta` for the download, the trial and the restart | update, refusal of a wrong key, and the way back from a broken image done on hardware ([results](../platform-guides/esp32.md#always-on-end-device-with-updates)) |
| EFR32MG1 | Gecko Bootloader storage slot 0 through `BootloaderFlashAccess` | writer implemented; real Zigbee download/install/reboot open |
| nRF52840/52833 | no writer in current products | `NoOta` |
| EFR32MG22 devkit (`sed,zrs-boot`) | `efr32s2-boot` loader (ECDSA P-256, trial boot, confirm after rejoin); download into the secondary slot `0x40000..0x7C000` | ZHA upgrade 0.2.0→0.2.1 (about 25 min) booted, confirmed and kept its network; wrong-key and disguised-downgrade images were downloaded and refused at verify, with no install request ([results](./bootloader.md#mg22-zha-ota-2026-11-10)). Default shipped builds have no OTA. |
| BL702 | overwrite-only `bl702-xt-zb1-boot` loader (`bootloaders/bl702-boot` shell of the [bootloader core](./bootloader.md), SHA-256 + ECDSA P-256, downgrades refused); download into the secondary slot `0x87000..0xFE000` | one XT-ZB1 upgraded 0.1.0→0.1.1 over ZHA (299 KB, ~33 min), resumed after a server abort, booted the new image and kept its network (commit `8aeee49`). The v2 loader (trial boot and confirm) upgraded 0.2.0→0.2.1 over ZHA and survived 46 manual power cuts in a lab soak ([results](./bootloader.md#results-2026-11-08)) |
| CC2340R5 | `bootloaders/cc2340r5-boot` shell of the [bootloader core](./bootloader.md); no product loader binary or writer | `NoOta`; loader build/host-tested only |
| PHY6222/PB-03F/EFR32MG21/TLSR8258 | no product writer | `NoOta` |

## Manufacturer code and image types

zigbee-rs products advertise manufacturer code **`0x6D6B`** in Query Next
Image Request and carry it in their OTA headers (decision D8 of the
zigbee-rs hub; not a CSA assignment, also the Manufacturer ID of the
zigbee-rs Green Power devices). Servers (ZHA, Zigbee2MQTT, the zigbee-rs
hub) match images on manufacturer code + image type, then on file version
and the hardware-version range.

| product | image type |
|---|---|
| ESP32-C6 devkit sensor | `0x0001` |
| ESP32-H2 devkit sensor | `0x0002` |
| ESP32-C5 devkit sensor | `0x0003` |
| ESP32-S31 devkit sensor (build-tested only) | `0x0004` |
| ESP32-H2 thermometer (`thermometer.toml`) | `0x0012` |
| ESP32-C6 always-on End Device (`ed-ota`; `0x00E2`..`0x00E4` reserved for the H2, C5 and S31) | `0x00E1` |
| EFR32MG22 sensor (`zrs-boot`) | `0x0022` |
| BL702 XT-ZB1 sensor | `0x0702` |
| HA Connect ZBT-1 router (`zrs-boot`) | `0x2101` |
| CC2340 flower (outside this repository; reserved) | `0x2340`..`0x2342` |
| EFR32MG1 TRADFRI (IKEA code `0x1049`, not `0x6D6B`) | `0x0002` |

Conventions for new products: one image type per firmware that must never
be installed on another board (chip, board and role); a number that hints
at the chip or board (`0x0702` BL702, `0x2101` ZBT-1, `0x0022` MG22) and
is not in the table yet; never `0xFFC0`..`0xFFFF` (ZCL: security
credential, configuration, log, wildcard). File versions are `0x25MMmmpp`
(prefix `0x25`, then major, minor, patch of the product's Cargo version),
so a newer release always has a larger file version.

**Transition from `0x1234`.** Firmware before this change advertised the
placeholder code `0x1234`, and the client takes only offers and headers
with its own code. A device still running such firmware therefore needs
one update whose OTA header carries `0x1234` while the image inside is the
new (`0x6D6B`) firmware; after that update it queries with `0x6D6B`.
The tools build that file on request:

```bash
tools/create-esp32-ota.py 0x25000300 --chip esp32h2 --legacy-manufacturer
tools/bl702_ota.py release --legacy-manufacturer ...
tools/zrs_boot_ota.py release --header-manufacturer 0x1234 ...
```

The file name carries `-mfr1234`; `check` / `index` accept both codes.

## ESP32 layout

```text
0x009000..0x00B000  otadata
0x010000..0x200000  ota_0
0x200000..0x3F0000  ota_1
0x3F0000..0x400000  zbnv
0x3FE000..0x400000  security journal
```

The writer stages only into the inactive slot, erases sectors lazily, pads a
ragged final word with `0xFF`, and re-reads the image to verify magic, chip ID,
and SHA-256. OTA writes cannot enter `zbnv`. A failed verify or an abort
erases the slot's first sector, so a refused or partial image cannot be booted
by a bootloader fallback; a suspended download keeps its data
([discard rules](./bootloader.md#application-side-verification-esp32-telink)).

The writer, the slot selection, the trial boot and the rollback are in the
crate `esp-ota`, which knows the chip and the bootloader but no product. A
product, also one outside this repository, passes in:

- its addresses as one `OtaLayout` constant. A layout with overlapping or
  misaligned partitions does not compile, and the writer refuses a chip that
  carries another partition table. The table must start with `otadata`,
  `ota_0`, `ota_1` and one data partition, in this order;
- its flash driver, any `embedded-storage` NOR flash with absolute addresses;
- its public keys and its version for `signed_writer`. There is no default
  key, and without a key there is no writer. An update without a signature
  needs `unsigned_writer`, which is meant for development.

Step by step, with the partition table, the key and the packaging:
[OTA for your own ESP32 product](./ota-own-product.md).

Package a new image from the selected example:

```bash
tools/create-ota.py 2
```

The build-time version is shared by the Basic cluster and OTA container. C6
and H2 use distinct image types. The prior 2026-09-06 containers are
368,098 B and 352,994 B respectively; these packages are build/package-tested,
not exact-image HIL reruns, and have not been regenerated for the
2026-09-08 application images.

Signed images (`signed-ota`) are built with `tools/create-esp32-ota.py`;
see [application-side verification](./bootloader.md#application-side-verification-esp32-telink).

## EFR32MG1 ownership

The board external-flash token can be consumed for either:

- direct USART0 SPI access; or
- `BootloaderFlashAccess` for the resident Gecko Bootloader.

The product OTA writer retains the bootloader-access marker. Direct SPI and
bootloader-managed access cannot be constructed concurrently through the typed
resource path.

## Completion criteria

An OTA path is complete only after hardware proves:

1. a real newer version is offered and downloaded;
2. staging stays inside its partition;
3. image identity/version and integrity checks pass;
4. activation selects the new image;
5. the device reboots into the new version;
6. commissioned network state and non-reused counters survive;
7. protected NV, factory, and bootloader regions remain intact;
8. interrupted download/activation has a defined recovery or rollback path.

A compiled `FirmwareWriter`, successful transfer fragment, or bootloader API
call is not by itself complete OTA support.

The BL702 run above covers items 1–5, network retention from item 6, and the
download half of item 8 on one device; a counter-reuse check, region integrity
(item 7) and copy-time power loss (item 8) remain open. No current exact ESP32 or EFR32 image is documented as
rerunning its hardware OTA demonstration.
