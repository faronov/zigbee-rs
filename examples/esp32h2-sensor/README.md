**English** | [Русский](README.ru.md)

# ESP32-H2 Zigbee sensor

`no_std` environmental sleepy-end-device profile for ESP32-H2. The product
uses the shared `SensorApp`, an active-low status LED, product-owned security
storage/OTA, and `Active` for both fast and slow waits.

The board LED on GPIO8 is a WS2812: the sensor's active-low GPIO8 output
cannot light it (kept for byte-identity of the validated image). The router
bin always shows status on it (`status-led` is part of the
`router` feature); the ED takes `--features ed,status-led`. On a Waveshare
ESP32-H2-Zero add `waveshare-h2-zero` (its LED takes RGB byte order, the
DevKitM-1 default is GRB), e.g.
`--no-default-features --features router,waveshare-h2-zero`; see the ESP32
platform guide.

The `router` feature also enables the Green Power Proxy Basic (default-on
for every router; see the Green Power chapter); `router-core` builds the
router without it.

## Composition

`main.rs` owns ESP startup, radio/AES resources, BOOT input, LED, on-chip
temperature adapter, flash, and `block_on`. It constructs explicit
`SensorSedParts` and hands commissioning, parent polling, reporting,
persistence, and OTA-first routing to `apps/sensor-sed`.

The parts include:

- `ActiveWake`;
- active-low semantic status;
- H2 temperature + synthetic humidity;
- fixed battery;
- product `OtaTransport`;
- toggle-join action, reset supervisor, and diagnostics.

## Product flash layout

```text
0x009000..0x00B000  otadata
0x010000..0x200000  ota_0
0x200000..0x3F0000  ota_1
0x3F0000..0x400000  zbnv
0x3FE000..0x400000  SecurityStateJournal
```

`WithOta` always advertises the OTA cluster. Startup fails explicitly if the
product cannot verify this table. The writer cannot enter `zbnv`.

## Build and flash

```bash
cd examples/esp32h2-sensor
cargo +nightly-2026-08-01 build --release --locked -Z build-std=core,alloc
cargo +nightly-2026-08-01 run --release --locked -Z build-std=core,alloc
```

Use `espflash 4.5.0`. The configured runner writes `ota_0` and clears
`otadata`. Recorded application image: **352,928 B** against the former
**356,352 B** regression budget, which is no longer enforced.
The merged flash image is **418,464 B**, the Zigbee OTA v2
container is **352,994 B**, the OTA slot is **2,031,616 B**, and static
`.data + .bss` is **52,892 B**.

Physical partition, OTA-slot, RAM, and image/layout checks remain mandatory.

## OTA

```bash
tools/create-ota.py 2
```

The product writer stages the inactive slot, verifies the ESP image and
appended SHA-256, and changes boot selection only after `SensorApp`
checkpoints Zigbee keys/counters.

## Hardware validation

The recorded application and package artifacts are
build/layout/package-tested. An earlier ESP32-H2 revision 1.2 image with 4 MiB
flash demonstrated:

- migration from legacy NV to `SecurityStateJournal`;
- secure reset/resume, interview, reporting, and Identify;
- complete v1→v2 ZHA OTA transfer;
- staging in `ota_1`, verification, activation, and reboot;
- retained IEEE address, PAN, parent, keys, and monotonic counters.

Fresh factory-reset commissioning and long-duration power behavior remain
separate gates. This product currently makes no low-power sleep claim, and the
earlier OTA run is not an exact-image rerun of the recorded 352,928 B image.
