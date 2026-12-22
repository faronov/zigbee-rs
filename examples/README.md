**English** | [Русский](README.ru.md)

# Examples

Hardware examples are standalone firmware crates. Host examples are small,
finite demonstrations of the same shared application frontends.

## What an example owns

An embedded `main.rs` is a composition root:

```text
application/profile
        ↓
product identity, profile selection, policy, storage, linker, OTA
        ↓
board resources
        ↓
chip HAL / MacDriver
```

The example `main.rs` wires those four layers. It may initialize clocks,
construct exclusive peripherals, install the radio
and AES backend, open product-owned storage, build the profile/device, and run
the platform executor. It must not copy commissioning, polling, reporting,
router, persistence, or OTA state machines out of the shared application and
runtime crates.

Some platform-adapter crates still contain thin compatibility wrappers. They
delegate to `apps/sensor-sed`; they are not independent local application
implementations.

## Shared sensor composition

```rust,ignore
let node = ZigbeeNode::new(&mut device, &mut security_store, &mut profile);
let mut app = SensorApp::new(
    node,
    &product::policy::SENSOR_POLICY,
    SensorSedParts {
        wake,
        status,
        environment,
        battery,
        ota,
        actions,
        supervisor,
        diagnostics,
    },
)?;

app.run().await
```

`SensorSedParts` exposes all owned capabilities. `SensorPolicy` separately
selects the fast- and slow-window sleep depths. Integrations with an outer
scheduler can call `initialize()` once and then `step()` for one finite
wait/service iteration.

Use `NoStatus` only when the product has no status indicator; this compiles
out status-only waits. Use `NoOta` only with a profile that explicitly
implements `NonOtaProfile`.

## Shared router composition

Choose the frontend that matches the MAC backend:

- `AlwaysOnEndDeviceApp`: non-routing and receiver-on-when-idle; requires
  `MacDriver`.
- `RelayRouterApp + NoChildren`: forwarding only; requires the `router`
  feature and `ParentMacDriver`.
- `ParentRouterApp + PersistentChildren`: admits children; requires
  `ParentMacDriver`.
- `CoordinatorApp + PersistentChildren`: forms or restarts a PAN; requires
  a coordinator-capable `ParentMacDriver`. `TrustCenterCoordinatorApp`
  adds the durable Trust Center; the ZRHP NCP images run it behind a host.

`router-app` defaults to the End Device-only build. Relay, parent-router, and
coordinator compositions explicitly enable its `router` feature.

An always-on End Device bin (for example `nrf52840-ed`) is the first case:
its end-device MAC lacks `ParentMacDriver`, so it cannot advertise a Router
descriptor. The shared `SoftMacCore<_, Parent<..>>` (the router MAC of the
router bins below), the STM32WB `Stm32wbMac` and host-only `MockMac`
implement `ParentMacDriver`. Only the NCP images advertise coordinator
capability (the `zigbee-mac` feature `pan-coordinator`).

## Host examples

| example | purpose |
|---|---|
| [`mock-sleepy-sensor`](mock-sleepy-sensor/) | explicit `SensorSedParts`; finite `initialize()` plus four `step()` calls |
| [`mock-light`](mock-light/) | finite forwarding `RelayRouterApp` and ZCL light state |
| [`mock-coordinator`](mock-coordinator/) | typed `TrustCenterCoordinatorApp`, formation, persisted-PAN restart, and finite steps |

Run them from their directories with the pinned general toolchain:

```bash
cargo +nightly-2026-03-23 run --locked
```

## Sensor firmware

“Prior evidence” below describes earlier path-level hardware runs, not a
byte-for-byte rerun of the current image. Optional sensor drivers come from
[`zigbee-rs-drivers`](https://github.com/faronov/zigbee-rs-drivers), pinned by
git `rev`.

| example | board/chip | wait depths | status and OTA | validation |
|---|---|---|---|---|
| [`nrf52840-sensor`](nrf52840-sensor/) | PCA10056 / nRF52840 | `Idle` / `Idle` | fitted LED, `NoOta` | build/layout; prior sensor-path evidence |
| [`nrf52833-sensor`](nrf52833-sensor/) | PCA10100 / nRF52833 | `Idle` / `Idle` | fitted LED, `NoOta` | build/layout; prior sensor-path evidence |
| [`nrf52840-sensor-uf2`](nrf52840-sensor-uf2/) | ProMicro, MDK, PCA10059, or DK | `Idle` / `Idle` | board-dependent status, `NoOta` | build/layout matrix; bootloader compatibility remains board-specific |
| [`esp32c6-sensor`](esp32c6-sensor/) | ESP32-C6 DevKit | `Active` / `Active` | `NoStatus`, OTA | real `esp-radio`; HIL: commissioning/reporting, reset/resume, signed TEST-ONLY 0.2.0→0.2.1 ZHA OTA with activation and confirm |
| [`esp32h2-sensor`](esp32h2-sensor/) | ESP32-H2 | `Active` / `Active` | active-low LED, OTA | real `esp-radio`; prior complete v1→v2 OTA evidence |
| [`bl702-sensor`](bl702-sensor/) | XT-ZB1 / BL702 | `Idle` / `Idle` | `NoStatus`, signed OTA with own loader | HIL: join, interview, Idle long poll, leave, reset/resume, 0.1.0→0.1.1 OTA; sleep current unmeasured |
| [`phy6222-sensor`](phy6222-sensor/) | PHY6222/PHY6252 EVK | `Idle` / `Idle` | fitted status, `NoOta` | exact feature images build/layout-tested; hardware path open |
| [`pb03f-kit`](pb03f-kit/) | Ai-Thinker PB-03F-Kit / PHY6252 | `Idle` / `Idle` | fitted status, `NoOta` | HIL: ROM boot, radio, secured join, ZHA interview/reporting, reset/resume; also `pb03f-lab` and `pb03f-radio-lab` |
| [`cc2340-sensor`](cc2340-sensor/) | LP-EM-CC2340R5 | `Idle` / `Retention` | fitted status, `NoOta` | HIL on one board: join, interview, auto-ACK, standby current; entropy fails closed, commissioning not claimed |
| [`efr32mg1-sensor`](efr32mg1-sensor/) | TRÅDFRI / EFR32MG1P | `Active` / `Retention` | fitted LEDs, OTA | build/layout; prior path evidence; real OTA install open |
| [`efr32mg21-sensor`](efr32mg21-sensor/) | BRD4181A / EFR32MG21 | `Idle` / `Idle` | PB0 LED, `NoOta` | compile/layout only |
| [`efr32mg22-sensor`](efr32mg22-sensor/) | BRD4183A / EFR32MG22 | see the EFR32 guide | see the EFR32 guide | HIL on one board: ZHA join/interview, reporting, journal resume, EM2 slow polling |
| [`esp32c5-sensor`](esp32c5-sensor/) | ESP32-C5 DevKitC-1 | no light sleep | see the ESP32 guide | sleepy image has no temperature source; the router bin is lab-tested (below) |
| [`esp32s31-sensor`](esp32s31-sensor/) | ESP32-S31-Function-CoreBoard-1 | no light sleep | see the ESP32 guide | sleepy image not run on hardware; the ED and router bins are lab-tested (below) |
| [`telink-tlsr8258-sensor`](telink-tlsr8258-sensor/) | TB-04 / TLSR8258 | `Active` / `Idle` by default | RGB status, `NoOta` | on `SoftMacCore`: ZHA join, interview, reporting and resume after resets on one TB-04; LOW32K HIL open |

[`telink-tlsr8258-radio`](telink-tlsr8258-radio/) is the standalone TLSR8258
radio bring-up harness (raw TX/RX, scan, association, `MacDriver` gates).

See [the build matrix](../BUILD.md) for exact pinned commands and measured
image sizes.

## Router firmware

| example | frontend | child support | commissioning after Leave | validation |
|---|---|---|---|---|
| [`nrf52840-router`](nrf52840-router/) | `AlwaysOnEndDeviceApp` (`nrf52840-ed`, default) and `ParentRouterApp` (`nrf52840-router`) | persistent children in the router bin | Button 1 short press | build/layout; HIL acceptance open (the nRF52833 router bin of `nrf52833-sensor` joined ZHA) |
| [`telink-tlsr8258-router`](telink-tlsr8258-router/) | `ParentRouterApp` | persistent children, bindings, groups, optional durable application-key installation | power cycle (TB-04 has no button) | ZHA join, interview and resume on the shared core; no child has joined through it yet |
| `esp32c6-sensor`, `esp32h2-sensor`, `esp32c5-sensor`, `esp32s31-sensor` (bins `*-ed`, `*-router`) | `AlwaysOnEndDeviceApp`, `ParentRouterApp` | persistent children in the router bins | see the ESP32 guide | C6 and C5 routers joined ZHA; S31 ED and router joined a zigbee-rs hub; children open |
| [`efr32mg24-router`](efr32mg24-router/), [`efr32mg24-device-zoo`](efr32mg24-device-zoo/) | `ParentRouterApp` | persistent children | see the EFR32 guide | Router joined a test network and resumed from its journal on a BRD4187A and an EK2703A |
| [`ha-connect-zbt1`](ha-connect-zbt1/) (bins `-ed`, `-router`, `-sed`) | `AlwaysOnEndDeviceApp`, `ParentRouterApp` | persistent children in the router bin | see the EFR32 guide | always-on ED lab-tested (ZHA join, interview, resume); Router open |
| [`cc26x2-router`](cc26x2-router/) | `ParentRouterApp` | persistent children | see the CC26x2 guide | ZBDongle-P router joined and interviewed by ZHA, resume after reset; children open |
| `stm32wb5mm-dk-router`, `nucleo-wb55-router`, `wb55-dongle-router` | `ParentRouterApp` over `Stm32wbMac` (`apps/stm32wb-router`) | persistent children | see the STM32WB guide | DK and Nucleo joined ZHA as Routers; the USB dongle's bring-up is pending |

## NCP firmware

The ZRHP network co-processors run the shared
[`apps/ncp-coordinator`](../apps/ncp-coordinator/README.md) (coordinator,
Trust Center and Green Power combo behind the
[host protocol](../docs/book/src/advanced/host-protocol.md)):

| example | chips/boards | validation |
|---|---|---|
| [`esp32-ncp`](esp32-ncp/) | ESP32-H2 (Thread BR board, ZBBridge-PR2), ESP32-C6 | lab-tested (see the NCP README) |
| [`esp32s31-ncp`](esp32s31-ncp/) | ESP32-S31-Function-CoreBoard-1 | lab-tested; firmware update disabled |
| [`nrf52840-ncp`](nrf52840-ncp/) | nRF52840 DK, PCA10059, MDK dongle, ProMicro | DK, PCA10059 and ProMicro lab-tested; the others build-only |
| [`efr32mg24-ncp`](efr32mg24-ncp/) | RF-BM-MG24B1, SONOFF Dongle-M, BRD4187A | BRD4187A lab-tested; Dongle-M HIL runs reported by the hub |
| [`cc26x2-ncp`](cc26x2-ncp/) | CC2652P7 dongle and gateways | build-only |

## Telink power variants

From the repository root:

```bash
./scripts/tlsr8258.sh build sensor
./scripts/tlsr8258.sh build sensor-retention
./scripts/tlsr8258.sh build sensor-retention-10s
./scripts/tlsr8258.sh build router
```

The default sensor uses full-SRAM timer `SUSPEND`. The two retention images
are feature-gated LOW32K reset-on-wake proofs at 250 ms and 10 seconds.
The former independent retention HIL image was removed with
`tools/telink-tlsr8258-lab`; the LOW32K hardware gate remains open for the
current proof images and must run on them directly.

## Porting

To run an existing application on another MCU:

1. supply a real monotonic clock and `MacDriver`;
2. expose fitted hardware from a board crate;
3. define product identity, profile, policy, storage, and linker boundaries;
4. implement the narrow `SensorSedParts` or `RouterParts` adapters;
5. copy only the composition pattern, not an application's state machine.

The profile, `SensorApp`/router frontend, and protocol crates should remain
unchanged.
