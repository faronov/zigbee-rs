**English** | [Русский](README.ru.md)

# zigbee-rs

Heap-free, `no_std`, pure-Rust Zigbee PRO for embedded devices.

The cross-platform application model and Zigbee Core R22 / BDB 3.0.1
hardening work are integrated on `master`. GitHub Pages deploys from
`main`/`master`; documentation can publish without firmware binaries when
required firmware jobs fail. Prebuilt binaries and one-click installation
require those jobs to succeed.

The normative target is Zigbee Core R22 (`05-3474-22`) with BDB 3.0.1
(`16-02828-012`). Passing host/build matrices is not a certification claim;
the per-platform hardware and interoperability gates below remain explicit.

## Architecture

Dependencies and ownership flow in one direction:

```text
application/profile  device behavior, clusters, measurement mapping
        ↓
product              identity, layout, persistence, bootloader/OTA
        ↓
board                physical wiring and fitted hardware
        ↓
platform/chip HAL    clocks, GPIO, buses, timers, flash, radio
```

Example `main.rs` files are composition roots that wire these layers; they are
not another ownership layer.

The Zigbee protocol path remains shared:

```text
application profile
        |
zigbee-runtime::ZigbeeNode
        |
BDB -> ZCL/ZDO -> APS -> NWK -> MAC
        |
platform radio backend
```

- **HAL/MAC crates** own clocks, GPIO, buses, timers, flash controllers,
  radio mechanisms, and `MacDriver` implementations.
- **Board crates** own physical pins and fitted peripherals. They expose typed
  resources and do not depend on `zigbee-runtime`.
- **Product crates** own manufacturer/model identity, the selected concrete
  profile, battery and scheduling policy, protected partitions, linker layout,
  persistence, and OTA/bootloader selection.
- **Profiles** own endpoint declarations, cluster composition, reporting
  defaults, and measurement-to-ZCL conversion.
- **`zigbee-runtime`** owns common commissioning, receive/tick processing,
  reporting, persistence integration, power lifecycle, and OTA plumbing.
- **`apps/sensor-sed` and `apps/router`** expose reusable, finite
  product-facing application frontends over that runtime.
- **Example `main.rs` files** are composition roots: platform startup,
  resource construction, and the outer executor/event loop.
- **Sensor drivers** live in the separate
  [zigbee-rs-drivers](https://github.com/faronov/zigbee-rs-drivers)
  repository (no_std, blocking + async, no delays inside a measurement).
  Examples pin it as a git dependency by revision.

The detailed design is in the
[architecture chapter](docs/book/src/getting-started/architecture.md).

## Sleepy sensor application

`sensor_sed_app::SensorApp` receives one explicit ownership bundle:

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
```

`SensorSedParts` is a bundle, not a platform provider: it has no resource
lookup, constructors, MAC, profile, store, or product policy. Each field is a
narrow capability with visible ownership.

`SensorPolicy` independently selects `fast_sleep_depth` and
`slow_sleep_depth` as `Active`, `Idle`, or `Retention`. The shared application
arbitrates parent polls, stack deadlines, reporting, status, user input,
watchdog service, and OTA deadlines into one bounded wait.

The lifecycle can be embedded in another scheduler:

```rust,ignore
app.initialize().await?; // one finite boot/resume transition
loop {
    app.step().await?;    // one finite wait/service iteration
}
// app.run().await is convenience sugar for the same sequence.
```

OTA events are routed to the selected `OtaLifecycle` before generic event
matching. Reset-causing activation happens only after the shared lifecycle has
checkpointed security state. `NoOta` is accepted only for a profile that
statically implements `NonOtaProfile`.

`NoStatus::PRESENT` is `false`; status-only blink deadlines and waits compile
out rather than becoming no-op runtime work.

## Router and coordinator applications

The shared router application exposes role-safe frontends:

| frontend | runtime role | child capability | permitted startup |
|---|---|---|---|
| `AlwaysOnEndDeviceApp` | `EndDevice` | none | steering/resume only |
| `RelayRouterApp` | `RelayRouter` | `NoChildren` | steering/resume only |
| `ParentRouterApp` | `Router` | `PersistentChildren` | steering/resume only |
| `DistributedRouterApp` | `Router` | `PersistentChildren` | distributed formation or persisted-PAN restart |
| `CoordinatorApp` | `Router` | `PersistentChildren` | formation or persisted-PAN restart |
| `TrustCenterCoordinatorApp` | `Router` | `PersistentChildren` plus durable TC devices | centralized formation/restart and TC transaction recovery |

```rust,ignore
let node = ZigbeeNode::new(&mut device, &mut security_store, &mut profile);
let mut end_device = AlwaysOnEndDeviceApp::new(
    node,
    &product::policy::ALWAYS_ON_END_DEVICE_POLICY,
    RouterParts::new(status, supervisor, diagnostics),
)?;

end_device.initialize().await?;
let events = end_device.step().await?;
```

`AlwaysOnEndDeviceApp` requires only `MacDriver`. Every frontend that
advertises `DeviceType::Router` requires both the `router` feature and
`ParentMacDriver`; a backend without parent-side association and
indirect-delivery primitives cannot construct one. `ParentMacDriver` is
implemented by the shared `SoftMacCore<_, Parent<..>>` role (the router MAC
of the soft-MAC router images, for example the nRF52 `NrfRouterMac`, the ESP32
`EspRouterMac` and the TLSR8258 `TelinkRouterMac`), by the STM32WB
`Stm32wbMac` (ST's MAC on CPU2) and by the host-only `MockMac`. The parent
role advertises coordinator capability only with the `zigbee-mac` feature
`pan-coordinator`, which the ZRHP NCP images enable: they run
`TrustCenterCoordinatorApp` behind the host protocol through
[`apps/ncp-coordinator`](apps/ncp-coordinator) (nRF52840, ESP32-H2/C6,
ESP32-S31 and EFR32MG24 lab-tested, CC2652P7 build-only; see the table
below). A coordinator without a host has no production image;
`examples/mock-coordinator` host-tests it.

The nRF52 router bins (`nrf52840-router`, `nrf52833-router`) compose
`ParentRouterApp` over `NrfRouterMac`, the shared parent role on the
interrupt-driven nRF PHY; the `nrf52840-ed` and `nrf52833-ed` bins compose
`AlwaysOnEndDeviceApp`. `router-app` has no default
features: parent/distributed/coordinator products must explicitly enable its
router support, while End Device products compile without route, parent, or
child-table capacities.

`DistributedRouterApp` additionally requires a product-certified distributed
global link key before initialization; the public BDB test key is not a
production default.

All six frontends provide finite `initialize()` and `step()` operations plus
the infinite `run()` convenience wrapper.

After a Leave without rejoin, joining frontends stay factory-new and wait for
`request_commissioning()` (normally a button press; ignored while joined)
instead of searching again. The nRF52840 image maps it to a Button 1 short
press. The TB-04 router has no fitted button and recovers by power cycle. See
[the router guide](docs/book/src/advanced/coordinator-router.md#leave-and-the-commissioning-button).

### Device zoo

[`apps/device-zoo`](apps/device-zoo) simulates the device kinds one rarely
has at hand to test a coordinator, a hub or a bridge against: a window
covering (lift and tilt, a motor that travels), a thermostat (heating and
cooling a simulated room), a door lock, a fan, a metering plug (voltage,
current, power, energy), smoke and CO alarms (IAS zones that enrol with
their CIE, keep the enrolment across resets
(`zigbee_runtime::ias_zone_store`) and send their CIE their alarms
unicast, `ZigbeeDevice::send_cluster_command_to`), an air quality sensor (CO2, PM2.5, PM10, TVOC, formaldehyde)
and a remote (On/Off and Level Control commands), one per endpoint of a
router, with standard ZCL clusters and default reporting. A demo timeline
raises the alarms and presses the remote now and then.
[`examples/efr32mg24-device-zoo`](examples/efr32mg24-device-zoo) runs it on
an EK2703A or a BRD4187A (features `actuators` or `sensors`), with a line
console on the board's VCOM (`help`, `status`, `smoke 1`, `remote toggle`,
`temp 23.5`, `cover 40`, `join`…) and its two buttons.

## Feature boundaries

- `sleepy-end-device` is the truthful End Device polling/power feature name.
  It retains centralized joining and TCLK handling. Distributed-security
  joining is an orthogonal capability enabled by the shared sensor app by
  default; products that provision no distributed key may disable it.
- `finding-binding-target` provides only the target side: Identify mode and
  normal response handling; `router` includes it. Full initiator Finding &
  Binding is the separate `finding-binding` feature, which includes target
  support. An application that starts the initiator enables it itself.
- `application-link-key-installation` is an optional product capability. It is
  enabled only when the composition also owns durable APS-table storage;
  `NoApsTables` rejects installation rather than accepting a volatile key.
- `compact-single-endpoint` is an orthogonal product-capacity choice, not a
  Zigbee role or behavior cut. It provides two application-endpoint slots and
  four reporting entries. The EFR32MG1, PHY62x2 sensor, and TLSR8258
  sensor/router products currently select it, after compile-time
  profile-capacity assertions and tests.

## Why the configuration is static

There is no devicetree, Kconfig, heap allocator, runtime hardware discovery,
or broad “platform” god trait in the embedded application path.

- Rust board/product types encode wiring, identity, layout, and policy.
- Cargo features select genuinely alternative hardware or image variants.
- Narrow traits describe one capability at a time.
- Concrete generic types preserve ownership and let the linker remove unused
  peripherals, status behavior, OTA, parent support, and diagnostics.
- `heapless` and fixed-capacity tables bound memory use.

Public application composition uses no trait objects or allocation.
`zigbee-runtime` has one tightly scoped internal
`Pin<&mut dyn Future<...>>` outlining path used to control TC32 code size; it
does not allocate and is not a platform abstraction.

## Porting a product

Keep the shared application and protocol crates unchanged:

1. Implement or reuse the chip HAL, monotonic clock, flash controller, radio,
   and `MacDriver`.
2. Add a board crate that maps fitted pins and returns typed resources.
3. Add a product crate that selects identity, profile, policy, protected
   storage, linker layout, and optional OTA backend.
4. Implement the narrow application adapters required by `SensorSedParts` or
   `RouterParts`.
5. Compose them in a short example `main.rs`.
6. Prove startup and raw 802.15.4 first, then scan, association, Zigbee
   security, interview/reporting, reset/resume, sleep, and OTA as separate
   hardware gates.

Only board/platform adapters and product choices should change when the same
sensor or router behavior is moved to a new MCU.

## Current targets

“Build” means the pinned release image compiles and passes its layout checks;
it is not a hardware claim. Image measurements, which are build/layout-tested
only, are maintained on the book's
[Firmware Size](docs/book/src/advanced/firmware-size.md) page. Hardware evidence in the last column is prior
path-level evidence unless the row names the current MAC or image.

| target | role/application | build | hardware validation |
|---|---|---:|---|
| nRF52840 DK | environmental sleepy End Device | yes | prior evidence (deleted `NrfMac`) covers commissioning, reporting, AES, persistence, and reset/resume; the current `SoftMacCore` image has no hardware run |
| nRF52833 DK | environmental sleepy End Device | yes | prior evidence (deleted `NrfMac`) covers commissioning, reporting, AES, persistence, and reset/resume; the current `SoftMacCore` image has no hardware run |
| Geniatech GTW360 gateway (nRF52840 + AT2401C) | ZRHP NCP over the UART to its i.MX6ULL | yes | **untested**: no hardware run; [tester's guide](docs/book/src/platform-guides/gtw360.md) |
| nRF52840 DK | always-on End Device | yes | commissioning/resume and continuous-RX HIL remain open |
| nRF52840 DK (PCA10056), PCA10059, MDK dongle, ProMicro | ZRHP NCP (coordinator, Trust Center, GP combo; full capacity) | yes | DK over the J-Link VCOM at 1 Mbaud: ZRHP sessions and floods (0 bad frames), formation with the new nRF energy scan, permit join, reset/resume with advancing frame counters, update keeping the network, and the Linux zigbee-rs-hub (adopt, backup, re-form, scans, TX power) on a Linux PC. PCA10059 over USB CDC-ACM (2026-12-10): installed through its Open DFU bootloader, a ZRHP session from the host (`hubctl probe`); as the USB-host NCP of a zigbee-rs-hub ESP32-S31 it formed a network, resumed after restarts and unplug/re-plug, a sleepy ESP32-C5 joined through it, and its LEDs showed the NCP status. ProMicro (S140 6.1.1) over USB CDC-ACM (2026-12-22): NCP 0.1.11 installed by UF2; with the Linux zigbee-rs-hub 0.7.3 it was found by `auto`, scanned, formed a network, resumed after a hub restart and unplug/re-plug, and a sleepy IKEA STYRBAR joined through it; not for S140 7.x boards. The other USB CDC-ACM images (DK nRF USB, MDK dongles) and the AT2401C front end have not run |
| ESP32-C6 | environmental sleepy End Device + OTA | yes | commissioning/reporting and reset/resume; a signed TEST-ONLY 0.2.0→0.2.1 ZHA OTA activated, confirmed and kept its network on one board; sleep current and power-loss recovery remain open |
| ESP32-H2 | environmental sleepy End Device + OTA; ZRHP NCP | yes | prior H2 evidence covers v1→v2 activation, reboot, and retained commissioned state; the NCP is the radio of zigbee-rs-hub on the Espressif Thread BR board and the SONOFF ZBBridge-PR2 |
| ESP32-C5 DevKitC-1 | Router (GP proxy), always-on End Device, sleepy End Device (no light sleep, no temperature source) | yes | router joined the lab ZHA network as a Router (interview complete, `ESP32-C5-Router`), relayed broadcasts with 19–22 neighbours, and resumed from the journal after a reset without rejoining (same NWK address, coordinator saw it again); the join itself was not captured; children/Frame Pending, unicast relaying, GP TempMaster timing, OTA and sleep remain open |
| ESP32-S31-Function-CoreBoard-1 | Router (GP proxy), always-on End Device, sleepy End Device (no light sleep, no temperature source); ZRHP NCP over USB-Serial-JTAG (`examples/esp32s31-ncp`; firmware update disabled until an S31 rollback bootloader exists) | yes | lab-tested: the always-on End Device and Router joined a zigbee-rs hub (unique TCLK, interview, secured commands, resume from the journal after reset, leave); the NCP formed a network over USB-Serial-JTAG, admitted an EFR32MG24 Router (unique TCLK, hub interview, Identify, topology) and resumed after `SYS_RESET` with the device kept. Raw 802.15.4 and the `zigbee-mac` primitives are proven with `tools/esp32s31-radio-lab`. Open: the sleepy sensor, router children, Green Power, OTA, sleep, long runs. The status LED colour order (GRB) is verified on the board |
| BL702 XT-ZB1 | environmental sleepy End Device + OTA | yes | on `SoftMacCore`: commissioning/interview, journal reset/resume, Idle sleep, and a signed 0.1.0→0.1.1 OTA with loader install and retained network on one board; power-loss recovery remains open |
| PHY6222/PHY6252 EVK | environmental sleepy End Device | yes | the variants occupy 135,680/135,744 B of the 187,104 B XIP slot (ends below the PHY6252 security partition at 0x3E000); the radio driver is shared with the hardware-proven PB-03F-Kit, but the EVK image itself remains hardware-unverified |
| PB-03F-Kit (PHY6252) | End Device, synthetic environmental series | yes | ROM boot, radio, association, secured commissioning, ZHA interview/reporting and reset/resume observed on hardware with a sniffer; AON sleep, power-loss and OTA remain open |
| CC2340R5 | environmental sleepy End Device | yes | pinned-SDK and fallback compile/link paths pass; one board joined ZHA with hardware auto-ACK and reached ~5.6 µA mean in standby; entropy (commissioning not claimed), TX power accuracy and persistence remain open |
| Sonoff ZBDongle-P (CC2652P) / CC2652P7 dongle / RF-BM-2652P4I gateways (HMG-01 Plus, UZG-01) | Router (Basic + Identify); ZRHP NCP (CC2652P7 dongle and gateway radio, build-only) | yes | pure-Rust RF core backend (`Cc26x2RadioPhy`, RF core auto-ACK and Frame Pending, full CSMA-CA offload); on the ZBDongle-P: lab gates, router joined and interviewed by ZHA, resume after reset, unicast auto-ACK verified; the CC2652P7 NCP (compact tier; USB dongle and RF-BM-2652P4I gateway images) builds and passes layout and stack gates; AES-CCM* on the CRYPTO engine (no software AES); Green Power Proxy Basic image (`green-power`, CC2652P with `quiet-log` + `release-compact`) resumes in ZHA, GPD forwarding not yet hardware-verified; children, sniffer ACK timing, OTA and CC2652P7 hardware remain open |
| EFR32MG1P TRÅDFRI | environmental sleepy End Device | yes | prior path evidence covers commissioning through EM2; real OTA install remains open |
| EFR32MG22 BRD4183A | environmental sleepy End Device | yes | on `SoftMacCore<Efr32s2RadioPhy>`: ZHA join/interview, reporting, journal resume and EM2 slow polling (13.2 µA average) on one board; DC-DC, OTA and power-loss remain open |
| EFR32MG21 BRD4181A | environmental sleepy End Device | yes | shares the MG22 backend and the xG21 radio tables proven on the ZBT-1; no BRD4181A hardware run (A010 PA and EM2 on xG21 unverified) |
| Home Assistant Connect ZBT-1 (EFR32MG21) | always-on End Device (Basic + Identify) | yes | on `SoftMacCore<Efr32s2RadioPhy>`: ZHA join, interview, Identify and journal reset/resume on one dongle, keeping its Gecko Bootloader; Router role, OTA and long-duration runs remain open |
| EFR32MG24 (BRD4187A on a WSTK, xG24 Explorer Kit EK2703A, RF-BM-MG24B1 dev board, SONOFF Dongle-M) | ZRHP NCP, Router | yes | xG24 radio tables captured from RAIL at 39 MHz: the 20 dBm PA on a BRD4187A (TX/RX, Imm-Ack timing and TX current match RAIL over the air) and the 10 dBm PA on an EK2703A (TX output matches RAIL from −30 to +10 dBm). On both boards the Router joined a test network and resumed from its journal; the EK2703A joined through the BRD4187A Router. The ZRHP NCP ran on the BRD4187A against zigbee-rs-hub `hubctl` over the WSTK VCOM at 115 200 baud: formation, a Router join with unique TCLK, interview, ZCL read/command, backup/restore and reset/resume with monotonic frame counters. The RF-BM-MG24B1 uses the 10 dBm tables without a hardware run. The Dongle-M (38.4 MHz) uses its stock EmberZNet image's PHY and is packaged for its stock Gecko bootloader; four HIL runs on one unit (reported by the hub's HIL runs) took an EmberZNet backup restore, received and transmitted at 38.4 MHz (Link Status, MAC ACKs) and let a sleepy end device rejoin securely, be interviewed and report; its output power and CTUNE offset are not yet measured. On the Dongle-M the hub also uploads the NCP's GBL and runs the link at 460 800. Not run on hardware: 921 600 and sleep. Images ship as raw + GBL for the kept Gecko bootloader (`tools/efr32-gbl`). |
| TLSR8258 TB-04 | environmental sleepy End Device | yes | on `SoftMacCore`, one TB-04: ZHA join, interview, 30 s reports and resume after resets; the LOW32K retention images and repeated application/network acceptance remain open |
| TLSR8258 TB-04 | child-capable router | yes | on `SoftMacCore`, one TB-04: ZHA join, interview, resume after reset without a new association, >18 min stable; no child has joined through it yet |
| STM32WB5MM-DK (STM32WB55, ST 802.15.4 MAC on CPU2) | router | yes | on `Stm32wbMac` over IPCC: ZHA join/interview as Router, Link Status, broadcast relay, RREP and journal reset/resume on one board with a sniffer; default image adds RGB LED, OLED, touch key, STTS22H/ISM330DHCX/VL53L0X and PDM mic as ZCL endpoints 1–4 (ZHA interview verified; Analog Input needs the bundled quirk); beacon response, child association/indirect delivery, OTA and long-duration runs remain open |
| Nucleo-WB55 (STM32WB55RG, P-NUCLEO-WB55) | router (Basic + Identify, GP proxy) | yes | shared STM32WB router kit with the DK; after FUS 0.5.3→1.2.0 and MAC 1.24.0 through HWLab, one board joined ZHA as a Router and passed the interview; LED/button UX by eye, beacon response, child association, OTA and long-duration runs remain open |
| P-NUCLEO-WB55 USB dongle (STM32WB55CG) | router (Basic + Identify, GP proxy), USB CDC log | yes | same kit; programmed through ROM USB DFU, with the coprocessor serviced by an SRAM FUS helper (`tools/stm32wb-fus-shim`); hardware bring-up pending |

See [BUILD.md](BUILD.md) for pinned commands, partition boundaries, and exact
remaining gates, and
[Firmware Size](docs/book/src/advanced/firmware-size.md) for measured images.

Firmware byte counts remain reported, but artificial regression budgets no
longer fail builds. Real Flash/RAM limits, protected partitions, OTA-slot
bounds, stack reserves, and linker/layout checks remain mandatory. Removing
the former budgets does not establish hardware acceptance.

## Quick host checks

The general toolchain is pinned to `nightly-2026-03-23`:

```bash
cargo +nightly-2026-03-23 test --workspace --locked
cargo +nightly-2026-03-23 test -p sensor-sed-app --features ota --locked
cargo +nightly-2026-03-23 test -p zigbee-runtime --features router --locked
cargo +nightly-2026-03-23 clippy --workspace --all-targets --locked -- -D warnings
cargo +nightly-2026-03-23 fmt --all -- --check
```

ESP32 and PHY6222 use `nightly-2026-08-01`. TLSR8258 uses the
`tc32-1.98.1-20261003-31a272` target toolchain (LLVM 23.1.2); its host-side
tools use Rust `1.94.1`.

## Documentation

- [Book source and navigation](docs/book/src/SUMMARY.md)
- [Build and validation matrix](BUILD.md)
- [Examples](examples/README.md)
- [API map](docs/book/src/reference/api.md)
- [R22 / BDB implementation status](docs/book/src/reference/conformance.md)
- [Architecture](docs/book/src/getting-started/architecture.md)
- [NV storage](docs/book/src/advanced/nv-storage.md)
- [Power management](docs/book/src/advanced/power.md)
- [OTA](docs/book/src/advanced/ota.md)
- [Coordinator and router roles](docs/book/src/advanced/coordinator-router.md)
- [ZRHP host protocol](docs/book/src/advanced/host-protocol.md) and the
  [NCP application](apps/ncp-coordinator/README.md)
- The documentation is in English and Russian (the Russian book is under
  `/ru/` on the site); see [Translating the documentation](docs/TRANSLATING.md)

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option (`MIT OR Apache-2.0`). Code under
`vendor/` keeps its own license files.
