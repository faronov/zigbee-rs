**English** | [Русский](api.ru.md)

# API Reference

This page maps the public crates and the application-model entry points. Use
`cargo doc --workspace --no-deps --locked` for generated item documentation.

## Application crates

### `sensor-sed-app`

Reusable sleepy-end-device lifecycle for environmental sensors and other
`SensorProfile` archetypes (for example the plant sensor).

```rust,ignore
pub struct SensorSedParts<W, St, E, B, O, A, Sv, D> {
    pub wake: W,
    pub status: St,
    pub environment: E,
    pub battery: B,
    pub ota: O,
    pub actions: A,
    pub supervisor: Sv,
    pub diagnostics: D,
}
```

Important APIs:

| API | purpose |
|---|---|
| `SensorApp::new(node, policy, parts)` | validates one manual poll owner and the statically selected status policy |
| `SensorApp::initialize()` | finite one-time boot/resume lifecycle |
| `SensorApp::step()` | one finite wait/service iteration |
| `SensorApp::run()` | `initialize()` followed by infinite steps |
| `SensorPolicy` | reporting, fast/slow polls, retries, button/status policy, and wait depths |
| `SleepDepth::{Active, Idle, Retention}` | maximum depth requested for a wait |
| `WakeController` | monotonic time, button state, and atomic MAC wait/restore |
| `StatusSink` / `NoStatus` | semantic status; absent hardware compiles out status waits |
| `EnvironmentSource` | environmental measurement source |
| `SensorMeasurement<P>` / `SensorProfile` | product-owned sampling into a non-environmental profile `P`; every `EnvironmentSource` already implements it |
| `BatterySource` | product-selected battery measurement |
| `OtaLifecycle` / `NoOta` | profile-paired OTA transport and activation |
| `Supervisor` | watchdog heartbeat, maximum wait, and reset |
| `Diagnostics` | typed lifecycle event sink |

`NoOta` requires `NonOtaProfile`. OTA-advertising profiles must provide a
concrete `OtaLifecycle`.

### `router-app`

Reusable always-on End Device, router, and coordinator lifecycle.

| frontend | device role | required child/MAC capability |
|---|---|---|
| `AlwaysOnEndDeviceApp` | `EndDevice` | `MacDriver` |
| `RelayRouterApp` | `RelayRouter` | `NoChildren`, `router` + `ParentMacDriver` |
| `ParentRouterApp` | `Router` | `PersistentChildren<C>`, `router` + `ParentMacDriver` |
| `DistributedRouterApp` | `Router` | `PersistentChildren<C>`, provisioned distributed key, `router` + `ParentMacDriver` |
| `CoordinatorApp` | `Router` | `PersistentChildren<C>`, `router` + `ParentMacDriver` |
| `TrustCenterCoordinatorApp` | `Router` | Coordinator requirements plus `TrustCenterDeviceStore`, `trust-center` |

`ParentMacDriver` is implemented by the shared `SoftMacCore<P, Parent<..>>`
role and host-only `MockMac`; both advertise router but not coordinator
capability. The only current production parent-router composition is the
TLSR8258 router on `TelinkRouterMac` (`SoftMacCore<TelinkRadioPhy,
Parent<8, 8, 0>>`), while Coordinator/Trust-Center server frontends remain
mock-only.

Each frontend provides:

```rust,ignore
initialize().await?; // finite startup/resume/formation
let events = step().await?; // finite receive/tick cycle
run().await;          // infinite wrapper
```

`TrustCenterCoordinatorApp::request_network_key_rotation().await` durably
starts a centralized broadcast or unicast Network-Key update. Subsequent
finite `step()` calls resume distribution, Switch-Key, local activation, and
cross-journal cleanup.

`StepEvents` contains at most one incoming event and one tick event. Router
parts contain status, supervisor, and diagnostics capabilities.

## `zigbee-runtime`

### `ZigbeeDevice`

Owns the protocol layers around a `MacDriver`.

```rust,ignore
let device = ZigbeeDevice::builder(mac)
    .power_mode(policy.power_mode())
    .automatic_polling(false)
    .manufacturer("Example")
    .model("Sensor")
    .endpoint(endpoint, profile_id, device_id, |ep| {
        profile.configure_endpoint(ep)
    })
    .build();
```

Role-selecting terminal builders:

- `build()` — end device;
- `build_relay()` — forwarding-only `RelayRouter`;
- `build_router()` — parent `Router`, bounded on `ParentMacDriver`;
- `build_coordinator()` — coordinator device type on the parent role.

Role-specific methods are not exposed to incompatible roles.

### `ZigbeeNode`

Borrows a device, security store, and application profile:

```rust,ignore
let node = ZigbeeNode::new(&mut device, &mut security_store, &mut profile);
```

The application frontends use it for commissioning/resume, receive/tick
processing, reporting, persistence, rejoin, factory reset, and coordinator
startup. Prefer the shared application frontend over reproducing those calls
in a platform loop. Safety-critical composition roots can use the explicit
deferred-reset initialize/step variants, make fitted outputs and application
state durable, then call `complete_pending_factory_reset_and_recommission()`;
the ordinary frontend methods still commit resets automatically.

`ZigbeeDevice::rejoin_with_security_store()` applies the persisted R22 policy:
secured rejoin first, centralized Trust Center fallback only for centralized
`NodeJoinLinkKeyType` values, and durable current-key/counter commit before
`Device_annce`.

### Parent lifecycle outcomes

Parent applications expose bounded progress rather than treating queued
delivery as completion:

| API | meaning |
|---|---|
| `zigbee_nwk::ChildPollOutcome::Delivered { kind, .. }` | identifies normal data, a child update, or a Leave delivered by a MAC poll |
| `zigbee_nwk::LeaveRequestDelivery` | distinguishes direct delivery from a sleepy child's indirect queue |
| `ChildRemovalOutcome::Pending` | a durable Remove-Device transaction is waiting for indirect Leave delivery |
| `ChildDepartureOutcome::PendingLocal` | a local Trust Center departure indication must be durably handled by the coordinator before the child record is cleared |
| `ApsLayer::send_update_device()` | sends `Update-Device(DeviceLeft)`; security commands request no APS ACK, so success (`ChildDepartureOutcome::Completed`) means lower-layer submission, not Trust Center receipt |

Applications that exhaustively match these enums must retain the pending
states across ticks. Only the completed outcome permits the corresponding
child-journal transaction to be cleared.

### Profiles

`zigbee_runtime::profile` contains platform-independent endpoint archetypes,
including environmental sensors, relay plugs/lights, and `WithOta` composition.
Profiles own endpoint declarations, cluster composition, reporting defaults,
and measurement-to-ZCL conversion.

Capacity features are independent of role and protocol behavior.
`compact-single-endpoint` keeps two application endpoint slots and four
reporting entries. It is currently selected by the EFR32MG1 TRÅDFRI,
TLSR8258 TB-04 (sensor and router), PHY62x2 EVK and PB-03F-Kit products after
profile-capacity assertions. `compact-endpoints` reduces only the endpoint
slots and keeps the full reporting capacity.

### Persistence

| API | use |
|---|---|
| `SecurityStateStore` | commissioned state plus durable incoming replay-floor operations |
| `SecurityStateJournal<F, SECTOR_SIZE = 4 KiB>` | two-sector crash-safe keys, outgoing reservations, and incoming replay log |
| `NvStorage` / `LogStructuredNv<F>` | generic non-security items |
| `ChildTableStore` / `ChildTableJournal<F>` | separate parent child-table persistence |

`application-link-key-installation` is an optional product capability, not an
automatic property of every End Device or router. The composition must also
select `PersistentApsTables<A>`; `NoApsTables` leaves incoming application-key
Transport-Key installation disabled.

The product supplies a bounded flash partition. The board supplies only the
physical flash resource. Parent/coordinator products must size the logical
sector for replay-domain count, traffic, and erase endurance; 4 KiB is only the
compatibility default.

### OTA

| API | use |
|---|---|
| `OtaManager` | Zigbee OTA cluster protocol state |
| `OtaSession` | common server lock, retries, APS requests, and activation deferral |
| `FirmwareWriter` | product staging/verification/activation backend |
| `WithOta` | compile-time OTA client profile composition |

The sensor application routes OTA events first and checkpoints security before
calling activation.

## Protocol crates

| crate | responsibility |
|---|---|
| `zigbee-types` | addresses, channels, status values, frame primitives |
| `zigbee-crypto` | AES provider abstraction, CCM*, MMO, security helpers |
| `zigbee-mac` | `MacDriver`, parent capability boundary, software MAC and radio backends |
| `zigbee-nwk` | network state, routing, neighbour/child tables, NWK security |
| `zigbee-aps` | APS frames, security, binding, groups, fragmentation |
| `zigbee-zdo` | discovery, descriptors, leave/rejoin, parent procedures |
| `zigbee-zcl` | foundation commands, clusters, reporting, OTA cluster |
| `zigbee-bdb` | commissioning and steering/formation policy |
| `zigbee-runtime` | integration, profiles, event/tick processing, persistence and OTA plumbing |
| `zigbee` | umbrella re-exports (`aps`, `bdb`, `crypto`, `mac`, `nwk`, `runtime`, `types`, `zcl`, `zdo`) plus `coordinator`, `router`, and `trust_center` data structures |
| `mcuboot-image` | `no_std` MCUboot-compatible image header/TLV + ECDSA P-256 verification, overwrite-only install, and the OTA `SlotWriter` `FirmwareWriter` (feature `firmware-writer`) |

Protocol crates do not depend on boards, products, vendor SDKs, logging
transports, or platform diagnostics.

## Platform, board, and product crates

- `<chip>-hal`: generic mechanisms and radio/controller support.
- `boards/<board>`: physical wiring and exclusive resources.
- `products/<product>`: identity, profile, policy, linker, persistence, OTA.
- `examples/<target-role>`: composition root.
- `bootloaders/bl702-boot`, `bootloaders/cc2340r5-boot`: own boot loaders
  built on `mcuboot-image`.

Sensor drivers are not part of this repository; they live in
[zigbee-rs-drivers](https://github.com/faronov/zigbee-rs-drivers) behind the
async `zigbee_sensor::Sensor` trait, and examples pull them as git
dependencies pinned by revision.

See [Architecture](../getting-started/architecture.md) and the
[platform guides](../platform-guides/nrf.md) for concrete compositions.
