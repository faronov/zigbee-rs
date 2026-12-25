**English** | [Русский](coordinator-router.ru.md)

# Coordinator and Router Applications

Logical role and hardware parent capability are compile-time types.

## Runtime roles

```rust,ignore
let end_device = ZigbeeDevice::builder(mac).build();
let relay = ZigbeeDevice::builder(mac).build_relay();
let parent = ZigbeeDevice::builder(parent_mac).build_router();
let coordinator = ZigbeeDevice::builder(parent_mac).build_coordinator();
```

| role | routes | admits children | MAC bound |
|---|---:|---:|---|
| `EndDevice` | no | no | `MacDriver` |
| `RelayRouter` | yes | no | `router` feature + `ParentMacDriver` |
| `Router` | yes | yes | `router` feature + `ParentMacDriver` |

`router-app` requires centralized TCLK commissioning even with default
features disabled; its defaults additionally select distributed security and
groups. This does not select a routing role. A relay, parent-router, or
coordinator product must opt into routing explicitly:

```toml
router-app = { path = "../../apps/router", features = ["router"] }
```

`router` also enables `application-link-key-installation`.
`TrustCenterCoordinatorApp` additionally needs the `trust-center` feature
(which implies `router`).

An always-on End Device leaves that feature disabled, so the dependency graph
does not carry route, parent, or child-table capacities.

Parent-only APIs are not exposed to an end device or relay. A backend without
association responses, pending transactions, and indirect delivery cannot
construct or advertise any Router descriptor.

The sealed `ParentMacDriver` is implemented by the shared
`SoftMacCore<P, Parent<..>>` role, by the STM32WB `Stm32wbMac` (ST's MAC on
CPU2) and by host-only `MockMac`. The parent role is the router MAC of the
soft-MAC router images (for example `NrfRouterMac`, `EspRouterMac`,
`Cc26x2RouterMac`, `Efr32s2RouterMac`, `Bl702RouterMac` and the TLSR8258
`TelinkRouterMac`; see [MAC Layer & Backends](../core-concepts/mac.md)).
It advertises router capability, and coordinator capability only with the
`zigbee-mac` feature `pan-coordinator` (MLME-START as PAN coordinator,
short address `0x0000`). The ZRHP NCP images enable it; `Stm32wbMac` reports
`coordinator: false`. End-device MACs use non-parent capability descriptors.

## Application frontends

`apps/router` adds role-specific startup, persistence, and finite lifecycle:

| frontend | runtime role | children | startup |
|---|---|---|---|
| `AlwaysOnEndDeviceApp` | `EndDevice` | none | steering or persisted resume |
| `RelayRouterApp` | `RelayRouter` | `NoChildren` | steering or persisted resume |
| `ParentRouterApp` | `Router` | `PersistentChildren<C>` | steering or persisted resume |
| `DistributedRouterApp` | `Router` | `PersistentChildren<C>` | distributed formation or persisted-PAN restart |
| `CoordinatorApp` | `Router` | `PersistentChildren<C>` | formation or persisted-PAN restart |
| `TrustCenterCoordinatorApp` | `Router` | `PersistentChildren<C>` plus durable TC devices | centralized formation/restart and TC transaction recovery |

Relay and parent frontends cannot construct a coordinator formation future.
`DistributedRouterApp` can construct only router-owned distributed formation;
`CoordinatorApp` can construct only centralized coordinator formation. Their
pending Join/Toggle actions use the same statically selected path, so a
distributed product cannot accidentally fall back to centralized steering.

```rust,ignore
let mut app = RelayRouterApp::new(
    ZigbeeNode::new(&mut device, &mut security_store, &mut profile),
    NoChildren,
    &policy,
    RouterParts::new(status, supervisor, diagnostics),
)?;

app.initialize().await?;
loop {
    let events = app.step().await?;
    // Synchronize fitted relay/light hardware after profile command handling.
}
```

`run()` is the infinite convenience wrapper. `StepEvents` returns at most one
incoming event and one tick event from the bounded cycle.

### Leave and the commissioning button

After a Leave without rejoin (coordinator Mgmt_Leave or NWK Leave, Trust
Center Remove-Device, a remove-children cascade, or a local Leave) a joining
frontend commits factory-new state and makes no automatic network search.
`awaiting_commissioning_request()` reports this state until the composition
root calls `request_commissioning()`, normally from a button. The request also
skips a running join backoff and returns `false` (doing nothing) while joined
or while a factory reset is pending, so a product can route its ordinary
short-press action to it without breaking the joined behavior. A forming
coordinator re-forms immediately, `urgent_factory_reset_and_recommission()`
still steers immediately, and a power cycle of a factory-new node starts
steering with the policy backoff.

| product | gesture | after Leave without a press |
|---|---|---|
| `examples/nrf52840-router`, `examples/nrf52833-sensor` (ED and router bins) | Button 1 short press requests commissioning; 3 s hold factory-resets | LED1 dark, waits |
| `examples/telink-tlsr8258-router` | no button fitted on TB-04 | red LED solid, waits until power cycle |
| `examples/mock-light` | simulated press in the host demo | waits |

## Relay versus parent

### nRF52840 / nRF52833

The `ed` bins (`nrf52840-ed`, `nrf52833-ed`) use:

```text
AlwaysOnEndDeviceApp + EndDevice + NoChildren
```

They are receiver-on End Devices and do not link routing, route maintenance,
Link Status, child admission, pending transactions, or indirect delivery.

The `router` bins (`nrf52840-router`, `nrf52833-router`) use `ParentRouterApp`
over `NrfRouterMac` = `SoftMacCore<NrfIsrRadioPhy, Parent<8, 8, 0>>`. The
RADIO ISR sends the Imm-Ack and sets Frame Pending from a HAL source-match
table; see the [nRF platform guide](../platform-guides/nrf.md#node-roles).

### TLSR8258

`TelinkRouterMac`, the shared `SoftMacCore` parent role over
`TelinkRadioPhy`, supplies parent operations. The HAL's ISR ACK path keeps the
Frame Pending source-match table. The product uses:

```text
ParentRouterApp + Router + PersistentChildren
```

The app restores the child table only after network resume, clears stale
foreign/corrupt state, persists changes when dirty, and clears it before
factory-reset recommissioning.

### Distributed router

A product that owns a distributed-security PAN uses:

```text
DistributedRouterApp + Router + PersistentChildren
```

It must call `set_distributed_security_link_key()` with its certified
product key before `initialize()`. Formation without a provisioned key is
rejected. The public BDB `D0..DF` key is for test/certification images only.

## Coordinator startup

`CoordinatorApp::initialize()` selects one of two typed paths:

- no persisted commissioned state: form a network and persist PAN/key state;
- valid persisted coordinator state: restart the same PAN without re-forming
  or associating.

`examples/mock-coordinator` host-tests both paths with finite initialization
and steps.

Coordinator formation still requires a real entropy source and a
`ParentMacDriver`. A platform must not return fake entropy or silently accept
unsupported parent operations.

On hardware, the coordinator and Trust Center run as a ZRHP network
co-processor: `apps/ncp-coordinator` composes `TrustCenterCoordinatorApp`
behind the [host protocol](host-protocol.md), and the host starts, forms or
restores the network. A coordinator that forms a network on its own, without
a host, has no production image; it is host-tested.

`TrustCenterCoordinatorApp` adds the authoritative durable Trust Center. It
restores all individual link keys and counter reservations, re-applies the
security journal's APS replay floors against those keys, and only then resumes
pending security transactions and receive. A failed restore closes the barrier;
the next `step()` retries it before RX or ticking. `TrustCenterRuntime::poll()`
and security indications never implicitly initialize a missing key table.
`TrustCenterCoordinatorApp::initialize()` enters this barrier through
`TrustCenterRuntime::initialize_with_security_store(device, replay_store)`;
the separate restore/resume phases are private.
The app also exposes
`request_network_key_rotation().await`. The BDB
`trust_center_network_key_update_period` can trigger the same broadcast or
router-only unicast rotation automatically. The unicast router list is learned
from authenticated `Device_annce`; an incomplete list is reported explicitly.
Broadcast rotation also journals and restores forwarding to the coordinator's
own sleepy children. Products configure the profile maximum polling interval
before initialization; the TC propagation grace is at least 30 seconds and
never shorter than that parent's configured forwarding window.

## Persistence

Parent products use separate stores:

- `SecurityStateJournal` for network keys, outgoing counter reservations, and
  incoming APS replay floors (incoming NWK floors are RAM-only);
- `ChildTableJournal` for child identity/configuration snapshots.
- an `ApsTableStore` for network-bound bindings, groups, and application link
  keys when the product selects `PersistentApsTables<A>`.

`application-link-key-installation` is an optional product capability.
`NoApsTables` keeps it disabled. With the feature and persistent APS tables,
receipt commits the APS snapshot before the APS replay floor and releases any
compatibility acknowledgement for a legacy incoming AR=1 command only after
both commits. Normal security commands use AR=0, with no APS retransmission.
This ordering makes repeated delivery safe on either side of a reboot without
resetting an already stored key's counters.

An authoritative Coordinator adds `TrustCenterDeviceJournal` for its device
and link-key table, APS counter reservations, Remove-Device/application-key
transactions, and Network-Key rotation progress. Rotation key material remains
in `SecurityStateJournal`; the two journals use an explicit checkpoint order
so no reboot can advertise a key that was never durably staged or clear a
transaction before local activation is durable.

Repeated `Update-Device(DeviceLeft)` for an unknown or already-revoked peer
is idempotent. A denied secured rejoin uses a separate durable removal intent,
not an admitted device or fabricated link-key entry. The intent survives a
restart until local parent-command submission/removal and replay retirement
finish. This send bookkeeping is not evidence of remote removal or APS ACK.
Protocol rejection is not a fatal error; storage and capacity errors still
propagate instead of acknowledging an uncommitted transaction.

The child record is bound to the extended PAN ID. It never stores security
counters. Factory reset clears both stores in the correct order before
recommissioning.

Child-journal version 5 records the complete parent-side NWK lifecycle:
pending Trust Center Remove-Device, selected conflict-reassignment address,
pending DeviceLeft notification, and a remove-children Leave cascade. A
sleepy child's Leave remains indirect until its MAC transmission succeeds; a
remote `Update-Device(DeviceLeft)` remains durable until successful lower-layer
submission and its journal completion, without waiting for APS ACK. Neither
enqueue nor submission proves TC processing. Failed completion writes retry
without another submission within that boot; reboot may repeat the durable
intent. The parent does not begin its own Leave/Rejoin until every child
removal and local-send completion is checkpointed.

TLSR8258 TB-04 partitions:

```text
0x70000..0x72000  APS binding/group/application-key table
0x72000..0x74000  child table
0x74000..0x76000  security state
0x76000..0x78000  factory EUI/config
```

The nRF always-on End Device has only its security journal; it has no router
or child storage.

Incoming NWK replay floors are RAM-only (see
[NV Storage](nv-storage.md#incoming-nwk-replay-floors-are-ram-only)), so
relayed and neighbour traffic does not write the journal; only APS-secured
frames append replay records. When the 64-entry router replay table is full,
a router evicts only a floor whose sender has been silent for the stale
timeout (default one hour, `NwkSecurity::set_replay_stale_timeout_secs`) and
is neither its parent nor a child; otherwise the new sender is refused and
counted in `replay_table_full`.

The legacy 4 KiB-per-sector journal geometry is not a production Coordinator
default. With the full router replay table it leaves only 12 append commits
after a rollover snapshot. A Coordinator or busy parent product must provision
larger logical sectors (for example 16 KiB each), assert the resulting
`FULL_TABLE_APPEND_CAPACITY`, and qualify erase endurance under expected
traffic.

## Shared protocol behavior

The typed application wraps the same runtime/NWK implementation for:

- routing and route discovery;
- Link Status and neighbor aging;
- R22 many-to-one/source routing;
- address/PAN conflict handling;
- secured APS/NWK forwarding;
- parent command servicing and child timeout only for the parent role.

Host/runtime tests cover role splitting and protocol vectors. Timing-sensitive
forwarding, child admission, indirect delivery, and multi-router behavior
still require independent packet captures and HIL.

### Devices that poll but are no children

A parent can lose a child that does not know it: a coordinator restored
without the child's entry, a replaced or reset radio, a child aged out. The
radio still acknowledges its polls, so the child stays, and nothing sent to it
arrives. As R22 §3.6.10.4 requires, a router or the coordinator answers a poll
from a short address it does not know with a NWK Leave request that asks the
device to rejoin (NWK-secured, unicast, radius 1, rejoin 1, remove children 0,
no destination IEEE address). The device then does a secured rejoin, which
needs no open network and keeps its keys and counters.

- **When it goes out.** A sleepy device only listens after an ACK with Frame
  Pending set, and the radio has acknowledged the first poll before the stack
  knows of it. That poll sets Frame Pending for the device; its next poll gets
  the Leave, however much later it comes. Nothing is queued in between.
- **Who gets none.** Children, joining and rejoining devices included (they
  are in the child table before they poll with their short address), polls to
  another parent, polls with an extended address (they belong to an
  association), and everyone while the network is not up or has no NWK
  security.
- **Another device at that address.** The Leave does not name the device it is
  for, so a router with the same short address would obey it too. None is sent
  to an address of a neighbor or of a device reached through another router,
  nor, while the neighbor table is full, to any address the parent knows. For
  3 min after the network starts or is restored, and after an address conflict,
  none is sent at all: the routers around have to be heard first.
- **Removed devices.** A child that was removed on purpose but slept through
  its three Leave requests is not asked back. When it polls again it gets the
  Leave without rejoin, which completes the removal. The parent remembers the
  last 8 such addresses, until a device joins at that address or the network
  changes; not across its own restart. After one, the device is asked back like
  a lost one, and the Trust Center or host that removed it has to do it again
  (the zigbee-rs hub does, it keeps a list).
- **Limits.** Anyone can send a poll. The parent follows 4 devices at a time
  (8 in the full-size NCP) and keeps a place for 2 h for a device it has yet to
  hear again; more devices wait their turn. It asks one device again after 1
  min, then 2, 4 … 64 min, and sends at most 8 Leaves at once and one more
  every 15 s. The most
  that polls can use up is 5,760 frame counters a day, six counter
  reservations in flash. A Frame Pending entry a real child needs is taken
  back.

| radio | Frame Pending for an unknown device |
|---|---|
| ESP32-H2/C5/C6, ESP32-S31 (ESP-IDF driver), EFR32 Series 2 (`isr-ack`), nRF52, TLSR8258, CC26x2, BL702 | yes, from the second poll on |
| STM32WB | the coprocessor holds the frame for about 7.7 s, so only a device that polls more often gets it |
| EFR32 Series 1, PHY62x2 | no: these have no Frame Pending table and cannot serve sleepy children at all |

## Validation status

| product | validation |
|---|---|
| nRF52840 always-on End Device | builds, layout/role-symbol gates pass on `SoftMacCore<NrfRadioPhy>`; complete HIL acceptance open |
| TLSR8258 parent router | the physical `0x70000` application boundary and journals are protected; on `SoftMacCore`: ZHA join, interview, resume after reset and >18 min stable on one TB-04 (see the Telink guide); first-attempt child join/interview open |
| coordinator / Trust Center (ZRHP NCP) | lab-tested per board: formation and reset/resume on the nRF52840 DK and PCA10059, ESP32-H2, ESP32-C6, ESP32-S31 and EFR32MG24 BRD4187A; device joins with unique TCLK on the H2, the DK, the S31 and the BRD4187A, a sleepy end device's join on the PCA10059; backup/restore on the H2 and the BRD4187A (see the NCP README's [hardware status](https://github.com/faronov/zigbee-rs/blob/master/apps/ncp-coordinator/README.md#hardware-status)); CC2652P7 build-only; multi-device and long-run HIL and certification open |
| coordinator without a host | finite formation/restart host-tested (`examples/mock-coordinator`); no production image |

Do not call a non-parent backend a router, and do not call a host-tested
coordinator hardware-supported.
