**English** | [Русский](zdo.ru.md)

# The ZDO Layer (Zigbee Device Objects)

The **Zigbee Device Object (ZDO)** layer is your device's "identity card" and
"phone book" combined.  It answers questions like *"Who is at NWK address
0x1A2B?"*, *"What clusters does endpoint 3 support?"*, and *"Please create a
binding between these two devices."*  All of this traffic flows over **APS
endpoint 0** using the **Zigbee Device Profile (ZDP, profile ID 0x0000)**.

```text
┌─────────────────────────────────────────┐
│  Application / ZCL / BDB                │
└───────────────┬─────────────────────────┘
┌───────────────┴─────────────────────────┐
│  ZDO Layer (zigbee-zdo)                 │
│  ├── descriptors   — node/power/simple  │
│  ├── discovery     — addr/desc/EP/match │
│  ├── binding_mgmt  — bind/unbind        │
│  ├── network_mgmt  — mgmt LQI/RTG/…    │
│  ├── device_announce                    │
│  ├── parent_annce  — R22 child recon.   │
│  └── handler       — ZDP dispatcher     │
└───────────────┬─────────────────────────┘
                │  APS endpoint 0
┌───────────────┴─────────────────────────┐
│  APS Layer (zigbee-aps)                 │
└─────────────────────────────────────────┘
```

The `zigbee-zdo` crate is `#![no_std]` and builds for bare-metal targets.

## The `ZdoLayer` Struct

`ZdoLayer<M: MacDriver>` owns the APS layer and all ZDO-local state:
descriptors, the endpoint registry, address caches, and a pending
request-response table for correlating ZDP transactions.

```rust
use zigbee_zdo::ZdoLayer;
use zigbee_aps::ApsLayer;

let zdo = ZdoLayer::new(aps_layer);
```

In practice you access it through `BdbLayer`:

```rust
let zdo: &ZdoLayer<_> = bdb.zdo();
let zdo_mut = bdb.zdo_mut();
```

### Key Accessors

| Method | Returns | Purpose |
|---|---|---|
| `zdo.aps()` | `&ApsLayer<M>` | Read APS / NWK state |
| `zdo.aps_mut()` | `&mut ApsLayer<M>` | Send frames, manage bindings |
| `zdo.nwk()` | `&NwkLayer<M>` | Shortcut to NWK layer |
| `zdo.nwk_mut()` | `&mut NwkLayer<M>` | NWK management |
| `zdo.node_descriptor()` | `&NodeDescriptor` | This device's node descriptor |
| `zdo.power_descriptor()` | `&PowerDescriptor` | This device's power descriptor |
| `zdo.get_local_descriptor(ep)` | `Option<&SimpleDescriptor>` | Simple descriptor for an endpoint |

### Client Requests Are Event-Driven

Outgoing requests do not block for the response. A `start_*` method sends the
request, registers it in the pending-response table and returns its slot
(plus the TSN for most requests). Poll `take_response(slot)` from your own
tick/poll step — it yields the response body *after* the TSN, which you parse
with the matching `*Rsp::parse` — and call `cancel_pending(slot)` on your own
timeout; the table never expires ordinary requests itself.

| Helper | Request |
|---|---|
| `start_node_desc_req(dst)` → `slot` | Node_Desc_req for `dst` |
| `start_ieee_addr_req(dst)` → `(slot, tsn)` | IEEE_addr_req (always `RequestType::Single`) |
| `start_active_ep_req(dst)` → `(slot, tsn)` | Active_EP_req |
| `start_simple_desc_req(dst, ep)` → `(slot, tsn)` | Simple_Desc_req |
| `start_match_desc_req(dst, profile, in, out)` → `(slot, tsn)` | Match_Desc_req |
| `start_bind_req(dst, &BindReq)` / `start_unbind_req(..)` → `(slot, tsn)` | Bind_req / Unbind_req |

The older one-shot `active_ep_req`, `simple_desc_req` and `match_desc_req` are
deprecated: they send the request, release the slot and always return
`Err(ZdpStatus::Timeout)`.  `bind_req` / `unbind_req` take a
`zigbee_aps::binding::BindingEntry` and are fire-and-forget.

## ZDP Cluster IDs

Every ZDP command has a request cluster ID and a response cluster ID.  The
response ID is always `request_id | 0x8000`:

| Service | Request | Response |
|---|---|---|
| NWK_addr | `0x0000` | `0x8000` |
| IEEE_addr | `0x0001` | `0x8001` |
| Node_Desc | `0x0002` | `0x8002` |
| Power_Desc | `0x0003` | `0x8003` |
| Simple_Desc | `0x0004` | `0x8004` |
| Active_EP | `0x0005` | `0x8005` |
| Match_Desc | `0x0006` | `0x8006` |
| Device_annce | `0x0013` | — |
| Bind | `0x0021` | `0x8021` |
| Unbind | `0x0022` | `0x8022` |
| Mgmt_Lqi | `0x0031` | `0x8031` |
| Mgmt_Rtg | `0x0032` | `0x8032` |
| Mgmt_Bind | `0x0033` | `0x8033` |
| Mgmt_Leave | `0x0034` | `0x8034` |
| Mgmt_Permit_Joining | `0x0036` | `0x8036` |
| Mgmt_NWK_Update | `0x0038` | `0x8038` |
| Parent_annce | `0x001F` | `0x801F` |

**Energy scan (`Mgmt_NWK_Update_req`, duration 0–5).** The device does the
requested number of scans (`ScanCount`, at most 5) and sends one response for
each, with the channels it really measured. It measures one channel at a time.
Before the next one it spends at least as long on its own channel and does its
other work, so five scans of all channels with duration 5 take about 80 s. One
request at a time. After it comes a pause of four times the measuring time, at
least 5 s, so that nobody can keep the device deaf. A request during the scan
or the pause gets `TABLE_FULL`, a broadcast one is dropped. A scan ends without
a report when the device leaves or loses its network.

**Who may change the channel or the manager (duration 0xFE, 0xFF).** Only the
network manager (`nwkManagerAddr`) and, in a network with a Trust Center, the
coordinator. Others get `NOT_AUTHORIZED`. In a network with a Trust Center only
the coordinator can become manager; a command that names another one is dropped
without an answer. A channel change names exactly one channel. Broadcasts are
never answered. On a coordinator that is its own manager nobody can change
either over the air. On a router the check stops a device that sends such a
command by mistake, not one that forges the sender: any device with the network
key can do that.

**A network without a Trust Center.** Its manager is usually the router that
founded it, with an address of its own, and nothing tells a joining device which
one that is. As long as `nwkManagerAddr` is `0x0000`, an address nobody has
there, it means "not known", and a change is taken from anybody. Otherwise the
device would stay behind when the network moves to another channel. Once a
command has named a manager, only that one is followed. The manager is not kept
over a restart.

**New network manager (duration 0xFF).** The channel mask of the command is
stored with the manager (`apsChannelMask`), under the same update identifier.
A mask without a 2.4 GHz channel leaves the present one. The stack only stores
the mask; it is not kept over a restart.

## Incoming Request Policy

`ZdoLayer::handle_indication` decides what to send back from the indication's
own destination address mode and address, compared against this node's short
address. A frame is treated as unicast only when it was individually
addressed; group deliveries and the four NWK broadcast addresses (`0xFFFF`,
`0xFFFD`, `0xFFFC`, `0xFFFB`) are not.

| Incoming frame | Response |
|---|---|
| Supported request, unicast | Normal response cluster |
| Supported discovery broadcast that matches this node | Normal response cluster |
| Broadcast address discovery miss | Silent |
| Broadcast `Mgmt_Permit_Joining_req` | Apply the request, no response |
| Unsupported request cluster, unicast | `cluster \| 0x8000` with `[TSN, NOT_SUPPORTED(0x84)]` |
| Unsupported request cluster, broadcast or group | Dropped |
| Malformed known request, unicast | Rejected without emitting a malformed response |
| Malformed known request, broadcast or group | Dropped |
| Response cluster (bit 15 set) with no pending request | Dropped — never answered |
| `Match_Desc_req` broadcast with no match | Silent |
| `Match_Desc_req` unicast with no match | `NO_MATCH` |

A "not supported" or "no match" reply from every receiver of a broadcast is a
broadcast storm, so those cases stay silent; a unicast requester always gets a
status for unsupported request clusters. Malformed known requests are not
answered with a status-only body because most defined response clusters require
additional mandatory fields even on failure.

## Stack Compliance Revision

Node Descriptor server-mask bits 9..=15 carry the Stack Compliance Revision.
This stack advertises **revision 22** (Zigbee Core R22) via
`zigbee_zdo::descriptors::STACK_COMPLIANCE_REVISION`; a device that leaves the
field at 0 is treated as pre-R21 by certified coordinators. `zigbee-runtime`
sets it in both builder paths (`build()` and `build_into()`).

Service bits are only claimed where the stack provides the service: a
coordinator sets Primary Trust Center (bit 0) because it forms a centralized
network and transports the network key; routers and end devices claim no
services. Network Manager and the binding/discovery cache bits stay clear.

```rust
use zigbee_zdo::descriptors::{NodeDescriptor, STACK_COMPLIANCE_REVISION};

let server_mask = NodeDescriptor::server_mask(
    NodeDescriptor::SERVER_PRIMARY_TRUST_CENTER,
    STACK_COMPLIANCE_REVISION,
); // 0x2C01
```

## Device Discovery

Device discovery lets you translate between the two types of addresses in a
Zigbee network: the 16-bit NWK short address (changes when a device rejoins)
and the 64-bit IEEE extended address (permanent, factory-programmed).

### NWK_addr_req — Find a Short Address

*"I know this device's IEEE address.  What is its current NWK short address?"*

```rust
use zigbee_zdo::discovery::{NwkAddrReq, NwkAddrRsp, RequestType};

let req = NwkAddrReq {
    ieee_addr: target_ieee,
    request_type: RequestType::Single,
    start_index: 0,
};
let mut buf = [0u8; NwkAddrReq::MIN_SIZE];
let len = req.serialize(&mut buf)?;   // payload after the TSN

// ... later, parse the NWK_addr_rsp body (after the TSN):
let rsp = NwkAddrRsp::parse(body)?;
println!("Device is at NWK 0x{:04X}", rsp.nwk_addr.0);
```

`ZdoLayer` has no client helper for NWK_addr_req; the `discovery` structs
serialize the request and parse the response, and incoming NWK_addr_req /
IEEE_addr_req frames are answered by `handle_indication` (a broadcast miss
stays silent).

The response includes the status, the IEEE address echo, and the resolved NWK
address.  If `RequestType::Extended` is used, it also lists associated devices
(children).

### IEEE_addr_req — Find an IEEE Address

The inverse operation: *"I see NWK address 0x1A2B on the network.  What is its
permanent IEEE address?"*

```rust
use zigbee_zdo::discovery::IeeeAddrRsp;

let (slot, _tsn) = zdo.start_ieee_addr_req(ShortAddress(0x1A2B)).await?;

// ... later, from your poll step:
if let Some(body) = zdo.take_response(slot) {
    let rsp = IeeeAddrRsp::parse(&body)?;
    println!("IEEE address: {:02X?}", rsp.ieee_addr);
}
```

The response type `IeeeAddrRsp` is a type alias for `NwkAddrRsp` — both
carry the same fields.

## Service Discovery

Service discovery answers the question: *"What does this device do?"*

### Node_Desc_req — What Kind of Device?

The Node Descriptor tells you the logical type (Coordinator, Router, or End
Device), frequency band, MAC capabilities, manufacturer code, and buffer sizes.

```rust
use zigbee_zdo::discovery::NodeDescRsp;

let slot = zdo.start_node_desc_req(ShortAddress(0x1A2B)).await?;

// ... later, from your poll step:
if let Some(body) = zdo.take_response(slot) {
    let rsp = NodeDescRsp::parse(&body)?;
    if let Some(desc) = rsp.node_descriptor {
        println!("Logical type: {:?}", desc.logical_type);
        println!("Manufacturer: 0x{:04X}", desc.manufacturer_code);
        println!("Max buffer: {} bytes", desc.max_buffer_size);
    }
}
```

The `NodeDescriptor` struct (13 bytes on the wire):

```rust
pub struct NodeDescriptor {
    pub logical_type: LogicalType,         // Coordinator / Router / EndDevice
    pub complex_desc_available: bool,
    pub user_desc_available: bool,
    pub aps_flags: u8,
    pub frequency_band: u8,               // bit 3 = 2.4 GHz
    pub mac_capabilities: u8,
    pub manufacturer_code: u16,
    pub max_buffer_size: u8,
    pub max_incoming_transfer: u16,
    pub server_mask: u16,
    pub max_outgoing_transfer: u16,
    pub descriptor_capabilities: u8,
}
```

### Simple_Desc_req — What Clusters on This Endpoint?

The Simple Descriptor is the most important descriptor for application
interoperability.  It tells you the profile, device type, and the exact list
of input (server) and output (client) clusters on an endpoint.

```rust
use zigbee_zdo::discovery::SimpleDescRsp;

let (slot, _tsn) = zdo.start_simple_desc_req(ShortAddress(0x1A2B), 1).await?;

// ... later, from your poll step:
if let Some(body) = zdo.take_response(slot) {
    let rsp = SimpleDescRsp::parse(&body)?;
    if let Some(desc) = rsp.simple_descriptor {
        println!("Profile: 0x{:04X}", desc.profile_id);
        println!("Device ID: 0x{:04X}", desc.device_id);
        println!("Input clusters: {:04X?}", desc.input_clusters);
        println!("Output clusters: {:04X?}", desc.output_clusters);
    }
}
```

The `SimpleDescriptor` struct:

```rust
pub struct SimpleDescriptor {
    pub endpoint: u8,
    pub profile_id: u16,           // e.g. 0x0104 (HA)
    pub device_id: u16,            // e.g. 0x0302 (Temperature Sensor)
    pub device_version: u8,
    pub input_clusters: Vec<u16, MAX_CLUSTERS>,   // server clusters
    pub output_clusters: Vec<u16, MAX_CLUSTERS>,  // client clusters
}
```

Up to **`MAX_CLUSTERS` (16)** input and 16 output clusters per descriptor.

### Active_EP_req — Which Endpoints Are Active?

Before you can query simple descriptors, you need to know which endpoints exist:

```rust
use zigbee_zdo::discovery::ActiveEpRsp;

let (slot, _tsn) = zdo.start_active_ep_req(ShortAddress(0x1A2B)).await?;

// ... later, from your poll step:
if let Some(body) = zdo.take_response(slot) {
    let rsp = ActiveEpRsp::parse(&body)?;
    for &ep in &rsp.active_ep_list {
        println!("Endpoint {} is active", ep);
        // Now query Simple_Desc for each endpoint
    }
}
```

### Match_Desc_req — Find Compatible Endpoints

*"Who on this device (or the whole network) supports the On/Off cluster?"*

```rust
use zigbee_zdo::discovery::MatchDescRsp;

let (slot, _tsn) = zdo.start_match_desc_req(
    ShortAddress(0xFFFD), // broadcast
    0x0104,               // Home Automation
    &[0x0006],            // On/Off (server)
    &[],
).await?;

// ... later, from your poll step:
if let Some(body) = zdo.take_response(slot) {
    let rsp = MatchDescRsp::parse(&body)?;
    for &ep in &rsp.match_list {
        println!("Matching endpoint: {}", ep);
    }
}
```

A pending slot holds a single response, so a broadcast request completes with
the first matching reply. Cluster lists that do not fit one ZDP frame
(`ZDP_MAX_PAYLOAD` = 82 bytes) are rejected with `InvRequestType`.

## Other Descriptors

### PowerDescriptor

Reports the device's power configuration (2 bytes on the wire):

```rust
pub struct PowerDescriptor {
    pub current_power_mode: u8,         // 0 = on, synced with receiver
    pub available_power_sources: u8,    // bitmask (mains, battery, …)
    pub current_power_source: u8,       // which source is active
    pub current_power_level: u8,        // 0x0C = 100%
}
```

### ComplexDescriptor

A list of compressed XML tags describing additional device capabilities
(rarely used in practice):

```rust
pub struct ComplexDescriptor {
    pub data: Vec<u8, 64>,  // raw bytes
}
```

### UserDescriptor

Up to 16 characters of user-settable text (like a friendly name):

```rust
pub struct UserDescriptor {
    pub data: Vec<u8, 16>,  // ASCII text
}
```

## Binding Management

ZDP provides over-the-air commands to create and remove bindings on remote
devices.  These are different from the local `APSME-BIND` / `APSME-UNBIND` —
here you're asking *another device* to update *its* binding table.

### Bind_req

```rust
use zigbee_zdo::binding_mgmt::{BindReq, BindRsp, BindTarget};

let req = BindReq {
    src_addr: sensor_ieee,       // source device (the one creating the binding)
    src_endpoint: 1,
    cluster_id: 0x0402,          // Temperature Measurement
    dst: BindTarget::Unicast {
        dst_addr: gateway_ieee,
        dst_endpoint: 1,
    },
};

// Send Bind_req to the sensor device
let (slot, _tsn) = zdo.start_bind_req(sensor_nwk_addr, &req).await?;

// ... later, from your poll step:
if let Some(body) = zdo.take_response(slot) {
    let rsp = BindRsp::parse(&body)?;
    assert_eq!(rsp.status, ZdpStatus::Success);
}
```

The `BindTarget` enum mirrors APS binding destinations:

```rust
pub enum BindTarget {
    Group(u16),
    Unicast { dst_addr: IeeeAddress, dst_endpoint: u8 },
}
```

### Unbind_req

Structurally identical to Bind_req — `UnbindReq` is a type alias for `BindReq`,
and `UnbindRsp` is a type alias for `BindRsp`:

```rust
let (slot, _tsn) = zdo.start_unbind_req(sensor_nwk_addr, &req).await?;
```

## Network Management

Network management commands let you query and control the Zigbee mesh topology.
These are essential tools for diagnostics and network administration.

Incoming Mgmt_Lqi/Rtg/Bind/Leave/Permit_Joining/NWK_Update requests are
answered by `handle_indication`. Apart from `mgmt_permit_joining_req`,
`ZdoLayer` has no client helpers for them: the `network_mgmt` structs
serialize the requests and parse the response bodies (after the TSN), as in
the snippets below.

### Mgmt_Lqi_req — Neighbor Table

Query a device's neighbor table to map the mesh topology.  Each record
includes the neighbor's address, link quality (LQI), relationship, and
device type.

```rust
use zigbee_zdo::network_mgmt::{MgmtLqiReq, MgmtLqiRsp, NeighborTableRecord};

let req = MgmtLqiReq { start_index: 0 };
let len = req.serialize(&mut buf)?;
// ... send it, then parse the Mgmt_Lqi_rsp body:
let rsp = MgmtLqiRsp::parse(body)?;

for neighbor in &rsp.neighbor_table_list {
    println!(
        "  0x{:04X} LQI={} type={} rel={}",
        neighbor.network_addr.0,
        neighbor.lqi,
        neighbor.device_type,     // 0=Coord, 1=Router, 2=ED, 3=unknown
        neighbor.relationship,    // 0=parent, 1=child, 2=sibling, 3=none, 4=prev child
    );
}
```

The `NeighborTableRecord` (22 bytes each):

```rust
pub struct NeighborTableRecord {
    pub extended_pan_id: [u8; 8],
    pub extended_addr: IeeeAddress,
    pub network_addr: ShortAddress,
    pub device_type: u8,        // 2-bit: 0=Coord, 1=Router, 2=EndDevice, 3=unknown
    pub rx_on_when_idle: u8,    // 2-bit: 0=off, 1=on, 2=unknown
    pub relationship: u8,       // 3-bit: 0=parent, 1=child, 2=sibling, 3=none, 4=prev child
    pub permit_joining: u8,     // 2-bit: 0=no, 1=yes, 2=unknown
    pub depth: u8,
    pub lqi: u8,
}
```

### Mgmt_Rtg_req — Routing Table

Query a router's routing table to understand message paths:

```rust
use zigbee_zdo::network_mgmt::{MgmtRtgReq, MgmtRtgRsp};

let req = MgmtRtgReq { start_index: 0 }; // alias of MgmtLqiReq
let rsp = MgmtRtgRsp::parse(body)?;

for route in &rsp.routing_table_list {
    println!(
        "  dst=0x{:04X} → next_hop=0x{:04X} status={}",
        route.dst_addr.0,
        route.next_hop.0,
        route.status,             // 3-bit route status
    );
}
```

### Mgmt_Bind_req — Remote Binding Table

Query another device's binding table:

```rust
use zigbee_zdo::network_mgmt::{MgmtBindReq, MgmtBindRsp};

let req = MgmtBindReq { start_index: 0 }; // alias of MgmtLqiReq
let rsp = MgmtBindRsp::parse(body)?;

for entry in &rsp.binding_table_list {
    println!(
        "  ep {} cluster 0x{:04X} → {:?}",
        entry.src_endpoint,
        entry.cluster_id,
        entry.dst,
    );
}
```

### Mgmt_Leave_req — Ask a Device to Leave

Tell a device to leave the network (optionally removing its children too):

```rust
use zigbee_zdo::network_mgmt::MgmtLeaveReq;

let req = MgmtLeaveReq {
    device_address: device_ieee,
    remove_children: false,
    rejoin: false,
};
let len = req.serialize(&mut buf)?;
```

For an incoming self-targeted request, `remove_children` does not make the
leave unsupported. The device sends `Mgmt_Leave_rsp` first, then performs the
secured NWK leave. A non-rejoin leave clears network, binding, group, and
negotiated APS-key state while preserving the persistent frame-counter floors;
`rejoin: true` retains the credentials required for secure rejoin.

### Mgmt_Permit_Joining_req — Open/Close the Network

Control whether new devices can join through a particular router (or the whole
network via broadcast):

```rust
// Open the whole network for 180 seconds
zdo.mgmt_permit_joining_req(
    ShortAddress(0xFFFC),  // broadcast to all routers
    180,                   // duration in seconds
    true,                  // TC significance
).await?;

// Close the network
zdo.mgmt_permit_joining_req(
    ShortAddress(0xFFFC),
    0,     // 0 = close
    true,
).await?;
```

## `ZdpStatus` — All Variants

Every ZDP response carries a status code:

| Variant | Value | Meaning |
|---|---|---|
| `Success` | `0x00` | Request completed successfully |
| `InvRequestType` | `0x80` | Invalid request type field |
| `DeviceNotFound` | `0x81` | No device with the requested address |
| `InvalidEp` | `0x82` | Endpoint is not valid (0 or > 240) |
| `NotActive` | `0x83` | Endpoint exists but is not active |
| `NotSupported` | `0x84` | Request not supported on this device |
| `Timeout` | `0x85` | Request timed out |
| `NoMatch` | `0x86` | No matching descriptors found |
| `NoEntry` | `0x88` | No matching entry found (unbind, remove) |
| `NoDescriptor` | `0x89` | Requested descriptor does not exist |
| `TableFull` | `0x8C` | Binding / neighbor / routing table is full (`0x87` is reserved) |
| `IllegalRequest` | `0xA3` | Remote Trust Center policy changes are disabled |
| `TrustCenterPolicyNotSupported` | `0xAA` | TC-significant request while whitelist mode is active |

`ZdoStatus` is a backwards-compatible alias for `ZdpStatus`.

## `ZdoError`

Operations that fail locally (before reaching the network) return `ZdoError`:

```rust
pub enum ZdoError {
    BufferTooSmall,             // serialization buffer too small
    InvalidLength,              // frame shorter than expected
    InvalidData,                // reserved / malformed field
    ApsError(ApsStatus),        // APS layer error
    TableFull,                  // local table capacity exceeded
}
```

## ZDP Transaction Sequence Numbers

Every ZDP exchange is correlated by a **Transaction Sequence Number (TSN)**.
The ZDO layer manages this automatically — you don't need to track TSNs
yourself.  Internally, `ZdoLayer` maintains a pending-response table (up to
4 concurrent requests; a fifth `start_*` call fails with `TableFull`) that
matches incoming response cluster and TSN to outstanding requests. A response
to a unicast request is only accepted from the node it was sent to.

```rust
// TSN is allocated and tracked internally
let tsn = zdo.next_seq(); // wrapping u8 counter, first value seeded from IEEE + clock
```

## Device Announce

When a device joins (or rejoins) a network, it broadcasts a `Device_annce`
(cluster `0x0013`) to inform all routers of its presence:

```rust
// Automatically called by BDB steering on join, but available manually:
zdo.device_annce(my_nwk_addr, my_ieee_addr).await?;
// or, using the cached local addresses and MAC capabilities:
zdo.send_device_annce().await?;
```

This is a one-way broadcast to `0xFFFD` — there is no response. A received
`Device_annce` updates the NWK address map through the NWK address-conflict
check.

## Complete Example: Discovering a New Device

Here's how you'd discover everything about a device that just joined your
network:

```rust
// Each step starts a request and later takes its response from the
// pending table (see "Client Requests Are Event-Driven"); `wait_for` stands
// for your own poll loop around take_response() with a timeout.

// 1. We received a Device_annce — we know the NWK addr and IEEE addr
let device_nwk = ShortAddress(0x5E3F);
let device_ieee = [0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77];

// 2. Get the node descriptor — what type of device is it?
let slot = zdo.start_node_desc_req(device_nwk).await?;
let node_desc = NodeDescRsp::parse(&wait_for(&mut zdo, slot).await?)?;

if let Some(nd) = node_desc.node_descriptor {
    match nd.logical_type {
        LogicalType::EndDevice => println!("It's an end device"),
        LogicalType::Router => println!("It's a router"),
        LogicalType::Coordinator => println!("It's a coordinator"),
    }
}

// 3. Enumerate active endpoints
let (slot, _) = zdo.start_active_ep_req(device_nwk).await?;
let eps = ActiveEpRsp::parse(&wait_for(&mut zdo, slot).await?)?;

// 4. Get the simple descriptor for each endpoint
for &ep in &eps.active_ep_list {
    let (slot, _) = zdo.start_simple_desc_req(device_nwk, ep).await?;
    let sd = SimpleDescRsp::parse(&wait_for(&mut zdo, slot).await?)?;

    if let Some(desc) = sd.simple_descriptor {
        println!("Endpoint {}: profile=0x{:04X} device=0x{:04X}",
            ep, desc.profile_id, desc.device_id);
        println!("  Server clusters: {:04X?}", desc.input_clusters);
        println!("  Client clusters: {:04X?}", desc.output_clusters);
    }
}

// 5. Create a binding if we find a matching cluster
//    (BDB Finding & Binding does this automatically)
```

## Parent Announce (`Parent_annce` 0x001F / `Parent_annce_rsp` 0x801F)

`Parent_annce` is the R22 ZDP primitive a rebooted router/coordinator uses to
reconcile its **end-device** child table with the rest of the network. It is a
**ZDP** command carried over APS on endpoint 0 (not a NWK-layer command),
restricted to routing devices — an end device drops it with no further
processing (R22 §2.4.3.1.12), so the whole receive path is compiled out of a
non-`router` build and `send_parent_annce()` is a no-op on a device that cannot
route.

| Cluster | Payload | Destination |
|---------|---------|-------------|
| `Parent_annce` 0x001F | `NumberOfChildren(1)` then that many `IEEE(8)` | broadcast **0xFFFC** (all routers + coordinator) |
| `Parent_annce_rsp` 0x801F | `Status(1)`, `NumberOfChildren(1)`, then `IEEE(8)` | unicast back to the announcer |

### Generation and `apsParentAnnounceTimer`

R22 §2.4.3.1.12 requires the message when the device **has rebooted** *and* is
**joined and authenticated**. `ZigbeeDevice::restore_child_table` therefore
schedules it, and `ZigbeeDevice::announce_parent()` schedules it explicitly.
Scheduling starts `apsParentAnnounceTimer`:

```text
apsParentAnnounceTimer = apsParentAnnounceBaseTimer (10 s)
                       + random(0 ..= apsParentAnnounceJitterMax (10 s))
```

The child list is built when that timer **expires**, not when it is scheduled,
so a child that (re)joins during the delay is announced and one that leaves is
not. At construction every neighbour whose Device Type is ZigBee End Device
(0x02) is marked — R22 is explicit that Keepalive Received is *not* considered
at this point — and a router child is never included. A constructed message with
`NumberOfChildren == 0` is discarded, never sent.

A table larger than one frame is split: each **additional** message arms a fresh
jittered `apsParentAnnounceTimer` before it is sent, and a keepalive received
from a child before its message goes out removes it from that message.

Receiving a **broadcast** `Parent_annce` while this device's own timer is
running re-calculates and restarts it. That is the storm/loop guard: routers
rebooting together spread their broadcasts out instead of answering each other
immediately. Only the normative NWK-secured `0xFFFC` broadcast is accepted;
unicast, wrong-destination, and unsecured forms are dropped without changing
the child table. Receiving a valid announcement never *starts* an idle timer.

`ZigbeeDevice::announce_parent_now()` is the un-jittered escape hatch for lab
binaries and deterministic tests; production uses the scheduled path.

### Reconciliation

- **Receive `Parent_annce`** — only a neighbour whose Device Type is ZigBee End
  Device (0x02) is processed. If Keepalive Received is TRUE the parent/child
  relationship is kept unmodified and the child is reported in a
  `Parent_annce_rsp`; if it is FALSE the entry is removed. A router child is
  neither defended nor evicted.
- **Receive `Parent_annce_rsp`** — the announcer deletes its neighbour entry for
  each named end-device child; any other entry is left untouched. On a secured
  network the correlated unicast response must also be NWK/APS authenticated.

This stack's Keepalive Received is the per-neighbour `keepalive_confirmed` bit,
set by any keepalive (MAC poll, End Device Timeout Request, valid secured
traffic) or live admission, and `false` for a child restored from persistence
until it is next heard from. That gate is what makes simultaneous reboots safe:
neither router drops a child it is actually keeping alive, while an unconfirmed
restored record yields to whichever parent really serves the child.

## Orphan notification and coordinator realignment

R22 §3.6.1.4.3.2 gives the parent side of the orphan procedure. When a MAC
delivers `MacCommandEvent::OrphanNotification`, a router/coordinator compares
the orphan's extended address against its neighbour table:

- an **authenticated** `Child` match yields the short address the parent already
  holds, which is issued through `MacDriver::mlme_orphan_response` and sent as an
  IEEE 802.15.4 Coordinator Realignment (§7.3.8, frame version 0 per R22
  Annex D) carrying the PAN ID, the parent's short address, the operating
  channel and that same child address;
- anything else — an unknown device, a provisional
  `UnauthenticatedChild` that has not proven network-key possession, or a child
  that was never restored because its persisted record belonged to another
  network — terminates the procedure with **no transmission at all**.

This is why the child table must be restored before the router starts answering:
without it, a returning child is a stranger and has to associate again.

## Summary

The ZDO layer provides the essential management infrastructure for every
Zigbee network:

- **Device discovery** (`NWK_addr_req`, `IEEE_addr_req`) translates between
  address types.
- **Service discovery** (`Node_Desc`, `Simple_Desc`, `Active_EP`, `Match_Desc`)
  reveals device capabilities.
- **Binding management** (`Bind_req`, `Unbind_req`) creates and removes
  over-the-air bindings.
- **Network management** (`Mgmt_Lqi`, `Mgmt_Rtg`, `Mgmt_Bind`, `Mgmt_Leave`,
  `Mgmt_Permit_Joining`) monitors and controls the mesh.
- **Descriptors** (`NodeDescriptor`, `PowerDescriptor`, `SimpleDescriptor`,
  `ComplexDescriptor`, `UserDescriptor`) describe each device's identity and
  capabilities.

In the next chapter, we'll look at [BDB Commissioning](bdb.md) — the
standardized process of getting devices onto the network and binding them
together.
