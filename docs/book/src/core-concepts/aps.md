**English** | [Русский](aps.ru.md)

# The APS Layer

The **Application Support Sub-layer (APS)** is the bridge between your
application and the Zigbee network layer.  Every time you send a ZCL command,
report an attribute, or receive a message from another device, the data passes
through the APS layer.  Think of it as the *postal service* of a Zigbee
network — it handles addresses, tracks deliveries, encrypts letters, and
reassembles oversized packages.

```text
┌──────────────────────────────────────┐
│  ZDO / ZCL / Application             │
└──────────────┬───────────────────────┘
               │ APSDE-DATA / APSME-*
┌──────────────┴───────────────────────┐
│  APS Layer (zigbee-aps)              │
│  ├── apsde:     data service         │
│  ├── apsme:     management entity    │
│  ├── aib:       APS information base │
│  ├── binding:   binding table        │
│  ├── group:     group table          │
│  ├── frames:    APS frame codec      │
│  ├── fragment:  reassembly (+ TX)    │
│  └── security:  APS encryption       │
└──────────────┬───────────────────────┘
               │ NLDE-DATA / NLME-*
┌──────────────┴───────────────────────┐
│  NWK Layer (zigbee-nwk)              │
└──────────────────────────────────────┘
```

The `zigbee-aps` crate is a `#![no_std]` library — it compiles for bare-metal
MCUs just like the rest of zigbee-rs.

## The `ApsLayer` Struct

`ApsLayer<M: MacDriver>` is the central type.  It owns the NWK layer and all
APS-level state: the binding table, the group table, security material,
duplicate-rejection, ACK tracking, and fragment reassembly.

```rust
use zigbee_aps::ApsLayer;
use zigbee_nwk::NwkLayer;

// Create the APS layer by wrapping an existing NWK layer.
let aps = ApsLayer::new(nwk_layer);
```

You rarely construct `ApsLayer` directly — the higher-level `ZdoLayer` and
`BdbLayer` wrap it for you.  But you can always reach down:

```rust
// From a BdbLayer, reach the APS layer
let aps: &ApsLayer<_> = bdb.zdo().aps();

// Or get a mutable reference
let aps_mut = bdb.zdo_mut().aps_mut();
```

### Important Accessors

| Method | Returns | Purpose |
|---|---|---|
| `aps.nwk()` | `&NwkLayer<M>` | Read NWK state (NIB, neighbor table, …) |
| `aps.nwk_mut()` | `&mut NwkLayer<M>` | Send NWK frames, join/leave |
| `aps.aib()` | `&Aib` | Read APS Information Base attributes |
| `aps.aib_mut()` | `&mut Aib` | Write AIB attributes |
| `aps.binding_table()` | `&BindingTable` | Inspect binding entries |
| `aps.binding_table_mut()` | `&mut BindingTable` | Add/remove bindings |
| `aps.group_table()` | `&GroupTable` | Inspect group memberships |
| `aps.group_table_mut()` | `&mut GroupTable` | Add/remove groups |
| `aps.security()` | `&ApsSecurity` | Inspect link keys |
| `aps.security_mut()` | `&mut ApsSecurity` | Add/remove link keys |
| `aps.fragment_rx()` | `&FragmentReassembly` | Inspect reassembly state |

## Addressing Modes

When you send data through the APS layer, you choose an *addressing mode* that
tells the layer how to find the destination.  The `ApsAddressMode` enum
captures the four modes defined by the Zigbee specification:

```rust
#[repr(u8)]
pub enum ApsAddressMode {
    /// Indirect — look up destinations in the binding table
    Indirect  = 0x00,
    /// Group — deliver to all members of a 16-bit group
    Group     = 0x01,
    /// Direct (short) — 16-bit NWK address + endpoint
    Short     = 0x02,
    /// Direct (extended) — 64-bit IEEE address + endpoint
    Extended  = 0x03,
}
```

And `ApsAddress` carries the actual address value:

```rust
pub enum ApsAddress {
    Short(ShortAddress),    // e.g. ShortAddress(0x1A2B)
    Extended(IeeeAddress),  // e.g. [0x00, 0x12, …, 0xFF]
    Group(u16),             // e.g. 0x0001
}
```

### Direct Addressing (Unicast)

The most common mode.  You specify the recipient's 16-bit short address (or
64-bit IEEE address) and endpoint number.  The message is delivered to exactly
one device, one endpoint.

```rust
use zigbee_aps::{ApsAddress, ApsAddressMode, ApsTxOptions};
use zigbee_aps::apsde::ApsdeDataRequest;
use zigbee_types::ShortAddress;

let payload = [0x01, 0x00]; // ZCL frame bytes

let req = ApsdeDataRequest {
    dst_addr_mode: ApsAddressMode::Short,
    dst_address: ApsAddress::Short(ShortAddress(0x1A2B)),
    dst_endpoint: 1,
    profile_id: 0x0104,        // Home Automation
    cluster_id: 0x0006,        // On/Off cluster
    src_endpoint: 1,
    payload: &payload,
    tx_options: ApsTxOptions {
        ack_request: true,     // request APS-level ACK
        ..ApsTxOptions::default()
    },
    radius: 0,                 // 0 = use default NWK radius
    alias_src_addr: None,
    alias_seq: None,
};

// Send — returns Ok(ApsdeDataConfirm) with the APS counter used
let confirm = aps.apsde_data_request(&req).await?;
```

### Indirect Addressing (via Binding Table)

With indirect addressing you don't specify a destination at all; the
**binding table** decides where the frame belongs.

```rust
let req = ApsdeDataRequest {
    dst_addr_mode: ApsAddressMode::Indirect,
    dst_address: ApsAddress::Short(ShortAddress(0x0000)), // ignored
    dst_endpoint: 0,  // ignored — determined by binding table
    profile_id: 0x0104,
    cluster_id: 0x0006,
    src_endpoint: 1,   // looked up in binding table
    payload: &payload,
    tx_options: ApsTxOptions::default(),
    radius: 0,
    alias_src_addr: None,
    alias_seq: None,
};
```

`apsde_data_request` only checks that
`binding_table.find_by_source(our_ieee, src_endpoint, cluster_id)` has at
least one match (`ApsStatus::NoBoundDevice` otherwise) and then sends a single
frame with the *indirect* delivery mode to the coordinator (`0x0000`); it does
not fan the frame out per binding.  Attribute reporting in `zigbee-runtime`
resolves the bindings itself (`report_destinations` in `event_loop.rs`) and
sends one direct unicast or group frame per binding entry, falling back to the
coordinator when no binding exists.

### Group Addressing (Multicast)

Group addressing delivers the message to every device that has registered the
given group address in its group table.  This is how Zigbee "rooms" and
"scenes" work — a single frame reaches all the lights in the living room.

```rust
let req = ApsdeDataRequest {
    dst_addr_mode: ApsAddressMode::Group,
    dst_address: ApsAddress::Group(0x0001), // group 1
    dst_endpoint: 0xFF,                     // broadcast endpoint
    // ...
    tx_options: ApsTxOptions::default(),    // no ACK for groups
    ..
};
```

### Broadcast

Broadcast is not a separate `ApsAddressMode` variant — you use
`ApsAddressMode::Short` with one of the well-known broadcast NWK addresses
(any address `>= 0xFFF8` is sent with the APS broadcast delivery mode):

| Address | Meaning |
|---|---|
| `0xFFFF` | All devices |
| `0xFFFD` | All rx-on-when-idle devices (routers + mains-powered EDs) |
| `0xFFFC` | All routers (+ coordinator) |

## Well-Known Endpoints and Profiles

The APS layer defines several constants you'll encounter frequently:

```rust
pub const ZDO_ENDPOINT: u8      = 0x00;  // Zigbee Device Object
pub const MIN_APP_ENDPOINT: u8  = 0x01;  // First application endpoint
pub const MAX_APP_ENDPOINT: u8  = 0xF0;  // Last application endpoint
pub const BROADCAST_ENDPOINT: u8 = 0xFF; // Deliver to all endpoints

pub const PROFILE_ZDP: u16              = 0x0000; // Zigbee Device Profile
pub const PROFILE_HOME_AUTOMATION: u16  = 0x0104; // HA profile
pub const PROFILE_SMART_ENERGY: u16     = 0x0109; // SE profile
pub const PROFILE_ZLL: u16             = 0xC05E; // Zigbee Light Link
pub const PROFILE_WILDCARD: u16        = 0xFFFF; // matches any profile
```

Endpoint 0 is always reserved for ZDO (the Zigbee Device Object that handles
discovery, binding, and management).  Your application clusters live on
endpoints 1–240.

## TX Options

The `ApsTxOptions` bitfield controls per-frame behavior:

```rust
pub struct ApsTxOptions {
    pub security_enabled: bool,       // APS link-key encryption
    pub use_nwk_key: bool,            // Use NWK key instead of link key
    pub ack_request: bool,            // Request an APS ACK
    pub fragmentation_permitted: bool, // Allow automatic fragmentation
    pub include_extended_nonce: bool,  // Include IEEE addr in security header
}
```

If `ack_request` is `true`, the APS layer registers the frame in an internal
ACK-tracking table (8 concurrent pending ACKs with the `router` feature, 4
otherwise) and will retransmit up to 3 times if the ACK doesn't arrive.

A request with `security_enabled` must be a unicast (group/broadcast frames
are refused with `SecurityFail`).  A payload larger than `APS_MAX_PAYLOAD`
(80 bytes) is fragmented only when `fragmentation_permitted` is set; without
the `fragmentation` feature such a request fails with `AsduTooLong`.

## The Binding Table

The binding table maps *(source address, source endpoint, cluster)* to one or
more destinations.  It is the backbone of **indirect addressing** — when you
send a frame with `ApsAddressMode::Indirect`, the APS layer looks up matching
entries here.

### Data Model

```rust
/// A single binding table entry.
pub struct BindingEntry {
    pub src_addr: IeeeAddress,     // our IEEE address
    pub src_endpoint: u8,          // our endpoint (1-240)
    pub cluster_id: u16,           // e.g. 0x0006 (On/Off)
    pub dst_addr_mode: BindingDstMode,
    pub dst: BindingDst,           // where to send
}

/// Destination can be unicast or group.
pub enum BindingDst {
    Group(u16),
    Unicast { dst_addr: IeeeAddress, dst_endpoint: u8 },
}
```

The table holds up to **`MAX_BINDING_ENTRIES` (32)** entries in a fixed-capacity
`heapless::Vec` — no heap allocation.

### Creating Bindings

There are two convenient constructors:

```rust
use zigbee_aps::binding::BindingEntry;

// Unicast binding: our ep 1, On/Off cluster → remote device ep 1
let entry = BindingEntry::unicast(
    our_ieee,           // source IEEE address
    1,                  // source endpoint
    0x0006,             // On/Off cluster
    remote_ieee,        // destination IEEE address
    1,                  // destination endpoint
);

// Group binding: our ep 1, On/Off cluster → group 0x0001
let entry = BindingEntry::group(
    our_ieee,
    1,
    0x0006,
    0x0001,             // group address
);
```

### Managing Bindings

Through the `BindingTable`:

```rust
let table = aps.binding_table_mut();

// Add — returns Err(entry) if table full or duplicate
table.add(entry).ok();

// Remove — returns true if found
table.remove(&src_addr, src_endpoint, cluster_id, &dst);

// Query
for entry in table.find_by_source(&our_ieee, 1, 0x0006) {
    // each matching destination for indirect sends
}

// Iterate all entries
for entry in table.entries() {
    println!("{:?}", entry);
}

table.len();       // number of entries
table.is_full();   // true if 32 entries
table.clear();     // remove all
```

### APSME Bind / Unbind

The formal Zigbee management primitives go through `ApsLayer` methods:

```rust
use zigbee_aps::apsme::{ApsmeBindRequest, ApsmeBindConfirm};
use zigbee_aps::binding::BindingDstMode;

let req = ApsmeBindRequest {
    src_addr: our_ieee,
    src_endpoint: 1,
    cluster_id: 0x0006,
    dst_addr_mode: BindingDstMode::Extended,
    dst_addr: remote_ieee,
    dst_endpoint: 1,
    group_address: 0,
};

let confirm: ApsmeBindConfirm = aps.apsme_bind(&req);
assert_eq!(confirm.status, ApsStatus::Success);

// To unbind:
let confirm = aps.apsme_unbind(&req);
```

## The Group Table

The group table maps 16-bit group addresses to local endpoints.  When a frame
arrives addressed to a group, the APS layer delivers it to each endpoint that
is a member of that group.

```rust
let gt = aps.group_table_mut();

// Add endpoint 1 to group 0x0001
assert!(gt.add_group(0x0001, 1));

// Add endpoint 2 to the same group
assert!(gt.add_group(0x0001, 2));

// Check membership
assert!(gt.is_member(0x0001, 1));  // true
assert!(!gt.is_member(0x0001, 3)); // false

// Remove endpoint 1 from the group
gt.remove_group(0x0001, 1);

// Remove endpoint 2 from ALL groups at once
gt.remove_all_groups(2);

// Inspect
for group in gt.groups() {
    println!("Group 0x{:04X}: endpoints {:?}",
        group.group_address,
        group.endpoint_list);
}
```

Capacity: up to **`MAX_GROUPS`** groups (16 with the `router` feature, 4
otherwise), each with up to **`MAX_ENDPOINTS_PER_GROUP` (8)** endpoints.

### APSME Group Management

The formal management primitives:

```rust
use zigbee_aps::apsme::{ApsmeAddGroupRequest, ApsmeRemoveGroupRequest};

let confirm = aps.apsme_add_group(&ApsmeAddGroupRequest {
    group_address: 0x0001,
    endpoint: 1,
});
assert_eq!(confirm.status, ApsStatus::Success);

let confirm = aps.apsme_remove_group(&ApsmeRemoveGroupRequest {
    group_address: 0x0001,
    endpoint: 1,
});
```

## Fragmentation

R22 §2.2.8.4.5 windowed fragmentation (transmit and reassembly of ASDUs up
to **`APS_MAX_FRAGMENTED_ASDU` = 256 bytes**, at most
`APS_MAX_FRAGMENT_BLOCKS` = 16 blocks) is compiled in only with the
`fragmentation` Cargo feature, which `router` enables.  End-device images
leave it off: `FragmentReassembly` then has no slots, oversized sends fail with
`AsduTooLong`, and received fragments are dropped (`DEFRAG_UNSUPPORTED`).

With the feature, the `FragmentReassembly` context manages **4 concurrent
reassembly sessions** with `router` (1 otherwise).  You don't call
fragmentation directly — it works behind the scenes:

1. **Sender side**: When `ApsTxOptions::fragmentation_permitted` is `true` and
   the payload exceeds `APS_MAX_PAYLOAD` (80 bytes), the APS layer sends it as
   numbered blocks, one at a time: the next one follows the acknowledgement of
   the one before, and a block without one is repeated after 1.5 s, at most
   three times. This is window 1, as in the Home Automation profile and other
   makers' devices; both sides need the same window, and no frame carries it.
   A receiver with a larger window (this stack had 8 up to NCP 0.1.14) does not
   answer a single block. So when block 0 and all its repeats have stayed
   unanswered, the sender changes over once and sends the whole message, again
   with at most three repeats of what is missing. Only blocks an acknowledgement
   names count. A transaction ends after at most 6 s per block: 24 s for the
   4 blocks of the longest message, 36 s for the 6 blocks of one with APS
   security.

2. **Receiver side**: `FragmentReassembly` stores each block by block number
   for the session `(src_addr, aps_counter)`, answers with the R22 windowed
   acknowledgement (block number + ACK bitfield) for its window
   `apsMaxWindowSize` (1..=8, default 1), and delivers the ASDU once every
   block is present. Another first block (content, block count or addressing)
   with the same counter starts anew: its sender has restarted.

3. **Timeout**: Expiry runs on the platform monotonic clock from
   `aps.age_dup_table()`: a transaction whose receive window has not moved for
   `APS_FRAGMENT_RX_TIMEOUT_US` (`apscAckWaitDuration × (1 +
   apscMaxFrameRetries)` = 6 s) is dropped.  The old
   `fragment_rx_mut().age_entries()` is a no-op kept for compatibility.

```rust
// In your periodic tick handler:
aps.age_dup_table(); // also expires stale reassembly sessions
```

### Fragment API (Advanced)

If you need to inspect reassembly state:

```rust
let frag = aps.fragment_rx_mut();

// Offer one block; the outcome carries the windowed ACK to send
match frag.insert_block(
    now_us,          // platform monotonic time
    window_size,     // apsMaxWindowSize
    src_addr,        // sender short addr
    src_ieee,        // Option<IeeeAddress>
    aps_counter,     // APS counter
    fragmentation,   // FRAG_FIRST / FRAG_SUBSEQUENT sub-field
    block_field,     // block count (first) or block number (subsequent)
    fingerprint,     // of the first block with its header, else 0
    &fragment_data,
) {
    FragmentOutcome::Complete { ack } => {
        let mut asdu = [0u8; APS_MAX_FRAGMENTED_ASDU];
        if let Some(len) = frag.take_reassembled(src_addr, src_ieee, aps_counter, &mut asdu) {
            process(&asdu[..len]);
            frag.finalize_delivered(); // free delivered sessions
        }
    }
    FragmentOutcome::Pending { ack, .. } => { /* send ack if Some */ }
    FragmentOutcome::Rejected => { /* drop without acknowledging */ }
}
```

## APS Security

APS security provides **end-to-end encryption** between two specific devices,
on top of the network-wide NWK encryption.  While every device on the network
shares the NWK key, APS link keys are known only to the two communicating
parties.

### Key Types

```rust
pub enum ApsKeyType {
    TrustCenterMasterKey    = 0x00, // pre-installed
    TrustCenterLinkKey      = 0x01, // shared with TC
    NetworkKey              = 0x02, // shared by all devices
    ApplicationLinkKey      = 0x03, // between two app devices
}
```

`0x04` is **not** an APS StandardKeyType for a distributed global key. On the
wire, `0x04` names a Trust Center link key in Transport-Key/Request-Key
commands. A distributed-security global link key is separate provisioned
configuration used to derive the initial Key-Transport key; it is never added
to the APS key table as a fifth `ApsKeyType`.

The **well-known default TC link key** is the ASCII string `"ZigBeeAlliance09"`
(preloaded by `ApsSecurity::new()`; replace it with
`set_default_tc_link_key()`):

```rust
pub const DEFAULT_TC_LINK_KEY: [u8; 16] = [
    0x5A, 0x69, 0x67, 0x42, 0x65, 0x65, 0x41, 0x6C,
    0x6C, 0x69, 0x61, 0x6E, 0x63, 0x65, 0x30, 0x39,
];
```

Every Zigbee 3.0 device ships with this key pre-installed.  During joining,
the Trust Center encrypts the actual network key with this well-known key so
it can be delivered securely over the air.

Distributed networks instead use a product-specific certified global link
key. `zigbee-rs` deliberately has no production default:

```rust,ignore
device.set_distributed_security_link_key(product::DISTRIBUTED_SECURITY_KEY);
```

The public `D0..DF` BDB test key is available only for certification tests and
must not be shipped as a production credential.

### Link Key Table

The `ApsSecurity` struct maintains a table of up to
**`MAX_KEY_TABLE_ENTRIES`** link keys (16, or 32 with the `trust-center`
feature):

```rust
pub struct ApsLinkKeyEntry {
    pub partner_address: IeeeAddress,
    pub key: AesKey,                        // [u8; 16]
    pub key_type: ApsKeyType,
    outgoing_frame_counter: u32,
    outgoing_frame_counter_limit: u32,      // durably reserved upper bound
    pub incoming_frame_counter: u32,
    pub incoming_frame_counter_valid: bool,
}
```

Each entry pairs a partner's IEEE address with a 128-bit AES key and
independent frame counters for replay protection.  Outgoing counters are
handed out only below the durably reserved `outgoing_frame_counter_limit`.
`ApsLinkKeyEntry::new` builds an entry. A coordinator NCP
(`global-aps-counter`) has one shared outgoing counter for all keys instead.

#### Replay windows belong to the key, not to the peer

R22 §4.4.1 scopes APS security state to a *key-pair entry* — the
(partner address, key type) pair — so a partner that holds both a Trust Center
link key and an application link key owns **two** independent counter spaces.
`ApsKeyOrigin` names that entry (or one of the two preconfigured global keys,
which have no entry and therefore no per-partner counter):

```rust
pub enum ApsKeyOrigin {
    KeyPair { partner: IeeeAddress, key_type: ApsKeyType },
    PreconfiguredGlobal,  // centralized well-known TC link key
    DistributedGlobal,    // distributed-security global link key
}
```

An incoming secured frame does not name the entry that protected it — the key
identifier only selects the data/key-transport/key-load derivation of *some*
link key. The receive path therefore walks the candidate entries for the
source (`ApsSecurity::key_pairs_for`, Trust Center key first), checks each
candidate's own replay window *before* decrypting with it, and commits the
counter to the entry whose MIC actually verified
(`check_frame_counter_for` / `commit_frame_counter_for`).

### Key Management Primitives

```rust
// Distribute a key to another device (each primitive returns an ApsStatus)
aps.apsme_transport_key(&ApsmeTransportKeyRequest {
    dst_address: remote_ieee,
    key_type: ApsKeyType::ApplicationLinkKey,
    key: my_app_key,
    key_seq_number: 0, // used only for NetworkKey
    // Durable outgoing-counter reservation for a transported link key;
    // None for NetworkKey
    link_key_counter_reservation: Some(reservation),
}).await;

// Request a key from the Trust Center
aps.apsme_request_key(&ApsmeRequestKeyRequest {
    dst_address: tc_ieee,
    key_type: ApsKeyType::TrustCenterLinkKey,
    partner_address: None,
}).await;

// Switch all devices to a new network key
aps.apsme_switch_key(&ApsmeSwitchKeyRequest {
    dst_address: broadcast_ieee,
    key_seq_number: 1,
}).await;

// Verify a TC link key
aps.apsme_verify_key(&ApsmeVerifyKeyRequest {
    dst_address: tc_ieee,
    key_type: ApsKeyType::TrustCenterLinkKey,
}).await;
```

### APS Security Header

When APS security is enabled, an auxiliary header is prepended to the payload:

```text
┌───────────────────────────────────────────────────────┐
│ Security Control (1 byte)                              │
│  ├── Security Level    (bits 0-2)                      │
│  ├── Key Identifier    (bits 3-4)                      │
│  └── Extended Nonce    (bit 5)                          │
├───────────────────────────────────────────────────────┤
│ Frame Counter (4 bytes LE)                              │
│ Source Address (8 bytes) — if Extended Nonce bit set    │
│ Key Sequence Number (1 byte) — if Key ID = Network Key │
└───────────────────────────────────────────────────────┘
```

The default security level is **ENC-MIC-32** (AES-CCM encryption + 4-byte
message integrity code).

## The APS Information Base (AIB)

The `Aib` struct holds all APS-layer configuration, analogous to the MAC PIB
and NWK NIB:

```rust
pub struct Aib {
    pub aps_designated_coordinator: bool,  // true if this is the TC
    pub aps_channel_mask: u32,             // 2.4 GHz channel bitmask
    pub aps_use_extended_pan_id: IeeeAddress,
    pub aps_use_insecure_join: bool,       // default: true
    pub aps_interframe_delay: u8,          // ms between frames (default: 10)
    pub aps_max_window_size: u8,           // fragmentation window (default: 1)
    pub aps_max_frame_retries: u8,         // fragment retries (default: 3)
    pub aps_duplicate_rejection_timeout: u16, // ms (default: 10000)
    pub aps_trust_center_address: IeeeAddress,
    pub aps_security_enabled: bool,        // default: true
    pub aps_outgoing_frame_counter: u32,
    // ... channel quality attributes
}
```

Read and write attributes through the APSME-GET / APSME-SET interface:

```rust
use zigbee_aps::aib::AibAttribute;

// Read
let is_tc = aps.apsme_get_bool(AibAttribute::ApsDesignatedCoordinator)?;
let window = aps.apsme_get_u8(AibAttribute::ApsMaxWindowSize)?;
let mask = aps.apsme_get_u32(AibAttribute::ApsChannelMaskList)?;

// Write
aps.apsme_set_bool(AibAttribute::ApsSecurityEnabled, true);
aps.apsme_set_u8(AibAttribute::ApsInterframeDelay, 20);
```

## `ApsStatus` — All Variants

Every APS operation returns an `ApsStatus` code:

| Variant | Value | Meaning |
|---|---|---|
| `Success` | `0x00` | Request executed successfully |
| `AsduTooLong` | `0xA0` | Payload too large and fragmentation not supported |
| `DefragDeferred` | `0xA1` | Received fragment could not be defragmented |
| `DefragUnsupported` | `0xA2` | Device does not support fragmentation |
| `IllegalRequest` | `0xA3` | A parameter value was out of range |
| `InvalidBinding` | `0xA4` | Unbind failed — entry not found |
| `InvalidParameter` | `0xA5` | Unknown AIB attribute identifier |
| `NoAck` | `0xA6` | APS ACK not received (after retries) |
| `NoBoundDevice` | `0xA7` | Indirect send but no matching binding entry |
| `NoShortAddress` | `0xA8` | Group send but no matching group entry |
| `TableFull` | `0xA9` | Binding or group table is full |
| `UnsecuredKey` | `0xAA` | Frame secured with link key but key not found |
| `UnsupportedAttribute` | `0xAB` | Unknown AIB attribute in GET/SET |
| `SecurityFail` | `0xAD` | Unsecured frame received |
| `DecryptionError` | `0xAE` | APS frame decryption or authentication failed |
| `InsufficientSpace` | `0xAF` | Not enough buffers for the operation |
| `NotFound` | `0xB0` | No matching entry in binding table |

## Duplicate Rejection

The APS layer maintains a **duplicate rejection table** (16 entries with the
`router` feature, 4 otherwise) that remembers recently seen
`(src_addr, aps_counter)` pairs, a CRC-32 over the APS header and the content
(of a fragmented message: over its first block) and the monotonic time of the
last copy. This prevents delivering the same frame twice when its sender missed
the acknowledgement and repeats it, or when NWK-level retransmission is active.
Another frame with the same counter is delivered. The own counter starts at
another value after every restart, so that receivers do not take new frames for
repeats.

Entries expire `aib.aps_duplicate_rejection_timeout` (default: 10000 ms) after
the last copy on the platform monotonic clock: longer than the pause between
two copies of one frame, also when the copies in between are lost (4.5 s from
this stack, up to 9 s from others). On a sleepy device they live 129.5 s: its
parent may hold a frame for up to 64 s, the sender waits that long and 1.5 s
before it repeats it, and the repeat waits for the next poll. This is
independent of how often you call
`aps.age_dup_table()`; calling it periodically only reclaims slots early.

## ACK Tracking and Retransmission

When you send with `ack_request: true`, the APS layer:

1. Registers the frame in the ACK table (8 slots with `router`, 4 otherwise),
   stamping it with the
   monotonic time of the transmission
2. Starts a retry counter (default: 3 retries)
3. Retransmits the frame once a full `apscAckWaitDuration` has
   elapsed without an ACK, then waits another full window before the next
   retry (an APS-secured frame is re-secured with a fresh frame counter — see
   below)
4. After all retries, reports `ApsStatus::NoAck`

`apscAckWaitDuration` is the R22 constant `0.05 × 2 × nwkcMaxDepth` seconds; with
this stack's `nwkcMaxDepth = 15` that is 1.5 s, exported as
`zigbee_aps::APS_ACK_WAIT_DURATION_US`. The window is measured against the
platform's monotonic microsecond clock, **not** against how often the
application calls `age_ack_table()`. A device that runs maintenance every few
milliseconds and one that runs it once a second therefore behave identically; a
call-counted retry would put all four copies of the same unicast on the air
within a few tens of milliseconds and then give up long before any
acknowledgement could arrive.

```rust
// In your periodic tick handler:
let retransmissions = aps.age_ack_table();
for retransmission in retransmissions.iter() {
    // Each entry carries the destination of the original unicast: an APS
    // retry repeats that transmission, it never becomes a broadcast.
    aps.nwk_mut()
        .nlde_data_request(retransmission.dst_addr, radius, &retransmission.frame, true, false)
        .await;
}
```

### Secured retries are re-encrypted, never replayed

An APS-secured unicast is tracked in its **plaintext** form (APS header plus
unencrypted payload) together with the `ApsKeyOrigin` it was secured under.
`age_ack_table()` encrypts every retry again with the *next* frame counter of
that key-pair entry.

Re-sending the stored ciphertext would repeat the CCM* nonce, which R22
§4.4.1.1 forbids, and any receiver that implements APS replay protection —
including this stack — drops the repeat, so a secured unicast whose first copy
was lost could never be acknowledged. The APS header is copied through
unchanged, so the APS counter that the acknowledgement and the receiver's
duplicate rejection are keyed on (R22 §2.2.5.1.1.5) is identical across the
whole transaction.

If the key-pair entry has been removed, or its durably reserved outgoing
counter range is exhausted, the retry is **dropped** and the transaction
released — it is never sent with a stale counter.

### Acknowledging received frames

Receiving is symmetric: any unicast APS frame that arrives with the
acknowledgement-request bit set queues a `PendingApsAck`, which the runtime
flushes from `process_incoming` before it dispatches the frame. This covers
**data frames and APS command frames alike**, on every path — including the
`Tunnel` command, which returns early to forward the embedded key to a joining
child instead of producing a data indication. There is a single pending slot,
and `send_pending_aps_ack()` takes it, so an acknowledgement is never sent
twice and is never left behind for an unrelated later frame to spend on the
wrong APS counter.

The two use different acknowledgement formats (R22 §2.2.5.1.1.5):

| Acknowledged frame | `ack_format` | ACK contents                                        |
| ------------------ | ------------ | --------------------------------------------------- |
| Data               | `0`          | frame control, endpoints, cluster, profile, counter |
| Command            | `1`          | frame control and APS counter only                  |

The command acknowledgement this stack *generates* is exactly two octets on
the wire. It is network-secured but never APS-secured, and it is only produced
once a network key is active — the Transport-Key that delivers that first key
cannot be acknowledged, and no stale acknowledgement is left queued for a later
frame.

Acknowledging is a *reception* acknowledgement, not acceptance:

- a duplicate is discarded **after** its acknowledgement is regenerated
  (R22 §2.2.4.1.3) — a duplicate only exists because the sender missed the
  first ACK, so answering with silence guarantees it keeps retrying;
- a command that subsequently fails its security validation is still
  acknowledged; and
- a request whose application-level response later fails to build or transmit
  is still acknowledged.

Command acknowledgement generation is retained for coordinators that set the
bit. R22's general acknowledgement machinery defines this format, while
R22 §4.4.10 normally sets the bit to zero on APS commands; later revisions and
real devices use acknowledged unicast commands.

### Receiving a secured command-format acknowledgement

A peer may send the command acknowledgement itself APS-secured. A ZiGate v3.23
capture of the old, incorrectly APS-secured `Verify-Key` path contained frame
control `0x32`:

```text
0x32  Ack frame type, unicast delivery, ack_format = 1, security = 1
0x9A  APS counter — echoes the Verify-Key it acknowledges
0x00  auxiliary security control: data key, OTA level 0, no extended nonce
….    4-octet auxiliary frame counter
….    4-octet MIC over a zero-length encrypted payload
```

Eleven octets in total. Parsing it correctly depends entirely on
`ack_format`: reading it as a data acknowledgement consumes the auxiliary
security header as endpoint/cluster/profile fields, and the acknowledgement
then never matches the frame that caused it.

Correct parsing remains necessary for generic APS reliability, but an
acknowledgement is only evidence of frame reception. It carries no Verify-Key
hash-validation result and can never complete Trust Center link-key
verification.

R22 Table 4-7 and §4.4.7.1.3 require `Verify-Key` itself to be **APS
unencrypted**. The stack therefore sends the command as:

```text
0x41  command, unicast, APS security = 0, acknowledgement requested
....  APS counter
0x0F  Verify-Key
0x04  Trust Center link-key type
....  local IEEE address and 16-byte keyed hash
```

The enclosing NWK frame remains secured. There is no APS auxiliary security
header or MIC, and the unique TCLK outgoing security counter is not consumed.
The acknowledgement-request bit is retained for deployed-device
interoperability, but BDB waits for an authenticated successful `Confirm-Key`
before committing commissioning.

## Putting It Together

Here's a complete example of an APS-layer interaction in a typical Zigbee
application:

```rust
// 1. Set up security — the well-known TC link key is preloaded; override it
//    only if your product uses a different preconfigured key
aps.security_mut().set_default_tc_link_key(DEFAULT_TC_LINK_KEY);

// 2. Join a network (handled by BDB steering, but conceptually:)
//    ... network steering happens ...

// 3. Create a binding for attribute reports
let entry = BindingEntry::unicast(
    our_ieee, 1, 0x0402, // Temperature Measurement cluster
    coordinator_ieee, 1,
);
aps.binding_table_mut().add(entry).unwrap();

// 4. Send a temperature report via indirect addressing
//    (the runtime's reporting instead resolves each binding to a direct send)
let report_payload = build_zcl_report(temperature);
let req = ApsdeDataRequest {
    dst_addr_mode: ApsAddressMode::Indirect,
    dst_address: ApsAddress::Short(ShortAddress(0)),
    dst_endpoint: 0,
    profile_id: 0x0104,
    cluster_id: 0x0402,
    src_endpoint: 1,
    payload: &report_payload,
    tx_options: ApsTxOptions {
        ack_request: true,
        ..Default::default()
    },
    radius: 0,
    alias_src_addr: None,
    alias_seq: None,
};
aps.apsde_data_request(&req).await?;

// 5. Periodic maintenance (timing uses the monotonic clock, not call count)
aps.age_dup_table();
let retx = aps.age_ack_table();
```

## Summary

The APS layer is the workhorse of the Zigbee application stack:

- **Four addressing modes** let you send unicast, multicast, indirect, and
  broadcast messages.
- **The binding table** powers indirect addressing and Finding & Binding.
- **The group table** enables room-level multicast.
- **Fragmentation** (`fragmentation` feature) transparently handles payloads
  up to 256 bytes.
- **APS security** provides end-to-end link-key encryption.
- **ACK tracking** and **duplicate rejection** ensure reliable delivery.

In the next chapter, we'll look at the [ZDO layer](zdo.md), which sits on top
of APS endpoint 0 and provides device discovery and network management.
