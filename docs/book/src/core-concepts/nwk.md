**English** | [Русский](nwk.ru.md)

# Network Layer

The NWK (Network) layer sits between the MAC and APS layers and is responsible
for everything that makes Zigbee a *mesh network*: discovering PANs, joining,
routing frames across multiple hops, managing neighbors, and encrypting all
routed traffic.

```text
┌──────────────────────────────────────┐
│  APS Layer (zigbee-aps)              │
└──────────────┬───────────────────────┘
               │ NLDE-DATA / NLME-*
┌──────────────┴───────────────────────┐
│  NWK Layer (zigbee-nwk)              │
│  ├── nlme: management primitives     │
│  ├── nlde: data service              │
│  ├── nib: network information base   │
│  ├── frames: NWK frame codec         │
│  ├── nwk_commands: NWK command codec │
│  ├── neighbor: neighbor table        │
│  ├── address_map: IEEE ↔ short map   │
│  ├── routing: AODV + source routes   │
│  ├── indirect: sleepy-child queue    │
│  ├── conflict: addr/PAN conflicts    │
│  └── security: NWK encryption        │
└──────────────┬───────────────────────┘
               │ MacDriver trait
┌──────────────┴───────────────────────┐
│  MAC Layer (zigbee-mac)              │
└──────────────────────────────────────┘
```

In zigbee-rs the NWK layer is implemented as `NwkLayer<M>`, generic over the
MAC driver.  You normally don't interact with it directly — the
`ZigbeeDevice` runtime drives it through BDB → ZDO → APS.  But understanding
how it works is essential for debugging and advanced use.

## `NwkLayer` — The Core Struct

```rust,ignore
pub struct NwkLayer<M: MacDriver> {
    mac: M,                          // The MAC driver
    nib: Nib,                        // Network Information Base
    neighbors: NeighborTable,        // Known neighbors
    routing: RoutingTable,           // Routing + route discovery
    security: NwkSecurity,           // Encryption keys & frame counters
    device_type: DeviceType,         // Coordinator / Router / EndDevice
    joined: bool,                    // Whether we're on a network
    rx_on_when_idle: bool,           // false = sleepy end device
    // ... plus address map, broadcast transaction table, indirect queue,
    // concentrator / source-route state and pending route/conflict work
}
```

Key accessors:

```rust,ignore
nwk.nib()              // &Nib — read network state
nwk.nib_mut()          // &mut Nib — modify network state
nwk.neighbor_table()   // &NeighborTable
nwk.routing_table()    // &RoutingTable
nwk.security()         // &NwkSecurity — read keys
nwk.security_mut()     // &mut NwkSecurity — install keys
nwk.is_joined()        // bool
nwk.device_type()      // DeviceType
nwk.address_map()      // &AddressMap — nwkAddressMap (IEEE ↔ short)
nwk.mac() / mac_mut()  // Access the underlying MAC driver
```

## Network Discovery

Before joining, a device must find available networks.  This is done with
`nlme_network_discovery()`:

```rust,ignore
let networks = nwk.nlme_network_discovery(
    ChannelMask::ALL_2_4GHZ,  // Scan all 2.4 GHz channels
    3,                         // Scan duration exponent
).await?;
```

**What happens internally:**

1. Sets `macAutoRequest = false` (don't auto-request data during scan)
2. Sends an **Active Scan** via MAC — beacon requests on each channel. The list
   holds 16 routers. When it is full, a new beacon displaces one that is not
   Zigbee PRO, else the worst one of the network with the most entries: closed,
   then without capacity, then with the lowest LQI. So one large network cannot
   hide another
3. Restores `macAutoRequest = true`
4. Filters the collected `PanDescriptor`s for Zigbee PRO beacons
   (`protocol_id == 0`, `stack_profile == 2`)
5. Converts them to `NetworkDescriptor` structs (at most 16), merging repeated
   beacons from the same sender
6. Stable-sorts by LQI (best signal first); an empty result is
   `NwkStatus::NoNetworks`

The returned `NetworkDescriptor` contains everything needed to join:

```rust,ignore
pub struct NetworkDescriptor {
    pub extended_pan_id: IeeeAddress,  // 64-bit network ID
    pub pan_id: PanId,                 // 16-bit PAN ID
    pub logical_channel: u8,           // Channel (11-26)
    pub stack_profile: u8,             // 2 = Zigbee PRO
    pub zigbee_version: u8,            // Beacon protocol version
    pub beacon_order: u8,
    pub superframe_order: u8,
    pub permit_joining: bool,          // Network is open for joining
    pub router_capacity: bool,         // Can accept router children
    pub end_device_capacity: bool,     // Can accept end device children
    pub update_id: u8,                 // Advertised nwkUpdateId
    pub lqi: u8,                       // Signal quality (0-255)
    pub router_address: ShortAddress,  // Beacon sender's address
    pub depth: u8,                     // Sender's depth in tree
}
```

## Joining a Network

After discovery, the NWK layer joins the best network via MAC association:

```rust,ignore
let short_addr = nwk.nlme_join(&best_network, JoinMethod::Association).await?;
// or, for association-only images (avoids instantiating the rejoin path):
let short_addr = nwk.nlme_join_association(&best_network).await?;
```

**The join sequence:**

1. Refuse a network without capacity for our device type or with association
   permit closed (`NwkStatus::NotPermitted`)
2. Send `MLME-ASSOCIATE.request` to the beacon sender (or the coordinator)
3. Receive `MLME-ASSOCIATE.confirm` with our assigned short address
4. Update NIB: PAN ID, channel, extended PAN ID, short address, parent
   address, `nwkUpdateId`
5. Configure MAC: coordinator short address, PAN ID, our short address
6. Add parent to neighbor table with `Relationship::Parent`
7. Set `joined = true`

### Join Methods

```rust,ignore
pub enum JoinMethod {
    /// Normal first join — MAC-level association
    Association,
    /// Rejoin using existing network key (after losing parent)
    Rejoin,
    /// Unsecured rejoin followed by centralized Trust Center authorization
    TrustCenterRejoin,
    /// Direct join — coordinator adds device without association
    Direct,
}
```

- **Association** is the normal path for a fresh device.
- **Rejoin** is used after power loss when the device has saved network state
  (NV storage).  It's faster because it skips the full BDB commissioning.
  Candidate parents are filtered and ranked by
  `NwkLayer::select_rejoin_parents` (R22 §3.6.1.4.2: matching extended PAN ID,
  capacity for the requested device type, only the most recent wrap-aware
  `nwkUpdateId`, link cost ≤ 3, then minimum depth — see
  [BDB → Rejoin](bdb.md)); `nlme_join` itself refuses a foreign, stale,
  capacity-less or unusable-link candidate with `NwkStatus::InvalidRequest`
  without transmitting.
- **TrustCenterRejoin** sends the NWK Rejoin Request and accepts its response
  without NWK security. It is used only after a secured rejoin fails on a
  centralized network; the node remains provisional until the current network
  key arrives under APS link-key protection and is durably reserved.
- **Direct** (coordinator pre-authorizes a device without association) is
  defined but not implemented as a join path: `nlme_join` returns
  `NwkStatus::InvalidRequest` for it.

### `nwkUpdateId` validity

`nwkUpdateId` is a *serial number*, so `0` is an ordinary live value, not an
"unset" marker. The NIB therefore carries an explicit `update_id_valid` flag
and exposes `Nib::nwk_update_id() -> Option<u8>`; every decision that *rejects*
a peer for holding an older update state must go through that accessor.

The value becomes known-good at exactly these points:

- network formation (the coordinator defines the network's update state);
- a successful association;
- a successful rejoin — including one that started from an unknown state;
- a security-journal restore whose record marks the update state valid —
  record versions 4 and later store that validity explicitly in flags bit 7, and records
  written by versions 1..=3 (which predate the bit) always count as valid
  because their stored byte was authoritative in the firmware that wrote it;
- a legacy NV record that actually contains a valid `NwkUpdateId` item;
- an accepted `Mgmt_NWK_Update` channel/manager change.

It is *unknown* on a factory-new device, after a full leave, after a legacy NV
restore whose record predates the `NwkUpdateId` item, and after restoring a
security-journal record that was itself migrated from a persistence format
which never stored the value (the legacy ESP32 log-structured NV region, for
instance). Legacy `save_state` writes the item only when the value is known and
**deletes** it otherwise, and the journal encodes "unknown" rather than a known
`0`, so a reboot cannot turn an unknown state into an authoritative `0`. Once
the update state *is* learned, `refresh_security_state` adopts it durably.

While unknown, rejoin does not reject any candidate as stale — a fabricated
reference of `0` would make every advertised id in `0x81..=0xFF` look stale and
strand the device off its own network. The scan is still narrowed to a single
update id, chosen by a forward-only wrap-aware pairwise comparison with
discovery order breaking ambiguous ties, and the rejoin that succeeds makes
that id authoritative.

`Mgmt_NWK_Update` (ZDO §3.4.12) applies the same distinction before it touches
the NIB or PIB: an unknown local state accepts the incoming id, a known state
advances only on a strictly newer id (`nwk_update_id_is_newer`), an equal id is
idempotent only when the requested channel/manager is already in effect, and
equal-but-conflicting, older or ambiguous ids are answered with
`INV_REQUESTTYPE` without changing anything.

An accepted channel change (R22 §2.4.3.3.9) adopts the update id at once but
retunes the radio only after `nwkNetworkBroadcastDeliveryTime` (9 s), from the
router or end-device NWK maintenance, so the broadcast that carries it can
still reach the rest of the network on the old channel. A retransmission while
the change is pending counts as already in effect and keeps the deadline.
`refresh_security_state` persists the pending channel as the operating channel
immediately (a reboot inside the interval resumes on the new channel) and,
while joined, any later NIB channel; an unjoined NIB (scan, rejoin) is never
persisted.

## Network Formation (Coordinator)

A coordinator *creates* a new network instead of joining one:

```rust,ignore
nwk.nlme_network_formation(
    ChannelMask::ALL_2_4GHZ,  // Channels to evaluate
    3,                         // Scan duration
).await?;
```

**What happens:**

1. **Check role** — an end device, or a MAC without coordinator capability,
   gets `NwkStatus::InvalidRequest`
2. **ED Scan** — measures energy (noise) on each channel
3. **Pick quietest channel** — lowest energy = least interference (channel 15
   if the scan returned nothing)
4. **Generate PAN ID** — from the platform entropy source
   (`MacDriver::fill_random`), masked to `0x0000..=0x3FFF`
5. **Configure MAC** — set short address to 0x0000 (coordinator), set PAN ID,
   `macRxOnWhenIdle = true`
6. **Start PAN** — `MLME-START.request` (non-beacon, BO = SO = 15)
7. **Update NIB** — record channel, PAN ID, address, depth = 0,
   `nwkUpdateId = 0` (valid); the extended PAN ID is our own IEEE address

After formation, BDB commits the network state and then opens permit joining
(`bdbcMinCommissioningTime`) so other devices can associate.

## Routing

The NWK layer supports two routing algorithms:

### AODV Mesh Routing

AODV (Ad-hoc On-demand Distance Vector) is the primary routing mechanism in
Zigbee PRO.  Routes are discovered on-demand when a frame needs to reach a
destination with no known route.

**Route discovery flow:**

1. Router needs to send to destination `D` but has no route
2. Broadcasts a **Route Request (RREQ)** with destination `D`
3. Each receiving router re-broadcasts the RREQ, recording path cost
4. When the RREQ reaches `D`, or the parent of an end-device `D`, a **Route
   Reply (RREP)** is unicast back along the best path
5. Each router along the path installs a route entry

An originated Route Request follows R22:

| Field | Value |
|---|---|
| MAC destination | `0xFFFF`, no ACK (§3.4.1.1) |
| NWK destination | `0xFFFC`, all routers and the coordinator (§3.4.1.2); end devices drop a Route Request anyway |
| NWK extended source | present (§3.4.1.2) |
| Radius | 30 |
| Command options | `0x20` when the destination IEEE address is known, else `0x00` (§3.4.1.3.1) |
| Path cost | 0 (§3.6.3.5.1) |
| Transmissions | 1 + `nwkcInitialRREQRetries` (3), `nwkcRREQRetryInterval` (254 ms) apart, the same request and MAC handle, each with its own frame counter (§3.6.3.5.1) |

The first copy is sent by the caller, so a MAC failure is reported to it;
the repeats run from the broadcast schedule below. A relayed Route Request
keeps the NWK destination its originator chose (some stacks, and zigbee-rs
up to NCP 0.1.5, originate with `0xFFFF`). The frame that needed the
route is not buffered: it fails with `ROUTE_DISCOVERY_FAILED` and the
caller retries once the route exists.

A parent answers a Route Request for an end-device child only after the
child has proved the network key. R22 §4.6.3.2.1: while the child is an
*unauthenticated child* (neighbour relationship `0x05`), the parent "shall
not forward messages to a child device, or respond to ZDO requests or NWK
command requests on that child's behalf". zigbee-rs routers answer for
unauthenticated children too; most other stacks do not.

### Devices that joined through another router (Trust Center)

A Trust Center learns where a new device is from its parent's
Update-Device. `NwkLayer::note_device_joined_through(device, ieee, parent)`
records the device's identity in the address map. If the parent is a
router neighbour with a confirmed two-way link, it also installs an
ordinary route to the device through that parent. The Trust Center runtime
calls it for every admitted join or rejoin reported by another router.
`note_device_left_parent` drops that route when the parent reports
"device left".

This matters because hosts interview a device as soon as it is admitted.
At that moment the parent has not yet delivered the tunnelled network key
to its child. A Route Request then reaches a parent that may not answer it
(above), and the parent keeps relaying its copy instead of replying later.
With the route installed, the first unicast goes to the parent at once. The
parent delivers it once the child is authorized; a request it drops is
recovered by the host's or the APS retry.

A parent beyond one hop is left to route discovery. A relay without its own
route to the device would not discover one for a frame it did not
originate (§3.6.3.5.1); instead it would send a Network Status back. The
installed route behaves like a discovered one:

- a MAC failure toward the parent drops it;
- a Network Status (no route, link failure) drops it;
- a Route Reply or a later Update-Device replaces it;
- it ages out after `ROUTE_EXPIRY_SECS` without traffic.

### Children that moved to another parent (router builds, R22 §3.6.2.3)

A sleepy device that lost its parent rejoins through another one and does not
tell the old one. `release_moved_child` lets the old parent notice it: the
child, its queued frames and the direct route go, and the next frame takes the
new way. An acknowledged APS frame that waited in the queue is sent again at
once. Evidence, all of it authenticated:

- a data frame of the child that another router sent on;
- its Device_annce, relayed by another router;
- at the Trust Center, an Update-Device "secured rejoin" from another router.

An old frame can arrive late, also after the child came back. So the evidence
counts only if the child's NWK sequence number is newer than the last one heard
from it directly, or if nothing, poll or frame, was heard from it directly for
10 s or since this parent's restart. Two frames never count: a Route Record,
whose sequence number belongs to the router that made it, and a relayed
broadcast of a child whose receiver is always on, because its own transmission
may have been missed (its Device_annce does count). A child given up by mistake
is asked to rejoin at its next poll.

### Next-hop selection (router builds, R22 §3.6.3.3)

`resolve_next_hop` picks the next hop for a unicast in this order:

1. **A confirmed direct neighbour.** Our own children (end-device or router)
   are always direct. Any other neighbour is direct only if both link costs
   are known and usable: a Link Status-reported outgoing cost in `1..=6` and
   an LQI-derived incoming cost in `1..=6`
   (`NeighborEntry::is_confirmed_direct_hop`). Hearing a device does not mean
   it hears us (§3.6.3.4, asymmetric links).
2. **An active routing-table entry.**
3. **Best effort direct.** The destination is any other neighbour, or our
   parent. If the destination is a router-type neighbour without a route and
   the frame allows discovery, a Route Request goes out first. The frame is
   then still sent directly, so it is carried rather than dropped while the
   route forms.
4. Otherwise the existing unroutable path is taken (discovery or Network
   Status).

### Broadcast relay schedule (router builds, R22 §3.6.5, §3.6.3.5.2)

A router never waits out relay jitter or retry intervals inline. Relaying a
broadcast or forwarding a Route Request stores the header and the plaintext in
a bounded `BroadcastTxTable` (4 entries) with a deadline.
`process_pending_routing` calls `service_broadcast_tx`, which secures each
entry when it is due and transmits it. Every copy gets the frame counter of its
own moment: one drawn earlier would be behind the frames sent in the meantime,
and each neighbour that heard one of these refuses the copy as a replay
(§4.3.1.2). The
receive path returns straight away, so the platform loop keeps draining the
radio during the up to ~770 ms an RREQ relay used to block.

| Entry | First transmission | Repeats |
|---|---|---|
| Relayed broadcast | after `R[0, nwkcMaxBroadcastJitter)` (64 ms) | up to `nwkMaxBroadcastRetries` while a router neighbour has not been heard relaying it (passive ack), one once eight have been heard, one `nwkPassiveAckTimeout` apart; none for radius 1 |
| Own broadcast | sent by the caller | as for a relayed broadcast |
| Originated Route Request | sent by the caller | `nwkcInitialRREQRetries` (3), `nwkcRREQRetryInterval` (254 ms) apart, same request and MAC handle |
| Route Request forward | after `2*R[2,128]` ms | `nwkcRREQRetries` (2), `nwkcRREQRetryInterval` (254 ms) apart, same request and MAC handle |

Deadlines are met to within one router loop slice (about 20 ms on TLSR8258)
plus the processing time of the frame in hand. When the table is full, a new
relay evicts an entry that is already on air (ordinary retries before Route
Request retries). An entry still waiting for its first transmission is never
displaced. If all four are in that state, the new broadcast relay is dropped
with a warning, which gives how many of the four are Route Request forwards. A
Route Request forward instead stays in its own 4-entry queue until a slot frees.
Leave and reset clear the schedule.

Three rules keep a dense mesh from filling the schedule with one discovery
flood:

* **One forward per discovery.** Copies of one Route Request (same
  originator and request ID) heard from several neighbours share one queued
  or scheduled forward. A strictly cheaper copy replaces the forward still
  waiting for its jitter or owing retries, as §3.6.3.5.2 permits. An
  equal-cost copy only updates the discovery's sender; it is forwarded on its
  own only when no forward of that discovery is pending.
* **A slot is reserved for relays.** Route Request forwards are moved from
  their queue only while that leaves a free entry. Ordinary relays have no
  queue, so they would otherwise be lost.
* **Early passive-ack completion.** An ordinary broadcast that has been on
  air is released as soon as every router neighbour has been heard relaying
  it, rather than at the end of its passive-acknowledgement window. A
  neighbour whose Link Status frames stopped is not waited for. Route
  Request forwards keep their fixed retries.

0xFFFD/0xFFFC broadcasts are never delivered to sleepy children, and the
passive-ack set contains only router neighbours. Broadcast retries are
therefore the same for every broadcast destination. Buffering 0xFFFF
broadcasts for sleepy children (§3.6.5 indirect delivery) is not implemented.

When a unicast to a neighbour next hop ends in **MAC NoAck**, the link is
penalised: the neighbour's `outgoing_cost` is set to `0` until its next Link
Status restores it. If a routing-table entry offers a different next hop,
the same secured frame is sent once more along it, without a new frame
counter. A Network Status / relay failure is reported only after that.
Penalising the link also means the next frame to that destination starts
route discovery. A frame that did not get on air because the channel was busy
says nothing about the link and costs neither the link nor the route.
A failed many-to-one route holds back frames to its concentrator until the
concentrator's next Route Request, unless the concentrator is a confirmed
direct neighbour. Children are never penalised: their liveness is handled by
child aging and keepalive.

### Tree Routing

Tree routing uses the hierarchical network address space to forward frames
without a route table.  `RoutingTable::tree_route` implements the CSkip
calculation, but the NWK forwarding path does not currently call it (and
`nib.use_tree_routing` defaults to `false`); Zigbee PRO networks use
stochastic addressing, where tree routing does not apply:

```rust,ignore
// CSkip algorithm determines next hop based on address ranges
routing.tree_route(
    our_addr,     // Our NWK address
    dst_addr,     // Destination address
    depth,        // Our depth in the tree
    max_routers,  // nib.max_routers
    max_depth,    // nib.max_depth
) -> Option<ShortAddress>
```

If the destination is within our child address range, it returns the
appropriate child.  Otherwise it returns `None`, meaning "forward to the
parent".

### The Route Table

```rust,ignore
pub struct RoutingTable {
    routes: [RouteEntry; MAX_ROUTES],          // 32 entries
    discoveries: [RouteDiscovery; MAX_ROUTE_DISCOVERIES],  // 8 pending
}
```

Both sizes apply with the `router` feature; a non-routing build sets them to
`0`, so an end device carries no route or route-discovery table.

Each `RouteEntry` tracks:

```rust,ignore
pub struct RouteEntry {
    pub destination: ShortAddress,   // Target NWK address
    pub next_hop: ShortAddress,      // Where to forward
    pub status: RouteStatus,         // Active, DiscoveryUnderway, etc.
    pub many_to_one: bool,           // Concentrator route
    pub route_record_required: bool,
    pub route_record_every_frame: bool, // Low-RAM concentrator
    pub group_id: bool,              // Multicast route
    pub path_cost: u8,               // Sum of link costs
    pub age: u16,                    // Ticks since last use
    pub active: bool,
}
```

**Route status values:**

| Status | Meaning |
|--------|---------|
| `Active` | Route is valid and ready for forwarding |
| `DiscoveryUnderway` | Route request broadcast, awaiting reply |
| `DiscoveryFailed` | No route reply received within timeout |
| `Inactive` | Route expired or was removed |
| `ValidationUnderway` | Route is being validated |

Key operations:

```rust,ignore
routing.next_hop(destination)                    // Look up next hop
routing.update_route(destination, next_hop, cost) // Add/update route
routing.remove(destination)                       // Delete a route
routing.age_by(elapsed_secs)                      // Age all entries
routing.expire_stale(max_age)                     // Drop aged-out routes
routing.mark_discovery(destination)               // Mark as discovering
```

When the route table is full, the oldest entry whose status is not `Active`
is evicted; if every entry is `Active`, `update_route` fails.

A concentrator's source routes (one relay list per destination, learned from
Route Record) follow the same idle-expiry policy as routes: each maintenance
pass ages them by elapsed seconds, and one unused for longer than
`ROUTE_EXPIRY_SECS` (600 s) is retired. Each Route Record from the
destination and each frame sent successfully along the source route restarts
the age (`SourceRouteTable::note_used`). A MAC failure on a source-routed
frame still drops the source route at once. Leaving the network or an NLME
reset forgets every source route.

### Many-to-one and source routing (concentrator)

A coordinator or router built with the `concentrator` feature (enabled by
`ncp-capacity`, so every ZRHP NCP image has it) becomes a concentrator with
`NwkLayer::configure_concentrator(Some(ConcentratorConfig))` (R22
`nwkIsConcentrator`, `nwkConcentratorRadius`,
`nwkConcentratorDiscoveryTime`, Table 3-58); `None` turns it off. An end
device, or a build without the feature, refuses it with `InvalidRequest`.
Without the feature a router keeps no source-route cache
(`MAX_SOURCE_ROUTES` 0) and drops Route Records addressed to it, but still
answers other concentrators' MTORRs, sends Route Records and relays
source-routed frames. A build with the feature whose concentrator is off
drops them the same way (R22 §3.6.3.5: they serve a concentrator's source
routing, which it does not do), and turning the concentrator off forgets
its stored source routes (and the Route Records still queued for a host),
so a concentrator turned on again starts from the paths its own MTORRs
bring in. Reconfiguring a running concentrator keeps them. The ZRHP NCP turns it on by default on its
full-capacity images (see the host protocol, config `0x000D`).

| Field | Default | Meaning |
|---|---|---|
| `kind` | — | `HighRam` (many-to-one 1: a route record table is kept) or `LowRam` (2) |
| `min_interval_secs` | 10 | Shortest time between two MTORRs; a repair MTORR waits for it |
| `max_interval_secs` | 60 | `nwkConcentratorDiscoveryTime`; 0 = startup, repairs and requests only |
| `radius` | 0 | `nwkConcentratorRadius`; 0 = 30 (`2 × nwkMaxDepth`) |
| `route_error_threshold` | 1 | Network Status 0x0B/0x0C reports that trigger a repair |
| `delivery_failure_threshold` | 1 | Delivery failures that trigger a repair: a source-routed frame the first relay did not ACK, or an APS-acknowledged unicast out of retries |

The intervals and `delivery_failure_threshold` are the EmberZNet settings
zigpy-bellows applies (`setConcentrator(minTime 10, maxTime 60,
routeErrorThreshold 3, deliveryFailureThreshold 1, maxHops 0)`); EmberZNet
also counts APS delivery failures. `route_error_threshold` is 1 rather than 3:
a router whose many-to-one route failed reports a single 0x0C and stays cut
off from the concentrator until the next MTORR (below), so a network with
one or two routers never reaches three reports, and its routers would wait
out the whole discovery period, or two of them when that MTORR is lost on
air. Reports only follow real failures, and the minimum interval still
bounds the repair rate.

**Many-to-one Route Requests** (R22 §3.4.1, §3.6.3.5.1) go to NWK and payload
destination `0xFFFC` with path cost 0, once (not retried): at startup (also
each time the NCP starts a network), every `max_interval_secs`, on request
(`request_many_to_one_route_discovery`), and as a repair no sooner than
`min_interval_secs` after the previous one when

- `route_error_threshold` Network Status 0x0B (source route failure) or 0x0C
  (many-to-one route failure) reports reached this concentrator;
- `delivery_failure_threshold` delivery failures happened: source-routed
  frames that failed at their first relay, and APS-acknowledged unicasts
  that ran out of retries (`NwkLayer::note_aps_delivery_failure`, called by
  the APS layer; not for the concentrator's own end-device children, which
  no many-to-one route serves); or
- a unicast to a destination several hops away found neither a source route
  nor a route (a Route Record miss). Misses as a class cause at most one
  repair per discovery period (`max_interval_secs`, or 60 s when periodic
  MTORRs are off): an MTORR at startup, on request, for a miss, or any MTORR
  sent after a miss opens a window in which no miss schedules another, since
  that MTORR already made every router record its path again. Any number of
  destinations missing in rotation (devices that are gone, routers that
  ignore many-to-one routing, the host's burst after a reboot) therefore adds
  nothing to the periodic rate, and a reboot burst adds nothing to the
  startup MTORR; a miss after a quiet period still gets its repair one
  minimum interval later. A destination that already caused a repair does
  not cause another one until it has recorded a path (the last 8 are
  remembered).

A send that fails (no key, MAC error) is retried one minimum interval later.

**Routers** (R22 §3.6.3.5.2) install a many-to-one route to the concentrator
through the neighbour they heard the request from and set Route Record
required on every accepted request (CCB 1487; R23 drops the older "otherwise
unchanged"), so a concentrator that lost its source routes relearns them with
its next MTORR. Before its next unicast data frame to the concentrator a
router sends a Route Record (§3.6.3.5.4); a high-RAM concentrator's requirement
clears after one, a low-RAM one's never. A parent relaying an end-device
child's data over a many-to-one route sends a Route Record on the child's
behalf, with itself as first relay: to a high-RAM concentrator once per child
until the next accepted MTORR (and at once for a child that associated or
rejoined since; `NeighborEntry::route_recorded`), to a low-RAM one before
every frame. Every router on the way appends itself.
A router whose own frame (or Route Record) fails on its many-to-one route
reports a Network Status 0x0C naming itself to the concentrator through a
random other router neighbour (§3.6.3.7.1). A failed many-to-one route blocks
route discovery toward its concentrator (many-to-one routes are not
rediscovered on route errors) until a new MTORR, or for
`MANY_TO_ONE_TOMBSTONE_SECS` (300 s) at most: a concentrator that stopped
announcing itself is then an ordinary destination again.

**The concentrator** stores each Route Record's path as the source route to its
originator and the suffixes as the routes to the relays (§3.6.3.5.4). A
unicast it originates goes, in this order of precedence:

1. directly, to an end-device child or a neighbour with a link confirmed in
   both directions;
2. source-routed over the recorded path (§3.6.3.3.1: relay count `n`, relay
   index `n − 1`, relays closest to the destination first, MAC destination the
   last relay). R22 consults the source route table only without an ACTIVE
   route, but every route the concentrator holds to such a destination is
   either the next hop derived from the same Route Record or older evidence;
   a next-hop route needs every relay to hold its own route to the
   destination, which relaying a Route Record does not give it;
3. by the routing table: a discovered route, or the route through the parent
   that reported the device's join (`note_device_joined_through`). That join
   report drops an older source route that does not end at the reporting
   parent, so a newer join report beats an older path, and the device's next
   Route Record beats the join report;
4. by route discovery.

A recorded path that does not fit the frame (`2 + 2n` header bytes) is skipped
for that frame, which falls back to step 3 or 4.

**Relays** of a source-routed frame (§3.6.3.3.2) check that the relay index
names them, decrement it and forward to the previous list entry; index 0
forwards to the destination; a relay whose end-device child is the destination
delivers to it directly (indirectly to a sleepy child). Relaying a
source-routed frame from a high-RAM concentrator clears the relay's own Route
Record requirement toward it. A relay that cannot forward reports Network
Status 0x0B to the concentrator; the concentrator then forgets that path.

## Neighbor Table

The neighbor table tracks all known nearby devices:

```rust,ignore
pub struct NeighborTable {
    entries: [NeighborEntry; MAX_NEIGHBORS],  // 32 (router), 8 otherwise
    count: usize,
}
```

Each `NeighborEntry` contains:

```rust,ignore
pub struct NeighborEntry {
    pub ieee_address: IeeeAddress,      // 64-bit address
    pub network_address: ShortAddress,  // 16-bit NWK address
    pub device_type: NeighborDeviceType, // Coordinator/Router/EndDevice/Unknown
    pub rx_on_when_idle: bool,          // false = sleepy
    pub relationship: Relationship,      // Parent/Child/Sibling/etc.
    pub lqi: u8,                        // Link Quality (rolling average)
    pub incoming_cost: u8,              // 1-7, our own estimate from LQI
    pub outgoing_cost: u8,              // 0-7, reported by the neighbor itself
    pub link_status_age: u8,            // Missed nwkLinkStatusPeriod intervals
    pub depth: u8,                      // Network depth
    pub permit_joining: bool,           // For routers/coordinators
    pub security_capable: bool,          // Child can authenticate with NWK security
    pub age: u16,                       // Ticks since last heard from
    pub end_device_timeout: u8,         // Accepted ED timeout enum (children)
    pub keepalive_remaining_secs: u32,  // Child keepalive deadline
    pub keepalive_confirmed: bool,      // Child heard from this power cycle
    #[cfg(feature = "router")]
    pub parent_annce_pending: bool,     // Still to be named in Parent_annce
    pub extended_pan_id: IeeeAddress,
    pub active: bool,
}
```

### Relationship Types

```rust,ignore
pub enum Relationship {
    Parent,              // Device we joined through
    Child,               // Device that joined through us
    Sibling,             // Same parent (used for routing)
    PreviousChild,       // Was our child, rejoined elsewhere
    UnauthenticatedChild, // Joined but not yet authenticated
}
```

### Link Cost Calculation

A Zigbee link has **two** costs, and R22 keeps them apart (§3.6.1.5, §3.6.3.1):

* **incoming cost** — this device's own estimate of the link *from* the
  neighbor, derived from the rolling average LQI. Always `1..=7`.
* **outgoing cost** — the cost of the link *to* the neighbor, as measured by
  the neighbor and reported in its Link Status command. `0` means "no Link
  Status naming this device has been received yet", which is not a cheap link
  but an *unknown* one.

LQI (Link Quality Indicator, 0–255) maps to the incoming cost as:

| LQI Range | Cost | Quality |
|-----------|------|---------|
| 201–255 | 1 | Excellent |
| 151–200 | 2 | Good |
| 101–150 | 3 | Fair |
| 51–100 | 5 | Poor |
| 0–50 | 7 | Very poor |

Route discovery uses the worse of the two directions,
`max(incoming, outgoing)`. A many-to-one Route Request from a neighbor whose
outgoing cost is still `0` (no Link Status yet, e.g. a concentrator's first
MTORR after boot) is costed with the incoming estimate alone instead of being
discarded as R22 §3.6.3.5.2 would have it, so a freshly started network gets
its many-to-one routes at once; the next MTORR, after Link Status has been
exchanged, prices the link in both directions.

### Link Status (R22 §3.4.8, §3.6.3.4)

Routers and the coordinator broadcast their link costs every
`nwkLinkStatusPeriod` (15 s) to the router-only broadcast address `0xFFFC`
with radius 1 and no MAC retries — a one-hop broadcast that is never relayed.
End devices neither send nor process Link Status frames.

The list holds one entry per **router** neighbor, sorted ascending by network
address, each carrying this device's incoming cost and the neighbor table's
outgoing cost. A list that does not fit in one frame is fragmented: consecutive
frames overlap by one entry (the last address of frame N is the first address
of frame N+1), the first fragment sets the *first frame* bit, the last sets the
*last frame* bit, and a single-frame list sets both.

On receipt (§3.6.3.4.2) a router resets the sender's age, works out the address
range the frame covers from those two bits, and — if its own address is inside
that range — takes its outgoing cost from its own entry, or sets it to `0` when
the frame covers it but does not list it. Missing `nwkRouterAgeLimit` (3)
consecutive Link Status frames from a router neighbor also resets that cost to
`0` (§3.6.3.4.3).

### Address and PAN ID conflicts (R22 §3.6.1.9, §3.6.1.13)

Two devices can end up on the same 16-bit network address, and two networks on
the same 16-bit PAN identifier. Both are resolved by NWK commands, in
[`zigbee_nwk::conflict`]:

* An address conflict is detected from an authenticated frame whose destination
  IEEE address is not ours but whose destination *short* address is, from a
  frame or `Device_annce` that pairs a known short address with a different
  IEEE address, and from a Network Status command with status code `0x0D`.
  A router or the coordinator announces the conflict by broadcasting that
  command to `0xFFFD` after a random jitter (cancelled if an identical
  announcement arrives first). The device that must move either picks a new
  random address — stochastic addressing on a router — or rejoins, which is
  what an end device always does. A parent reassigns a conflicting end-device
  child with an unsolicited Rejoin Response. An end device takes that address
  if the response comes from its parent, names it by both addresses and is
  secured with the active network key; it stores the address, then announces it.
* A PAN ID conflict is reported to `nwkManagerAddr` with a Network Report
  (0x09) listing the PAN identifiers seen nearby. The network manager picks a
  replacement that appears in neither that list nor its own neighborhood,
  increments `nwkUpdateId`, and broadcasts a Network Update (0x0A). Every
  router applies the new PAN identifier only after
  `nwkNetworkBroadcastDeliveryTime`, so the announcement can still cross the
  network on the old one.

Accepted Network Updates are journaled before their incoming replay floor is
released. Reboot restarts the full broadcast-delivery interval, and a failed
broadcast or apply leaves the transition explicitly retryable. Child address
reassignment follows the same side-effect-first rule: the chosen replacement
is stored before the unsolicited Rejoin Response, and a reboot reuses that
same address instead of selecting a second one.

Only routers and the coordinator process Network Report and Network Update, and
only they announce another device's address conflict; a non-routing build keeps
none of that code. It still detects and resolves a conflict on its *own*
address, which R22 resolves by rejoining.

[`zigbee_nwk::conflict`]: https://github.com/faronov/zigbee-rs/blob/master/zigbee-nwk/src/conflict.rs

### Table Operations

```rust,ignore
neighbors.find_by_short(addr)     // Look up by NWK address
neighbors.find_by_ieee(&ieee)     // Look up by IEEE address
neighbors.parent()                // Get our parent entry
neighbors.children()              // Iterate over child entries (incl. unauthenticated)
neighbors.add_or_update(entry)    // Insert or update
neighbors.remove(addr)            // Remove by NWK address
neighbors.age_tick()              // Increment all age counters
neighbors.iter()                  // Iterate active entries
```

**Eviction policy:** When the table is full, the oldest entry that is not a
parent, child or unauthenticated child is evicted; if none qualifies,
`add_or_update` fails.  Parents and children are never evicted automatically —
this ensures the device never loses track of its parent or its children.

## NIB — Network Information Base

The NIB holds all NWK-layer configuration and state.  It's the NWK equivalent
of the MAC PIB.

### Key Fields

#### Network Identity

| Field | Type | Description | Default |
|-------|------|-------------|---------|
| `extended_pan_id` | `IeeeAddress` | 64-bit network identifier | `[0; 8]` |
| `pan_id` | `PanId` | 16-bit PAN ID | 0xFFFF |
| `network_address` | `ShortAddress` | Our 16-bit address | 0xFFFF |
| `logical_channel` | `u8` | Operating channel (11-26) | 0 |

#### Network Parameters

| Field | Type | Description | Default |
|-------|------|-------------|---------|
| `stack_profile` | `u8` | 0x02 = Zigbee PRO | 0x02 |
| `depth` | `u8` | Our depth in network tree | 0 |
| `max_depth` | `u8` | Maximum network depth | 15 |
| `max_routers` | `u8` | Max child routers | 5 |
| `max_children` | `u8` | Max child end devices | 20 |
| `update_id` | `u8` | Network update counter (`nwkUpdateId`) | 0 |
| `update_id_valid` | `bool` | Whether `update_id` is known-good | `false` |

#### Addressing

| Field | Type | Description | Default |
|-------|------|-------------|---------|
| `ieee_address` | `IeeeAddress` | Our 64-bit IEEE address | `[0; 8]` |
| `parent_address` | `ShortAddress` | Parent's NWK address | 0xFFFF |
| `address_assign` | `AddressAssignMethod` | `TreeBased` or `Stochastic` | `Stochastic` |

#### Routing

| Field | Type | Description | Default |
|-------|------|-------------|---------|
| `use_tree_routing` | `bool` | Enable tree routing fallback | false |
| `source_routing` | `bool` | Enable source routing | false |
| `route_discovery_retries` | `u8` | Max RREQ retries | 3 |

#### Security

| Field | Type | Description | Default |
|-------|------|-------------|---------|
| `security_level` | `u8` | 5 = ENC-MIC-32 | 5 |
| `security_enabled` | `bool` | NWK encryption on/off (set once a network key is active) | false |
| `active_key_seq_number` | `u8` | Active key index | 0 |
| `outgoing_frame_counter` | `u32` | Outgoing frame counter | 0 |
| `outgoing_frame_counter_limit` | `u32` | Durably reserved counter limit | 0 |

#### Permit Joining

| Field | Type | Description | Default |
|-------|------|-------------|---------|
| `permit_joining` | `bool` | Accept new join requests | false |
| `permit_joining_duration` | `u8` | Time remaining (seconds) | 0 |

#### R22 End Device Timeout (client side)

| Field | Type | Description | Default |
|-------|------|-------------|---------|
| `parent_information` | `u8` | `nwkParentInformation`: bit0 MAC Data Poll keepalive, bit1 End Device Timeout Request keepalive | 0 |
| `parent_information_valid` | `bool` | Whether `parent_information` describes the *current* parent | false |
| `end_device_timeout` | `u8` | `nwkEndDeviceTimeout` enumeration in effect (0..=14) | 8 |
| `requested_end_device_timeout` | `u8` | Enumeration carried by the next request | 8 |

### Helper Methods

```rust,ignore
nib.next_seq()            // Get next NWK sequence number (wrapping)
nib.next_route_request_id() // Get next route request ID
nib.next_frame_counter()  // Increment frame counter (None at the reservation limit)
nib.set_frame_counter_reservation(current, limit) // Install a persisted reservation
nib.nwk_update_id()       // Option<u8> — None while nwkUpdateId is unknown

nib.reset_end_device_timeout_negotiation() // New parent: renegotiate from 14
nib.restore_end_device_timeout(info, valid, timeout) // Install a persisted result
nib.end_device_timeout_seconds()           // Enumeration → seconds
```

> **Frame counter reservation:** `next_frame_counter()` only hands out values
> below `outgoing_frame_counter_limit`, a limit the runtime reserves durably in
> NV *before* using it, so a reboot can never reuse a counter.  A fresh NIB has
> a limit of `0`, so no secured frame can be sent until a reservation is
> installed; when the limit is reached `next_frame_counter()` returns `None`
> until the runtime reserves the next block.

## End Device Timeout (NWK 0x0B / 0x0C)

A R22 parent ages a child out of its child table unless the child keeps the
relationship alive. An end device negotiates that lifetime with an **End Device
Timeout Request** and the parent answers with an **End Device Timeout
Response**.

### Wire format

`EdTimeoutRequest` (command 0x0B), two bytes:

| Byte | Field | Notes |
|------|-------|-------|
| 0 | Requested Timeout Enumeration | 0..=14 |
| 1 | End Device Configuration | **Reserved in R22 — always 0** |

`EdTimeoutResponse` (command 0x0C), two bytes; trailing bytes from a future
revision are ignored:

| Byte | Field | Notes |
|------|-------|-------|
| 0 | Status | 0x00 success, 0x01 incorrect value |
| 1 | `nwkParentInformation` | bit0 MAC Data Poll keepalive, bit1 End Device Timeout Request keepalive |

The enumeration is arithmetic, not a lookup table:

```text
0      => 10 s
n >= 1 => 120 << (n - 1) seconds   (2 minutes doubling per step)
8      => 256 min  (the R22 default a parent applies without negotiation)
14     => 16384 min (~11 days, the maximum)
```

`ed_timeout_enum_to_seconds()` rejects anything above 14 rather than clamping,
and `EdTimeoutRequest::new()` is a checked constructor, so an undefined
enumeration can never reach the air or a keepalive deadline.

### Client behaviour

- A fresh join or secured rejoin requests enumeration **14** for battery life
  and interoperability. Enumeration **8** is used only as the recurring
  fallback when no negotiation succeeded.
- The negotiation is reset at the authoritative NWK parent-assignment and
  parent-loss points — association success, secured rejoin success, a Leave
  addressed to this device, a parent that announced its own leave, and a full
  `nlme_leave` — never from a runtime wrapper.
- A 0x0C response is accepted only when the device is an end device, the frame
  came from the current valid unicast parent, it was addressed to this device's
  own network address, and the shared secured-NWK-command guard passed.
- `SUCCESS` stores `parent_info & 0x03` and marks it valid. `INCORRECT_VALUE`
  lowers the requested enumeration one step, never below 8, and never touches
  previously validated parent information. An unknown status changes nothing.
- No `NwkCommandOutcome` is produced: the effect is NIB state, which the
  runtime detects by comparing the negotiation fields around
  `process_incoming_nwk_frame`.

The recurring keepalive, response timeout, retransmissions and persistence live
in `zigbee-runtime` — see
[Event Loop → End Device Timeout keepalive](./event-loop.md).

### Parent (router/coordinator) behaviour

> The entire parent/router server side described below — End Device Timeout
> child aging, MAC parent-command servicing, the rejoin/Update-Device path and
> Parent Announce — is gated on the `router` capability feature and its
> periodic work runs from a dedicated `run_parent_nwk_maintenance` step. A
> non-routing end-device (sensor) build compiles it out of the image entirely;
> only the role-independent common NWK maintenance (neighbour-cache aging) and
> the End Device Timeout **client** remain.

A routing device implements the **server** side of the same exchange:

- A 0x0B request is accepted only when it comes from a directly-attached,
  **authenticated** child (`Relationship::Child`) whose stored IEEE matches the
  authenticated NWK source, and only when addressed to this parent's own short
  address (and matching IEEE, if the child included one). The reserved End
  Device Configuration byte must be zero and the enumeration must be defined.
  This keeps an arbitrary network member — or a still-provisional child — from
  rewriting a child's timeout state.
- The supported-enumeration policy accepts every defined R22 value 0..=14
  (`respond_to_end_device_timeout_request`); the parent imposes no tighter
  bound, so the answer is `SUCCESS` with the requested enumeration. An
  out-of-range value takes the deterministic `INCORRECT_VALUE` branch and falls
  back to enumeration 8. `nwkParentInformation` advertises both keepalive
  methods (`PARENT_INFO_MASK`).
- The 0x0C response is delivered directly to an rx-on child and **indirectly**
  (queued, MAC Frame Pending armed) to a sleepy child, reusing the same parent
  queue / Data Request path as the Rejoin Response.

### Child aging and keepalive (parent side)

Each authenticated end-device child carries an accepted timeout enumeration and
a `keepalive_remaining_secs` deadline (a `u32`, because enumeration 14 exceeds
the `u16` neighbour age counter). The deadline is:

- **armed** to the full window of the accepted enumeration when the child
  authenticates (association + key proof, secured rejoin, or restore);
- **reset** on every advertised keepalive — a MAC Data Poll, an End Device
  Timeout Request — and on any CCM*-authenticated frame whose auxiliary-header
  source IEEE matches the child (the *secured-traffic keepalive*, keyed on the
  authenticated identity so it cannot be spoofed);
- **aged down** each shared tick with saturating subtraction; at zero the child
  is evicted, cleaning the coupled indirect queue, routing entry, replay
  counters, MAC Frame Pending flag and the runtime's deferred Update-Device.

Router children age via Link Status, not this deadline; unauthenticated
(provisional) children keep the existing short provisional-child timer.

A child restored from the durable child table (reboot) or from a backup
(`restore_child`) has not been heard yet: its deadline is armed to the full
window of its enumeration at that moment, so its clock starts at the
restore. The countdown is not persisted, so every reboot or restore starts
a new window. An enumeration that comes from outside the R22 exchange and
is undefined (`frames::ed_timeout_enum_or_default`) is the default 8, never
the longest window.

Anything that vouches for a child outside the running stack — the durable
child table snapshot and a coordinator's backup export — asks
`NwkLayer::child_is_live` / `live_children`: an authenticated `Child` (never
a provisional one) whose countdown still exceeds the time not yet charged
to it. That time is a lower bound kept with one MAC-clock mark, moved at
every aging pass and every (re)arm, so a child whose window has elapsed is
not vouched for even before the next aging pass. The aging pass remains the
only removal path (coupled-state cleanup and the host departure event).

### Durable child table, Parent Announce and the orphan procedure

A router persists its authenticated children through a **separate** crash-safe
store (`child_store`), independent of the security journal and bound to the
extended PAN ID the children belong to — see
[NV storage → Child table](../advanced/nv-storage.md). `restore_child_table()`
re-installs them and schedules the R22 **Parent Announce**
(ZDP `Parent_annce`, 0x001F, broadcast to 0xFFFC after
`apsParentAnnounceTimer`), so a former parent of a child that has since moved
prunes its stale record; see [ZDO → Parent Announce](./zdo.md).

Restoring the table is also what lets the rebooted router answer the R22
§3.6.1.4.3.2 **parent orphan procedure**: `NwkLayer::orphan_child_short()`
resolves an orphan's extended address to the network address the parent already
holds, but only for a joined router/coordinator and only for an *authenticated*
`Child`. Everything else — an unknown device, a provisional
`UnauthenticatedChild`, or a child that was never restored because its record
belonged to another network — yields `None`, and the MAC transmits no
coordinator realignment at all.

The current version-5 child journal also owns wire-visible child lifecycle
ordering:

1. commit a reassignment, departure, Remove-Device, or remove-children intent;
2. record the authenticated incoming NWK replay floor (RAM only);
3. only then send a Rejoin Response, Update-Device, child Leave, ACK, or relay.

For sleepy children, a queued Leave is tagged in the indirect queue. The live
child relationship remains until the MAC confirms the poll delivery; a reboot
loses only the volatile queue and reconstructs the command from the durable
intent. `Update-Device(DeviceLeft)` is likewise retained until the remote
Trust Center's APS ACK. These rules prevent a power cut from both forgetting a
side effect and rejecting the peer's legitimate retransmission as replay.

## `NwkStatus` — Error Codes

NWK operations return `NwkStatus` on failure:

```rust,ignore
pub enum NwkStatus {
    Success              = 0x00,
    InvalidParameter     = 0xC1,
    InvalidRequest       = 0xC2,  // e.g., formation on non-coordinator
    NotPermitted         = 0xC3,
    StartupFailure       = 0xC4,  // MAC start failed
    AlreadyPresent       = 0xC5,
    SyncFailure          = 0xC6,
    NeighborTableFull    = 0xC7,
    UnknownDevice        = 0xC8,
    UnsupportedAttribute = 0xC9,
    NoNetworks           = 0xCA,  // Scan found nothing
    MaxFrmCounterReached = 0xCC,  // Frame counter exhausted
    NoKey                = 0xCD,  // No network key available
    BadCcmOutput         = 0xCE,  // AES-CCM* decryption failed
    RouteDiscoveryFailed = 0xD0,  // No route found
    RouteError           = 0xD1,  // Route broke during use
    BtTableFull          = 0xD2,  // Broadcast transaction table full
    FrameNotBuffered     = 0xD3,
    FrameTooLong         = 0xD4,  // NWK frame exceeds max size
}
```

## Network Security

All NWK-layer frames in Zigbee 3.0 are encrypted.  zigbee-rs implements
standard Zigbee PRO NWK security:

### How It Works

- **Algorithm:** AES-128-CCM* with a 4-byte Message Integrity Code (MIC)
- **Security Level:** 5 (ENC-MIC-32) — standard for Zigbee PRO
- **Key type:** A single **network key** shared by all devices on the network
- **Frame counter:** 32-bit counter for replay protection (each sender
  maintains their own)
- **Key distribution:** The coordinator distributes the network key during
  joining via the APS Transport Key command (itself protected by the well-known
  Trust Center Link Key)

### NWK Security Header

Every secured NWK frame includes an auxiliary security header:

```rust,ignore
pub struct NwkSecurityHeader {
    pub security_control: u8,      // Security level + key identifier + flags
    pub frame_counter: u32,        // Replay protection
    pub source_address: IeeeAddress, // 64-bit sender IEEE address
    pub key_seq_number: u8,        // Which network key was used
}
```

The security control field for standard Zigbee is always `0x2D`:
- Security Level = 5 (ENC-MIC-32)
- Key Identifier = 1 (Network Key)
- Extended Nonce = 1 (source address present)

### Key Management

```rust,ignore
// Install a network key
nwk.security_mut().set_network_key(key, seq_number);

// Read the active key
if let Some(key_entry) = nwk.security().active_key() {
    // key_entry.key: [u8; 16]
    // key_entry.seq_number: u8
}

// Look up key by sequence number (for key rotation)
let key = nwk.security().key_by_seq(1);

// Key rotation: stage a delivered key, activate it on Switch-Key
nwk.security_mut().stage_network_key(next_key, next_seq);
nwk.switch_active_network_key(next_seq);
```

The security module stores up to 2 keys (`MAX_NETWORK_KEYS`: active +
previous/staged) to support seamless key rotation.

### Replay Protection

The NWK security module maintains a **frame counter table** that maps each
sender's IEEE address and network-key sequence to the last seen frame counter
(64 entries with `router`, 16 otherwise).  The table is the only authority for
incoming NWK counters: it is never written to flash and is forgotten on
reboot (the EmberZNet/ZBOSS/Z-Stack trade-off; see
[NV storage](../advanced/nv-storage.md#incoming-nwk-replay-floors-are-ram-only)).
An end device keeps one slot for its parent (or the new parent during a
secure rejoin): other new senders are refused once only that slot is left,
and the parent may replace the earliest-admitted non-parent floor of a full
table.  A router keeps slots reserved for its parent and children, may
reclaim floors of the retained previous network key (which seals that key for
the rest of the boot), and may evict a floor only after its sender has been
silent for the configurable stale timeout (default one hour); parent and
child floors are never evicted.  A refused new sender is counted in
`replay_table_full`, separately from `replay_rejections`.  When a secured
frame arrives:

1. `check_frame_counter(source, counter)` — verifies the counter is strictly
   greater than the last seen value
2. If the frame decrypts and verifies successfully:
   `commit_frame_counter(source, counter)` — updates the table

This two-phase approach prevents attackers from advancing the counter with
forged frames that fail MIC verification.

## Summary

The NWK layer handles the "mesh" in Zigbee mesh networking:

| Capability | How |
|------------|-----|
| Find networks | Active scan + beacon parsing |
| Join | MAC association + short address assignment |
| Form (coordinator) | ED scan + PAN creation |
| Route (mesh) | AODV on-demand route discovery |
| Route (tree) | CSkip helper (not used by the forwarding path) |
| Track neighbors | Neighbor table with LQI-based costs |
| Encrypt | AES-128-CCM* with network key + frame counter |
| Prevent replay | Per-sender frame counter tracking |

Most of this happens transparently when you call `device.start()` and run the
event loop.  The NWK layer's internal state (NIB, neighbor table, routing table,
security keys) can be inspected for debugging; the network identity, keys,
outgoing frame-counter reservations and incoming APS replay floors are persisted through the runtime's crash-safe
`SecurityStateStore` journal (`start_or_resume_with_security_store()`), and
router children through the separate child store — see
[NV storage](../advanced/nv-storage.md).  The older item-by-item
`device.save_state()` is deprecated and only available with the `legacy-nv`
feature.
