**English** | [Русский](mac.ru.md)

# MAC Layer & Backends

The MAC (Medium Access Control) layer is the boundary between the
platform-independent Zigbee stack and the hardware-specific 802.15.4 radio.
In zigbee-rs, **`MacDriver`** is the End Device-capable core boundary.
Backends that genuinely implement the parent primitives additionally carry
the sealed **`ParentMacDriver`** capability.

```text
┌──────────────────────────────────────────┐
│  Zigbee Stack (NWK / APS / ZCL / BDB)    │  platform-independent
└───────────────┬──────────────────────────┘
                │ MacDriver trait
┌───────────────┴──────────────────────────┐
│  MAC backends: esp / nrf / bl702 / …      │  platform-specific
└──────────────────────────────────────────┘
```

Each hardware platform exposes a `MacDriver`; the upper stack never touches
radio hardware directly. Parent/router construction additionally requires the
sealed `ParentMacDriver` marker rather than relying on success-shaped default
methods.

## The `MacDriver` Trait

`MacDriver` is an async trait covering the minimal complete set of MLME/MCPS
primitives needed for Zigbee PRO R22 operation.  All methods are async to
support interrupt-driven radios with Embassy or other async executors.

```rust,ignore
pub trait MacDriver {
    // Scanning
    async fn mlme_scan(&mut self, req: MlmeScanRequest)
        -> Result<MlmeScanConfirm, MacError>;

    // Association
    async fn mlme_associate(&mut self, req: MlmeAssociateRequest)
        -> Result<MlmeAssociateConfirm, MacError>;
    async fn mlme_associate_response(&mut self, rsp: MlmeAssociateResponse)
        -> Result<(), MacError>;
    async fn mlme_disassociate(&mut self, req: MlmeDisassociateRequest)
        -> Result<(), MacError>;

    // Management (reset is synchronous)
    fn mlme_reset(&mut self, set_default_pib: bool)
        -> Result<(), MacError>;
    async fn mlme_start(&mut self, req: MlmeStartRequest)
        -> Result<(), MacError>;

    // PIB access
    async fn mlme_get(&self, attr: PibAttribute)
        -> Result<PibValue, MacError>;
    async fn mlme_set(&mut self, attr: PibAttribute, value: PibValue)
        -> Result<(), MacError>;

    // Polling (sleepy devices)
    async fn mlme_poll(&mut self)
        -> Result<Option<MacFrame>, MacError>;

    // Data service
    async fn mcps_data(&mut self, req: McpsDataRequest<'_>)
        -> Result<McpsDataConfirm, MacError>;
    async fn mcps_data_indication(&mut self)
        -> Result<McpsDataIndication, MacError>;

    // Capability query
    fn capabilities(&self) -> MacCapabilities;

    // Provided methods with defaults: mlme_poll_timeout,
    // mlme_poll_joined and mcps_data_indication_timeout (bounded waits),
    // plus the parent-only
    // primitives listed under "Parent capability boundary" below.
}
```

### Method Reference

#### Scanning

| Method | Description |
|--------|-------------|
| `mlme_scan(req)` | Perform an ED, Active, Passive, or Orphan scan.  Scans channels in `req.channel_mask` for `req.scan_duration`.  Returns discovered PAN descriptors or energy measurements. |

#### Association

| Method | Description |
|--------|-------------|
| `mlme_associate(req)` | Request association with a coordinator on `req.channel`.  Returns the assigned short address on success. |
| `mlme_associate_response(rsp)` | Coordinator/Router only.  Respond to an association request with an assigned address or denial. |
| `mlme_disassociate(req)` | Send a disassociation notification to leave the PAN. |

#### Management

| Method | Description |
|--------|-------------|
| `mlme_reset(set_default_pib)` | Reset the MAC to its default state.  If `true`, all PIB attributes are reset to defaults. |
| `mlme_start(req)` | Start a PAN (coordinator) or begin beacon transmission (router).  End devices do not use this. |

#### PIB Access

| Method | Description |
|--------|-------------|
| `mlme_get(attr)` | Read a MAC PIB attribute (e.g., short address, PAN ID, channel). |
| `mlme_set(attr, value)` | Write a MAC PIB attribute. |

#### Polling

| Method | Description |
|--------|-------------|
| `mlme_poll()` | Send a MAC Data Request to the coordinator and return any pending indirect frame.  Used by Sleepy End Devices to retrieve queued data. |
| `mlme_poll_joined()` | The steady-state poll of a joined end device (`ZigbeeNode::poll`). Defaults to `mlme_poll`; `SoftMacCore` never adds the extended-source fallback poll here, because a parent keys a joined child's frames by its short address. Join and rejoin keep the fallback (`mlme_poll`/`mlme_poll_timeout`). |

#### Data Service

| Method | Description |
|--------|-------------|
| `mcps_data(req)` | Transmit a MAC frame to `req.dst_address` with the specified options (ACK, security, indirect). |
| `mcps_data_indication()` | Block until an incoming MAC frame is received from the radio.  The caller filters by frame type and addressing. |

#### Capability Query

| Method | Description |
|--------|-------------|
| `capabilities()` | Returns a `MacCapabilities` struct describing what this backend supports. |

### `MacCapabilities`

```rust,ignore
pub struct MacCapabilities {
    /// Can act as PAN coordinator
    pub coordinator: bool,
    /// Can act as router (relay frames)
    pub router: bool,
    /// Autonomous MAC-level hardware security offload (not mere silicon AES)
    pub hardware_security: bool,
    /// Maximum frame payload size (typically 102 bytes)
    pub max_payload: u16,
    /// Minimum supported TX power
    pub tx_power_min: TxPower,
    /// Maximum supported TX power
    pub tx_power_max: TxPower,
}
```

## Available Backends

zigbee-rs ships with MAC backends for a wide range of 802.15.4 radios.  Each
backend is behind a Cargo feature flag:

| Backend | Feature flag | MAC type | Current validation |
|---|---|---|---|
| ESP32-C6/H2/C5 | `esp32c6`, `esp32h2`, `esp32c5` (+ `esp-parent`, `pan-coordinator`) | `EspSoftMac` = `SoftMacCore<EspRadioPhy>`; router and NCP `EspRouterMac` = `SoftMacCore<EspRadioPhy, Parent<..>>` | End Device, Router and ZRHP NCP coordinator; C6 sleepy End Device, always-on End Device and Router, C5 Router and the H2/C6 NCP lab-tested on hardware; see the ESP32 platform guide |
| ESP32-S31 | `esp32s31` | `EspSoftMac` / `EspRouterMac` (same backend, esp-hal 1.2 / esp-radio 1.0.0-beta.1 train) | always-on End Device, Router and ZRHP NCP lab-tested on hardware; MAC primitives checked by `tools/esp32s31-radio-lab`; sleepy sensor, router children and OTA open |
| ESP-IDF application (any ESP-IDF 802.15.4 chip; hosted ESP32-S31 hub) | platform crate `esp-idf-radio` (zigbee-mac `esp-shared`) | `IdfSoftMac` / `IdfParentMac` = `SoftMacCore<IdfRadioPhy, …>` over the ESP-IDF v6.1.1 C driver | radio primitives lab-tested on an ESP32-S31 (`tools/esp32s31-idf-radio-lab`); the Zigbee stack has not run on it yet; see the ESP32 platform guide |
| nRF52840/52833 | `nrf52840`, `nrf52833` | `NrfSoftMac` = `SoftMacCore<NrfRadioPhy>` (sensor); `NrfIsrSoftMac` and `NrfRouterMac` over `NrfIsrRadioPhy` with feature `nrf-isr-phy` (always-on ED, router, NCP with `pan-coordinator`) | End Device, Router and ZRHP NCP coordinator; nRF52833 router hardware-tested with ZHA; nRF52840 NCP lab-tested on the DK and the PCA10059; see the nRF platform guide |
| BL702 | `bl702` (+ `hardware-aes-bl702`) | `Bl702SoftMac` = `SoftMacCore<Bl702RadioPhy>` | End Device; XT-ZB1 commissioning, reset/resume, Idle sleep and OTA hardware-tested on one board (legacy lmac154 `Bl702Mac` removed) |
| CC2340R5 | `cc2340` | `Cc2340SoftMac` = `SoftMacCore<Cc2340RadioPhy>` | End Device; on `SoftMacCore` (legacy `Cc2340Mac` deleted) one board joined ZHA, was interviewed, reported and resumed after reset (2026-11-22, `LAES` run). The radio bring-up, PBE frame filtering and hardware auto-ACK measurements predate the move. Entropy: radio ADC noise → health tests → CBC-MAC → AES-128 CTR_DRBG on `LAES` (lab-tested on one board); fails closed if seeding fails. |
| TLSR8258 sensors | `tlsr8258` (+ `hardware-aes`) | `TelinkMac` = `SoftMacCore<TelinkRadioPhy>` | End Device; `telink` is a compatibility alias |
| TLSR8258 router | `tlsr8258` (+ `hardware-aes`) | `TelinkRouterMac` = `SoftMacCore<TelinkRadioPhy, Parent<8, 8, 0>>` | Router; ZHA join, interview and reset resume hardware-tested on the shared core; no child has joined through it yet (see the Telink platform guide) |
| PHY6222/PHY6252 | `phy6222` (+ `phy6222-diag`) | `Phy6222SoftMac` = `SoftMacCore<Phy6222RadioPhy>` | End Device; PB-03F-Kit (PHY6252) join, interview, reporting, resume and SRAM-ISR ACK timing hardware-tested; EVK images build/layout only |
| EFR32MG1 | `efr32` (+ `hardware-aes-efr32mg1`) | `Efr32Mac` = `SoftMacCore<Efr32RadioPhy, EndDevice, 1>` | End Device; build-, layout- and host-tested since the move to `SoftMacCore` (legacy hand-written MLME deleted); earlier TRÅDFRI path evidence predates the move, real OTA install open |
| EFR32MG22/MG21/MG24 | `efr32mg22`, `efr32mg21`, `efr32mg24` (PA and crystal chosen by the board) | `Efr32s2SoftMac` = `SoftMacCore<Efr32s2RadioPhy>`; router and NCP `Efr32s2RouterMac` | End Device, Router and ZRHP NCP coordinator; MG22 (BRD4183A) ZHA join, interview, reporting, resume and EM2 polling hardware-tested; MG21 on the ZBT-1 joins ZHA as an always-on End Device (lab-tested); MG24 Router (BRD4187A, EK2703A) and NCP (BRD4187A) lab-tested; BRD4181A build-only |
| CC26x2/CC13x2 | `cc26x2` | `Cc26x2SoftMac`; router and NCP `Cc26x2RouterMac` = `SoftMacCore<Cc26x2RadioPhy, Parent<..>>` | Router on the ZBDongle-P (CC2652P) joined and was interviewed by ZHA; the CC2652P7 NCP is build-only; see the CC26x2 platform guide |
| STM32WB55 | `stm32wb` | `Stm32wbMac` (ST's 802.15.4 MAC on CPU2 over IPCC, not `SoftMacCore`) | Router (`ParentMacDriver`, `coordinator: false`); ZHA join and interview as a Router hardware-tested; see the STM32WB platform guide |
| Mock | `mock` | `MockMac` | host-only `ParentMacDriver`; router/coordinator/Trust-Center tests |

All real backends implement the End Device primitives. The shared
`SoftMacCore` parent role (`SoftMacCore<P, Parent<..>>`, the router MAC of the
soft-MAC router images), the STM32WB `Stm32wbMac` and `MockMac` implement the
sealed `ParentMacDriver`. They report `router: true`; the parent role reports
`coordinator: true` only with the `zigbee-mac` feature `pan-coordinator`,
which the ZRHP NCP images enable (`Stm32wbMac` always reports `false`). An
end-device MAC uses `MacCapabilities::non_parent`.

### Shared software MAC: `SoftMacCore`

Most backends no longer implement `MacDriver` by hand.
`SoftMacCore<P, R = EndDevice, RX>` (`zigbee-mac/src/soft_mac.rs`) implements
scan, association, polling, CSMA-CA, retries, ACK wait and pending RX once,
over a thin chip-specific `RadioPhy` (`zigbee-mac/src/phy.rs`) plus
`PlatformServices` (`zigbee-mac/src/platform.rs`: monotonic time, delay,
entropy). Optional behaviour is selected at compile time:

- the `RadioPhy::Tx` marker type — `SoftwareTx` (software CSMA-CA/ACK
  wait), `AckWaitTx` (ISR/radio waits for the Imm-Ack; PHY62x2) or `FullTx`
  (HAL runs CSMA-CA, retries and ACK wait; TLSR8258);
- the role parameter `R` — zero-sized `EndDevice`, or
  `Parent<EVENTS, ASSOC, PENDING>` (`zigbee-mac/src/soft_mac/parent.rs`) with
  beacon/orphan/association responses and indirect frame-pending;
- the retained-RX depth `RX`.

Every real backend now runs on `SoftMacCore`. See [Soft MAC Porting](../advanced/soft-mac-porting.md) for
the `RadioPhy` contract and port status, and
[Firmware Size](../advanced/firmware-size.md#mac-unification-footprint-baseline) for the per-image MAC footprint
measured by `tools/mac-footprint.py`.

### Choosing a Backend

Enable exactly one backend in your `Cargo.toml`:

```toml
[dependencies]
zigbee-mac = { path = "../zigbee-mac", features = ["esp32c6"] }
```

The protocol and shared application remain platform-independent, but a port is
not only a feature change. The composition root must also select:

- chip startup and the concrete `MacDriver`;
- a board resource crate;
- product identity/profile/policy/storage/linker/OTA;
- narrow wake/status/sensor/supervisor/diagnostic adapters.

Use the [platform guides](../platform-guides/nrf.md) to choose only among paths
whose validation level meets the product's requirements. A compile-only
backend is not a production recommendation.

## The Mock Backend

The `mock` feature provides `MockMac` — a fully functional in-memory MAC
implementation for testing:

```rust,ignore
use zigbee_mac::mock::MockMac;

// Create with a specific IEEE address
let mac = MockMac::new([0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77]);

let device = ZigbeeDevice::builder(mac)
    .device_type(DeviceType::EndDevice)
    .build();
```

`MockMac` simulates scan responses, association, and data transfer — useful for
integration tests and CI pipelines where no radio hardware is available.

## Writing Your Own `MacDriver`

For a new 802.15.4 radio, prefer implementing a `RadioPhy` and reusing
`SoftMacCore` (see [Soft MAC Porting](../advanced/soft-mac-porting.md)); a
hand-written `MacDriver` is only needed when the radio core runs the MAC
itself. The trait skeleton is:

```rust,ignore
use zigbee_mac::*;

pub struct MyRadioMac {
    // Your radio peripheral handle, state, buffers, etc.
}

impl MacDriver for MyRadioMac {
    async fn mlme_scan(&mut self, req: MlmeScanRequest) -> Result<MlmeScanConfirm, MacError> {
        // 1. Configure radio for the requested scan type
        // 2. For each channel in req.channel_mask:
        //    - Set radio to channel
        //    - Send beacon request (active scan) or listen (passive/ED)
        //    - Collect responses for scan_duration
        // 3. Return collected PAN descriptors or ED values
        todo!()
    }

    async fn mlme_associate(&mut self, req: MlmeAssociateRequest) -> Result<MlmeAssociateConfirm, MacError> {
        // 1. Set radio to req.channel
        // 2. Send Association Request command frame to req.coord_address
        // 3. Wait for Association Response (with timeout)
        // 4. Return assigned short address
        todo!()
    }

    async fn mlme_associate_response(&mut self, rsp: MlmeAssociateResponse) -> Result<(), MacError> {
        // PARENT-ONLY. Leave this returning `Err(MacError::Unsupported)` unless
        // you are also implementing the other parent primitives and
        // `ParentMacDriver` — see "Parent capability boundary" below.
        Err(MacError::Unsupported)
    }

    async fn mlme_disassociate(&mut self, req: MlmeDisassociateRequest) -> Result<(), MacError> {
        // Send Disassociation Notification frame
        todo!()
    }

    fn mlme_reset(&mut self, set_default_pib: bool) -> Result<(), MacError> {
        // Reset radio hardware, optionally reset PIB to defaults
        todo!()
    }

    async fn mlme_start(&mut self, req: MlmeStartRequest) -> Result<(), MacError> {
        // PARENT-ONLY. Starting a PAN asserts that this device will answer
        // Beacon Requests, admit children and deliver indirect transactions.
        // Until your backend implements `ParentMacDriver`, delegate to the
        // shared helper so the request shape is still validated and the
        // missing capability is reported explicitly instead of being
        // swallowed by an `Ok(())` that only retunes the radio.
        start_requires_parent_capability(&req)
    }

    async fn mlme_get(&self, attr: PibAttribute) -> Result<PibValue, MacError> {
        // Read PIB attribute from your stored state or hardware registers
        todo!()
    }

    async fn mlme_set(&mut self, attr: PibAttribute, value: PibValue) -> Result<(), MacError> {
        // Write PIB attribute to your stored state and configure hardware
        todo!()
    }

    async fn mlme_poll(&mut self) -> Result<Option<MacFrame>, MacError> {
        // Send Data Request to coordinator, wait for response
        todo!()
    }

    async fn mcps_data(&mut self, req: McpsDataRequest<'_>) -> Result<McpsDataConfirm, MacError> {
        // Build 802.15.4 frame from req, transmit via radio with CSMA-CA
        // If req.tx_options.ack_tx, wait for ACK
        todo!()
    }

    async fn mcps_data_indication(&mut self) -> Result<McpsDataIndication, MacError> {
        // Wait for incoming frame from radio (interrupt-driven)
        // Parse 802.15.4 header, return payload + addressing
        todo!()
    }

    fn capabilities(&self) -> MacCapabilities {
        // A new backend starts life without parent capability: the
        // `MacDriver` parent primitives above are still `Unsupported`
        // defaults, so it can neither relay for a network nor admit
        // children. `non_parent()` forces `coordinator: false` and
        // `router: false`, which makes the dishonest claim unrepresentable.
        //
        // Do NOT hand-write `MacCapabilities { router: true, .. }` to "enable"
        // a router: the runtime arms parent servicing from these flags and
        // `zigbee-bdb` gates network formation on `coordinator`, so an
        // untruthful flag arms parent mode over primitives that can only
        // fail. Router construction is separately blocked by the sealed
        // `ParentMacDriver` bound described below.
        MacCapabilities::non_parent(102, TxPower(-20), TxPower(8))
    }
}
```

> **Tip:** For the end-device primitives (scan timing, CSMA-CA retry, ACK
> waiting, poll handling), study the shared `SoftMacCore`
> (`zigbee-mac/src/soft_mac.rs`) and one of its `RadioPhy` backends, for
> example `zigbee-mac/src/efr32s2`.
> For the parent-side primitives — beacon response, association response, orphan realignment and
> frame-pending indirect delivery — the in-tree references are the shared
> `SoftMacCore` parent role (`zigbee-mac/src/soft_mac/parent.rs`, used by the
> TLSR8258 router over `zigbee-mac/src/telink/radio_phy.rs`) and the host
> `MockMac`.

## MAC Primitives Reference

The MAC layer uses structured request/confirm/indication types that map to IEEE
802.15.4 service primitives.

### Scan Primitives

```rust,ignore
pub struct MlmeScanRequest {
    pub scan_type: ScanType,        // Ed, Active, Passive, Orphan
    pub channel_mask: ChannelMask,  // Which channels to scan
    pub scan_duration: u8,          // Duration exponent (0-14)
}

pub struct MlmeScanConfirm {
    pub scan_type: ScanType,
    pub pan_descriptors: PanDescriptorList,   // Up to 16 discovered PANs
    pub energy_list: EdList,                  // Up to 16 ED results
}
```

**Scan types:**

| Type | Description |
|------|-------------|
| `ScanType::Ed` | Measure noise energy on each channel |
| `ScanType::Active` | Send beacon requests, collect responses |
| `ScanType::Passive` | Listen for beacons without transmitting |
| `ScanType::Orphan` | Search for our coordinator after losing sync |

**Scan duration:** The time spent on each channel is
`aBaseSuperframeDuration × (2^n + 1)` symbols (16 µs each).  Typical values:

| Exponent | Time per channel | Use case |
|----------|-----------------|----------|
| 3 | ~138 ms | Fast scan |
| 5 | ~507 ms | Normal scan |
| 7 | ~1.98 s | Thorough scan |

### Association Primitives

```rust,ignore
pub struct MlmeAssociateRequest {
    pub channel: u8,                    // Channel to associate on
    pub coord_address: MacAddress,      // Coordinator address
    pub capability_info: CapabilityInfo, // Our capabilities
}

pub struct CapabilityInfo {
    pub device_type_ffd: bool,     // Full Function Device
    pub mains_powered: bool,
    pub rx_on_when_idle: bool,     // false = sleepy
    pub security_capable: bool,
    pub allocate_address: bool,    // Request short address
}

pub struct MlmeAssociateConfirm {
    pub short_address: ShortAddress,   // Assigned address (or 0xFFFF on failure)
    pub status: AssociationStatus,     // Success, PanAtCapacity, PanAccessDenied
}
```

### Data Primitives

```rust,ignore
pub struct McpsDataRequest<'a> {
    pub src_addr_mode: AddressMode,    // None, Short, Extended
    pub dst_address: MacAddress,
    pub payload: &'a [u8],            // Up to MAX_MAC_PAYLOAD (127) bytes
    pub msdu_handle: u8,               // Handle for TX confirmation
    pub tx_options: TxOptions,
}

pub struct TxOptions {
    pub ack_tx: bool,          // Request ACK from receiver
    pub frame_pending: bool,   // Set Frame Pending in the MAC header
    pub indirect: bool,        // Indirect TX (for sleepy children)
    pub security_enabled: bool, // MAC-level security
}

pub struct McpsDataIndication {
    pub src_address: MacAddress,
    pub dst_address: MacAddress,
    pub lqi: u8,                // Link Quality (0-255)
    pub payload: MacFrame,      // Received frame data
    pub security_use: bool,
}
```

### `MacFrame` — Zero-Allocation Frame Buffer

`MacFrame` is a fixed-size buffer (127 bytes) that holds received frame data
without heap allocation:

```rust,ignore
pub struct MacFrame {
    buf: [u8; MAX_MAC_PAYLOAD],  // 127 bytes
    len: usize,
}

impl MacFrame {
    pub fn from_slice(data: &[u8]) -> Option<Self>;
    pub fn as_slice(&self) -> &[u8];
    pub fn len(&self) -> usize;
    pub fn is_empty(&self) -> bool;
}
```

## `MacError` — Error Types

All `MacDriver` methods return `Result<_, MacError>`:

```rust,ignore
pub enum MacError {
    NoBeacon,             // No beacon received during scan
    InvalidParameter,     // Invalid parameters supplied
    RadioError,           // Hardware radio failure
    ChannelAccessFailure, // CSMA-CA failed (channel busy)
    NoAck,                // No acknowledgement received
    FrameTooLong,         // Frame exceeds PHY maximum
    Unsupported,          // Operation not supported by backend
    SecurityError,        // MAC security processing failed
    TransactionOverflow,  // Indirect queue full
    TransactionExpired,   // Indirect frame expired before delivery
    ScanInProgress,       // Another scan is already running
    TrackingOff,          // Lost superframe tracking
    AssociationDenied,    // Coordinator denied association
    PanAtCapacity,        // PAN has no room for more devices
    NoData,               // No data frame within timeout (poll)
    Other,                // Unclassified error
}
```

## PibAttribute & PibValue — The MAC Configuration Interface

The NWK layer configures the MAC through PIB (PAN Information Base) get/set
operations.  This is the standard IEEE 802.15.4 configuration mechanism.

### PibAttribute Reference

#### Addressing (set during join)

| Attribute | ID | Description | Default |
|-----------|-----|-------------|---------|
| `MacShortAddress` | 0x53 | Own 16-bit NWK address | 0xFFFF (unassigned) |
| `MacPanId` | 0x50 | PAN ID of our network | 0xFFFF (not associated) |
| `MacExtendedAddress` | 0x6F | Own 64-bit IEEE address | From hardware |
| `MacCoordShortAddress` | 0x4B | Parent's short address | — |
| `MacCoordExtendedAddress` | 0x4A | Parent's extended address | — |

#### Network Configuration

| Attribute | ID | Description |
|-----------|-----|-------------|
| `MacAssociatedPanCoord` | 0x56 | Is this the PAN coordinator? |
| `MacRxOnWhenIdle` | 0x52 | Receive during idle (false = sleepy) |
| `MacAssociationPermit` | 0x41 | Accepting join requests? |

#### Beacon (always 15/15 for Zigbee PRO non-beacon mode)

| Attribute | ID | Description |
|-----------|-----|-------------|
| `MacBeaconOrder` | 0x47 | Beacon interval (always 15) |
| `MacSuperframeOrder` | 0x54 | Superframe duration (always 15) |
| `MacBeaconPayload` | 0x45 | Beacon payload bytes |
| `MacBeaconPayloadLength` | 0x46 | Length of beacon payload |

#### TX/RX Tuning

| Attribute | ID | Description | Default |
|-----------|-----|-------------|---------|
| `MacMaxCsmaBackoffs` | 0x4E | Max CSMA-CA retries | 4 |
| `MacMinBe` | 0x4F | Min backoff exponent | 3 |
| `MacMaxBe` | 0x57 | Max backoff exponent | 5 |
| `MacMaxFrameRetries` | 0x59 | Max ACK retries | 3 |

Further attributes: `MacAutoRequest` (0x42), `MacMaxFrameTotalWaitTime`
(0x58), `MacResponseWaitTime` (0x5A), `MacDsn` (0x4C), `MacBsn` (0x49),
`MacTransactionPersistenceTime` (0x55, parents) and `MacPromiscuousMode`
(0x51).

#### PHY Attributes (accessed via MAC GET/SET)

| Attribute | ID | Description |
|-----------|-----|-------------|
| `PhyCurrentChannel` | 0x00 | Operating channel (11-26) |
| `PhyChannelsSupported` | 0x01 | Supported channels bitmask |
| `PhyTransmitPower` | 0x02 | TX power in dBm |
| `PhyCcaMode` | 0x03 | Clear Channel Assessment mode |
| `PhyCurrentPage` | 0x04 | Channel page (always 0 for 2.4 GHz) |

### PibValue

`PibValue` is a tagged union for PIB get/set operations:

```rust,ignore
pub enum PibValue {
    Bool(bool),
    U8(u8),
    U16(u16),
    U32(u32),
    I8(i8),
    ShortAddress(ShortAddress),
    PanId(PanId),
    ExtendedAddress(IeeeAddress),
    Payload(PibPayload),           // Variable-length beacon payload (max 52 bytes)
}
```

Convenience accessors (`as_bool()`, `as_u8()`, `as_short_address()`, etc.) are
provided for safe downcasting.

## Parent capability boundary: `ParentMacDriver`

Not every MAC backend can act as a parent. Accepting and serving children
requires the parent-side 802.15.4 operations — on-demand beacon response,
association indication → response with ACK Frame Pending, and child Data
Request events with indirect (frame-pending) delivery. The base `MacDriver`
trait keeps those primitives (`mlme_beacon_response`,
`set_indirect_data_pending`, `mcps_indirect_data`, `mac_command_event`,
`mac_command_event_timeout`) as `Unsupported`/`NoData` defaults so an
**end-device** backend needs to implement only `MacDriver`.

A backend that genuinely overrides those primitives asserts it by implementing
the capability marker trait, which is **sealed**:

```rust,ignore
pub trait ParentMacDriver: MacDriver + sealed::SealedParent {}
```

`ParentMacDriver` is implemented only by backends that can truthfully parent
(the shared `SoftMacCore<P, Parent<..>>` role, used by the router and NCP
images, the STM32WB `Stm32wbMac`, and the host `MockMac`). Because
its supertrait `sealed::SealedParent` can only be named inside `zigbee-mac`, the
trait can be implemented **only by in-tree, reviewed MAC backends** — an
arbitrary downstream crate cannot forge the capability to unlock router
construction. This is an *audited capability assertion*, not a compiler-checked
proof: the type system cannot verify that a backend actually answers Beacon
Requests and delivers indirect data, so sealing is the mechanism that keeps the
claim honest. Adding a new parent backend requires an in-crate
`impl sealed::SealedParent` plus `impl ParentMacDriver`, which is the point at
which the parent behaviour is reviewed.

A backend that only satisfies the `MacDriver` defaults **must not** implement
it. This lets the runtime bound router construction on a genuine parent MAC
rather than on the Cargo `router` feature alone — see
[Coordinator & Router](../advanced/coordinator-router.md#runtime-roles).

### What a parent backend must actually implement

All six primitives below have `Unsupported`/`NoData` defaults. Overriding
**every** one of them with real behaviour is the precondition for
`impl ParentMacDriver`:

| primitive | parent behaviour required |
|---|---|
| `mlme_associate_response` | Retain the response as a bounded indirect transaction, arm ACK Frame Pending for the joiner's EUI-64, transmit only after its extended-address Data Request. |
| `mlme_beacon_response` | Emit an on-demand beacon answering a Beacon Request. |
| `mlme_orphan_response` | Answer an orphan notification with a Coordinator Realignment; transmit nothing when `associated_member == false`. |
| `set_indirect_data_pending` | Maintain a **bounded** per-child source-match set that selects the Frame Pending bit of the ACK sent to that child's Data Request. |
| `mcps_indirect_data` | Transmit one already-dequeued indirect transaction. |
| `mac_command_event` / `..._timeout` | Surface Beacon Request, Association Request, Data Request and Orphan Notification events without losing concurrently received data frames. |

The binding hardware constraint is `set_indirect_data_pending`: IEEE 802.15.4
requires the acknowledgement to leave the antenna within `aTurnaroundTime`
(192 µs) of the received frame, so the Frame Pending decision has to happen on
the ACK path itself — in practice an ISR or a hardware source-match table. No
polling loop can meet it. This, not the Cargo `router` feature, is why most
in-tree backends are end-device only.

### Reporting capability honestly

Until those primitives exist, a backend reports its descriptor through
`MacCapabilities::non_parent(max_payload, tx_power_min, tx_power_max)`, which
forces `coordinator: false` and `router: false`, and answers MLME-START with
`start_requires_parent_capability(&req)`. Both live in `zigbee-mac::primitives`
and are shared by every non-parent backend, so the boundary is stated once.

These flags are load-bearing, not documentation: the runtime arms parent
servicing from `capabilities().router` / `.coordinator`, and `zigbee-bdb`
network formation is gated on `.coordinator`. A backend that claimed
`router: true` while keeping the defaults would arm parent mode over
primitives that can only return `Unsupported`.

A parent-capable backend instead validates the request with
`validate_router_start(&req)` — which accepts only the Zigbee non-beacon shape
(`beacon_order == superframe_order == 15`, `pan_coordinator == false`, channel
11..=26, non-broadcast PAN ID) — and then applies its own radio
configuration. `MacCapabilities::coordinator` remains a *separate* claim that
no in-tree hardware backend makes yet, so PAN-coordinator starts are rejected
with `Unsupported` on every platform.
