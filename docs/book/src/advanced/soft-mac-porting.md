**English** | [Русский](soft-mac-porting.ru.md)

# Porting a Radio Backend to `SoftMacCore`

Every MLME/MCPS procedure lives once, in
[`zigbee_mac::SoftMacCore`](https://github.com/faronov/zigbee-rs/blob/master/zigbee-mac/src/soft_mac.rs):

- active, passive and ED scan;
- association, including direct and indirect responses;
- disassociation;
- polling;
- unslotted CSMA-CA, ACK wait and retries;
- the retained-RX queue;
- for routers, association responses, beacon and orphan responses, and
  indirect Frame Pending.

Frames are built and parsed only by `zigbee_mac::frames`. A backend provides
two things:

- a thin `RadioPhy`, which drives the radio hardware;
- `PlatformServices`, which supplies a monotonic clock, delays and entropy.

```text
zigbee-runtime (MacDriver / ParentMacDriver)
        │
SoftMacCore<P, R = EndDevice, const RX = 4>
        │   scan · association · poll · CSMA-CA · ACK wait · retries · queues
        │
P: RadioPhy + PlatformServices      ← the only per-chip code
```

Production status:

| Backend | Uses `SoftMacCore` | Validation |
|---|---|---|
| BL702 | yes, via `Bl702SoftMac`; router `Bl702RouterMac` = `SoftMacCore<Bl702ParentRadioPhy, Parent<8, 8, 0>, 8>` (hardware auto-ACK, FP from the 32-entry M154 frame-pending table) | SED hardware-tested; `bl702-ed` and `bl702-router` build-, symbol- and host-tested only |
| nRF52840/52833 | yes; sensors via `NrfSoftMac` (task-context ACK); always-on ED via `NrfIsrSoftMac` and router via `NrfRouterMac` = `SoftMacCore<NrfIsrRadioPhy, Parent<8, 8, 0>>` (RADIO-ISR Imm-Ack through TIMER0/PPI/SHORTS, HAL source-match FP, feature `nrf-isr-phy`) | nRF52833 DK: router joined ZHA, interviewed, reported as Router with neighbours/LQI and answered Mgmt_Lqi/Mgmt_Rtg, stable for over 10 minutes; ED and SED joined, were interviewed and resumed after reset (see the nRF platform guide); nRF52840 role images build-, layout- and symbol-checked only |
| PHY6222/PHY6252 | yes, via `Phy6222SoftMac` (ISR Imm-Ack, `type Tx = AckWaitTx`) | hardware-tested on the PB-03F-Kit (PHY6252) with the previous `RadioPhy` API; the `type Tx`/in-place `receive` port is build- and layout-checked only; EVK images build/layout only; `phy6222-ed`/`pb03f-ed` build/layout/symbol only; routers rejected at link (XIP slot) |
| TLSR8258 SED and always-on ED | yes, `TelinkMac` = `SoftMacCore<TelinkRadioPhy, EndDevice>` (`type Tx = FullTx`) | SED (ZHA join, interview, 30 s reporting, reset resume) and always-on ED `examples/telink-tlsr8258-ed` (ZHA join, interview, reset resume) hardware-tested; one unreproduced SED security-persistence panic is open; see the Telink platform guide |
| TLSR8258 router | yes, `TelinkRouterMac` = `SoftMacCore<TelinkRadioPhy, Parent<8, 8, 0>>` | ZHA join, interview (Router, mains), reset resume and >18 min stable with the SVC stack guard intact hardware-tested; listed as a neighbour by other routers; 0 ACK timeouts and 0 channel-access failures; the HAL RX queue (16 slots) dropped frames during join/resume bursts; no child has joined through it yet |
| CC2340R5 | yes, via `Cc2340SoftMac` (PBE CCA + TX + Imm-Ack wait, `type Tx = AckWaitTx`; RX decoded from the FIFO into the retained-RX slot) | build-, layout- and host-tested only; no hardware run since the migration; `cc2340-ed` build/symbol only; router rejected at link (36 KiB SRAM) |
| ESP32-C6/H2 | yes, `EspSoftMac` = `SoftMacCore<EspRadioPhy, EndDevice>` (hardware auto-ACK; raw TX + software Imm-Ack window, `type Tx = AckWaitTx`; retained light sleep through `RadioPhy::sleep`/`wake`); router `EspRouterMac` = `SoftMacCore<EspRadioPhy, Parent<8, 8, 0>>` with Frame Pending set by the hardware auto-ACK | C6: router (ZHA join, interview, neighbours/LQI, >16 min stable), always-on ED (join, interview, reset resume) and SED (join, interview, reporting, reset resume) hardware-tested; no child has joined through the C6 router yet; light-sleep power not measured; H2 build-, layout- and symbol-checked only |
| EFR32MG1 | yes, `Efr32Mac` = `SoftMacCore<Efr32RadioPhy, EndDevice, 3>` (FRC-IRQ software Imm-Ack, `type Tx = AckWaitTx`, in-place `receive`, extended-source fallback poll) | build-, layout-, symbol- and host-tested only; no hardware run since the migration; `efr32mg1-ed` build/layout/symbol only; router rejected at link (flash and SRAM) |
| CC26x2/CC13x2 | yes, `Cc26x2SoftMac`; router `Cc26x2RouterMac` = `SoftMacCore<Cc26x2RadioPhy, Parent<8, 8, 0>, 8>` (RF core auto-ACK, Frame Pending from the RF core source-match tables, `type Tx = FullTx`: CSMA-CA, TX and ACK wait in the RF core) | ZBDongle-P (CC2652P): lab gates, router joined and interviewed by ZHA, resume after reset, unicast auto-ACK verified; children pending; CC2652P7 build/layout only |
| EFR32MG22/MG21 | yes, `Efr32s2SoftMac` = `SoftMacCore<Efr32s2RadioPhy>` (HAL software Imm-Ack while the receive window is polled, single-attempt CCA + TX + ACK wait, `type Tx = AckWaitTx`; in-place `receive`; extended-source fallback poll; radio resume after EM2 through `RadioPhy::wake`) | MG22 (BRD4183A): ZHA join, interview, reporting, journal resume and EM2 polling hardware-tested; MG21 on the ZBT-1: ZHA join, interview, Identify and journal resume lab-tested as an always-on End Device; BRD4181A image build-only |
| ESP-IDF (`esp-idf-radio`) | yes, `IdfSoftMac`; parent `IdfParentMac` = `SoftMacCore<IdfRadioPhy, Parent<8, 8, 0>>` (ESP-IDF driver: CCA + TX + hardware ACK wait, `type Tx = AckWaitTx`; hardware auto-ACK with Frame Pending from the driver's source-match table) | host-tested only (fake ESP-IDF C API); target `cargo check`/clippy and an IRAM placement check in CI |

Every production backend except the STM32WB (ST's MAC on CPU2,
`Stm32wbMac`) now runs on the core. The TLSR8258 router was the
first shipped image on the core's parent role. Its `PENDING` capacity is 0:
the HAL's ISR ACK path owns the Frame Pending source-match table, which the
core arms through `RadioPhy::set_ack_frame_pending` because
`hardware_auto_ack` is set.

## What the PHY must implement

`RadioPhy` (`zigbee-mac/src/phy.rs`) has these required items:

| item | contract |
|---|---|
| `type Tx` | The transmit offload level: `SoftwareTx`, `AckWaitTx` or `FullTx` (see below). |
| `capabilities()` | Reports `hardware_auto_ack`, `hardware_address_filter` and the TX power range. |
| `try_transmit(frame)` | One CCA, then transmit. The PHY appends the FCS. A busy CCA returns `PhyError::ChannelBusy`. Never retry inside the PHY. |
| `send_ack(seq, fp)` | Immediate ACK, used only as a fallback when `hardware_auto_ack == false`. |
| `receive(timeout_us, frame)` | Write one FCS-valid frame, without its FCS, into `frame` and return `Ok(true)`, or return `Ok(false)` on timeout. Dropping the future must leave the radio usable. |
| `set_channel`, `set_tx_power`, `energy_detect` | Synchronous configuration. ED uses the 0–255 IEEE scale. |
| `set_address_filter(Option<…>)` | `None` means promiscuous mode, used during a scan. |

`PlatformServices` adds:

- `monotonic_micros()`;
- `delay_micros()`, which must be a real timer and never a busy loop that
  never yields;
- `fill_random()`;
- through `zigbee_crypto::ForwardAesProvider`, the AES backend.

`receive` gets the retained-RX queue's free slot as `frame: &mut PhyRxFrame`.
Fill it in place: `frame.set(bytes, lqi)` copies a frame (and leaves `frame`
unchanged when it is too long); a driver that reads its RX FIFO directly can
write `frame.buffer_mut()` and then call `frame.set_len(len, lqi)`. Don't
build a `PhyRxFrame` on the stack and return it: before this API, every
received frame was moved through the PHY future, `listen` and `accept`, and
these 127-byte copies made `listen` the largest MAC stack frame on every
target (736 B on nRF, 976 B on BL702, 1,480 B on CC2340). `PhyRxFrame` is
`Copy`, so a PHY that parks frames can still hand them over with
`*frame = parked`. Lab binaries that call a driver outside the core can start
from `PhyRxFrame::EMPTY`.

Construct the MAC with one of these:

```rust,ignore
let mac: SoftMacCore<MyPhy> = SoftMacCore::new(phy, MacPib::new(eui64, dsn, bsn))?;
// Explicit role and retained-RX depth:
let mac = SoftMacCore::<MyPhy, EndDevice, 8>::new_custom(phy, pib)?;
let router = SoftMacCore::<MyPhy, Parent<8, 8, 8>, 8>::new_custom(phy, pib)?;
```

`RX`, the slots for received frames, must be 2..=255 (a compile-time assertion):
one stays free to receive into, the others retain frames.
Each slot costs 127 B in the MAC struct.

Keep the constructor `#[inline(never)]` if the composition root stores the
MAC in an Embassy task future (see `NrfRadioPhy::into_soft_mac`). Otherwise
the main task's stack frame grows by the size of the core.
Even then, the constructor's `Result`, the unwrapped MAC and the
`ZigbeeDevice` builder are temporaries in the async `main` poll frame, which
stays live under every later call. The PHY62x2 composition roots build the
MAC and the device in a non-inlined `build_device` function that returns the
`ZigbeeDevice`; this saved 1,008 B of `stack` per image. Prefer
`DeviceBuilder::build_into(slot)` inside that function: `build()` returns the
device by value through a device-sized assembly frame (24 KB on nRF52840).
The slot can be a `StaticCell` (ESP32) or a `MaybeUninit` local of the task
future (nRF52, BL702), which adds no static RAM when the future already holds
the device. The same applies to a large product profile (BL702's OTA
profile): build it in a non-inlined helper into a future-local slot.

## Optional capabilities

Every option is the `Tx` marker type, an associated constant or a provided
method with a default. None of them uses runtime flags or `dyn`. Only the
selected transmit path is compiled, and the futures have exactly the size
that path needs.

| `type Tx =` | the PHY implements | the core keeps |
|---|---|---|
| `zigbee_mac::SoftwareTx` | `try_transmit` (one CCA + TX) and `send_ack` | CSMA-CA, ACK wait, retries |
| `zigbee_mac::AckWaitTx` | `try_transmit_acknowledged(frame)`: one CCA + TX + Imm-Ack wait in the ISR or radio core. Returns `Ok(Some(ack))`, `Ok(None)` when no ACK arrived, or `ChannelBusy`. Used by EFR32, PHY62x2, CC2340 (PBE) and ESP32-C6/H2 (CCA + TX by the radio plus a software ACK window: esp-radio 0.17 has no retry engine). | CSMA-CA backoffs, retries |
| `zigbee_mac::FullTx` | `transmit_offloaded(frame, ack_requested, TxParams)`: the complete CSMA-CA, ACK wait and retry sequence. `TxParams` carries `macMaxCSMABackoffs`, `macMinBE`, `macMaxBE` and `macMaxFrameRetries`. Used by TLSR8258. | nothing |

The unused methods keep their `Unsupported` defaults.

| item | default | use it when |
|---|---|---|
| `const POLL_RESPONSE_WAIT_US` | 30 ms | How long to wait for indirect data after an ACK with FP=1. nRF uses 1.5 s, the value proven on hardware with the legacy MAC. |
| `fn poll_response_wait_us(&self)` | `POLL_RESPONSE_WAIT_US` | Runtime override of the data-poll window only (association keeps the constant). `EspRadioPhy::with_poll_response_wait_us` sets it from product configuration; the H2 thermometer uses 32 ms (`poll_response_wait_ms`, 802.15.4 macMaxFrameTotalWaitTime = 1986 symbols = 31.8 ms) instead of the ESP backend's 250 ms. |
| `const POLL_EXTENDED_FALLBACK` | `false` | Retry an empty short-source poll once with the EUI-64. EmberZNet parents queue a Rejoin Response or Transport-Key by EUI-64. Only join and rejoin polls (`mlme_poll`, `mlme_poll_timeout`) do this; the joined device's steady-state poll (`mlme_poll_joined`) sends one short-source Data Request. |
| `const DEFAULT_TX_POWER_DBM` | `0` | The `phyTransmitPower` that a default-PIB MLME-RESET restores. CC2340 uses its 5 dBm product default, ESP32-C6/H2 the 10 dBm esp-radio default. Otherwise NWK's cold-start reset drops the radio to 0 dBm. |
| `set_ack_frame_pending(src, on)` / `clear_ack_frame_pending()` | `Unsupported` / no-op | A parent with `hardware_auto_ack` must arm FP in the hardware or ISR source-match table. |
| `const POLL_ACK_REPORT` | `PollAckReport::Unknown` | How exactly a `hardware_auto_ack` parent's `PhyRxFrame::acked_without_frame_pending` marks report each poll's ACK decision to the host (`MlmeDataRequestIndication::ack_frame_pending`, ZRHP `EVT_CHILD_POLL`): `Exact` (marked FP = 0, unmarked FP = 1, a poll whose decision was lost is dropped), `MarkedClear` (only a mark is a value) or `Unknown`. A mark that can be wrong, even in a race, means `Unknown`. The marks drive the NWK hold whatever the level; the software ACK path always knows its decision. Per parent: the table below. |
| `sleep()` / `wake()` | `Ok(())` | Radio power-down between polls. `SoftMacCore::wake` re-applies channel, power and filter. |
| `take_received(frame)` | `false` | Hands over a received frame the PHY still holds, without waiting. Needed by a PHY that acknowledges by itself and can hear a frame outside `receive`: the sender will not repeat it. The core empties the PHY with it when a transmission begins, before and after each attempt and before `sleep`. A PHY with a single receive buffer (PHY62x2, EFR32MG1) acknowledges a frame only while that buffer is free, and after `false` nothing until the next operation. A sleepy end device then keeps only what was acknowledged and drops broadcasts. |
| `queues_received()` | `false` | The frames of `take_received` wait in a queue that outlasts every operation (ESP32). The core leaves them there while pending RX is full of acknowledged ones, and on an always-on device until a scan begins, which takes only beacons out of that queue. |
| `set_rx_on_when_idle(on)` | no-op | The radio keeps its receiver (or receive IRQ path) armed between operations. Called on `macRxOnWhenIdle` changes and on full reconfiguration after wake. Telink uses it to switch its IRQ-driven RX/ACK path. |

The core selects the transmit path through the sealed `TxOffload` trait
implemented by the three marker types. Do not write
`if P::CONST { a.await } else { b.await }` in the core: coroutine layout is
computed before monomorphisation, so both await states, and the code for
both paths, would stay in every future of every image.

*API change:* `type Tx` replaces the former `const TX_OFFLOAD: TxOffload`
enum (`None` / `AckWait` / `Full` become `SoftwareTx` / `AckWaitTx` /
`FullTx`). It is a required item because stable Rust has no associated-type
defaults; existing PHYs add one line, e.g. `type Tx = zigbee_mac::SoftwareTx;`.

### ACK generation

The 192 µs turnaround cannot be met from task context on several chips; PHY62x2
measured 260–450 µs. A chip that can acknowledge in hardware or in an ISR
must do it there and report `hardware_auto_ack = true`. The core then never
calls `send_ack`, and a parent arms Frame Pending through
`set_ack_frame_pending`.

The task-context `send_ack` exists only for radios without any such path.
The nRF sensor image (`NrfSoftMac`) still uses it. The nRF router and always-on
ED use `NrfIsrRadioPhy` instead: RADIO END is captured into TIMER0, and the
DISABLED ISR classifies the frame and arms a TIMER0 compare that triggers TXEN
through PPI, 129 µs after END (Nordic's `nrf_802154` budget: 192 µs minus
40 µs ramp-up minus 23 µs END latency). An ISR that runs too late abandons the
ACK and counts it in `acks_late`.

A busy `send_ack` is not fatal. The originator simply retransmits.

### Received-frame rules

Every receive window (ACK wait, poll response, association response,
post-association capture, data indication, command events, beacon
collection) is the one `SoftMacCore::listen` loop. Each received frame is
classified synchronously by `accept` the moment it is received:

- During a scan only beacons are used; nothing is retained or acknowledged.
- An Imm-Ack ends the window only when it matches the awaited sequence.
- A data frame or MAC command addressed exactly to us with the ACK-request
  bit gets one software ACK, in every window, unless the PHY reports
  `hardware_auto_ack`. Frames taken later from the retained-RX queue are
  never acknowledged again.
- Retained: data frames to an accepted destination (pending RX), MAC
  commands on a parent (command queue), and Association Responses addressed
  to us. Malformed frames, frames for other destinations, beacons outside a
  scan and MAC commands on an end device are dropped.
- A poll returns frames in the order they were heard, the parent's answer
  behind older traffic: the NWK refuses a frame counter below the last one of
  the same sender. Only the parent's first unicast after an association (the
  Transport-Key) is put at the front of pending RX.
- Only a retained frame of the parent to this device spares a poll its Data
  Request. Other retained traffic is returned once the parent has acknowledged
  one, so it never counts as a sign of the parent.
- Frames are received straight into pending RX. One of its `RX` slots always
  stays free for that, so a receive that brings nothing costs no retained
  frame. A full pending RX makes room for a frame to
  retain: the oldest one without an ACK request leaves first, because an
  acknowledged frame does not come again. When all were acknowledged, a radio
  with a queue of its own (`queues_received`, ESP32) keeps the rest there and
  stays awake; with other radios (PHY62x2 after four frames, EFR32MG1 after
  two) the oldest frame is lost. That limit is
  accepted: a sleepy device meets it only when it does not fetch its frames.
  Taking a retained Association Response leaves the other frames in order.
- One window handles at most 256 frames, so a PHY whose clock stalls cannot
  keep the MAC spinning.

No future or stack frame holds a received frame by value; only the software
ACK (sequence and Frame Pending bit) survives the `send_ack` await. Keep it
that way when changing the core: a `PhyRxFrame` (127 B) moved into a nested
future is duplicated in every enclosing future, i.e. on every NWK/APS/ZDO
caller's stack. For the same reason, MAC procedures that take a request or
frame by value, the `TxOffload` hooks and `csma` are written as
`fn … -> impl Future { async move { … } }` rather than `async fn` (an
`async fn` stores its arguments twice). `SoftwareTx` is the exception: its
`async fn` form inlines better into the nRF main task.

## Router / parent role

`SoftMacCore<P, Parent<EVENTS, ASSOC, PENDING>, RX>` implements
`ParentMacDriver`:

| primitive | behaviour |
|---|---|
| `mlme_start` | Uses the shared `validate_router_start`; only non-beacon router starts are accepted. Sets channel, PAN ID and `macRxOnWhenIdle`. |
| `mlme_associate_response` | Indirect transaction keyed by the child's EUI-64, kept for `macTransactionPersistenceTime`. It is delivered, acknowledged, when the child sends an extended-source Data Request. A failed attempt stays queued until it expires. |
| `mac_command_event[_timeout]` | Beacon Request, Association Request, Data Request and Orphan Notification, parsed strictly by `frames::parse_parent_command`. Also reports `AssociationResponseDelivery` (`Ok`, a failure, or `TransactionExpired`). Data frames heard meanwhile are retained for `mcps_data_indication`. |
| `set_indirect_data_pending` | With `hardware_auto_ack`, sets the hardware table; otherwise sets a software table of `PENDING` entries that feeds the `send_ack` FP bit. |
| `mlme_beacon_response` / `mlme_orphan_response` / `mcps_indirect_data` | Built with the shared builders. |

The parent code lives in `soft_mac/parent.rs` and is reachable only through
`Parent`. `EndDevice` is a zero-sized type, and every shared receive path
tests the constant `R::PARENT`. A Sleepy End Device image therefore contains
no parent parser, queues or frame-pending code. CI greps for router and parent
symbols in sensor images.

### Frame Pending: choose one owner

A polling child learns from the Frame Pending (FP) bit of the Imm-Ack to its
Data Request whether to keep its receiver on. Exactly one component may decide
that bit:

| ACK path | `hardware_auto_ack` | FP source | `PENDING` |
|---|---|---|---|
| Hardware or ISR auto-ACK (CC26x2 RF core, TLSR8258, BL702 router, nRF52 `NrfIsrRadioPhy`, EFR32 Series 2 routers with `isr-ack`) | `true` | HAL source-match table, armed through `RadioPhy::set_ack_frame_pending` | `0` |
| Radio auto-ACK, FP decided in the RX_DONE interrupt (ESP32-C6/H2) | `true` | `zigbee_mac::ack_pending` table, consulted by the esp-radio `ieee802154-ack-pending` hook before the ACK goes out, armed through `RadioPhy::set_ack_frame_pending` | `0` |
| ESP-IDF driver auto-ACK (`esp-idf-radio`) | `true` | ESP-IDF's source-match table (`AUTO_PENDING_ENABLE`), mirrored from a `zigbee_mac::ack_pending` table through `RadioPhy::set_ack_frame_pending` | `0` |
| Task-context software ACK | `false` | core `PENDING` table; the core passes FP to `send_ack` | ≥ the child count |

Never let both decide. In the task-context design, the HAL must not
acknowledge on its own, so its ACK filter stays empty. Otherwise the HAL's
ACK, with FP clear, races the core's ACK.

Prefer the HAL/ISR design. A task-context ACK is only on time while the core
is idle in `receive`: during software AES-CCM*, logging or NWK delays the
next frame ages past the 864 µs macAckWaitDuration, and the PHY must drop it
unacknowledged so the sender retries. The first EFR32 Series 2 router used
this design and dropped 123 of 281 acknowledgeable frames with one polling
child in 16 minutes. Its replacement, the `FRC` RX-done interrupt in
`efr32s2-hal/src/radio/isr_ack.rs`, is a portable pattern for radios
without a hardware ACK engine:

- the interrupt reads only the MHR, filters PAN ID and destination, and
  starts a precomputed ACK at once;
- FP = 1 only for a MAC Data Request whose source is in the table; data
  frames are ACKed with FP = 0;
- a Data Request ACKed with FP = 0 is queued with that fact and delivered
  as `PhyRxFrame::acked_without_frame_pending`: the child stopped
  listening, so the stack does not answer that poll with a frame it queued
  after the ACK. Keep the decision with the frame (a record flag, or a
  reception-order log such as `ack_pending::PollAckLog` when the interrupt
  cannot mark the frame), never in a per-child table, which fills up with
  sleepy children that never get data. Which parent PHYs report it is
  listed below;
- it drops frames it could not ACK in time, plus ACKs and foreign frames,
  and copies the frames it keeps into a software queue, so the hardware RX
  buffer is empty after every interrupt, even while the task is blocked in
  NWK delays;
- task-side radio operations mask the interrupt, and `receive` pops only
  from that queue, so the ACK decision always comes before delivery.

#### Which parent PHYs report the per-poll FP = 0 decision

A parent PHY whose hardware or interrupt ACKs polls must report, with each
dequeued Data Request, whether that ACK carried FP = 0. Without it a frame
queued between the ACK and the dequeue is sent to a child that already
turned its receiver off: its radio may even acknowledge it, so the NWK
counts it delivered while the child's stack drops it. Software-ACK parents
need nothing: the core records the FP bit it passes to `send_ack`. Every
record below is the decision written into the ACK, kept with the frame
(even when that ACK was then abandoned as late, as on the software path);
nothing is kept per child.

| Parent PHY | Source of truth | Where the decision travels | Residual race | `POLL_ACK_REPORT` | Validation |
|---|---|---|---|---|---|
| EFR32 Series 2 (`efr32s2-hal` `isr-ack`) | FP bit the FRC interrupt writes into its ACK | bit 7 of the RX queue record's length byte | none | `Exact` | host-tested; the stale-poll fix is HIL-proven on a Dongle Max (#23) |
| ESP32-C6/H2/C5 (`esp-parent`) | FP returned by the RX_DONE `ack_pending` hook | `ack_pending::PollAckLog` (source, sequence, FP) in reception order, taken when the poll is dequeued | none: a poll whose entry was overwritten, or whose retransmission was acknowledged the other way (the first copy may have been dropped), is dropped like a poll the receive queue dropped; so is one whose ACK had begun before the interrupt ran (start-of-frame delimiter already sent: `RawReceived::ack_pending_unknown`). The 160 µs of its preamble are not detected | `Exact` | host-tested |
| CC26x2/CC13x2 (`cc26x2`) | the RF core's appended source-match index (`rxConfig.bAppendSrcInd`): auto-pend sets FP from the same match, and the HAL keeps every enabled entry pending | `cc26x2_hal::rf::RxInfo::source_matched` → `PhyRxFrame` | none: the RF core's own per-frame result | `Exact` | host-tested, build-checked; not hardware-tested |
| nRF52833/nRF52840 `NrfIsrRadioPhy` (`nrf-isr-phy`) | FP the RADIO handler writes into the ACK DMA image (`nrf_ack::classify`) | bit 7 (reserved) of the slot's PHR byte (`nrf_ack::committed_phr`) | none: the decision and the slot commit share one critical section | `Exact` | host-tested, build-checked; not hardware-tested |
| ESP-IDF (`esp-idf-radio`) | `esp_ieee802154_frame_info_t::pending`, the FP the driver's RX_DONE interrupt configured for this frame's auto-ACK (the callback clears it after copying, so a later unacknowledged frame in that driver buffer reads 0) | the ring slot → `PhyRxFrame` | ESP-IDF v6.1.1 delivers a frame whose ACK it abandoned (TX-ACK timeout, coexistence break, `stop_tx_ack` under ED/sleep/receive) with the same `pending`, and no callback tells it apart: a mark can claim an ACK that was not sent | `Unknown` | host-tested; the configured FP lab-tested on an ESP32-S31, the bit on air not captured |
| TLSR8258 (`tlsr8258-hal` RX-completion ACK) | FP the `.ram_code` ACK path matched (`poll_ack_parsed`); recorded once the parent MAC calls `Radio::record_poll_acks`, so end-device images compile it out | bit 7 of `ReceivedFrame`'s length byte | none. Polls the ACK path cannot match (no PAN ID compression) always get FP = 0 and are not marked, so arming could never release them | `MarkedClear`: an unmarked poll may be such a poll, or one the path declined to acknowledge | host-tested, build- and stack-gate-checked; not hardware-tested |
| BL702 router (`Bl702ParentRadioPhy`) | derived: the M154 reports no per-frame FP, so the interrupt evaluates the mirror of the M154 table when it copies the poll; `set_ack_frame_pending` first queues the frames completed under the old table | the ring's `PhyRxFrame` | a poll whose reception straddles a table update that arms its source can be reported FP = 1 although the M154 sent FP = 0, and is served at once (the earlier behaviour); the reverse only delays a frame by one poll | `Unknown`: the race can mark either way | host-tested, build- and stack-gate-checked; the parent path has not run on hardware |
| EFR32 Series 1, PHY6222, CC2340 | no Frame Pending table: every Imm-Ack has FP = 0 | — | — | `Unknown` (never marked) | `set_ack_frame_pending` returns `Unsupported`, so arming indirect data and Association Responses fails explicitly: these parents cannot serve sleepy children. Their router builds are size probes that do not fit the part |

### Role template (one example crate per board)

EFR32 Series 2 (`examples/ha-connect-zbt1`, `examples/efr32mg2{1,2}-sensor`)
is the reference layout for giving a board all three node roles:

```text
examples/<board>/        one crate, one bin per role
  Cargo.toml             features ed | sed | router (mutually exclusive,
                         compile_error! otherwise); default = the board's
                         original role; [[bin]] required-features per role
  src/platform.rs        shared startup: clocks, radio, PHY, LEDs, button, log
  src/main.rs | ed.rs    AlwaysOnEndDeviceApp (router-app), end-device MAC
  src/sed.rs | main.rs   sensor-sed-app lifecycle, EM2 between polls
  src/router.rs          ParentRouterApp (router-app/router), parent MAC
products/<board>/        identity, policy, flash layout, journals per role
  src/lib.rs             manufacturer/model, role-specific modules behind
                         features
  src/journal.rs         security-counter journal with a role tag
  src/router.rs          durable child and APS tables (router only)
  link/memory.x          app | router tables | security journal partitions
```

TLSR8258 keeps one crate per role (`examples/telink-tlsr8258-{sensor,ed,router}`)
instead of one crate with role bins. Its build script, post-link layout gates,
LOW32K retention features and CI cache are keyed on the crate and bin name.
The product crate (`products/tlsr8258-tb04`) still owns the identity, role
tags and partitions, through the `sensor`, `end-device` and `router` features.

Rules that make the template safe to copy:

- **MAC type per role.** The end-device bins use the end-device MAC type,
  for example `SoftMacCore<Phy, EndDevice>`. The router bin uses the
  parent-role alias, for example `Efr32s2RouterMac = SoftMacCore<Phy,
  Parent<8, 8, 0>>` (PENDING = 0 because the HAL owns Frame Pending). Only the router enables `zigbee-runtime/router` and
  `router-app/router`.
  `tools/check-role-symbols.sh leaf|parent` checks every linked image in CI.
- **Role tag in the security journal.** Each new role image writes its own
  tag: ROUTER `0x5201`, END_DEVICE `0x5202`, SED `0x5203`. The board's
  original image (the EFR32MG2x sensor SED, the ZBT-1 always-on ED) writes
  none, so its journal records are unchanged. When the role changes
  across a reflash, the image keeps the frame-counter limits, clears the
  commissioned network state and joins again, so it never reuses a counter.
  A tagged image treats an untagged (legacy) record as a foreign role. A
  legacy image selects no tag: it resumes whatever state it finds and
  rewrites the previous tag. Leave the network before switching back to a
  legacy image.
- **Flash layout.** The product linker script owns the partitions. The child
  and APS tables go between the application and the security journal. They
  are sector-size generic, from `FlashPartition` and the
  `zigbee_runtime::{child_journal, aps_journal}` journals. The partitions are
  reserved in every role's linker script, so changing role never moves the
  security journal.
- **RAM.** A router holds `ZigbeeDevice<_, Router>` (about 19.8 KB on Cortex-M
  with the default tables) plus the main-task future. Put a linker `ASSERT`
  on the stack floor. If the router does not fit, CI asserts that the link
  fails; do not quietly shrink the tables. EFR32MG22 (32 KiB) is the example
  of an image that does not fit.
- **Identity-only profiles.** A board without sensors (e.g. a USB stick) uses
  the identity-only profiles of `sensor-sed-app`/`router-app`: Basic and
  Identify. Add measured clusters only when the board has the hardware.
- **Baselines.** Add one `tools/mac-footprint.py` IMAGES row per role bin.
  Each new image gets its own baseline row. Existing images must not grow.

## Measuring the footprint

`tools/mac-footprint.py` builds every CI production image with CI's
toolchains and flags, then measures the ELF:

```bash
# all images, or a regex subset
python3 tools/mac-footprint.py build --keep-going --out target/mac-footprint/new efr32mg1
python3 tools/mac-footprint.py report --out target/mac-footprint/new --json new.json
python3 tools/mac-footprint.py compare tools/mac-footprint-baseline.json new.json
```

Before changing a backend, build its images at the parent commit. The
committed baseline (see [Firmware Size](./firmware-size.md#mac-unification-footprint-baseline))
also works, but drifts as unrelated work lands.

`compare` exits non-zero if any of these grew:

- `flash`, `data`, `bss` or `pool`;
- `stack`, the static worst case;
- `mac_chain`, the deepest call chain executing MAC code.

`text`, `mac_code`, `mac_stack` and `mac_frame` are diagnostic only.
`mac_stack` and `mac_frame` move whenever the inliner shifts a wrapper
between the runtime and the MAC.

To find growth:

- `report -v` lists the deepest chains;
- `cargo rustc --release -- -Zprint-type-sizes` shows future sizes;
- `nm --size-sort` diffs show which symbols grew.

## Acceptance criteria for a migrated backend

1. The backend contains no MLME/MCPS logic and no copies of `frames.rs`
   helpers. It contains only `RadioPhy`, `PlatformServices`, hardware
   bring-up and any chip-specific ISR ACK path.
2. Every image of the platform meets `compare` against the parent commit.
   No flash, `.data`, `.bss`, task-pool, `stack` or `mac_chain` growth is
   allowed. Report exact deltas. Approved exception: the PHY62x2 images
   may grow in `flash` only (approved at about +6.2–6.5 KB; +3.2–3.4 KB
   on the slimmed core); their `data`, `bss`, `pool`, `stack` and
   `mac_chain` must still not grow against the legacy MAC (see
   [Firmware size](firmware-size.md#mac-unification-footprint-baseline)).
   The same `flash`-only exception was approved for `efr32mg1-sensor`
   (about +2.3 KB) in exchange for lower `stack`, `bss`, `pool` and
   `mac_chain`.
3. The tight budgets stay intact: EFR32MG1 has a 336 B margin (16,720 B,
   after its `SoftMacCore` port; 16 B before) above its 16 KiB stack gate, and the TLSR8258 retained SVC stack has 256 B above its
   8 KiB gate. Run the platform's layout checker.
4. Add host tests with a mock PHY for any new capability the backend
   relies on (see the `soft_mac.rs` tests for the `TestPhy` pattern).
5. Pass `cargo fmt --check`, workspace clippy and tests, and build the
   example with `--locked`.
6. Hardware: commissioning, interview, reporting, rejoin and polling on the
   real board, with ACK timing confirmed by an independent sniffer for any
   new ACK path. Until that has run, report the backend as build-validated
   only.

## Known gaps in the shared core

- **Orphan scan.** `MlmeScanRequest { scan_type: Orphan }` returns
  `Unsupported` on end devices. The builders and parsers exist in
  `frames.rs`.
- **ED scan on nRF.** `NrfRadioPhy::energy_detect` returns `Unsupported`,
  as the legacy `NrfMac` did, because embassy-nrf exposes no ED primitive.
- **Hard-bounded poll.** `mlme_poll_timeout` (`SoftMacCore::poll_within`)
  checks the deadline after each Data Request and cuts the poll-response
  window at it (`poll_response_wait_us().min(remaining)`). A frame that
  arrives later is not consumed: it stays in pending RX or with the radio
  for the next receive, because a radio that acknowledges in hardware or in
  its ISR has already acknowledged it. The Data Request transmit itself
  (CSMA-CA, ACK wait, retries) is not cancelled, so a poll can overrun the
  deadline by at most one bounded transmit. EFR32MG1 relies on this
  (its legacy timer-cancelled poll is gone): a late frame its FRC IRQ has
  already acknowledged stays in the driver's RX buffer until the core takes it
  (`receive` or `take_received`). The TLSR8258 PHY's operations are bounded busy-waits.
- **Per-backend diagnostics counters.** EFR32 Series 2 only logs the last
  hardware error with the RAC state and synth diagnostics
  (`Efr32s2RadioPhy`); EFR32MG1
  keeps only the driver's FRC-IRQ software-ACK counters
  (`Efr32RadioPhy::software_ack_snapshot`); the core
  exposes only `dropped_command_events()`. The TLSR8258 images keep the HAL's
  `tlsr8258_hal::radio::rx_diagnostics()`; the router also reports
  `dropped_command_events()` as its command-queue overflow. The other ACK and
  queue counters of the removed hand-written router MAC stay 0 in the
  router's retained `JoinMetrics`, whose layout is unchanged.
- **Hardware security offload** is not modelled. Every backend uses software
  CCM* over the AES provider.
