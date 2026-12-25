**English** | [Русский](README.ru.md)

# ncp-coordinator-app

Platform-independent ZRHP v1 network co-processor
([spec](../../docs/book/src/advanced/host-protocol.md)): the zigbee-rs
coordinator and Trust Center (`router_app::TrustCenterCoordinatorApp`) behind
the shared `zigbee-zrhp` link and message codecs, its composition (`setup`)
and its loop (`serve`). The product supplies the radio, the NV stores, the
transport (`HostTransport`), the identity (`NcpIdentity`) and the platform
services (`NcpPlatform`); this crate has no board, product or vendor
dependency.

| Layer | Crate |
|---|---|
| Composition root (ESP32-H2/C6, and ESP32-S31 from the same source) | `examples/esp32-ncp` (`examples/esp32s31-ncp`) |
| Product: layout, NV stores, transport policy | `products/esp32-zigbee-ncp` |
| Board (Thread BR, H2 side) | `boards/esp-thread-br-h2` |
| Transports (USJ, UART + UHCI DMA) | `esp-serial-stream` |
| Composition root (nRF52840 DK, GTW360 gateway, PCA10059, MDK dongle, ProMicro) | `examples/nrf52840-ncp` (product `products/nrf52840-ncp`) |
| Composition root (EFR32MG24: RF-BM-MG24B1, Dongle-M, BRD4187A on a WSTK) | `examples/efr32mg24-ncp` (product `products/efr32mg24`, Gecko/GBL update path) |
| Composition root (CC2652P7; build-only) | `examples/cc26x2-ncp` |
| NCP dispatch, ports, composition, loop | this crate |
| Lab host harness | `tools/zrhp-host` |

## Composing an NCP on a platform

Every NCP image composes the same stack and runs the same loop; only the
peripherals, the stores and the platform behaviour differ. The composition
root (`main.rs`) keeps platform startup, resource construction and the
event loop's hooks; the rest is here.

**Composition** (`setup`, host-tested in `tests/setup.rs`):

* `CoordinatorParts` — what the product supplies, each in its own boot
  step: `mac()` (the radio as a parent MAC, hardware AES and any IEEE
  override applied, with its active IEEE; does not return if the radio
  cannot start), `open_security(slot)` (the security journal under the
  product's opening policy, into its slot; on `Err` the slot counts as
  empty), `check_security` (an optional product guard after the identity
  guard, e.g. a role tag), `open_stores()` (child, Trust Center, APS-table
  and GP journals). The associated types name the MAC and the stores (they
  own their data, `'static`); `Error` is the NV policy's failure.
* `CoordinatorSlots<'a, P>` — `&mut MaybeUninit<_>` storage for the
  profile, the device, the security journal, the app, the GP store and the
  port. The caller owns and places every slot (a `StaticCell` in internal
  RAM on the images, a `#[link_section]` static in external RAM where the
  tables should live there); the library has no statics, no allocation, and
  constructs every large object in place.
* `compose(slots, &mut parts, &CoordinatorConfig, clock_ms)` — composes for
  the life of the firmware: builds the coordinator device (always on,
  mains, all 2.4 GHz channels, the Combined Interface endpoint
  `NcpProfile`), guards the security journal against another EUI-64
  (`reset_security_state_if_identity_changed`, then `check_security`),
  builds the `TrustCenterCoordinatorApp` with durable children, APS tables
  and the GP combo's store, and returns the `TcPort` (`PortOf<'a, P>`) in
  its slot. The stack is composed but not started: the host starts it
  (`NWK_INIT`/`NWK_FORM`). Each step is a separate non-inlined frame (the
  images' stack gates bound the chain `boot`). Errors are `ComposeError`
  (product NV policy, unusable IEEE, security guard, app); what a failed
  composition had built is dropped again, in reverse order.
* `compose_scoped(&mut slots, &mut parts, &config, clock_ms, session)` —
  composes for one session: runs the async closure `session` with the
  port, then tears down in reverse construction order (port, app with its
  child/TC/APS stores, GP store, security journal, device with its MAC and
  PHY, profile) and clears the host indication queue, also when the
  returned future is dropped early. The slots are then empty and can be
  composed again. As with `std::thread::scope`, the port's lifetime is
  chosen by `compose_scoped` and cannot leave the closure, so no reference
  into the slots survives the teardown (leaking the future with
  `mem::forget` only leaks the objects).
* `new_ncp(slot, identity, cookie, now_us)` — the `Ncp` dispatcher in place,
  its own boot frame; a new session builds a new one in the same slot (it
  holds no resources). `NcpIdentity::coordinator(fw, chip, board, product)`
  fills the stack capacities of this build; set the rest with struct update
  syntax.

**Loop** (`serve`):

* `NcpClock` — static `now_us()`/`now_ms()` (direct calls, so the stack
  gates see them).
* `NcpLoop::new(ncp, host, port, platform, &log)` and `run(&mut hooks)` or
  `pass(&mut hooks)` (one pass, for a caller that interleaves other work):
  service the host link, run queued stack operations with the link
  serviced after each, report dropped indications, then step the stack when
  it runs or idle until the next link deadline (at most 1 ms) when it does
  not. `run` returns when a hook stops it.
* Idle cost (issue #115). A stack step is one receive window followed by
  the stack's maintenance. Two things keep an idle coordinator cheap:
  * **Idle maintenance** (`router_app` `idle-maintenance`,
    `RouterPolicy::idle_maintenance_ms`, 250 ms on the NCP products): while
    nothing is received, no MAC parent command is serviced, no host message
    arrived since the last maintenance and the stack holds no timed work
    (`ZigbeeDevice::has_timed_work`: APS ACK waits, fragments, relays and
    broadcast retries, route discoveries, frames queued for children, staged
    child and Trust Center transactions, pending responses), a step only
    receives; the runtime tick (table aging, timers, security upkeep),
    persistence checks, child and Trust Center services and the port's
    follow-up (device events, ACK latching, journal pre-erase) run once per
    interval, after the window of the step that finds them due. A received
    frame, a parent command or a host message to the Zigbee, Tables or Bulk
    endpoint (`Ncp::take_host_activity`, a queued operation) runs them at
    once, and after every window while timed work remains. Steps with work
    keep the policy's `max_receive_slice_us` (2 ms on the NCP products).
    Every step reads the live state, not only the last step's verdict: the
    stack's timed work, the Trust Center's readiness (initialized, no
    durability barrier or timed work left) and the runtime tick's next
    whole second, so second-granular timers (permit joining, the
    Parent_annce window, aging) are aged on time; the Trust Center
    coordinator also ends idle windows at the Trust Center's next aging
    second while one of its deadlines runs (key exchange, network-key
    delivery, install key), and ages them before it handles a request. With the host link due
    now (`limit_next_wait(Some(0))`) a step still drains the radio and
    services MAC parent commands without blocking. Stack settings over the
    System endpoint (`SYS_SET_CONFIG` `concentrator`,
    `tc_require_key_exchange`) are host activity too.
  * **Host wake-up** (`host_wake`, zigbee-runtime `host-wake`): a transport
    that signals received bytes (an in-process pipe's bell, a receive
    interrupt) calls `host_wake::signal()` and its hooks set
    `NcpHooks::HOST_WAKE`. The idle data-indication wait then ends at once
    as a normal end of window, and the pass services the host; so an idle
    window can last until the next maintenance or the host link's next
    deadline (`TcPort::limit_next_wait`). Only that wait ends early: never a
    MAC procedure window (ACK, poll response, association response) or
    parent servicing, and only on a MAC whose wait may be dropped
    (`MacDriver::data_indication_wait_cancel_safe`: a hardware auto-ACK soft
    MAC). Every queued MAC parent command (a child's Data Request, a
    joiner's Beacon or Association Request, an Orphan Notification) ends
    that wait too (`MacDriver::mcps_data_indication_service_timeout`, the
    runtime's service window only: a procedure's window, a rejoin
    response, runs to its deadline). A zero window still probes the radio
    once (a non-blocking drain). The loop calls `host_wake::clear()` at the top of the
    pass, before the hooks and the transport. Without `HOST_WAKE`, and while
    the transport has not taken a whole frame or burst yet
    (`Ncp::tx_flush_pending`, `HostTransport::tx_backlog`), the loop bounds
    windows to `HOST_POLL_US` (2 ms). The ESP32 NCP signals from its USB-Serial-JTAG and UART DMA
    receive interrupts (`esp-serial-stream` `set_rx_notify`); the nRF52840,
    CC26x2 and EFR32MG24 NCPs do not yet.
  * **Radio wake-up**: a long idle window must not poll the radio either.
    The ESP32-C6/H2 PHY (zigbee-mac `esp`, esp-radio) waits of 2 ms or more
    sleep until the radio's receive interrupt (`rx_available`) or the
    deadline, checking the queue at least every 10 ms; shorter waits (ACK,
    poll and association response windows) keep the 200 µs queue polling.
    A record it discards (a poll whose ACK decision is unknown) does not
    end the drain: the frames behind it are taken at once.
  `tests/idle_cost.rs` counts passes, steps and maintenance runs per idle
  second (host benchmark: `cargo test --release --test idle_cost --
  --include-ignored --nocapture`).
* `NcpHooks<L>` — the chip side: `poll` at the top of every pass
  (diagnostics, fault checks, trial windows, watchdogs), `request` for a due
  `PlatformRequest` (`SYS_RESET`: drain the transport, then reboot or enter
  the bootloader, or stop the loop), `idle(max_us)` (a timer, a wait for any
  interrupt, a thread sleep). `poll` and `request` return
  `ControlFlow<Self::Stop>`: `Break(stop)` ends `run` with `stop`. The NCP
  images reset the chip in `request` and set `Stop = Infallible`, so their
  `run` never returns (`match ….run(&mut hooks).await {}`).
* Status indication (`status`, opt-in): a product with a status light sets
  `NcpHooks::STATUS = true`; the loop then derives an `NcpStatus` after the
  host link and the queued operations of every pass and calls
  `NcpHooks::status(s)` when it changes (and at the first pass), and
  `NcpHooks::radio_activity()` in each pass in which the platform's frame
  counter `NcpPlatform::radio_frames()` (RX + TX since boot) moved. The
  status comes from state the NCP already keeps: `NoHost` without a ZRHP
  session (`Ncp::host_ready`: link established and `SYS_NEGOTIATE`d; a
  keepalive timeout or a host reset ends it), `HostNoNetwork` with a
  session and no running network (`CoordinatorPort::state`), `NetworkUp`,
  and `PermitJoin` while `permit_join_remaining_s() != 0` (overrides
  `NetworkUp`). `NcpLoop::status()` reads it directly. Both calls run in the
  loop's task and must not block; render time-based patterns from `poll`.
  `NcpStatus::rgb(now_ms)` (red / blue / green / white blinking 250 ms) and
  `ActivityFlash` (25 ms flash per trigger, at least 40 ms dark between
  flashes, so a burst flickers) are the patterns, host-tested. Every
  method has a no-op default and `STATUS` defaults to `false`: an image
  without a light derives nothing and reads no counter. Used by the
  nRF52840 PCA10059 image (`products/nrf52840-ncp` `status_led`; seen on
  a PCA10059, 2026-12-10).
* `RingLogger<N, K>` — the `log` sink for the LOG endpoint's ring.

```rust,ignore
struct Parts { /* the radio and flash peripherals, the opening report */ }
impl CoordinatorParts for Parts { /* mac, open_security, open_stores */ }

static LOG: LogRing<16> = LogRing::new();
static LOGGER: RingLogger<16, Clock> = RingLogger::new(&LOG);

let port = setup::compose(
    CoordinatorSlots {
        profile: PROFILE.uninit(),
        device: DEVICE.uninit(),
        security: SECURITY.uninit(),
        app: APP.uninit(),
        green_power: GP_STORE.uninit(),
        port: PORT.uninit(),
    },
    &mut parts,
    &CONFIG,
    Clock::now_ms,
)?;
let ncp = setup::new_ncp(NCP.uninit(), identity, cookie, Clock::now_us());
match NcpLoop::new(ncp, host, port, &mut platform, &LOG).run(&mut Hooks).await {}
```

**In process (no serial link).** A firmware that also runs the host (a hub
on the same chip) composes the NCP with `compose_scoped` and gives
`NcpLoop` an in-memory byte pipe as its `HostTransport` (`read`/`write` on
two rings, `info()` reporting the link kind; `tx_backlog` 0); its host side
runs a `zigbee-zrhp` host link on the other end of the pipe. Its hooks idle
with the RTOS's delay and stop the loop on `SYS_RESET`
(`ControlFlow::Break`); the task then tears down and composes again, which
is its reset:

```rust,ignore
loop {
    let mut parts = HubParts::new(); // takes the radio again
    let stopped = setup::compose_scoped(&mut slots, &mut parts, &CONFIG, Clock::now_ms,
        async |port| {
            let ncp = setup::new_ncp(&mut ncp_slot, identity, next_cookie(), Clock::now_us());
            NcpLoop::new(ncp, &mut pipe, port, &mut platform, &LOG).run(&mut hooks).await
        },
    )
    .await;
    // Err: composition failed (slots empty again); Ok(request): SYS_RESET.
}
```

Teardown drops the MAC with its PHY, so the next `mac()` can take the
radio again only if the PHY's `Drop` releases it. `esp-idf-radio`'s
`IdfRadioPhy` does (as of `s31-h2-idf-radio` 26b2a0c9): its `Drop`
disables the driver, unregisters the event callbacks and frees the
`AlreadyInUse` claim, and `IdfRadioPhy::new` resets the shared driver
state. The esp-hal, nRF, EFR32 and CC26x2 PHYs make no such promise; their
images reset the chip instead. Nothing else changes: the NCP still speaks
ZRHP, so the host code is the one a serial NCP uses.
`tests/setup.rs` runs this on the host: the composition over a mock MAC
and RAM stores in caller-owned slots, the loop with test hooks, and the
host link in the hooks (session, `SYS_ECHO`, `NWK_FORM`, `SYS_RESET`
stopping the loop, teardown, a second session in the same slots), and
every failing composition step followed by a working session, with
drop-counting stores (no leak, no double drop).

## Implemented (host-tested end to end over an in-memory link)

* LINK: session, cookies/epoch, credits, `EVT_NCP_READY` first (with
  `table_epoch`), retry cache (6.5: 64 cached results ≤ 16 B, keyed by TID
  and message ID, cleared on a host restart).
* SYSTEM: `SYS_NEGOTIATE` (capabilities from the product platform:
  `NCP_FW_UPDATE`, `IEEE_REWRITABLE`, `PTA_COEX`; `BACKUP_RESTORE`),
  `SYS_GET_INFO` (factory/active IEEE), `SYS_RESET` (modes 0/1/2),
  `SYS_GET_STATUS` (PTA, restore, permit-join flags), `SYS_SET_CONFIG`/
  `SYS_GET_CONFIG` (log level, `coex_enable`, `coex_tx_priority_mask`,
  `child_poll_interval_ms`, `tc_require_key_exchange`: 0 by default, so
  legacy devices that never request a link key stay admitted on the global
  key; 1 restores the BDB removal after the join timeout; `concentrator`,
  0x000D, below),
  `SYS_ECHO`, `SYS_SET_IEEE` (persisted override, applied to the MAC and NIB
  at once when no network runs; `FF…` reverts), `SYS_SET_UART` (UART
  images), `EVT_FATAL` on a flash-layout mismatch.
* DIAG: `DIAG_GET_COUNTERS` (link group 0x01, NCP group 0x07; NWK group
  0x04 with the concentrator counters 0x0307–0x030C),
  `DIAG_RESET_COUNTERS`, `DIAG_GET_NEIGHBORS`/`_ROUTES`/`_CHILDREN`,
  `DIAG_GET_SOURCE_ROUTES` (the source-route cache, path order from the
  coordinator).
* Concentrator (capability bit 1, `src/concentrator.rs`): config
  `concentrator` (0x000D) and `NWK_CONCENTRATOR` set the many-to-one mode,
  the MTORR minimum/maximum interval and radius (volatile). Default:
  high-RAM, 10 s / 60 s, radius 30 (the EmberZNet settings of
  zigpy-bellows) on the full-capacity images; off on `compact`. The NWK
  layer sends the MTORRs (network start, period, repairs on route errors,
  delivery failures and Route Record misses, the latter at most one per
  maximum interval), stores Route Records and
  source-routes the unicasts the NCP originates. Turning it off forgets
  the source routes. Host-tested over the link (coordinator → router →
  router → end device); lab-tested on an nRF52840 NCP with two zigbee-rs
  routers and a sleepy end device behind one of them (12 h, plus 3 h with
  the final repair policy). Low-RAM mode and paths of more than one
  router relay are not yet run on hardware.
* Route Record events (capability bit 26, `src/route_record.rs`): for a
  host that sets `host_caps` bit5, `EVT_ROUTE_RECORD` for each accepted
  Route Record, at most one per device per discovery period unless its path
  changed (the NWK layer keeps the report time in the source-route entry),
  within a global budget (16, then 10/s); counters `0x070B`–`0x070D`.
  Only while the concentrator runs (config 0x000D mode ≠ 0): a
  coordinator that is no concentrator drops Route Records. Host-tested,
  and lab-tested for 3 h in the concentrator setup above.
* NWK: `NWK_INIT` (resume; host frame-counter floors raise the durable
  reservations first), `NWK_FORM` (NCP-chosen identity through BDB, or a
  host-supplied PAN ID/EPID/key/key_seq/update ID/manager/TX power on the
  quietest channel of the mask; joining stays closed), `NWK_LEAVE_RESET`
  (flags bit1 keeps host endpoints; a new network can be formed or restored
  in the same session), `NWK_GET_INFO`, `NWK_PERMIT_JOIN` (flags bit1:
  install codes only while this window is open, capability bit 27),
  `NWK_ADD_ENDPOINT`, `NWK_SET_MANUFACTURER_CODE` (the manufacturer code
  of the NCP's node descriptor, volatile: the host sets it again after an
  NCP reset), `NWK_GROUP_MEMBERSHIP`, `NWK_CHANGE_CHANNEL` (while
  the network runs; answered after the channel-change broadcast),
  `NWK_ENERGY_SCAN` (→ `EVT_ENERGY_SCAN_RESULT`) and `NWK_ACTIVE_SCAN` (on
  platforms whose radio supports them), `NWK_SET_TX_POWER` (the product's
  nearest supported step), `EVT_NETWORK_STATE`, `EVT_DEVICE_JOINED`,
  `EVT_DEVICE_AUTHORIZED` (network key used: first authenticated
  `Device_annce` or Request-Key / unique TCLK verified),
  `EVT_DEVICE_LEFT`, `EVT_CHILD_POLL` (capability bit 25, for a host that
  sets `host_caps` bit4: the polls of the NCP's children with their ACK's
  Frame Pending, rate-limited per child (`child_poll_interval_ms`) and
  globally; `src/child_poll.rs`).
* DATA: `APS_DATA_REQUEST` → `EVT_APS_DATA_CONFIRM` (after the APS ACK
  outcome for `ack_request` unicasts), `EVT_APS_DATA_INDICATION` with
  last-hop RSSI, APS security and key source.
* SEC: `SEC_GET_NETWORK_KEY` (until `SEC_LOCK_KEY_EXPORT`),
  `SEC_GET_FRAME_COUNTERS`, `SEC_ADD_INSTALL_CODE` (durable install-code
  TCLK), `SEC_ADD_LINK_KEY` (a unique TCLK, key type 1, before the device
  joins), `SEC_DERIVE_EZSP_KEY` (the EmberZNet hashed TCLK of a restored
  network, gated like the other key reads), `SEC_SET_INSTALL_KEY`
  (capability bit 27: up to 8 RAM-only
  install-code admission keys with a lifetime of up to 24 h; a MAC
  association of that device gets the network key under its install key;
  dropped at its Verify-Key, expiry, removal, reset, wipe, formation or
  restore; the host replays them; DIAG `0x0506` counts these joins;
  lab-tested with an nRF52840 NCP and a zigbee-rs router built with the
  public example install code; no commercial install-code device yet).
  Every Transport-Key admission has a delivery deadline of
  `bdbTrustCenterNodeJoinTimeout` (at most 16, or 32 at full capacity, at
  once). One global outgoing APS counter.
* TABLES (standalone mode, 8.1): `TBL_READ`/`TBL_STATS` of the DEVICE table
  (Trust Center records and children) and of the APS group table (`0x0D`,
  read-only, capability `APS_GROUP_TABLE`), `TBL_PUSH` (unique TCLK
  provisioning, and the keys a restore did not stage; the keys of a request
  cost one journal store, a negotiated key stays one, and a known device
  keeps its key: capability `LINK_KEY_BATCH`), `TBL_INVALIDATE` (device deletion), `TBL_SYNC`;
  `EVT_TBL_EPOCH_CHANGED` after a wipe (reason 1) and a restore (reason 2).
* `NWK_REMOVE_DEVICE` of a current child (flags bit0 and bit1 clear): the
  durable parent-side removal of the child journal asks it to leave (NWK
  Leave request, no rejoin) and evicts it from the live and durable child
  table, also when it never answers (it left already: after the bounded
  attempts). Not a current child: `NOT_FOUND` (no Remove-Device through
  another parent); bit0 or bit1: `INVALID_PARAMETER`.
* BACKUP: export (`NODE`, `NETWORK`, keys, `DEVICE` records, `APS_GROUP`
  records with flags bit3, `RS_PARAMS`, `END` with CRC-32C, generated per
  read) and restore (records validated per 9.4 rule 2, staged in RAM with up
  to 64 link keys (the host pushes further ones after the commit), 64
  children and 16 APS groups, `END` checked at commit,
  counter rules 4/6 including the 2²⁰ unknown-TCLK margin, IEEE override
  with flags bit0; children are written to the durable child table before
  the resume and keep their parent and short address; groups beyond the
  table are `IGNORED`, the others are installed through the
  `NWK_GROUP_MEMBERSHIP` path once the network runs, rule 8).
* FW (product platform): `FW_BEGIN`/`WRITE`/`FINISH`/`ACTIVATE`/`CONFIRM`/
  `ABORT`/`GET_SLOTS`: inactive A/B slot, SHA-256 and signature policy,
  pending-verify trial with host confirmation, rollback by the IDF
  bootloader or the 10-minute trial window (`products/esp32-zigbee-ncp`).
* GREEN POWER: the NCP combo sink/proxy commands and events (7.11).
* PTA (product `pta` feature, Thread BR board): `coex_enable` and the
  priority mask drive the H2 external-coexistence follower; off by default.
* LOG: `LOG_CONFIG`, `EVT_LOG_RECORD` from a bounded ring.

## Not implemented yet

Host paging (`TBL_LOOKUP` misses, eviction `TBL_WRITEBACK`, `HOST_TABLES`
mode), per-entry `rev` and dirty tracking (always 0), SOURCE_ROUTE tables,
children beyond 64 on restore (`CHILD_DEMOTED`, they rejoin), an APS ACK
timeout longer than ~6 s for sleepy destinations that long-poll slower
(`tx_options` bit5 is accepted but not yet honoured),
`BKP_RESTORE_BEGIN` while the network runs (the host restores after a reset,
before `NWK_INIT`), restore commit marker (a power cut during
`BKP_RESTORE_COMMIT` leaves the previous network wiped or the new one
partly written; the host repeats the restore), `table_epoch` as a persisted
counter (it is a CRC of the stored network identity, so restoring the same
network keeps the epoch), `src_ep` validation, `EVT_ADDRESS_CHANGED`,
`NWK_REMOVE_DEVICE` beyond the NCP's own children, `SEC_GET_LINK_KEY`, `SEC_REMOVE_LINK_KEY`,
`SEC_SET_TC_POLICY` and `SEC_ROTATE_NETWORK_KEY`
(answered `UNSUPPORTED_COMMAND`).

## Hardware status

Per platform, in short (details in the platform guides and the
[README](../../README.md#current-targets)):

* nRF52840 DK (VCOM, 1 Mbaud): sessions and floods, formation, permit
  join, a joined end device, reset/resume, a 2 h soak and the Linux
  zigbee-rs-hub; PCA10059 over USB CDC-ACM (2026-12-10): formation,
  resume after restarts and re-plug, a sleepy ESP32-C5 joined, status
  LEDs ([nRF guide](../../docs/book/src/platform-guides/nrf.md#validation)).
* nRF52840 in the Geniatech GTW360 gateway (UART to its i.MX6ULL, 115 200;
  AT2401C front end): **untested**, built and checked in CI only. Install by
  SWD with an ST-Link, or over the UART through devbis/nrf-ncp's MCUboot, find the UART on the Linux side, tests and the way
  back: [tester's guide](../../docs/book/src/platform-guides/gtw360.md).
* EFR32MG24 BRD4187A (WSTK VCOM, 115 200): formation, a Router join with
  unique TCLK, interview, ZCL, backup/restore, reset/resume; Dongle-M:
  HIL runs reported by the hub (EmberZNet backup restored, a sleepy end
  device rejoined and reported); RF-BM-MG24B1: not run
  ([EFR32 guide](../../docs/book/src/platform-guides/efr32.md#zrhp-ncp-on-the-brd4187a-wstk-vcom)).
* ESP32-S31 Function CoreBoard 1 (USB-Serial-JTAG): formation, an
  EFR32MG24 Router admitted with unique TCLK and interviewed by the hub,
  resume after `SYS_RESET`
  ([ESP32 guide](../../docs/book/src/platform-guides/esp32.md)).
* CC2652P7: build-only.
* ESP32-H2 and ESP32-C6, below.

* ESP32-C6 DevKit, USB-Serial-JTAG (hwlab, 2026-11-18): link,
  negotiate/info/echo/status/LOG/DIAG, `NWK_FORM` (joining
  closed), `NWK_INIT` resume after reset with forward-only counters.
* ESP32-H2 on the ESP Thread Border Router board, UART 460 800 through the
  S3 bridge (2026-11-18, IDF v5.5.1 rollback bootloader, 4 MB A/B table):
  smoke (echo RTT ≈ 5.6 ms), `NWK_FORM`, reset +
  `NWK_INIT` resume with forward-only counters (gates H2/H8 subset).
* Same board, this image (2026-11-19): boots with the esp-alloc heap in
  `dram2_seg`; the new image resumed the network the previous image formed
  (NV format unchanged); `TBL_STATS`/`TBL_SYNC`/`TBL_READ` (empty table);
  `BKP_EXPORT` (6 records, END verified) → reset → `BKP_RESTORE` (NWK/APS
  counters raised by the 10 000 margins) → reset → `NWK_INIT` resumed
  the restored network with forward-only counters.
* FW_* A/B on the same H2 (`dev-unsigned-fw` builds 0.1.0 → 0.1.1, 702 KB,
  512 B writes, ≈ 30 s at 460 800): staged in `ota_1`, verified, activated;
  the trial image resumed the network and reported slot 1 on trial; a reset
  without `FW_CONFIRM` rolled back to 0.1.0 (slot 0 confirmed, network and
  counters kept); a second update with `FW_CONFIRM` stayed on 0.1.1 across a
  reset. Signed (envelope) images and the 10-minute trial-window expiry were
  not run on hardware.
* Device join on the same H2 (2026-11-19, ESP32-C6 `esp32c6-sensor` SED,
  NCP-only permit join closed at the first join, sniffer on the network's channel):
  association, Transport-Key (default TCLK), Request-Key → unique TCLK →
  Verify-Key → Confirm-Key, `EVT_DEVICE_JOINED`/`EVT_DEVICE_AUTHORIZED`
  (result 1, unique key); Active_EP, Basic read (`Zigbee-RS`,
  `ESP32-C6-Sensor`), three Bind_req and Configure Reporting; temperature,
  humidity and battery reports every 10–60 s as indications with LQI 184–188
  / RSSI −41…−42 dBm. Backup with the device (child + unique key) → NCP
  reset → `BKP_RESTORE` (1 child, 1 key) → reports continued with the next
  ZCL sequence numbers and no rejoin, association or beacon on air.
  Fixed on the way: host APS data went out NWK-unsecured on its first
  transmission; a factory-new device re-associating was sent the network key
  under its old unique TCLK; network-key retries without pacing after a
  child expired; a stalled automatic-ACK state of the H2 radio
  (`ieee802154-tx-ack-watchdog`).
* Not run on hardware: SYS_SET_IEEE, PTA (`pta` image), GP sink commissioning,
  restore of a foreign backup (other IEEE, z2m/OCB), joins through a router,
  more than one device, and the remaining gates.

## Sizes (release, nightly-2026-08-01, 2026-11-19)

| Image | App image | .text | .rodata | .data | .bss | Stack gap |
|---|---|---|---|---|---|---|
| H2 USJ | 695,456 | 626,634 | 57,644 | 7,508 | 169,356 | 41,420 |
| H2 Thread BR UART | 702,000 | 633,244 | 57,680 | 7,540 | 172,068 | 38,572 |
| H2 Thread BR UART + PTA | 709,264 | 638,632 | 59,288 | 7,640 | 172,076 | 38,284 |
| C6 USJ | 711,424 | 637,218 | 58,324 | 7,816 | 169,420 | 230,780 |

The 4 MB layout's app slot is 1,966,080 bytes (36 %); the 2 MB layout's is
917,504 (77 % for the UART image). `.bss` includes the `Ncp` (link windows,
queues, retry cache, restore staging) and the device with the
`ncp-capacity` tables; the 32 KiB esp-alloc heap is in `dram2_seg`. The stack
gap is the static worst case (`tools/esp32-ncp-stack-gate.py`) against the
RAM above `.bss`.

## Tests

```text
cargo test --manifest-path apps/ncp-coordinator/Cargo.toml
cargo run -p zrhp-host -- --hwlab uart/<port> smoke [--form]
```

`examples/ncp_sim.rs` runs this NCP on the host (the Trust Center
coordinator on a mock MAC) with ZRHP on stdin/stdout, for host-library
conformance tests; `zigpy-zrhp` drives it with `ZRHP_NCP_SIM` pointing at the
binary:

```text
cargo build --manifest-path apps/ncp-coordinator/Cargo.toml --example ncp_sim
```

The crate is excluded from the root workspace: its runtime features
(`global-aps-counter`, `host-passthrough`) must not unify into the workspace
test graph.
