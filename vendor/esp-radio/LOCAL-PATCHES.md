# Local IEEE 802.15.4 retained-sleep patch

Baseline: published `esp-radio 0.17.0`, upstream `esp-rs/esp-hal`
commit `5ba50dd2d21136370050dd2f7a767761e01cfeef`, directory `esp-radio`.
The upstream MIT/Apache-2.0 licenses remain applicable.

Local changes are limited to IEEE 802.15.4:

- Retain the peripheral token and release/reacquire the PHY initialization
  guard around explicit `try_suspend`/`resume`.
- Veto TX, auto-ACK, queued receive and pending interrupt work. STOP and
  recheck RX_DONE before disabling interrupts/PHY. Preserve a receive racing
  STOP and veto sleep; a raced hardware ACK may require the sender's retry.
- Retain MAC registers/PIB across sleep. This API requires retained CPU, RAM,
  top and modem register domains; it is not a deep-sleep/reconstruction API.
- Prevent TX-buffer reuse while TX/ACK is active, provide explicit TX
  cancellation, and stop DMA before dropping the driver.
- Do not report an automatic ACK transmission as completion of an application
  transmission.

Ordering reference: ESP-IDF **v5.5.1**,
`components/ieee802154/driver/esp_ieee802154_dev.c` (`stop_rx`,
`ieee802154_sleep`) and
`components/hal/include/hal/ieee802154_common_ll.h`
(`ieee802154_ll_set_cmd`). STOP is a register command in that reference, not
an undocumented software wait. No ESP-IDF Zigbee stack is linked.

The boundary algorithm in `src/ieee802154/suspend.rs` is source-linked into
product host tests. Radio timing, PHY wake and RF interoperability still need
hardware qualification; host tests are not a substitute for it.

## Frame Pending in the hardware auto-ACK (`ieee802154-ack-pending`)

Opt-in cargo feature, used only by parent (router) images; without it the
crate compiles to the same code as before.

- `Ieee802154::set_ack_pending_fn(fn(&[u8]) -> bool)` installs a hook that
  the RX_DONE interrupt calls first, before the receive-queue push, for every
  frame the hardware will auto-acknowledge (`will_auto_send_ack`). The hook's
  result is written to `IEEE802154.ACK_FRAME_PENDING_EN` every time, so no
  stale `true` survives into a later ACK. Dropping the driver or
  `clear_ack_pending_fn` removes the hook; later auto-ACKs carry `false`.
- With `autopend_enhance` clear (the default `PendingMode::Disable`), the
  hardware copies that bit only into the ACK of a MAC Data Request.

Ordering reference: ESP-IDF **v5.5.1**,
`components/ieee802154/driver/esp_ieee802154_dev.c` (`isr_handle_rx_done`
calls `ieee802154_ack_config_pending_bit` before the ACK) and
`esp_ieee802154_ack.c`. The hook must finish within the 192 µs turnaround;
that is a hardware-qualification item.

## Transmit while the receive queue is full (`ieee802154-tx-when-rx-full`)

Opt-in cargo feature. `zigbee-mac` enables it for every ESP32-C6/H2 image;
without it the crate compiles to the same code as before.

- Upstream `ieee802154_transmit` returns `Error::Busy` while
  `rx_queue.len() >= rx_queue_size`. Nothing else drains the queue, so the
  refusal can be permanent:
  - A router relaying a broadcast burst (RREQ, link status) waits in its
    jitter/backoff delays without draining the queue; every CSMA attempt saw
    `Busy`, and forwarding failed with a channel-access error (ESP32-C6,
    hwlab session `2026-11-01T101400Z-esp32c6-router-v1-run`).
  - An always-on end device whose chosen parent never acknowledged its
    Transport-Key polls filled the queue while polling; every later Beacon
    Request and Association Request was refused, and the device never
    joined again (live state: queue length 21, size 20, state `Receive`;
    session `2026-11-01T105654Z-esp32c6-ed-v2-join`).
- With the feature, `rx_queue_blocks_tx` is `false` and only a real TX/ACK,
  a pending event or an in-progress receive defers the transmission. The
  next receive drains the queue.
- A full queue still drops the received frame ("Receive queue full"); see
  "Bounded receive queue" below.

Reference: ESP-IDF **v5.5.1**, `esp_ieee802154_dev.c`
(`ieee802154_transmit`) has no receive-buffer-full refusal; frames are
handed to the upper layer through `esp_ieee802154_receive_done`.

## Drop received frames when an idle receiver would have been off

Additive API, no cargo feature: `Ieee802154::transmit_raw_keeping(frame,
keep_received, await_ack)` drops the received frames behind the first
`keep_received`, and `Ieee802154::try_suspend_discarding_received()` drops
all. `transmit_raw` and `try_suspend` keep every frame (upstream behaviour).

- esp-radio keeps the receiver on between operations (`rx_when_idle`), so a
  sleepy end device hears every broadcast between two polls while its stack
  is not receiving. On a busy network (about 5 broadcasts/s in the lab) the
  20-frame queue is full before the next poll. The software ACK window
  after the poll then met the stale backlog instead of the ACK (or the full
  queue dropped the ACK). Every poll was reported unacknowledged, and the
  device left and rejoined in a loop. The queued frames also vetoed
  `try_suspend` indefinitely (ESP32-C6, hwlab session
  `2026-11-01T111317Z-esp32c6-sed-ls-v3-join`).
- The frames are dropped inside the `STATE` critical section that the
  transmission or suspend already takes, after the busy checks. A refused
  transmission keeps the queue. Frames received after that point are kept.
- `zigbee-mac` drops frames only while `macRxOnWhenIdle` is false (sleepy
  end device), and keeps those received by the end of the last ACK window.
  Routers and always-on end devices keep every frame.

Reference: ESP-IDF **v5.5.1** `esp_ieee802154_dev.c` hands each frame to
the upper layer from the RX_DONE interrupt and has no driver queue; the
Zigbee stack there turns the receiver off while idle on a sleepy device.

## Apply a changed configuration at once; ask whether TX would be accepted

Additive API, no cargo feature: `Ieee802154::apply_config()` and
`Ieee802154::can_transmit()`. Nothing upstream calls them, so the driver
behaves as before unless the caller uses them.

- `set_config` only updates the software PIB. Upstream
  `ieee802154_receive()` returns early when the driver is already in
  `Receive`, so the address filter, PAN ID and channel registers were
  written only by the next `tx_init()`.
  - After MAC association the short-address filter therefore stayed at
    0xFFFF until the joiner's first transmission. A Transport-Key sent
    directly to the new short address in that gap was neither
    acknowledged nor received, so the key was lost and the join failed
    (ESP32-H2, hwlab sessions `2026-11-01T171249Z-esp32h2-ed-v3-join` and
    `2026-11-01T173811Z-esp32h2-router-v1-final-join`).
  - A sleepy device was not affected, because its first poll (a TX)
    applied the PIB before the parent released the key.
- `apply_config` writes the PIB to the registers now. It refuses with
  `Busy`, leaving the hardware unchanged, while a TX, an automatic ACK, an
  inbound frame or unprocessed interrupt work is in progress (the same
  veto as `transmit_raw`). In `Receive` it stops the radio, keeps a frame
  that completed during the stop (`finish_stop`), writes the PIB and
  restarts the receiver. In `Sleep` it does nothing; `resume()` writes the
  PIB.
- `can_transmit` reports the `Busy` conditions of `transmit_raw` without
  starting anything. `zigbee-mac` uses it to wait for the end of a receive
  or an ACK instead of reporting the refusal as a channel-access failure
  (see the next paragraph).

`zigbee-mac` (`src/esp/radio_phy.rs`) handles a `Busy` refusal from
`transmit_raw` in thread context: it spins until `can_transmit` is OK
(bounded by 6 ms: a maximum PPDU, its ACK and a guard), waits a further
aTurnaroundTime plus SHR so another node's immediate ACK is not stepped
on, then a random 0..2^macMinBE-1 unit backoff periods (as after a busy
CCA, without incrementing NB), and resubmits. The refusal does not consume a CSMA backoff or a MAC
retry. Only a refusal that outlives the bound is reported as
`ChannelAccessFailure`. The interrupt handler, and with it the automatic
ACK and its Frame Pending bit, is never delayed.

Reference: ESP-IDF **v5.5.1** `esp_ieee802154_dev.c`:
`ieee802154_receive()` checks `ieee802154_pib_is_pending()` and re-runs
`rx_init()`, which calls `ieee802154_pib_update()`.

## Leave `TxAck` when the automatic ACK is aborted (`ieee802154-tx-ack-abort`)

Unconditional fix, no cargo feature: the old behaviour can wedge the
radio permanently.

- **Observed:** a master router on ESP32-H2 (hwlab session
  `2026-11-02T150137Z-esp32h2-router-master-txbusy-baseline`) became deaf
  and mute while running.
  - Every transmission was refused as `Busy` (tx +20 / tx-err +20 per
    summary), and every link status failed.
  - Live reads through the debug probe (hart running) showed `STATE.state
    == TxAck` with an empty queue, `event_status == 0`, the receiver idle
    (`rx_state 0`), and every receive error counter frozen across five
    minutes.
- **Cause:** upstream enables the `TxAckTimeout`, `TxAckCoexBreak` and
  `RxStop` receive-abort interrupts, but its handler only clears the abort
  status. When an automatic ACK ends in an abort there is no AckTxDone, so
  the state stays `TxAck`:
  - `transmit_raw` refuses forever;
  - `ensure_receive_enabled` only restarts in `Receive`;
  - nothing restarts the receiver.
- **Trigger:** `ensure_receive_enabled`, which `received()` and
  `raw_received()` call on every poll, issued `RxStart` even while an
  RX_DONE was pending (the hardware ACK turnaround) or a frame was on the
  air. That aborted the ACK, and also cut off inbound frames.
  - During a join, the same race can abort the joiner's ACK of the
    parent's Transport-Key and cut off the parent's retransmissions.
- **Patch:**
  1. The receive-abort handler reads `rx_abort_status` before clearing it.
     For `TxAckTimeout`, `TxAckStop` or `TxAckCoexBreak` in state `TxAck`
     it runs `next_operation` (receiver back on, `rx_available` notified),
     as ESP-IDF v5.5.1 `isr_handle_rx_abort` does. It runs before the
     RX_DONE handling of the same interrupt, because an aborted ACK belongs
     to the previous frame.
  2. `TxAckStop` is added to the enabled receive-abort interrupts, so a
     stopped ACK is reported too. The driver never stops the radio itself
     in `TxAck`: `transmit_raw`, `apply_config` and suspend all refuse there.
  3. `ensure_receive_enabled` issues `RxStart` only in `Receive` with no
     pending event and no frame on the air. The ESP-IDF thread never
     restarts an active receive.

## Read AR and frame version from the right FCF octets (`ieee802154-fcf-offsets`)

Unconditional fix, no cargo feature; backport of esp-hal #5650 (upstream
commit `10e48dd74837bae4be663a7d1825d12875363727`). The readers moved to
`src/ieee802154/fcf.rs` so product host tests can source-link them.

- **Cause:** `frame_is_ack_required` and `frame_get_version` used the
  ESP-IDF offsets 1 and 2, but every caller here passes the frame without
  the PHY length byte (`RX_BUFFER[1..]`). AR was read from FCF octet 1 bit 5
  (a frame-version bit, clear in every 2003/2006 frame) and the version from
  the sequence number, so `will_auto_send_ack` was false for every Zigbee
  frame.
- **Effect in RX_DONE:**
  - The Frame Pending hook never ran, so the hardware ACK of a child's Data
    Request never carried Frame Pending (`data-req 0` on a router whose
    child had just polled).
  - The state never became `TxAck`. The handler ran `next_operation`
    instead, issuing `RxStart` and moving the RX buffer during the
    hardware ACK turnaround — the same restart that aborts an automatic ACK
    in the section above.
- **Observed:** an ESP32-H2 router did not acknowledge a joiner's
  first extended-source Data Request after its Association Request. The
  ZBT-1 joiner reported `Join failed: DeviceNotFound` (MAC NoAck) and
  joined through another router. hwlab session
  `2026-11-03T061048Z-h2assoc-repro2`; the H2 counters stayed `data-req 0`.
- **Patch:** offsets 0 and 1, as upstream. Auto-acknowledged frames now
  enter `TxAck` and run the Frame Pending hook. Host tests:
  `radio_fcf_tests` in `products/esp32-zigbee-devkit`. On hardware, 3 of 3
  ZBT-1 joins through the H2 then succeeded on the first attempt
  (`data-req 3 fp-acks 3`, `tx-err 0`; sessions
  `2026-11-03T063725Z-h2assoc-fix-verify1`, `...064553Z-...-verify2`,
  `...065319Z-...-verify3`). No sniffer was used, so the exact
  per-frame ACK timing is inferred.

## Receive timestamp (`ieee802154-rx-timestamp`)

Opt-in cargo feature. `zigbee-mac` enables it only with its `timed-tx`
feature (the Green Power bidirectional proxy,
`zigbee-runtime/green-power-bidirectional`); without it the crate
compiles to the same code as before.

- **Why:** a Green Power TempMaster must start the GPP → GPD frame
  gpTxOffset (20 ms) after the end of the GPDF that carried `rxAfterTx`,
  and the GPD listens for only gpdMinRxWindow (0.576 ms) plus its own
  margin. The time at which the frame left the receive queue (a task, after
  any flash or crypto work) is not precise enough.
- **Patch:** `RawReceived::timestamp_us` holds `esp_hal::time::Instant`
  microseconds read at the start of the RX_DONE branch of `zb_mac_handler`,
  before the Frame Pending hook and the queue push, and at the RX-during-STOP
  push in the sleep boundary. It is the end of the frame plus the interrupt
  latency; nothing else in the handler changes.
- `zigbee-mac` (`esp/radio_phy.rs`) converts it to its embassy-time
  microsecond clock by age (`now - timestamp`), so the two clocks only need
  the same rate, not the same epoch.
- **Accuracy:** interrupt latency, and any longer interrupt-disabled
  section (flash writes), delays the stamp and therefore the reply. The
  on-air offset is measured with the nRF52840 radio lab; see the Green Power
  chapter, M4 results.

Not checked against ESP-IDF; the on-air measurement is the reference.

## Timed transmission preempts a reception (`ieee802154-rx-timestamp`)

- **Why:** `transmit_raw*` refuses with `Busy` while a frame is being
  received (local CSMA behaviour, see above). A Green Power TempMaster
  reply is sent at an instant without CSMA/CA (GP 1.1 A.1.5.2.2). On the
  ESP32-H2-Zero combo (2026-11-17, during commissioning with heavy GP
  broadcast traffic) one of three replies was refused until its deadline
  passed (`TransactionExpired`, returned 337 µs after the start instant).
- **Patch:** `Ieee802154::transmit_raw_preempting_rx` (and
  `raw::transmit_preempting_rx`) skip only the receive-in-progress check;
  STOP then abandons the reception, as ESP-IDF `ieee802154_transmit`
  (`stop_current_operation`) does. An application TX, a hardware ACK and
  pending interrupt work still refuse with `Busy`, and a reception that
  completes during the STOP is preserved and refuses, as before. Only
  `zigbee-mac`'s timed transmission (`transmit_at`) uses it.


## Reply started from the radio interrupts (`ieee802154-triggered-tx`)

Opt-in cargo feature (implies `ieee802154-rx-timestamp`); `zigbee-mac`
enables it with `timed-tx`. Without it the crate compiles as before.

- **Why:** the task-scheduled timed transmission above only meets
  gpTxOffset when the task handles the GPDF within ~19 ms. On the
  ESP32-H2-Zero combo (2026-11-17, three commissioning rounds) the task saw
  the trigger 20–173 ms after it ended while the event loop was busy, and
  two rounds of three failed with `TransactionExpired`.
- **Patch:** `Ieee802154::arm_triggered_tx(frame, trigger, delay_us)` stores
  a pre-built frame and a trigger predicate. The RX_DONE branch of
  `zb_mac_handler` (after the queue push and receiver restart) calls the
  predicate with the received frame; a match programs IEEE802154 Timer0
  (`TIMER0_THRESHOLD`, µs, as ESP-IDF `ieee802154_transmit_at`) for
  `delay_us` after the RX_DONE time stamp and enables `Timer0Overflow`.
  The overflow interrupt stops a reception in progress (as the preempting
  TX above) and starts the frame with `TxStart`; while the radio is in
  `Transmit`/`TxAck` it retries in 25 µs steps until 300 µs past the
  instant. The outcome (`Sent`/`Busy` with µs after RX_DONE, `Late` when the
  trigger interrupt itself came after the instant) is taken once with
  `take_triggered_tx_outcome`. The trigger fires once; the owner re-arms.
- **Interlocks:** while the countdown runs, thread transmissions and
  `can_transmit` return `Busy` (the radio must be free at the instant) and
  `try_suspend` refuses. The TX_DONE of the triggered frame is not reported
  to the thread's TX-done callback, which may be waiting for a frame of its
  own; `cancel_transmit` clears that state.
- **Limits:** flash erase/write runs with interrupts masked (esp-storage
  `critical-section`), so a journal write during the 20 ms countdown still
  delays the reply. Timer0 units are taken from ESP-IDF's comment
  ("unit: 1us"); the `Sent` outcome logs the measured µs after RX_DONE.

## Energy detection (`ieee802154-energy-detect`)

Opt-in cargo feature; `zigbee-mac` enables it with `energy-detect` (used by
the network co-processor for formation channel selection). Without it the
crate compiles to the same code as before (the only in-place edits are on
existing lines, so panic locations do not move).

- **Why:** upstream esp-radio 0.17 has no ED scan; `MLME-SCAN(ED)` failed
  with `Unsupported`, so NLME network formation could not pick a channel.
- **Patch:** `Ieee802154::start_energy_detect(symbols)` refuses while a
  transmission, ACK or reception is active, then (ESP-IDF **v5.5.1**
  `ieee802154_energy_detect` / `start_ed`) stops the current operation,
  updates the PIB, writes `ED_SCAN_DURATION` (16 µs symbols) and issues
  `EdStart`. The ZB_MAC handler latches `ED_SCAN_CFG.ED_RSS` (dBm,
  `EdSampleMode::Avg` from MAC init) on `EdDone` and restarts reception as
  `isr_handle_ed_done` → `next_operation` does. `take_energy_detect` returns
  the result once; `cancel_energy_detect` abandons a scan that did not
  finish (the caller bounds the wait).
- **Interlocks:** the owner holds the driver exclusively during the scan;
  no thread transmission starts meanwhile. ED abort reasons (`EdAbort`,
  `EdStop`, `EdCoexReject`) are not enabled as interrupts, so a coexistence
  abort surfaces as the caller's timeout.
- **Hardware:** ESP32-C6 DevKit (2026-11-18): a 16-channel scan at
  `scan_duration` 3 completed and formation picked the quietest channel. ED values
  were not compared against a reference instrument.

## External (PTA) coexistence hooks and priorities (`ieee802154-extcoex`)

Opt-in cargo feature; only the ESP32-H2 NCP for the Thread Border Router
board enables it (`esp32-zigbee-ncp-product/pta`). Without it the crate
compiles to the same code as before: every in-place edit extends an existing
line with `#[cfg]` statements (no line moves), and the new code is appended
at the end of `raw.rs`/`mod.rs`.

- **Why:** the ESP-IDF driver built with `CONFIG_ESP_COEX_EXTERNAL_COEXIST_
  ENABLE` tells the external arbiter, before each radio operation, whether
  a TX or an RX stage follows, and takes the per-scene PTIs from a
  configurable table. Upstream esp-radio hard-codes the PTIs and has no
  stage calls.
- **Patch** (ESP-IDF **v5.5.1**, `components/ieee802154/driver/
  esp_ieee802154_dev.c`):
  - `esp_coex_ieee802154_extcoex_tx_stage()` at the end of `tx_init` and
    when RX_DONE leads to an automatic ACK (`isr_handle_rx_done`);
  - `esp_coex_ieee802154_extcoex_rx_stage()` at the start of `enable_rx`
    and on ACK_TX_DONE (`isr_handle_ack_tx_done`); the TX_DONE call of
    ESP-IDF is covered by `next_operation` → `enable_rx`.
  - The scene PTIs come from `CoexPti` (`set_coex_pti`/`coex_pti`):
    `idle`, `rx`, `tx`, `timed` (ESP-IDF `TX_AT`/`RX_AT`) and `ack`, with
    the ESP-IDF defaults (`esp_ieee802154_util.c` `s_coex_config`: Idle, Low,
    Low, Middle; ACK Middle from `ieee802154_mac_init`). Timed
    transmissions (`transmit_raw_preempting_rx`, the triggered reply) use
    the `TX_AT` scene as ESP-IDF's `ieee802154_transmit_at` does; without
    the feature they use `Tx`.
  - `set_coex_pti` writes the ACK PTI at once with the ZB_MAC interrupt
    masked (same register as the TX/RX PTI the interrupt rewrites); scene
    PTIs apply at the next scene change.
- **Blob:** the functions are in the `libcoexist.a` that `esp-wifi-sys`
  0.8.1 links (`coexist_api.o`); the ESP32-H2 archive is byte-identical to
  ESP-IDF v5.5.1's (SHA-1 `d67b0a16d30eb2d876b6a717a84840ea14f18b82`). The
  stage functions write the PTI offset (`0x600AD4D8[3:0]` = 0 / 0xF); the
  PTI setters write IEEE802154 `COEX_PTI` through `coex_pti_tab`.
- **Arbiter refusals** (`raw::coex_break`, appended after the other
  patches; in-place edits only extend existing lines): TX_ABORT reads
  `tx_abort_status` before `abort_tx` clears it. `TxCoexBreak` (grant
  denied) is handled as ESP-IDF v5.5.1 `isr_handle_tx_abort` does: the
  transmission fails (`ESP_IEEE802154_TX_ERR_COEXIST`) and the next
  operation starts at once (`Stop`, receiver restarted, TX-done callback),
  instead of leaving the state in `Transmit` until the caller's 10 ms
  TX-done timeout cancelled it. The caller learns it from
  `Ieee802154::take_tx_coex_denied` (zigbee-mac `esp-extcoex`: CSMA-CA
  backs off as from a busy channel; a timed transmission reports
  `Missed`). A triggered reply (`ieee802154-triggered-tx`) publishes its
  outcome only when it ends: `Sent` at TX_DONE, `Busy` when the arbiter
  broke it off or it was cancelled (upstream: `Sent` at the TX command, and
  a broken-off reply left the radio in `Transmit` with nothing to cancel
  it). Counted: `TxCoexBreak`, `RxAckCoexBreak` (TX_ABORT) and
  `TxAckCoexBreak` (RX_ABORT of an automatic ACK) — `coex_breaks()` /
  `reset_coex_breaks()`, reported as DIAG counters `0x0220..=0x0222`.
- **Not included:** enabling the arbiter and routing the GPIO matrix
  (application: `products/esp32-zigbee-ncp/src/pta.rs`).
- **Hardware:** not yet run on the Thread BR board
  (`examples/esp32-ncp` `pta_lab`).

## Leave a stalled `TxAck` (`ieee802154-tx-ack-watchdog`)

Cargo feature, enabled for every ESP image by `zigbee-mac`'s ESP backend
(2026-11-19; first only the ZRHP NCP image); a residual case of the
`ieee802154-tx-ack-abort` stall.

- **Observed:** the ESP32-H2 NCP on the Thread BR board (coordinator, one
  sleepy ESP32-C6 child, hwlab sessions `2026-11-19T065841Z-zrhp-ncp-c6-join`
  and `…071539Z-zrhp-ncp-c6-join3`). Right after the child's APS Verify-Key
  (ACKed on air), the NCP stopped acknowledging every Data Request and
  refused every transmission (`ChannelAccessFailure` on each broadcast)
  until it was reset. The diagnostic read (`debug_state`) showed state
  `TxAck`, no event pending, receiver idle (`rx_state 0`), empty queue: an
  automatic ACK that produced neither `AckTxDone` nor an RX abort. The
  Verify-Key makes the Trust Center commit its journal to flash at once.
- **Fix:** RX_DONE timestamps entry into `TxAck`; `can_transmit`,
  `transmit_*` and `ensure_receive_enabled` (every receive poll) leave a
  `TxAck` older than 2 ms (an automatic ACK takes 192 µs + 352 µs) when no
  event is pending and nothing is on the air, like an aborted ACK
  (`next_operation`). `tx_ack_recoveries()` counts the recoveries.
- **Hardware:** with the feature the same join sequence completed (four
  stalls left within ≤ 2 ms each, `[RADIO] stalled automatic ACK left`),
  sniffer-confirmed.
- **Edits:** same-line additions in `raw.rs` (the RX_DONE `TxAck` line, the
  first statements of `can_transmit`, `transmit_inner` and
  `ensure_receive_enabled`) and a module appended at the end; mirrored in
  `vendor/esp-radio-0.18`.

## Driver state for diagnostics (`debug_state`)

`ieee802154::debug_state() -> (state, pending events, hardware rx_state,
queued frames)`, appended at the end of `raw.rs`/`mod.rs` (unused code is
not linked). The NCP reports a radio that stays out of "receive, nothing
pending" for 200 ms (`examples/esp32-ncp` `RadioWatch`).

## Bounded receive queue (`ieee802154-rx-bound`)

Unconditional fix, no cargo feature. `src/ieee802154/rx_queue.rs`, host-tested
through `products/esp32-zigbee-devkit` (source-linked, as `suspend.rs`).

- **Cause:** upstream compares `len <= size` in RX_DONE, so the queue holds
  one frame more than configured. The push of a reception that completed
  during STOP (`finish_stop`, a local patch) had no check at all. The
  `VecDeque` was never reserved: it grew (and was copied) inside the
  interrupt, with 16 -> 32 entries for a 20-frame queue.
- **Patch:** both places use one checked push. `set_config` allocates the
  whole queue once; without the memory the limit is what fits. A frame that
  finds the queue full is dropped and counted (`ieee802154::rx_dropped()`). A
  reception that raced STOP still refuses the transmission or the sleep, also
  when its frame was dropped.

## The awaited Imm-Ack has its own place (`ieee802154-ack-slot`)

Additive API, no cargo feature: `transmit_raw_keeping(.., await_ack: true)`
and `Ieee802154::take_ack()`.

- **Why:** with `auto_ack_rx` off (see `zigbee-mac`), the ACK arrives as an
  ordinary frame. In the receive queue it had two defects: a full queue (or a
  full parking place in the MAC) lost it or left it unexamined, and an ACK
  queued before the transmission, with the same 8-bit sequence number,
  confirmed a frame nobody had received.
- **Patch:** the sequence number is armed inside the transmission's `STATE`
  section, after the receiver was stopped. From then on RX_DONE hands the
  matching ACK to the slot, before the queue; other exchanges' ACKs heard
  while it waits are dropped. The next transmission forgets what was heard
  before it. Callers that do not ask for an ACK (the radio labs) still get
  every ACK from the queue.

## A Frame Pending decision that came too late (`ieee802154-ack-pending`)

- **Cause:** a flash erase masks the radio interrupt. When it runs, the
  hardware may already have sent the ACK with the previous Frame Pending bit;
  the hook's decision was then recorded for an ACK that did not carry it.
- **Patch:** `RawReceived::ack_pending_unknown` is set when `TxSfdDone` or
  `AckTxDone` is pending after the bit was written (ESP-IDF raises TX_SFD_DONE
  for automatic ACKs too: `esp_ieee802154_dev.c`, "ZB-81"), and for a frame
  that completed during STOP. `zigbee-mac` drops such a poll: the child polls
  again.
- **Limit:** a bit written during the ACK's preamble (160 us) is not detected.
  When exactly the hardware takes the bit is not documented.

## Give up a stalled triggered transmission (`ieee802154-triggered-watchdog`)

Part of `ieee802154-triggered-tx`, no feature of its own. The decision is in
`src/ieee802154/stall.rs`, host-tested through `products/esp32-zigbee-devkit`.

- **Cause:** only TIMER0_OVERFLOW leaves the countdown and only TX_DONE ends
  the triggered frame. If one of them does not come, every transmission is
  refused as busy for ever and, with the state left in `Transmit`, the receiver
  is not restarted. The `TxAck` watchdog does not see it. Read in the code, not
  observed.
- **Patch:** `can_transmit`, `transmit_*` and `ensure_receive_enabled` (every
  receive poll) give up a countdown 10 ms after its end and a frame 10 ms after
  its start, when no event is pending. The outcome is `Busy`; the receiver is
  restarted. Counted in `tx_ack_recoveries()`.

## A scan waits for the triggered transmission

- **Cause:** a channel change or an energy detection during the countdown (20
  ms for Green Power) did not touch the timer: the reply went out on the scanned
  channel, or ended the measurement.
- **Patch:** `apply_config` and `start_energy_detect` refuse with `Busy` during
  the countdown. `triggered_tx_active()` lets the caller wait for its end;
  `zigbee-mac` does so before it changes the configuration or measures.

## The abort of an automatic ACK after its RX_DONE (`ieee802154-tx-ack-abort`)

- **Cause:** when RX_DONE and the RX_ABORT of the same frame's automatic ACK
  were handled in one interrupt (held back by a flash erase), the abort was
  looked at first, in `Receive`, and ignored. RX_DONE then entered `TxAck`,
  which only the watchdog left, 2 ms later at the next poll.
- **Patch:** the order of ESP-IDF v5.5.1: TX_ACK-phase aborts after RX_DONE.
  The receiver is off after such an abort, so no later frame can be meant.

## Clear channel assessment before a transmission (`ieee802154-cca`)

No cargo feature. `transmit_raw_keeping(.., cca: true, ..)` and
`Ieee802154::take_cca_refusal()`; `transmit`, `transmit_raw`, the timed and the
triggered transmission stay without CCA. The mapping of the abort reasons is
in `src/ieee802154/cca.rs`, host-tested through `products/esp32-zigbee-devkit`.

- **Why:** upstream's `cca` branch is empty (commented out), and every caller
  passes `false`: the radio sent into any interference.
- **Patch**, as ESP-IDF **v5.5.1** `ieee802154_transmit_internal`: set the
  measurement to 8 symbols (128 us; an energy detection leaves its own length
  in that register), then command `0x43` instead of `0x41`. The radio
  measures, then sends by itself or ends in TX_ABORT with `tx_abort_status` 25
  (busy) or 24 (not measured). `isr_handle_tx_abort` fails the transmission
  and starts the next operation; so does this driver (`cca_refused`: `Stop`,
  receiver restarted, TX-done callback). Before, these two aborts were only
  cleared and the state would have stayed `Transmit` until the caller's
  timeout.
- The driver state is `TxCca` from the measurement to the end of the frame.
  It is treated like `Transmit` (sleep veto, `cancel_transmit`, refusal of a
  second transmission), but only it can be ended by a CCA abort: a late one
  does not end a timed Green Power reply.
- The level is the average of the samples, as in ESP-IDF. Upstream's
  `set_ed_sample_mode(Avg)` wrote the PAC field `ed_sample_mode`, which is the
  sampling rate (bits 11 and 12); averaging is bit 13. So the highest sample
  counted, and one short burst would have refused a frame. An energy detection
  keeps reporting the highest sample: a scan asks for the maximum (IEEE
  802.15.4-2006 7.5.2.1.1), and that is what every image has reported so far.
- A reception in progress still refuses the transmission with `Busy` before
  the radio is stopped.
- Threshold and mode come from `Config` (upstream default -60 dBm;
  `zigbee-mac` sets -75 dBm, `esp_cca.rs`).
- **Hardware:** not run yet.
