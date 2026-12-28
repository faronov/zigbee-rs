**English** | [Русский](telink.ru.md)

# Telink TLSR8258

TLSR8258 uses the custom `tc32-1.98.1-20261003-31a272` Rust toolchain
(LLVM 23.1.2), targeting `tc32-unknown-none-elf`. The production
sleepy sensor, always-on End Device and router use the same shared
application frontends as the ARM and RISC-V products.

## Layering

```text
sensor, always-on End Device or parent-router product behavior
        ↓
products/tlsr8258-tb04
        ↓
boards/tlsr8258-tb04
        ↓
tlsr8258-hal + zigbee-mac (TelinkMac / TelinkRouterMac) + tlsr8258-rt
```

The sensor, ED and router `main.rs` files are the short composition roots.
Each role is its own crate (`examples/telink-tlsr8258-{sensor,ed,router}`)
rather than a bin of one board crate: the TC32 build script, the post-link
layout gates, the LOW32K retention features and the CI cache are keyed on the
crate and bin name. The product crate selects the role with its `sensor`,
`end-device` or `router` feature.

The sleepy sensor and the always-on ED use `TelinkMac`, which is the shared
`SoftMacCore<TelinkRadioPhy, EndDevice>`: scan, association, polling, frame
retries and ACK matching run in the portable core, while the HAL performs the
CSMA-CA backoff (with the PIB parameters), the transmission and the Imm-Ack
wait as one radio operation. The Imm-Ack itself is still generated in the
HAL RX-completion path, never from task context. The router uses
`TelinkRouterMac`, the same core in its parent role
(`SoftMacCore<TelinkRadioPhy, Parent<8, 8, 0>>`, eight retained data frames).
Beacon, association and orphan responses, command events and indirect data
come from the core; Frame Pending is armed in the HAL's ISR source-match
table. On the router the ACK path also records, with each queued Data
Request it answered with FP = 0, that decision (bit 7 of `ReceivedFrame`'s
length byte, `ReceivedFrame::acked_without_frame_pending` →
`PhyRxFrame::acked_without_frame_pending`), so the NWK holds a frame queued
after that ACK for the next poll. The parent MAC switches the record on at
construction (`Radio::record_poll_acks`); the sensor and ED never do, so the
check folds out of their `.ram_code` (unchanged at 3,476 B / 2,916 B; the
router's grows by 60 B). Polls without PAN ID compression, which the
`.ram_code` matcher never answers with FP = 1, are not recorded
(host-tested, stack-gated; no hardware run yet). The shared-core router, ED and sensor images have run on a TB-04
against ZHA (see [Validation](#validation)); the MAC unification section of
the firmware-size chapter has their footprint.

**Energy scan.** An energy scan measures for the whole requested time and
reports the highest 128 µs average (before, one 128 µs sample per channel). It
does so in pieces of 2 ms, less than 7 ms with a frame that is let through, and
yields after each. The images run a single future, so nothing else runs in these
gaps except interrupts (host-tested; no hardware run yet).

**CCA and receptions.** A frame that arrives during a random backoff is
received and does not use up one of the CSMA-CA attempts: only the CCA does. If
a frame is still arriving when the backoff ends, it is let through. The CCA
follows 640 µs after it, so that its ACK is not disturbed, plus a new random
wait of 0 to 7 backoff periods, so that the devices that waited for the same
frame do not transmit together. That lengthens a backoff by at most 7.2 ms. A frame that begins during a clear CCA makes the result
old: this counts as one busy attempt.

The board owns fitted LEDs, flash/ADC resources, and physical wiring. The
product owns identity, profile, battery/poll behavior, sleep policy,
partitions, linker layout, and which LED state a LOW32K wake restores.

| Layer | Crate / file | Owns |
|---|---|---|
| runtime | `tlsr8258-rt` `retention` (feature `retention-proof`) | `RetainedCell`, the checksummed `RetainedRoot` commit record, retained-state tripwire, the `TELINK_RETENTION_IMAGE` layout marker |
| chip adapter | `apps/tlsr8258-sensor` (`tlsr8258-sensor-app`) | `TelinkWake` (Active/SUSPEND/LOW32K `WakeController`), retained MAC/AES/ADC platform record, wake resume and fail-closed reset, `TelinkSupervisor`, `TelinkNoDiagnostics`, `init_sleep_clocks` |
| product | `products/tlsr8258-tb04` `boot`, `sensor` | TB-04 bring-up (`boot`, `failure`, `halted`) shared by sensor/ED/router; sensor identity, `SENSOR_POLICY`, clusters, synthetic source, RGB status and its `RetainedIndicator` |
| example | `examples/telink-tlsr8258-sensor` | entries (`main.rs`), part list and device builder (`app.rs`), SUSPEND root (`suspend.rs`), LOW32K retained statics and fresh root (`retention.rs`) |

Commissioning, polling, reporting, persistence, and router lifecycle are in
`apps/sensor-sed` and `apps/router`, not a local application state machine.

## Sensor application

The default image constructs `SensorApp` with:

- `TelinkWake` (from `tlsr8258-sensor-app`);
- RGB semantic status;
- synthetic temperature/humidity;
- fixed battery;
- `NoOta`;
- product user actions and supervisor.

### Default SUSPEND policy

```text
fast poll: 250 ms, Active   (join/rejoin + 120 s, interview, Identify,
                             pending APS ack / ZCL response, OTA)
slow poll: 5 s, Idle        (joined steady state)
reports:   30 s sample cadence, independent of the poll
```

The joined slow poll is `SLOW_POLL_MS` in the product crate. The production
value is the shared `RESPONSIVE_SLOW_POLL_MS` (`sensor-sed-app`): the shortest
common parent indirect hold (`PARENT_INDIRECT_HOLD_MIN_MS`, 6 s, Z-Stack's
7 s aged on a 1 s tick; EmberZNet/ZBOSS/IEEE default 7.68 s) minus a 1 s
margin for service time and sleep-clock drift. A command queued by the parent
right after a poll is therefore fetched before it expires, so Identify,
attribute reads/writes and Configure Reporting arrive on the first
transmission. A compile-time assertion keeps the production image within that
bound. The former 250 ms slow poll was the polled bring-up main-loop tick
carried over unchanged; it woke the radio 20 times as often.

Lab result (TB-04, ZHA/EZSP coordinator, sensor behind a depth-6 third-party
parent; poll cadence from non-halting SWire counter watches, no TLSR power
meter): steady-state wakes every ~5.03 s with ~10–45 ms awake windows and
SUSPEND between them (estimated duty cycle under 1 %); fresh join and ZHA
interview complete; 21 min of reports at the 30 s sample cadence; Identify
press / Identify-cluster attribute write round trip 0.9–6.1 s (median ~3 s,
23 samples, one 32 s outlier upstream of the sensor); reset resumes silently
with the 120 s restored fast window and monotonic frame counters.

`Idle` performs one interrupt-masked transaction:

1. quiesce MAC/RF/DMA;
2. enter full-SRAM timer `SUSPEND` using the calibrated RC32K source;
3. restore clocks, timer, radio, DMA, and MAC state;
4. return to `SensorApp`.

This is the default sensor image. Documentation that says the production
sensor does not enter suspend is obsolete.

### Feature-gated LOW32K images

`retention-proof` changes the slow depth to `Retention` and uses a reset-on-wake
LOW32K path with a 250 ms slow poll
(`RETENTION_STRESS_SLOW_POLL_MS`), kept as a wake-cycle stress proof.

`retention-proof-10s` uses the same restoration path and a 10-second
steady-state slow poll (`RETENTION_LONG_SLOW_POLL_MS`). It exceeds the
shortest parent indirect hold, so coordinator commands rely on APS retries.
All three are one `SENSOR_POLICY` whose slow-poll (`SLOW_POLL_MS`) and
slow-depth fields are selected by `cfg!`.

These are explicit proof images, not silent replacements for the default
SUSPEND product. Retained application/MAC/AES/ADC state is reconstructed before
a fresh root future continues the lifecycle.

A LOW32K wait never returns: the timer wake re-enters through
`_rust_retention_entry`. The fresh root therefore first calls
`SensorApp::resume_after_timer_wake()`, which completes the iteration that
slept (expired join backoff, due joined poll/report work), and only then
calls `step()`. Without it the root re-entered `step()` with the slept wait
still pending, so the next wait shrank until it fell below the LOW32K wake
floor (`MIN_SLEEP_TICKS`, 1.765 ms) and the image halted in `wake_failure`
with `PowerManagement(TooShort)`; an unjoined image also never retried
because its join backoff was never consumed. A wait below the floor is now
busy-waited in `TelinkWake` instead of being reported as an error.

The former independent retention lab (`diag-retention`, completion marker
`0x5254600D`) was removed together with `tools/telink-tlsr8258-lab`. A LOW32K
hardware proof must now be run on the `sensor-retention` images themselves:
repeated reset-on-wake cycles with retained network state, frame counters and
continued ZCL reporting. A successful build or symbol check is not that
proof.

Lab result (2026-11-03, TB-04, `sensor-retention` 250 ms, functional only):
fresh join through a third-party router, ZHA interview, about 21 minutes of
continuous 30 s temperature/humidity reports across LOW32K wakes, silent
resume after a hard reset with monotonic outgoing/TCLK frame counters, and an
unjoined image (permit closed for about 4.5 minutes) that kept retrying and
joined on its own once permit-join opened. Current was not measured.

## Router application

The TB-04 router uses:

```rust,ignore
ParentRouterApp::new(
    ZigbeeNode::new(device, security_store, profile),
    PersistentChildren::new(child_store),
    policy,
    RouterParts::new(status, supervisor, diagnostics),
)?;
```

`TelinkRouterMac` (the shared `SoftMacCore` parent role) implements the
parent primitives needed by `ParentMacDriver`.
`ParentRouterApp` owns steering/resume, bounded receive/tick processing,
security checkpoints, and child-table restore/save/clear.

The TB-04 board has no fitted user button, so nothing calls
`request_commissioning()`. After a Leave without rejoin the router stays
factory-new with the red LED solid and makes no network search; a power cycle
starts Network Steering again, retrying with the 5..60 s policy backoff. A
product built on a module with a button should map its short press to
`request_commissioning()`.

## Always-on End Device application

`examples/telink-tlsr8258-ed` is a mains-powered, RX-on-when-idle,
non-routing End Device:

```rust,ignore
AlwaysOnEndDeviceApp::<_, _, _, _, _, _, EdObserver>::new_observed(
    ZigbeeNode::new(device, security_store, profile),
    &END_DEVICE_POLICY,
    RouterParts::new(status, supervisor, NoDiagnostics),
)?;
```

It uses the end-device `TelinkMac` (no parent MAC, no `router` feature), and
the same IRQ-driven RX/auto-ACK path as the router, because the HAL services
receive in the IRQ only while `macRxOnWhenIdle` is set.
`products/tlsr8258-tb04` (`end-device` feature) owns:

- the identity: model `TLSR8258-ED`, IEEE offset `0x45`, distinct from the
  sensor (`0x33`) and router (`0x52`);
- the Basic + Identify profile: the TB-04 has no measured cluster to report;
- the 15..60 s retry policy;
- the security-journal role tag `END_DEVICE` (`0x5202`).

The sensor and router remain untagged legacy images. Their distinct IEEE
offsets still make a role switch reset the network state while keeping the
frame-counter limits. The ED reserves only the security journal; it has no
child or APS-table journal.

The ED shares the router's LED adapters (`status_leds`). Like the router, it
has no button. After a Leave it stays factory-new until the next power cycle.

`TELINK_ED_METRICS` (magic `TJED`, `#[no_mangle]`) exports the commissioning
results, network identity, uptime and HAL RX counters for debugger reads.

## Flash ownership

The 512 KiB TB-04 product preserves:

```text
0x00000..0x70000  application
0x70000..0x72000  APS binding/group/application-key journal
0x72000..0x74000  child-table journal
0x74000..0x76000  security journal
0x76000..0x77000  factory EUI-64
0x77000..0x78000  factory config and ADC calibration
```

The sensor keeps only the security token and drops the APS/child tokens, so
those persistence paths are removed; the always-on ED does the same. The router
consumes all three independent journal tokens.

Flash geometry is verified before factory-data access on non-512-KiB layouts.
Zbit writes require the ADC/PC5 voltage guard before every page program or
sector erase and fail closed on missing, unstable, or low voltage.

## Build

Install the [pinned release](https://github.com/modern-tc32/rust/releases/tag/tc32-1.98.1-20261003-31a272)
under `.toolchains/tc32-1.98.1-20261003-31a272`, stripping the archive's
top-level directory. Archive checksums are listed in
[`BUILD.md`](https://github.com/faronov/zigbee-rs/blob/master/BUILD.md#telink-tlsr8258).
All build helpers honor `TC32_TOOLCHAIN`; Actions uses the same release and
verifies its Linux archive checksum, compiler version, and TC32 target.
Host tools remain on Rust `1.94.1`.

```bash
./scripts/tlsr8258.sh build sensor
./scripts/tlsr8258.sh build sensor-retention
./scripts/tlsr8258.sh build sensor-retention-10s
./scripts/tlsr8258.sh build router
./scripts/tlsr8258.sh build ed
```

`tools/tlsr8258-firmware.sh` gates the ED image on:

- no parent or router symbols;
- the End Device Timeout client symbols;
- no sleep or retention path;
- exactly one `tlsr8258_rt::block_on` root;
- the leaf 24 KiB SVC (64 B guard below it) / 1 KiB IRQ stack layout and the
  static stack gate `tools/tlsr8258-ed-stack-gate.args`.

CI also runs `tools/check-role-symbols.sh`: `leaf` for the sensor and the ED,
`parent` for the router.

Production and radio-harness configurations enable LLVM tail merging. The
October 4 rebuild measured **195,688 B** for the default sensor and
**288,508 B** for the router, cumulative reductions of 32.4% and 33.8% from
the old `tc32-45` builds. See the
[tail-merge comparison](../advanced/firmware-size.md#tlsr8258-tail-merging-2026-10-04)
for both LOW32K variants, the separate compiler-only improvement, and physical
headroom. No features or physical memory safeguards were removed.
The current tail-merged `SoftMacCore` images were run on hardware (see
[Validation](#validation)). The later move of the sensors
to `SoftMacCore` cut sensor flash by a further 1,480–1,616 B (see the MAC
unification section of the firmware-size chapter).

Recorded images (sensor baseline 2026-09-06; router refreshed 2026-09-10).
Former regression budgets are historical comparisons, no longer enforced:

| image | bytes | former regression budget | former budget minus bytes |
|---|---:|---:|---:|
| default SUSPEND sensor | 290,616 | 294,912 | 4,296 |
| LOW32K 250 ms proof | 295,548 | 299,008 | 3,460 |
| LOW32K 10 s proof | 295,552 | 299,008 | 3,456 |
| parent router | 436,072 | 430,080 | -5,992 |

The LOW32K images keep only state that must survive deep retention below
`0x848000`: `.ram_code`, `.data`, `.bss`, `.retained`, `.rf_dma` and a
256 B retained tripwire after the last DMA byte, verified before a wake is
accepted. The stacks do not need to survive sleep (every entry reloads both
stack pointers), so they live in the non-retained upper 32 KiB with the same
placement as the default image: a 24 KiB SVC stack `[0x849C00, 0x84FC00)`, a
64 B guard `[0x849BC0, 0x849C00)` re-armed on every cold and retention entry
and checked after every executor step and before every flash erase/program,
and the 1 KiB IRQ stack `[0x84FC00, 0x850000)`. The previous layout gave the
fresh root an 11,008 B SVC stack in LOW32K without a guard; hardware measured
about 11.7 KB on the join path (association, transport-key wait, soft-MAC
poll), which overran `.rf_dma` and retained statics and prevented joining.
`tools/tlsr8258-firmware.sh` now fails the LOW32K build unless the static
analyzer bounds both fresh-stack roots (`_rust_cold_entry`,
`_rust_retention_entry`) within the declared 24 KiB
(`tools/tlsr8258-sensor-retention-stack-gate.args`; 21,012 B analyzed).
Painted high-water on hardware with the new layout, measured at the first
retention transaction: 15,420 B after a cold resume from the journal and
15,444 B after a fresh join, both with the guard intact (about 9.1 KB
headroom). Warm-wake depth cannot be measured by halting, because LOW32K sleep
resets the debug block; it is bounded by the analyzer (19,928 B).

Stack layout of the non-retention images (`products/tlsr8258-tb04/link/memory.x`).
The leaf images (default SUSPEND sensor and End Device) use a 24 KiB SVC
stack `[0x849C00, 0x84FC00)` with a 64 B guard `[0x849BC0, 0x849C00)`; the
router emits `TELINK_TB04_ROUTER_IMAGE` and keeps 20 KiB `[0x84AC00,
0x84FC00)`, because its larger `.bss` leaves only 3,176 B (< the mandatory
4 KiB gap) below a 24 KiB stack, and its analyzed worst case is ~14.6 KB.
Every TB-04 image arms the guard at entry, checks it in its main loop (router
and End Device on each stack tick, default sensor after each executor step)
and before every flash erase/program, and fails closed if it is damaged.
`tools/tlsr8258-firmware.sh` runs the static analyzer gate of each image
(`tools/tlsr8258-{sensor,ed,router}-stack-gate.args`). The analyzer bounded
the default sensor at 22,236 B through the app-level rejoin-failure fallback,
then nested under the failing secure rejoin (`SensorApp::record_failed_rejoin`
-> steering -> network discovery -> radio TX), and the End Device at 19,096 B;
both exceeded or nearly filled the previous 20 KiB stack. The fallback now
runs from the top of the lifecycle (`SensorApp::service_fallback_rejoin`),
which bounds it at 19,484 B and the default sensor's worst path at 20,724 B. Hardware paint of the default sensor on the old 20 KiB
layout measured 15,136 B (fresh join and interview, CCM* decrypt), 13,472 B
(cold resume) and 13,788 B (Identify); the rejoin-failure path was not
exercised on hardware.

The router's old 356,352 B budget was a pre-R22 baseline. The former
430,080 B (`0x69000`) budget was introduced above the earlier 427,776 B image.
The recorded router exceeded it by 5,992 B and failed that historical gate.
The artificial budget is no longer enforced. Neither the mandatory physical
458,752 B (`0x70000`) application boundary nor any journal moved.
The recorded image has 22,680 B of physical headroom; the 28,672 B difference
between the former budget and physical boundary is not a reserved partition.

Radio bring-up diagnostics live in the standalone
`examples/telink-tlsr8258-radio` harness. It links against the same `0x70000`
application boundary as the product and fails its post-link checks at it, so
flashing it cannot overwrite the journals or factory data listed above.
The former `tools/telink-tlsr8258-lab` (a separate hand-written join stack
with `diag-*` and `lab-sensor` images) was removed; `./scripts/tlsr8258.sh
dump <address>` now forwards to the radio harness script.

## Validation

The recorded sensor images passed build/layout checks. The refreshed router
linked with the physical memory assertions and the durable Bind/Unbind path,
but its build command failed the regression-size gate enforced at the time.
That artificial gate has since been removed; physical limits and the hardware
gates below remain. The existing TC32 toolchain was not modified. Earlier
TB-04 images, all on the hand-written MAC, produced hardware evidence for:

- hardware AES KAT, secured commissioning, TCLK exchange, ZHA interview, and
  sustained traffic;
- deployed security persistence;
- timer SUSPEND primitive;
- router join, durable restart, Link Status, and NWK relay.

The `SoftMacCore` images were then run on one TB-04 against Home Assistant ZHA
(the lab network) through the hwlab SWire programmer:

| image | hardware result |
|---|---|
| sleepy sensor (`telink-tlsr8258-sensor`) | ZHA join, interview, 30 s Temperature/Humidity/Battery reports, resume after three resets |
| always-on ED (`telink-tlsr8258-ed`) | ZHA join, interview (End Device, mains), resume after reset |
| parent router (`telink-tlsr8258-router`) | ZHA join (association 911 ms, TCLK and commissioning 7.5 s), interview (Router, mains, Basic + Identify), resume after reset without a new association, >18 min stable; the SVC stack guard stayed intact and other routers list it as a neighbour |

Router counters 18 minutes after the reset: 41,071 valid frames, 0 ACK
timeouts, 0 channel-access failures, 52 busy CCAs out of 774, 0 DMA-incomplete.
The 16-slot HAL RX queue overflowed 5,566 times (945 by priority eviction)
around the join, resume and ZHA topology-scan bursts, at about 41 frames/s.
In steady state, losses fell to about 2 %. The router loop handles one frame
per iteration plus a tick. The overflow counter does not say whether a dropped
frame was addressed to the router.

A lab build with per-class queue counters on the joined router (ZHA, on the lab
network's channel) then showed what filled the queue. About 87 % of the queued valid frames
could never reach a consumer: other nodes' MAC ACKs (the MAC consumes its own
ACKs inside the transmit, never from this queue) and unicasts to other nodes or
PANs (the MAC drops them on its destination check). The upper layers left the
queue undrained for up to ~0.8 s, mostly in the busy-wait NWK broadcast and
RREQ relay jitter. The outright drops then hit the broadcasts the router has to
act on: 16.7 % of them were lost. The soft MAC's own 8-slot retained-RX queue
was never the bottleneck (high-water 1, no evictions).

The HAL now classifies each frame after the software ACK and queues only
broadcasts and frames for this node. Promiscuous reception (scans) and an
unknown local identity still admit every well-formed frame. On the same
router, the base image lost 10.3 % of valid frames to overflow (8.6 % outright).
After a 31-minute soak, the fixed image lost 0.15 % of valid frames: 66 of
43,702, all outright, with no evictions. That is about 3 % of the queued
relevant frames, against 16.7 % of broadcasts before. The remaining
overflow comes in bursts with high-water 16. It matched the inline RREQ relay
schedule, which then blocked for up to 2·128 ms jitter plus two 254 ms
retries.

NWK broadcast and RREQ relays are now scheduled instead of waited out inline
(see the broadcast relay schedule in [NWK](../core-concepts/nwk.md)), so the
router loop keeps draining this queue during jitter and retry intervals. The
same router resumed its address without a new association, and Identify worked.
32 minutes after the reset, it had received 46,429 valid frames with 55
overflows (0.12 %, all outright), no evictions, and high-water 16. The image
it replaced had run for days and lost 744 of 30,524 valid frames (2.44 %, 13
evictions) in the 15 minutes just before the flash. Its lifetime rate was
0.92 %, so the channel traffic varies a lot between runs. Frames that arrive
while flash erase/write runs with interrupts disabled are lost without being
counted.

The residual burst overflow was attributed with the lab-only `lab-rx-trace`
ring (`TLSR_LAB_RX_TRACE`, read over SWire; off in production images). In a
30.6-minute soak of the scheduled-relay image, 1 of 30,292 valid frames
overflowed, with no evictions. The bursts come from the coordinator's
many-to-one route-request floods, which about 13 routers relay. Each copy
costs CCM* decryption and RREQ handling, so the router loop is busy rather
than stalled. The dropped frames were redundant RREQ copies, so this residue
does not justify a larger queue.

A separate path did lose data: the IRQ path acknowledged a frame for this
node before it pushed it into a full queue, so the drop was silent and the
sender never retransmitted. This is the likely cause of a first-join failure
in which the Transport-Key unicast after network-up was lost (25 of 1,508
frames overflowed in that window). The HAL now withholds the software ACK
when the push would drop the frame outright, so the sender's MAC retries
deliver it after the queue drains. On the production router this costs
40 B of RAM code and no image, bss or stack growth. In a 31.1-minute soak
after the change, the production image lost 754 of 61,279 valid frames, with
no evictions. 743 of them fell in one burst while Home Assistant restarted:
ZHA's startup re-initialises the coordinator, floods route requests and polls
every device. In the 16.5 minutes after the burst, 11 of 29,701 frames
overflowed (0.04 %), at about twice the channel rate of the earlier soak. A
lab image with the same change ran 16 minutes without overflow (13,370
frames). An overflow counted here can be the sender's MAC retry of a frame
whose ACK was withheld, rather than a lost frame. The traffic differed too
much between the soaks for a like-for-like loss comparison.

#### Soak with sniffer correlation (2026-11-19)

The production image with ACK withholding ran for 2 h 59 min in the lab ZHA
network with no child and no commissioning. Its identity was
read over SWire from the HAL ACK filter (PAN, short address and the EUI-64
that ZHA lists for the device), and it was on air sending Link Status from
that address. hwlab polled the HAL counters over SWire throughout. The queue
overflow word was read about every 14 ms, so each overflow is timed to within
about ±65 ms of the sniffer clock; that offset was calibrated from the
router's own transmissions. An nRF52840 sniffer captured the network's channel at the
same time: 139,005 frames, about 13 per second. The router was found about
one second after a restart at the first SWire access. It resumed from its
journal without a new association, and the counter-based reboot check stayed
clean for the whole soak.

| counter (soak delta) | value |
|---|---:|
| valid frames | 148,586 |
| invalid CRC / invalid length | 38,901 / 2,301 |
| DMA incomplete | 2 |
| software ACKs sent / ACK TX timeouts | 21 / 0 |
| RX queue overflow / evicted | 2,057 / 0 |
| queue high-water | 16 of 16 |
| channel-access failures / busy CCAs | 14 / 1,021 of 9,285 |
| MAC command-queue overflow | 0 |

Queue loss per hour was 785 frames (1.24 %), 1,183 (2.78 %) and 89 (0.22 %).
Home Assistant did not restart. Almost all of the loss came from
two other kinds of burst:

- ZHA re-initialised the coordinator three times. All Zigbee entities went
  unavailable at 20:34, 21:13 and 21:40. Each time the coordinator then sent
  floods of route requests: about 35 new requests per minute, each relayed
  by about 17 routers.
- A Green Power remote was pressed in bursts between 21:10 and 21:53. Each
  press produced GPDF repeats and a GP Notification broadcast from every
  proxy. The 21:22–21:30 burst alone overflowed 1,014 times.

Class by class:

- **ACKed, then dropped at the HAL queue: none.** The software ACK decision
  and the queue push use the same full-queue test in the same uninterruptible
  RX-completion path. In this soak, `evicted` stayed 0 across 2,057
  overflows. A frame addressed to the router that reaches a full queue holding
  any broadcast evicts that broadcast and counts as evicted, so no frame
  addressed to the router was dropped or had its ACK withheld. On air, the
  sniffer saw 18 transmissions to the router. All 4 ACKed frames the router had to
  relay were forwarded. Of the 6 ACKed frames addressed to the router itself,
  2 got a visible NWK reply. The other 4 are encrypted, and they may be
  one-way traffic.
- **Withheld ACK (retried or lost): none.** No frame addressed to the router
  reached a full queue. The image in this soak had no counter for withheld
  ACKs. evicted = 0 shows that none occurred, but that inference only holds
  while broadcasts dominate the queue. `RxDiagnostics::ack_withheld` (router
  metric `radio_rx_ack_withheld`) now counts them directly.
- **Broadcast and GPDF drops: all 2,057.** The sniffer attributes 1,921 of
  them to frames on air: 1,259 NWK broadcasts to 0xFFFD (mostly GP
  Notifications), 476 coordinator route requests, 130 GPDFs (this image is
  not a GP proxy), and 56 others. For 82 % of them the router still relayed
  the same broadcast from another copy. Of the 1,287 distinct broadcasts that
  the sniffer heard with radius above 1, the router relayed 95.3 %. Of the
  61 it did not relay, 24 had a copy that arrived near an overflow, and 37
  had none.

The frames the router did not ACK did not come from the queue:

- One device routed through the router, but none of its 7 transmissions
  (11 frames) to the router was ACKed. The router's own 4 attempts to that
  device also got no ACK.
- One retry from another node started 0.8 ms after the router's own transmission
  ended, and the router did not ACK it.
- On the transmit side, 4 of the 14 ACKs the sniffer saw for router unicasts
  did not stop the router's retries. One transmission used all 4 attempts
  even though the last three were ACKed on air.

That device's link is weak in both directions. The last two items come from the
CSMA-CA defect described in the next section, which is now fixed. The
ACK-withholding path still needs a test in which frames addressed to the
router reach a full queue, through a child or injected traffic.

#### Receptions lost after the router's own transmissions (2026-11-20)

The `lab-radio-log` feature (off in production) adds `TLSR_LAB_RADIO_LOG`, a
64-entry ring that hwlab polls over SWire every 0.6 s. It records every RX
completion (valid, CRC failure or length failure, with context and the
software-ACK decision) and every transmission with its `tx_pkt` tick,
TX-done latency and ACK-wait outcome. It also records each CSMA backoff start
with the raw RX state register. A fit of the logged TX starts to the sniffer
timestamps of the same frames aligns the log to the air within about 2 us
(Timer0 runs about 21 ppm off the sniffer clock). TX done is seen 37 us after
the frame ends on air, the same latency as an RX completion, so RX is
re-enabled well before an ACK can start.

The base image lost the first reception after 150 of 832 transmissions
(18 %). That reception was counted as a length failure: RX-done fired about
320 us into the frame, or at its end, with PHR 0 or a shifted PSDU in the
DMA buffer. 85 % of all zero-length completions were such first receptions.
After a transmission, the first reception is the ACK of a unicast or a frame
the router has to ACK.

The cause was CSMA-CA. It turned the transceiver off at every backoff start
and again for the transmission, even while the baseband was receiving a
frame. That lost the frame, and the aborted reception corrupted the next
one. With RX in progress (reg 0x448 bit 5) at a CSMA start, the first
reception after the transmission was lost in 27 of 31 cases, against 11 of
173 otherwise. Resetting the TX/RX state machine before RX (38 of 292 lost)
and toggling the RX DMA channel before TX (41 of 231 lost) did not help.

CSMA-CA now waits for a frame in progress to complete and queues it before
either TRX off, bounded by the longest PPDU. A completed frame awaiting
service is queued instead of cleared, and CCA alone still decides whether
the channel is busy. In a 28-minute lab run of the fixed image:

| | base (25 min) | fixed (28 min) |
|---|---:|---:|
| first reception after a TX lost | 150 / 832 (18 %) | 6 / 1,490 (0.4 %) |
| ... with RX in progress at a CSMA start | 27 / 31 | 1 / 215 |
| channel-access failures | 1 / 832 | 3 / 1,490 |
| router unicasts: on-air ACKs accepted | (soak: 10 / 14) | 8 / 8 |
| frames to the router ACKed on air | none in this run | 13 / 13 |

Cost of the fix: router and router-core +128 B of flash,
ED and sensor images +124 B. `.ram_code`, `.bss` and the static stack worst
paths are unchanged (router 14,568 B, ED 19,112 B, sensor 20,644 B). Inlining
the helper into the CSMA loop would have pushed the sensor and ED rejoin
stack chains over their gates, so it stays out of line.

The production image with the fix (no lab log) then ran for 39 minutes at
its previous address after an application-only reflash. It resumed from its journals
without a new association. With a capture on the same channel, it received
25,080 valid frames, with 15 queue overflows (all broadcasts, none
evicted), no withheld ACK and 1 channel-access failure in 1,160
transmissions. It relayed 95.5 % of the broadcasts heard with radius above 1
(soak: 95.3 %). No unicast was sent to or by the router in that window.

One `hwlab target identify` (or `flash info`) on the running router
left its CPU stalled in flash code until a hard reset, probably because the
flash JEDEC read runs while the CPU executes from flash. RAM reads are safe.
Halt the CPU before any flash-identity access.

A shared SoftMac duplicate filter (IEEE 802.15.4 §7.5.6.2, one
source/DSN entry) was measured at +304 B flash, +16 B bss and +16 B stack.
It fired once in 16 minutes of soak and was not adopted.

#### Imm-ACK turnaround and a joiner that gives up (2026-11-21)

An STM32WB55 (ST CPU2 MAC) often failed to join through the TB-04 router. The
router's imm-ACK to the joiner's Data Requests, while an Association
Response was pending for it, started 216-274 us after the end of the
frame. Sniffer timestamps put other routers in the same network at
190-199 us, and the TB-04 router itself at 142-147 us for every other frame.
The WB55 accepted ACKs up to 199 us and discarded those from 216 us. It
kept polling, then associated with another parent. Its MAC still
acknowledged the router's Association Response, so the router reported the
device to the Trust Center at an address the device never used. The
Trust Center then routed the Transport-Key and later the unique TCLK
there, and Request-Key timed out.

The cause was the frame-pending lookup in the software-ACK path. It is
in `.ram_code`, but the Data Request parser and the table match it
called were flash-resident (a derived `Ord` on the 8-byte address
compares with `memcmp`). Only an extended-address entry (a pending
Association Response) reached that code, and its XIP cache misses
delayed the ACK by about 125 us. An nRF radio-lab injection reproduced
it with no real joiner: an Association Request that asks for no address
(always refused, so a response is queued) followed by a Data Request
from the same extended address.

The lookup now parses the polling frame in place in `.ram_code` with no
out-of-line calls, and only for an unsecured MAC command with PAN ID
compression, as a Data Request always is. The ACK is now armed 160 us
after RX done (was 120 us), which places it about 185 us after the frame,
next to the other vendors and inside aTurnaroundTime (192 us).
Turnaround measured from the end of the sniffer's own injected frame
(about 44 us later than for a received frame):

| frame to the router | base | fixed |
|---|---:|---:|
| Association Request | 186.5 us (n=14) | 227 us (n=13) |
| Data | 187 us (n=15) | 227 us (n=15) |
| Data Request, response pending | 316 us, FP=1 (n=15) | 227 us, FP=1 (n=14) |

Two of the 43 injected frames got no ACK. The base image showed the same
background rate on the live network (2 of 38 and 3 of 24).

On the NWK side, a provisional (unauthenticated) child whose IEEE
address is announced, authenticated, at another network address is
removed at once. Its routes, indirect frames and MAC pending flag go
with it. The 10 s unauthenticated-child timeout still applies otherwise.

Cost against the base, with every stack and layout gate passing:

| image | flash | `.ram_code` | gap to SVC guard | worst SVC stack |
|---|---:|---:|---:|---:|
| router | -756 B | +252 B | 4,628 -> 4,372 B | 14,568 -> 14,528 B |
| router-core | -756 B | +252 B | 7,244 -> 6,988 B | 14,536 -> 14,496 B |
| ED | -772 B | -28 B | 23,596 -> 23,984 B | 19,104 -> 19,040 B |
| sensor | -772 B | -28 B | 22,912 -> 23,300 B | 20,660 -> 20,596 B |
| sensor-retention | -772 B | -28 B | 20,340 -> 20,724 B | cold 19,284 -> 19,220 B |

On the routers the larger `.ram_code` moves `.data` up by one 256 B
step.

The fixed router was then checked with the Nucleo-WB55 itself. The
Nucleo's journals were erased before each attempt and permit-join was
opened on the TB-04 router only. There were 10 fresh joins (7 with the WB55's
hardware AES image, 3 with software AES), 14 associations in total,
counting re-associations. All 14 went through it. The router ACKed
the WB55's polls 178-187 us after the frame (median 183 us), always with
FP=1, and the WB55 never moved to another parent. One of 15 polls got no
ACK; the WB55's retry 1.8 ms later was ACKed. Every join delivered the
network key, and every join ended with Confirm-Key SUCCESS.

Four of the 14 associations still waited 15 s for the unique TCLK,
then left and associated again. All four had the same pattern:

- The router gave the WB55 the short address it had held before the
  journal erase. A parent reuses the address of an IEEE address still
  in its neighbor table (`handle_child_association`).
- The WB55 sent its Request-Key straight to one of two other vendors'
  routers. That router MAC-ACKed it and never relayed it.

Every other association reached the Trust Center. With a reused
address and Request-Key routed through the TB-04 router or one other router, it got through
3 of 3 times. With a new address it got through 6 of 6 times, once only
on the second try, after another router did not relay the first. Erasing the journals resets
the WB55's outgoing NWK frame counter. Those routers evidently keep the
incoming counter of a neighbor under its short address, so they treat
frames from the old address as replays. The TB-04 router relays them, because a
new association resets its replay state for the child. This is not
caused by the ACK path. A real device that loses its NV after a factory
reset can hit it too. The WB55 recovers on its own by leaving and
associating again, and then gets a new address. Allocating a fresh
address on every MAC association would avoid the problem, but it would
give up the reuse of a known child's address, so it was not adopted.

### Trust Center rejoin

The `lab-rejoin-trigger` feature (off in production) exposes
`TELINK_LAB_REJOIN`. Writing `0x01004A52` there over SWire requests a secured
rejoin, and `0x02004A52` a Trust Center rejoin through
`ZigbeeNode::trust_center_rejoin`. The cell records the result, the NWK frame
counter and reservation limit, counter regressions, the NWK rejoin stage and
the BDB key-wait counters. It was tested on the TB-04 router (ZHA with the bellows/EZSP
coordinator):

| request | result |
|---|---|
| secured rejoin | resumed its address; ZCL probe 45/45 |
| TC rejoin, default ZHA policy | parent accepts the unsecured Rejoin Request, but the TC sends no Transport Key; the 10 s key wait fails, the persisted security is restored and the secured retry recovers its address |
| TC rejoin inside a node-scoped 30 s `zha.permit` | Transport Key (NWK-unsecured, APS-secured) accepted by the unsecured RX gate and installed; resumed its address; ZCL probe 28/28 |

In every case the NWK frame counter only increased. Two later reboots (a lab
image, then the production image) resumed its address from the security state
persisted after the TC rejoin, with no new association or key exchange. The
coordinator did not rotate the key, so this does not cover a rejoin that
delivers a new key sequence number.

bellows (EZSP v8+) sets the Trust Center policy to allow joins only.
`ALLOW_UNSECURED_REJOINS` is set only for the duration of a permit, so a
device that lost the network key cannot recover through a TC rejoin unless
a permit is open. That is coordinator policy, not a device fault. The
parent-side branch of the gate (a child rejoining through this router) has
not been tested on hardware.

Remaining gates:

- repeated application-level default SUSPEND acceptance with network/counter
  checks and measured current;
- LOW32K proof completion on the `sensor-retention` images: measured sleep
  current, a multi-hour run, and ZHA device removal (a `zha.remove` was not
  observed to reach the SED through its third-party parent);
- pad/comparator wake modes;
- corrected-image first-attempt child admission and complete interview;
- the parent router: a child joining (and Trust Center rejoining) through
  it, its own neighbour table in ZHA, and a paint-based stack high-water on
  the persistence paths;
- independent packet-capture proof of the ACK-withholding behaviour: the
  2026-11-19 sniffer-correlated soak found no withheld ACK and no frame
  for the router lost at the queue, but never filled the queue with frames
  for the router, so the withholding path itself was not exercised;
- the one-off SED `security persistence` panic seen once and not reproduced;
- sleep stability, and router stability beyond the 3-hour soak.
