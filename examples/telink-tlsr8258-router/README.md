**English** | [Русский](README.ru.md)

# TLSR8258 parent router

Pure-Rust always-on TB-04 router using `router_app::ParentRouterApp`,
`PersistentChildren`, and `PersistentApsTables`.

## Architecture

```text
parent-router product behavior
        ↓
products/tlsr8258-tb04
        ↓
boards/tlsr8258-tb04
        ↓
tlsr8258-hal + TelinkRouterMac + tlsr8258-rt
```

This example is the composition root.

The shared app owns steering/resume, bounded receive/tick processing,
security checkpoints, binding/group and child-table restore/save/clear,
rejoin, and factory-reset ordering. `src/app.rs` supplies TC32 static storage,
product adapters, and retained diagnostics; it is not a duplicate router
state machine.

`TelinkRouterMac` (`SoftMacCore<TelinkRadioPhy, Parent<8, 8, 0>>`, the
shared core's parent role) implements `ParentMacDriver`, so this product can
construct a true parent router. On the shared core, one TB-04 joined ZHA, was
interviewed as a Router, resumed after a reset without a new association and
ran for more than 18 minutes (see the Telink platform guide); parent
ACK/Frame Pending timing and child joins have not yet been captured on
hardware. The `nrf52840-router` example's default `nrf52840-ed` bin is an
always-on End Device and does not accept children; its `nrf52840-router` bin
is a parent router.

## Persistence

```text
0x00000..0x70000  application
0x70000..0x72000  APS binding/group/application-key journal
0x72000..0x74000  child-table journal
0x74000..0x76000  security journal
0x76000..0x77000  factory EUI-64
0x77000..0x78000  factory config/calibration
```

The APS and child journals are restored only after network resume and are
bound to the extended PAN ID. Factory reset clears both tables and security
state before fresh commissioning.

Incoming application-link-key installation is an optional product capability
enabled here only because `PersistentApsTables` provides durable storage.
The orthogonal `compact-single-endpoint` capacity retains two application
endpoints and four reporting entries; product assertions prove this profile
fits.

## Build

```bash
./scripts/tlsr8258.sh build router        # with Green Power (journal at 0x6E000)
./scripts/tlsr8258.sh build router-core   # without
```

The default router carries the Green Power Proxy Basic. Its stack gate adds
`tools/tlsr8258-router-gp-stack-gate.args`; `router-core` must link no GP
store.

Flashable image:

```text
examples/telink-tlsr8258-router/target/tc32-unknown-none-elf/release/telink-tlsr8258-router.bin
```

Recorded size snapshot: **427,776 B** against the former **430,080 B**
(`0x69000`) regression budget, with a **2,304 B** margin to that budget.
The old **356,352 B** budget was the pre-R22 baseline; its successor was the
next 4 KiB boundary above this snapshot. These artificial budgets are no longer
enforced. Newer snapshots are recorded in the
[firmware-size chapter](../../docs/book/src/advanced/firmware-size.md).

The mandatory physical application boundary remains **458,752 B** (`0x70000`),
leaving **30,976 B** above this snapshot. The **28,672 B** difference between
the former budget and APS journal is not a reserved partition. All journal
locations, RAM, and stack limits are unchanged.

## Hardware evidence

The recorded image is build/layout-tested. Earlier TB-04 router images
produced hardware evidence for:

- association, Transport-Key, Device Announce, TCLK exchange, and interview;
- hardware AES and monotonic security counters;
- silent durable restart on the same short address;
- Link Status and NWK relay;
- first-association Verify-Key/Confirm-Key behavior against ZiGate.

Still open:

- corrected-image first-attempt sleepy-child admission and full interview;
- ACK turnaround and Frame Pending on child polls;
- deferred Association Response and indirect delivery;
- long-duration parent/router stability.

Retained `TELINK_JOIN_METRICS` and queue-overload counters support HIL, but
reading them over SWire halts/restarts the tested target and must be treated as
another reset/resume event.

The HAL interrupt RX queue admits only broadcasts and frames addressed to this
node, so other nodes' ACKs and foreign unicasts can no longer push out frames
the router must relay. `frames_valid` still counts every valid frame, so
`queue_overflow / frames_valid` stays comparable with older images.
