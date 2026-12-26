**English** | [Русский](nrf.ru.md)

# Nordic nRF52840 / nRF52833

Nordic sensor products use Embassy's chip HAL, the shared software MAC
(`SoftMacCore<NrfRadioPhy>`, alias `zigbee_mac::nrf::NrfSoftMac`), board
resource crates, product-owned profiles/policy/storage, and
`sensor_sed_app::SensorApp`.

## Layering

```text
environmental profile / always-on End Device behavior
        ↓
nrf52840-sensor / nrf52833-sensor / nrf52840-router product
        ↓
nrf52840-dk / nrf52833-dk / UF2 board crate
        ↓
zigbee_mac::nrf::NrfSoftMac = SoftMacCore<NrfRadioPhy>
        ↓
embassy-nrf RADIO / RNG / ECB
```

The short example root constructs and connects these layers.

`apps/nrf-sensor` contains Nordic capability adapters such as
`NrfWakeController`, `NrfStatus`, `NrfBattery`, diagnostics, and supervisor.
It delegates lifecycle behavior to `apps/sensor-sed`; every Nordic sensor
composition root constructs that lifecycle directly.

## Sensor composition

Nordic sensor roots construct explicit parts:

```rust,ignore
SensorSedParts {
    wake: NrfWakeController::new(button),
    status: NrfStatus::new(led),
    environment,
    battery: NrfBattery::<Battery>::new(saadc),
    ota: NoOta,
    actions: nrf52840_sensor_product::policy::USER_ACTIONS,
    supervisor: NrfSupervisor,
    diagnostics: NrfDiagnostics,
}
```

Both product policies select:

```text
fast wait: Idle
slow wait: Idle
```

The wake adapter quiesces the radio and uses a retained System-ON wait. This is
not System OFF and no battery-life estimate is inferred from the build.
Profiles are explicitly non-OTA and pair with `NoOta`.

The device builder disables automatic polling so `SensorApp` is the only
parent-poll owner.

## Boards

### Development kits

| board | MCU | status | action | sensor I²C |
|---|---|---|---|---|
| PCA10056 | nRF52840 | LED1 P0.13, active low | Button 1 P0.11 | P0.26/P0.27 |
| PCA10100 | nRF52833 | LED1 P0.13, active low | Button 1 P0.11 | P0.26/P0.27 |

The default profile uses the on-chip temperature source plus synthetic
humidity. `sensor-bme280` and `sensor-sht31` select external sensor adapters
and matching product profile composition. The `zigbee-bme280`, `zigbee-sht3x`
and `zigbee-sensor` crates come from
[`zigbee-rs-drivers`](https://github.com/faronov/zigbee-rs-drivers) as git
dependencies pinned by `rev`.

### UF2 boards

`examples/nrf52840-sensor-uf2` supports, one Cargo feature each:

- `board-promicro` (default): nice!nano-compatible ProMicro;
- `board-mdk`: Makerdiary MDK USB Dongle;
- `board-nrf-dongle`: Nordic PCA10059;
- `board-nrf-dk`: Nordic PCA10056 DK.

Each feature selects a board crate and a product linker layout. Preserve the
resident bootloader/SoftDevice regions and always package ELF → Intel HEX →
UF2; do not infer an address from a flat binary.

### Radio lab dongle

`tools/nrf52840-radio-lab` is a sniffer and raw-frame transmitter for a
PCA10059 that still has Nordic's Open USB DFU bootloader (not a UF2
bootloader). It is a test instrument, not a product image. See
[Sniffing & Frame Injection](../advanced/radio-lab.md).

## Persistence and identity

| product | application end | security journal |
|---|---:|---:|
| nRF52840 DK sensor | `0x000FE000` | `0x000FE000..0x00100000` |
| nRF52840 DK always-on End Device / router | `0x000FA000` | `0x000FE000..0x00100000` |
| nRF52833 DK (all roles) | `0x0007A000` | `0x0007E000..0x00080000` |

The router images keep their child-table and APS journals in a
product-owned 16 KiB `ROUTER_TABLES` region directly below the security
journal (`0x0007A000` on nRF52833, `0x000FA000` on nRF52840). All role images
of a product link the same map, so no role's code can overlap another role's
persistence; the linker asserts these boundaries.

The product constructs `SecurityStateJournal` over Embassy NVMC. FICR-derived
EUI-64 is checked before resume; a changed identity clears incompatible
persisted membership rather than using keys/counters under another address.

Nordic ECB hardware AES is token-owned. Both startup known-answer tests must
pass; production images do not silently fall back to software AES.

## Node roles

Each board has one example crate with one bin per role, following the
EFR32 Series 2 role template (see
[Soft-MAC porting](../advanced/soft-mac-porting.md#role-template-one-example-crate-per-board)).
The role features `sed`, `ed` and `router` are mutually exclusive.

| board | Sleepy End Device | always-on End Device | Router |
|---|---|---|---|
| nRF52833 DK (`examples/nrf52833-sensor`) | `nrf52833-sensor` (default) | `nrf52833-ed` | `nrf52833-router` |
| nRF52840 DK (`examples/nrf52840-router`, `examples/nrf52840-sensor`) | `nrf52840-sensor` crate | `nrf52840-ed` (default) | `nrf52840-router` |

The always-on End Device runs `AlwaysOnEndDeviceApp`; the router runs
`ParentRouterApp` over `NodeArchetype::ParentRouter`, so it routes, sends Link
Status, admits children and keeps their indirect frames.

### MAC and ACK path

The sensor and the nRF52840 `nrf52840-ed` images keep `NrfSoftMac`
(`SoftMacCore<NrfRadioPhy>`), which sends Imm-Acks from task context, without
CCA. That is fine for a sleepy device, which receives almost nothing
unsolicited. On an nRF52840 DK the ACK starts 205 to 211 µs after the frame
(more than 150 ACKs, measured by sniffer; the nominal turnaround is 192 µs).

The router and the nRF52833 always-on End Device enable the `zigbee-mac`
feature `nrf-isr-phy` and use `NrfIsrRadioPhy`:

```text
RADIO END ──PPI──▶ TIMER0 CAPTURE[2]          (rx_end)
END→DISABLE short ─▶ DISABLED IRQ              (classify, FP lookup)
ISR: CC[0] = rx_end + 129 µs
TIMER0 COMPARE[0] ──PPI──▶ RADIO TXEN ─READY→START short─▶ Imm-Ack on air
RADIO ADDRESS ──PPI──▶ TIMER0 CAPTURE[1]       (turnaround estimate)
```

The 129 µs delay is Nordic's `nrf_802154` budget for a 192 µs aTurnaroundTime:
40 µs TX ramp-up and 23 µs END-event latency. The ISR copies the frame into a
24-slot ring (128 B per slot) that the task drains through
`RadioPhy::receive`. A frame that arrives while the ring is full is not
acknowledged, so the sender retries it. When the ISR runs after the compare
deadline, it abandons the ACK and counts it in `acks_late`. A Data Request is
then dropped, too: the child heard no answer and polls again. The PHY reports
`hardware_auto_ack = true`.

Frame Pending follows the core's `PENDING = 0` model: `NrfRouterMac` is
`SoftMacCore<NrfIsrRadioPhy, Parent<8, 8, 0>>`, and the core arms a 16-entry
HAL source-match table (short and extended addresses) through
`RadioPhy::set_ack_frame_pending`; the ISR sets FP in the ACK to a Data
Request from a matching source. A Data Request whose ACK it built with
FP = 0 keeps that decision in bit 7 (reserved) of its ring slot's PHR byte
(`nrf_ack::committed_phr`), written after the ACK is armed so the check
never delays it; `receive` reports it as
`PhyRxFrame::acked_without_frame_pending` and the NWK keeps a frame queued
since for the child's next poll (host-tested and build-checked; no
hardware run yet).

`NrfRadioCounters` counts received frames, CRC errors, ring overflows, ACKs
sent, ACKs with FP, late ACKs, the turnaround estimate and TX results. The
new role bins log on the DK's VCOM UART (UARTE0, P0.06 TX, 115200 baud); the
routers print these counters every 60 s. The SED and `nrf52840-ed` images keep
defmt over RTT. The turnaround figure is an on-chip estimate from
TIMER0 captures, not an on-air measurement.

### Commissioning and recovery

Button 1 is product-mapped: a short press calls `request_commissioning()` (the
only automatic-search trigger, besides a power cycle, after a Leave without
rejoin), and a three-second hold commits the journal-aware factory reset.
After a Leave, the router waits 300 s or a Button 1 press before it searches
again.

The composition roots retry a step error such as a binding `NoAck` with a
bounded backoff (250 ms, up to 40 attempts) before treating it as fatal. A
freshly joined router may not yet have a route back to the coordinator.

### Role journals and switching roles

The security journal stores a role tag (`ROUTER = 0x5201` and
`END_DEVICE = 0x5202` on nRF52833; `ROUTER = 0x5401` on nRF52840). A role image
that finds a different tag clears the persisted membership and joins again.
The SED image predates role tags and does not check them, so leave the network
or factory-reset before you flash the SED over a router or ED.

These compositions use Embassy's pinned-nightly static task allocation. The
compiler emits storage for the actual main future; it no longer tries to
allocate that future from the insufficient default 4 KiB arena. The linker
also requires at least 16 KiB between static storage and the initial stack
pointer. This is a linked reserve, not a measured stack high-water mark.

## ZRHP network co-processor (nRF52840)

`examples/nrf52840-ncp` composes the shared `apps/ncp-coordinator` (ZRHP
v1, [host protocol](../advanced/host-protocol.md)) with
`products/nrf52840-ncp`: the same Trust Center coordinator with the Green
Power combo (Proxy Basic + sink, without the TempMaster: the nRF MAC has no
timed transmission) as the other NCPs, at full `ncp-capacity` (256 Trust
Center devices, 16-frame link window), on `NrfRouterMac` (the interrupt
PHY: Imm-Ack from the RADIO handler, hardware Frame Pending table) with
`pan-coordinator`, Nordic ECB AES (startup known-answer tests, no software
AES) and FICR `DEVICEID` as the EUI-64. ZRHP chip code 3.

```text
apps/ncp-coordinator (ZRHP dispatch, Trust Center port)
        ↓
products/nrf52840-ncp: layout, NV windows (partial erase), stores,
  UARTE0 ring / USB CDC-ACM transport, TX power, fatal record, WDT,
  status LEDs (PCA10059)
        ↓
boards/nrf52840-dk (VCOM pins, AT2401C) / gtw360 (UART, AT2401C) / pca10059 / mdk-usb-dongle / promicro
        ↓
zigbee_mac::nrf::NrfIsrRadioPhy (+ energy detection) / embassy-nrf
```

### Boards

| feature | board | host link | kept at the top of flash | application | NV journals | release image |
|---|---|---|---|---|---|---|
| `dk` (default) | nRF52840 DK (PCA10056) | UARTE0 on the J-Link VCOM, 1 Mbaud, no flow control | nothing (J-Link) | `0x00000..0xD8000` | `0xD8000..0x100000` | `.hex` |
| `dk-usb` | nRF52840 DK, "nRF USB" connector | USB CDC-ACM | nothing | `0x00000..0xD8000` | `0xD8000..0x100000` | `.hex` |
| `gtw360` | Geniatech GTW360 gateway (i.MX6ULL + nRF52840 + AT2401C); **untested**, [tester's guide](gtw360.md) | UARTE0 to the i.MX6ULL, 115 200 baud, no flow control | nothing (SWD) | `0x00000..0xD8000` | `0xD8000..0x100000` | `.hex` |
| `gtw360-mcuboot` | the same with the MCUboot of devbis/nrf-ncp release 2.9.2-20251110; **untested** | as `gtw360` | MCUboot `0x0..0xC000`; `0xF5000..` (slot trailer, that firmware's NVRAM) | `0x0C200..0x7EE00` | `0xCD000..0xF5000` | MCUboot `.bin` |
| `pca10059` | Nordic nRF52840 Dongle | USB CDC-ACM | MBR, nRF5 SDK open USB bootloader `0xE0000..`, MBR params, settings | `0x01000..0xB8000` | `0xB8000..0xE0000` | DFU `.zip`; probe: `-probe.hex` (+ `.hex`, application only) |
| `mdk-dongle` | Makerdiary nRF52840 MDK USB Dongle with the UF2 bootloader | USB CDC-ACM | MBR, UF2 bootloader `0xF4000..` | `0x01000..0xCC000` | `0xCC000..0xF4000` | `.uf2` (+ `.hex`) |
| `mdk-dongle-open` | Makerdiary nRF52840 MDK USB Dongle with the Open Bootloader (older units) | USB CDC-ACM | MBR, Makerdiary Open Bootloader (nRF5 SDK open USB bootloader) `0xE0000..`, MBR params, settings | `0x01000..0xB8000` | `0xB8000..0xE0000` | DFU `.zip`; probe: `-probe.hex` (+ `.hex`, application only) |
| `promicro` | nice!nano-compatible ProMicro / SuperMini | USB CDC-ACM | MBR + S140 `..0x26000` (disabled at boot), guard `0xF0000..`, Adafruit UF2 bootloader `0xF4000..` | `0x26000..0xC8000` | `0xC8000..0xF0000` | `.uf2` (+ `.hex`) |

The NV journals are the other NCPs' 160 KiB (security 2 × 16 KiB, Trust
Center 2 × 32 KiB, children, Green Power, APS tables and identity 2 × 8 KiB
each) on 4 KiB pages, directly below whatever the board keeps. An
application update never reaches them: J-Link with sector erase programs
only the image's pages, UF2 writes only the file's blocks, and the
PCA10059's stock open bootloader (nRF5 SDK, `NRF_DFU_SINGLE_BANK_APP_UPDATES`)
erases only the pages of the new image and keeps the 12 KiB below itself
(read from the SDK source; an update through the DFU has not been run on a PCA10059). The MDK dongle comes with
either bootloader (below, "Which bootloader?"); its two images differ only
in this map: the `mdk-dongle` journals (`0xCC000..0xF4000`) would lie over
an Open Bootloader at `0xE0000`. The opening policy is the
EFR32MG24 NCP's: a page start that is neither erased nor one of our record
magics erases the whole region (`Foreign`), a valid security record of
another role keeps its frame-counter limits and clears its keys
(`RoleChanged`). On the lab DK the previous zigbee-rs router journal at
`0xFE000` was found that way; the NCP kept its counter limits.

The journals erase a page in 2 ms `ERASEPAGEPARTIAL` slices instead of one
85 ms `ERASEPAGE`: the CPU stalls only for a slice, so the RADIO handler's
Imm-Acks and the UART DMA re-arm run between slices.

### Host link

**UART (DK).** UARTE0 on P0.06/P0.08 (RTS P0.05, CTS P0.07), received by
EasyDMA into a 16 KiB ring of two 8 KiB chunks that never stops
(`ENDRX→STARTRX` short; the RXSTARTED interrupt queues the other chunk,
with a whole chunk time to do it). TIMER1 counts `RXDRDY` through PPI
channel 0, so bytes reach the NCP as they arrive. A reader more than the
ring behind, or an interrupt that ran later than a chunk, drops the stream
and counts an overrun (`rx_overflow`); framing/parity/break errors are line
faults. Transmit is a 4 KiB ring sent by EasyDMA from the interrupt.
`SYS_SET_UART`: 115 200, 460 800 and 1 000 000 baud, with or without
RTS/CTS (921 600 is not offered: the UARTE's nearest setting is +2.1 %).

The J-Link OB on the DK (OB-SAM3U128-V2-NordicSemi, firmware of
2025-07-08, mass storage enabled) shapes the defaults; measured on Linux:

- it takes its UART rate from the host's line coding: the host opens the
  port at the NCP's rate (1 000 000 by default);
- **host → NCP USB transfers longer than one 64-byte packet are corrupted
  or lost**: mass-storage status blocks (`USBS…`) are spliced into the
  stream, or the whole transfer disappears. Writes of at most 64 bytes pass
  intact (2 KiB in 32-byte writes, byte-exact in the NCP's ring).
  `tools/zrhp-host --write-chunk 64` writes that way, and so does
  zigbee-rs-hub 0.5.0 or later (`write_chunk`, automatic on Linux only);
  other hosts either do the same or disable the probe's mass storage once
  (J-Link Commander, `MSDDisable`);
- with RTS/CTS the probe deasserts its RTS (the NCP's CTS) once its buffer
  towards a closed port is full and does not reassert it when the next host
  opens the port at the same rate, which blocks the NCP's output until the
  line coding changes. The default is therefore **no flow control**: the
  NCP never needs RTS (its DMA ring always has room and ZRHP credits bound
  the host) and the probe keeps up at 1 Mbaud;
- what the NCP sends while no host has the port open (retransmissions of
  what the last host did not acknowledge, keepalives, `RESET_REQ` retries)
  is partly kept: the next opener receives up to two 64-byte packets of a
  frame whose tail the probe dropped, already in the OS buffer when the
  open returns. A host that does not flush its input before `RESET_REQ`
  (spec 5.5) counts them as one bad frame per session; `tools/zrhp-host`
  flushes and then discards input until the line has been quiet for 20 ms.

SYS_ECHO floods (64-byte echoes, 16 in flight, 64-byte host writes): 38.5
KiB/s each way at 1 Mbaud with and without RTS/CTS, 17.3 KiB/s at 460 800
with RTS/CTS, no retransmission, no bad frame.

**UART (GTW360, untested).** The same driver on P0.14 (TX) and P0.16 (RX),
115 200 baud. RTS/CTS are not wired, so `SYS_SET_UART` with flow control
answers `UNSUPPORTED_COMMAND` instead of waiting for a CTS that never comes.
On the DK those two pins are LED2 and LED4; the image drives no LED and
leaves every pin it does not know as reset left it.

**USB CDC-ACM (`dk-usb` and the dongles).** `embassy-usb` on the USBD with
VBUS detection, pid.codes test VID/PID `1209:0001`, the EUI-64 as serial
number. Two executor tasks bridge the endpoints to 4 KiB pipes: OUT
packets wait for room (USB NAK flow control, nothing dropped), IN data
goes out in 64-byte packets with a zero-length packet after a full one.
Reported as transport 1, baud 0. **Lab-tested on the PCA10059**
(2026-12-10) and a **ProMicro** (2026-12-22, see
[Validation](#validation)); not run on the DK's nRF USB port or the MDK
dongles.

### Radio services

- `NWK_SET_TX_POWER`: the `RADIO.TXPOWER` steps −40, −20…−4 (4 dB), 0,
  +2…+8 dBm, rounded down; default +8 dBm (the boards' PCB/chip antennas
  are about 0–2 dBi, which keeps +8 dBm conducted below EN 300 328's
  10 dBm/MHz EIRP density). With the AT2401C (the DK add-on `fem-at2401c`,
  the GTW360; hardware-unverified) the range is antenna-referred and starts
  at its top: −18, +2, +6 dBm, capped there until the radiated spectrum has
  been measured (`RADIATED_MAX_OUTPUT_DBM`, see [Caveats](#caveats)). The DK
  add-on built with `fem-bench-power`, for a cable or a dummy load: also
  +10, +14, +18. A request of 0 dBm gives −18.
- `NWK_ENERGY_SCAN` and formation's channel choice use the PHY's energy
  detection (`EDSTART`, 128 µs iterations, `EDCNT`; `READY→EDSTART` and
  `EDEND→DISABLE` shorts, completion in the RADIO handler), reported as
  `4 × EDSAMPLE` (the LQI scale, −92 dBm + value / 4).
- `DIAG_GET_COUNTERS` group 2: `0x0201` (`tx_frames + tx_busy`), `0x0203`
  and `0x0207` from the RADIO handler's counters, and `0x0230`
  `mac_rx_retransmissions` from the MAC: an acknowledged data frame that
  its sender repeats with the same DSN within 500 ms because it missed the
  Imm-Ack is acknowledged again and dropped. Before, the repeat reached the
  NWK frame-counter check and was counted (`0x0304`) and logged as a
  replay; a CC2530 end device at the edge of the DK's range produced 55 of
  them in three hours.

### Status LEDs (PCA10059)

**Seen on hardware** (a PCA10059, 2026-12-10, as the zigbee-rs-hub ESP32-S31's USB-host NCP). The `pca10059` image shows the NCP's state
on the dongle's LEDs (Nordic nRF52840 Dongle User Guide, "Buttons and
LEDs": LD1 green P0.06; LD2 RGB red P0.08, green P1.09, blue P0.12; all
active low; `boards/nrf52840-pca10059`):

| LED | meaning |
|---|---|
| LD2 red | no ZRHP host session (port closed, host not negotiated, keepalive timeout) |
| LD2 blue | host session, no network running (before `NWK_FORM`/`NWK_INIT`, after a leave) |
| LD2 green | network up |
| LD2 white, blinking (250 ms on/off) | joining permitted (overrides green while open) |
| LD1 green flash | a radio frame received (valid FCS) or transmitted: 25 ms on, at least 40 ms dark between flashes, so traffic flickers instead of holding it on |

The state comes from the shared NCP loop's opt-in status hook
(`apps/ncp-coordinator` `status`: `NcpHooks::STATUS`, `status`,
`radio_activity`): the ZRHP session (`Ncp::host_ready`), the coordinator
port's network state and permit-join time, and the RADIO handler's
existing `rx_frames`/`tx_frames` counters
(`NcpPlatform::radio_frames`), compared once per loop pass. Nothing runs
in an interrupt: the loop's `poll` hook writes the GPIOs from the main task
(only on a change). A long synchronous step (a journal page erase,
formation) holds the LEDs for its duration. Before the loop starts (boot,
NV open) the LEDs are off. The other boards keep the no-op default (no
status derived, no counter read); the PCA10059 image is 676 B larger in
`.text` and 64 B in `.bss` than without it, the others 44 B and 32 B (the
loop's two state fields and the frame sum; `mdk-dongle` measured). In the resident bootloader,
LD2 pulses red as the bootloader sets it.

### Faults, watchdog, resets

- A panic or HardFault writes a three-word record (magic, code, complement)
  to `.uninit` and resets; the next boot reports `reset_reason` 6. A
  bootloader that reuses that RAM leaves no valid record, and the reset is
  then reported as software (2), never invented.
- `POWER.RESETREAS`: power-on 1, software 2, watchdog 3, lockup 6, reset
  pin or debugger 7. A resident bootloader may clear it first (reported as
  power-on).
- The WDT (4 s, paused while a debugger halts the CPU) runs on the DK, the
  GTW360, the PCA10059 and the MDK dongle with the Open Bootloader, fed by an executor
  task every 500 ms and by the flash windows between pages. The UF2 boards
  run without it: `SYS_RESET` mode 1 soft-resets into their UF2 bootloader
  (`GPREGRET` `0x57`), which a running WDT would reset again. The open
  bootloader enters DFU on a pin reset (the PCA10059's side button; the
  MDK: its button held while plugging in), which stops the WDT, so mode 1
  is a plain reboot there and on the DK.
- The reset handler paints the main stack with `0xCCCCCCCC` (cortex-m-rt
  `paint-stack`, after `__pre_init` has powered the RAM sections; the
  `.uninit` fault record lies below it). The NCP logs the boot's use and
  reports the high-water mark since boot in `DIAG_GET_COUNTERS` group bit
  6: `stack_high_water` (`0x0709`) and `stack_size` (`0x070A`).

### Size

Release images, 2026-11-30 (`nightly-2026-03-23`, `opt-level = "z"`, LTO):

| image | flash (incl. `.data`) | application window | static RAM | stack |
|---|---:|---:|---:|---:|
| `dk` (VCOM) | 464 280 B | 864 KiB | 185 892 B | 76 252 B |
| `dk-usb` | 474 536 B | 864 KiB | 175 332 B | 86 812 B |
| `pca10059` | 474 536 B | 732 KiB | 175 332 B | 86 812 B |
| `mdk-dongle` | 474 480 B | 812 KiB | 175 332 B | 86 812 B |
| `mdk-dongle-open` ¹ | 474 944 B | 732 KiB | 175 428 B | 86 716 B |
| `promicro` | 474 480 B | 648 KiB | 175 332 B (from `0x20002000`) | 78 620 B |

¹ 2026-12-01, with the MAC retransmission filter (`rx-retransmission-filter`);
the other rows predate it. Built the same way, the DK image grows from
464 176 B to 464 608 B flash and from 185 892 B to 185 988 B static RAM
(stack 76 156 B); about 80 B of the flash is the machine outliner
reshuffling, not new code.

Static stack gate (`tools/nrf52840-ncp-stack-gate.args`, every image): on
the DK image the worst task path is 33 184 B (boot: `Ncp::new_into`), the
serve loop 19 848 B, the resolved `dyn Future` polls 34 832 B, interrupts
912 B: a 41 KiB gap; CI requires 16 KiB for both the direct and the
resolved bound. Measured on the DK (stack paint): 33 064 B used by the
boot, unchanged after a 20 s echo flood, an energy scan and a permit join.

### Validation

Lab: an nRF52840 DK (PCA10056, nRF52840 `AAD0`) on a Linux PC, every
probe access through hwlab (`jlinknative`: flash backup read twice,
programming through the NVMC registers, reset, memory reads). Level:
**lab-tested** for the `dk` VCOM image (including a joined end device and
a 2 h soak) and the `pca10059` and `promicro` images (below); the other USB
images, the FEM and the MDK dongles are **build/layout-tested** only.

| check | result |
|---|---|
| ZRHP session (`tools/zrhp-host`, 1 Mbaud) | negotiate, `SYS_GET_INFO` (chip 3, transport 2, 1 000 000 baud), echo, status; five reconnects in a row |
| flood | 12 280 echoes in 20 s, 38.4 KiB/s each way, 0 retransmissions, 0 bad frames |
| formation | `NWK_FORM` over channels 11–26: energy scan, the quietest channel (−90 dBm), a random PAN; permit join opened and closed |
| energy scan | `NWK_ENERGY_SCAN` 16 channels: −35…−90 dBm, matching the neighbourhood's Wi-Fi |
| reset/resume | hwlab reset, `NWK_INIT`: same PAN/channel, NV preserved, frame counters advanced to the next reservation |
| update keeps the network | the release `.hex` programmed over a commissioned NCP: network resumed, counters advanced |
| Linux hub (zigbee-rs-hub 0.4.4, `--backend zrhp --baud 1000000`) | adopted the network, backup, `network/reset` (a new network), permit join, energy and active scans (three neighbour PANs), `set_tx_power` 5 → applied 5, diagnostics |
| watchdog | running (4 s) through all of the above without a reset |
| stack paint | `stack: 33064 of 76252 B used by the boot`; `0x0709` = 33 064 and `0x070A` = 76 252 after the flood (32.5 KiB/s each way with 64-byte echoes, 0 bad frames), the energy scan and the permit join |
| link errors | the host link counted one bad frame in each `smoke` session, outside the floods (whose deltas were 0): the head of a frame retransmitted after the previous host exited, held by the J-Link and read before a flush (`zrhp-host` did not flush on open). With the flush and drain: 0 bad frames in 5 sessions, after a flood and after an NCP reset (64–128 stale bytes discarded at each open); the NCP's `rx_bad_frame` (`0x0113`) did not change across sessions |

A device through the NCP, 2026-12-01 (same DK and PC, the Linux hub of
zigbee-rs-hub PR #129 at `0b27b3e6`, `--backend zrhp --baud 1000000`; a TI
CC2530 end device with the cc2530-zigbee firmware; a separate nRF52840
sniffer decrypting with the network key):

| check | result |
|---|---|
| hub takes the network over | an empty data directory adopted the NCP's network |
| join | beacon 4.7 ms after the Beacon Request, association, Transport Key, Device_annce (on a BDB primary channel: the device scans only those) |
| TC link key | Request Key → Transport Key → Verify Key → Confirm Key `SUCCESS`; End Device Timeout accepted |
| interview, reporting, command | descriptors and Basic read, binds and Configure Reporting accepted, reports every 10 min, Identify answered; a hub bug marked the first interview `partial` (zigbee-rs-hub #141) |
| Imm-Ack timing | the same end-of-frame-to-ACK time as the CC2530's own hardware auto-ACK in the same capture (both 256 µs median by the sniffer's timestamps, which add a constant to the nominal 192 µs), 1 599 ACKs in the soak |
| rejoin, ageing, leave | two secured rejoins accepted with the same address; the 2 min End Device Timeout aged the child out once (it had lost its parent), it rejoined by itself; Mgmt_Leave delivered through the indirect queue and the child removed |
| channel change | three changes, back to the first channel (`nwk_update_id` 3) |
| hub restart | same NCP instance resumed; `NWK_INIT` floors moved the NWK counter forward by about 10 000 |
| soak | 2 h 20 min: no NCP reset (uptime monotonic), 0 host-link retransmissions or link drops, ~28 700 frames each way, stack high water 33 064 of 76 252 B unchanged, the device available throughout (polls every 6 s, longest gap 18 s) |

At the device, 96.7 % of its polls and 95.5 % of its data frames were
acknowledged by the NCP, but only 66 % of the NCP's frames by the device
(that Zigbee channel shares the air with the lab's Wi-Fi channel); not attributed to
either side without a reference coordinator.

PCA10059 over USB CDC-ACM, 2026-12-10 (`pca10059` image, installed with
`nrfutil nrf5sdk-tools dfu usb-serial` through the dongle's Open DFU
bootloader): it enumerated as `nRF52840-Dongle-NCP` (1209:0001) and
`hubctl probe` brought up a ZRHP session. As the USB-host NCP of a
zigbee-rs-hub ESP32-S31 it formed a network, resumed after restarts and
after an unplug/re-plug, and a sleepy ESP32-C5 joined through it; its LEDs
showed the NCP status ([Status LEDs](#status-leds-pca10059)). Before the
RAM-origin fix (application RAM after the MBR's 8 reserved bytes) the same
image never enumerated.

ProMicro over USB CDC-ACM, 2026-12-22 (nice!nano-compatible board, Adafruit
UF2 bootloader 0.10.0, S140 6.1.1; the NCP 0.1.11 `.uf2` of the
`ncp-v0.1.11` release copied to the UF2 drive, SoftDevice and bootloader
kept; zigbee-rs-hub 0.7.3 on Linux x86_64):

| check | result |
|---|---|
| USB | enumerates as a CDC-ACM port on macOS and Linux |
| detection | the hub finds the NCP with `backend = "auto"` (EZSP probe, then ZRHP) |
| network | active scan, energy scan, formation, backup |
| hub restart | the network resumed in 59 ms |
| host link | 21,922 API-to-NCP requests in 30 min without an error (median 23 ms, p99 45 ms) |
| sleepy device | an IKEA STYRBAR joined and was interviewed in about 16 s (its definition fetched on demand); its on/off and brightness buttons arrive |
| USB unplug/re-plug | the port reopened after 3.8 s, session up and network resumed about 0.2 s later, the joined child kept; button presses arrived within seconds |

Not tested on the ProMicro: range, many devices, a soak of more than a day,
an NCP update through the hub, boards with S140 7.x (the image does not fit
them, see [Build and install](#build-and-install)).

Open hardware gates: USB CDC-ACM on the DK's nRF USB port and the MDK
dongles, the MDK dongle's DFU (Open Bootloader) and UF2 installs, an update
through the PCA10059's DFU that keeps the journals, the AT2401C front end, a watchdog and a fatal-record reset, an
NCP firmware update with a joined device, and a channel change with a
sleepy child joined.

### Build and install

```bash
cd examples/nrf52840-ncp
cargo +nightly-2026-03-23 build --release --locked                     # DK, VCOM
cargo +nightly-2026-03-23 build --release --locked --no-default-features \
  --features pca10059 --target-dir target/pca10059                     # or dk-usb, mdk-dongle, promicro
python3 ../../tools/ncp-release/nrf_release.py package --board pca10059 \
  --elf target/pca10059/thumbv7em-none-eabihf/release/nrf52840-ncp \
  --stem zrhp-ncp-nrf52840-pca10059 --out out
```

- **DK:** program the `.hex` with J-Link (`nrfjprog --program FILE.hex
  --sectorerase --verify --reset`, J-Flash or `probe-rs download --chip
  nRF52840_xxAA`); `--chiperase` also wipes the network. The host opens the
  J-Link VCOM at 1 000 000 baud, no flow control, and writes at most 64
  bytes per USB transfer: `tools/zrhp-host --write-chunk 64`, or
  zigbee-rs-hub 0.5.0 or later with its `write_chunk` serial option. The hub
  chooses 64 by itself only on Linux (the J-Link's `/dev/serial/by-id` name
  or USB vendor `0x1366`); elsewhere set `--write-chunk 64` (`write_chunk =
  64`, `ZRH_WRITE_CHUNK=64`). For any other host, disable the probe's mass
  storage once: J-Link Commander (`JLinkExe`), `MSDDisable`, then
  power-cycle the DK; the "JLINK" drive disappears and transfers of any
  length pass. `MSDEnable` restores it.
- **GTW360:** an ST-Link and OpenOCD, after a backup and a mass erase (it
  removes devbis's MCUboot): the [tester's guide](gtw360.md), with the way
  back. The regulators stay LDO: the board does not start with the DC/DC on.
  Or, with devbis's MCUboot on the chip, the `gtw360-mcuboot` `.bin` over the
  gateway's own UART, without a probe (below).
- **PCA10059:** press the side RESET button (red LED pulses), then
  `nrfutil dfu usb-serial -pkg FILE.zip -p PORT` (or nRF Connect
  Programmer). The package is unsigned, for the stock open bootloader.
  With a debug probe on the SWD pads, see "Debug probe on an Open
  Bootloader board" below.
- **MDK dongle:** check which bootloader it has first (below), then:
  UF2 bootloader: copy `zrhp-ncp-nrf52840-mdk-dongle-*.uf2` to its drive (a
  host can also send `SYS_RESET` mode 1 to enter it); Open Bootloader:
  `nrfutil dfu usb-serial -pkg zrhp-ncp-nrf52840-mdk-dongle-open-*.zip -p
  PORT` (a debug probe: below). Do not program the other variant's image
  with a debug probe: `mdk-dongle` over the Open Bootloader puts the
  network journals on the bootloader, `mdk-dongle-open` over the UF2
  bootloader leaves the journals where an update to the UF2 image would not
  find them.
- **ProMicro:** double-tap RESET and open `INFO_UF2.TXT` on the UF2 drive:
  it must name SoftDevice **S140 6.x** (tested with 6.1.1). Then copy the
  `.uf2` to the drive. **Do not install this image on a board with S140
  7.x**: applications start at `0x27000` there, this image at `0x26000`. A
  host can also send `SYS_RESET` mode 1 to enter the bootloader.
- **Debug probe on an Open Bootloader board** (`pca10059`,
  `mdk-dongle-open`): program `*-probe.hex` (`nrfjprog --program
  FILE-probe.hex --sectorerase --verify --reset`), never the bare `.hex`.
  The open bootloader (nRF5 SDK 15.2) starts an application only if its
  settings page (`0xFF000`, version 1) marks bank 0 valid with the
  application's size and CRC-32, and checks that CRC at boot. A DFU writes
  the page; a probe does not, so the bare `.hex` leaves the board in the
  bootloader. `*-probe.hex` adds that page and its backup in the MBR
  parameter page (`0xFE000`), the same bytes as `nrfutil settings generate
  --family NRF52840 --application FILE.hex --application-version V
  --bootloader-version 0 --bl-settings-version 1 settings.hex` followed by
  `mergehex` (`V`: the release as `0xMMmmpp`, as in the DFU package).
  Sector erase keeps the bootloader and the network journals. Not yet run
  on hardware.

#### GTW360 behind devbis's MCUboot (`gtw360-mcuboot`)

`tools/ncp-release/mcuboot_image.py` builds the image that bootloader
accepts: a 512-byte header, SHA-256, key hash and an ECDSA-P256 signature with
MCUboot's public development key `root-ec-p256.pem`. That is integrity, not
authenticity, and no substitute for the release signature. The bootloader
itself is not in our releases.

- **Flash map** (compiled into that bootloader; the partitions in the
  repository's `mcuboot.overlay` are not what was built): MCUboot
  `0x0..0xC000`, primary slot `0xC000..0x81000`, secondary `0x81000..0xF6000`,
  then the ZBOSS NVRAM and settings. The application may take 470 016 B: the
  slot minus the header, 512 B of TLVs, the trailer sector and the sector
  swap-using-move needs. The full NCP is larger, so this variant compiles
  informational log messages out.
- **The journals lie in the secondary slot**, `0xCD000..0xF5000`, below its
  trailer sector. MCUboot decides on a swap by the 16-byte magic at the ends
  of the slots alone (`boot_swap_type_multi`); without it the secondary slot
  is neither validated nor erased, whatever is in it. An upload through the
  serial recovery writes the slot it names, the primary one by default. The
  ZBOSS NVRAM above stays intact for the way back.
- **Hand-over** (`mcuboot.rs`): that MCUboot starts the image with interrupts
  masked, VTOR at its own table, LFCLK running, `DCDCEN0` set and the DK's
  UART0 pins configured. The image sets VTOR in `__pre_init` and undoes the
  rest before `embassy-nrf` starts.
- **Checked in an emulator** (`tools/ncp-release/gtw360-mcuboot-emu`,
  Unicorn): the bootloader's own binary boots the image, which reaches its
  first ZRHP frame at 115 200 baud; random bytes over the whole secondary
  slot and the ZBOSS areas; every byte value over the journals; uploads through the real
  serial recovery there and back; a power cut early and late in an upload;
  the entry pin ignored after a software reset; the front-end trims copied from
  FICR right after the RADIO's power cycle. `guide.py` there types the
  commands of the tester's guide into busybox's shell, with a power cut in the
  middle of the upload. The radio, timing and
  electrical behaviour are not covered, and neither is a real gateway.

#### Which bootloader? (MDK dongle)

Makerdiary shipped the nRF52840 MDK USB Dongle with the Open Bootloader
(Nordic's nRF5 SDK open USB bootloader) on older units and with a UF2
bootloader on newer ones, and either can be replaced by the other. Hold the
dongle's button while plugging it in, then look at what appears:

| | UF2 bootloader → `mdk-dongle` | Open Bootloader → `mdk-dongle-open` |
|---|---|---|
| host sees | a USB mass-storage drive with `INFO_UF2.TXT` (bootloader name and version), `CURRENT.UF2` (the application) and `INDEX.HTM` | a serial port (CDC ACM), USB `1915:521F` "Open DFU Bootloader"; no drive |
| Linux | `lsblk`: a new `sd?` with a FAT volume | `lsusb` lists `1915:521f`; typically `/dev/serial/by-id/usb-Nordic_Semiconductor_Open_DFU_Bootloader_*` |
| LED | as the UF2 bootloader sets it | the red LED breathes |
| install | copy the `.uf2` to the drive | `nrfutil dfu usb-serial -pkg FILE.zip -p PORT` |

Keep a copy of `INFO_UF2.TXT` and `CURRENT.UF2` before an install on a UF2
unit. The open bootloader cannot be read back over DFU. Running firmware
can be told apart too: an image that enters the bootloader by `GPREGRET`
`0x57` (`SYS_RESET` mode 1 of the `mdk-dongle` image) shows the UF2 drive,
the `mdk-dongle-open` image never does.

The web flasher installs ESP images only; the release lists these images
under `nrf_images`.

## RF front-end modules (PA/LNA)

> **Status: hardware-unverified.** The register plan, its event sequences
> (transmit, receive, Imm-Ack turnaround, CCA, energy detection, forced
> disable, shutdown), the power split and the level correction are
> host-tested; both nRF52840 role images and the GTW360 NCP build with a FEM
> in CI. No board with a FEM has run this code. Do not treat it as a
> supported radio configuration until the hardware gates below pass.

The `zigbee-mac` feature `nrf-fem` adds `NrfFem` and the `NrfFemPhy`
decorator. `NrfFem` drives an external front-end module with CTX (PA
enable) and CRX (LNA enable) lines, for example an AT2401C, an RFX2401C or a
SKY66112-11 in two-pin mode. An optional third line (CSD, PDN or
chip-enable) can be added. A PA-only single-pin variant is also available.
`NrfFemPhy` wraps either nRF PHY (`NrfRadioPhy` or `NrfIsrRadioPhy`). Each
PHY changes in one line: the LQI of a received frame goes through
`nrf_lqi`, which is the unchanged `lqi::nrf_from_hardware` without the
feature. The ISR PHY also gets FEM-only hooks (`arm_fem`, `disarm_fem`), and
both PHYs drop the FEM's lines where they force the RADIO to DISABLED. With
the feature off none of it is compiled. The decorator itself is
platform-independent (`zigbee_mac::fem_phy::FemPhy` over the `FemControl`
trait) and host-tested with a mock PHY.

### Configuration

Responsibilities follow the usual layering:

| layer | owns | AT2401C example |
|---|---|---|
| part (`boards/at2401c`) | active levels, PA/LNA gain, settle times, shared by every board that fits it | active high, PA 22 dB, LNA 5 dB, CTX 23 µs, CRX 5 µs |
| board (`nrf52840-gtw360`; `nrf52840-dk`, feature `fem-at2401c`) | pins | CTX P1.04, CRX P1.02 |
| product (`nrf52840-router-product`, `nrf52840-ncp-product`) | regulatory output cap, default output | `MAX_OUTPUT_DBM = 6`; `DEFAULT_OUTPUT_DBM = 6`; `fem-bench-power` (DK only): 18 for both |
| composition (`src/fem.rs` of `examples/nrf52840-router` and `examples/nrf52840-ncp`) | GPIOTE/PPI channel reservation, wrapping | GPIOTE 6/7, PPI 16–19 |

The example mirrors devbis/nrf-ncp's `nrf52840dk_nrf52840.overlay`
(`skyworks,sky66112-11` with `rx-gain-db = <5>`). The values that overlay
leaves unset are the SKY66112-11 binding defaults. Build either role with
`--features fem-at2401c`:

```rust
let fem = NrfFem::two_pin(
    FemParams {
        tx_gain_db: 22,
        rx_gain_db: 5,
        pa_settle_us: 23,
        lna_settle_us: 5,
        max_output_dbm: 6,
        default_output_dbm: 6,
    },
    FemLine::new(p.P1_04, true),   // CTX, active high
    FemLine::new(p.P1_02, true),   // CRX, active high
    None,                          // optional PDN/CSD line
    p.GPIOTE_CH6,
    p.GPIOTE_CH7,
    [p.PPI_CH16.degrade(), p.PPI_CH17.degrade(), p.PPI_CH18.degrade(), p.PPI_CH19.degrade()],
)?;
// `phy`: NrfRadioPhy or NrfIsrRadioPhy with its AES engine installed.
let mac = NrfFemPhy::new(phy, fem).into_parent_mac()?; // or into_soft_mac()
```

The MAC types are `NrfFemRouterMac`, `NrfFemIsrSoftMac` and
`NrfFemSoftMac`. `NrfFemPhy::inner()` reaches the wrapped PHY, and
`counters()` is forwarded for the ISR PHY.

The GPIOTE and PPI channels are Embassy singletons, so no other driver can
claim them. Only configurable PPI channels 0–19 are accepted. The ISR PHY's
pre-programmed channels 20, 26 and 27 stay reserved, and only the FORK of
channel 20 is used. The constructor rejects:

- a shared pin or channel, or an invalid channel;
- a gain above 40 dB;
- a cap below the lowest achievable output (radio −40 dBm plus the PA gain);
- a default output outside the achievable range;
- a PA settle time above 40 µs;
- an LNA settle time above 16 µs;
- a second FEM on the same radio.

### Pin timing

The RADIO's own events switch the PA and LNA through PPI and GPIOTE task
channels. The CPU never times them, so interrupt latency does not move
them.

```text
RADIO CCAIDLE  ─PPI a─▶ CTX on  + FORK CRX off   CCA clear; the SHORT starts TXEN
TIMER0 CC[0]   ─PPI 20─▶ TXEN   + FORK CTX on    ISR PHY Imm-Ack, at the TXEN instant
RADIO PHYEND   ─PPI b─▶ CTX off                  last TX bit on air
RADIO RXREADY  ─PPI c─▶ CRX on  + FORK CTX off   receiver ramped up
RADIO DISABLED ─PPI d─▶ CRX off                  any path to DISABLED

CCA-gated data TX:
  RXEN ─▶ RXRU ─RXREADY─▶ CCA (128 µs) ─CCAIDLE─▶ TXRU (40/130 µs) ─▶ frame ─PHYEND─▶ DISABLED
  CRX  ________/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\______________________________________________
  CTX  __________________________________/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\_________

Imm-Ack after RX (ISR PHY):
  frame ─END→DISABLE─▶ DISABLED … CC[0]: TXEN ─TXRU 40 µs─▶ ACK ─PHYEND─▶ DISABLED ─▶ RXEN
  CRX  ‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\_______________________________________________________________/‾
  CTX  ______________________________/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\_____________________
```

- **PA lead.** CTX rises when TX ramp-up starts, either at CCAIDLE or at the
  TXEN compare. That gives 40 µs before the first preamble symbol with the
  ISR PHY's fast ramp-up, and 130 µs with Embassy's default ramp-up. Both
  exceed the SKY66112-11 `ctx-settle-time-us` default of 23 µs.
- **PA off.** CTX falls at PHYEND or RXREADY. It does not fall at DISABLED:
  the RX→TX switch of a CCA transmission passes through DISABLED after
  CCAIDLE, and the ISR PHY already handles that intermediate DISABLED event.
  A transmission cut short (cancelled, timed out, a stalled Imm-Ack) has no
  PHYEND: both PHYs drop both lines in software wherever they force the
  RADIO to DISABLED, after it is DISABLED and before it starts again.
  Nothing drops the lines after a transmission that merely failed: on a busy
  channel the ISR PHY is receiving again before the task sees the error, and
  the LNA rises only at RXREADY, so a drop at that point left the receiver
  deaf until its next start (up to 2026-12, found by review).
- **LNA lead.** CRX rises at RXREADY, which is also when the receiver starts
  listening (`RXREADY→START`, `RXREADY→CCASTART`), so the lead is zero.
  During the CRX settle time (5 µs default, 16 µs accepted), a frame whose
  preamble started just before can lose up to one of its eight preamble
  symbols. With the ISR PHY, an ACK expected after a transmission arrives
  more than 100 µs after RXREADY, so it is not affected.
- **Turnarounds.** Every RX↔TX path drops the other line in hardware: RX→TX
  through the CCAIDLE fork, and TX→RX through the RXREADY fork. Both
  directions also pass through DISABLED or PHYEND. CTX and CRX are never
  driven active together.
- **Reset, panic, halt** (NCP images). Both lines are driven low by the
  last instructions of `__pre_init`, microseconds after any reset and before
  the stack painting, the clocks and the UICR; until then the pins float.
  A panic, a HardFault, a halt and a host's `SYS_RESET` call
  `nrf_fem_shutdown` first: PPI channels off, PA and LNA off, RADIO
  disabled.
- **Sleep.** `NrfFemPhy::sleep` (and `enter_low_power_idle` on the
  Embassy PHY) lets the wrapped PHY disable the RADIO, then drives both
  lines inactive and releases PDN. PDN is asserted again by `wake()` or by
  the next transmit or receive. The RX ramp-up of at least 40 µs that
  follows covers the PDN settle time.

### Antenna-referred values

- **TX power.** `phyTransmitPower` is the requested antenna output. The PHY
  caps it at `max_output_dbm` and programs the highest radio step that does
  not exceed `requested − tx_gain_db`, as Nordic MPSL's power split does (−30
  is not a step: Nordic deprecated it as an alias of −40). It
  then reports `{requested, radio, antenna, capped}` through `NrfFem::tx_power()`
  and in the log. `PhyCapabilities` advertises the antenna-referred range,
  up to the highest step within the cap.
  From the attachment on the radio is at the default's split; the MAC starts at `default_output_dbm`, and MLME-RESET restores it
  (`RadioPhy::default_tx_power_dbm`, which defaults to the
  `DEFAULT_TX_POWER_DBM` constant for every other PHY).

  | requested | radio | antenna (AT2401C example) |
  |---:|---:|---:|
  | 6 (default) | −16 | 6 |
  | 20 | −16 (capped at 6) | 6 |
  | 4 | −20 | 2 |
  | 0 | −40 | −18 (−20 would give +2) |
  | −30 | −40 | −18 (lowest achievable) |

- **LQI.** The Nordic ED/LQI byte (1 dB per unit,
  `P = ED_RSSIOFFS + value`) has the LNA gain removed before the
  `×4` IEEE mapping, in both PHYs.
- **CCA.** The ISR PHY's energy-detect CCA threshold (0x14) is raised by the
  LNA gain, so the busy level at the antenna does not change. The Embassy
  PHY uses carrier-sense CCA, which has no threshold.
- **ED.** `NrfFemPhy::energy_detect` subtracts `4 × rx_gain_db` from the
  ISR PHY's result on the IEEE scale (a saturated 255 stays 255). The LNA is
  on for the whole measurement (RXREADY to EDEND).
- **RSSI.** Neither nRF PHY measures per-frame RSSI (`rx-rssi` reports −128).
  `zigbee_mac::fem::rssi_at_antenna` is the RSSI correction to use when
  per-frame RSSI is added.

### Caveats

- **Regulatory.** `max_output_dbm` is a product decision. In the EU the
  tighter limit of ETSI EN 300 328 (V2.2.2) is not the 20 dBm EIRP in all
  (4.3.2.2.3) but the 10 dBm EIRP in any 1 MHz (4.3.2.3.3), about 11.5 dBm
  in all for the O-QPSK spectrum. The GTW360 and the DK's add-on are
  therefore capped at 6 dBm. The feature `fem-bench-power` (DK add-on, NCP
  and router example) raises cap and default to 18 dBm, which exceeds that
  density: for a cable or a dummy load, never with an antenna. Re-derive the cap for the real antenna,
  cable loss and target market, and measure. The PA gain is a datasheet
  figure, not a calibration.
- **Not driven.** SKY66112-11 CPS, CHL and ANT_SEL are not driven; strap
  them in hardware. nRF21540 needs SPI/GPIO gain control and PDN timing, so
  it is not supported.
- **Factory trims.** From date code 2139 on, the nRF52840 needs its trims
  for a front end copied from FICR into the RADIO after every power cycle
  (Nordic's configuration \[254\]; \[255\] on the nRF52833). Without them the
  adjacent-channel emissions may be too high and the LNA may worsen
  blocking. Both PHYs do it in `nrf-fem` builds, before the RADIO is first
  enabled; where FICR has no trims nothing is written.
- **`CCAIDLE→STOP`.** The product specification requires this short wherever
  `CCAIDLE→TXEN` is used. The ISR PHY sets it in `nrf-fem` builds. It moves
  no edge of the lines: no event the plan listens to comes from STOP. Builds
  without a front end keep the configuration they were proven with, which
  lacks it, as Nordic's own `nrf_802154` driver does. So does the Embassy
  PHY, with or without a front end: embassy's `try_send` writes the shorts
  and starts the CCA in one go (issue #133).

### Size

Measured on 2026-11-19 with release builds from the same worktree path
(`nightly-2026-03-23`). The flash figure is the `.bin` size. The RAM figure
is `.bss`, which holds the larger MAC futures and the `NrfFem` state.

| image | flash without FEM | with `fem-at2401c` | RAM (`.bss`) |
|---|---:|---:|---:|
| `nrf52840-router` (ISR PHY) | 394,108 | 399,284 (+5,176) | +188 |
| `nrf52840-ed` (Embassy PHY) | 228,440 | 233,272 (+4,832) | +348 |

Without the feature, the nine nRF images below are byte-identical to
master `370ef47` when built from the same path:

- `nrf52840-ed`, `nrf52840-router` and `router-core`;
- `nrf52840-sensor` default and BME280;
- `nrf52833-sensor` SED, ED and router;
- the ProMicro UF2 image.

Builds from two different paths, even of equal length, are not comparable:
the path-dependent crate hashes change symbol order.

### Hardware gates still open

1. A tester's run on a GTW360 ([guide](gtw360.md)): energy scan (LNA), active
   scan (PA and LNA), a device joining at 1 m (Imm-Ack turnaround), range at
   +6 dBm, against the previous firmware or a second stick.
2. Measure conducted output power and the adjacent-channel spectrum at the
   default and capped settings.
3. Measure RSSI/LQI and receive sensitivity against a reference, with and
   without the FEM.
4. Measure SED sleep current with the lines idle and PDN released.
5. Run an Imm-Ack turnaround sniffer capture and a full commissioning,
   interview and reporting cycle with the FEM fitted.

## Build

All Nordic images use `nightly-2026-03-23`:

```bash
cd examples/nrf52840-sensor
cargo +nightly-2026-03-23 build --release --locked
cargo +nightly-2026-03-23 build --release --locked --features sensor-bme280
cargo +nightly-2026-03-23 build --release --locked --features sensor-sht31

cd ../nrf52833-sensor
cargo +nightly-2026-03-23 build --release --locked          # SED
cargo +nightly-2026-03-23 build --release --locked --no-default-features --features ed
cargo +nightly-2026-03-23 build --release --locked --no-default-features --features router

cd ../nrf52840-router
cargo +nightly-2026-03-23 build --release --locked          # always-on End Device
cargo +nightly-2026-03-23 build --release --locked --no-default-features --features router
# AT2401C front-end add-on (hardware-unverified), either role:
cargo +nightly-2026-03-23 build --release --locked --features fem-at2401c
cargo +nightly-2026-03-23 build --release --locked --no-default-features --features router,fem-at2401c
# On a cable or a dummy load only, up to +18 dBm: fem-bench-power instead of fem-at2401c

cd ../nrf52840-sensor-uf2
cargo +nightly-2026-03-23 build --release --locked   # board-promicro
cargo +nightly-2026-03-23 build --release --locked \
  --no-default-features --features board-mdk
```

Measured release images on 2026-09-06, before the move to `SoftMacCore`:

| image | bytes | former regression budget |
|---|---:|---:|
| nRF52840 default / BME280 / SHT31 | 224,472 / 231,792 / 228,216 | 225,280 / 245,760 / 241,664 |
| nRF52833 default / BME280 / SHT31 | 224,464 / 231,784 / 228,208 | 225,280 / 245,760 / 241,664 |
| nRF52840 always-on End Device | 210,072 | 253,952 |
| UF2 ProMicro / MDK / PCA10059 / DK | 222,968 / 222,848 / 224,536 / 224,552 | 237,568 each |

The `SoftMacCore` port reduced sensor flash by 352–724 B and router flash by
636 B; see the MAC unification section of the
[firmware-size chapter](../advanced/firmware-size.md). The former budgets are
historical comparisons, not enforced thresholds.
CI still measures image bytes and checks physical memory limits, product
partition symbols, hardware-AES symbols, and role-specific symbol removal.

## Validation

Hardware runs on 2026-11-01 used an nRF52833 DK and a Home Assistant ZHA
coordinator (the lab ZHA network). Session IDs refer to hwlab VCOM
captures.

| image | level | evidence |
|---|---|---|
| `nrf52833-router` | lab-tested | `2026-11-01T103106Z-nrf52833-router-join`, `…103819Z-nrf52833-router-stability`, `…105237Z-nrf52833-router-v4-stability` |
| `nrf52833-ed` | lab-tested | `2026-11-01T110833Z-nrf52833-ed-join`, `…111210Z-nrf52833-ed-identify-after-reset`, `…111329Z-nrf52833-ed-leave` |
| `nrf52833-sensor` (SED) | lab-tested | ZHA side only (defmt RTT was not captured): joined with MAC capabilities 0x80, interviewed, reported at 11:31:20Z, seen again at the same address at 11:33:46Z after a reset |
| `nrf52840-router`, `nrf52840-ed` | build/layout-tested | no nRF52840 hardware run |

Router results:

- It joined, ZHA completed the interview, and ZHA lists it as a Router.
- It answered Mgmt_Lqi and Mgmt_Rtg with 13–14 neighbours.
- It resumed after reset on the same short address without a rejoin.
- It stayed up for 13 minutes (`v4-stability`) without a reset.
- The TIMER0 turnaround estimate was a constant 172 µs. There were 0 late
  ACKs in 10,541 received frames.
- The 24-slot ring overflowed on 7.9% of frames: none in the first two
  minutes, and 4.2% outside a permit-join burst.
- A third-party End Device associated through the router. The association
  response went out indirectly with FP set, and Update-Device reached the
  Trust Center. The child then failed to authenticate because the forwarded
  Transport-Key got a MAC NoAck. A complete child join through an nRF router
  is still open.

The always-on End Device joined through a ZHA router, and ZHA completed the
interview (`EndDevice`, MAC capabilities 0x8C). It answered Identify both
before and after a reset, resumed without a rejoin, and handled a ZHA remove
with Leave and a journal reset.

The SED joined through a ZHA router and exposed Basic, Power
Configuration, Identify, Temperature and Humidity on endpoint 1. Humidity
stays unknown on the DK because no humidity sensor is fitted. ZHA received
a periodic temperature report at its own 900 s maximum interval. After a
probe reset, ZHA saw the device again on the same short address, and the
device was not interviewed again.

The turnaround figure is an on-chip estimate. On-air ACK timing has not been
confirmed with a sniffer. Low-power current for the SED has not been
measured.
