**English** | [Русский](host-protocol.ru.md)

# Host ↔ Coordinator Protocol (ZRHP v1, design draft)

> **Status: v1 specification, partly implemented. The user's decisions of
> 2026-11-18 are applied (section 16).** The shared crate `zigbee-zrhp`
> (step 1 of section 15) implements the framing, the link layer and every
> message and record codec, and passes all vectors (host-tested and fuzzed).
> The NCP (`apps/ncp-coordinator`, composed by the ESP32-H2/C6, ESP32-S31,
> nRF52840, EFR32MG24 and CC2652P7 images) implements the subset listed in
> [`apps/ncp-coordinator/README.md`](https://github.com/faronov/zigbee-rs/blob/master/apps/ncp-coordinator/README.md).
> It is lab-tested, with different depth per board; each formed a network
> and resumed it with forward-only frame counters. Beyond that: ESP32-H2
> (Thread BR board) a device join with unique TCLK and backup/restore;
> ESP32-C6 the session only; nRF52840 DK a device join with unique TCLK, a
> soak and the Linux hub; PCA10059 a sleepy end device's join; ESP32-S31 a
> Router join with unique TCLK; EFR32MG24 BRD4187A a Router join with
> unique TCLK and backup/restore. The CC2652P7 image is build-only. See the
> README's [hardware status](https://github.com/faronov/zigbee-rs/blob/master/apps/ncp-coordinator/README.md#hardware-status) and the platform guides. Parts of
> the hardware gates of 14.6 have been run; none is recorded as passed in
> full. The zigpy library
> ([`faronov/zigpy-zrhp`](https://github.com/faronov/zigpy-zrhp)) is tested
> against the vectors, a Python NCP simulator and the Rust NCP on the host
> (12.1.1) and on the Thread BR H2 NCP (2026-11-20: start on the existing
> network, a device join and interview, reports, backup, seamless resume after
> `SYS_RESET`; findings Z11–Z14). The zigbee-herdsman adapter
> ([`faronov/zigbee-herdsman`](https://github.com/faronov/zigbee-herdsman/tree/zrhp),
> branch `zrhp`) is tested against the vectors, a scriptable NCP, the Rust NCP
> simulator and Zigbee2MQTT on that simulator (12.3.1), not yet on hardware.
> The embedded hub [`faronov/zigbee-rs-hub`](https://github.com/faronov/zigbee-rs-hub)
> exists and documents its own status; the Go adapter (12.2) does not exist
> yet.
> Byte layouts are normative for v1. The golden vectors in
> [`host-protocol-vectors/`](host-protocol-vectors/generate.py) are generated
> from these layouts by a small Python script. The script is a vector
> generator, not an implementation.

ZRHP (zigbee-rs Host Protocol) connects a host to a zigbee-rs Network
Co-Processor (NCP). The NCP runs a complete Zigbee PRO coordinator, Trust
Center and Green Power combo (proxy + sink). The host keeps the large tables.

Supported hosts:

- **Desktop-class hosts:** Home Assistant through zigpy, the Go Zigbee hub,
  and Zigbee2MQTT through zigbee-herdsman.
- **Embedded host:** the Rust hub `faronov/zigbee-rs-hub`, running on the
  ESP32-S3 of the Espressif Thread Border Router / Zigbee Gateway board.

**Transport scope.** ZRHP is defined only over USB-Serial-JTAG (CDC-ACM) and
UART, including the S3↔H2 UART of that board. There is no network transport
in ZRHP. A hub that offers a network API, such as the embedded hub's
WebSocket JSON API, does so at the hub level, outside this specification.

Contents:

1. [Goals and non-goals](#1-goals-and-non-goals)
2. [Prior art and what we take](#2-prior-art-and-what-we-take)
3. [Architecture, state ownership and host profiles](#3-architecture-state-ownership-and-host-profiles)
4. [Transports](#4-transports)
5. [Link layer](#5-link-layer)
6. [Message layer](#6-message-layer)
7. [Command set v1](#7-command-set-v1)
8. [Hybrid table protocol](#8-hybrid-table-protocol)
9. [Backup, restore and Open Coordinator Backup](#9-backup-restore-and-open-coordinator-backup)
10. [Performance model](#10-performance-model)
11. [First target: ESP32-H2 / ESP32-C6](#11-first-target-esp32-h2--esp32-c6)
12. [Host integration](#12-host-integration)
13. [Security of the host link](#13-security-of-the-host-link)
14. [Test plan](#14-test-plan)
15. [Implementation work and validation gates](#15-implementation-work-and-validation-gates)
16. [Decisions (2026-11-18) and new open questions](#16-decisions-2026-11-18-and-new-open-questions)
17. [References](#17-references)

All multi-byte integers are **little-endian**. IEEE addresses travel in
on-air order: least significant byte first, exactly as they appear in a MAC
header. Keys travel as the 16 bytes fed to AES, in the order zigpy's
`KeyData.serialize()` produces. `u8`/`u16`/`u32`/`u64` are unsigned, `i8` is
two's complement and `[N]` is a fixed byte array.

---

## 1. Goals and non-goals

### Goals

| # | Goal | How it is met |
|---|---|---|
| G1 | Detect corruption on noisy lines and recover quickly | COBS framing resynchronizes at every `0x00`. A CRC-32C covers each frame (HD=6 at the chosen maximum length). Immediate NAK on a CRC error or sequence gap. |
| G2 | Fast in large networks | Selective-repeat ARQ with a window of 8–32 frames. 16-bit transaction IDs with many requests in flight. Several messages per frame. Indications never wait for a host request. |
| G3 | No head-of-line blocking | Endpoints are multiplexed. Each endpoint has its own ordering sequence and its own credits, so a lost bulk frame never delays Zigbee data. |
| G4 | Never drop silently | Credit flow control. Every overload ends in an explicit `BUSY`/`REJECT` status or a counted, reported drop. |
| G5 | Either side may reboot at any time | Boot cookies and a session epoch. Idempotent retransmission. The network is resumed without frame-counter reuse. |
| G6 | 1000+ devices on a chip with tens of KiB of RAM | Hybrid split: the stack runs on the chip and the host owns the large tables, with a paging protocol between them. |
| G7 | HA backups and migrations work | Full Open ZigBee Coordinator Backup (OCB) v1 export and import, plus migration in both directions with EZSP, ZNP, ZBOSS and deCONZ. |
| G8 | One reference implementation | The shared crate `zigbee-zrhp` (`no_std`, optional `alloc`/`std`) is used by the NCP firmware, by the embedded hub on esp-idf-svc, and by desktop tooling. Rust, Go, Python and TypeScript implementations must pass the same JSON vectors. |
| G9 | Embedded hosts are first-class | No layout, buffer or behaviour assumes a desktop-class host: bounded buffers, bounded TID tables, no JSON on any protocol path, and stated minimum host resources (3.3). |

### Non-goals (v1)

- No Zigbee stack on the host. This is not an RCP split; MAC, NWK, APS, ZDO,
  BDB, security and the Trust Center stay on the chip.
- No compatibility with EZSP, ZNP, ZBOSS NCP or deCONZ on the wire.
  Compatibility is provided at the *backup* level (OCB) and by new host
  drivers.
- No network transport (TCP, TLS, WebSocket, ser2net framing). ZRHP is
  defined over USB-Serial-JTAG and UART only. Tunnelling the byte stream
  across a network is outside this specification and unsupported.
- No link encryption in v1. Section 13 reserves the hooks for it.
- No ZDO loopback. Requests to the NCP's own address are refused; hosts use
  `NWK_*`/`DIAG_*` commands instead (7.4).
- No Touchlink or inter-PAN in v1 (capability bit 19 stays reserved).
- No multi-network or multi-PAN NCP.
- No sleepy NCP. The NCP is mains-powered and its receiver is always on.
- No router or end-device NCP. The NCP is always a centralized-security
  coordinator and Trust Center.

### Terminology

| Term | Meaning |
|---|---|
| NCP | The chip running zigbee-rs as coordinator, Trust Center and GP combo. |
| Host | zigpy (Python), the Go hub, zigbee-herdsman (TypeScript) or the embedded Rust hub, connected over one byte stream. |
| Desktop host / embedded host | The two host profiles of 3.3. |
| Frame | One COBS-delimited link-layer unit. |
| Message | One request, response or event inside a DATA frame. |
| Endpoint (link) | A multiplexed lane (`SYSTEM`, `ZIGBEE`, …). Not a Zigbee endpoint. |
| Cookie | A random 32-bit value chosen at each boot (NCP) or port open (host). |
| Epoch | An 8-bit session tag derived from both cookies. |
| Reservation | A durable outgoing frame-counter upper bound (`FRAME_COUNTER_RESERVATION_SIZE` = `0x400`). |

---

## 2. Prior art and what we take

| Protocol | Framing | Integrity | Reliability / window | Concurrency | Multiplexing | Notes / source |
|---|---|---|---|---|---|---|
| ASH + EZSP (Silicon Labs) | `0x7E` flag, byte stuffing of 6 reserved bytes, LFSR data randomization | CRC-CCITT 16 | 3-bit frame/ack numbers, `TX_K` ≤ 7; bellows uses window 1 | EZSP: one command at a time (bellows `MAX_COMMAND_CONCURRENCY = 1`) | None (callbacks share the stream) | DATA 3–128 B. T_RX_ACK 0.4–3.2 s adaptive. RST/RSTACK reset. [UG101], [UG100], [bellows] |
| ZBOSS NCP LL | `DE AD` signature, length | Header CRC-8, body CRC-16 | 2-bit seq, stop-and-wait, 1 s ACK timeout | 8-bit TSN, several high-level requests in flight | None | LL body ≤ 247 B. The fragment flags are unused by both hosts. [zigpy-zboss] |
| TI MT / ZNP | SOF `0xFE` + length | XOR FCS (8 bit) | None | One SREQ at a time | None | Payload ≤ 250 B. [SWRA198], [zigpy-znp] |
| deCONZ serial | SLIP (RFC 1055) | 16-bit two's-complement sum | None; device "free slots" flag | 8-bit seq | None | ASDU ≤ 127 B. [deCONZ] |
| Spinel / HDLC-lite (OpenThread) | `0x7E` HDLC-lite | CRC-16 (FCS) | None at framing level | 4-bit TID | 2-bit IID | Property model; MTU ≥ 1300 B. [Spinel] |
| Silicon Labs CPC | HDLC-like header with HCS | Header CRC-16 + payload FCS | I/S/U frames, window 1–7 (API states 1 is currently supported) | Per endpoint | Endpoints (user range 90–99) | Optional AES-GCM security. [CPC] |
| **ZRHP v1** | **COBS, `0x00` delimiter** | **CRC-32C over header + payload** | **Selective repeat, window 8–32, SACK bitmap, immediate NAK** | **16-bit TIDs, many in flight, batching** | **6 endpoints, per-endpoint ordering and credits** | This chapter |

What we take, and why:

- **From ASH:** explicit RST/RSTACK-style session reset, NAK on error, and an
  adaptive retransmission timer. We do not take byte stuffing: HDLC escaping
  can double the size of worst-case data, whereas COBS has a bounded overhead
  of 1 byte per 254. We do not take LFSR randomization, which only exists to
  avoid long runs for flag stuffing. A window of 1–7 is far too small.
- **From EZSP / ZBOSS:** a two-phase data send (accepted, then confirmed),
  callbacks as first-class events, and structured network/security commands.
  We do not take serialized command execution or "any timeout kills the
  session" (both are pain points in the Go hub's EZSP adapter).
- **From MT/ZNP:** the clear SREQ/SRSP/AREQ distinction, mapped to our
  request, response and event kinds. We do not take XOR checks or the lack of
  ARQ.
- **From deCONZ:** device-driven "free slots" flow control, generalized here
  into per-endpoint credits.
- **From Spinel:** small TIDs and a clean split between framing and
  semantics. We use 16-bit TIDs so that hundreds of requests can be in
  flight.
- **From CPC:** endpoints multiplexed over one link, each with its own
  service, plus a reserved security option. Unlike CPC we add priorities,
  credits and a selective-repeat window larger than 1.

Using CRC-32C (iSCSI, SCTP, ext4) instead of a 16-bit CRC raises the
undetected-error floor from about 2⁻¹⁶ to 2⁻³² per corrupted frame and gives
Hamming distance 6 up to 655 data bytes. Section 5.14 has the analysis.

---

## 3. Architecture, state ownership and host profiles

```text
 Host (zigpy / Go hub / herdsman / zigbee-rs-hub)   NCP (zigbee-rs)
+--------------------------------+            +--------------------------------------+
| ControllerApplication / Adapter|            | ncp-coordinator app (new)            |
|   device DB (authoritative)    |            |   command dispatch, host-endpoint    |
|   link-key store (all devices) |  ZRHP msgs |   table, indication/confirm queues   |
|   FC checkpoint log            |<==========>| TrustCenterCoordinatorApp + GP combo |
|   group/binding mirrors        |            |   zigbee-runtime (ZigbeeNode)        |
|   OCB export/import            |            |   BDB -> ZDO/APS -> NWK -> MAC       |
+--------------------------------+            |   host-backed caches (new)           |
| zigbee-zrhp (Rust) or a Go/Py/ |  bytes     | zigbee-zrhp (shared Rust, no_std)    |
| TS port; serial: USJ / UART    |<==========>| transport: USB-Serial-JTAG / UART    |
+--------------------------------+            +--------------------------------------+
```

Planned placement, following the repository layering rules:

| Piece | Location (new) | Depends on |
|---|---|---|
| `zigbee-zrhp`: COBS, CRC-32C, frames, sessions, ARQ, credits, scheduler (`link`); message, command and record codecs (`msg`, `records`); optional host helpers (resume, retry cache, TID map) | `zigbee-zrhp/` in the zigbee-rs workspace. `no_std` by default; features `alloc` (growable host queues) and `std` (blocking/async serial adapters, desktop tools). The embedded hub uses it from esp-idf-svc `std` on the ESP32-S3. | `heapless`, `zigbee-types` only. No runtime, board, product or vendor SDK. |
| NCP application (command dispatch, caches, GP sink events; the coordinator composition `setup` and the NCP loop `serve` every image shares) | `apps/ncp-coordinator/` | `zigbee-runtime`, `zigbee-zrhp` |
| ESP32-H2 NCP product (layout, NV partitions, identity, signed update, transport choice) | `products/esp32-zigbee-ncp/` | app, chip HAL, board |
| Boards | ESP32-H2 devkit (USJ, or UART through an external bridge with RTS/CTS); Espressif Thread BR / Zigbee GW board, H2 side (UART0 to the S3, PTA, BOOT/EN driven by the host) | chip HAL |
| Byte-stream transports (USJ, UART + optional RTS/CTS, UHCI DMA RX) | chip HAL / platform glue exposing `embedded-io(-async)` `Read + Write` | `esp-hal` |
| Desktop host tools (vector runner, noise bench, CLI, reference host) | `tools/zrhp/` (`std`) | `zigbee-zrhp` (`std`) |
| Embedded hub | separate public repository `faronov/zigbee-rs-hub` (ESP32-S3, esp-idf-svc) | `zigbee-zrhp` (git dependency, `std`) |
| zigpy library / Go adapter / zigbee-herdsman adapter | `zigpy-zrhp` (Python, under `faronov`, with the GP hook in the `faronov/zigpy` fork), `~/go_zboss-ncp/adapter/zrhp`, `src/adapter/zrhp` in a maintained zigbee-herdsman fork | Ports of `zigbee-zrhp`, checked against the shared vectors |

The protocol crate must not depend on boards, products, vendor SDKs or
logging transports. The transport adapters are the only platform-specific
parts of the link.

### 3.1 State ownership (summary)

Section 8 defines the paging protocol and section 9 maps every backup field.

| State | Authoritative owner | Copy | Durability |
|---|---|---|---|
| NIB: PAN ID, EPID, channel, mask, update ID, manager, short address | NCP | Host (backup) | NCP NV journal |
| Coordinator IEEE (factory or override) | NCP | Host | NCP identity NV item |
| Active and alternate network key, key sequence | NCP | Host (backup, export-gated) | `SecurityStateJournal` |
| Outgoing NWK frame counter | NCP | Host (checkpoint log) | NCP reservation journal; the host log is a floor |
| **Global outgoing APS frame counter** (one counter for all link keys, 8.4) | NCP | Host (checkpoint log) | NCP reservation journal |
| Global TCLK, EZSP hashed-TCLK seed, TC policy | NCP | Host (backup) | NCP NV |
| Incoming NWK replay floors | NCP (RAM-only, as today) | — | — |
| Neighbor, routing, route-discovery and broadcast-transaction tables | NCP | Host reads for diagnostics | RAM |
| Child table (coordinator's own children) | NCP | Host (backup) | `ChildTableJournal` |
| Indirect queue, APS duplicate/fragment state | NCP | — | RAM |
| **Device database** (IEEE ↔ NWK, type, capability) | **Host** | NCP address-map cache (clean, rebuildable) | Host store |
| **Per-device link keys + incoming APS floor** | **Host** | NCP TC-device cache | Host store; NCP journal while cached |
| **Source routes for all devices** | **Host** | NCP source-route cache | Host store |
| Bindings and groups whose source is the coordinator | Host | NCP binding/group tables | Both |
| GP Proxy Table | NCP | Host (backup) | GP journal |
| **GP Sink Table** (the NCP is the sink, 7.11) | NCP | Host (event mirror, backup) | GP journal (`ZBGS`) |

### 3.2 Repository and naming

- **Protocol name:** ZRHP.
- **Shared Rust crate:** `zigbee-zrhp`.
- **Python package:** `zigpy-zrhp` (repository under `faronov`); the zigpy
  radio type is `zrhp`. The GP sink-on-radio hook lives in the
  `faronov/zigpy` fork (decision N2).
- **Go adapter:** `adapter/zrhp`.
- **zigbee-herdsman adapter:** `zrhp`.
- **Embedded hub:** `faronov/zigbee-rs-hub`.

The hub's own API and UI (a WebSocket JSON API) is a hub-level interface. It
is not part of ZRHP and is not specified here.

### 3.3 Host profiles

| Aspect | Desktop host (D) | Embedded host (E) |
|---|---|---|
| Examples | zigpy (HA), Go hub, zigbee-herdsman (Z2M) on Linux/macOS/Windows | `zigbee-rs-hub` on ESP32-S3-WROOM-1 (8 MB flash, or 4 MB on early boards; 2 MB PSRAM) |
| Transport | USB-Serial-JTAG CDC (H2/C6 native USB), or UART through a USB-UART bridge with RTS/CTS (default 921 600) | Board UART to the H2 (Thread BR board: 921 600 with RTS/CTS on the reserved lines by default, 11.5) |
| NCP reset / update | USJ DTR/RTS reset (11.3); firmware update via `FW_*` over BULK | `FW_*` over BULK (normal path); H2 ROM bootloader through host-driven EN/BOOT GPIOs (recovery and provisioning, 11.5) |
| Host store | SQLite (zigpy sidecar, Go hub DB) or a sidecar file (herdsman) | Raw-flash log-structured journal partition. No filesystem assumed. |
| Store sizing for 1000+ devices | Unbounded | ≈ 64 B/device in PSRAM: 2 000 devices ≈ 128 KiB (3.4) |
| RX window advertised | 32 | 8 (16 when PSRAM-backed) |
| Paging (`HOST_TABLES`) | Optional; auto-enabled above NCP capacity (8.1) | Same |
| OCB JSON export/import | Required (zigpy, herdsman) or optional (Go hub) | Optional. The hub may stream binary records to a desktop client that converts them. |
| LOG endpoint | Subscribed (credit > 0) | Optional (grant 0 credit to disable, 5.10) |
| Seamless NCP-reboot resume | zigpy: required (decision 5); others: recommended | Required |
| GP sink mode | NCP sink (zigpy); host sink (Go, herdsman v1, 7.11) | NCP sink |

**Rules for every host.** Nothing in ZRHP may require more than these:

- **Receive.** One COBS accumulation buffer of 656 B, plus `rx_window` ×
  652 B decoded frames. The minimum `rx_window` is **4**, giving ≈ 3.3 KB.
  Hosts may decode in place, deliver a frame that is deliverable on arrival
  straight from that buffer, and keep fewer bytes for out-of-order frames
  (5.7).
- **MTU.** `rx_mtu` is fixed at **640** in v1. Every message fits one frame,
  so no host needs reassembly.
- **Transmit.** Up to `min(peer rx_window, local TX buffers)` stored frames
  for byte-identical retransmission. With a window of 4 that is ≈ 2.6 KB.
- **Pending host requests.** A host-chosen bound. The NCP never requires
  more than one host request to be in flight.
- **NCP-originated requests** (`TBL_LOOKUP`, `TBL_WRITEBACK`) are bounded by
  `max_ncp_requests` (capacity 17, default 8). A host must be able to hold
  that many.
- **Batching.** Optional for senders. Receivers parse batches in place,
  without an extra buffer.
- **No JSON or text parsing on any protocol path.** OCB JSON is a host-side
  export format built from binary records (9.3). The only strings are short
  bounded UTF-8 names (≤ 32 B), versions (≤ 32 B) and log text (≤ 200 B).
- **Clock.** A monotonic millisecond clock (`esp_timer` on the S3).
- **Responses.** `TBL_LOOKUP` must be answered within 250 ms, from RAM or
  PSRAM. A store that needs longer must preload.

### 3.4 Embedded host budget (ESP32-S3 on the Thread BR board)

| Item | Size | Placement |
|---|---:|---|
| ZRHP link: COBS buffer + RX window 8 × 652 + TX window 8 × 652 | 11.1 KB | Internal SRAM (DMA- and ISR-accessible) |
| Pending request map (64 × 16 B) + NCP request slots (8 × 32 B) | 1.3 KB | SRAM |
| Link-key store record (IEEE 8, key 16, rx floor 4, rev 4, attrs/origin/seq 4, NWK 2, flags 2) | 40 B/device | PSRAM |
| Minimal device registry for ZRHP purposes (IEEE, NWK, capability, rx-on, last seen) | 24 B/device | PSRAM |
| **2 000 devices** | **≈ 128 KiB** | PSRAM (2 MB) |
| GP sink mirror (16 × 40 B), FC checkpoint ring in RAM (16 × 16 B) | < 1 KB | SRAM |

Application data such as names, clusters and attribute caches is hub-level,
outside ZRHP.

**Flash store.** A 128 KiB journal (32 × 4 KiB) with the same commit
discipline as the NCP journals: CRC + commit marker, two-generation snapshot
plus append records. It lives in the hub's data partition (below): a raw
region, or a preallocated file pair in a power-loss-safe filesystem
(LittleFS). ESP-IDF NVS is acceptable if it meets the durability rule of 8.8.

**S3 flash layout** (decision N9, amended 2026-11-20). Retail Thread BR
boards carry 8 MB; early samples carry 4 MB (the hwlab board: Zbit 5e4016).
**8 MB is the product**: two 3 MiB app slots with A/B OTA. **4 MB samples
get a development layout**: one app slot, no OTA (flashing and recovery
over USB-Serial-JTAG). The hub detects the size at boot and checks that the
partition table matches it; a hub table for another size, or partitions
beyond the end of flash, is a fatal configuration error. **The S3 stores no
NCP images** (decision N6, amended 2026-11-18): NCP rollback is on the H2
(8.9).

| Partition | 8 MB (product) | 4 MB (development) |
|---|---|---|
| Bootloader | 0x000000, 32 KiB | same |
| Partition table | 0x008000, 4 KiB | same |
| `nvs` (Wi-Fi, PHY calibration, small settings) | 0x009000, 24 KiB | same |
| `otadata` | 0x00F000, 8 KiB | — |
| `phy_init` | 0x011000, 4 KiB | 0x00F000, 4 KiB |
| Core dump | 0x012000, 56 KiB | 0x2F0000, 64 KiB |
| Hub app | `ota_0` 0x020000 and `ota_1` 0x320000, **3 MiB each** | `factory` 0x010000, **2 944 KiB** |
| `hubdata` (LittleFS or log-structured store) | 0x620000, 1 920 KiB | 0x300000, 1 MiB |

- **Hub app size.** The hub CI checks the app against both slots (3 MiB and
  2 944 KiB); there is no 1.5 MiB target. The application build (definition
  engine, ZRHP host, Wi-Fi, WebSocket API) is about 2.1 MiB. The stock
  `esp_ot_br` (Wi-Fi, OpenThread, web server) is 1.6 MB; the hub has no
  OpenThread.
- **`hubdata` (4 MB)**: host store journal 128 KiB, configuration 32 KiB,
  device-converter database 2 × 256 KiB (active + staged, swapped
  atomically), local definitions 64 KiB; the rest is free for
  copy-on-write and wear levelling.
- **Converter database.** Device definitions are **declarative data**
  (compact CBOR records: model and manufacturer ids, exposes, cluster and
  attribute mappings, reporting, references to generic handlers built into
  the app). They are updated without an app OTA. Converter logic stays in
  the app as a fixed set of generic handlers; the database contains no code.
  This is hub-level and outside ZRHP.

**Write-rate estimate** (one 32-byte append per event):

- **FC checkpoints.** The host must persist one record per ≤ 8 checkpoints
  (8.4).
  - At an air-limited 200 frames/s that is one record per 41 s, or ≈ 67 KB
    per day.
  - A 128 KiB ring is therefore rewritten every ≈ 1.9 days. Each sector sees
    about 190 erases per year, so 100 k-cycle NOR flash outlasts the product
    by orders of magnitude.
  - A typical home at 20 frames/s writes 10 × less.
- **Writebacks.** NEW keys (joins), attribute changes and evictions are all
  rare.

---

### 3.5 Composing an NCP on a platform

The NCP images (`examples/esp32-ncp`, `examples/nrf52840-ncp`,
`examples/efr32mg24-ncp`, `examples/cc26x2-ncp`) share their composition
and loop through `ncp_coordinator_app::{setup, serve}`; each `main.rs`
keeps platform startup, resource construction and the loop's hooks:

1. Implement `setup::CoordinatorParts` for the product: the radio as a
   parent MAC with its active IEEE (`mac`), the security journal under the
   product's NV policy (`open_security`, optional `check_security`) and the
   other journals (`open_stores`).
2. Provide the storage: one `&mut MaybeUninit<_>` per large object in
   `setup::CoordinatorSlots` (profile, device, security journal, app, GP
   store, port), placed by the composition root (a `StaticCell`, or a
   `#[link_section]` static in external RAM). The library allocates
   nothing and keeps no statics.
3. `setup::compose` builds the coordinator in place (each step in its own
   frame, bounded by the image's stack gate) and returns the port;
   `setup::new_ncp` places the dispatcher.
4. Run `serve::NcpLoop::run` with a `serve::NcpClock` and `serve::NcpHooks`
   (per-pass diagnostics and fault checks, the `SYS_RESET` action, how to
   idle, and optionally a status light: `NcpHooks::STATUS`, `status`,
   `radio_activity`, see `apps/ncp-coordinator` `status`). A hook either
   resets the chip (the NCP images) or stops the loop.

The transport is any `HostTransport`. A firmware that runs the host in
the same image (no serial link) passes an in-memory byte pipe and runs the
`zigbee-zrhp` host link on its other end; the protocol is unchanged. Its
`SYS_RESET` restarts the NCP task rather than the chip: the hooks stop the
loop (`ControlFlow::Break`), and `setup::compose_scoped` tears the
composition down in reverse order (port, app, GP store, security journal,
device with its MAC and radio, profile) so it can compose again in the
same slots with a newly taken radio. That needs a PHY whose `Drop` releases
the radio (`esp-idf-radio`'s `IdfRadioPhy` does).
`apps/ncp-coordinator/tests/setup.rs` exercises that case on the host, and
`apps/ncp-coordinator/README.md` describes the API.

Idle cost: an in-process pipe rings its bell into `host_wake::signal()` (the
ESP32 NCP signals from its USB-Serial-JTAG and UART receive interrupts), so
host bytes end the stack's idle receive window at once and the window can
last until the next maintenance, which runs once per
`RouterPolicy::idle_maintenance_ms` while the network is idle. An NCP
without such a signal keeps 2 ms windows (`ack_delay` 1 ms, 5.8) and still
gets the idle maintenance (`apps/ncp-coordinator/README.md`, "Idle cost").

## 4. Transports

ZRHP v1 needs one full-duplex, ordered, unreliable byte stream. "Unreliable"
means bytes may be corrupted, dropped or inserted by noise, but the stream
never reorders bytes. The link layer relies on this FIFO property for
loss inference (section 5.6). Exactly two transports are defined:
USB-Serial-JTAG CDC-ACM and UART.

### 4.1 UART

- **Format.** 8N1. Defaults:
  - **921 600 baud** with RTS/CTS for desktop hosts behind a USB-UART bridge;
  - **921 600 baud** with RTS/CTS on the Espressif Thread BR board, over
    its reserved 0 Ω links (11.5, decision N10), and on the SONOFF
    ZBBridge-PR2 over its spare lines (11.6, decision N11).

  Supported rates are 460 800, 921 600, 1 500 000 (ESP32-H2, RTS/CTS
  only), 2 000 000 and 3 000 000 (C6 only), subject to 4.4. The NCP does
  not autobaud.
- **Changing the rate.** A host may change the rate at runtime with
  `SYS_SET_UART` (7.1). The new rate is volatile; the product default is
  restored on reboot.
- **With RTS/CTS.** Credits make sure RTS/CTS only ever pauses a frame and
  never loses one.
- **Without RTS/CTS.** Credits are the flow control for whole frames: each
  direction has at most `window × 656` bytes outstanding, and the receiver
  has buffer space for all of them. Credits cannot pause the hardware FIFO
  in the middle of a frame. Both sides must therefore receive through DMA
  (ESP UHCI/GDMA) or an IRAM-resident RX interrupt into a ring of at least
  `rx_window × 656` bytes. The receiver must keep running while the same
  chip erases or writes flash.
- **No XON/XOFF.** Software XON/XOFF is not used: `0x11`/`0x13` occur in
  COBS data.
- **Line errors.** A UART framing, parity or overrun error is handled
  exactly like a CRC failure. The receiver aborts the current frame,
  discards bytes until the next `0x00`, increments `nbad` and sends a NAK
  (5.7). It also increments `rx_overflow` (5.12) when the error is a FIFO
  overrun.
- **C6 UART.** Up to 5 Mbaud from an 80 MHz source, with 128-byte FIFOs,
  RTS/CTS, an RX-timeout interrupt and UHCI GDMA [ESP-TRM].
- **H2 UART.** The clock sources are 48 MHz PLL, 32 MHz XTAL and RC. With
  the ESP UART divider this caps the H2 at about 3 Mbaud (48 MHz / 16).
  The **measured** maximum is still open (gate H2).

### 4.2 USB CDC-ACM (USB-Serial-JTAG)

The host sees a normal CDC-ACM serial port. On the ESP32-H2/C6
USB-Serial-JTAG peripheral, line coding is ignored, there is no RTS/CTS, and
flow control is USB NAK only. Section 11 lists the constraints this imposes.

### 4.3 Later transports (extensions, not v1)

| Transport | Framing difference | Notes |
|---|---|---|
| USB vendor bulk | No COBS. Each frame is one USB bulk transfer terminated by a short packet or ZLP. CRC-32C is kept because USB CRC does not cover host-stack bugs. | Higher throughput on chips with a USB-OTG controller. Keeps Espressif's VID/PID (decision N8). |
| SPI + INT (embedded host is the SPI master) | No COBS. Each transaction carries a 4-byte prefix `{u16 len, u16 ~len}` followed by the frame. The NCP raises INT while it has TX data or new credits. | ARQ, sessions and messages are unchanged. |

No network transport is planned (decision 2026-11-18).

### 4.4 Maximum safe UART rate

| Configuration | Maximum rate | Condition |
|---|---|---|
| RTS/CTS on both sides | 2 000 000 on the H2 (3 M if gate H2 passes); 3 000 000 on the C6 | Bridge supports the rate (for example CP2102N up to 3 M) |
| No RTS/CTS, both sides DMA or IRAM-ISR RX into a ring ≥ `rx_window × 656` | 921 600 | Gate H8: `rx_overflow = 0` under host and NCP flash-write load |
| No RTS/CTS, any side without DMA/IRAM RX | 460 800, ARQ recovers losses at a goodput cost | Espressif's own RCP link default on the BR board (not the ZRHP default there since N10) |

The worst-case FIFO-free time at 921 600 with a 128-byte FIFO and an RX
threshold of 64 bytes is 64 × 10.85 µs ≈ 0.69 ms. An IRAM ISR meets this.
A flash-cache-dependent ISR does not, because ESP32 flash erase stalls the
cache for milliseconds.

---

## 5. Link layer

### 5.1 COBS framing

- Each frame is COBS-encoded (Cheshire & Baker [COBS]) and followed by one
  `0x00` delimiter. The encoded bytes never contain `0x00`.
- A sender MAY emit an extra `0x00` before a frame. It SHOULD do so before
  the first frame after the line has been idle for 100 ms or more, and always
  after opening the port or booting. A receiver ignores empty frames (two
  consecutive delimiters).
- The receiver accumulates bytes up to `0x00`, then decodes. Any of these
  conditions discards the frame, increments `rx_bad_frame` and counts as one
  `nbad` (5.7):
  - more than 656 encoded bytes, which also covers a missing delimiter;
  - a COBS code byte pointing past the end of the frame;
  - a decoded length different from `8 + len + 4`;
  - a CRC mismatch.
- **Canonical encoding.** Encoders emit the *minimal* COBS form: when the
  data ends exactly after a full 254-byte block, that block's `0xFF` code
  closes the frame and no empty `0x01` block follows (254 non-zero bytes
  encode to 255 bytes, not 256). Decoders must also accept the non-minimal
  form with that trailing `0x01` code (`cobs.json`, `decode_only`).
- Worst-case overhead: for a decoded frame of `n` bytes the encoding is at
  most `n + ⌈n/254⌉` bytes, plus 1 delimiter. With the maximum `n = 652`
  (8 header + 640 payload + 4 CRC) the maximum wire size is **656 bytes**
  (0.46 % + 1 byte). The minimum is 1 code byte + 12 + delimiter = 14 bytes
  for an empty payload.

COBS was chosen over HDLC because its overhead is bounded, and because a
`0x00` (a common result of line noise, breaks and floating lines) always
resynchronizes the receiver within one byte.

### 5.2 Frame layout (decoded)

| Offset | Size | Field | Description |
|---:|---:|---|---|
| 0 | 1 | `ctrl` | bits 7–6 `version` (= 1); bit 5 `POLL`; bit 4 `RETX`; bits 3–0 `type` |
| 1 | 1 | `epoch` | Session tag (5.5); `0` only in RESET frames |
| 2 | 1 | `endpoint` | Link endpoint (5.10); `0` in non-DATA frames |
| 3 | 1 | `seq` | Link sequence number of a DATA frame (mod 256); `0` otherwise |
| 4 | 1 | `ack` | Cumulative ack: next DATA `seq` the sender of this frame expects (all earlier seqs received). Valid in DATA/ACK/NAK/REJECT. |
| 5 | 1 | `ep_seq` | Per-endpoint ordering sequence of a DATA frame (mod 256); `0` otherwise |
| 6 | 2 | `len` | Payload length, 0..640 |
| 8 | `len` | `payload` | Type-specific |
| 8+len | 4 | `crc` | CRC-32C over bytes `[0, 8+len)`, little-endian |

The CRC is CRC-32C (Castagnoli): reflected polynomial `0x82F63B78`, init
`0xFFFFFFFF`, xorout `0xFFFFFFFF`. Check value `crc32c("123456789") =
0xE3069283` (`crc32c.json`).

Both sides validate in this order: COBS decode, length equality, CRC,
`version == 1`, known `type`, `epoch` (5.5), then the type-specific rules.
After a valid CRC, an unknown version or type is answered with REJECT
`UNSUPPORTED` (5.3), because it signals a peer bug or a version mismatch
rather than noise.

### 5.3 Frame types

| `type` | Name | Payload | Reliable | Notes |
|---:|---|---|---|---|
| 0 | `DATA` | Batched messages (section 6) | yes | Consumes one window slot and one endpoint credit |
| 1 | `ACK` | `AckBody` | no | Periodic, delayed, POLL reply, credit update |
| 2 | `NAK` | `AckBody` | no | Same body as ACK. Sent immediately on a gap or CRC error. |
| 3 | `RESET_REQ` | `ResetBody` | no | `epoch = 0` |
| 4 | `RESET_ACK` | `ResetBody` | no | `epoch = 0` |
| 5 | `REJECT` | `RejectBody` | no | Explicit refusal of one DATA frame |
| 6–15 | reserved | — | — | Answered with REJECT `UNSUPPORTED` |

`AckBody`:

| Offset | Size | Field | Description |
|---:|---:|---|---|
| 0 | 4 | `sack` | Bit *i* set ⇒ DATA `seq = ack + 1 + i` was received (mod 256) |
| 4 | 1 | `nbad` | Frames discarded for COBS/length/CRC/UART errors since the last valid frame (saturating) |
| 5 | 1 | `n_credits` | Number of credit entries |
| 6 | 2·n | `{u8 endpoint, u8 credit_edge}` | Absolute credit edge per endpoint (5.10) |

`ResetBody`:

| Offset | Size | Field | Description |
|---:|---:|---|---|
| 0 | 4 | `cookie` | The sender's boot (NCP) or open (host) cookie. Random and non-zero. |
| 4 | 4 | `peer_cookie` | The peer cookie being acknowledged (RESET_ACK) or last known (RESET_REQ); 0 = none |
| 8 | 1 | `role` | 0 = host, 1 = NCP |
| 9 | 1 | `link_version` | Highest link version supported (1) |
| 10 | 1 | `rx_window` | Out-of-order frames the sender can buffer, 4..32 (embedded hosts may use 4–8, 3.3) |
| 11 | 1 | `reason` | 0 power-on, 1 peer timeout, 2 protocol error, 3 retry exhausted, 4 host open, 5 peer requested, 6 watchdog, 7 firmware update |
| 12 | 2 | `rx_mtu` | Largest payload accepted; must be 640 in v1 (reserved for later versions) |
| 14 | 2 | `ack_delay_us` | Delayed-ack timer of the sender's receiver |
| 16 | 2 | `keepalive_ms` | Proposed idle keepalive interval |
| 18 | 2 | `link_timeout_ms` | Proposed silence that declares the link down |
| 20 | 1 | `n_credits` | Number of initial credit entries |
| 21 | 2·n | `{u8 endpoint, u8 initial_credit}` | Frames the peer may send on that endpoint from `ep_seq = 0` |

`RejectBody`: `{u8 seq, u8 endpoint, u8 ep_seq, u8 reason}`. Reasons: 1
`NO_CREDIT`, 2 `TOO_LONG`, 3 `UNKNOWN_ENDPOINT`, 4 `UNSUPPORTED`, 5
`WINDOW_VIOLATION`, 6 `STALE_EPOCH`, 7 `NOT_IN_SESSION`.

A REJECT of a DATA frame **consumes** that `seq` and that `ep_seq`. The
receiver marks the seq as received (it appears in `ack`/`sack`), discards the
payload, and advances that endpoint's expected `ep_seq` and its credit
edge past it (a rejected frame holds no buffer, so it costs no credit). The sender
must report every message in the rejected frame to its upper layer with the
local status `LINK_REJECTED` and must not retransmit the frame. The peer is
told explicitly, the counter `tx_rejected` increases, and the link keeps
making progress. Rejection is never silent.

Only the rejections a receiver can record consume the `seq`: `NO_CREDIT`,
`TOO_LONG` and `UNKNOWN_ENDPOINT` (the latter consumes no `ep_seq`, because
the endpoint is unknown). The other reasons do not concern a frame the
receiver recorded:

- `WINDOW_VIOLATION` (R5): the `seq` lies outside the receiver's bitmap, so
  the receiver cannot mark it and its `ack` could never pass it. The sender
  reports the frame's messages with `LINK_REJECTED`, reports `LINK_FAILED`
  and resets the session with reason 2 (protocol error). Only a peer bug
  causes this.
- `STALE_EPOCH` and `UNSUPPORTED` refer to frames of another session or of
  an unknown version/type. They are counted and change no ARQ state.
- `NOT_IN_SESSION` is reserved: a side in `RESETTING` discards non-RESET
  frames silently and counts them (5.5).

### 5.4 Example (from `link_frames.json`)

Host `RESET_REQ` (cookie `0x1A2B3C4D`, window 32, MTU 640, ack delay
1000 µs, keepalive 500 ms, timeout 3000 ms, five credit entries):

```text
decoded: 43 00 00 00 00 00 1f 00 | 4d3c2b1a 00000000 00 01 20 04 8002 e803 f401 b80b 05
         01 04 02 08 03 04 04 04 05 02 | 5c29e1a3
wire:    02 43 01 01 01 01 02 1f 05 4d 3c 2b 1a 01 01 01 01 1b 01 20 04 80 02 e8 03 f4 01
         b8 0b 05 01 04 02 08 03 04 04 04 05 02 5c 29 e1 a3 00
```

`NAK` for a missing `seq` 2 with `seq` 3 and 4 received (epoch 33):

```text
decoded: 42 21 00 00 02 00 06 00 | 03000000 00 00 | 793e4fb1
wire:    03 42 21 01 02 02 02 06 02 03 01 01 01 01 05 79 3e 4f b1 00
```

### 5.5 Session handshake, cookies and epoch

Each side has a `cookie`:

- The NCP draws a new random non-zero 32-bit cookie from the hardware RNG at
  every boot. It must differ from the previous boot's: a host takes a
  reboot that keeps the cookie for a resynchronisation of the same running
  instance (3 below) and may replay nothing. An NCP without a usable
  hardware RNG at boot mixes a boot counter kept in its non-volatile
  storage into the cookie (the zigbee-rs EFR32MG24 NCP: the identity
  window). A host should still check `EVT_NCP_READY.network_state`
  against what it last saw: a different state means the NCP restarted.
- The host draws a new one every time it opens the port, or every time its
  link object is (re)created.

A session exists when both sides agree on the pair `(host_cookie,
ncp_cookie)`. The session epoch is

```text
epoch = 1 + crc32c(le32(host_cookie) || le32(ncp_cookie)) mod 255     (1..255)
```

For the vector cookies (`0x1A2B3C4D`, `0xC0FFEE01`) the epoch is 33.

States are `UNSYNCED`, `RESETTING` and `ESTABLISHED`.

1. **Host start.** The host flushes its OS input buffer, sends `0x00` and
   `RESET_REQ{cookie=H, peer_cookie=last known NCP cookie or 0}`, then
   enters `RESETTING`.
2. **NCP boot.** The NCP sends `RESET_REQ{cookie=N, peer_cookie=0,
   reason=power-on/watchdog/...}` and repeats it every `reset_retry` (200 ms,
   doubling to 2 s) while `UNSYNCED`. On a USB link without a reader these
   writes are non-blocking and are counted as `tx_discarded_no_host` when
   the FIFO is full (section 11).
3. A side that receives `RESET_REQ{cookie=C}`:
   - If `C` differs from the last known peer cookie, the peer has
     **rebooted or reopened**. This is reported to the upper layer as
     `PEER_RESTARTED`.
   - If `C` equals the last known peer cookie, the peer **lost
     synchronization** but did not restart. This is reported as
     `PEER_RESYNC`.
   - In both cases the side resets all ARQ and endpoint state. Every unacked
     message fails locally with `LINK_RESET` (subject to 6.5). The side
     replies `RESET_ACK{cookie=own, peer_cookie=C}` and enters `RESETTING`.
     Frames that were already accepted for delivery before the reset are
     still delivered to the upper layer.
   - A repeated `RESET_REQ{cookie=C}` that arrives while the side is still
     `RESETTING` and has already answered `C` means the answer was lost: the
     side sends `RESET_ACK` again, without another reset or report.
4. A side that receives `RESET_ACK{peer_cookie == own cookie}` enters
   `ESTABLISHED`. If it has not yet answered the peer's request, it sends one
   `RESET_ACK` (with the cookie from the received `RESET_ACK`) so that both
   sides establish. A `RESET_ACK` whose `peer_cookie` does not match is
   ignored and counted (`rx_stale_reset`).
5. Simultaneous `RESET_REQ`s are allowed. Each side answers the other's, and
   both establish when the matching `RESET_ACK` arrives.
6. **Retries and lost `RESET_ACK`s.** While `RESETTING`, a side repeats its
   last handshake frame every `reset_retry` (200 ms doubling to 2 s): the
   `RESET_ACK` if it has answered a request in this handshake, otherwise its
   `RESET_REQ`. A side that is already `ESTABLISHED` and receives a
   duplicate `RESET_ACK` of the current session (same cookies) answers it
   with one `RESET_ACK`, but only while it has not yet received any
   in-session frame from the peer and at most once per `reset_retry`. This
   repairs a lost final `RESET_ACK` without a ping-pong between two
   established sides.

**Negotiated parameters (per direction):**

| Parameter | Value |
|---|---|
| Send window A→B | `B.rx_window` |
| MTU A→B | `B.rx_mtu` |
| Keepalive | `min(A.keepalive_ms, B.keepalive_ms)` |
| Link timeout | `max(A.link_timeout_ms, B.link_timeout_ms, 3 × keepalive)` |
| Initial credit edges | Taken from the peer's credit list |

**Epoch check.** After `ESTABLISHED`, a frame whose epoch differs from the
current epoch is discarded and counted (`rx_epoch_mismatch`). DATA with a
wrong epoch is answered with REJECT `STALE_EPOCH`, at most once per 100 ms.
This removes frames left over from a previous session in OS or USB buffers.
In `RESETTING`, everything except `RESET_*` is discarded and counted
(`rx_not_in_session`).

**After the handshake.** After every `ESTABLISHED` transition the NCP sends
`EVT_NCP_READY` (7.1) as its first message. The host must then send
`SYS_NEGOTIATE` before any other request.

### 5.6 ARQ sender

Sender state:

- `base`: the oldest unacked seq.
- `next_seq`.
- A buffer of up to `W` unacked frames. Each buffered frame carries its
  bytes, `endpoint`, `ep_seq`, `sacked`, `wire_done` (when its latest copy
  has left the sender's line; the (re)transmission time when the line rate
  is unknown, see "Line model" below), `retx_count` and `last_tx_order`.
  `tx_order` is a monotonically increasing counter incremented at every
  (re)transmission.
- `nbad_handled`.
- RTO estimator state.

Rules:

- **S0 (admission).** A new DATA frame may be sent only if **all** of these
  hold:
  - `(next_seq − base) mod 256 < W`;
  - the endpoint has credit, i.e. `(credit_edge[ep] − next_ep_seq[ep]) mod 256`
    is in `1..=128`;
  - the endpoint is within its slot quota: `BULK` + `LOG` together use at
    most `max(1, W/2)` unacked frames.

  Retransmissions do not need credit.
- **S1 (ack/sack processing).** On any frame carrying `ack`, mark every frame
  before `ack` as acked and advance `base`. On ACK/NAK also mark the frames
  set in `sack`. Let `D` be the largest `last_tx_order` among frames newly
  acked or sacked by this frame. Because the stream is FIFO, every unacked,
  unsacked frame with `last_tx_order < D` is lost: retransmit each of them
  now in `tx_order` order, with `RETX` set. Identical or older
  acknowledgements therefore never cause duplicate retransmissions.
- **S2 (CRC-error NAK).** Let `F` be the list of unacked, unsacked frames
  with `last_tx_order > D_max`, in `tx_order` order. `D_max` is the
  largest `last_tx_order` ever acknowledged. When a NAK carries
  `nbad = k > nbad_handled`, retransmit `F[nbad_handled..k]` and set
  `nbad_handled = k`. Whenever `D_max` increases, reset `nbad_handled = 0`.
- **S3 (RTO, tail loss).** If the oldest unacked, unsacked frame satisfies
  `now − wire_done ≥ RTO`, retransmit it with `RETX | POLL`, double `RTO`
  (capped at `max(RTO_max, RTO_floor)`), and do not take RTT samples from
  retransmitted frames (Karn). An RTT sample is `t_ack − wire_done`. After
  a sample, recompute
  `RTO = clamp(SRTT + 4·RTTVAR, RTO_floor, max(RTO_max, RTO_floor))` as in
  RFC 6298. `RTO_floor` is `RTO_min` when the line rate is unknown.
- **S4 (failure).** When a frame that was already retransmitted
  `N_retx_max` (10) times needs another retransmission, the link is
  declared failed. The sender reports `LINK_FAILED` and starts a reset with
  reason 3.
- **S5 (blocked sender).** A sender that is blocked on credit or window for
  more than `keepalive_ms` sends `ACK | POLL` to elicit a fresh credit and
  ack state.
- **S6 (ACK-first).** Control frames (RESET, REJECT, ACK, NAK, `ACK|POLL`)
  go out before any DATA and are never held back. DATA, new or
  retransmitted, is produced only while fewer than `B_ack` = 256 bytes wait
  on the sender's transmit side: the figure the transport reports for its
  transmit ring or DMA buffer, or the line model below, whichever is
  larger. A control frame therefore waits behind fewer than
  `B_peer = B_ack + 657` = 913 bytes of DATA, not behind a whole transmit
  ring. Without it, the EFR32MG24 NCP's 2 KiB ring held ACKs for
  ~180 ms at 115 200 while the RTO sat at 25 ms (soak in the EFR32 guide).

**Line model and RTO floor.** A sender that knows its UART rate
(`T_byte = 10 / baud`, 8N1) keeps `wire_free`, the time its line will have
sent everything produced so far. A frame of `n` wire bytes (COBS, the
delimiter and a leading `0x00` included) produced at `now`, while the
transport still holds `b` bytes, leaves the line at
`wire_done = max(wire_free, now + b·T_byte) + n·T_byte`; then
`wire_free = wire_done`. The frame's RTO runs from `wire_done` (S3), so time
spent queued behind our own output is not mistaken for a lost ACK. The RTO
never falls below

```text
RTO_floor = (B_peer + L_ack)·T_byte + ack_delay_peer + RTO_min
```

`B_peer` bounds what an ACK-first peer (S6) may still have to send before
the ACK, `L_ack` = 31 bytes is the longest ACK/NAK on the wire,
`ack_delay_peer` comes from the peer's `RESET_*`, and `RTO_min` remains the
margin for scheduling and USB latency. The floor holds the adaptive RTO up;
exponential backoff still doubles it. Loss mid-stream is still repaired at
once by S1 and S2; only tail loss waits for the floor.

| Line rate | `RTO_floor` (ack_delay 1 ms, `RTO_min` 25 ms) | Longest wait of an ACK behind DATA |
|---|---:|---:|
| 115 200 | 81.9 + 1 + 25 = 107.9 ms | 912 B = 79.2 ms |
| 460 800 | 20.5 + 1 + 25 = 46.5 ms | 19.8 ms |
| 921 600 | 10.2 + 1 + 25 = 36.2 ms | 9.9 ms |
| unknown (USB-Serial-JTAG) | `RTO_min` = 25 ms | not modelled (a reported transport backlog still holds DATA) |

**Host guidance.** Both sides run S6 and the line model; an implementation
that does not still interoperates (it only risks spurious retransmissions
and the duplicates R4 discards). A host behind a UART, a USB-UART bridge
included, must give its link the line rate (Rust: `LinkConfig::line_rate_bps`,
and `Link::set_line_rate` after every `SYS_SET_UART` or line change). It
must write control frames ahead of queued DATA and must not push DATA into
OS serial buffers beyond `B_ack`: with the Rust link, write what
`poll_transmit` returns and wake at `next_deadline()`, which includes the
time the modelled backlog drops below `B_ack`. A platform that can read its
transmit ring's fill level passes it to `poll_transmit_with_backlog` (the
NCPs: `HostTransport::tx_backlog`). Counter `tx_spurious_retx` (5.12) counts
retransmissions acknowledged before their copy could have left the line.

Retransmitted frames keep their `seq`, `ep_seq` and payload byte-for-byte.
Only `ctrl.RETX`, `ctrl.POLL`, `ack` and the CRC may change, so
retransmission is idempotent.

### 5.7 ARQ receiver

Receiver state:

- `ack`: the next expected seq.
- A received-bitmap for `ack+1 .. ack+32`.
- A reorder buffer of `rx_window` frames. A frame deliverable on arrival
  (R1, or the next `expected_ep_seq` of its endpoint) needs no buffer, and
  a receiver may give the buffer fewer bytes than `rx_window` full frames:
  a frame it cannot store is discarded without being recorded (no `ack`
  advance, no SACK bit), exactly as if it had been lost, and the sender
  retransmits it. The zigbee-rs NCP keeps 1 280 B (two full frames).
- Per-endpoint `expected_ep_seq` and `credit_edge`.
- `nbad`.
- The delayed-ack timer.

On a valid DATA frame with seq `s` (`d = (s − ack) mod 256`):

- **R1 (in order, `d = 0`, no later frames buffered).** Accept the frame.
  Advance `ack`. Start the delayed-ack timer if it is not running. If
  `frames_since_last_ack ≥ max(1, rx_window/2)`, send ACK now.
- **R2 (ahead, `0 < d < rx_window`, not yet received).** Buffer the frame
  and set its sack bit. Send NAK immediately.
- **R3 (hole filled, `d = 0` while later frames are buffered).** Advance
  `ack` over every contiguous received frame and send ACK immediately.
- **R4 (duplicate).** Either `d ≥ 256 − 32` (behind the window) or the sack
  bit is already set. Discard the frame, increment `rx_duplicate`, and send
  ACK immediately. Duplicate delivery to an endpoint is impossible.
- **R5 (outside the window).** `rx_window ≤ d < 256 − 32`: discard the
  frame, send REJECT `WINDOW_VIOLATION` and count it.
- **R6 (error).** On a COBS/length/CRC/UART error, increment `nbad` and send
  NAK immediately. CRC-triggered NAKs are rate-limited to one per
  `ack_delay`; when the hold-off ends, one more NAK is sent if `nbad`
  differs from the value carried by the last ACK or NAK sent. `nbad` resets to 0 on the next valid frame.
- **R7 (POLL).** Any frame with `POLL` gets an ACK immediately after it is
  processed.
- **R8 (credits).** When a consumer frees a buffer, advance that endpoint's
  `credit_edge` by 1. If the peer is blocked on that endpoint (its next
  `ep_seq` equals `credit_edge_old`: the last received `ep_seq ==
  credit_edge_old − 1`, or nothing received on an endpoint granted no
  credit, such as an embedded host's LOG endpoint granted later), send ACK
  immediately. Otherwise the new edge rides on the next ACK.
- **R9 (timer).** When the delayed-ack timer expires, send ACK. Sending any
  ACK or NAK cancels the timer.

**Endpoint delivery.**

- A frame of endpoint `e` is delivered as soon as its `ep_seq ==
  expected_ep_seq[e]`, even if earlier link seqs of other endpoints are
  missing. Buffered frames of `e` with consecutive `ep_seq`s follow
  immediately.
- This is why ZRHP has no head-of-line blocking between endpoints. A lost
  `BULK` frame occupies one window slot but never delays `ZIGBEE` delivery.
- Delivery atomically consumes one endpoint credit.
- A frame that would exceed the advertised credit is answered with REJECT
  `NO_CREDIT`. This can only be caused by a peer bug.

**Credit re-advertisement.** These ACKs carry the credit edges of all
endpoints:

- one sent by keepalive (5.11);
- the answer to a `POLL` (R7);
- the first one after `keepalive_ms` without such an ACK.

Other ACKs carry only the edges that changed since the last ACK. A lost
credit update is therefore repaired within about one keepalive, also while
other traffic keeps the keepalive itself from being sent: a blocked sender
either polls (S5) or sends on other endpoints and is acknowledged.

### 5.8 Timers and defaults

`T_byte = 10 / baud` for UART. `T_frame_max = 656 · T_byte`. `RTO_min`
covers the host's scheduling slack and USB latency on top of the line
terms of `RTO_floor` (5.6); raise it (for example to 45 ms) for Python on
busy hosts.

| Timer / constant | Formula | 460 800 (BR fallback) | 921 600 | 2 M | 3 M | USB-Serial-JTAG | Range |
|---|---|---:|---:|---:|---:|---:|---|
| `T_frame_max` | 656·T_byte | 14.2 ms | 7.1 ms | 3.3 ms | 2.2 ms | ≤ 11 ms (11 × 64 B packets at 1 packet per 1 ms frame, worst case) | — |
| `ack_delay` | ≤ T_frame_max/2, ≤ 2 ms | 2 ms | 1 ms | 1 ms | 0.5 ms | 1 ms | 0.2–5 ms |
| `RTO_min` | scheduling and USB margin beyond the line terms of `RTO_floor` | 25 ms | 25 ms | 25 ms | 25 ms | 25 ms | ≥ 10 ms |
| `RTO_floor` | (913 + 31)·T_byte + ack_delay + `RTO_min` (5.6); `RTO_min` when the rate is unknown | 46.5 ms | 36.2 ms | 30.7 ms | 29.1 ms | 25 ms | — |
| `B_ack` | DATA is held back at this transmit backlog (S6) | 256 B | ← | ← | ← | ← | — |
| `RTO_initial` | — | 100 ms | 100 ms | 100 ms | 100 ms | 100 ms | 20–1000 ms |
| `RTO_max` | — | 1000 ms | 1000 ms | 1000 ms | 1000 ms | 1000 ms | — |
| `N_retx_max` | — | 10 | 10 | 10 | 10 | 10 | 4–16 |
| `keepalive_ms` | idle time before `ACK\|POLL` | 500 | 500 | 500 | 500 | 500 | 100–5000 |
| `link_timeout_ms` | silence ⇒ link down | 3000 | 3000 | 3000 | 3000 | 3000 | ≥ 3·keepalive |
| `reset_retry` | doubling | 200 ms → 2 s | ← | ← | ← | ← | — |
| Window `W` (each direction) | min(peer `rx_window`, local TX buffers) | 16 (NCP rx), 8 (S3 host rx) | 16 (NCP rx), 32 (desktop host rx) | ← | ← | ← | 4–32 (8–32 recommended) |

Every timer runs on a real monotonic clock: the embassy time driver on the
NCP, a monotonic OS clock or `esp_timer` on hosts. A platform without one
cannot run ZRHP.

### 5.9 Normative traces

`arq_scenarios.json` contains receiver and sender traces with explicit
microsecond timestamps: in-order delivery with a delayed ACK, a gap and its
fill, sender reaction to the gap, a CRC error with `nbad`, sender reaction to
`nbad`, tail loss recovered by RTO, a duplicate after a lost ACK, and credit
unblocking. Every implementation must drive its state machine with a virtual
clock and emit exactly the listed frames (type, `ack`, `sack`, `nbad`,
retransmitted seq, flags) at exactly the listed times. In the sender traces,
`final.unacked` lists the frames acknowledged neither cumulatively nor by
SACK. Section 14 lists the remaining conformance cases.

### 5.10 Endpoints, priorities and credits

| ID | Name | Carries | Scheduler priority | Initial credit granted by NCP / by host |
|---:|---|---|---|---|
| 0 | `LINK` | Never used for DATA | — | — |
| 1 | `SYSTEM` | Session, negotiation, config, reset, diagnostics, identity | 1 (highest) | 4 / 4 |
| 2 | `ZIGBEE` | Network, data, ZDO, security, GP commands and events | 3 | 8 / 8 |
| 3 | `TABLES` | Hybrid table paging (section 8) | 2 | 4 / 4 |
| 4 | `BULK` | Backup export/restore, NCP firmware update | 4 | 2 / 4 |
| 5 | `LOG` | Log records, `LOG_CONFIG`, packet capture (reserved) | 5 (lowest) | 1 (0 up to NCP 0.1.14) / 2 |
| 6–31 | reserved | — | — | — |
| 32–63 | experimental / vendor | — | — | — |

`TABLES` ranks above `ZIGBEE` because a table miss can block an inbound
secured frame or a join (section 8).

Credit numbers in the table are defaults. A host advertises what its buffers
allow. An embedded host can grant `LOG` 0 credits to disable log delivery;
the NCP then counts the records it drops. A host can grant `BULK` 1 credit
when it has no firmware-update or backup traffic. The allocation of endpoint
IDs and message-ID groups is final for v1 (decision 1).

**Scheduler.**

- Retransmissions are sent first.
- Otherwise the scheduler picks the highest-priority endpoint that has queued
  messages, credit and a slot.
- Anti-starvation: after 8 consecutive frames from higher priorities while a
  lower-priority endpoint is ready, one frame of the longest-waiting ready
  endpoint is sent.

**Batching is opportunistic.**

- When the transmitter becomes free, it packs every queued message of the
  chosen endpoint that fits into the peer MTU into one frame.
- It never waits to collect more (no Nagle delay).
- Under light load every message goes out alone with minimum latency. Under
  load, frames fill up automatically.

**What a credit means.** A credit is one receive buffer of up to `rx_mtu`
bytes on the peer for that endpoint. Credits limit *frames*, not messages.
Per-command capacity, such as the APS request queue, is signalled with the
message-level status `BUSY` and advertised in advance as a capacity
(`max_aps_inflight`, 6.6). This lets hosts size their semaphores so that
`BUSY` is rare.

**`max_aps_inflight` and APS ACKs.** An `APS_DATA_REQUEST` counts against
`max_aps_inflight` from its acceptance until its `EVT_APS_DATA_CONFIRM`. For
a unicast with `tx_options` bit0 (APS ACK) that is until the ACK arrives or
the APS retries run out. Such a request also holds an entry of the NCP's APS
ACK table for that whole time.

- **Never more than the table can track.** The NCP accepts at most the
  host's share of that table: 16 on the coordinator NCPs, 8 on the compact
  tier. Each table also keeps 4 entries for the NCP's own acknowledged
  frames. Requests beyond the share are answered `BUSY` at once, with no
  state change.
- **No eviction.** An accepted request's entry is never displaced by a later
  transaction, so the NCP never reports `NOT_DELIVERED` for a frame that may
  still be delivered.
- **Before NCP 0.1.4-rc.2.** NCPs advertised 16 against an 8-entry table and
  evicted the oldest pending ACK instead.
- **Rare case.** If the NCP's own frames have taken entries in the meantime,
  an accepted request can still end with `EVT_APS_DATA_CONFIRM` `TABLE_FULL`
  (0xAE) without being sent.
- **Free slots.** `SYS_GET_STATUS.free_aps_slots` is the smaller of the
  request queue's room and the APS ACK entries left for the host.

**Responses are never dropped (Z1).** Every request gets exactly one
response (6.2), but a burst of small requests can ask for more response
bytes than the NCP's per-endpoint transmit queue holds (a 64-byte
`SYS_ECHO` answers with 72 bytes, so four full frames of them already
exceed 1.5 KB). The NCP therefore:

- takes a request only when the upper bound of its response fits in the
  queue's free space less what is already owed; otherwise it answers
  `BUSY` at once (an 8-byte status response, which always has a reserved
  place) and the host retries;
- lets events take at most one full frame (640 B) of an endpoint's queue.
  The rest stays free for responses, also when the host grants no credit for
  events;
- keeps status responses and APS confirms that it could not queue in a
  small backlog and sends them before anything newer on their endpoint. An
  endpoint that is blocked does not hold the others up;
- returns an endpoint's frame credits to the host only while its queue is at
  least half free and it owes nothing there (`auto_credit` off), so a host
  that keeps sending is slowed by credits before it sees `BUSY`.

The capacity `host_response_bytes` (ID 19, 6.6) is the response budget per
endpoint: the queue size less the events' share (896 B on the ESP32
NCP, 384 B with the compact tier). A host that keeps the total expected
response size of its outstanding requests per endpoint within it gets every
answer. It sees `BUSY` for this reason only for a request whose largest
possible response does not fit at that moment; it retries after the next
confirm or response. Hosts take the smaller of their own budget and this
capacity.

### 5.11 Keepalive, link failure and recovery

- If nothing has been sent for `keepalive_ms`, send `ACK | POLL` (with all
  credit edges). The peer answers immediately (R7).
- If no valid frame has been received for `link_timeout_ms`, the link is
  **down**:
  1. Report `LINK_DOWN` upward.
  2. Fail all pending link deliveries with `LINK_RESET`.
  3. Start the reset procedure with reason 1, keeping your own cookie.
- On the NCP, link-down does **not** stop the Zigbee network. The NCP keeps
  routing, the Trust Center keeps answering joins under its configured
  policy, and inbound indications go into a bounded host-absent queue
  (default 32 messages). Overflow is counted and reported once with
  `EVT_INDICATIONS_DROPPED` after the next session. The count includes the
  events on `ZIGBEE` and `TABLES` that were queued or unacknowledged when the
  old session ended (a few of these may have arrived).
- On USB-Serial-JTAG with no reader, the NCP must never block. Section 11
  covers this.
- **Which cookie identifies the NCP.** For resume decisions, hosts identify
  the NCP instance by `EVT_NCP_READY.ncp_cookie`, `table_epoch` and the NIB,
  not by link timing. Section 12.1 describes seamless resume.

### 5.12 Link counters

Both sides keep `u32` saturating counters. The host can read the NCP's set
with `DIAG_GET_COUNTERS` (group `0x01`).

| ID | Counter | ID | Counter |
|---:|---|---:|---|
| 0x0101 | `tx_frames` | 0x0111 | `rx_frames` |
| 0x0102 | `tx_bytes` | 0x0112 | `rx_bytes` |
| 0x0103 | `tx_retransmissions` | 0x0113 | `rx_bad_frame` (COBS/len/CRC/UART) |
| 0x0104 | `tx_rto_expiries` | 0x0114 | `rx_duplicate` |
| 0x0105 | `tx_rejected` | 0x0115 | `rx_out_of_order` |
| 0x0106 | `tx_blocked_credit_ms` | 0x0116 | `rx_epoch_mismatch` |
| 0x0107 | `tx_blocked_window_ms` | 0x0117 | `rx_not_in_session` |
| 0x0108 | `tx_discarded_no_host` | 0x0118 | `rx_rejected_sent` |
| 0x0109 | `naks_sent` | 0x0119 | `rx_overflow` (transport FIFO/ring) |
| 0x010A | `naks_received` | 0x011A | `rx_stale_reset` |
| 0x010B | `sessions_established` | 0x011B | `peer_restarted` |
| 0x010C | `link_down_events` | 0x011C | `peer_resync` |
| 0x010D | `tx_spurious_retx` (retransmission acknowledged before it left the line; needs the line rate, lower bound) | | |

### 5.13 Behaviour under faults

| Fault | Detection | Recovery | Visible effect |
|---|---|---|---|
| Bit errors in a frame | CRC-32C (or COBS/length) | R6 NAK with `nbad`, then S2 retransmit | ~1 frame time + RTT latency |
| Noise inserts `0x00` (frame split) | Both halves fail length/CRC | Same as above | Same |
| Delimiter destroyed (frames merged) | Length/CRC mismatch, or >656 bytes | Both frames NAKed via `nbad`, or a later gap triggers S1 | Two retransmissions |
| Lost frame mid-stream | Gap at the next frame (R2) | S1 FIFO inference | ~1 RTT |
| Lost last frame | No following frame | S3 RTO with POLL | `RTO_floor`..`RTO` after it left the line |
| Lost ACK/NAK | Next ACK/NAK carries the full state; RTO+POLL | S1/S3 | Possible duplicate, suppressed by R4 |
| Duplicated frame | sack bitmap / behind window | R4, ACK | None |
| Reordering | Impossible on a byte stream; would look like loss + duplicate | S1 + R4 | Retransmission |
| Stall (host not reading, RTS deasserted) | Window/credit full; keepalive silence | Sender blocks without dropping; link down after `link_timeout_ms`; reset | Explicit `LINK_DOWN`; NCP indications queued, then counted |
| Peer reboot | New cookie in RESET_REQ | Handshake; pending messages fail `LINK_RESET` | `PEER_RESTARTED` |
| Stale bytes from the old session | Epoch mismatch | Discard and count | None |
| Babbling peer (garbage storm) | `rx_bad_frame` rate | NAK rate limit; link down if no valid frame | `LINK_DOWN` |

### 5.14 Undetected-error analysis

CRC-32C has Hamming distance 6 for data words up to 5 243 bits and HD 4 up
to 2³¹ bits [Koopman]. The polynomial contains the factor `(x+1)`, so every
odd-weight error is detected. The maximum CRC-covered length is 648 bytes =
5 184 bits ≤ 5 243, so **every error pattern of up to 5 bit flips, and every
burst of up to 32 bits, in any ZRHP frame is detected.** The maximum payload
of 640 bytes was chosen for this reason.

For random independent bit errors at BER `p` on a 5 248-bit wire frame, an
undetected error needs at least 6 flips, so `P_ud ≲ P(≥6 errors) · 2⁻³²`:

| BER | P(frame corrupted) | P(≥ 6 bit errors) | P_ud per frame (upper bound) |
|---|---:|---:|---:|
| 1e-7 | 5.2e-4 | 2.9e-23 | 6.8e-33 |
| 1e-6 | 5.2e-3 | 2.9e-17 | 6.8e-27 |
| 1e-5 | 5.1e-2 | 2.8e-11 | 6.5e-21 |
| 1e-4 | 0.41 | 1.9e-5 | 4.3e-15 |

For **burst garbage** (a frame replaced by arbitrary bytes), the CRC alone
gives 2⁻³² ≈ 2.3e-10 per corrupted frame:

- At 1 corrupted frame/s that is about one false accept per 136 years.
- If every frame at 3 Mbaud full load (457 frames/s) were garbage, it would
  be about one every 0.3 years.

ZRHP adds independent structural checks before a frame is accepted: the
decoded length must equal `len + 12` (≈ 2⁻¹⁶ for random data), the epoch
must match (2⁻⁸), and version and type must be valid (≈ 2⁻³·⁴). Together
they bring the garbage false-accept probability to about 2⁻⁵⁹ ≈ 1.3e-18 per
frame. That is roughly one event per 5·10⁷ years of continuous full-rate
garbage at 3 Mbaud. This is an estimate that assumes the checks are
independent for random garbage. It does not cover structured bit errors,
which the HD=6 bound above handles.

A false accept is further limited by the message layer: lengths must parse
exactly, IDs must be known and TIDs must match. A link that receives no valid
frame for `link_timeout_ms` is reset.

---

## 6. Message layer

### 6.1 Message header

A DATA payload is a concatenation of one or more messages. Messages never
span frames.

| Offset | Size | Field | Description |
|---:|---:|---|---|
| 0 | 1 | `flags` | bits 7–6 `kind`: 0 request, 1 response, 2 event, 3 reserved. Bit 5 `RETRY`. Bits 4–0 reserved (0). |
| 1 | 2 | `msg_id` | Command or event ID (section 7) |
| 3 | 2 | `tid` | Request/response: transaction ID. Event: per-endpoint event sequence. |
| 5 | 2 | `len` | Payload length |
| 7 | `len` | `payload` | Command-specific |

The largest message is `640 − 7 = 633` payload bytes. Larger objects
(backups, firmware, table dumps) are chunked by their commands.

**Parsing is atomic per frame.** The receiver first validates that the
message lengths tile the payload exactly. If they do not, the whole frame's
messages are dropped, `msg_bad_batch` is counted and `EVT_PROTOCOL_ERROR` is
emitted. Because the frame passed CRC, this indicates a peer bug, not noise.
Only then are the messages dispatched in order.

### 6.2 Kinds and TID rules

- **Request.** Can originate from either side. The host sends most commands.
  The NCP sends `TBL_LOOKUP` and `TBL_WRITEBACK` (section 8). Each originator
  allocates TIDs from its own 16-bit counter, skipping 0. The two directions
  have independent TID namespaces.
- **Response.** Same `msg_id` and `tid` as the request, on the same
  endpoint, from the other side. The first payload byte is always `status`
  (6.4). Exactly one response is sent for every request. Silence is never
  valid: unknown IDs get `UNSUPPORTED_COMMAND`, malformed payloads get
  `INVALID_PARAMETER`, and requests on the wrong endpoint get
  `WRONG_ENDPOINT`.
- **Event.** Unsolicited. `tid` is a per-endpoint, per-session event
  sequence starting at 1, which helps with ordering diagnostics. Events are
  never acknowledged at the message level, because the link is reliable.
- **TID reuse.** A TID may be reused only after its response arrived, or
  after its host timeout plus `2 × link_timeout_ms`. A wrapping counter with
  at most a few hundred requests in flight satisfies this naturally.
- **Two-phase commands.** Some commands (`APS_DATA_REQUEST`, energy scan,
  formation) respond quickly with `SUCCESS` ("accepted") or a refusal. The
  final outcome is a later event that carries the original request TID in
  its payload.

### 6.3 Batching

A sender batches several messages of the **same endpoint** into one frame
(5.10). Responses, events and requests may be mixed in one frame as long as
they all originate from the sending side. Batching never reorders messages
within an endpoint.

### 6.4 Status codes (`u8`)

| Code | Name | Meaning |
|---:|---|---|
| 0x00 | `SUCCESS` | Done, or accepted for a two-phase command |
| 0x01 | `FAILURE` | Generic failure; details in a command-specific field or counter |
| 0x02 | `BUSY` | A queue or resource is full; nothing was done; retry later |
| 0x03 | `INVALID_PARAMETER` | Malformed or out-of-range payload |
| 0x04 | `UNSUPPORTED_COMMAND` | Unknown `msg_id`, or capability not present |
| 0x05 | `INVALID_STATE` | Not allowed now (not negotiated, network down, restore in progress) |
| 0x06 | `NOT_FOUND` | Unknown entry |
| 0x07 | `NO_SPACE` | Table full |
| 0x08 | `TIMEOUT` | An internal deadline expired (for example a host table lookup) |
| 0x09 | `LINK_RESET` | **Host-local only:** the session reset before the response arrived |
| 0x0A | `ACCESS_DENIED` | Policy forbids it (key export locked, unsigned firmware) |
| 0x0B | `NOT_FORMED` | No network in NV |
| 0x0C | `ALREADY_EXISTS` | Duplicate entry |
| 0x0D | `STORAGE_ERROR` | NV write or commit failed; state unchanged |
| 0x0E | `SECURITY_ERROR` | Key, counter or authentication rule violated |
| 0x0F | `VERSION_MISMATCH` | No common protocol major version |
| 0x10 | `IN_PROGRESS` | Another exclusive operation of the same kind is running |
| 0x11 | `TOO_LARGE` | Payload exceeds the NCP limit (for example the ASDU) |
| 0x12 | `WRONG_ENDPOINT` | Command sent on the wrong link endpoint |
| 0x13 | `CONFLICT` | Host push conflicts with a newer dirty NCP entry (8.3) |
| 0x14 | `ABORTED` | Cancelled by reset, leave or restore |
| 0x15 | `LINK_REJECTED` | **Host-local only:** the carrying frame was REJECTed (5.3) |

Zigbee MAC/NWK/APS/ZDO outcomes are carried separately as `zb_status`
(`u8`), using the raw Zigbee status values (for example `0x00` SUCCESS,
`0xA7` APS NO_ACK, `0xE9` MAC NO_ACK, `0xD0` NWK ROUTE_DISCOVERY_FAILED,
`0xD1` NWK ROUTE_ERROR). APS values are those of R22 Table 2-27 (`0xA5`
INVALID_GROUP, `0xA6` INVALID_PARAMETER, `0xA7` NO_ACK, `0xA8`
NO_BOUND_DEVICE, `0xA9` NO_SHORT_ADDRESS, `0xAD` SECURITY_FAIL, `0xAE`
TABLE_FULL); 7.3 lists what an APS data confirm reports.

### 6.5 Retry and idempotency

A request that failed locally with `LINK_RESET` has an unknown outcome.
After a **`PEER_RESYNC`** (same cookies) the host MAY resend it with the
same `tid` and the `RETRY` flag. The NCP keeps a result cache of the last
64 completed host requests for the current cookie pair, holding `(tid,
msg_id, status, ≤ 16 bytes of result)`. A `RETRY` request whose TID is in the
cache returns the cached response without executing again. One that is taken
but still to be run (an active scan among them) is answered once, when it
has run. A `RETRY` request
whose TID is unknown is executed normally.

An NCP up to 0.1.13 does not keep the answers to `BKP_RESTORE_COMMIT`,
`NWK_LEAVE_RESET`, `NWK_CHANGE_CHANNEL`, `NWK_PERMIT_JOIN`,
`NWK_SET_TX_POWER` and `SYS_SET_IEEE`: it runs them again. A repeated
`BKP_RESTORE_COMMIT` is `NOT_FOUND` then, although the restore may be done.

After **`PEER_RESTARTED`** the cache is gone, and the host must treat
unconfirmed non-idempotent operations (for example `APS_DATA_REQUEST`) as
"delivery unknown". zigpy surfaces this as a `DeliveryError`.

### 6.6 Versioning and capabilities

- `SYS_NEGOTIATE` selects one **major** version. Each side states the
  `[major_min, major_max]` range it supports. A different major may change
  any layout.
- **Minor** versions are additive. New commands and events get new IDs, and
  new fields are appended to the end of payloads. Receivers ignore trailing
  bytes they do not understand and treat missing trailing fields as their
  documented default.
- Fields are never reordered or reinterpreted within a major version.
- The layouts of `RESET_*`, `SYS_NEGOTIATE` and `EVT_NCP_READY` are frozen
  across all majors, so that any host can discover any NCP.

Capability bits (`u64`, NCP → host):

| Bit | Capability | Bit | Capability |
|---:|---|---:|---|
| 0 | `HOST_SOURCE_ROUTES` (APS request may carry relays) | 10 | `NETWORK_KEY_ROTATION` |
| 1 | `CONCENTRATOR` (MTORR origination, config `0x000D`, `NWK_CONCENTRATOR`; 7.2) | 11 | reserved (was `ZDO_LOOPBACK`; dropped from v1, never set) |
| 2 | `APS_FRAGMENTATION` | 12 | `PACKET_CAPTURE` (reserved) |
| 3 | `INSTALL_CODES` | 13 | `LINK_AUTH` (reserved, section 13) |
| 4 | `KEY_EXPORT` (network/link keys readable) | 14 | `EZSP_HASHED_TCLK` |
| 5 | `IEEE_REWRITABLE` (repeatable IEEE override) | 15 | `BACKUP_RESTORE` |
| 6 | `HOST_BACKED_TABLES` | 16 | `MANUFACTURER_CODE` |
| 7 | `NCP_FW_UPDATE` | 17 | `GROUP_MEMBERSHIP` |
| 8 | `GREEN_POWER_PROXY` | 18 | `TX_POWER` |
| 9 | `ENERGY_SCAN` | 19 | `INTERPAN` (reserved) |
| 20 | `GREEN_POWER_SINK` (combo sink, 7.11) | 21 | `PTA_COEX` (external 802.15.4/Wi-Fi coexistence wired and supported, 11.5) |
| 22 | `UART_FLOW_CONTROL` (RTS/CTS active on this link) | 23 | `ACTIVE_SCAN` (`NWK_ACTIVE_SCAN`) |
| 24 | `APS_GROUP_TABLE` (`TBL_READ`/`TBL_STATS` of table `0x0D`, `BKP_EXPORT_BEGIN` flags bit3, `APS_GROUP` restore; 8.5, 9.3–9.5) | 25 | `CHILD_POLL_EVENTS` (`EVT_CHILD_POLL` once the host sets `host_caps` bit4; config `0x000B`; 7.2) |
| 26 | `ROUTE_RECORD_EVENTS` (the image can report Route Records: `EVT_ROUTE_RECORD` once the host sets `host_caps` bit5, and only while the concentrator runs, config `0x000D` mode ≠ 0; 7.2) | 27 | `INSTALL_KEYS` (`SEC_SET_INSTALL_KEY`, `NWK_PERMIT_JOIN` flags bit1, capacity 22, DIAG `0x0506`; 7.2, 7.5) |
| 28 | `LINK_KEY_BATCH` (`TBL_PUSH` stores the link keys of a request together and keeps the origin of a negotiated key; 8.5) | 29–63 | reserved |

Capacities (`{u8 id, u32 value}` list):

| ID | Capacity | ID | Capacity |
|---:|---|---:|---|
| 1 | `max_aps_inflight` | 8 | `max_host_endpoints` |
| 2 | `max_children` | 9 | `group_table` |
| 3 | `link_key_cache` | 10 | `binding_table` |
| 4 | `address_map_cache` | 11 | `neighbor_table` |
| 5 | `source_route_cache` | 12 | `route_table` |
| 6 | `max_asdu` (unfragmented) | 13 | `max_restore_records_per_put` |
| 7 | `fc_stride` (reservation size) | 14 | `max_source_route_relays` |
| 15 | `gp_sink_table` | 16 | `gp_proxy_table` |
| 17 | `max_ncp_requests` (outstanding NCP → host requests, default 8) | 18 | `max_tc_devices` (TC-device cache incl. pinned) |
| 19 | `host_response_bytes` (response budget per endpoint, 5.10) | 20 | `tx_power_min_dbm` (two's-complement `i32`; only with capability bit 18) |
| 21 | `tx_power_max_dbm` (as 20) | 22 | `install_key_table` (`SEC_SET_INSTALL_KEY` entries held at once: 8; 0 without capability bit 27) |
| 23 | `max_restore_link_keys` (devices with a link key a restore takes, 9.4; 64 without this entry) | 24–255 | reserved |

`tx_power_min_dbm` and `tx_power_max_dbm` are the lowest and highest
`applied_dbm` that `NWK_SET_TX_POWER` can return: the product range
after its own cap, for a host UI (e.g. a number entity's bounds). An NCP
without them (capability bit 18 clear, or firmware before NCP 0.1.4)
gives the host no range: it can still clamp-probe with `NWK_SET_TX_POWER`
and replay its configured value afterwards.

### 6.7 Endpoint assignment

Each `msg_id` group has one home endpoint. The NCP rejects requests on any
other endpoint with `WRONG_ENDPOINT`. **This allocation is final for v1**
(decision 1).

| Group | IDs | Endpoint |
|---|---|---|
| SYSTEM | `0x00xx` | 1 `SYSTEM` |
| NETWORK | `0x01xx` | 2 `ZIGBEE` |
| DATA | `0x02xx` | 2 `ZIGBEE` |
| ZDO | `0x03xx` | 2 `ZIGBEE` |
| SECURITY | `0x04xx` | 2 `ZIGBEE` |
| TABLES | `0x05xx` | 3 `TABLES` |
| BACKUP | `0x06xx` | 4 `BULK` |
| DIAG | `0x07xx` | 1 `SYSTEM` |
| FIRMWARE | `0x08xx` | 4 `BULK` |
| LOG | `0x09xx` | 5 `LOG` |
| GREEN POWER | `0x0Axx` | 2 `ZIGBEE` |
| Experimental | `0xF0xx`–`0xFFxx` | any ≥ 32 |

Within a group, `0x00`–`0x7F` in the low byte are requests and `0x80`–`0xFF`
are events.

---

## 7. Command set v1

Runtime mapping legend:

- **E**: an existing zigbee-rs API implements the behaviour (mostly
  host-tested).
- **P**: a primitive exists, but the runtime or app needs new exposure or an
  extension.
- **N**: new work.

Request payloads are listed first. Responses always start with `status`; any
fields after it are shown as "→ …". Events list their full payload.

### 7.1 SYSTEM (`0x00xx`, endpoint 1)

| ID | Name | Request payload | Response after `status` | Map |
|---|---|---|---|---|
| `0x0001` | `SYS_NEGOTIATE` | `u8 major_min, u8 major_max, u64 host_caps, u8 name_len, name[]` | `u8 major, u8 minor, u64 ncp_caps, u8 n, n×{u8 id, u32 value}, u8 fw_len, fw[], [8] build_id, u8 chip` | N |
| `0x0002` | `SYS_GET_INFO` | — | `[8] ieee_factory, [8] ieee_active, u8 ieee_source (0 factory, 1 override), u16 chip_rev, u32 flash_size, u8 transport (1 USJ, 2 UART), u32 uart_baud (0 for USJ), u8 uart_flow (0 none, 1 RTS/CTS), u8 board_len, board[], u8 product_len, product[]` | N |
| `0x0003` | `SYS_RESET` | `u8 mode (0 reboot, 1 reboot to bootloader, 2 factory reset: the `NWK_LEAVE_RESET` wipe without flags, local, then a reboot), u32 confirm` (`0x46524553` "FRES" for mode 2) | — (the response is sent before reset; for mode 2 after the wipe, whose failure it reports, and then without a reboot) | P (factory reset of stores exists) |
| `0x0004` | `SYS_GET_STATUS` | — | `u8 network_state, u32 uptime_s, u16 free_aps_slots, u16 host_absent_queue, u16 dirty_writebacks, u8 restore_in_progress, u8 flags (bit0 key export locked, bit1 paging active, bit2 PTA coex enabled, bit3 GP sink commissioning open, bit4 permit join open)` | N |
| `0x0005` | `SYS_SET_CONFIG` | `u8 n, n×{u16 id, u8 len, value[]}` | `u8 n, n×{u16 id, u8 status}` | N |
| `0x0006` | `SYS_GET_CONFIG` | `u8 n, n×u16 id` | `u8 n, n×{u16 id, u8 status, u8 len, value[]}` | N |
| `0x0007` | `SYS_ECHO` | `data[]` (≤ 64) | `data[]` | N |
| `0x0008` | `SYS_SET_IEEE` | `[8] ieee` (all `FF` = revert to factory) | — | E (`products/esp32-zigbee-ncp` identity item applied at boot; the NCP also sets the MAC PIB and NIB at once while no network runs) |
| `0x0009` | `SYS_SET_UART` | `u32 baud, u8 flow (0 none, 1 RTS/CTS), u16 apply_delay_ms` | — (sent at the old rate; see the rule below) | N |
| `0x0080` | `EVT_NCP_READY` | `u32 ncp_cookie, u8 reset_reason, u8 network_state (0 none, 1 formed-down, 2 up), u32 table_epoch, u32 nwk_fc_limit, u32 aps_fc_limit, u16 dirty_writebacks, u32 dropped_indications` | event | N |
| `0x0081` | `EVT_INDICATIONS_DROPPED` | `u8 endpoint, u8 reason (1 host absent, 2 no credit, 3 queue full), u32 count, u32 first_ms, u32 last_ms` | event | N |
| `0x0082` | `EVT_FATAL` | `u8 kind, u32 code, u8 len, text[]` (sent just before a deliberate reset) | event | N |
| `0x0083` | `EVT_PROTOCOL_ERROR` | `u8 endpoint, u16 msg_id, u8 reason` | event | N |
| `0x0084` | `EVT_STACK_FAILING` | `u32 since_ms, u32 failures, u32 restart_ms` | event | N |

**A stack that keeps failing.** When the steps of a running stack have failed
for 10 s, the NCP sends `EVT_STACK_FAILING` once: for how long, how often, and
in how many ms it restarts. A step that succeeds ends the failure only if it
did the work that failed. After 60 s it sends `EVT_FATAL` with kind 2 (`code`:
the failed steps) and reboots half a second later, at most once in 60 s and
only with a host session, because after a boot the network waits for
`NWK_INIT`. The network and all stores stay; the host resumes as after any
other reboot. While a firmware transfer (from `FW_BEGIN` to `FW_ACTIVATE` or
`FW_ABORT`) or a restore (to its commit or abort) is open, the NCP does not
restart, because the transfer may be the repair; `restart_ms` is then the
earliest time. A transfer without a request for 10 minutes counts as
abandoned. A trial image is not confirmed by this restart: one without
`FW_CONFIRM` is rolled back by it, as by any reset (7.9). `EVT_FATAL` kind 1 is the partition layout that does not fit
(11.5). A host that does not know `EVT_STACK_FAILING` ignores it.

Config IDs (v1):

| ID | Setting |
|---|---|
| `0x0001` | `host_absent_queue_len` |
| `0x0002` | `tbl_lookup_timeout_ms` (default 250) |
| `0x0003` | `tbl_miss_queue_len` (default 8) |
| `0x0004` | `zdo_forward_handled` (default 1) |
| `0x0005` | `aps_ack_timeout_ms` |
| `0x0006` | `indirect_timeout_ms` |
| `0x0007` | reserved (key-export locking is the command `SEC_LOCK_KEY_EXPORT`, 7.5) |
| `0x0008` | `log_level` |
| `0x0009` | `coex_enable` (0/1; volatile, default 0; only when `PTA_COEX`; the embedded hub drives it from its Wi-Fi state, 11.5; reads 0 once the NCP has turned PTA off after an OS-adapter fault, and setting 1 then fails with `FAILURE` until the next boot) |
| `0x000A` | `coex_tx_priority_mask` (bit0 MAC ACK frames, bit1 GP timed TX, bit2 TC/key transport, bit3 all) |
| `0x000B` | `child_poll_interval_ms` (`u16`, 250..=60000, default 2000; volatile; only with `CHILD_POLL_EVENTS`, else `UNSUPPORTED_COMMAND`): the shortest time between two `EVT_CHILD_POLL` of one child (7.2) |
| `0x000C` | `tc_require_key_exchange` (`u8` 0/1, default 0; volatile): `bdbTrustCenterRequireKeyExchange`. 0 admits a device that never starts the Trust Center link-key exchange (legacy, pre-R21 devices) on the global key; 1 removes a joined device that has not completed the exchange within the join timeout (15 s), the BDB default. Devices that start the exchange get and verify a unique key either way (7.5). Set it before `NWK_INIT`/`NWK_FORM` after every `EVT_NCP_READY`; it survives `NWK_LEAVE_RESET` and formations, not a reboot. `UNSUPPORTED_COMMAND` from an NCP without the setting (before NCP 0.1.5, which always required the exchange) |
| `0x000D` | `concentrator` (`u8 mode (0 off, 1 low-RAM, 2 high-RAM), u16 min_s, u16 max_s, u8 radius`, the `NWK_CONCENTRATOR` layout; volatile; only with capability bit 1 `CONCENTRATOR`, else `UNSUPPORTED_COMMAND`): many-to-one concentrator operation (R22 §3.6.3.5.1, 7.2 `NWK_CONCENTRATOR`). Default high-RAM, 10 s, 60 s, radius 0 (= 30) on the full-capacity images (EFR32MG24, ESP32-H2/C6), off on the compact CC2652P7 tier (its 64-entry source-route cache is half its 128-device network; a host may turn on low-RAM or high-RAM). Reads always return 6 bytes; a write takes 6 bytes, or 1 byte (the mode, keeping the intervals and radius), e.g. `[0]` to turn it off when a vendor's routers misbehave. `min_s` 5..=3600 is the shortest time between two many-to-one Route Requests (MTORRs) and the earliest a repair MTORR follows the previous one; `max_s` 0 (MTORRs at network start and on repairs only) or 30..=3600, not below `min_s`, is `nwkConcentratorDiscoveryTime`; `radius` is `nwkConcentratorRadius`, 0 = 30. Anything else is `INVALID_PARAMETER` and changes nothing; the intervals are checked in mode 0 too. Turning it on (or changing it) sends an MTORR at once when the network is up, and every network start (`NWK_INIT`, `NWK_FORM`, a restore) sends one. Survives `NWK_LEAVE_RESET` and formations, not a reboot: a host that changed it replays it after every `EVT_NCP_READY`. Behaviour: 7.2 `NWK_CONCENTRATOR` |

`reset_reason` values: 0 unknown, 1 power-on, 2 software, 3 watchdog, 4
brown-out, 5 firmware update, 6 fatal, 7 host request, 8 host EN/BOOT line
(embedded host).

**`SYS_SET_UART` rule.**

1. The NCP answers `SUCCESS` at the old rate.
2. Both sides switch after `apply_delay_ms`.
3. The host then sends `RESET_REQ` at the new rate. The link session is
   re-established; the NCP cookie is unchanged, so this is a `PEER_RESYNC`.
4. If the NCP receives no valid frame within 3 s at the new rate, it reverts
   to the previous rate and flow-control setting. A host that gets no
   `RESET_ACK` within 2 s also reverts.

The setting is volatile: the product default is restored on reboot.
Enabling `flow = 1` is refused with `UNSUPPORTED_COMMAND` unless the board
has RTS/CTS wired (`UART_FLOW_CONTROL` capability semantics, 11.5).

`chip` values: 1 ESP32-H2, 2 ESP32-C6, 3 nRF52840, 4 EFR32MG21, 5 EFR32MG22,
6 TLSR8258, 7 BL702, 8 STM32WB55, 9 CC2340R5, 10 CC2652P, 11 CC2652P7,
12 EFR32MG24, 13 ESP32-S31.

### 7.2 NETWORK (`0x01xx`, endpoint 2)

| ID | Name | Request payload | Response after `status` | Map |
|---|---|---|---|---|
| `0x0101` | `NWK_INIT` | `u32 nwk_fc_floor, u32 aps_fc_floor` (host checkpoint floors, 0 = none) | `u8 network_state`; `NOT_FORMED` if NV has no network. Completes with `EVT_NETWORK_STATE`. | E (`CoordinatorApp`/`TrustCenterCoordinatorApp::initialize` persisted path) + N (floors) |
| `0x0102` | `NWK_FORM` | `u32 channel_mask, u16 pan_id (FFFF = random), [8] ext_pan_id (0 = random), [16] network_key (0 = random), u8 key_seq, u8 nwk_update_id, i8 tx_power (0 = keep the current power: the product default, or the last `NWK_SET_TX_POWER` of this power cycle; set exactly 0 dBm with `NWK_SET_TX_POWER` after the formation), u16 nwk_manager` | accepted; `EVT_NETWORK_STATE` follows | E (BDB formation; host-supplied parameters install the network directly on the quietest channel of the mask) |
| `0x0103` | `NWK_LEAVE_RESET` | `u8 flags (bit0 keep IEEE override, bit1 keep host-endpoint registrations, bit2 announce: broadcast a NWK Leave first)` | — | E (`urgent_local_reset_and_recommission`, with bit2 `urgent_factory_reset_and_recommission`; a new network can follow in the same session). Without bit2 the wipe is local and nothing is transmitted: the routers of a network that hear its coordinator leave drop it from their neighbour and routing tables, which a wipe before a restore or a new formation must not cause. Set bit2 only for an explicit "leave network". Firmware before bit2 always broadcast the Leave and ignores the bit |
| `0x0104` | `NWK_GET_INFO` | — | `u8 state, u16 pan_id, [8] ext_pan_id, u8 channel, u32 channel_mask, u16 short, [8] ieee, u8 nwk_update_id, u16 nwk_manager, u8 key_seq, u8 security_level, i8 tx_power, u8 stack_profile`. With `state` 1 (formed, not started: after a reboot, before `NWK_INIT`) the fields are the stored network's identity: PAN ID, EPID, channel, update ID and key sequence from NV, `short` 0x0000, `nwk_manager` 0x0000, `tx_power` unknown (Z11). Otherwise `tx_power` is the antenna output the radio is programmed with (as `NWK_SET_TX_POWER.applied_dbm`), `0x7F` while unknown | E |
| `0x0105` | `NWK_PERMIT_JOIN` | `u8 duration_s, u16 target (0xFFFC all routers + NCP, 0x0000 NCP only, else a router), u8 flags (bit0 TC significance, bit1 install codes only)` | — Bit1 needs capability bit 27 (`UNSUPPORTED_COMMAND` without it; firmware before it ignores the bit): see "Install-codes-only joining" in 7.5 | E (`nlme_permit_joining`, `mgmt_permit_joining_req`; bit1 `TrustCenterRuntime::set_install_codes_only`) |
| `0x0106` | `NWK_ENERGY_SCAN` | `u32 channel_mask, u8 duration_exp, u8 count` | accepted; `EVT_ENERGY_SCAN_RESULT` follows strictly after the response. Works with or without a network. `channel_mask` non-empty within channels 11–26, `duration_exp` ≤ 14, `count` ≥ 1 and at most 60 s in total (`count` × channels × (2^`duration_exp` + 1) × 15.36 ms), else `INVALID_PARAMETER`; `IN_PROGRESS` while a scan runs. Each channel is one MLME-SCAN (ED) of `(2^duration_exp + 1)` superframe periods, above `duration_exp` 6 (1 s) several of that length whose maximum counts; the radio returns to the operating channel after each, and the NCP serves the link and the stack in between. Frames sent to the NCP while it measures another channel are lost (MAC retries, SED polls); hub default `duration_exp` 4, `count` 1: 16 × 261 ms | E (capability bit 9; ESP32, CC26x2 and nRF52840 NCPs) |
| `0x0107` | `NWK_CHANGE_CHANNEL` | `u8 channel, u8 nwk_update_id (0 = current+1)` | accepted; `EVT_CHANNEL_CHANGED` follows. Needs the network up. The NCP broadcasts `Mgmt_NWK_Update_req{ScanChannels = 1 << channel, ScanDuration 0xFE, update ID}` to `0xFFFD`, commits the channel and update ID to NV (a reboot from then on resumes on the new channel), answers, and tunes the radio `nwkNetworkBroadcastDeliveryTime` (9 s) later; then `EVT_CHANNEL_CHANGED`. The current channel completes at once without a broadcast. `BUSY` while a change is pending; `INVALID_PARAMETER` outside 11–26. Sleepy end devices find the network again by their rejoin scan. | E (ESP32/CC26x2 NCP: broadcast through the data path, `nlme_set_channel`) |
| `0x0108` | `NWK_SET_TX_POWER` | `i8 dbm` | `i8 applied_dbm`: the antenna output the radio produces, clamped to the product range and rounded down to a radio step (ESP32-H2 −24…+20 dBm, ESP32-C6 −15…+20 dBm, 3 dB steps from the minimum, ESP-IDF `ieee802154_txpower_convert`; ESP32-S31 −24…+21 dBm in 3 dB steps, the PHY library's table as read on the lab board; EFR32MG24: the RAIL PA table entries, 20 dBm PA −24…+20 dBm in 29 steps, 10 dBm PA −30…+10 dBm in 20 steps, each reported as its RAIL estimate rounded up to whole dBm, so `applied_dbm` ≤ `dbm` and setting `applied_dbm` again selects the same entry; CC2652P7: the TI PA table entries of the board's RF design, standard PA −20…+5 dBm (15 steps) and the +20 dBm PA 14…20 dBm, on RF-BM-2652P4I gateways also its 10 dBm setting 6…10 dBm (a request of 11–13 dBm gets 10 dBm); nRF52840: the `RADIO.TXPOWER` steps −40, −20, −16, −12, −8, −4, 0, +2…+8 dBm, plus the PA gain with a front end; capacities 20/21 give the range). Volatile: kept across `NWK_INIT`, `NWK_LEAVE_RESET` and formations with `tx_power` 0, lost at an NCP reset (the host replays it, 12.4). With or without a network | E (MAC PIB `PhyTransmitPower`; capability bit 18 when the platform knows its steps: ESP32, EFR32MG24, CC26x2 and nRF52840 NCPs) |
| `0x0109` | `NWK_CONCENTRATOR` | `u8 mode (0 off, 1 low-RAM, 2 high-RAM), u16 min_s, u16 max_s, u8 radius` | — Sets config `0x000D` (same layout, validation and defaults, 7.1), with or without a network; `UNSUPPORTED_COMMAND` without capability bit 1. A concentrator sends a many-to-one Route Request (MTORR, NWK and payload destination `0xFFFC`, path cost 0, not retried; many-to-one 1 = high-RAM, 2 = low-RAM) at every network start, every `max_s`, and as a repair no sooner than `min_s` after the previous one when a Network Status 0x0B/0x0C report arrived, a source-routed frame failed at its first relay, an APS-acknowledged unicast to anything but the NCP's own end-device child ran out of retries, or a unicast to a device several hops away found neither a source route nor a route (once per such device until it records a path, and at most one such repair per `max_s` (60 s when `max_s` is 0) for all devices together: misses within `max_s` of the startup MTORR, an `NWK_CONCENTRATOR` MTORR, a miss repair or any MTORR sent after a miss add none, so a host's burst after a reboot costs only the startup MTORR). Routers answer with a Route Record before their next frame to the NCP; the NCP keeps the latest path per device (`source_route_cache`, capacity 5; idle ones expire after 600 s) and source-routes the unicasts it originates over it (relay count n, index n − 1, MAC destination the last relay), except to a direct neighbour or child; with no path it uses its routing table (including the route through the parent that reported a join, which also drops an older path) or route discovery; a path too long for the frame is skipped for that frame. Network Status 0x0B/0x0C drop the path. Off: no MTORRs and no source routing (learned paths age out), and a Route Record still addressed to the NCP (a router's many-to-one route from before) is dropped: not stored and not reported. Hosts never need to send relays (`HOST_SOURCE_ROUTES` is not advertised). EmberZNet equivalent: `setConcentrator(on, HIGH_RAM, minTime 10, maxTime 60, routeErrorThreshold 1, deliveryFailureThreshold 1, maxHops 0)` (bellows sets `routeErrorThreshold` 3, which a small network may never reach: a router whose many-to-one route failed reports once and stays cut off until the next MTORR) | E (`NwkLayer::configure_concentrator`; capability bit 1; host-tested, and lab-tested on hardware: an nRF52840 NCP with two EFR32MG24 zigbee-rs routers and a sleepy end device behind one of them, 12 h, plus 3 h with the repair policy above; low-RAM mode and paths of more than one router relay not yet) |
| `0x010A` | `NWK_ACTIVE_SCAN` | `u32 channel_mask, u8 duration_exp` | `u8 n, n×{u8 channel, u16 pan, [8] epid, u16 src, u8 lqi, i8 rssi, u8 permit, u8 stack_profile, u8 update_id}`, sent when the scan is complete (synchronous: no event; host timeout 2 × scan time + 15 s, scan time = channels × (2^`duration_exp` + 1) × 15.36 ms). Works with or without a network: one MLME-SCAN (active: beacon request, then the beacons) per channel, the NCP serving the link and the stack between channels and returning to the operating channel after each; frames sent to the NCP during a channel's window are lost (MAC retries, SED polls). `channel_mask` non-empty within 11–26 and `duration_exp` ≤ 6, else `INVALID_PARAMETER`; `IN_PROGRESS` while an active or energy scan runs. One record per Zigbee beacon heard in the order heard (the host deduplicates), at most 25; beacons of other protocols (Thread, plain IEEE 802.15.4) and beacons without a Zigbee payload or with an all-zero EPID are skipped; `epid` in air byte order; `src` `0xFFFF` for a beacon with an extended source; `permit` the superframe's association-permit bit; `rssi` the antenna power from the frame's LQI by the radio's mapping (ESP32: −100…−20 dBm, a stronger signal reads −20), `-128` when the platform does not know it. A failed channel ends the scan: `FAILURE` with the beacons heard so far | E (capability bit 23; ESP32, CC26x2 and nRF52840 NCPs) |
| `0x010B` | `NWK_ADD_ENDPOINT` | `u8 ep, u16 profile, u16 device_id, u8 version, u8 n_in, n_in×u16, u8 n_out, n_out×u16` | — (`NO_SPACE` beyond `max_host_endpoints`; `INVALID_PARAMETER` for `ep` outside 1..=240 or more than 16 clusters in a list) | E (`ZigbeeDevice::register_host_endpoint`: the ZDO registry the server answers from; `max_host_endpoints` = 8; registering an endpoint again replaces it, including the product profile's endpoint with that number; registrations are RAM only and cleared by `NWK_LEAVE_RESET` without flags bit1; an NCP with the GP combo also answers for its own endpoint 242, device 0x0066, which the host cannot replace or clear) |
| `0x010C` | `NWK_SET_MANUFACTURER_CODE` | `u16 code` | — The manufacturer code of the NCP's node descriptor, which its ZDO server answers `Node_Desc_req` with (some LUMI/Aqara devices check that their coordinator answers `0x115F` while they join; the hub sets it for their join, `docs/coordinator-boundary.md` of zigbee-rs-hub). With or without a network; volatile: kept across `NWK_INIT` and `NWK_LEAVE_RESET`, the image's (`0x0000`) again after an NCP reset (the host replays it, 12.4). `UNSUPPORTED_COMMAND` from NCP images before it | E (`ZdoLayer::set_node_descriptor`) |
| `0x010D` | `NWK_GROUP_MEMBERSHIP` | `u8 op (1 add, 2 remove, 3 clear), u16 group, u8 ep` | — Needs the network up. `ep` 1..=240 or the GP endpoint 242, `group` ≤ `0xFFF7`. Remove is idempotent; clear removes `ep` from every group (`group` ignored). `NO_SPACE` when the table is full. Persisted with the APS tables. Hosts read the table with `TBL_READ` of table `0x0D` (`APS_GROUP` records, 8.5) and back it up with `BKP_EXPORT_BEGIN` flags bit3 (9.5). | E (APS group table, 16 groups × 8 endpoints, capacity 9 `group_table`; capability bit 17, reads and backup bit 24) |
| `0x010E` | `NWK_REMOVE_DEVICE` | `u16 nwk, [8] ieee, u8 flags (bit0 rejoin, bit1 remove children, bit2 TC remove via parent)` | — | E (TC Remove-Device/leave journal) + P |
| `0x0180` | `EVT_NETWORK_STATE` | `u8 state (0 down, 1 forming, 2 up, 3 leaving), u8 reason, u8 zb_status, u16 req_tid` | event | N |
| `0x0181` | `EVT_DEVICE_JOINED` | `u16 nwk, [8] ieee, u16 parent_nwk, u8 join_type (0 association, 1 secured rejoin, 2 unsecured/TC rejoin, 3 direct), u8 capability, u8 decision (0 admitted, 1 denied)` | event | E (`TrustCenterHostEvent::Joined`: one event per Trust Center Update-Device join decision, through any parent including the NCP itself; `capability` is reconstructed from the neighbour entry for a child of the NCP and 0 for a device that joined through another parent; `parent_nwk` `0xFFFF` when unknown. Sent at once, never held back for a key exchange. `Device_annce` is forwarded as an indication, not as this event. After NCP 0.1.5 the NCP also routes a device reported by a router neighbour through that parent from this moment, so a unicast sent at once goes to the parent instead of into a Route Request the parent may not answer yet (R22 §4.6.3.2.1). The parent may still drop such a frame until the device is authorized (`EVT_DEVICE_AUTHORIZED`); the host's retry then gets through) |
| `0x0182` | `EVT_DEVICE_AUTHORIZED` | `u16 nwk, [8] ieee, u8 result (0 key delivered, 1 TCLK verified, 2 failed), u8 link_key_type` | event | E (`TrustCenterHostEvent::Authorized`: result 0 when the device first uses the network key it was sent (its first authenticated `Device_annce`, also relayed through its parent, or its Request-Key, whichever comes first; NCP 0.1.5 and later, before only a Request-Key that came first), 1/2 at the Verify-Key decision; `link_key_type` 0 global default TCLK, 1 a key of the device's own (unique, install-code or provisioned TCLK). A legacy device that never starts the link-key exchange gets result 0 only. Hosts may interview a device at result 0; they should not wait for 1) |
| `0x0183` | `EVT_DEVICE_LEFT` | `u16 nwk, [8] ieee, u8 flags (bit0 rejoin, bit1 removed by TC, bit2 reported by parent), u8 reason (0 unknown, 1 NWK Leave heard by the NCP, 2 parent's Update-Device "device left", 3 Trust Center removal, 4 child of the NCP aged out)` | event | E (NWK Leave indications of neighbours with the rejoin bit and aged-out children: `NwkLayer::take_host_departure`; parent reports and removals: `TrustCenterHostEvent`; `ieee` all zero when unknown. A child of the NCP is reported once, from its Leave) |
| `0x0184` | `EVT_ADDRESS_CHANGED` | `[8] ieee, u16 old_nwk, u16 new_nwk, u8 cause (0 announce, 1 conflict)` | event | P |
| `0x0185` | `EVT_ROUTE_RECORD` | `u16 src_nwk, [8] src_ieee (0 if unknown), u8 n, n×u16 relays` (Route Record order: entry 0 is nearest the originator, the last the NCP's neighbour; none for a neighbour) | event | E (capability bit 26, `host_caps` bit5; at most one per device per discovery period unless its path changed; below) |
| `0x0186` | `EVT_NWK_STATUS` | `u16 dst, u8 nwk_status, u16 reporter` | event | P |
| `0x0187` | `EVT_PAN_ID_CONFLICT` | `u16 conflicting_pan, u8 count` | event | P (`conflict.rs`) |
| `0x0188` | `EVT_PERMIT_JOIN_STATE` | `u8 remaining_s` | event: the NCP's own permit-join window (0 closed, 255 no time limit). Sent when it opens or closes (host request, expiry, a `Mgmt_Permit_Joining_req` from the network), when it is re-armed (the remaining time grows), after every successful `NWK_PERMIT_JOIN`, and once per session while it is open. The per-second countdown is not sent. | E |
| `0x0189` | `EVT_CHANNEL_CHANGED` | `u8 channel, u8 nwk_update_id, u16 req_tid` | event (`channel` is the one the radio is on; a failed tune reports the old channel, NV already holds the new one) | E |
| `0x018A` | `EVT_ENERGY_SCAN_RESULT` | `u16 req_tid, u8 status, u8 n, n×{u8 channel, i8 max_rssi_dbm, u8 energy}` | event: channels in ascending order, the highest value of the `count` passes. `energy` is the IEEE 802.15.4 ED scale (0..255); `max_rssi_dbm` its dBm value by the radio's mapping (ESP32: linear −100…+5 dBm; nRF52840: −92 dBm + `energy`/4, `energy` = 4 × `EDSAMPLE`), `-128` when the platform does not know it (CC26x2). A failed measurement ends the scan: `status` `FAILURE` with the channels measured so far | E |
| `0x018B` | `EVT_SCAN_PROGRESS` | `u16 req_tid, u8 scan (0 energy, 1 active), u8 channel, u8 channels_done, u8 channels_total, u8 networks_found` | event, best effort (dropped when the queue is full; no capability bit): after each channel of a running `NWK_ENERGY_SCAN` (`channels_total` = channels × `count`, `channels_done` counted across passes, `networks_found` 0) or `NWK_ACTIVE_SCAN` (before its response; `networks_found` = beacons recorded so far). Not sent for the NCP's internal scans (formation, rejoin) | E |
| `0x018C` | `EVT_CHILD_POLL` | `u16 nwk, [8] ieee (all zero when unknown), u8 flags (bits 1–0 ack_frame_pending: 0 the ACK carried Frame Pending = 0, 1 Frame Pending = 1, 2 not known exactly, 3 reserved and read as 2; bits 7–2 reserved, 0), u16 unreported` | event, only with capability bit 25 and only to a host that set `host_caps` bit4: a child of the NCP polled it (MAC Data Request). Rate-limited per child and globally; `unreported` counts this child's polls since its previous report that were not reported. See "Child poll events" below | E (host-tested) |

**RF front-end modules (external PA/LNA).** Every power and level on this
interface is **antenna-referred**, with or without a FEM, so no capability
bit is needed and a host never applies FEM gains itself. `NWK_SET_TX_POWER`
`dbm` (and `NWK_FORM`/restore `tx_power`) is the requested output at the
antenna port. An NCP with a FEM caps it at the product's regulatory
maximum and programs the radio with `dbm − PA gain`, rounded down to a
supported radio step. It must return the effective antenna output in
`applied_dbm`, which on nRF52 is `TxPowerSplit::antenna_dbm` from
`NrfFemPhy`. `applied_dbm` can therefore be lower than the request, for
example 18 for a request of 20 with a 22 dB PA. RSSI, LQI and energy-scan
values exclude the LNA gain. This is `zigbee-mac` `fem`, with the nRF52
backend `nrf-fem`, which is hardware-unverified; see the nRF platform
guide. No current NCP image has a FEM.

**Child poll events (`EVT_CHILD_POLL`, capability bit 25).** A sleepy end
device is reachable only right after it polls its parent with a MAC Data
Request. `EVT_CHILD_POLL` tells the host that a child of the NCP just
polled, so that a host holding frames for a silent device knows it is awake.

- **Opt-in.** The NCP announces bit 25 `CHILD_POLL_EVENTS`; it sends the
  event only in a session whose `SYS_NEGOTIATE` set `host_caps` bit4
  `CHILD_POLL_EVENTS` (8.8). A host that does not set the bit never
  receives it. Every negotiation starts the rate limiter afresh (no child
  tracked, full bucket). Polls received while no such host is negotiated
  are discarded, never reported late.
- **Which polls.** Data Requests with a short source on the NCP's PAN from a
  child of the NCP (neighbour relationship child or unauthenticated child),
  serviced by the stack. Polls with an extended source (a device fetching
  its Association Response) and polls of devices that are not children are
  not reported. Children of other routers poll their own parent; the NCP
  never sees those polls.
- **Payload.** `nwk`; `ieee` from the neighbour table, the address map or
  the Trust Center table, all zero when none knows it; `flags` bits 1–0 the
  Frame Pending bit of the MAC ACK that answered this poll; `unreported`
  (saturating) this child's polls since its previous report that the NCP
  did not report, 0 when there were none or the NCP started tracking the
  child with this poll. 13 bytes; 20 with the message header.
- **Frame Pending.** The bit the NCP built the poll's MAC ACK with (also
  for an ACK the radio then abandoned as late; the child repeats an
  unacknowledged poll). 1: a frame was queued for the child; the child stays
  awake to receive it. 0: nothing was queued; the child turned its receiver
  off after the ACK, so a frame queued now waits for its next poll. 2: not
  known exactly. A value is reported only when it cannot be wrong: a backend
  whose record can be wrong, even in a documented race, reports 2
  (`zigbee-mac` `PollAckReport`). Per NCP image:

  | NCP image | Value | Source |
  |---|---|---|
  | EFR32MG24 (EFR32 Series 2, HAL `isr-ack`) | 0 or 1, exact | The `FRC` interrupt queues every poll it acknowledged with its ACK's bit; a poll it could not acknowledge in time is dropped, never reported |
  | ESP32-H2 / ESP32-C6 | 0 or 1, exact | The RX-done hook's decision, matched to the dequeued poll through a log of (source, sequence, bit). A poll whose decision the log lost, or cannot tell from a retransmission acknowledged the other way, is dropped by the PHY (as if the radio queue had dropped it), never reported |
  | CC2652P7 (CC26x2) | 0 or 1, exact | The RF core's own source-match index appended to each frame: auto-pend set the ACK's bit from that same match |

  Other parents (no NCP image today): software-ACK PHYs and the nRF52
  interrupt PHY report 0 or 1 exactly; TLSR8258 reports 0 for the polls its
  ACK path marked and 2 for the rest (a poll without PAN ID compression is
  acknowledged with 0 unmarked); BL702 reports 2 (its marks are derived from
  a table mirror and a table update can race them either way); EFR32
  Series 1, PHY6222 and CC2340 report 2 (no Frame Pending table).
- **Rate limits.** A poll is *due* when it is the first poll of a child the
  NCP tracks, when its Frame Pending value differs from the child's last
  report, or when `child_poll_interval_ms` (config `0x000B`, default 2000,
  250..=60000) has passed since that report. Other polls are coalesced into
  the next report's `unreported`. A due poll is reported if a global token
  is available (bucket of 16, one token per 100 ms: 10 reports/s, about
  350 B/s on the wire, 3 % of 115 200 baud) and the ZIGBEE queue can still
  take a full-size `EVT_APS_DATA_INDICATION` after the report; otherwise it
  is dropped and the child's next poll is due again. The NCP tracks 32
  children (16 in the compact CC2652P7 image) and replaces the least
  recently reported one; a replaced child's next poll counts as a first
  poll, still bounded by the global bucket. Counters `0x0706`–`0x0708`
  (7.8) count reports, coalesced polls and dropped polls of an opted-in
  session.
- **Host guidance.** Treat a report as "this device is awake and polling
  now": refresh its last-seen time and flush the frames held for it with
  `APS_DATA_REQUEST` (`tx_options` bit5, extended timeout, within
  `max_aps_inflight`). The NCP queues them indirectly and delivers each at
  a following poll; a device that keeps polling quickly after an exchange
  receives them within its fast-poll interval. With value 1 the NCP is
  already delivering a queued frame; its `EVT_APS_DATA_CONFIRM` follows.
  With value 2 assume nothing about the queue. Absence of reports is not
  absence of polls (rate limits, drops, children of other routers): keep
  End Device Timeout and `EVT_DEVICE_LEFT` as the liveness authority, and
  read `DIAG_GET_CHILDREN.last_poll_ms` for an exact age.
- **Validation.** Host-tested only: the `zigbee-zrhp` codec and the
  `messages.json` vectors, the MAC's report per `PollAckReport` level (and
  the CC26x2 and nRF52 marks both ways), the NWK poll queue, and the NCP
  over a mock MAC (opt-in, fields, per-child interval, Frame Pending change,
  global cap, config, counters). No hardware run.

**Route Record events (`EVT_ROUTE_RECORD`, capability bit 26).** While
the NCP runs as a many-to-one concentrator (`NWK_CONCENTRATOR`), routers
send it a Route Record before their next frame after each MTORR (a parent
on behalf of its end-device child), listing the relays the frame passed.
The NCP keeps the paths for its own source routing; `EVT_ROUTE_RECORD`
also tells the host, which can draw each device's actual path to the
coordinator (a network map) without asking anyone over the air.

- **Opt-in.** The NCP announces bit 26 `ROUTE_RECORD_EVENTS`; it sends the
  event only in a session whose `SYS_NEGOTIATE` set `host_caps` bit5
  `ROUTE_RECORD_EVENTS` (8.8). Bit 26 says the image *can* report: records
  flow only while the concentrator runs (config `0x000D` / `NWK_CONCENTRATOR`
  mode ≠ 0; the default of the full-capacity images, off on the `compact`
  tier). A host that relies on the events (a network map) reads config
  `0x000D` after resuming and after each `NWK_CONCENTRATOR` it sends; with
  mode 0 it gets none. Without such a host the stack records
  nothing for it. Every negotiation starts afresh (full bucket, queued
  records forgotten); a device whose last report a host got stays reported
  until its interval passes or its path changes.
- **Which records.** Every Route Record the NCP accepts as a concentrator:
  one event per record, relays as received (Route Record order: the first
  nearest the device, the last the NCP's neighbour; none for a
  neighbour). Records the NCP refuses (more relays than it can source-route
  over, `MAX_SOURCE_ROUTE_RELAYS` 8, malformed) and records while it is no
  concentrator (it drops them without storing them) are not reported. `src_ieee` from the address map, the
  neighbour table or the Trust Center table, all zero when none knows it.
  At most 27 bytes; 34 with the message header.
- **Rate limits.** A record is *due* when the device's path differs from
  the one stored (a new device, another path; also a path learned from
  another device's record, of a relay on it), when no host got the device's
  path yet, or when the discovery period (`max_s` of `NWK_CONCENTRATOR`, 60 s
  when periodic MTORRs are off) has passed since its last report. Others
  are held back (counter `0x070C`): routers re-send their record after every
  MTORR, so without the limit every device would cost an event per period.
  The time of a device's last report lives in its source-route cache entry
  (`report_age`, no extra RAM); a device evicted from the cache is new
  again. A due record is sent if a global token is available (bucket of 16,
  one token per 100 ms, as and besides `EVT_CHILD_POLL`'s) and the ZIGBEE
  queue can still take a full-size `EVT_APS_DATA_INDICATION` after it; the
  stack holds up to 4 between two service passes (the oldest is dropped when
  full). A dropped record (`0x070D`) makes the device's next record due
  again. Counters `0x070B`–`0x070D` (7.8).
- **Host guidance.** A record is the device's current path to the
  coordinator; keep the latest per device. The host never needs to send
  relays (`HOST_SOURCE_ROUTES` is not advertised): the NCP source-routes
  over the same path itself. Absence of events is not absence of a path:
  `DIAG_GET_SOURCE_ROUTES` reads the NCP's paths.
- **Validation.** Host-tested: the NWK layer's per-device interval,
  change detection, queue and opt-in, and the NCP over a mock MAC (opt-in,
  capability, fields, interval, counters). Lab-tested on hardware for 3 h
  (an nRF52840 NCP, zigbee-rs-hub opting in, two EFR32MG24 zigbee-rs
  routers and a sleepy end device behind one of them): one event per
  stored Route Record (about 25 per hour), a few held back by the
  interval, none dropped; the host's map showed the end device's exact
  path through its parent from the events.

### 7.3 DATA (`0x02xx`, endpoint 2)

`APS_DATA_REQUEST` (`0x0201`) request payload:

| Field | Size | Notes |
|---|---:|---|
| `dst_mode` | 1 | `0x01` group, `0x02` NWK, `0x03` IEEE, `0x0F` broadcast (zigpy `AddrMode` values) |
| `dst` | 2 or 8 | group / NWK / broadcast (`0xFFFF`, `0xFFFD`, `0xFFFC`, `0xFFFB`); IEEE for mode 3 |
| `dst_ep` | 1 | ignored for groups |
| `src_ep` | 1 | must be a registered host endpoint, 0 (ZDO), or 242 (GP) |
| `profile` | 2 | |
| `cluster` | 2 | |
| `tx_options` | 1 | bit0 APS ACK; bit1 APS link-key security; bit2 force route discovery; bit3 fragmentation permitted; bit4 use alias; bit5 extended timeout (sleepy destination); bit6 source route present; bit7 reserved |
| `radius` | 1 | 0 = default (2 × max depth) |
| `non_member_radius` | 1 | groups only (zigpy default 0; EZSP uses 3) |
| `priority` | 1 | 0 low, 1 normal, 2 high, 3 critical. Orders the NCP APS queue only. |
| `relay_count`, `relays[]` | 1 + 2n | only if bit6. **Path order from the coordinator** (entry 0 = first hop). n ≤ `max_source_route_relays` (8). n = 0 means "direct, no source-route subframe". Since master fd3bc03 the NWK layer also *accepts* inbound source-routed frames with an empty relay list, which some coordinators send. |
| `alias_src`, `alias_seq` | 2 + 1 | only if bit4 (GP proxy, broadcast/groupcast) |
| `asdu_len`, `asdu` | 2 + n | n ≤ `max_asdu`, or larger with fragmentation |

Response `status`:

- `SUCCESS`: queued. An `EVT_APS_DATA_CONFIRM` will follow.
- `BUSY`: the APS queue is full and nothing was queued.
- `TOO_LARGE`, `INVALID_PARAMETER` or `INVALID_STATE` (network down).

Map: **E** (`apsde_data_request`, fragmentation feature, alias) + **P**
(host-supplied relays must be installed in `SourceRouteTable` for that send;
an APS queue with a bounded in-flight count and confirm events is N).

`EVT_APS_DATA_CONFIRM` (`0x0281`): `u16 req_tid, u8 status, u8 zb_status,
u8 aps_counter, u16 dst_nwk, u8 flags (bit0 APS ACK received, bit1 via source
route, bit2 route discovery done), u16 elapsed_ms`. `status` is `SUCCESS` or
`FAILURE`. `zb_status` carries the Zigbee reason, as the APSDE-DATA.confirm
status (R22 2.2.4.1.2):

| `zb_status` | Meaning |
|---|---|
| `0x00` SUCCESS | Transmitted (and, with `tx_options` bit0, acknowledged) |
| `0xA0` ASDU_TOO_LONG | Payload too long for the destination mode or fragmentation |
| `0xA7` NO_ACK | No APS ACK after the retries, the device gave up its short address meanwhile (no retry goes to the next owner), the ACK tracking was evicted or the network was reset; also a transmission failure without a more specific status |
| `0xA8` NO_BOUND_DEVICE | Indirect (binding) addressing without a matching binding |
| `0xA9` NO_SHORT_ADDRESS | IEEE destination missing from the address map |
| `0xAD` SECURITY_FAIL | APS security requested without a usable link key |
| `0xAE` TABLE_FULL | No free slot (pending ACKs, the fragmented-transmission slot) |
| `0xD0` ROUTE_DISCOVERY_FAILED | NWK pass-through: no route to the destination was found |
| `0xD1` ROUTE_ERROR | NWK pass-through: the next hop did not acknowledge the frame (it may have received it), or the channel stayed busy and nothing repeats the frame |

Firmware before the R22 alignment (zigbee-rs master before the
`aps-status-codes` merge) reported `0xA6` for NO_ACK on some paths and `0xA8`
for a route failure; hosts should treat any non-zero `zb_status` as not
delivered.

For a unicast with `tx_options` bit0 the confirm waits for the APS ACK: it
follows once the ACK arrives (`SUCCESS`, flags bit0) or once the APS retries
are exhausted, the ACK tracking was evicted by newer acknowledged sends, or
the network was reset (`FAILURE`, `zb_status` `0xA7` NO_ACK). The NCP keeps
running the stack meanwhile (`ApsLayer::last_ack_handle` + `ack_status`).
`elapsed_ms` then counts from the transmission.

If the channel is busy when such a unicast is first sent, the MAC gives it up
after its CSMA-CA attempts, and the APS retries send it, up to three times,
1.5 s apart. The host is not told of the busy channel: that the request was
accepted does not mean that the frame was on air. The confirm carries the
outcome of the APS transaction: an ACK, or `0xA7` NO_ACK, nominally 6 s after
the request and later while the NCP is busy. NCP 0.1.17 and older confirmed
such a frame with `0xD1` at once.

Group and broadcast frames, and frames without bit0, are confirmed after the
MAC/NWK transmission. Nothing repeats them for a busy channel: the confirm
carries `0xD1` then.

Sleepy destinations. A sleepy end-device child of the NCP is reached through
the NCP's indirect queue. The NCP learns each child's poll interval from its
MAC Data Requests (the largest interval seen in the last 10 minutes) and
keeps the child's data frames queued until its next expected poll: interval
+ 25 % + 1 s, at least 8 s (the default `macTransactionPersistenceTime`),
at most 64 s and never longer than the child's End Device Timeout.

The APS ACK wait for such a child has two parts:

1. **The frame waits for the child's poll.** The wait is
   `apscAckWaitDuration` (1.5 s) plus the hold, counted from the moment the
   frame is queued. So a retry is only queued once the previous copy was
   taken or expired, never beside it.
2. **The child took the frame:** it polled, and its radio acknowledged the
   frame. From here the plain `apscAckWaitDuration` counts, whatever was left
   of the hold. If no APS ACK arrives, a retry may be queued after 1.5 s; it
   goes out at the child's next poll. Up to NCP 0.1.16 the first part went
   on: the retry was queued after 9.5 s, and in the first 10 minutes after a
   reboot (below) after up to 65.5 s.

Each retry starts again with part 1, with the hold the child has then. There
are three retries as before, however often the child polls. Only the frame
the child took changes to part 2, found by its APS counter; another frame
queued for the same child keeps its wait. An APS ACK that arrives when the
retry is already queued takes the retry back. The NCP does not use an APS
counter again while a transaction with it is open. Fragmented messages, and
frames that the NCP relays to the child for another device, are not part of
this. A radio that takes the frames over before the child
polls (STM32WB; no NCP image today) does not report the moment the child takes
them, so part 1 counts there to its end. All this applies with or without
`tx_options` bit5.

The estimates are kept in RAM only. After an NCP reboot, each sleepy child
restored from the child journal is held at the conservative bound, up to its
End Device Timeout (at most 64 s). This lasts until a poll interval longer
than the default hold is measured again, or for 10 minutes. A live child
must poll within its End Device Timeout or be aged out, so the bound is
safe. Without it, frames to a long-polling child after a reboot expired
after 8 s, and a Leave failed with NO_ACK after about 38 s. Fast-poll bursts
do not replace the bound. With bit5, a sleepy destination that is not a child of the NCP gets the
default 7.68 s indirect hold of its own parent added to each ACK wait: the NCP
does not see when it takes the frame. A confirm can therefore take up to
4 × (hold + 1.5 s) when the child does not poll.

A child is taken for silent when it has not polled for 64 s, or for longer than
its poll interval + 25 % + 1 s if that is more; after a reboot its silence
counts from there. If such a child did not take a frame within the hold, there
is no retry, and the confirm comes with NO_ACK. Otherwise requests to children
with empty batteries would keep `max_aps_inflight` and the indirect queue full
for minutes: after a reboot each one was open for 262 s up to NCP 0.1.17, and
is for 65.5 s now. A child that polls more seldom than every 64 s can miss
the first request after a reboot.

For a child that polls every
second and never sends its APS ACK it takes about 10 s. `elapsed_ms`
saturates at 65535.

`EVT_APS_DATA_INDICATION` (`0x0280`):

| Offset | Size | Field |
|---:|---:|---|
| 0 | 1 | `dst_mode` (`0x01` group, `0x02` unicast to NCP, `0x0F` broadcast) |
| 1 | 2 | `dst` (group ID, `0x0000`, or broadcast address) |
| 3 | 1 | `dst_ep` |
| 4 | 2 | `src_nwk` |
| 6 | 8 | `src_ieee` (valid if flags bit2) |
| 14 | 1 | `src_ep` |
| 15 | 2 | `profile` |
| 17 | 2 | `cluster` |
| 19 | 1 | `flags`: bit0 APS secured; bit1 NWK secured; bit2 src IEEE valid; bit3 broadcast; bit4 groupcast; bit5 reassembled; bit6 handled by NCP (ZDO request already answered locally); bit7 local loopback (GP proxy, ZDO loopback) |
| 20 | 1 | `lqi` |
| 21 | 1 | `rssi` (`i8`, dBm, last hop) |
| 22 | 2 | `last_hop_nwk` |
| 24 | 1 | `aps_counter` |
| 25 | 1 | `key_source` (APS key if bit0: 0 n/a, 1 global TCLK, 2 unique TCLK, 3 application link key) |
| 26 | 4 | `rx_time_ms` (NCP monotonic) |
| 30 | 2 | `asdu_len` |
| 32 | n | `asdu` |

Map: **E** (runtime `host-passthrough`). `rssi` is the received signal
strength of the last hop as measured by the radio (`zigbee-mac` `rx-rssi`:
the ESP32-H2/C6/C5, CC26x2 and EFR32 Series 2 PHYs; `-128` on backends that
do not measure it). The ESP32 PHY adds ESP-IDF's per-chip RSSI
compensation to the radio's raw byte (`IEEE802154_RSSI_COMPENSATION_VALUE`:
10 dB on most ESP32-H2 parts, read from `libbtbb` at boot; 0 on the
C6/C5), so `rssi`, `lqi` and the `NWK_ACTIVE_SCAN` values read like
ESP-IDF's. Flags bit0 and `key_source` come from the APS layer's
verification of the frame (`ApsLayer::last_rx_security`), independently of
bit1.

### 7.4 ZDO (`0x03xx`, endpoint 2)

ZDO has no dedicated request commands. Hosts send ZDP frames as ordinary
`APS_DATA_REQUEST`s (profile 0, endpoints 0/0), which is what zigpy and the
Go hub's generic interviewer already do.

- **Inbound ZDO.** The NCP's ZDO server (`ZdoHandler`) answers every
  mandatory server request addressed to it (Node/Power/Simple/Active EP
  descriptors, NWK/IEEE_addr, Match_Desc over the registered host endpoints,
  Mgmt_Lqi/Rtg/Bind, Mgmt_Leave/Permit_Joining/NWK_Update). It then forwards
  the frame to the host with flag `handled by NCP`; the host must not reply
  again. Every ZDO response and every `Device_annce` is forwarded unchanged.
  A `Mgmt_Leave_req` asking the NCP itself to leave (its IEEE or the zero
  address, with or without rejoin) is answered `NOT_SUPPORTED` and not
  executed: a PAN coordinator ignores Leave requests (R22 §3.6.1.10.3.1) and
  leaves only on the host's `NWK_LEAVE_RESET`. Before this change a joined
  node could take the NCP off its own network this way.
- **TSN rules.** The host chooses TSNs for its own requests. NCP-originated
  ZDO requests (channel change, internal discovery) use the NCP's own
  counter. A response is consumed internally only if it matches a pending
  NCP request on `(cluster, src, tsn)`, and it is still forwarded with
  `handled by NCP`. A TSN collision therefore costs one ignored response,
  never a lost one.
- **No loopback** (decision 10). An `APS_DATA_REQUEST` with profile 0
  addressed to the NCP's own NWK address or IEEE fails with
  `INVALID_PARAMETER`. Hosts get the same information from dedicated
  commands, and their libraries synthesize ZDO responses locally where the
  host framework expects them:

  | Host-side need | ZRHP replacement |
  |---|---|
  | Energy scan | `NWK_ENERGY_SCAN` |
  | Channel change | `NWK_CHANGE_CHANNEL` |
  | Coordinator node descriptor | `NWK_GET_INFO` + constant descriptor |
  | Mgmt_Lqi / Mgmt_Rtg of the coordinator (zigpy topology scan, Z2M network map) | `DIAG_GET_NEIGHBORS` / `DIAG_GET_ROUTES` |
  | Mgmt_Bind of the coordinator | Host binding mirror |
  | Permit join on the coordinator | `NWK_PERMIT_JOIN{target 0x0000}` |

| ID | Name | Request payload | Response after `status` | Map |
|---|---|---|---|---|
| `0x0301` | `ZDO_CONFIG` | `u8 flags (bit0 forward handled requests, bit1 forward Match_Desc)` | — | N |

### 7.5 SECURITY (`0x04xx`, endpoint 2)

| ID | Name | Request payload | Response after `status` | Map |
|---|---|---|---|---|
| `0x0401` | `SEC_GET_NETWORK_KEY` | `u8 which (0 active, 1 alternate)` | `[16] key, u8 seq, u32 nwk_fc_limit` (`ACCESS_DENIED` if export is locked) | P (`SecurityStateJournal` holds it; the read API is N) |
| `0x0402` | `SEC_SET_TC_POLICY` | `u8 allow_join (0 deny, 1 global TCLK, 2 install code only), u8 require_tclk_update, u8 allow_tc_rejoin, u8 allow_app_link_keys, u16 join_timeout_s` | — | P (BDB TC fields, `allow/deny_application_key_request`). Not implemented by the NCPs (`UNSUPPORTED_COMMAND`); `require_tclk_update` is config `0x000C` (`tc_require_key_exchange`) |
| `0x0403` | `SEC_ADD_INSTALL_CODE` | `[8] ieee, u8 len (8/10/14/18), code[]` (includes CRC, little-endian) | `[16] derived_key`; the host stores it (section 8). Needs the network up; a wrong length or CRC is `INVALID_PARAMETER`. Capability bit 3. | E (`provision_install_code`, `derive_install_code_key`) |
| `0x0404` | `SEC_ADD_LINK_KEY` | `[8] ieee, [16] key, u8 key_type (1 TCLK unique, 3 application), u8 attrs, u32 rx_floor, u8 flags (bit0 temporary until join)` | — Needs the network up. The ESP32/CC26x2 NCP takes `key_type` 1 with `rx_floor` 0 (origin "imported"); type 3 or a floor is `UNSUPPORTED_COMMAND` (`TBL_PUSH` and restore carry them). It has no temporary keys: bit0 keeps the key like any provisioned one until `TBL_INVALIDATE` or a wipe. | E (`provision_link_key`) + N (floors/attributes import) |
| `0x0405` | `SEC_REMOVE_LINK_KEY` | `[8] ieee` | — | P |
| `0x0406` | `SEC_ROTATE_NETWORK_KEY` | `[16] key (0 = random), u8 mode (0 broadcast, 1 unicast to routers), u16 switch_delay_s` | accepted; `EVT_NETWORK_KEY_SWITCHED` follows | E (`prepare/commit/activate/complete_network_key_rotation`) |
| `0x0407` | `SEC_GET_LINK_KEY` | `[8] ieee` | `[16] key, u8 type, u8 attrs, u32 tx (global limit), u32 rx_floor` | P |
| `0x0408` | `SEC_GET_FRAME_COUNTERS` | — | `u32 nwk_current, u32 nwk_limit, u32 aps_current, u32 aps_limit, u32 stride` | P (reservation exists; global APS counter is N, see 8.4) |
| `0x0409` | `SEC_DERIVE_EZSP_KEY` | `[8] ieee` | `[16] key` (capability bit 14; export-gated like other keys; `NOT_FOUND` without a restored root) | E (`derive_ezsp_hashed_link_key`) |
| `0x040A` | `SEC_LOCK_KEY_EXPORT` | `u32 confirm` = `0x4B434F4C` ("LOCK") | — (idempotent; lasts until the next NCP reboot) | N |
| `0x040B` | `SEC_SET_INSTALL_KEY` | `[8] ieee, [16] key, u32 ttl_s` (`key`: the link key the host derived from the device's install code; `ttl_s` 1..=86400 adds or replaces the entry, 0 removes it) | — `INVALID_PARAMETER`: `ieee` all zero or all `0xFF`, `ttl_s` > 86400, or an all-zero `key` with `ttl_s` ≠ 0 (a removal ignores the key). `NO_SPACE`: 8 entries held (capacity 22). `INVALID_STATE`: no network up. `UNSUPPORTED_COMMAND`: no capability bit 27. Removing an absent entry is `SUCCESS`. See "Install-code admission keys" below | E (`TrustCenterTable::set_install_key`, `TrustCenterRuntime::set_install_key`; capability bit 27; host-tested only) |
| `0x0480` | `EVT_LINK_KEY_UPDATED` | `[8] ieee, u16 nwk, u8 key_type, u8 attrs (0 provisional, 1 unverified, 2 verified), u8 origin` | event (the host then reads the key with `TBL_WRITEBACK`) | P |
| `0x0481` | `EVT_KEY_FAILURE` | `[8] ieee, u16 nwk, u8 reason (1 verify failed, 2 request denied, 3 no key, 4 MIC failure burst)` | event | P |
| `0x0482` | `EVT_NETWORK_KEY_SWITCHED` | `u8 new_seq, u16 req_tid` | event | P |
| `0x0483` | `EVT_FC_CHECKPOINT` | `u8 domain (1 NWK, 2 APS), u8 key_seq, u32 durable_limit, u32 generation` | event, emitted after every durable reservation commit | N |

**Install-code admission keys** (`SEC_SET_INSTALL_KEY`, capability bit 27).
A host that keeps a device's install code as a pending code (the embedded
hub keeps at most 8, for 60 s to 24 h: `faronov/zigbee-rs-hub`
`docs/install-codes.md`) derives the key from the code (AES-MMO hash, CRC
checked) and hands it to the Trust Center with a lifetime.
`SEC_ADD_INSTALL_CODE` (`0x0403`) stays as it is: it provisions the derived
key durably as the device's Trust Center link key.

- **Admission.** While an entry for `ieee` exists, a MAC association of
  that device (Update-Device "standard device unsecured join", to the NCP
  itself or through any router parent) is admitted with the entry's key.
  The Trust Center makes it the device's committed admission key (origin 3
  application-provisioned, attributes provisional: unlike a key from
  `SEC_ADD_INSTALL_CODE`, origin 1, it admits no install-codes-only
  association once its entry is gone). It replaces any older generated,
  hashed, unknown or global key, since a device joining with an install
  code holds only that key. The Transport-Key goes out under the
  key-transport key derived from it instead of the well-known key. The
  usual exchange follows unchanged: Request-Key, a replacement key that
  stays pending until Verify-Key, then commit. `EVT_DEVICE_JOINED` reports
  the decision as for any join; DIAG `0x0506` counts these admissions.
- **Lifetime.** The entry stays after the admission, so a retried join uses
  it again. It is dropped when the device's Verify-Key commits its unique
  key, when `ttl_s` runs out (the Trust Center's one-second clock), or when
  the host removes it (`ttl_s` 0). The entry is a one-time credential: once
  it is gone, the key it left behind does not admit another association
  while install codes are required (the host adds the code again); the
  device's membership is not touched: its record, committed key and a
  replacement awaiting Verify-Key stay, and it rejoins (secured or Trust
  Center rejoin) under that key also where the Trust Center requires
  install codes. Only active deadlines remove a
  device: the key-exchange deadline when the exchange is required, and the
  network-key delivery deadline of every admission (below). A dropped
  entry's key is zeroed. A replaced entry has a new key and lifetime and
  has not admitted anything yet.
- **Delivery deadline.** Every Transport-Key admission, with or without an
  entry and whether or not the exchange is required, must be followed by an
  authenticated frame from the device (its announcement, a Request-Key or
  a Verify-Key) within `bdbTrustCenterNodeJoinTimeout` (15 s). Until then
  the network key is sent again every 5 s; at the deadline an admission
  that has not delivered it ends: the device is removed as for an expired
  exchange (Remove-Device to a router parent, `EVT_DEVICE_LEFT` removed by
  the Trust Center). This bounds the resends to a joiner that cannot
  decrypt its Transport-Key (a wrong host-derived key) or is gone. A
  member's Trust Center rejoin (a device that had announced itself or
  verified its key) only stops being sent the key; it stays a member. The
  deadline is kept in RAM: after an NCP restart a key still to be delivered
  gets a new, equally long deadline, as a member's if the device has a
  verified key or its device type is known: from an announcement (a
  member's Trust Center rejoin keeps it) or, for a child of the NCP
  restored from a backup (`BKP_RESTORE_*` with its child block), from the
  restored child table. A restored device that is no child of the NCP,
  has not announced itself since and holds a key that is not verified is
  then treated as a new admission. At most 16 keys (the compact tier;
  32 at full capacity) await delivery at once: a further association or
  Trust Center rejoin is denied (`EVT_DEVICE_JOINED` decision 1) until one
  is delivered or expires, and the device retries; a key restored after a
  restart without a free deadline is not sent again.
- **Scope.** Secured rejoins and Trust Center rejoins ignore the table (a
  rejoining device already shares a key with the Trust Center). An entry
  does not open joining: the permit-join window still decides. A whitelist
  policy treats an entry as listed.
- **RAM only.** Entries are never persisted and never exported. An NCP
  reset, `NWK_LEAVE_RESET`, a formation, a restore and any other Trust
  Center table clear drop every entry; the host replays its pending codes
  after resuming (12.1 step 5).
- **Logging.** The NCP logs the IEEE and the lifetime of an entry, never
  the key.

**Install-codes-only joining** (`NWK_PERMIT_JOIN` flags bit1, capability
bit 27). While a window opened with bit1 is open, the Trust Center admits a
new join (association) only for a device with an admission entry or a link
key provisioned from an install code (`SEC_ADD_INSTALL_CODE`). This is the
install-code policy "required" for associations. A unique key the device
verified in an earlier membership does not admit an association: an
associating device is factory new and no longer holds it, so its network
key would be undecryptable. Nor does the key an earlier admission entry
left behind (above). No associating device gets the network key under the
well-known key in such a window. Every other association is refused:
`EVT_DEVICE_JOINED` decision 1, no Transport-Key. Rejoins are decided as
outside the window: a rejoin under a verified unique key is admitted, and
so is a Trust Center rejoin of a member that still holds the well-known
key (a legacy device that never exchanged its link key), which gets the
network key under that key, as at any other time. The policy is a volatile
runtime flag, not a persisted BDB attribute. It ends when joining closes on
the NCP (expiry or `duration_s` 0) and with an accepted `NWK_PERMIT_JOIN`
without bit1; an NCP reset or a wipe clears it. It is set before the window
opens, and stays set until joining closes if opening fails half-way.

Validation: host-tested (zigbee-bdb Trust Center unit tests,
zigbee-runtime tests, and NCP tests over the in-memory host link with a mock
MAC, which decrypt the Transport-Key with the key-transport key of the
install key and not with the well-known key's), and lab-tested on hardware
with an nRF52840 DK NCP, zigbee-rs-hub as the host and a zigbee-rs
EFR32MG24 router built with the public Silicon Labs example install code:
an install-codes-only window refused it without an entry
(`EVT_DEVICE_JOINED` decision 1, no Transport-Key on air); with its entry
it joined through a router and, after a factory reset and a new entry,
directly, the sniffer showing every Transport-Key under the install key's
key-transport key and none under the well-known key's; Request-Key /
Verify-Key completed and the host removed the entry on its Device_annce;
after an NCP reset the host replayed the waiting entry and the window's
remainder with bit1, which still refused a device without an entry. With
an entry derived from a different (valid) code, so that the device could
not decrypt its Transport-Key, each of its associations in an open window
got three Transport-Key attempts (0, 5 and 10 s) and was removed by the
Trust Center at the delivery deadline; nothing was sent after the window
closed. A commercial device with a printed install code has not joined
yet (gate IK1, 14.6).

**Key export** (decision 3).

- **Default.** `KEY_EXPORT` is **enabled by default** in the ESP32 NCP
  product.
- **Locking.** `SEC_LOCK_KEY_EXPORT` locks it until the next reboot. After
  that, every key-revealing response is refused with `ACCESS_DENIED`:
  - `SEC_GET_NETWORK_KEY`, `SEC_GET_LINK_KEY` and `SEC_DERIVE_EZSP_KEY`;
  - key-bearing records in `BKP_EXPORT_*`, `TBL_*` and `GP_*` (keys are
    omitted; flags mark them absent).

  `SYS_GET_STATUS.flags` bit0 reports the lock.
- **Reboot.** The lock does not survive a reboot. A host that wants it
  permanently re-applies it during resume (12.1).
- **Paging is unaffected.** NCP-originated `TBL_WRITEBACK` of NEW keys still
  carries the key, because the host store must stay complete.
- **Periodic HA backups.** zigpy takes periodic backups that need keys, so
  the zigpy library does not lock by default.

**EZSP hashed TCLK in v1** (decision 8).

- **Input.** When a restore carries `EZSP_HASHED_TCLK` (from
  `stack_specific.ezsp.hashed_tclk`), the NCP keeps the root ("seed")
  durably with the Trust Center table (TC journal record version 7) and sets
  `TC_LINK_KEY.flags` bit0. An export with keys carries the record again
  (after `TC_LINK_KEY`), so a backup taken from the NCP still restores on
  EmberZNet.
- **Derivation.** The unique TCLK of a device is the Zigbee keyed hash
  (HMAC with the AES-MMO hash, 16-byte block, B.1.4) of its EUI-64 in
  **on-air (little-endian) byte order**, keyed with the root. This is what
  GSDK 4.5.0 does: `zb_sec_man_derive_key` (`TC_HASHED_LINK_KEY`) in
  `zigbee-security-manager-no-vault.c` runs `sl_zb_sec_man_hmac_aes_mmo`
  over `context->eui64`, an `EmberEUI64` (stored least-significant byte
  first), and the EmberZNet library's `sli_zigbee_get_link_key` passes the
  partner's `EmberEUI64` unchanged. The `candidate_eui64_on_air_order`
  column of `ezsp_hashed_tclk.json` is this derivation (the Rust
  implementation reproduces it).
- **Where it is used.** At `BKP_RESTORE_COMMIT`, every `DEVICE` without a
  link block (EmberZNet backups list none) is registered with the derived
  key, origin 4, verified. A device the Trust Center first hears about
  later (a secured rejoin of a device that was not in the backup, see
  below) gets it at that point. The key is then used like any other unique
  TCLK: Transport-Key on a Trust Center rejoin, Request-Key/Verify-Key,
  APS-encrypted commands. `SEC_DERIVE_EZSP_KEY` returns it for any IEEE
  (export-gated).
- **Validation.** The derivation follows the vendor source and matches the
  independent Python vectors; the hardware key match (gate H5: a key read
  from a real EmberZNet coordinator or from a device that completed its
  TCLK update there) is still open. Capability bit 14 means the NCP keeps
  the root and derives with it.
- **Not used for new networks** (decision N3). A network formed by
  zigbee-rs uses only random per-device TCLKs, never derived ones. Hashed
  mode exists only to keep EZSP-migrated devices working.

**Devices that never exchange a link key** (`bdbTrustCenterRequireKeyExchange`,
config `0x000C`). Zigbee 3.0 (R21+) joiners ask the Trust Center for a
unique link key (Request-Key, then Verify-Key) after they join. Legacy
devices (pre-R21, HA 1.2: older SONOFF, Xiaomi/Aqara, Osram, many Tuya
devices) never do; they keep the default global key. EmberZNet and Z-Stack
coordinators under Zigbee2MQTT and ZHA admit them.

- **NCP default: not required** (`tc_require_key_exchange` 0, NCP 0.1.5).
  A device admitted on the global key stays admitted without a key-exchange
  deadline once it has used the network key (its announcement); a joiner
  that never does is removed after the join timeout (the delivery deadline,
  7.5 install-code admission keys).
  Firmware before 0.1.5 required the exchange (the BDB default) and
  removed such a device with Remove-Device to its parent about 15 s after
  it joined; the device then rejoined and was removed again.
- **Devices that do exchange.** A Request-Key still gets a fresh unique
  key, Verify-Key commits it, and the device continues on it (verified),
  whatever the setting.
- **An abandoned exchange.** If the device does not verify the key within
  the join timeout (15 s), the Trust Center drops the replacement and keeps
  the device on the key it was admitted with (provisional). With the
  setting at 1 it removes the device. A device that installed the new key
  but whose Verify-Key was lost would then disagree with the Trust Center
  on APS-secured commands. BDB joiners treat an unconfirmed exchange as
  failed and leave, so they rejoin on the global key.
- **Later APS security.** The Trust Center uses the device's key for
  everything it APS-secures to it; for a legacy device that is the global
  key. A Trust Center rejoin (after a missed network-key switch) is
  answered with the network key under it.
- **Persistence.** The device's record (global key, provisional, location)
  is journaled like any other and survives a reboot. A backup exports it
  with a link block of origin 0 (global) and attributes 0 (provisional), so
  a restore registers it on the global key again (9.3) instead of with an
  unknown key.
- **Setting it to 1** (strict) affects later admissions only: devices
  already admitted keep their standing. A device whose deadline started
  under 1 is kept if the setting is 0 when the deadline expires.

**Secured rejoins of devices the Trust Center does not know.** A device
that rejoins secured with the current network key has proved it holds that
key; its parent (the NCP or a router) accepts it and reports it with
Update-Device status `0x00` (standard secured rejoin), and nothing has to
be transported. The NCP's Trust Center admits such a device even when it is
not in its device table (`EVT_DEVICE_JOINED` decision 0) and registers it:

- in the device table with an **unknown** link key, replaced by the derived
  key when a hashed-TCLK root is kept;
- as a child when the NCP is its parent (it keeps its child entry).

Restored devices without a key are registered the same way at
`BKP_RESTORE_COMMIT`, so a backup that lists devices without keys, or only
part of the network, keeps them.

**An unknown key means no APS standing.** Anyone who holds the network key
can get such an entry, for any address, without joining being open, so it
grants nothing beyond network-level membership:

- **No global-key fallback.** The device gets a random key that nobody else
  holds, installed as its APS link key (and journaled, never exported or
  transported). APS frames to it and from it decrypt under no key: not the
  default global key, which APS uses for devices without an entry.
  Unsecured and global-key APS commands from it are refused, as from any
  device with a unique key. Its NWK-secured traffic is served normally.
- **Not a parent.** Its Update-Devices are ignored: it cannot move another
  device or report it gone.
- **No key exchange.** Request-Key from it (Trust Center or application
  key) and application keys with it as the partner are refused. Its
  Verify-Key proves nothing. A Trust Center (unsecured) rejoin is not
  answered, since the network key would go out under a guessed key, and
  its entry stays.
- **No unicast network key.** Unicast key rotation skips it and does not
  wait for its role. Broadcast rotation still reaches it, under the current
  network key, which it holds.
- **No deadline.** `bdbTrustCenterRequireKeyExchange` applies to devices
  that joined with the default global key. A secured rejoin carries no key
  exchange, and an unknown-key device could not complete one: it has no key
  shared with the Trust Center, and accepting the global key from it would
  restore the fallback above. The device keeps its network-level membership
  without a deadline. Removing it would not exclude it anyway, because it
  holds the network key; only a network-key rotation does.

EmberZNet in the same situation keeps the device too. Without hashed keys
or a key-table entry, it uses its preconfigured key for the device; zigbee-rs
uses none.

A single pending application link key (the Trust Center delivers one at a
time) is dropped when it cannot reach both partners: when a partner is
unknown or has no address, or after 60 s, counted again from the first poll
after a reboot. Other pairs are then served again.

Consequence for hosts: a device the host deleted (`TBL_INVALIDATE`) but that
still holds the network key comes back on its next secured rejoin, with
network-level membership only. Keep it out with `NWK_REMOVE_DEVICE` (Leave,
no rejoin) and a network-key rotation. Products that want the strict policy
clear `BdbAttributes::trust_center_admit_secured_rejoins` (a zigbee-rs
setting, not a BDB attribute); unknown devices are then answered with
Remove-Device.

A removed device that is paired again (MAC association while joining is open)
is a new device: a removal still in progress ends, and the device gets another
short address, so a `Mgmt_Leave_req` still being repeated for the old one does
not reach it. A rejoin does not end a removal.

### 7.6 TABLES (`0x05xx`, endpoint 3)

Section 8 defines these commands.

### 7.7 BACKUP (`0x06xx`, endpoint 4)

Section 9 defines these commands.

### 7.8 DIAG (`0x07xx`, endpoint 1)

| ID | Name | Request payload | Response after `status` | Map |
|---|---|---|---|---|
| `0x0701` | `DIAG_GET_COUNTERS` | `u8 group_mask` (bit0 link, bit1 MAC, bit2 NWK, bit3 APS, bit4 security, bit5 tables, bit6 queues, bit7 Green Power) | `u8 n, n×{u16 id, u32 value}`: every counter of every requested group the NCP keeps (at most 100, 6 B each, so the response fits one frame), groups in bit order; groups it does not keep are absent | E (the registry below) |
| `0x0702` | `DIAG_RESET_COUNTERS` | `u8 group_mask` | — (zeroes the counters of those groups only) | E |
| `0x0703` | `DIAG_GET_NEIGHBORS` | `u8 start` | `u8 total, u8 n, n×{[8] ieee, u16 nwk, u8 type, u8 rx_on, u8 relationship, u8 lqi, u8 outgoing_cost, u8 age}` (Mgmt_Lqi codes: type 0 coordinator, 1 router, 2 end device; relationship 0 parent, 1 child, 2 sibling, 4 previous child, 5 unauthenticated child; up to 16 per page) | E |
| `0x0704` | `DIAG_GET_ROUTES` | `u8 start` | `u8 total, u8 n, n×{u16 dst, u16 next_hop, u8 status, u8 flags}` (Mgmt_Rtg status codes; flags bit1 many-to-one, bit2 route record required) | E |
| `0x0705` | `DIAG_GET_CHILDREN` | `u8 start` | `u8 total, u8 n, n×{[8] ieee, u16 nwk, u8 capability, u8 timeout_exp, u32 last_poll_ms}` (`last_poll_ms` `0xFFFFFFFF` when unknown) | E |
| `0x0706` | `DIAG_GET_SOURCE_ROUTES` | `u8 start` | `u8 total, u8 n, n×{u16 dst, u8 k, k×u16}`: the concentrator's source-route cache (up to 16 per page), relays in path order from the coordinator (entry 0 is the first hop, as `SOURCE_ROUTE` records, 9.3); `k` 0 for a neighbour that recorded no relays; an entry gone since `total` was read is `dst` `0xFFFF`, `k` 0 | E |

Counter ID groups:

- `0x01xx`: link (5.12).
- `0x02xx`: MAC (TX, RX, CCA failures, no-ACK, retries, indirect expired,
  frame-pending ACKs).
- `0x03xx`: NWK (decrypt failures, replay rejects, `replay_table_full`,
  route discoveries, route errors, link-status sent, address conflicts,
  broadcast-table full).
- `0x04xx`: APS (TX, RX, ACK failures, duplicates, fragmentation failures).
- `0x05xx`: security / TC (joins admitted or denied, key transports, verify
  failures, reservation commits).
- `0x06xx`: tables (lookups, misses, lookup timeouts, miss-queue drops,
  writebacks, evictions, conflicts).
- `0x07xx`: queues (APS queue high-water, `BUSY` responses, host-absent
  drops, indirect queue full).
- `0x08xx` (group bit 7): Green Power (7.11).

Registered counters (`u32`, wrapping; zeroed at boot and by
`DIAG_RESET_COUNTERS`). Only counters a stack keeps anyway are reported; the
other kinds above stay reserved until a cheap source exists.

| ID | Name | Meaning | Kept by |
|---|---|---|---|
| `0x0201` | `mac_tx` | Transmissions started (every CSMA-CA attempt, broadcast or unicast) | ESP32, nRF52840 |
| `0x0202` | `mac_tx_ack_requested` | Of those, with an ACK request | ESP32 |
| `0x0203` | `mac_tx_no_ack` | Of those, no ACK within the ACK window | ESP32, nRF52840 |
| `0x0204` | `mac_tx_errors` | Starts that failed (radio busy past the bound, no TX-done); retried as a busy channel | ESP32 |
| `0x0205` | `mac_tx_deferred` | Starts that waited for a reception or automatic ACK to end (not failures) | ESP32 |
| `0x0206` | `mac_data_requests` | Child Data Requests acknowledged by the radio | ESP32 |
| `0x0207` | `frame_pending_acks` | Of those, ACKs with Frame Pending set | ESP32, nRF52840 (every Imm-Ack with Frame Pending) |
| `0x0208` | `mac_ack_stall_recoveries` | Stalls the radio driver left by itself: an automatic ACK or a timed Green Power reply that never ended (ESP32), a receiver that hung in its warm-up and was started again (EFR32MG24) | ESP32, EFR32MG24 |
| `0x0209` | `mac_rx_dropped` | Received frames dropped because the radio driver's receive queue was full; on the EFR32MG24 the times its receive buffer overflowed and was emptied | ESP32, EFR32MG24 |
| `0x0220` | `coex_denied` | Transmissions the PTA arbiter refused (no grant); failed as a busy channel (11.5) | ESP32-H2 with PTA |
| `0x0221` | `coex_ack_rx_denied` | ACK receptions the arbiter broke off | ESP32-H2 with PTA |
| `0x0222` | `coex_ack_tx_denied` | Automatic ACKs the arbiter broke off | ESP32-H2 with PTA |
| `0x0223` | `coex_adapter_faults` | Requests of the vendor coexistence library the NCP's OS adapter could not honour (a wait, a timer, the semaphore or memory pool exhausted, an unknown handle). The first one turns PTA off until the next boot (11.5); resetting the counter does not re-enable it | ESP32-H2 with PTA |
| `0x0230` | `mac_rx_retransmissions` | Acknowledged data frames addressed to this device that their sender repeated with the same source and DSN within 500 ms (it missed the Imm-Ack): acknowledged again and dropped before NWK, where they used to count as `nwk_replay_rejects` | every NCP on the shared software MAC (nRF52840, ESP32, EFR32MG24, CC26x2) |
| `0x0301` | `nwk_secured_rx` | Secured NWK frames received | all |
| `0x0302` | `nwk_decrypt_failures` | Of those, MIC/decrypt failures | all |
| `0x0303` | `nwk_missing_key` | Of those, no key for the key sequence | all |
| `0x0304` | `nwk_replay_rejects` | Of those, rejected as replays | all |
| `0x0305` | `replay_table_full` | New sources refused because the replay table was full | all |
| `0x0306` | `nwk_security_header_errors` | Unparsable auxiliary security headers | all |
| `0x0307` | `mtorr_sent` | Many-to-one Route Requests transmitted (7.2 `NWK_CONCENTRATOR`) | all |
| `0x0308` | `route_records_rx` | Route Records received and stored | all |
| `0x0309` | `source_routed_tx` | Unicasts originated with a source-route subframe | all |
| `0x030A` | `route_record_misses` | Unicasts to a device several hops away with neither a source route nor a route, while a concentrator | all |
| `0x030B` | `concentrator_route_errors` | Network Status 0x0B (source route failure) / 0x0C (many-to-one route failure) received | all |
| `0x030C` | `source_route_delivery_failures` | Source-routed frames the first relay did not acknowledge | all |
| `0x0401` | `aps_tx` | `APS_DATA_REQUEST`s completed (confirm sent) | all |
| `0x0402` | `aps_tx_failed` | Of those, failed | all |
| `0x0403` | `aps_rx` | `EVT_APS_DATA_INDICATION`s sent to the host | all |
| `0x0501` | `joins_admitted` | Trust Center join decisions: admitted | all |
| `0x0502` | `joins_denied` | … denied | all |
| `0x0503` | `devices_authorized` | Network key delivered or TCLK verified | all |
| `0x0504` | `authorization_failures` | TCLK verification failed | all |
| `0x0505` | `devices_left` | `EVT_DEVICE_LEFT` reports | all |
| `0x0506` | `install_key_joins` | Of the admitted joins, associations admitted with a `SEC_SET_INSTALL_KEY` admission key (7.5) | all (0 without capability bit 27) |
| `0x0701`–`0x0705` | queues | APS queue high-water, `BUSY` responses, indications dropped, log records dropped, malformed batches | all |
| `0x0706` | `child_poll_events` | `EVT_CHILD_POLL` sent (7.2) | all |
| `0x0707` | `child_polls_coalesced` | Child polls within the child's `child_poll_interval_ms` and with unchanged Frame Pending, not reported | all |
| `0x0708` | `child_polls_dropped` | Due child polls not reported: no global token, no queue room, or the stack's poll queue overflowed | all |
| `0x0709` | `stack_high_water` | Deepest use of the main stack since boot, in bytes, from the stack painted at reset. **Not zeroed** by `DIAG_RESET_COUNTERS` (the paint is not renewed) | CC26x2, nRF52840 |
| `0x070A` | `stack_size` | Size of that stack region in bytes (constant) | CC26x2, nRF52840 |
| `0x070B` | `route_record_events` | `EVT_ROUTE_RECORD` sent (7.2) | all |
| `0x070C` | `route_records_suppressed` | Accepted Route Records not reported: within the device's discovery period, path unchanged | all |
| `0x070D` | `route_records_dropped` | Due Route Records not reported: no global token, no queue room, or the stack's queue overflowed (the device's next record is due again) | all |

### 7.9 FIRMWARE (`0x08xx`, endpoint 4)

These commands update the NCP's own firmware.

| ID | Name | Request payload | Response after `status` | Map |
|---|---|---|---|---|
| `0x0801` | `FW_BEGIN` | `u32 image_size, u8 format (1 ESP app image + MCUboot TLVs, 2 MCUboot), [32] sha256, u32 version, u8 flags (bit0 allow downgrade, dev builds only)` | `u16 max_chunk, u8 slot` | E (`products/esp32-zigbee-ncp` A/B slots, signed policy, application-driven rollback; on hardware on the ESP32-H2 boards) |
| `0x0802` | `FW_WRITE` | `u32 offset, data[]` | `u32 next_offset` | E |
| `0x0803` | `FW_FINISH` | — | `u8 verify_result` | E |
| `0x0804` | `FW_ACTIVATE` | `u16 delay_ms` | — (then reboot) | E |
| `0x0805` | `FW_CONFIRM` | — | — | E |
| `0x0806` | `FW_ABORT` | — | — | E |
| `0x0807` | `FW_GET_SLOTS` | — | `u8 n, n×{u8 slot, u8 state, u32 version, [32] sha256}` | E |

Rules:

- **Writes.** Writes are sequential. A `FW_WRITE` at an offset below
  `next_offset` whose bytes are identical to what is stored succeeds without
  writing, which makes retries idempotent. A write with different bytes
  fails with `CONFLICT`.
- **Verification.** `FW_FINISH` verifies the length, the SHA-256 and the
  product's signature policy. Unsigned images are `ACCESS_DENIED` unless the
  NCP is a development build.
- **Long answers.** The NCP keeps servicing its link while it verifies or
  activates: it acknowledges frames, sends keepalives and answers other
  requests, and sends the `FW_FINISH` (or `FW_ACTIVATE`) response when the
  work is done. The ESP32-H2 NCP from 0.1.10 hashes the transferred file,
  the bytes the signature covers and the received ESP image while they
  arrive, checks the signature at `FW_FINISH`, and reads the staged image
  back in steps of 2 KiB, as many in one loop pass as fit about 16 ms.
  For a 780 KB image, `FW_FINISH` takes about 2.6 s and `FW_ACTIVATE`
  about 2.3 s (about 5 steps a pass, the longest pass 19 ms), and the link
  stays quiet for at most one keepalive interval (500 ms). Older NCPs
  verified in one step and did not service
  the link meanwhile: about 3.4 s for `FW_FINISH` and 1.5 s for
  `FW_ACTIVATE` on both ESP32-H2 boards, long enough for the host's link to
  time out and resynchronise. A host gives `FW_FINISH` and `FW_ACTIVATE` a
  timeout of a minute or more. A repeated `FW_FINISH` during the
  verification takes over the answer. A new host session gets no answer
  for the old one, and the work continues. `FW_ABORT` stops it, and so
  does a new `FW_BEGIN`: the waiting request of the current session is
  answered `INVALID_STATE`. A request of an earlier session is not
  answered. Work that ends without a result is also answered
  `INVALID_STATE`. What `FW_FINISH` verified is
  what `FW_ACTIVATE` selects: the staged image must carry the digest the
  signed bytes carry, and `FW_ACTIVATE` reads it back again before it
  writes `otadata`.
- **Activation and confirmation.** `FW_ACTIVATE` marks a **trial** boot.
  After the reboot, the new image must establish a session, resume the
  network (`NWK_INIT` succeeds) and receive `FW_CONFIRM` from the host
  within the product's trial window (default 10 minutes). Otherwise the
  bootloader rolls back.
- **Slot size.** `FW_BEGIN` with an `image_size` larger than the inactive
  application slot of the NCP's layout (8.9) fails with `TOO_LARGE` before
  anything is erased.
- **Protected regions.** Staging never touches the NV journals, the identity
  item or the bootloader.
- **Recovery path.** `FW_*` is the normal update path for every host. An
  embedded host that controls the H2's EN and BOOT lines (Thread BR board)
  also has a recovery path: the H2 ROM serial bootloader, for an NCP that
  cannot establish a ZRHP session or for first provisioning. It is a
  manual/development path with an operator-supplied image (11.5); firmware
  rollback itself is the NCP's A/B slots (8.9).
- **Availability.** An NCP offers `FW_*` only where a failed update can
  roll back. The ESP32-S31 NCP (`chip` 13) has no second-stage bootloader
  with app rollback yet (it needs ESP-IDF 6.1): it does not report the
  `FW_UPDATE` capability, and `FW_BEGIN` and every other `FW_*` answer
  `UNSUPPORTED_COMMAND` until such a bootloader is built and proven. It is
  installed and recovered over USB (espflash/esptool through its
  USB-Serial-JTAG port).

#### Gecko bootloader path (EFR32MG24 NCPs)

EFR32MG24 NCPs (`chip` 12: the RF-BM-MG24B1 dev board, the BRD4187A lab
board and the SONOFF Dongle-M) keep the resident Silicon Labs Gecko
bootloader and do **not** implement `FW_*` (`UNSUPPORTED_COMMAND`,
`FW_UPDATE` capability clear). The host updates them through the bootloader
with a GBL file:

1. **Enter the bootloader.** `SYS_RESET{mode 1}`: the NCP answers, then
   stores the Gecko BOOTLOAD reset cause and resets. A host that drives the
   reset and boot lines may enter it without a session (Dongle-M: ESP32
   GPIO12 high while GPIO15 pulses RESET low). The bootloader menu and
   XMODEM-CRC upload run at **115 200 8N1** without flow control, whatever
   rate the NCP used.
2. **Accept only application GBLs.** A plain GBL3 (`0x03A617EB` header,
   type 0) whose program records cover only the application window
   (`0x0800_6000..0x0815_8000`) and that carries this ZRHP metadata record
   (tag `0xF60808F6`), written by `tools/efr32-gbl`:

   | field | size | value |
   |---|---|---|
   | magic | 4 | `"ZRHP"` |
   | version | 1 | 1 |
   | build_id | 8 | the image's build ID: first 8 bytes of the SHA-256 of the raw image with the build-ID field zeroed |
   | n | 1 | length of the firmware version |
   | fw | n | firmware version string (`SYS_NEGOTIATE.fw`) |

   The host **refuses** a GBL with a bootloader record (`0xF50909F5`) or an
   SE-upgrade record (`0x5EA617EB`): the NCP update path never replaces the
   Gecko bootloader or the Secure Engine firmware. It also refuses a GBL
   without the ZRHP record or with an unexpected record version.
3. **Upload and boot.** After the XMODEM upload the host selects "run" (or
   resets). The bootloader erases and programs only the pages the GBL
   covers, so the NV journals (`0x0815_8000..0x0818_0000`, 8.9) survive.
4. **Verify.** In the next session at the product rate (460 800 8N1, no
   RTS/CTS; 115 200 as a host fallback), `SYS_NEGOTIATE.build_id` and `fw`
   must equal the GBL's ZRHP record. A mismatch means the update did not
   take. An upload that fails partway leaves a partly written application:
   enter the bootloader again and repeat the upload.

There is no trial boot or automatic rollback on this path; recovery is the
same bootloader entry with a known-good GBL. An image flashed from the ELF
instead of the packaged `.bin`/`.hex`/`.gbl` reports an all-zero
`build_id`.

### 7.10 LOG (`0x09xx`, endpoint 5)

| ID | Name | Payload | Map |
|---|---|---|---|
| `0x0901` | `LOG_CONFIG` (request) | `u8 level (0 off … 5 trace), u32 module_mask` → `status` | N |
| `0x0980` | `EVT_LOG_RECORD` | `u32 time_ms, u8 level (1 error … 5 trace), u8 module, u16 seq, text[]` (UTF-8, ≤ 200 B, no terminator; decision 12) | N |
| `0x0981` | `EVT_LOG_DROPPED` | `u32 count, u16 first_seq` | N |

The NCP keeps logs in a bounded ring (16 records on the MG24 and CC26x2
NCPs). A host turns forwarding on by granting the LOG endpoint credit:
`initial_credits[5]` at session start (`LinkConfig::desktop_host` grants 2,
`embedded_host` 0), or later with `Link::release_credit(Endpoint::Log, n)`
(with `auto_credit` the grant then renews itself); `LOG_CONFIG` or
`SYS_SET_CONFIG` `log_level` set the level (default 3, info). Until there is
a session with LOG credit, the ring waits: it keeps the first four records
since reset (the boot log: crystal tuning and EUI-64 sources, NV state) and
the newest ones, drops the rest and counts them, and the host receives
`EVT_LOG_DROPPED` and the kept records once it grants credit. Logs never
take credit, window slots or CPU priority away from other endpoints. A record that is not
valid UTF-8 is a firmware bug; hosts replace the bad sequences and count
them. When USB-Serial-JTAG carries ZRHP, the NCP firmware must not print to
it through `esp-println` (section 11).

### 7.11 GREEN POWER (`0x0Axx`, endpoint 2)

**What the NCP runs** (decision 11). The NCP runs the zigbee-rs GP
**combo**: the proxy (Proxy Basic, default in every zigbee-rs router since
2026-11-13), the sink (`green-power-sink`), and, on the ESP32-H2, the
TempMaster (`green-power-bidirectional`).

State on master 184b82d (see [Green Power](green-power.md)):

| Piece | Validation |
|---|---|
| Sink (`Sink<8, 4>`; Sink Table persisted in the GP journal as `ZBGS` records paired with the Proxy Table; adaptive per-GPD counter persistence) | Host-tested and lab-tested on the ESP32-H2-Zero combo light |
| Bidirectional commissioning with the combo as its own TempMaster (reply armed in the radio and started from its interrupts, `MacDriver::arm_gp_reply`, ESP32 only) | Proven 3 of 3 on the H2 combo light on 2026-11-17 |

The NCP integration (2026-11-19) is host-tested only: the commands and
events below over the in-memory host link with the real Trust Center
coordinator on a mock MAC (`apps/ncp-coordinator/tests/gp.rs`), and the GP
journal in the NCP's `zbnv` geometry. None of it is validated **as a
coordinator NCP** on hardware yet; gate H10 covers that. Since fd3bc03 the NWK layer also accepts the empty source-route relay
lists that some coordinators send (section 7.3).

**Sink modes.** There is exactly **one sink authority** per network on the
coordinator, chosen with `GP_SINK_CONFIG.mode`:

| Mode | Sink | What the host sees | Default for |
|---|---|---|---|
| 1 `NCP_SINK` | The NCP sink commissions, pairs, verifies security and counters, de-duplicates and keeps the Sink Table | `EVT_GP_*` events (below); no raw GP cluster frames | zigpy library, embedded hub |
| 0 `HOST_SINK` | The host (its own GP sink) | GP Notification and Commissioning Notification frames from proxies, and the NCP's local proxy output, as `EVT_APS_DATA_INDICATION` on EP 242 (flag bit7 for local) | Go hub and zigbee-herdsman in v1 |

Behaviour in `HOST_SINK` mode:

- A host-originated GP Response that appoints the coordinator as TempMaster
  (`temp_master` = own NWK address) is also handed to the NCP's local proxy
  gpTxQueue. A broadcast is not looped back to its sender, so without this
  the NCP's proxy would never see it.
- The NCP sink is disabled. The proxy behaves as on a router.

**Security level** (decision N1).

- The NCP product's sink default is `gpsSecurityLevel` **0x00**: GPDs with
  security level 0, 2 or 3 are commissioned, as in zigpy.
- This differs from the zigbee-rs **router** combo default of 0x01 (user
  decision 2026-11-15), which is unchanged.
- Unsecured GPDs are protected only by the 2 s duplicate filter and the MAC
  sequence check, so anyone in radio range can replay or spoof them (13).
  A host can raise the level with `GP_SINK_CONFIG`.

**Commands.**

| ID | Name | Request payload | Response after `status` | Map |
|---|---|---|---|---|
| `0x0A01` | `GP_SINK_CONFIG` | `u8 mode (0 host sink, 1 NCP sink), u8 communication_mode (0 full unicast, 1 derived groupcast, 2 pre-commissioned groupcast, 3 lightweight unicast), u16 group (for mode 2), u8 exit_mode (gpsCommissioningExitMode bits), u16 window_s, u8 security_level (gpsSecurityLevel), u8 groupcast_radius` | — | P (`SinkConfig`; runtime switch between modes is N) |
| `0x0A02` | `GP_SET_SHARED_KEY` | `u8 key_type, [16] key` | — | P |
| `0x0A03` | `GP_SINK_COMMISSIONING` | `u8 action (1 enter, 0 exit), u8 flags (bit0 involve proxies, bit1 exit on first pairing), u16 window_s` | — | E (`gp_sink_enter_commissioning`, `gp_sink_exit_commissioning`) |
| `0x0A04` | `GP_SINK_TABLE_READ` | `u8 start` | `u8 total, u8 n, n×R_GP_SINK record` (keys omitted when export is locked) | P |
| `0x0A05` | `GP_SINK_TABLE_PUT` | `u8 flags (bit0 send GP Pairing AddSink), u8 n, n×R_GP_SINK record` | `u8 n, n×u8 status` (`NO_SPACE`, `ALREADY_EXISTS`, `INVALID_PARAMETER`) | N (import API) |
| `0x0A06` | `GP_SINK_REMOVE` | `gpd_id, u8 flags (bit0 send GP Pairing RemoveGPD)` | — (`NOT_FOUND`) | E (`gp_sink_remove`) |
| `0x0A07` | `GP_PROXY_TABLE_READ` | `u8 start` | `u8 total, u8 n, n×R_GP_PROXY record` | P |
| `0x0A80` | `EVT_GP_FRAME` | `u8 origin (1 direct GPDF, 2 GP Notification, 3 GP Commissioning Notification), u8 result (0 translated, 1 passed through, 2 commissioned, 3 Commissioning Reply sent, 4 decommissioned, 5 commissioning step accepted, 6 Channel Request answered with a Channel Configuration: SrcID 0, NCP built with `green-power-channel-request`), gpd_id, u8 device_id, u8 command_id, u32 frame_counter, u8 security_level, u8 key_type, u8 flags (bit0 rxAfterTx, bit1 payload decrypted, bit2 key in payload was TC-LK wrapped), u16 proxy_nwk (FFFF = direct), u8 gpp_gpd_link, i8 rssi, u8 lqi, u8 len, payload[]` | event | P (`SinkOutcome`, `SinkEvent::GpdCommand`; the surface is N) |
| `0x0A81` | `EVT_GP_COMMISSIONING` | `u8 state (1 entered, 0 left), u16 window_s (FFFF none), u8 involve_proxies, u8 exit_reason (1 explicit, 2 first pairing, 3 timeout)` | event | E (`SinkEvent::CommissioningEntered/Left`) |
| `0x0A82` | `EVT_GP_COMMISSIONED` | `gpd_id, u8 device_id, u8 flags (bit0 bidirectional, bit1 key present), R_GP_SINK record` | event | E (`SinkEvent::Commissioned`) + N |
| `0x0A83` | `EVT_GP_COMMISSIONING_FAILED` | `gpd_id, u8 reason` (`SinkDrop`: 1 Invalid, 2 NotCommissioning, 3 NoEntry, 4 SecurityMismatch, 5 AuthFailed, 6 Stale, 7 Duplicate, 8 SecurityPolicy, 9 NoKey, 10 NoTempMaster, 11 TableFull, 12 Unsupported, 13 QueueFull, 14 InvolveTc with `green-power-involve-tc`, 15 DescriptionTimeout with `green-power-app-description`) | event | E |
| `0x0A84` | `EVT_GP_DECOMMISSIONED` | `gpd_id` | event | E |
| `0x0A08` | `GP_PAIRING_CONFIGURATION` | `u16 dst, u8 actions, gpd_id, u8 device_id, u8 communication_mode, u8 flags (bit0 MAC seq capable, bit1 rx-on capable, bit2 fixed location, bit3 security, bit4 assigned alias), u16 assigned_alias, u8 groupcast_radius, u8 security_level, u8 key_type, [16] key, u32 frame_counter, u8 n, n×(u16 group, u16 alias), u8 paired (0x00 none, 0x01 listed, 0xFE sink derives, 0xFF all), u8 n, n×u8 endpoint, u8 app_info (bits 0-3), u16 manufacturer_id, u16 model_id, u8 n, n×u8 gpd_command, u8 n, n×u16 server_cluster, u8 n, n×u16 client_cluster` | `u8 zcl_tsn` | N (remote provisioning, below) |
| `0x0A09` | `GP_SEND_PAIRING` | `u16 dst, u8 flags (bit0 add sink, bit1 remove GPD, bit2 GPD fixed, bit3 MAC seq capable, bit4 key, bit5 assigned alias, bit6 frame counter, bit7 groupcast radius), gpd_id, u8 communication_mode, u8 security_level, u8 key_type, [8] sink_ieee, u16 sink_nwk, u16 sink_group, u8 device_id, u32 frame_counter, [16] key, u16 assigned_alias, u8 groupcast_radius` | `u8 zcl_tsn` (`CONFLICT`) | N |
| `0x0A0A` | `GP_TRANSLATION_UPDATE` | `u16 dst, u8 action (0 add, 1 replace, 2 remove), gpd_id, u8 n (≤ 7), n×translation` | `u8 zcl_tsn` | N |
| `0x0A0B` | `GP_TRANSLATION_REQUEST` | `u16 dst, u8 start_index` | `u8 zcl_tsn` | N |
| `0x0A0C` | `GP_REMOTE_SINK_TABLE_REQUEST` | `u16 dst, u8 index (0xFF: by GPD ID), gpd_id` | `u8 zcl_tsn` | N |
| `0x0A0D` | `GP_REMOTE_PROXY_TABLE_REQUEST` | `u16 dst, u8 index (0xFF: by GPD ID), gpd_id` | `u8 zcl_tsn` | N |
| `0x0A85` | `EVT_GP_REMOTE_STATUS` | `u16 src_nwk, u8 zcl_tsn, u8 command_id, u8 zcl_status` | event | N |
| `0x0A86` | `EVT_GP_REMOTE_SINK_TABLE` | `u16 src_nwk, u8 zcl_tsn, u8 status, u8 total, u8 start_index, u8 flags (bit0 entries omitted), u8 n, n×R_GP_SINK record` | event | N |
| `0x0A87` | `EVT_GP_REMOTE_PROXY_TABLE` | `u16 src_nwk, u8 zcl_tsn, u8 status, u8 total, u8 start_index, u8 flags, u8 n, n×R_GP_PROXY record` | event | N |
| `0x0A88` | `EVT_GP_REMOTE_TRANSLATION_TABLE` | `u16 src_nwk, u8 zcl_tsn, u8 status, u8 total, u8 start_index, u8 flags, u8 n, n×R_GP_TRANSLATION record` | event | N |
| `0x0A89` | `EVT_GP_APP_DESCRIPTION` | `gpd_id, u8 total_reports, u8 report_count, u8 len, reports[]` (report descriptors in the GP Application Description format, only those not reported before) | event | E (`SinkEvent::ApplicationDescription`) |

- `gpd_id` is `u8 app_id` (0 SrcID, 2 IEEE), followed by `u32 src_id`, or by
  `[8] ieee, u8 endpoint`.
- `R_GP_SINK` (record type `0x0B`, 9.3) is defined by ZRHP, not as the
  runtime's journal encoding, so that hosts can mirror and back it up.
- `EVT_GP_FRAME` is emitted **only for frames the sink accepted**:
  authenticated, fresh and not a duplicate. Duplicates from several proxies,
  replays and unknown GPDs are counted (DIAG group `0x08xx`) and never
  forwarded.
- `payload` is the decrypted GPD command payload. For commissioning
  frames it is the Commissioning command payload exactly as received,
  including the TC-LK-wrapped key and its MIC, so that a host-side sink
  shadow can process it byte-identically.

- A `translation` (in `GP_TRANSLATION_UPDATE` and `R_GP_TRANSLATION`) is
  `u8 gpd_command, u8 endpoint, u16 profile, u16 cluster, u8 zcl_command,
  u8 payload_len`, then `payload_len` bytes when it is `0x00`–`0xFD`.
  `0xFE` means "derived from the GPD command as by the sink's default
  translation" and `0xFF` "the GPD command payload, copied"; neither carries
  payload bytes. Endpoint `0xFC` hands the GPD command to the sink's
  application untranslated.

**Remote GP provisioning** (`0x0A08`–`0x0A0D`, added 2026-11-19). The host
configures *other* GP sinks and proxies through the NCP, for example a
lamp that runs the zigbee-rs combo with the Translation Table
(`green-power-translation-table`, [Green Power](green-power.md) §3.8), or
any GP 1.1 sink with CT-based commissioning (gpsFunctionality bit 11) and
the Translation Table (bit 18). The NCP's own sink is not configured this
way; it keeps `GP_SINK_*`.

- **One GP cluster command per request.** The NCP encodes the GP command
  (`zigbee_gp::config`, `zigbee_gp::cluster`) and sends it from endpoint
  242 to endpoint 242, profile `0xA1E0`, cluster `0x0021`, NWK-secured,
  with APS ACK when unicast, through the queue of `APS_DATA_REQUEST`
  (`BUSY`, `INVALID_STATE` without a network). The response carries the
  ZCL TSN it used. Like `APS_DATA_REQUEST`, the request is two-phase:
  `EVT_APS_DATA_CONFIRM` with the request TID reports the delivery, and
  the target's answer arrives as an `EVT_GP_REMOTE_*` event with the same
  `zcl_tsn`.

  | Request | GP command | Answer |
  |---|---|---|
  | `GP_PAIRING_CONFIGURATION` | Pairing Configuration (client → server `0x09`), Default Response enabled | `EVT_GP_REMOTE_STATUS` (unicast only) |
  | `GP_SEND_PAIRING` | Pairing (server → client `0x01`) | none; also handed to the NCP's own proxy |
  | `GP_TRANSLATION_UPDATE` | Translation Table Update (client → server `0x07`), Default Response enabled | `EVT_GP_REMOTE_STATUS` (unicast only) |
  | `GP_TRANSLATION_REQUEST` | Translation Table Request (client → server `0x08`) | `EVT_GP_REMOTE_TRANSLATION_TABLE` |
  | `GP_REMOTE_SINK_TABLE_REQUEST` | Sink Table Request (client → server `0x0A`) | `EVT_GP_REMOTE_SINK_TABLE` |
  | `GP_REMOTE_PROXY_TABLE_REQUEST` | Proxy Table Request (server → client `0x0B`) | `EVT_GP_REMOTE_PROXY_TABLE` |

- **Destinations.** `dst` is a NWK address (not the NCP's own) or a
  broadcast (`0xFFFC`, `0xFFFD`, `0xFFFF`). The three table requests are
  unicast only (`INVALID_PARAMETER`): GP sinks and proxies answer unicast
  requests only. A broadcast Pairing Configuration or Translation Table
  Update gets no Default Response, so no event follows it.
- **Answers.** The NCP remembers the (destination, TSN) of the last 8
  unicast requests. Only a matching answer, unicast to endpoint 242 and
  NWK-secured, becomes an event; it never reaches the NCP's proxy or sink.
  Anything else (an unsolicited or late answer, a ninth outstanding
  request's oldest answer) stays with the stack. The host times out a
  missing answer itself (suggested: 3 s after the confirm).
- **Records.** Sink Table entries become `R_GP_SINK` (one group: the first
  commissioned group), Proxy Table entries `R_GP_PROXY` (one entry each,
  `format_version` 1) and translations `R_GP_TRANSLATION`. Keys are
  included only while key export is allowed (`SEC_LOCK_KEY_EXPORT`), as
  for the NCP's own tables. An entry the NCP cannot represent (an LPED GPD
  ID, a Translation Table entry with an additional information block, a
  malformed or truncated entry) ends the record list and sets `flags`
  bit 0; `status`, `total` and `start_index` are the target's.
- **What the typed requests cannot carry.** Application Description
  (action 0b101), switch information, report descriptors and additional
  information blocks are not provisioned through ZRHP
  (`INVALID_PARAMETER`). A raw `APS_DATA_REQUEST` can still carry them in
  `HOST_SINK` mode.
- **Sink authority.** In `NCP_SINK` mode a `GP_SEND_PAIRING` that removes
  a GPD of the NCP's own Sink Table, or that names the NCP (its IEEE or
  NWK address) as the unicast sink, is refused with `CONFLICT` and
  counted (`0x0813`): those pairings are the NCP sink's. A raw
  `APS_DATA_REQUEST` carrying a Translation Table Update/Request is still
  refused in `NCP_SINK` mode (step 5 below); the typed requests are the
  supported path.
- **Implementation:** `apps/ncp-coordinator/src/gp_remote.rs` over
  `zigbee_runtime::green_power::ncp::gp_ncp_expect_response`. Host-tested
  end to end (`apps/ncp-coordinator/tests/gp.rs`,
  `remote_provisioning_reaches_another_proxy_and_sink`): Proxy and Sink
  Table Requests answered by a second zigbee-rs router stack, a broadcast
  GP Pairing that pairs both the NCP's proxy and the remote proxy,
  `CONFLICT`, and Default Responses of a sink without the Translation
  Table. **Lab-tested on hardware 2026-11-20** (Thread BR H2 NCP → an
  ESP32-C6 combo over the air: Pairing Configuration Extend and Remove
  GPD, Translation Table Update add/remove and Request, Sink Table
  Request; [green-power.md 6.12](green-power.md#612-remote-gp-provisioning-over-the-air-ncp--c6-combo-2026-11-20)).
  `GP_SEND_PAIRING` and `GP_REMOTE_PROXY_TABLE_REQUEST` are not run on
  hardware.

**Coexistence with zigpy's own GP sink (normative).** zigpy (current `dev`)
has a complete sink in `zigpy.zgp.GreenPowerManager`:

- `permit_join` broadcasts GP Proxy Commissioning Mode;
- `_process_commissioning` sends a GP Response, a `Device_annce` for the
  alias, and a GP Pairing to pre-commissioned groupcast 0x0B84;
- `gp_packet_received` feeds `GreenPowerDevice` objects, which carry the
  quirks and entities;
- it subscribes the coordinator to group 0x0B84.

Both sinks must never pair, so in `NCP_SINK` mode the zigpy library (12.1)
makes zigpy a **shadow sink**:

1. **Same pairing semantics.** The library configures the NCP sink with
   `communication_mode = 2`, `group = 0x0B84` and **`security_level = 0x00`**
   (decision N1). This matches zigpy, so unsecured GPDs such as FlowerX GP
   and BGT1 GP are accepted. Pairings the NCP sends are
   then identical in semantics to zigpy's, so a later move back to a zigpy
   sink (for example EZSP) keeps every proxy's pairing valid.
2. **Permit join.** `permit(time_s)` → `NWK_PERMIT_JOIN` plus
   `GP_SINK_COMMISSIONING{enter, involve proxies, time_s}`. zigpy's
   `GreenPowerManager.permit_join` still runs and enters its commissioning
   window, but its transmissions are swallowed (step 4).
3. **Feeding zigpy.** Every `EVT_GP_FRAME` becomes a
   `zigpy.types.ZigbeeGpPacket` passed to `app.gp_packet_received()`:
   - commissioning frames with `result` 2, 3 or 5, so zigpy creates the
     `GreenPowerDevice` with the same key and counter. In bidirectional
     commissioning the Commissioning frame arrives with `result` 3
     (Commissioning Reply sent) and only the Success frame with 2; zigpy
     needs the result-3 frame to open its pending entry, otherwise it drops
     the Success frame as coming from an unknown GPD;
   - operational frames with `result` 1, so quirk entities update.

   zigpy's own counter and duplicate checks then see a strictly increasing
   counter, because the NCP already removed duplicates.
4. **Swallowed transmissions.** The library **does not transmit**, and
   reports success to zigpy for, every zigpy-originated packet that belongs
   to sink behaviour: GP cluster `0x0021` server → client commands from
   EP 242 (Pairing 0x01, Proxy Commissioning Mode 0x02, Response 0x06) and
   zigpy's alias `Device_annce` for a GPD. The NCP sink already sent its
   own. (Translation Table Update/Request are client → server commands
   0x07/0x08 that zigpy does not send; a library that sees them swallows
   them too.) A swallowed GP Pairing with `remove_gpd` set becomes
   `GP_SINK_REMOVE{send RemoveGPD}` (step 6).
5. **Defence in depth.** As a second guard, the NCP rejects such frames from
   the host with `CONFLICT` in `NCP_SINK` mode and counts them.
6. **Unpair.** `zigpy.green_power.unpair()` / `force_remove` of a GP device
   → `GP_SINK_REMOVE{send RemoveGPD}`.
7. **Migration and resume.** GP devices that zigpy already knows (from an
   EZSP era) are pushed once with `GP_SINK_TABLE_PUT` (flags 0, no Pairing
   on air). The proxies are already paired to 0x0B84. The library compares
   `GP_SINK_TABLE_READ` with zigpy's GP devices at every start and resume.
   Imported level-0 GPDs work, and so does re-commissioning them, because
   the NCP sink accepts security level 0 (decision N1).

Whether zigpy's internal sink path accepts NCP-decrypted packets
(`security_status` already processed) and swallowed Pairings without
retries must be proven by a zigpy-level test (14.3).

**Roadmap** (decision N2, amended).

- **zigpy fork.** A "sink on radio" hook is added in **our zigpy fork**
  (`faronov/zigpy`): a radio library declares that it owns the GP sink, and
  `GreenPowerManager` delegates permit, pair and unpair to it instead of
  transmitting. With the hook, steps 2 and 4 disappear; without it (stock
  zigpy), the library keeps them.
- **zigpy-zrhp.** Also maintained under `faronov`. Using the hook in Home
  Assistant means installing the forked zigpy. The library must keep working
  with stock zigpy through steps 2 and 4.
- **Upstreaming.** No upstream zigpy PR is planned. Proposing the hook or
  the library upstream is a later step that needs the user's approval.
- **Go hub and zigbee-herdsman.** They move to `NCP_SINK` later. v1 keeps
  them in `HOST_SINK`.

**Translation.** The NCP has no local application endpoint, so
`SinkConfig.endpoint = None`: no built-in GPD → ZCL translation runs on the
coordinator, and every accepted GPD command reaches the host as
`EVT_GP_FRAME`.

**Capacity.** `gp_sink_table` = 16 and `gp_proxy_table` = 8 on the H2 NCP
(8.9). `GP_SINK_TABLE_ENTRIES` follows the runtime's `ncp-capacity` product
parameter (8 otherwise, so router images are unchanged); both values are
reported in `SYS_NEGOTIATE`.

**Backup.** Sink entries go to `stack_specific.zigbee_rs.gp_sink_table` as
hex `R_GP_SINK` values, and proxy entries to `gp_proxy_table` (9.2). OCB
itself has no GP fields.

**Implementation notes** (`apps/ncp-coordinator/src/gp.rs` over
`zigbee_runtime::green_power::ncp`, feature `green-power-ncp`):

- The NCP boots in `NCP_SINK` with the defaults above (window 180 s, exit
  on first pairing, derived groupcast). `GP_SINK_CONFIG` is kept in RAM:
  a host sends it at every start. `window_s` 0 selects 180 s; a
  `security_level` with bit 3 (involve the Trust Center) is accepted and
  advertised in gpsSecurityLevel: the NCP is the Trust Center, so the bit
  does not stop its sink (`green-power-involve-tc`, green-power.md 3.10). `GP_SINK_COMMISSIONING` (enter) also sets
  `gpsCommissioningWindow` (non-zero `window_s`) and the "on first pairing"
  exit bit from its flags; it needs a running network and `NCP_SINK`
  (`INVALID_STATE`).
- **Up to NCP 0.1.11 the sink missed groupcast GP Notifications**
  (`NCP_SINK`, communication modes 1 and 2): a proxy's GP Notification to
  the GPD's group or to the pre-commissioned one was passed to the host as
  an ordinary `EVT_APS_DATA_INDICATION`. A GPD out of the NCP's own range
  could be commissioned through a proxy, but its commands gave no
  `EVT_GP_FRAME`. GPDs that the NCP hears itself, the unicast modes and
  `HOST_SINK` were not affected.
- `GP_SET_SHARED_KEY` sets gpSharedSecurityKeyType and
  gpSharedSecurityKey (`green-power-key-provisioning`): a protected GPD that
  asks for a key at commissioning gets the shared or derived key, TC-LK
  protected when it uses key encryption (always for the network key).
  Key types 0–4 and 7; reserved types are `INVALID_PARAMETER`. A GPD whose
  key is known out of band is imported with `GP_SINK_TABLE_PUT`
  (green-power.md 3.11).
- `EVT_GP_FRAME.result` follows the sink outcome: 0–4 as listed. Result 5
  reports a Commissioning or Application Description frame of a GPD whose
  Application Description is still being collected (the pairing completes
  with result 2 on the frame that delivers the last report, or with result
  3 when that frame asks for a Commissioning Reply).
- `EVT_GP_APP_DESCRIPTION` hands the host each Application Description's
  new report descriptors as received (collected for 20 s after the
  Commissioning; reason 15 `DescriptionTimeout` in
  `EVT_GP_COMMISSIONING_FAILED` when they do not complete). The NCP does
  not interpret them: the host parses them (`zigbee_gp::app_description`)
  to decode the GPD's Compact Attribute Reports. A bidirectional commissioning reports the
  Commissioning frame with result 3 and the completing frame (Success)
  with result 2; `EVT_GP_COMMISSIONED` carries the full `R_GP_SINK`
  (key, counter). `rssi` is -128 (the MAC reports none); `lqi` is the
  GPDF's, or the APS frame's for a proxied one. An encrypted frame the sink
  could not decrypt for the report keeps its raw payload, flag bit 1 clear,
  `command_id` 0xFF.
- The NCP sink answers a proxy's GP Pairing Search with GP Pairing for a
  matching Sink Table entry, unicast to the proxy, without involving the
  host (`zigbee_gp::sink` `pairing-search`).
- `R_GP_SINK` carries one group: a pre-commissioned groupcast entry exports
  its first group. `GP_SINK_TABLE_PUT` and `GP_SINK_REMOVE` need a running
  network (`INVALID_STATE`; the table is restored from NV when the network
  resumes). An imported entry's counter is taken as the last accepted one
  and is persisted exactly. Table reads page at
  400 record bytes (`n` may be smaller than the remaining entries; continue
  at `start + n`). `R_GP_PROXY` holds one entry per record (`format_version`
  1); with export locked its key bytes are zero.
- `HOST_SINK` hands the host's GP Pairing and Proxy Commissioning Mode, not
  only GP Response, to the local proxy (broadcast, group or unicast to the
  NCP): its proxy must be paired and in commissioning mode like any other.
  Its GP Notifications and Commissioning Notifications are copied once per
  GPDF (several destinations), and one addressed to the NCP itself is not
  transmitted. Group-addressed GP frames reach the host only for groups the
  GP endpoint is a member of (the NCP sink's or the proxy's; there is no
  host group-membership command yet).
- Counters (`DIAG_GET_COUNTERS` group bit 7, IDs `0x08xx`): `0x0801`–
  `0x080F` sink drops by `SinkDrop` reason code (duplicates `0x0807`, stale
  `0x0806`, unknown GPD `0x0803`), `0x0810` reports lost to a full queue,
  `0x0811` local proxy copies, `0x0812` frames handed to a host sink,
  `0x0813` `CONFLICT` refusals.
- Persistence: the runtime's GP journal (`ZBGS` sink record paired with the
  Proxy Table record, adaptive counter records) in the product's `zbnv` GP
  window, 2 × 8 KiB logical sectors; restored by the coordinator's
  `NWK_INIT` resume like the router combo's.

---

## 8. Hybrid table protocol

### 8.1 Principle, standalone mode and automatic paging

The NCP runs the complete stack with **bounded caches**. The host stores
the **complete tables** and can serve entries to the NCP on demand.

The protocol is designed so that host data loss can cost availability but
never safety. If the host loses data, some devices may have to rejoin, but
no frame counter is ever reused and no key is ever silently replaced. That
guarantee rests on two decisions:

1. Every outgoing frame counter lives only on the NCP, as one NWK counter
   and **one global APS counter**, and is reserved durably there. The host
   only ever supplies *floors* (8.4).
2. A cached entry that holds state the host has not yet durably stored
   (*dirty*) cannot be evicted (I1).

**Modes** (decision 4). The NCP decides; the host does not have to
configure anything.

| Mode | When | Behaviour |
|---|---|---|
| **Standalone** (default) | All TC-device entries fit the NCP cache (`max_tc_devices`, 256 on the H2) | No lookups and no evictions. The NCP still writes back `NEW`/`UPDATE` entries if the host set `HOST_TABLES`, so the host store stays complete and paging can start at any time without a bulk transfer. |
| **Paging** (automatic) | A new keyed device must be admitted while the cache is full of clean, unpinned entries, and the host set `HOST_TABLES` | The LRU clean entry is evicted (it is already on the host). Later misses use `TBL_LOOKUP` (8.6). `SYS_GET_STATUS.flags` bit1 and counters report paging. |
| **Full without host tables** | Cache full and the host did not set `HOST_TABLES` (small embedded hosts without a store, or a misconfigured host) | The joiner is refused with `EVT_DEVICE_JOINED{decision=denied}` and a counter. The network keeps working for existing devices. |

The **address-map cache** is never a "mode". Its entries are clean, derived
data (IEEE ↔ NWK learned from frames, announces and the host). They are
evicted freely and re-learned, and they are only looked up on the security
paths of 8.6.

### 8.2 Detailed placement

| Data | NCP | Host | Paging |
|---|---|---|---|
| Device identity (IEEE, NWK, capability) | Address-map cache (512) + child table + neighbor table | Device registry (all devices) | `TBL_LOOKUP` only on the security paths (8.6); `TBL_PUSH` preload |
| Per-device unique TCLK / application key + incoming APS floor + attributes | TC-device cache (256), journaled | Link-key store (all) | Standalone, or pull on demand in paging mode; write back on NEW/UPDATE/EVICT |
| EZSP-hashed devices without an explicit key | Derived on demand from the seed (7.5), then cached like other keys | Nothing beyond the floor | Floors written back on eviction only |
| Children of the coordinator | Child table + `ChildTableJournal` (authoritative, 64) | Mirror (backup) | Not paged; capacity `max_children` |
| Source routes | Cache of the latest route records (128; 64 compact), learned while the NCP is a concentrator (7.2 `NWK_CONCENTRATOR`) | Relays per device (zigpy `device.relays`) | None needed: routers send Route Records after each MTORR. Host relays in `APS_DATA_REQUEST` and `TBL_PUSH` are reserved (`HOST_SOURCE_ROUTES` not advertised) |
| Neighbor / routing / discovery tables | Authoritative, RAM | — (read via DIAG) | None; rebuilt by Link Status and MTORR |
| Bindings / groups with the coordinator as source | APS tables (32 bindings, 16 groups × 8 endpoints) | Mirror | `NWK_GROUP_MEMBERSHIP`; resynced at start; groups read with `TBL_READ` of table `0x0D` and backed up as `APS_GROUP` (9.3) |
| Network key, NIB, TCLK, hashed-TCLK seed, TC policy | Authoritative | Backup copy | None |
| Outgoing NWK counter and global APS counter | Authoritative, reserved | Checkpoint log (floors) | `EVT_FC_CHECKPOINT`, floors in `NWK_INIT` |
| GP Proxy Table / GP Sink Table | Authoritative (GP journal) | Mirror via `EVT_GP_*` and backup | `GP_*_TABLE_READ`, `GP_SINK_TABLE_PUT` (7.11) |

### 8.3 Cache model and invariants

Each cached TC-device entry has:

- the record (9.3);
- `rev`, a `u32` from an NCP-wide, NV-persisted counter, incremented on
  every NCP-side modification;
- `dirty`: changed since the host last acknowledged it;
- `pinned`: children, keys of in-progress TC transactions, or
  host-requested.

Eviction is LRU among clean, unpinned entries.

With the global APS counter, an entry carries **no outgoing-counter state**.
Only these changes make it dirty:

- a new key;
- an attribute change (provisional → verified);
- a key-sequence change;
- the incoming APS floor, but only for the writeback that accompanies an
  eviction.

| Invariant | Statement |
|---|---|
| **I1** key durability | Every link key a device may be using is durable in an NCP journal, or acknowledged durable by the host, at every instant. A NEW key is journaled on the NCP before Transport-Key/Verify-Key, which the existing TC journal already does. A dirty entry is evicted only after a `TBL_WRITEBACK(EVICT)` has been acknowledged. |
| **I2** counter monotonicity | The NWK counter and the global APS counter are allocated only below an NCP-durable reservation limit. Every input (restore, floors) can only raise them. |
| **I3** replay floors | An inbound APS floor is durable on the NCP before the frame is accepted (existing two-phase commit). The eviction writeback carries the floor, and the host stores `max(stored, received)`. |
| **I4** stale updates | The host ignores a writeback whose `rev` ≤ its stored `rev` for that key. The NCP refuses a host push to a dirty entry with `CONFLICT` unless `force` is set. |
| **I5** host deletion | When the host deletes a device, it sends `TBL_INVALIDATE` (and `NWK_REMOVE_DEVICE` if the device must leave). The NCP drops the cached entry even if it is dirty, because deletion is the host's decision. |

### 8.4 Frame counters and keys

**NWK outgoing counter** (existing).

- There is one counter for the active network key. Before use, the NCP
  commits a reservation of `fc_stride = FRAME_COUNTER_RESERVATION_SIZE =
  0x400` values to `SecurityStateJournal`.
- After every commit it emits `EVT_FC_CHECKPOINT{domain=1, key_seq,
  durable_limit, generation}`. At 200 frames/s that is about one event every
  5 s.
- After a reboot the NCP resumes at the durable limit.

**Global APS outgoing counter** (decision 2; runtime change **N**).

| Aspect | Specification |
|---|---|
| Semantics | One `u32` counter is used for **every** APS-secured frame the NCP sends, under any link key: global TCLK, unique TCLKs, EZSP-derived keys, application keys, key-transport and key-load keys. Each partner sees a strictly increasing counter with gaps, which is all the receiver's replay check requires. No `(key, counter)` pair can ever repeat. This matches EmberZNet, which keeps one APS frame counter next to the NWK counter (bellows `write_aps_frame_counter`). |
| Scope | Selected by the coordinator/TC app (`TrustCenterCoordinatorApp` in global mode, the NCP product). End-device and router images keep their current per-key counters; their single TCLK makes the two schemes equivalent. |
| Allocation | `next()` returns `c` and increments it. If `c ≥ limit`, the runtime first commits `limit' = c + fc_stride` to the Trust Center journal, in the same snapshot as its device table, then emits `EVT_FC_CHECKPOINT{domain=2}`. A failed commit fails the send with `SECURITY_ERROR`, and nothing is transmitted. At `0xFFFF_FFFF` APS-secured sends are refused and `EVT_FATAL` is raised; this is unreachable in practice. |
| Reboot | Resume at the durable limit, as for NWK. |
| Data structures | In global mode a link key has no outgoing counter of its own, neither in `ApsLinkKeyEntry` nor in the Trust Center's device table. The TC-device journal record keeps its per-key fields: every key gets the global limit there (counter: limit − 1), so firmware that reads them starts at or above it. A reservation writes the whole record, so these fields and the global limit are always from the same write. `ApsSecurity` takes outgoing counters from the one reservation the runtime installs. |
| Migration from per-key counters | On the first boot of firmware in global mode over an existing per-key journal: `start = max(every per-key outgoing_frame_counter_limit in the TC-device journal and the APS key table, every TC APS reservation)`. The highest limit of a record goes into its global limit as the record is read, so nothing else has to look at the keys. The runtime commits the global reservation, then writes the new journal format version. Until that commit completes, no APS-secured frame is sent. |
| Downgrade | Firmware that predates the format version must not run on migrated NV. Release builds refuse it with every other downgrade: `FW_BEGIN` accepts no image older than the running one. There is no separate check of the NV format. If old firmware is forced on through the ROM recovery path, it skips the Trust Center snapshots of a version it does not know. It resumes the newest one it can read, possibly an older snapshot with older devices, keys and APS limit, or else an empty Trust Center table. The network itself (security journal: network key, NWK counter) resumes, so this is not a factory-new start. Its APS counter can then start below values already used, and only the host's floors in `NWK_INIT` (8.7) keep it above them. The Trust Center table of the coordinator NCP is therefore written as record version 6 (readable by firmware before version 7) until it holds what only version 7 can (an EZSP hashed-TCLK root, an EZSP-hashed or unknown key), and as version 6 again once it no longer does. Records of the other coordinator builds (versions 4 and 5) carry the same origin codes after an unknown-key admission; firmware before them reads such a record as corrupt and falls back the same way. |
| Host-visible | `SEC_GET_FRAME_COUNTERS` (`aps_current`, `aps_limit`), `EVT_FC_CHECKPOINT{domain=2}`, `NWK_INIT.aps_fc_floor`, `EVT_NCP_READY.aps_fc_limit`. |
| Backup mapping | Export: OCB `tc_link_key.frame_counter` and **every** `devices[].link_key.tx_counter` = the durable APS limit. Import: `aps start = max(all tx counters, TCLK counter, RS_PARAMS limit) + aps_margin` (9.4). |

**Floors from the host.**

- The host appends every `EVT_FC_CHECKPOINT` to a durable checkpoint log.
  It must persist at least once per 8 checkpoints per domain, so the log
  lags the NCP by at most `8 × fc_stride`.
- `NWK_INIT{nwk_fc_floor, aps_fc_floor}` passes `last_logged_limit +
  9 × fc_stride` (≤ 9 216 above the logged value).
- The NCP sets `counter = max(own durable limit, floor)` and commits a new
  reservation before the first transmission.
- This protects against an NCP whose NV was rolled back, for example by
  reflashing an old NV image, a ROM-path recovery, or swapping a chip with a
  stale backup.

**Proof sketch (no reuse).** Let L be the NCP's last durable limit in either
domain.

- The NCP transmits only values below L.
- After a reboot it continues at ≥ L.
- Restore sets the start to ≥ the backup value + margin (9.4).
- Floors only raise the value.
- With one global APS counter, the argument covers every APS key at once.

The only remaining hazard is two NCPs active at once with the same keys, for
example an old adapter still powered during a migration. Hosts must refuse
to restore while another adapter for the same network is connected. Section
9.6 requires unplugging the old adapter.

**Keys.**

- The network key, global TCLK and hashed-TCLK seed stay on the NCP and are
  copied into backups.
- Unique link keys are created on the NCP (TC generated, or derived from an
  install code) and are written back with `NEW` while pinned (I1).
- Keys pushed by the host (`SEC_ADD_LINK_KEY`, `TBL_PUSH`, restore) are
  stored as provided.

### 8.5 TABLES commands (`0x05xx`, endpoint 3)

Table IDs equal record types (9.3): `0x05` DEVICE, `0x08` SOURCE_ROUTE,
`0x09` GP_PROXY, `0x0B` GP_SINK (read-only here; written with `GP_*`),
`0x0D` APS_GROUP (read-only; written with `NWK_GROUP_MEMBERSHIP`;
capability bit 24).

| ID | Name | Direction | Request payload | Response after `status` |
|---|---|---|---|---|
| `0x0501` | `TBL_LOOKUP` | NCP → host | `u8 table, u8 key_type (1 IEEE, 2 NWK), key[8\|2]` | `u32 rev, record` (`NOT_FOUND` if unknown) |
| `0x0502` | `TBL_WRITEBACK` | NCP → host | `u8 table, u8 reason (1 NEW, 2 UPDATE, 3 EVICT, 4 DELETE), u32 rev, record` | — (`SUCCESS` only after a durable host commit; otherwise `STORAGE_ERROR`, and the NCP retries with backoff while keeping the entry dirty) |
| `0x0503` | `TBL_PUSH` | host → NCP | `u8 table, u8 flags (bit0 pin, bit1 force, bit2 only if free space), u8 n, n×record` | `u8 n, n×{u8 status, u32 rev}` |
| `0x0504` | `TBL_INVALIDATE` | host → NCP | `u8 table, u8 key_type, key[]` | — (`NOT_FOUND` is not an error) |
| `0x0505` | `TBL_SYNC` | host → NCP | `u32 host_db_epoch, u32 last_ncp_table_epoch, u32 host_max_rev, u8 flags (bit0 host store rolled back)` | `u32 ncp_table_epoch, u32 host_acked_rev, u16 dirty, u16 cached_devices, u16 cached_routes, u8 paging_active` |
| `0x0506` | `TBL_READ` | host → NCP | `u8 table, u16 cursor, u8 max` | `u16 next_cursor (FFFF = end), u8 n, n×{u32 rev, u8 state (bit0 dirty, bit1 pinned), record}` |
| `0x0507` | `TBL_STATS` | host → NCP | `u8 table` | `u16 capacity, u16 used, u16 dirty, u16 pinned, u32 hits, u32 misses, u32 evictions, u32 lookup_timeouts` |
| `0x0580` | `EVT_TBL_EPOCH_CHANGED` | NCP → host | `u32 new_epoch, u8 reason (1 factory reset, 2 restore, 3 NV re-initialized)` | event |
| `0x0581` | `EVT_TBL_PAGING` | NCP → host | `u8 active, u16 cached, u16 capacity` | event (paging started or stopped) |

**`TBL_PUSH` of link keys.** A DEVICE record with a link block adds the
device to the Trust Center's table: with a key given before it joins
(`origin` 3), or one of a backup that a restore did not stage (9.4: an NCP up
to 0.1.13 stages 64). Up to 16 records a request. With
capability bit 28 `LINK_KEY_BATCH`:

- It only fills in what the table does not have. A known device stays as it
  is, counters included. With the same key the answer is `SUCCESS` and
  nothing is written, so a request can be repeated. With another key it is
  `CONFLICT`: the device got a new key since the backup. A device known
  without its key (it rejoined before the key came) gets the key.
  `SEC_ADD_LINK_KEY` replaces a key.
- `rx_floor` is kept: no APS frame at or below it is accepted. 0 means that
  none was received under the key.
- A child of the NCP is known at its address from then on, as after a
  restore.
- `origin` 1 (install code), 2 (Trust Center generated) and 4 (EZSP-hashed)
  are kept with their `attrs`, as by a restore. Any other key is the host's,
  provisional; the default global key stays the default global key.
- The keys of one request are stored with one journal write. The write takes
  up to 0.5 s on an ESP32-H2 with a full table, and the radio misses frames
  meanwhile: send several keys a request (8 fit any link profile) and leave
  about a second between two.
- The other refusals are `NO_SPACE` (the table is full), `ALREADY_EXISTS`
  (the same address earlier in the request), `INVALID_STATE` (the device is
  being removed) and `INVALID_PARAMETER` (malformed). They concern their
  record only. `STORAGE_ERROR` is told for each record that was to be
  written; repeat it.

Without the bit (NCP up to 0.1.13) a pushed key replaces the one the table
has and is the host's, each key costs a journal write of its own, and every
failure is `NO_SPACE`.

**`TBL_READ` paging.** `cursor` is an entry index and `next_cursor` the
first entry not sent (`FFFF` at the end); `max` is clamped to 1..8. A
standalone NCP (8.1) reports `rev` 0 and no dirty bit; DEVICE entries of
children are pinned, APS_GROUP entries never are. A page needs the network
up (`INVALID_STATE` otherwise), like the export. After a journal failure
that also kept the NCP from reading its table back, every command of this
group and the export answer `INVALID_STATE` until it has. Entries added or removed
between pages can shift the others by one, so a host that needs a
consistent view (for example after its own `NWK_GROUP_MEMBERSHIP` calls)
reads again from cursor 0. `TBL_STATS` of table `0x0D` reports `capacity`
(= capacity 9 `group_table`) and `used`; `TBL_PUSH` and `TBL_INVALIDATE`
of a read-only table answer `UNSUPPORTED_COMMAND`, as does any table the
NCP does not serve. The group table belongs to the network: it is wiped
with it (`NWK_LEAVE_RESET`) and replaced by a restore, both announced by
`EVT_TBL_EPOCH_CHANGED`; membership changes leave `table_epoch` as is.

```text
req: 00 0605 0300 0400 | 0d 0000 08
rsp: 40 0605 0300 1d00 | 00 ffff 02 | 00000000 00 0d 0400 840b 01 f2
     | 00000000 00 0d 0500 3412 02 01 03
```

(`messages.json` `tbl_read_aps_group`/`_rsp`: group `0x0B84` with the GP
endpoint 242, group `0x1234` with endpoints 1 and 3.)

**`TBL_SYNC` handling.**

- After `TBL_SYNC` the NCP re-sends every dirty writeback.
- With bit0, or when `host_max_rev < host_acked_rev`, it re-sends **every**
  cached entry as `UPDATE`.
- `host_acked_rev` is the highest `rev` the host ever acknowledged. The NCP
  persists it in the TC journal append that clears the dirty bit. A host
  whose store was restored from an older snapshot (for example an HA backup
  restore) is detected automatically, because its `host_max_rev` is smaller.

`table_epoch` is NCP-persisted. It changes whenever the NCP's tables are
wiped or replaced. The host stores `(ncp_ieee, table_epoch)`, and a mismatch
in `EVT_NCP_READY` means "the NCP no longer holds what you think".

Example (`messages.json`): the NCP looks up NWK `0x4F21`, and the host
returns rev 41 with a link key whose `tx_counter` (informational: the
global APS limit) is 14 024 and whose rx floor is 3:

```text
req: 00 0105 0100 0400 | 05 02 214f
rsp: 40 0105 0100 2e00 | 00 29000000 | 05 2600 0c0b0afeff142e84 214f 0a
     a0a1a2a3a4a5a6a7a8a9aaabacadaeaf 00 02 03 c8360000 03000000
```

### 8.6 Miss handling (paging mode only)

| Situation | NCP action | Bound |
|---|---|---|
| Inbound APS-secured frame, key not cached | Resolve the source IEEE (APS auxiliary header extended nonce, NWK header extended source, or address-map cache). If unknown, or the key is not cached, send `TBL_LOOKUP`. Park the frame in the miss queue. When the key arrives, run the normal replay and MIC checks with the record's floor. EZSP-hashed devices need no lookup for the key itself, only for the floor of an evicted entry. | Miss queue `tbl_miss_queue_len` (8) × 128 B. Timeout `tbl_lookup_timeout_ms` (250). On overflow or timeout the frame is dropped and counted (no APS ACK, so the sender retries). |
| Join or rejoin of an IEEE not cached (Update-Device or association) | Lookup by IEEE for a preconfigured key or install code. `NOT_FOUND` ⇒ apply the TC policy (global TCLK allowed or not). | Joins tolerate seconds; lookup bounded by the timeout. Host absent ⇒ policy-only decision, counted. |
| Request-Key / TCLK update | Generate the key, journal it (pinned), transport it, write back `NEW`. | At most `max_ncp_requests` (8) outstanding NCP → host requests |
| Outbound APS-secured unicast, key not cached | Lookup, then send. Without a key: confirm `FAILURE` with `zb_status` = APS security fail, counted. | Same timeout |
| Outbound IEEE-mode unicast, NWK unknown | Lookup by IEEE. | Same timeout |
| Outbound unicast without relays | Use the cached source route (7.2 `NWK_CONCENTRATOR`), else the routing table, else NWK route discovery; a concentrator also schedules a repair MTORR for a device several hops away it has neither. **No lookup in v1.** | — |
| Indication source IEEE | Caches only, **no lookup**. Flag bit2 tells the host whether it was filled. | — |
| Cache full of dirty or pinned entries | Admission of a new joiner is refused (TC denies) with counter + `EVT_DEVICE_JOINED{decision=denied}`. Lookups still work through one temporary slot. | — |

In standalone mode none of these lookups happen.

### 8.7 Consistency after reboots

| Event | NCP | Host |
|---|---|---|
| NCP reboot, NV intact | Restores the network, children, cached keys, floors and both counters from its journals. Address-map and source-route caches start empty. Keeps `table_epoch`. Re-sends dirty writebacks after the session. | Sees a new `ncp_cookie`. Runs **seamless resume** (12.1): `NWK_INIT` with floors, `TBL_SYNC`, replay of endpoints, groups, TC policy, GP sink configuration, permit-join remainder and key-export lock. It falls back to a full re-initialization only if the state cannot be reconciled. |
| Host restart, NCP running | Network keeps running. Indications are queued, then counted. Dirty writebacks wait. | Handshake, `SYS_NEGOTIATE`, `EVT_NCP_READY(network up)`. `NWK_INIT` is idempotent (applies floors only). `TBL_SYNC`. |
| Host store restored from an older snapshot | Detected by `TBL_SYNC` (`host_max_rev < host_acked_rev`) ⇒ writes back **all** cached entries. | Merges by `max(rev)` and `max(floor)`. Keys created **and evicted** after the snapshot are lost: those devices raise `EVT_KEY_FAILURE` and must rejoin (I1 still prevents silent key replacement). In standalone mode nothing is lost, because every key is still on the NCP. |
| NCP NV wiped, chip replaced, or `table_epoch` mismatch | `EVT_NCP_READY{network_state=0}` or a new epoch. | Restore from the latest backup (9.4) with checkpoint-log floors. |
| Power cut of both | Each side recovers as above. | — |
| Restore interrupted | Staging is discarded at boot (atomic commit); the old state remains. | Retry the restore. |

### 8.8 Host persistence duties

A host that sets `HOST_TABLES` (host capability bit0) must:

- commit a writeback durably before answering `SUCCESS`:
  - SQLite: a transaction with `synchronous=FULL`;
  - embedded raw-flash journal: a record written and read back with a valid
    CRC and commit marker;
- keep the FC checkpoint log as in 8.4;
- keep `(ncp_ieee, table_epoch, host_db_epoch, host_max_rev)`;
- answer `TBL_LOOKUP` within the timeout, from RAM or PSRAM;
- never block the TABLES endpoint behind ZIGBEE traffic.

Per-host store:

- **zigpy library:** a sidecar SQLite database next to zigpy's
  `zigbee.db` (12.1).
- **Go hub:** its own SQLite database.
- **zigbee-herdsman:** a sidecar file (12.3).
- **Embedded hub:** a raw-flash journal (3.4).

A host that does not set `HOST_TABLES` gets standalone behaviour only, and
new keyed devices beyond the NCP cache are refused (8.1).

Host capability bits (`host_caps`):

| Bit | Meaning |
|---:|---|
| 0 | `HOST_TABLES`: the host serves 8.5 |
| 1 | `FC_CHECKPOINTS`: the host keeps the checkpoint log |
| 2 | `RETRY_CACHE`: the host uses 6.5 |
| 3 | `GP_SHADOW`: the host mirrors NCP-sink GPDs into its own GP layer (7.11) |
| 4 | `CHILD_POLL_EVENTS`: the host consumes `EVT_CHILD_POLL` (7.2; sent only by an NCP with capability bit 25) |
| 5 | `ROUTE_RECORD_EVENTS`: the host consumes `EVT_ROUTE_RECORD` (7.2; sent only by an NCP with capability bit 26) |

### 8.9 ESP32-H2 NCP budget (decision 9)

**RAM.** The H2 application RAM region in the vendored esp-hal linker
script is `RAM: ORIGIN 0x40800000, LENGTH 0x3EFD0` = **258 000 B**
(`vendor/esp-hal/ld/esp32h2/memory.x`). `.data`, `.bss` and the stacks
share it.

| Item | Bytes | Basis |
|---|---:|---|
| Today's H2 combo-light router (`.bss` 70 684 + `.data` ≈ 3 300) | ≈ 74 000 | [Green Power §3.7](green-power.md) size table; includes the 32 KiB `esp-alloc` heap that the H2 example declares |
| ZRHP link: 16 + 16 slots, 4 096 B TX and 1 280 B RX payload arenas, COBS 656 | 7 392 | 5.7, 5.8; measured `size_of` on 32-bit (16 × 652 each way would be 21 520; the H2 image's `.bss` fell by 15 032 B) |
| TC-device / link-key cache: 256 × 48 B (IEEE 8, NWK 2, key 16, rx floor 4, rev 4, attrs/origin/seq/flags 4, LRU and index 8, padding 2) | 12 288 | decision 9 |
| Address-map cache: 512 × 12 B | 6 144 | decision 9 |
| Source-route cache: 128 × 20 B | 2 560 | 8 relays |
| Children 64 (see below): neighbor table 32 → 96 (+64 × 32 B), child records 64 × 24 B, source-match table 16 → 64 (+48 × 10 B), indirect queue 8 → 16 frames (+8 × 128 B) | 5 088 | — |
| APS request queue: `max_aps_inflight` 16 × 160 B | 2 560 | — |
| APS ACK table: 20 entries (16 for the host + 4 for the stack; compact 12 = 8 + 4), each ≈ 165 B (128-byte frame copy for retries, security context, timers) plus its completion handle | ≈ 3 400 | was 8 entries against 16 accepted requests; MG24 NCP measured `.bss` +2 048 B for the 12 added entries |
| Host-absent queue 32 × 80 B + miss queue 8 × 128 B + retry cache 64 × 24 B | 5 120 | — |
| GP Sink Table 8 → 16 entries (+8 × ~80 B) | 640 | Measured 2026-11-19 for the whole NCP GP combo (H2 Thread-BR image): device +4 928 B (Proxy 2 264 + Sink 2 480 + reply buffers), NCP report queue 916 B, `.data` +776 B; the 32 KiB `esp-alloc` heap moved to the reclaimed 2nd-stage bootloader RAM (`dram2_seg`), so the main stack grew by 25 860 B |
| **Total static** | **≈ 116 000** | about 45 % of the region |
| Remaining for stacks and margin | ≈ 142 000 | Must be confirmed by the product's post-link check and stack painting |

**`max_children = 64`.**

- RAM is not the limit: about 80 B per child, including its neighbor slot,
  source-match entry and its share of the indirect queue.
- The binding limit is the child journal record: `8 + 2 + C × 14` bytes
  (`CHILD_ENTRY_LEN` = 14) must fit a slot minus its 16-byte CRC and
  commit trailer.
  - Router images use 512 B slots, so C ≤ 34 (`MAX_PERSISTED_CHILDREN` = 32).
  - With **1 024-byte slots**, C ≤ 71. 64 children need 906 B. The
    `ncp-capacity` feature selects them (`MAX_PERSISTED_CHILDREN` = 64).
- 64 is the first power of two that is ≥ 32 and fits. A restore whose child
  list exceeds 64 demotes the extras (note `CHILD_DEMOTED`), and they
  rejoin.
- Concurrent delivery to sleepy children is bounded separately, by the
  16-frame indirect queue and the 64-entry source-match table.

**Flash** (NV journals, both module variants). The ESP32-H2-MINI-1 on the
BR board exists with 2 MB (`-H2S`) and 4 MB (`-H4S`) flash, so the product
defines both layouts.

| Journal | Geometry | Size | Calculation |
|---|---|---:|---|
| `SecurityStateJournal` (NWK reservation, keys, APS replay floors) | 2 × 16 KiB logical sectors | 32 KiB | Coordinator guide: 16 KiB sectors for the full 64-entry replay table |
| `TrustCenterStreamJournal` (256 cached entries) | 2 × 32 KiB | 64 KiB | Implemented snapshot (record version 7; version 6 is still read): 43 B header + 256 × 75 B (the per-key counter fields hold the global APS limit) + 1 + 8 × 16 B allowlist + 3 B rotation + 1 + 32 removal intents × 16 B + 22 B trailer (global APS limit, EZSP hashed-TCLK root) = 19 910 B, **streamed** across 5 × 4 KiB chunk slots (4 060 B payload each) with a single commit marker after all chunks. The planned 72 B entries (rev/host-ack) and delta appends are not implemented: every store writes a full snapshot (a sector holds 8 one-chunk or one 5-chunk snapshot). The snapshot of a network that is being installed always goes into the sector without the last network that ran, 2¹⁶ generations later, so that network's incoming counters can still be read when the new one never starts; older firmware reads the newest snapshot, as before. |
| `ChildTableJournal` (64 children) | 2 × 4 KiB, 1 024 B slots | 8 KiB | 906 B record + trailer |
| GP journal (Proxy 8 + Sink 16) | 2 × 8 KiB, 1 024 B slots | 16 KiB | Sink snapshot 1 + 16 × (1 + 45) = 737 B fits a slot. The proxy+sink pair uses 2 slots. 8 KiB sectors give room for adaptive counter records (32 B). |
| APS tables (bindings, groups, application keys) | 2 × 4 KiB | 8 KiB | as on routers |
| Identity and settings (IEEE override, UART default) | 2 × 4 KiB | 8 KiB | — |
| **Total** | | **136 KiB** | — |

Partition tables (proposal; the product's post-link layout check must
enforce them). Both have **two application slots**: they carry the NCP's
firmware rollback (decision N6, amended 2026-11-18). `FW_*` writes the
inactive slot, `FW_ACTIVATE` starts a trial boot, the host confirms with
`FW_CONFIRM`, and the H2 bootloader returns to the previous slot if the new
image is not confirmed (7.9).

| Flash | Bootloader | Partition table | otadata | ota_0 | ota_1 | NV (`zbnv`) |
|---|---|---|---|---|---|---|
| 4 MB | 0x0 (32 KiB) | 0x8000 (4 KiB) | 0x9000 (8 KiB) | 0x10000, 0x1E0000 (1.875 MiB) | 0x1F0000, 0x1E0000 | 0x3D0000–0x400000 (192 KiB: 136 used + 56 spare) |
| 2 MB | 0x0 (32 KiB) | 0x8000 (4 KiB) | 0x9000 (8 KiB) | 0x10000, 0xE0000 (896 KiB) | 0xF0000, 0xE0000 | 0x1D0000–0x200000 (192 KiB) |

- The NCP image is estimated at 650–700 KB: today's combo light is 562 960
  B, plus the ZRHP link, the app and the caches. Both slots of the 2 MB
  layout hold such an image (917 504 B each, ≥ 200 KiB headroom).
- The hwlab Thread BR board's H2 has 4 MB (GigaDevice c84016, measured
  2026-11-18).
- This is an NCP-product layout. It does not move the existing devkit
  product's `zbnv` at 0x3F0000.
- `SYS_GET_INFO.flash_size` lets hosts and the ROM recovery path pick the
  right images.

**Implementation status (`ncp-capacity`).** One opt-in cargo feature per
crate (`zigbee-nwk`, `zigbee-aps`, `zigbee-bdb`, `zigbee-mac`,
`zigbee-runtime`, `router-app`) selects the NCP table sizes; only
`apps/ncp-coordinator`, `products/esp32-zigbee-ncp` and
`examples/esp32-ncp` enable it, and images without it are byte-identical.

| Table | Router / TC build | `ncp-capacity` |
|---|---:|---:|
| APS link-key table (`MAX_KEY_TABLE_ENTRIES`) | 32 | 256 |
| Trust Center devices (`MAX_TRUST_CENTER_DEVICES`) | 32 | 256 |
| TC removal intents (`MAX_PENDING_UNKNOWN_REMOVALS`) | 32 | 32 |
| Persisted APS application keys | 32 | 32 |
| Address map | 32 | 512 |
| Neighbor table | 32 | 96 |
| NIB `max_children` default | 20 | 64 |
| Persisted children / child-journal slot | 32 / 512 B | 64 / 1 024 B |
| Source-route cache | 32 | 128 |
| Indirect queue | 8 | 16 |
| NWK replay-floor table | 64 | 128 |
| ESP Frame Pending source table | 16 | 64 |
| Security-journal replay domains | 112 | 400 (16 KiB sectors required) |

**Compact tier (`ncp-capacity-compact`, CC2652P7).** Parts with less RAM
than the H2 enable `ncp-coordinator-app/compact`: 128 Trust Center devices
and link keys, a 256-entry address map, 64 neighbors with 32 children, 64
source routes, 96 NWK replay floors, an 8-frame link window and 1 KiB
endpoint queues; journal formats stay those of `ncp-capacity`. The
negotiated capacities (`SYS_NEGOTIATE`) report the smaller sizes. See the
[CC26x2 guide](../platform-guides/cc26x2.md).

The streamed Trust Center journal (`trust_center_stream`) writes every chunk
prefix first and the commit marker of the last chunk last; a snapshot is
current only when all chunks are contiguous, agree on generation/count/
length, pass their chunk CRCs and the whole-snapshot CRC, are committed and
decode. Torn stores, bit errors, missing chunks and generation wraparound
fall back to (or keep) the previous complete snapshot (host fault-injection
tests). A single-slot record of the previous NCP layout is read and
migrated on the next store.

Measured on the ESP32-H2 USJ image: `.bss` 128 120 → 192 216 B, `.data`
6 308 B, so 56 160 B of the 258 000 B region remain for the stack (56 096 B
above esp-hal's stack-guard word).

The first `ncp-capacity` image did not fit: the Trust Center runtime cloned
its full persisted state (~23 KiB at 256 devices) for every mutation and the
composition built the coordinator application (and the NCP) on the stack
before moving them into statics (`main`'s frame 77 824 B, Trust Center poll
frames up to 116 KiB, a 650 KiB static worst case). Now:

- `TrustCenterRuntime` mutates its live state **in place** and commits it;
  a failed store re-synchronises the live state from the journal in place
  (`TrustCenterDeviceStore::load_into`), or closes the runtime (not
  initialized) until it is re-initialized when that reload fails. RAM never
  runs ahead of flash. The journals decode straight into caller storage and
  scan by framing/CRC without materializing candidate states.
- The app (`TrustCenterCoordinatorApp::new_with_aps_tables_into`), its Trust
  Center runtime and table, and the NCP (`Ncp::new_into`) are constructed in
  their static storage; `TcPort` borrows the app. The composition root runs
  each construction step in its own frame.

`tools/esp32-ncp-stack-gate.py` (CI job `build-esp32-ncp`) bounds the static
worst case: the boot composition (device assembly, 34 112 B) plus the log
sink and every interrupt handler nested once leaves 20.6 KiB on the H2 USJ
image, 17.8 KiB on the Thread BR image (both ≥ the 16 KiB gate) and
205 KiB on the C6. Trust Center chains are ≤ 16 KiB (step) and ≤ 9.5 KiB
(runtime/journal). This is a direct-call bound, not a runtime measurement (the
nRF52840 NCP's measured stack paint is in the nRF guide). The same gate checks
the CC2652P7 image (`tools/cc26x2-ncp-stack-gate.args`, Cortex-M layout,
with `dyn Future` polls resolved from vtables) and the nRF52840 images
(`tools/nrf52840-ncp-stack-gate.args`); see the CC26x2 and nRF platform
guides for their bounds.

## 9. Backup, restore and Open Coordinator Backup

### 9.1 Compatibility target

ZRHP hosts must import and export the **Open ZigBee Coordinator Backup**
format [OCB]: JSON with `metadata.format = "zigpy/open-coordinator-backup"`
and `metadata.version = 1`. zigpy/ZHA and zigbee-herdsman/Z2M use it.

Encoding rules from the specification, followed exactly:

- Byte sequences are hex strings, case-insensitive.
- IEEE, PAN ID, EPID and NWK addresses are **big-endian** hex (reversed
  from on-air order).
- Keys are hex in key-byte order (not reversed). This matches zigpy's
  `key.serialize().hex()`.
- `channel_mask` is a list of channel numbers.
- `devices[].is_child` is optional and defaults to **true**.
- `nwk_address` may be `null`.

Real files deviate from the specification in ways an importer must tolerate:

| Source | Quirk | Handling |
|---|---|---|
| Z2M (herdsman `toUnifiedBackup`) | `pan_id` and `nwk_address` written with `toString(16)`, i.e. without leading zeros (`"a62"`, `"abc"`) | Left-pad to 4 hex digits (zigpy does `zfill(4)` for NWK only; ZRHP hosts pad both) |
| Z2M | `metadata.internal.date` instead of `creation_time`; `znpVersion` / `ezspVersion` in `internal` | Accept either date key; pass the version keys through |
| Z2M | **No** `internal.network`: no TCLK, TCLK counter or TC address | Default `ZigBeeAlliance09`; the APS counter is unknown, so the host uses `aps_margin = 2²⁰` (9.4) |
| Z2M | `stack_specific` carries only `zstack.tclk_seed` or `ezsp.hashed_tclk`; other stacks' sections are dropped on re-export | A ZRHP-aware herdsman must preserve `stack_specific.zigbee_rs` (12.3) |
| Z2M ember adapter | Needs `metadata.internal.ezspVersion` for EZSP-origin backups (bellows comment) | Pass through unknown `internal` keys unchanged on re-export |
| zigpy | TCLK only in `metadata.internal.network.tc_link_key {key, frame_counter}` and `tc_address` | Read there; default `ZigBeeAlliance09`, counter 0, TC address = coordinator IEEE |
| zigpy | `internal.link_key_seqs`, `internal.tx_power`, `internal.route_table` | Map as below |
| zigpy | Imports `internal.network.nwk_manager` **without** byte reversal but exports it reversed | Always emit `"0000"` for a coordinator-managed network; when importing a non-zero value, warn and treat it as big-endian |
| bellows | `stack_specific.ezsp.hashed_tclk`; `tc_link_key` reported as `ZigBeeAlliance09` when hashed mode is active | Keep `hashed_tclk` (9.6) |
| zigpy-znp | `stack_specific.zstack.tclk_seed`; per-device keys already expanded into `devices[].link_key` on load | Keep the explicit keys; pass the seed through for re-export |
| zigpy-deconz | Old firmware cannot read the NWK counter, so 2³⁰ is reported | Accept it; the restore starts above it |
| zigpy-zboss | `stack_specific.zboss.*` TC policy settings | Pass through; apply the equivalent `SEC_SET_TC_POLICY` only when unambiguous |

### 9.2 Field mapping (hybrid split)

| OCB field | Record.field (9.3) | Authoritative | Export source | Import action | Runtime |
|---|---|---|---|---|---|
| `coordinator_ieee` | `NODE.ieee` | NCP identity item | Active IEEE (factory or override) | Override if it differs and `allow_ieee_change` is set (`IEEE_REWRITABLE`); otherwise `SECURITY_ERROR` | P (PIB settable) + N (persisted override) |
| `metadata.internal.node.nwk` / `.type` | `NODE.nwk` / `.logical_type` | NCP | `0x0000` / coordinator | Must be `0000` / coordinator, else `INVALID_PARAMETER` | E |
| `pan_id`, `extended_pan_id`, `channel`, `channel_mask`, `nwk_update_id` | `NETWORK.*` | NCP NIB | NIB | Written in the restore transaction | P |
| `security_level` | `NETWORK.security_level` | NCP | 5 | Only 5 accepted | E |
| `internal.network.nwk_manager` | `NETWORK.nwk_manager` | NCP | NIB | Written | P |
| `internal.tx_power` | `NETWORK.tx_power` | NCP | PIB | Applied, clamped to the product limit | E |
| `network_key.key`, `.sequence_number` | `NETWORK_KEY.key`, `.seq` | NCP `SecurityStateJournal` | Active key | Written | P |
| `network_key.frame_counter` | `NETWORK_KEY.tx_counter` | NCP reservation | **Durable limit** (≥ every value used) | start = max(value, floors) + `nwk_margin`; reserve | P + N |
| `internal.network.tc_link_key.key`, `tc_address` | `TC_LINK_KEY.key`, `.tc_ieee` | NCP | Global TCLK | Written | P |
| `internal.network.tc_link_key.frame_counter` | `TC_LINK_KEY.tx_counter` | NCP global APS counter | **Durable APS limit** | Contributes to the APS start (below) | N |
| `devices[].ieee_address`, `nwk_address` | `DEVICE.ieee`, `.nwk` | Host device DB | Host DB merged with NCP caches | Host DB + NCP address-map cache | N |
| `devices[].is_child` | `DEVICE.flags.is_child` | NCP child table | Child table | NCP child table (`CHILD_DEMOTED` if full) | E (`ChildTableJournal`) + N |
| `devices[].link_key.key` | `DEVICE.link.key` | Host link-key store | Host store merged with NCP cache (newer `rev` wins) | Host store; NCP cache as space permits (`HOST_BACKED` note) | N |
| `devices[].link_key.tx_counter` | `DEVICE.link.tx` | NCP global APS counter | Durable APS limit (same for all keys) | APS start = max(all tx, TCLK tx, floors) + `aps_margin` | N |
| `devices[].link_key.rx_counter` | `DEVICE.link.rx_floor` | Host store / NCP cache | Floor | Stored as the incoming floor (no margin) | P |
| `internal.link_key_seqs[ieee]` | `DEVICE.link.key_seq` | Host | Stored | Stored | N |
| `internal.route_table` | — | NCP (RAM) | Optional from `DIAG_GET_ROUTES` | **Ignored**: routes are rediscovered (MTORR at start) | — |
| `stack_specific.ezsp.hashed_tclk` | `EZSP_HASHED_TCLK` | NCP | Stored value (export with keys) | Stored; devices without an explicit key get derived keys (7.5, decision 8) | E |
| `stack_specific.zstack.*`, `.zboss.*`, other unknown keys | — | Host (pass-through) | Re-emitted unchanged | Not sent to the NCP | — |
| `stack_specific.zigbee_rs.*` | `RS_PARAMS`, `GP_PROXY`, `GP_SINK` | NCP | See below | Limits become floors; GP Proxy and Sink entries restored (no GP Pairing sent) | N |
| `stack_specific.zigbee_rs.aps_group_table` | `APS_GROUP` | NCP APS group table | Export flags bit3 (capability bit 24) | Restored on the new network (9.4); a source without it restores no coordinator groups and the host replays them with `NWK_GROUP_MEMBERSHIP` | E |
| `metadata.*` (except the above) | — | Host | Host | Host | — |

The `stack_specific.zigbee_rs` object, written by ZRHP hosts:

```json
"zigbee_rs": {
  "version": 1,
  "frame_counter_stride": 1024,
  "table_epoch": 7,
  "nwk_frame_counter_limit": 2011024,
  "aps_frame_counter_limit": 14024,
  "host_backed_tables": true,
  "gp_proxy_table": ["<hex R_GP_PROXY value>", "..."],
  "gp_sink_table": ["<hex R_GP_SINK value>", "..."],
  "aps_group_table": ["<hex R_APS_GROUP value>", "..."]
}
```

Hosts may add `metadata.internal.zigbee_rs = {fw, chip, build_id}` for
diagnostics. Importers must not depend on it.

### 9.3 Records (shared by BACKUP and TABLES)

Each record is a TLV: `u8 type, u16 len, value[len]`.

| Type | Name | Value layout | Size |
|---:|---|---|---:|
| `0x01` | `NODE` | `[8] ieee, u16 nwk, u8 logical_type (0 coordinator), u8 flags (bit0 IEEE is/should be an override)` | 12 |
| `0x02` | `NETWORK` | `u16 pan_id, [8] ext_pan_id, u8 channel, u32 channel_mask (bit n = channel n), u8 nwk_update_id, u16 nwk_manager, u8 security_level, i8 tx_power (0x7F unknown)` | 20 |
| `0x03` | `NETWORK_KEY` | `[16] key, u8 seq, u32 tx_counter, u8 flags (bit0 active)` | 22 |
| `0x04` | `TC_LINK_KEY` | `[16] key, [8] tc_ieee, u32 tx_counter, u8 flags (bit0 EZSP hashed mode active)` | 29 |
| `0x05` | `DEVICE` | `[8] ieee, u16 nwk (FFFF unknown), u8 flags`, then optional child info, then optional link block (below) | 11..38 |
| `0x06` | `EZSP_HASHED_TCLK` | `[16] seed` | 16 |
| `0x07` | reserved | (Z-Stack seed: host pass-through only) | — |
| `0x08` | `SOURCE_ROUTE` | `u16 dst, u8 n, n×u16 relays` (path order from the coordinator) | 3+2n |
| `0x09` | `GP_PROXY` | `u8 format_version, entry[]` (zigbee-rs `gp_store` entry encoding) | var |
| `0x0A` | `RS_PARAMS` | `u32 fc_stride, u32 table_epoch, u32 nwk_fc_limit, u32 aps_fc_limit, u8 flags (bit0 host-backed tables)` | 17 |
| `0x0B` | `GP_SINK` | `gpd_id` (`u8 app_id`; then `u32 src_id`, or `[8] ieee, u8 endpoint`), `u8 device_id, u8 communication_mode, u16 group (FFFF none), u16 assigned_alias (FFFF derived), u8 flags (bit0 MAC seq capable, bit1 rx-on capable, bit2 fixed location, bit3 key present), u8 security_level, u8 key_type, [16] key (if bit3), u32 frame_counter, u8 groupcast_radius` | 19..40 |
| `0x0C` | `GP_TRANSLATION` | `gpd_id`, then a translation (7.11): `u8 gpd_command, u8 endpoint, u16 profile, u16 cluster, u8 zcl_command, u8 payload_len, payload[]` | 14.. |
| `0x0D` | `APS_GROUP` | `u16 group, u8 n, n×u8 endpoint`: one group of the coordinator's APS group table and its member endpoints (table `0x0D`, 8.5; export flags bit3) | 3+n |
| `0xFF` | `END` | `u32 record_count, u32 crc32c` over the concatenated TLV bytes of all preceding records in the stream | 8 |

`DEVICE.flags`:

| Bit | Meaning |
|---|---|
| 0 | `is_child` |
| 1 | Link block present |
| 2 | Child info present |
| 3 | `nwk` valid |

Child info: `u8 capability, u8 timeout_exp`.

- OCB has no capability field. The host fills it from its device DB (zigpy
  node descriptor). Otherwise it uses `0x80` (allocate address, rx-off) and
  timeout index 8 (256 min). The NCP corrects both on the child's next
  poll or rejoin.
- `timeout_exp` is the R22 End Device Timeout enumeration (0..=14). On
  import, an undefined value (above 14, e.g. `0xFF` for "unknown") is the
  R22 default 8 (256 min), never the longest window (14, about 11 days).

Link block: `[16] key, u8 key_seq, u8 attrs (0 provisional, 1 unverified,
2 verified), u8 origin (0 global, 1 install code, 2 TC generated, 3
imported/host, 4 EZSP-hashed derived), u32 tx_counter, u32 rx_floor`.

- **The global key.** Since NCP 0.1.5 a device admitted on the default
  global key (a legacy device that never exchanged a link key, 7.5) is
  exported with a link block: the global key, origin 0, attributes 0.
  Before, such a device was listed without a link block.
- **Import.** A link block whose key is the global TCLK registers the
  device on the global key (origin 0, provisional), whatever origin and
  attributes it carries, since hosts may relabel imported keys. Origin 0
  with any other key is invalid (the record's key is not installed). A
  `DEVICE` without a link block is registered with an unknown key (7.5).

`tx_counter` is **informational**, because outgoing APS counters are global
(8.4):

- On export and in `TBL_*` the NCP writes the global durable APS limit.
- On import it only contributes to the global start, through the `max` in
  9.4.

The field keeps OCB's per-device `tx_counter` round-trippable.

`APS_GROUP` carries up to 255 endpoints; an NCP table holds fewer
(zigbee-rs: `group_table` = 16 groups of at most 8 endpoints). A record
lists `group` once; a restore merges records of the same group.

Unknown record types are skipped on import, reported as an `IGNORED` note,
and preserved by hosts. Within a major version, records may grow by
appending fields.

### 9.4 Restore (import) commands

| ID | Name | Request payload | Response after `status` |
|---|---|---|---|
| `0x0611` | `BKP_RESTORE_BEGIN` | `u8 flags (bit0 allow IEEE change, bit1 start network after commit), u32 nwk_margin, u32 aps_margin, u32 expected_records` | `u16 txn, u16 max_records_per_put` (`IN_PROGRESS` if a restore is active) |
| `0x0612` | `BKP_RESTORE_PUT` | `u16 txn, records…` (the last PUT ends with `END`) | `u16 accepted, u8 n_notes, n×{u16 index, u8 note}` |
| `0x0613` | `BKP_RESTORE_COMMIT` | `u16 txn` | `u32 nwk_fc_start, u32 aps_fc_start, u16 link_keys_on_ncp, u16 link_keys_host_backed, u16 children` |
| `0x0614` | `BKP_RESTORE_ABORT` | `u16 txn` | — |

Notes: 1 `HOST_BACKED` (key not staged, more than `max_restore_link_keys`,
which is the whole table, 6.6: the host holds it, and
writes it with `TBL_PUSH` after the commit where the NCP pages no tables,
8.5),
2 `CHILD_DEMOTED` (child table full; kept as a non-child), 3 `IGNORED`
(unknown record, or a record this NCP cannot hold, rule 8),
4 `FLOOR_RAISED`.

`COMMIT` answers `STORAGE_ERROR` when the staged link keys could not be
stored, or a key of the hashed root could not be derived. There is no network
then: the host restores again. An NCP up to 0.1.13 answers `SUCCESS` and
counts those keys in `link_keys_host_backed` without a note.

`COMMIT` answers `INVALID_PARAMETER` when a frame counter would start less
than 2²⁰ below its end. Nothing has changed then, and a running network goes
on.

`COMMIT` answers `BUSY` between `NWK_CHANGE_CHANNEL` and
`EVT_CHANNEL_CHANGED`. The restore stays staged; the host commits it again
after the event. `NWK_LEAVE_RESET` cancels a pending channel change, without
the event.

An export ends with the network it was begun on, at a `COMMIT` or a
`NWK_LEAVE_RESET`: `BKP_EXPORT_READ` answers `NOT_FOUND` then. It also ends
when a device joined or left or a link key changed since `BKP_EXPORT_BEGIN`:
the next `BKP_EXPORT_READ` answers `CONFLICT`, because the records are read by
position and one could be left out. The host begins again. Frame counters,
addresses and signal levels do not end an export.

Rules:

1. `BEGIN` opens a staging area; it is accepted with the network up,
   formed but down, or absent. The previous network stays in NV, and a
   running one keeps serving, until `COMMIT`. `COMMIT`, once `END` and the
   records are checked, stops and wipes a running network like
   `NWK_LEAVE_RESET` without bit2, so without a NWK Leave on air (its
   outgoing counters are retained, so a restore of the same keys starts
   above them) and then installs the restored one.
   `ABORT`, a session reset or a reboot discards the staging area and
   leaves the previous state untouched. Restore requires capability
   bit 15. (Z3: staging is RAM-only, so stopping the radio at `BEGIN` only
   lengthened the outage and needed a restart path for `ABORT`.)
2. Records are validated as they arrive. Violations fail the PUT with
   `INVALID_PARAMETER` and abort the transaction: security level ≠ 5, node
   NWK ≠ `0x0000`, a channel outside 11–26, an all-zero network key, a PAN
   ID of `0x0000` or `0xFFFF`, or an EPID of all-zero or all-ones.
3. **Before `COMMIT`**, the host must have durably stored every `DEVICE`
   record in its own tables. The host is authoritative for host-backed keys.
4. `COMMIT` checks the `END` record (count and CRC-32C) and then applies the
   counter rules:
   - `nwk_fc_start = max(NETWORK_KEY.tx_counter, RS_PARAMS.nwk_fc_limit) +
     nwk_margin`;
   - `aps_fc_start = max(TC_LINK_KEY.tx_counter, max(DEVICE.link.tx),
     RS_PARAMS.aps_fc_limit) + aps_margin`;
   - both reservations are committed before the response.
5. `COMMIT` is **atomic and power-cut safe**: it ends the old network and
   clears the children, groups and Green Power devices, whatever an earlier
   attempt has left. Then it writes the Trust Center's table with the keys and
   the APS counter, the children, and the network's own record last. After a
   power cut or a failure before that record there is no network, after it the
   complete one; only the groups (rule 8) are written later. An NCP without a
   network never forms one by itself. An NCP up to 0.1.13 writes the network
   first: a power cut can leave it without its devices' keys and APS counter,
   so the host repeats an interrupted restore. `COMMIT` increments
   `table_epoch`, emits
   `EVT_TBL_EPOCH_CHANGED`, writes the IEEE override if allowed, and either
   starts the network (bit1) or leaves it for `NWK_INIT`.
   **No counter goes back** when the NCP restores a backup of a network it
   has run on since. Outgoing: both starts are at least what the NCP has used,
   also after `NWK_LEAVE_RESET`, a power cut or several attempts. Incoming: a
   device that is staged with the key it had keeps the higher `rx_floor`, but
   not after `NWK_LEAVE_RESET`, which erases the keys. That also holds after
   restores or formations in between that failed. An NCP that has not run the network knows
   only the backup's counters: a frame received since the backup was made is
   taken once more, until the device's next APS-secured frame. NCPs up to
   0.1.13 drop every `rx_floor` at a restore.
6. Margins:
   - The zigpy library passes `nwk_margin = 0`, because zigpy's
     `restore_backup()` already adds 10 000 to the network-key counter, and
     `aps_margin = 10 000`, because zigpy adds nothing to APS counters.
   - **Go hub (decision 13):** the adapter must pass 10 000 / 10 000, and
     the hub's `FrameCounterRestoreMargin` must change from 2 500 to
     10 000. This is a required change in `~/go_zboss-ncp`, to be made in
     that repository.
   - **Unknown TCLK counter.** If the backup has no TCLK frame counter (Z2M
     backups, 9.1), every host passes `aps_margin = 2²⁰` (1 048 576). Its
     APS counter is unknown, and a megaframe margin costs nothing in a
     32-bit space (`ocb_z2m_import.json`).
   - A backup produced by a zigbee-rs NCP already carries durable limits,
     so its margins only need to cover "the old NCP kept running after the
     backup". Hosts must still not restore while it runs (8.4).
7. **IEEE.** If `NODE.ieee` differs from the active IEEE and bit0 is set, the
   NCP stores an override. On ESP32 the factory IEEE comes from the eFuse
   MAC, and the override is a persisted identity item applied to
   `MacExtendedAddress` at boot. It can be repeated or reverted
   (`SYS_SET_IEEE FF…`), so `IEEE_REWRITABLE` is advertised. A product
   without a writable identity item reports `SECURITY_ERROR` unless bit0 is
   clear and the IEEEs match. Hosts then follow zigpy's
   `can_write_network_settings` rules (`DestructiveWriteNetworkSettings`).
8. **Coordinator groups.** `APS_GROUP` records are validated like
   `NWK_GROUP_MEMBERSHIP`: a `group` above `0xFFF7`, `n` = 0 or an
   endpoint other than 1..=240 or 242 violates rule 2. Records of one group
   merge (duplicate endpoints count once). A record the table cannot hold,
   because it would add a group beyond `group_table` or leave a group with
   more endpoints than the NCP holds per group (8), is not applied at all
   and gets `IGNORED`; so does every `APS_GROUP` on an NCP without
   capability bit 24. `COMMIT` installs the staged groups once the restored
   network runs, replacing the coordinator's group table (the previous one
   went with the previous network), and they are persisted with the APS
   tables before the answer. When only that fails, `COMMIT` answers
   `STORAGE_ERROR` with the network up (`NWK_GET_INFO`) and
   `EVT_TBL_EPOCH_CHANGED`: the network is restored, and the NCP goes on trying
   to store its groups. `BKP_RESTORE_COMMIT` has no group
   count: a host checks the result with `TBL_READ` of table `0x0D`.
9. **Restored children age like joined ones.** A `DEVICE` with a child
   block is installed as an authenticated child of the NCP at its short
   address, with its End Device Timeout (an undefined one becomes the
   default 8, see 9.3). It has not been heard yet: its window starts when
   the restored network starts, and `DIAG_GET_CHILDREN.last_poll_ms` is
   `0xFFFFFFFF` until it is heard. A MAC Data Poll, an End Device Timeout
   Request or a NWK-secured frame from it restarts the window. A child that
   never keeps alive within the window is aged out like any other:
   `EVT_DEVICE_LEFT` reason 4, removed from the durable child table, and no
   longer exported as a child (its Trust Center record stays). The same
   applies after an NCP reboot: children are reloaded from the child
   journal at `NWK_INIT` and their windows start there (the countdown
   itself is not persisted).

   The window restarts at every restore and every reboot. A child that has
   left is therefore only dropped after one full window of NCP uptime
   without a restore. A device whose `DEVICE` record has no child block, or
   whose block was `CHILD_DEMOTED`, but which still polls the NCP is asked to
   rejoin (NCP after 0.1.12; `coordinator-router.md`, "Devices that poll but
   are no children"): `EVT_DEVICE_JOINED` with join type 1 follows. A host
   that restores (or reboots the NCP) more often
   than a child's timeout re-creates it each time: before a restore it
   should drop the child block of a device it has not heard from for longer
   than that device's timeout (8 → 256 min).

`EVT_NCP_READY`, `NWK_GET_INFO` and the export always report the IEEE the
radio actually uses.

### 9.5 Export commands

| ID | Name | Request payload | Response after `status` |
|---|---|---|---|
| `0x0601` | `BKP_EXPORT_BEGIN` | `u8 flags (bit0 keys, bit1 devices, bit2 GP tables, bit3 APS group table)` | `u16 txn, u32 record_count` |
| `0x0602` | `BKP_EXPORT_READ` | `u16 txn, u16 max_bytes` | `u8 more, records…` (the stream ends with `END`) |
| `0x0603` | `BKP_EXPORT_END` | `u16 txn` | — |

- `BEGIN` needs the network up (`network_state` 2); otherwise
  `INVALID_STATE`, and a host that finds the NCP formed but down sends
  `NWK_INIT` first (Z2). The export reports durable counter limits and the
  live tables, which exist only once the stack has resumed and reserved
  its counters; an export read from NV before that could under-report a
  counter.
- The NCP keeps **one** export transaction. A second `BEGIN` replaces the
  first, whose `READ` and `END` then answer `NOT_FOUND`; hosts serialize
  exports (Z12). A session reset ends it too.
- The snapshot is consistent. It is taken under the stack lock in one cycle
  and then streamed from a RAM or flash copy.
- Counters are exported as **durable limits**. The NWK value equals the last
  `EVT_FC_CHECKPOINT`, so a backup never under-reports a counter.
- `DEVICE` records cover children and cached entries. A record carries a
  child block only for a child the NCP still vouches for (the same rule as
  the durable child table): an authenticated child (not a provisional
  joiner that has not proved the network key) whose End Device Timeout has
  not elapsed. This is checked at export time, so a child past its timeout
  is exported without a child block (or not at all without a Trust Center
  record) even if the stack's aging pass has not run yet. `TBL_READ` and
  `TBL_STATS.pinned` apply the same rule. `DIAG_GET_CHILDREN` stays the raw
  neighbour-table view.
- The host merges `DEVICE` records with its own store. Export records
  carry no `rev` (Z4): `rev` belongs to `TBL_*` entries (8.5) of an NCP
  that pages its tables to the host. A standalone NCP (no paging, `TBL_READ` entries with `rev` 0) is
  authoritative for what it exports, so the presence rule applies: a record
  with a link block replaces the host's key for that device; a record
  without one keeps the host's key (keys not exported, or held only by the
  host). Every link-key `tx_counter` is then set to the exported APS limit.
- Bit3 adds one `APS_GROUP` per group of the coordinator's APS group
  table, after the `DEVICE` records (capability bit 24; an NCP without it
  ignores the bit). It is a flag so that hosts which do not store the
  records yet keep their record counts.
- Without bit0 (or when export is locked), keys are omitted and the host
  produces an **incomplete** backup. zigpy's `is_complete()` then rejects
  it. The UI must say so instead of storing an unusable backup.

### 9.6 Migration

#### EZSP (Home Assistant Connect ZBT-1) → zigbee-rs ESP32-H2

1. Flash the zigbee-rs NCP firmware on the ESP32-H2. Check
   `SYS_NEGOTIATE`: `BACKUP_RESTORE`, `KEY_EXPORT` and `IEEE_REWRITABLE`
   must be present. `EZSP_HASHED_TCLK` (bit 14) says the NCP keeps the
   hashed-TCLK root and derives the device keys from it (7.5).
2. In ZHA, start *Migrate radio → keep network*. bellows creates a fresh
   backup with `load_network_info(load_devices=True)`. This includes the
   NWK counter, the TCLK, the key table, the child table and the address
   table, and `stack_specific.ezsp.hashed_tclk` when hashed mode is active.
   bellows enables hashed mode on EZSP > v4.
3. **Unplug the ZBT-1.** Two coordinators on the same PAN with the same key
   break frame-counter safety and cause address conflicts.
4. Select the zigbee-rs radio. The zigpy library runs the link handshake,
   `SYS_NEGOTIATE`, then `write_network_info` → `BKP_RESTORE_BEGIN{allow
   IEEE, nwk_margin 0, aps_margin 10000}` → PUT(s) → `COMMIT` → `NWK_INIT`.
5. zigpy calls `load_network_info` and checks the backup compatibility
   (`NetworkBackup.is_compatible_with`). This requires the same coordinator
   IEEE, which is why the IEEE override is needed.
6. Afterwards:
   - All devices keep talking, because the network key and PAN are
     unchanged and counters only moved forward.
   - Restored children are served from the NCP child table. Children beyond
     `max_children` fall back to rejoin; the secured rejoin uses the same
     key.
   - Routes are rebuilt by MTORR and route records within minutes.
7. **Hashed TCLK** (decision 8).
   - **Why it matters.** With hashed mode, devices that completed a TCLK
     update hold a key derived from `hashed_tclk` and their EUI64.
     EmberZNet does not list that key in the key table [Silabs-HLK].
   - **What v1 does.** The zigbee-rs NCP derives these keys on demand
     (7.5), so the devices keep APS-level security with the TC: network-key
     rotation, TCLK verification and APS-encrypted commands keep working.
   - **Other radios.** From their source, zigpy-znp, zigpy-deconz and
     zigpy-zboss ignore `stack_specific.ezsp`, so migrations to those radios
     lose these keys.
   - **Verification.** The derivation follows the GSDK source (7.5); gate
     H5 (14.6) confirms it against a key read from real hardware.
8. **Green Power.** zigpy's GP devices from the EZSP era are imported into
   the NCP Sink Table with `GP_SINK_TABLE_PUT` (7.11, step 7). No GP
   Pairing is sent, and the proxies keep their group-0x0B84 pairings.

#### zigbee-rs → EZSP (ZBT-1)

1. Take a backup through the zigpy library: `BKP_EXPORT` plus host merge.
   - `network_key.frame_counter` and every `tx_counter` are durable limits.
   - `stack_specific.ezsp.hashed_tclk` is kept if it came from EZSP, so
     derived keys stay valid.
2. Unplug the ESP32-H2 and plug in the ZBT-1. bellows' `write_network_info`:
   - writes the NWK counter (zigpy adds 10 000) and the APS counter;
   - imports `key_table` and the child table;
   - forms the network.
3. **IEEE.** If the network originally came from this ZBT-1, its EUI64 already
   matches. Otherwise bellows can only change the EUI64 if the firmware
   supports a custom EUI64, or by a one-time token burn behind an explicit
   opt-in.
4. **Capacity caveats.** The EZSP key-table and child-table sizes limit what
   can be imported. Devices beyond those limits keep working on NWK
   security, but lose their unique TCLK until they rejoin.

#### Other sources

| Source | Notes |
|---|---|
| ZNP (zigpy-znp) | Keys are already explicit in `devices[].link_key`; `tclk_seed` is passed through. For the reverse migration, zigpy-znp recomputes an optimal seed from the key table. |
| deCONZ | Older firmware reports a NWK counter of 2³⁰; restore starts above it, leaving about 3·2³⁰ counters. Link keys are usually absent. |
| ZBOSS (zigpy-zboss) | Key table and NIB counter are supported. TC policies in `stack_specific.zboss` are host pass-through. |
| Z2M / zigbee-herdsman | Same OCB file (`coordinator_backup.json`), with the Z2M quirks of 9.1. A zigbee-herdsman ZRHP adapter is in scope (12.3). Import from a Z2M backup uses the unknown-TCLK-counter margin. Export through herdsman loses `stack_specific.zigbee_rs` unless herdsman's backup utilities are extended (12.3). |
| ZRHP embedded hub | Stores the same binary records. It can export OCB JSON through a streaming writer, or hand the records to a desktop tool that converts them with the same rules (`ocb_roundtrip.json`). |

### 9.7 Round-trip vector

`ocb_roundtrip.json` restores a synthetic EZSP-origin backup into a model
NCP with `nwk_margin = aps_margin = 10 000`. The network has 4 devices: a
router with a key, two children (one without `is_child` and with Z2M-style
`"abc"`), and a key-only device. The vector then exports it again.

| Value | Input | After restore (start / durable limit) | Output OCB |
|---|---:|---:|---:|
| NWK frame counter | 2 000 000 | 2 010 000 / 2 011 024 | 2 011 024 |
| APS counter (TCLK 3 000, keys 0 and 12) | max = 3 000 | 13 000 / 14 024 | 14 024 for the TCLK and every key |

Restore records (TLV hex):

```text
NODE             01 0c00 3c2b1afeffb1b3f4 0000 00 01
NETWORK          02 1400 2a4c 1807f6e5d4c3b2a1 14 00801002 02 0000 05 08
NETWORK_KEY      03 1600 8b5d1f3c6a7e9d2b4f0a1c3e5d7f9b2a 01 80841e00 01
TC_LINK_KEY      04 1d00 5a6967426565416c6c69616e63653039 3c2b1afeffb1b3f4 b80b0000 01
EZSP_HASHED_TCLK 06 1000 0f1e2d3c4b5a69788796a5b4c3d2e1f0
DEVICE           05 0d00 3b2a1f0e006f0d00 bc0a 0d 80 08
DEVICE           05 0d00 e7d6c504008d1500 3e8f 0d 80 08
DEVICE           05 2600 c3b2a10201881700 2b1a 0a 11223344556677881122334455667788 00 02 03 00000000 39000000
DEVICE           05 2600 0c0b0afeff142e84 ffff 02 a0a1a2a3a4a5a6a7a8a9aaabacadaeaf 00 02 03 0c000000 03000000
END              ff 0800 09000000 e4c2ac7a
```

The generator asserts four properties:

1. Converting the output OCB back to records yields byte-identical `DEVICE`
   records.
2. Restoring the output with zero margins starts exactly at the exported
   limits.
3. The `END` CRC matches.
4. The install-code key derivation matches the zigbee-crypto vector.

`ocb_z2m_import.json` covers a Z2M-style backup:

- `pan_id` `"a62"` and NWK `"abc"`, which the host pads;
- `internal.date` and `ezspVersion`;
- no TCLK counter, so the host uses `aps_margin = 2²⁰`;
- NWK counter 77 000 + 10 000 → start 87 000;
- APS start = max(0, 5) + 1 048 576 = 1 048 581.

---

## 10. Performance model

### 10.1 Message and frame sizes

| Item | Bytes |
|---|---:|
| Typical inbound ZCL attribute report (ASDU 10 B) as `EVT_APS_DATA_INDICATION` incl. 7 B message header | 49 |
| Same, alone in one frame, on the wire (8 hdr + 4 CRC + COBS 1 + delimiter 1) | 63 |
| 13 such messages batched in one frame (637 B payload) on the wire | 653 → 50.2 per message |
| Typical outbound `APS_DATA_REQUEST` (NWK mode, 8 B ZCL read) incl. header | 32 (46 on the wire alone) |
| `ACK`/`NAK` without credits on the wire | 20 |

### 10.2 Link capacity (one direction, messages/s)

UART (10 bits/byte):

| Link | Bytes/s | Indications/s unbatched | Indications/s batched |
|---|---:|---:|---:|
| 460 800 baud (Thread BR fallback) | 46 080 | 731 | 917 |
| 921 600 baud | 92 160 | 1 463 | 1 835 |
| 2 000 000 baud | 200 000 | 3 175 | 3 982 |
| 3 000 000 baud | 300 000 | 4 762 | 5 972 |

USB-Serial-JTAG (no measurement on H2 or C6 yet; three planning tiers):

| Tier | Bytes/s | Indications/s unbatched | Indications/s batched |
|---|---:|---:|---:|
| Worst case (one 64 B packet per 1 ms frame) | 64 000 | ≈ 1 016 | 1 274 |
| Planning | 300 000 | 4 762 | 5 972 |
| Optimistic (≈ 1 MB/s seen on C3/S3 USJ with ≥ 10 B writes [asukiaaa]) | 1 000 000 | 15 873 | 19 908 |

The full-duplex reverse direction carries the ACKs. With the delayed ACK,
there is at most one 20-byte ACK per `ack_delay`, which is ≤ 20 KB/s. That
is 7 % of the reverse capacity at 3 Mbaud and up to 22 % at 921 600 baud with
unbatched small frames. ACKs compete only with host → NCP traffic, which is
light for a coordinator, and they never reduce the forward capacity. A host
that sends heavily can raise `ack_delay` to 2–5 ms.

### 10.3 The radio is the bottleneck

A typical NWK+APS-secured unicast is a 55-byte MPDU, or 61 bytes with the PHY
header. One transmission takes about 4.4 ms of airtime:

| Component | Time |
|---|---:|
| Frame on air | 1.95 ms |
| Turnaround | 0.19 ms |
| MAC ACK | 0.35 ms |
| LIFS | 0.64 ms |
| Average initial CSMA backoff + CCA | 1.25 ms |

That gives at most about **228 frames/s per channel**, from a single
transmitter, with no retries and no relaying. Multi-hop relaying and
broadcasts (three transmissions each) cut this substantially.

A 1000-device network therefore produces the following load:

| Load | Reports/s | Air utilisation near the coordinator | Link utilisation at 460 800 (BR fallback) | at 921 600 (63 B frames) | at USJ worst case |
|---|---:|---:|---:|---:|---:|
| 1 report / 5 min / device | 3.3 | 1.5 % | 0.5 % | 0.2 % | 0.3 % |
| 1 report / 60 s / device | 16.7 | 7.3 % | 2.3 % | 1.1 % | 1.6 % |
| 1 report / 10 s / device | 100 | 44 % (saturating in practice) | 13.7 % | 6.8 % | 9.8 % |
| Air-limit burst | ~228 | 100 % | 31 % | 15.6 % | 22 % |

Even the slowest configuration, 460 800 baud without flow control (the BR
board's fallback), has more than 3 times the serial capacity the radio can produce. ZRHP's speed requirement is therefore about:

- **latency under concurrency**: many requests in flight, no lock-step;
- **burst absorption**: after a power outage, every device rejoins,
  announces and reports at once;
- **bulk transfers** that do not disturb the data plane:
  - backups: 1000 devices with keys ≈ 41 KB, 0.45 s at 921 600;
  - NCP firmware: 1 MiB ≈ 23 s at 460 800, 11.6 s at 921 600, 3.6 s at
    3 Mbaud, up to 17 s at the USJ worst case;
- **table paging** on the critical path of secured traffic (8.6).

### 10.4 Latency budget (host request → NCP → first transmission)

| Step | UART 3 M | UART 921 600 | USJ |
|---|---:|---:|---:|
| Host write syscall + driver | 0.05–0.2 ms | same | same |
| 46 B request on the wire | 0.15 ms | 0.5 ms | ≤ 1 ms (next USB frame) |
| NCP RX ISR + COBS/CRC + dispatch | < 0.1 ms | < 0.1 ms | < 0.1 ms |
| `SUCCESS` (accepted) back at the host | ≈ 0.5 ms | ≈ 1.2 ms | 2–3 ms |
| APS/NWK encode + AES-CCM* (estimate) | 0.2–0.5 ms | same | same |
| CSMA + air + MAC ACK (1 hop) | 2.5–6 ms | same | same |
| `EVT_APS_DATA_CONFIRM` (MAC/NWK delivery, no APS ACK) | ≈ 4–8 ms | ≈ 5–9 ms | ≈ 6–11 ms |
| With an APS ACK across a 2–4 hop mesh | 20–200 ms | same | same |

### 10.5 How the window and batching hide host latency

- Throughput is decoupled from round-trip time as long as `W × MTU ≥ rate ×
  RTT`.
- A Python host with 30 ms scheduling hiccups, receiving 5 000
  indications/s at 3 Mbaud, needs about 150 messages in flight. That is
  12 batched frames, which fits within `W = 16`.
- Batching is automatic. When the transmitter or the host is slow, the
  queues fill and the next frame carries more messages, so overhead per
  message falls as load rises.

Compared with stop-and-wait links (ASH as used by bellows, ZBOSS LL) plus
one command at a time (EZSP, MT SREQ), ZRHP removes the per-command RTT. At
921 600 baud a stop-and-wait exchange costs ≥ 2 frame times + ACK delay +
host wake-up, typically 3–15 ms. That limits such hosts to roughly 70–300
commands/s regardless of baud rate.

---

## 11. First target: ESP32-H2 / ESP32-C6

### 11.1 USB-Serial-JTAG (USJ) facts

Sources: [ESP-TRM], [IDF-USJ], [esptool], [esp-hal].

- **Hardware.** Full-speed, hard-wired CDC-ACM plus JTAG. The bulk IN and
  bulk OUT endpoints use 64-byte packets, each with **one 64-byte buffer**.
  TX is flushed on the 64th byte or by `WR_DONE`, and the buffer cannot be
  refilled until the host has read it.
- **Flow control.** No RTS/CTS. Line coding is ignored, and flow control is
  USB NAK only.
- **DTR/RTS reset logic** (TRM table "USB-Serial-JTAG reset"):

  | RTS | DTR | Action |
  |---|---|---|
  | 0 | 0 | Clear download flag |
  | 0 | 1 | Set download flag |
  | 1 | 0 | **Reset the chip** |
  | 1 | 1 | None |

  `USB_SERIAL_JTAG_USB_UART_CHIP_RST_DIS` disables this logic.
- **Reset and re-enumeration.** A chip reset makes the device disappear from
  the bus and re-enumerate. esptool waits for this.
- **Sleep.** Deep sleep powers USJ down; light sleep makes it unresponsive.
  The NCP never sleeps.
- **esp-hal** (repository pin: `esp-hal = "=1.0.0"`, vendored at
  `vendor/esp-hal/src/usb_serial_jtag.rs`):
  - Blocking `write()` writes bytes and then **spins forever** waiting for
    the host. It also writes before checking `serial_in_ep_data_free`,
    which loses data when the FIFO is already full, for example with ROM
    output left at boot (upstream issue #6587).
  - `write_byte_nb` checks first.
  - Async `write_async` awaits `SERIAL_IN_EMPTY`.
  - There is no host-connected (SOF) detection (upstream issue #6787), and
    no timeout.

### 11.2 Constraints these impose on the NCP

1. **Never block the Zigbee stack on USB.**
   - The NCP's USJ transport is a non-blocking pump that feeds a TX ring
     with `write_byte_nb` and flushes with `flush_tx_nb` (or an
     interrupt-driven equivalent).
   - The pump runs from the main loop or ISR and never from inside stack
     code.
   - A full FIFO simply leaves bytes in the ring. ARQ and credits keep the
     ring bounded (TX window × 656 B).
   - In `UNSYNCED` state with a full ring, `RESET_REQ` announcements are
     discarded and counted (`tx_discarded_no_host`).
2. **Host-absence detection.** The link layer infers host absence: no RX and
   no TX-FIFO progress for `link_timeout_ms` means link down (5.11).
   `DTR_CHG`/`RTS_CHG` interrupts are an additional hint that a host opened
   or closed the port.
3. **Frame end flush.**
   - After the last byte of a burst the NCP issues `WR_DONE` so the host
     receives a short packet.
   - If the total since the last short packet is an exact multiple of 64,
     the NCP appends one extra `0x00`. That is an empty COBS frame, which
     is a no-op. It avoids depending on ZLP behaviour.
4. **Stale bytes at boot.**
   - The NCP drains and discards the TX FIFO state left by the ROM and
     bootloader before the first frame.
   - Production NCP images must disable ROM and bootloader console output
     on USJ, or route it to UART0. This is a product setting.
   - Leftover text is harmless anyway: it contains no valid COBS frame with
     a valid CRC and epoch, and the leading `0x00` resynchronizes.
5. **Logs.**
   - Firmware logs go only to the `LOG` endpoint.
   - `esp-println` on USJ, which the sensor examples use today, must be
     compiled out of NCP images that use USJ as the ZRHP transport.
   - A product build check must fail if both the ZRHP USJ transport and
     `esp-println`'s jtag-serial backend are linked.
   - A UART-transport image (for example on the Thread BR board) may keep a
     USJ debug console, because USJ then carries no ZRHP.
6. **Credits replace RTS/CTS.**
   - Host → NCP: the NCP drains the 64 B OUT buffer from the
     `SERIAL_OUT_RECV_PKT` ISR into an RX ring of at least `rx_window × 656`
     bytes (10.3 KiB for window 16). Because the host respects window and
     credits, the ring cannot overflow. If it ever would, the excess is
     counted as `rx_overflow` and recovered by NAK.
   - USB NAK back-pressure stalls the host's write rather than losing
     bytes.

### 11.3 Host rules for USJ ports

- **Port identity.** Open the port by a stable identity, not by node name.
  Match the Espressif VID/PID, which ZRHP keeps (decision N8). It is
  believed to be `303a:1001`. Also match the USB serial number. Both values
  are **unverified for H2/C6**; gate H1 confirms them. After an
  NCP reset, expect the port to disappear and come back, possibly as a new
  `/dev/ttyACM*` or `/dev/cu.usbmodem*`. Reopen it and redo the handshake.
- **DTR/RTS handling.**
  - Never leave `RTS=1, DTR=0`, because that resets the chip.
  - Never set `RTS=0, DTR=1` except to enter download mode on purpose.
  - Change both lines in one ioctl (`TIOCMSET`) where the OS allows it.
  - The normal states are `(1,1)` and `(0,0)`.
  - Opening a port on Linux or macOS raises both lines together, and
    closing (HUPCL) drops both together. Neither action resets the chip.
    pyserial's separate `dtr`/`rts` setters can pass through a transient
    state, so the zigpy library must set both lines with one ioctl.
  - The Windows behaviour differs (esptool notes) and must be tested.
- **Hard reset** (decision 6).
  - The USJ DTR/RTS reset logic stays **enabled** in production NCP images:
    `USB_SERIAL_JTAG_USB_UART_CHIP_RST_DIS` is not set.
  - A deliberate hard reset of the NCP is `(0,0) → (1,0) for ≥ 10 ms →
    (0,0)`.
  - Host libraries use it as a recovery step when the link stays down past
    the resume budget (12.1).
  - Because any host-side tool that toggles the lines can reset the NCP,
    hosts must follow the DTR/RTS rules above. The NCP reports the resulting
    reset as `reset_reason` 2/7 in `EVT_NCP_READY`.
- **Flow control settings.** Disable `rtscts` and `dsrdtr`. Flow control is
  ZRHP credits and USB NAK.

### 11.4 UART variant (v1, decision 7)

The UART transport ships in v1 next to USJ:

- **ESP32-C6:** UART with RTS/CTS up to 3 Mbaud (5 Mbaud hardware limit),
  behind an external USB-UART bridge or directly to an embedded host.
- **ESP32-H2:** about 3 Mbaud ceiling from the 48 MHz clock; the measured
  maximum is gate H2.
- **Defaults:** **921 600 baud** with RTS/CTS behind a USB-UART bridge (for
  example CP2102N or CH343). The ESP32-H2 devkit's on-board bridge serves
  programming; its DTR/RTS drive EN/BOOT through the auto-program circuit,
  not UART flow control. A flow-controlled UART link therefore uses
  dedicated pins described by the board crate.
- **RX path:** UHCI GDMA, or an IRAM interrupt, into a ring of at least
  `rx_window × 656` bytes. This is required without RTS/CTS (4.1) and
  recommended with it.
- **Product:** selects USJ or UART at build time (`transport-usj`,
  `transport-uart`). Only one ZRHP transport is active per image.
- **Board crate:** describes the UART pins and whether RTS/CTS are wired.
  This drives `SYS_GET_INFO.uart_flow` and capability 22.

### 11.5 Espressif Thread Border Router / Zigbee Gateway board

Sources: [ESP-TBR-HW] and the board schematic v1.3 [ESP-TBR-SCH].

**The board.**

| Part | Details |
|---|---|
| Host | ESP32-S3-WROOM-1 (8 MB flash, 2 MB PSRAM). Early samples have **4 MB** flash (Espressif's ordering table; the hwlab board, measured); see 3.4. |
| NCP | ESP32-H2-MINI-1 (2 MB `-H2S` or 4 MB `-H4S` flash). The variant on the user's board is **unknown**; see "Flash size" below. |
| USB | Two USB-C ports, each wired to its SoC's USB-Serial-JTAG |
| Ethernet | Optional W5500 daughter board on S3 SPI2 (hub-level, irrelevant to ZRHP) |

**Host ↔ NCP wiring** (S3 side ↔ H2 side):

| Signal | ESP32-S3 | ESP32-H2 | Use in ZRHP |
|---|---|---|---|
| UART TX → RX | GPIO18 | GPIO23 (U0RXD) | ZRHP byte stream, host → NCP |
| UART RX ← TX | GPIO17 | GPIO24 (U0TXD) | ZRHP byte stream, NCP → host. Also carries the H2 ROM boot log at 115 200 after every reset; the framing resynchronizes. |
| RCP RESET | GPIO7 | EN | Host-controlled NCP reset |
| RCP BOOT | GPIO8 | GPIO9 (strapping) | Host-controlled ROM download mode |
| PTA request | GPIO12 | GPIO0 | Coexistence (optional) |
| PTA priority | GPIO10 | GPIO2 | Coexistence (optional) |
| PTA grant | GPIO13 | GPIO1 | Coexistence (optional) |
| PTA tx_line | GPIO11 | GPIO3 | Coexistence; the S3 needs the 4th wire |
| Reserved (R18, 0 Ω) | GPIO6 | GPIO12 | Unused by ZRHP v1 (spare) |
| Reserved (R19, 0 Ω) | GPIO5 (U1CTS, pull-down) | GPIO4 (U0RTS) | **H2 RTS → S3 CTS** |
| Reserved (R20, 0 Ω) | GPIO4 (U1RTS) | GPIO5 (U0CTS, pull-down) | **S3 RTS → H2 CTS** |

**Flow control on this board** (decision N10, measured 2026-11-19).

- **RTS/CTS on the reserved links.** Espressif documents no flow-control
  lines (its RCP link runs TX/RX only at 460 800), but the schematic's
  "Reserved" 0 Ω links R18–R20 are populated. On the hwlab board all three
  were verified both ways: each S3 pin driven while the H2 ROM loader read
  `GPIO_IN`, and each H2 pin driven while the S3 sensed it. Routing through
  both GPIO matrices:
  - H2 `U0RTS` → H2 GPIO4 → R19 → S3 GPIO5 as `U1CTS`;
  - S3 `U1RTS` → S3 GPIO4 → R20 → H2 GPIO5 as `U0CTS`.
- **Pin safety.** H2 GPIO4/5 are the MTCK/MTDI pads: inputs in the ROM
  loader, not strapping pins (ESP32-H2 strapping pins are GPIO8, GPIO9 and
  GPIO25), and pad JTAG is not selected by default (USB-JTAG is), so the ROM
  recovery path of this section is unaffected. S3 GPIO4/5 are not strapping,
  flash, PSRAM or USB pins.
- **ZRHP default: 921 600 baud with RTS/CTS.** RX flow threshold about 96
  (H2) / 100 (S3) of the 128-byte FIFO.
- **Both CTS inputs have a pull-down,** so an image without flow control
  (pin undriven) never blocks the other side. A side with flow control off
  drives its RTS low ("ready"). A mixed pair therefore degrades to no flow
  control instead of stalling.
- **2 000 000 baud with RTS/CTS** is allowed (4.4).
- **460 800 without flow control** stays as the fallback, for images built
  without the board feature and for Espressif's RCP. The DMA/IRAM RX path
  (4.1) remains mandatory then:
  - NCP: zigbee-rs UART driver with UHCI RX (new HAL work);
  - S3 hub: ESP-IDF UART driver with `CONFIG_UART_ISR_IN_IRAM` or UHCI, with
    the ring buffer in internal RAM.
- **Measurements** (S3 bridge `faronov/zigbee-rs-hub` 0.2.2 with UART1
  RTS/CTS; a RAM-only H2 test program; 128 KiB with the H2 not reading for
  30 ms every 4 KiB, interrupts off, as during a flash erase):

  | Baud | Flow control off | RTS/CTS |
  |---:|---|---|
  | 460 800 | 30 018 B lost (27 RX FIFO overflows) | 0 lost |
  | 921 600 | 50 063 B lost (20 overflows) | 0 lost |
  | 2 000 000 | 76 296 B lost (13 overflows) | 0 lost |

  Bulk 256 KiB in each direction lost nothing at any rate, with or without
  flow control: 43.9 / 87.7 / 176 KiB/s S3→H2 and 45 / 90 / 196 KiB/s
  H2→S3. The 128-byte H2 FIFO lasts 2.8 ms at 460 800 and 0.64 ms at
  2 Mbaud, so without RTS/CTS any longer RX stall loses data and relies on
  ARQ.
- **Board feature.** Both images enable it with the board feature
  `rtscts-reserved-lines`; it is the default for the Thread BR board
  profile.
- **Mismatch handling.** The hub checks `SYS_GET_INFO.uart_flow` at session
  start. If the NCP reports no flow control, the hub turns its own off
  (RTS held low, CTS ignored) and uses 460 800.
- **ESP32-H2 NCP implementation** (`examples/esp32-ncp`, branch
  `ncp-br-flow`, 2026-11-20):
  - The board crate routes `U0RTS` to GPIO4 and `U0CTS` from GPIO5 through
    the GPIO matrix. The CTS pad gets its pull-down before `with_cts`
    freezes the signal.
  - `esp-serial-stream` enables RTS (threshold 96) and CTS together.
  - With flow control off, the UART would hold RTS high from its reset
    `CONF0.SW_RTS` value and block a peer whose flow control is on. This
    was seen on the board: the host's frames stopped after
    `SYS_SET_UART(921 600, flow 0)`. The stream now asserts RTS ("ready")
    whenever flow control is off.
  - A `SYS_SET_UART` switch that finds the DMA transmitter busy is retried
    instead of dropped (host test).
- **Measured with the real NCP** (S3 bridge 0.2.2, flow on; host echo flood
  of 64-byte `SYS_ECHO`s, 16 in flight; NCP and host link counters):

  | Image / line | Run | Echoes ok | Bad frames (NCP) | RX overflows (NCP) |
  |---|---|---:|---:|---:|
  | RTS/CTS, 921 600 | 70 s flood | 68 328 | 0 | 0 |
  | RTS/CTS, 2 000 000 (`SYS_SET_UART`) | 60 s flood | 101 840 | 0 | 0 |
  | RTS/CTS, 460 800 (`SYS_SET_UART`) | 60 s flood | 31 832 | 0 | 0 |
  | flow off, 921 600 (`SYS_SET_UART`) | 60 s flood | 58 744 | 0 | 0 |
  | RTS/CTS, 921 600 | 3 C6 join/leave cycles (2 factory-new; 17 and 9 sector erases of 26–40 ms during the flood) | 285 472 | 0 | 0 |
  | RTS/CTS, 2 000 000 | 1 factory-new join (17 erases) and a leave session | 159 760 | 0 | 0 |
  | fallback image (no flow control), 460 800 | 2 × 30 s flood (bridge flow control on, then off) | 27 936 | 0 | 0 |
  | fallback image (no flow control), 460 800 | 2 factory-new C6 join/leave cycles | 101 744 | 0 | 0 |

  Echo throughput was about 61 KiB/s each way at 921 600 and 106 KiB/s at
  2 Mbaud. Retransmissions remained (up to 45 per run near line
  saturation, `rx_duplicate` on the receiver): ARQ timeouts while the
  peer was slow to acknowledge. They were not data loss. The UHCI DMA
  receive keeps running through a flash erase, so the H2 never needed
  to deassert RTS in these runs. RTS/CTS covers longer stalls.
- **Found on the way:** esp-hal 1.0/1.1's `DmaRxStreamBuf` read a partly
  filled *last* descriptor from the wrong offset. About one host frame in
  a few hundred arrived CRC-bad (130 in 70 s at 921 600). There was no UART
  line error or overflow. Fixed in the vendored esp-hal
  (`vendor/esp-hal/LOCAL-PATCHES.md`); 0 since.

**Flash size** (decision N4). Both partition tables of 8.9 (2 MB and 4 MB)
are kept, and the size is detected at runtime:

- **Provisioning.** The hub reads the H2's JEDEC flash ID through the ROM
  loader before the first write, as esptool's `flash_id` does. It then
  writes the bootloader, partition table and image built for that size.
- **NCP.** At boot the NCP reads its flash ID and reports the size in
  `SYS_GET_INFO.flash_size`. If the detected size is smaller than the end of
  its partition table (a 4 MB image on a 2 MB part), the NCP refuses to
  start the stack. It still answers `SYS_*`, raises `EVT_FATAL` (kind
  "layout mismatch") and waits for a corrected image.
- **Gate H8** checks which variant the user's board carries once it is on
  hwlab.

**NCP firmware update by the S3 host.**

1. **Normal path: ZRHP `FW_*` over BULK.**
   - The signed image is staged in the passive slot, while the network keeps
     running until `FW_ACTIVATE`.
   - Trial boot, then `FW_CONFIRM` from the hub after a successful
     `NWK_INIT`, with bootloader rollback otherwise.
   - **Rollback lives on the H2** (decision N6, amended 2026-11-18): A/B
     application slots (8.9). The previous image stays in its slot until a
     new image is confirmed; an unconfirmed image (trial window expired,
     crash or no session) makes the H2 bootloader boot the previous slot,
     and the hub sees `EVT_NCP_READY` with the old version and reports the
     failed update.
   - **The S3 stores no NCP images.** The hub streams an image from its
     source (hub API upload or download) straight into `FW_WRITE` chunks.
     Interrupted transfers resume at `next_offset` (idempotent writes) or
     end with `FW_ABORT`. Images larger than the H2 slot are refused
     (`TOO_LARGE`, 7.9).
2. **Recovery path: H2 ROM serial bootloader — manual / development
   only.** Used when no ZRHP session is possible (blank or corrupt NCP,
   major-version mismatch, layout mismatch) and an operator supplies the
   image: through a host or user action, for example the hub API or a
   desktop over the phase-0 USB bridge. The hub never runs it on its own and
   keeps no image for it.
   1. Drive BOOT (S3 GPIO8) low.
   2. Pulse RESET (S3 GPIO7) low for at least 10 ms and release it.
   3. Wait 50 ms, then release BOOT.
   4. Speak the ESP ROM serial protocol on the same UART: SLIP frames,
      `SYNC` at 115 200, `CHANGE_BAUDRATE` to 460 800, `FLASH_BEGIN/DATA/END`
      with MD5 verification. This is what `esp-serial-flasher` does.
   5. Release BOOT high and pulse RESET for a normal boot.

   Rules for the ROM path:
   - **Write only:** the bootloader, the partition table (first provisioning
     only), an application slot and `otadata`.
   - **Never write** the `zbnv` range (9.4 layout), so network state, keys
     and counters survive.
   - **Secure boot.** With secure boot enabled, the ROM path writes only
     images signed for that key.
   - **Downgrades.** This path does not check the NV format. Older firmware
     resumes from the newest records it can read (8.4): take a backup first
     and restore it afterwards.
   - After a ROM-path boot the hub runs the normal resume. `EVT_NCP_READY`
     carries `reset_reason = 8`.
   - The NCP's own A/B rollback does not cover the ROM path: it writes a
     slot and `otadata` directly.
3. **ROM boot log.** The ROM prints a boot log on U0TXD at 115 200 after
   every reset. The hub ignores it; it is not valid COBS/CRC framing.
   Production images may suppress it with the `UART_PRINT_CONTROL` eFuse
   (product decision).

**PTA coexistence (Wi-Fi ↔ 802.15.4).**

- **Hardware.** The S3 Wi-Fi and the H2 radio share 2.4 GHz. The board wires
  4-wire PTA. The S3 is the coexistence leader: its Wi-Fi arbitrates,
  configured on the S3 with ESP-IDF's external-coexistence GPIO API. The H2
  is the follower. Espressif disables it by default
  (`EXTERNAL_COEX_ENABLE`).
- **NCP follower behaviour** (ESP32-H2 `pta` image: `products/esp32-zigbee-ncp`
  `pta.rs`, esp-radio local patch `ieee802154-extcoex`). The arbitration is
  the radio's coexistence hardware, configured as ESP-IDF v5.5.1 does for
  `EXTERNAL_COEX_FOLLOWER_ROLE`, 4 wires:
  - *request* (H2 out) is raised by the hardware for every radio operation;
    *priority* (H2 out) reflects the PTI of the current radio scene;
  - *grant* (H2 in) gates the radio while the leader transmits: a
    transmission is refused only when *tx_line* is high and *grant* low
    (measured on the board with `pta_lab` and with an ESP-IDF v5.5.1
    `ot_rcp`-style reference: same registers, same result). The refusal is
    the hardware abort `TxCoexBreak`: the NCP fails it at once as a busy
    channel (CSMA-CA backs off and retries) and counts `coex_denied`
    (`0x0220`); ACK receptions and automatic ACKs the arbiter breaks off
    count `0x0221`/`0x0222` (7.8). The follower needs ESP-IDF's start-up
    `esp_coex_adapter_register` + `coex_pre_init`, without which the arbiter
    stays off;
  - *tx_line* is an **input** on the follower: the S3 leader's Wi-Fi TX
    indication (ESP-IDF `SOC_EXTERNAL_COEX_LEADER_TX_LINE`). The H2 does
    not drive it. *priority* is high for every 802.15.4 transmission,
    *request* only for `High` scenes.
- **Priority classes** (`coex_tx_priority_mask`, config `0x000A`). The radio
  has one PTI per scene (idle, RX, TX, timed TX, automatic ACK), not per
  frame: bit0 raises the automatic-ACK PTI, bit1 the timed-TX PTI (the GP
  TempMaster reply), bit3 every TX. Bit 2 (TC/key transport) alone cannot be
  honoured and is refused with `UNSUPPORTED_COMMAND`; together with bit 3 it
  is covered. Bits 4–7 are `INVALID_PARAMETER`.
- **Frames that cannot wait for grant.**
  - MAC ACKs are sent by the radio's automatic ACK path with the ACK PTI.
  - The GP TempMaster reply, a timed TX at +20 ms armed in the radio, uses
    the timed-TX PTI from the transmission instant; there is no early
    request ahead of it. If the arbiter refuses it, the reply is reported
    `Missed` (busy) and counted; the GPD retries commissioning.
- **Enabling it** (decision N7).
  - PTA is **disabled by default**. `coex_enable` (config `0x0009`) is
    volatile and reads 0 after every NCP boot.
  - The hub enables it **automatically while its Wi-Fi is active**, and
    disables it when Wi-Fi stops, for example on Ethernet-only operation
    with the W5500. It re-applies the current state in every resume
    replay (12.4).
  - Capability 21 is set only when the board crate declares the PTA
    wiring.
- **Fail closed.** The vendor library (`libcoexist.a`) calls an OS adapter
  for semaphores, memory and timers, and ignores some of its results (the
  enable path turns the hardware on even when its locks failed). The bare-
  metal NCP has no scheduler and no timer service, so its adapter never
  waits: a take that would have to wait, a timer arm, a ninth semaphore, an
  allocation beyond its 2 KiB arena or an unknown handle is refused and
  counted as `coex_adapter_faults` (`0x0223`, 7.8). With a fault latched,
  `coex_enable = 1` fails with `FAILURE`; a fault while PTA is on stops the
  arbiter within one main-loop pass (the hardware stop does not depend on
  the library's bookkeeping), `SYS_GET_STATUS.flags` bit 2 and
  `coex_enable` read 0, and a LOG record names the fault. PTA stays off
  until the next NCP boot. Static analysis of the H2 library (`coex_pre_init`
  creates two semaphores and sets a timer function; the locks take with
  `portMAX_DELAY`; the phase timer is armed only when a coexistence scheme
  allows the phase loop; no allocation) suggests the follower path records
  no fault; gate PTA1 checks it on the board.
- **Validation.** Gate PTA1 (14.6) measures PER and latency with Wi-Fi load,
  with coexistence on and off.

### 11.6 SONOFF Zigbee Bridge Pro Gen2 (ZBBridge-PR2)

An ESP32-S3 (16 MB flash, 8 MB octal PSRAM) with an ESP32-H2 v1.2 (2 MB
flash) wired as the Thread BR board (11.5): the same H2 UART0 pins, EN,
GPIO9 strap and four PTA lines; on the S3 side the UART is swapped (TX
GPIO17, RX GPIO18). There are no R19/R20 links. Two other S3 ↔ H2 lines
are wired and unused by SONOFF's firmware (found with a probe image that
toggled each H2 GPIO while the S3 counted its pads' changes, and checked
from the S3 side too); zigbee-rs-hub `docs/sonoff-zbbridge-pr2.md`.

**Flow control** (decision N11):

| Signal | ESP32-S3 | ESP32-H2 |
|---|---|---|
| UART host → NCP | GPIO17 (U1TXD) | GPIO23 (U0RXD) |
| UART NCP → host | GPIO18 (U1RXD) | GPIO24 (U0TXD) |
| S3 RTS → H2 CTS | GPIO15 (U1RTS, matrix) | GPIO12 (U0CTS, matrix, pull-down) |
| H2 RTS → S3 CTS | GPIO16 (U1CTS, matrix, pull-down) | GPIO11 (U0RTS, matrix) |

- **Pin safety.** H2 GPIO11 (VDDPST1, analog ZCD1) and GPIO12 (VDDA_PMU/VBAT
  domain) are no strapping pins (ESP32-H2 datasheet v1.3, chapter 3: GPIO8
  and GPIO9 boot mode, GPIO25 JTAG source), no USB pins (GPIO26/27), not the
  in-package flash's, and have no pull at reset; the ROM loader leaves them
  floating. S3 GPIO15/16 (XTAL_32K_P/N, unused: the hub runs the RTC from
  its internal oscillator) are no strapping (0, 3, 45, 46), flash, octal
  PSRAM (33–37) or USB pins. Both CTS inputs have a pull-down, so either
  side running without flow control (the H2's ROM loader, an NCP image
  without the feature, the hub's H2 updater) never blocks the other.
- **NCP image:** features `zbbridge-pr2,flash-2mb` (release board
  `sonoff-zbbridge-pr2-h2-ncp`). It starts at **921 600 with RTS/CTS** (as
  the Thread BR board, N10) and reports `SYS_GET_INFO.board`
  `sonoff-zbbridge-pr2`, so the PR2's hub tells it from the Thread BR
  board's image (`esp-thread-br-zigbee-gw`, RTS/CTS on GPIO4/5, 4 MB).
  Images before N11 started at 460 800 without flow control.
- **Rate.** The image accepts `SYS_SET_UART` to 1 500 000 and 2 000 000
  with RTS/CTS. The PR2's hub switches the line after the session comes up
  (7.1 rule, with both reverts); after any NCP reboot the NCP is back at
  921 600, where the hub finds it again. A host that knows nothing of this
  board still finds the NCP at 921 600 (without flow control on its side:
  the H2's CTS pull-down lets the NCP send).
- **Host lines tried in order:** 921 600 with RTS/CTS, 2 000 000 with
  RTS/CTS (an NCP left there by a host that restarted), then 460 800
  without (an NCP from before N11), each for 4 s; the H2 updater's
  ROM-loader path turns flow control off and is unchanged (115 200, then
  460 800).
- **Measured on the lab unit** (2026-12-08, zigbee-rs-hub's `hub echo` and
  `hub flood`; errors from both link ends and the S3's UART driver):

  | Line | Echo 32 B mean / worst | Flood 64 B ×8 | Line errors |
  |---|---|---|---|
  | 460 800, no flow control (before N11) | 19.1 / 25.6 ms | 131/s (30 s) | 14 S3 FIFO overflows, 21 bad frames |
  | 921 600, RTS/CTS | 13.0 / 25.0 ms | 193/s | 0 |
  | 1 500 000, RTS/CTS | 12.9 / 24.3 ms | 215/s | 0 |
  | 2 000 000, RTS/CTS | 12.9 / 22.6 ms | 225/s | 0 |

  At 2 000 000 with RTS/CTS: the S3's receive interrupts off 50 ms every
  250 ms, 60 s: 0 overflows, 0 bad frames (at 460 800 without flow
  control: 191 overflows, 68 bad frames in 30 s); large frames both ways
  (480-byte requests, ~400-byte answers) at 33 KiB/s each way, 0 errors;
  the NCP's `uart-stall-lab` image (masked 20 ms run-loop stalls, RTS held
  300 ms every 2 s) together with the S3's stalls: 0 line errors, the S3
  held its transmitter for the RTS windows (worst echo 316 ms); a 31-minute
  soak with S3 stalls: 402 129 echoes, 0 lost, 0 overflows. 2 000 000 is
  the PR2 hub's line.

---

## 12. Host integration

### 12.1 zigpy radio library (`zigpy-zrhp`, radio type `zrhp`)

The library and the zigpy GP hook are maintained in `faronov` forks
(decision N2). The library must also run on stock zigpy, falling back to the
shadow-sink steps of 7.11.

| zigpy `ControllerApplication` | ZRHP |
|---|---|
| `connect()` | Open the port (stable identity, 11.3), link handshake, `SYS_NEGOTIATE`, wait for `EVT_NCP_READY`. Must be side-effect free on failure (used by `probe()`). |
| `disconnect()` | Close the port. No NCP reset. |
| `start_network()` | `NWK_INIT{floors from the checkpoint log}`, `TBL_SYNC`, register endpoints (`NWK_ADD_ENDPOINT` for each `add_endpoint`), `NWK_GROUP_MEMBERSHIP` resync, `SEC_SET_TC_POLICY`, `GP_SINK_CONFIG{NCP sink, pre-commissioned groupcast 0x0B84}` and the GP shadow reconciliation (7.11 step 7), create the coordinator device. Set `_concurrent_requests_semaphore.max_concurrency = max_aps_inflight`. |
| `load_network_info(load_devices)` | `NWK_GET_INFO`; a formed but stopped network is brought up with `NWK_INIT` first, because `BKP_EXPORT_BEGIN` needs a running network and zigpy calls this before `start_network`. Then `BKP_EXPORT_*` with keys (6 records without devices), which also carries the TCLK zigpy compares at start. With `load_devices`: `BKP_EXPORT_*` merged with the host store, filling `network_info.children`, `nwk_addresses`, `key_table` (with `tx_counter = aps limit`, `rx_counter = floor`, `seq`), `tc_link_key`, `stack_specific.zigbee_rs` and `ezsp.hashed_tclk`, `metadata.zigbee_rs`. `NOT_FORMED` ⇒ `NetworkNotFormed`. |
| `write_network_info(network_info, node_info)` | `BKP_RESTORE_*` (9.4) with `nwk_margin = 0`, `aps_margin = 10000` (2²⁰ when the backup has no APS counter information, 12.1.1), `allow_ieee_change = IEEE_REWRITABLE`. A running network is first wiped with `NWK_LEAVE_RESET{flags 0x03}` (frame-counter bounds, IEEE override and endpoints kept), because the NCP restores only with the stack stopped. `form_quickly` / new networks produce the same records with zero counters. |
| `reset_network_info()` | `NWK_LEAVE_RESET`. |
| `send_packet(packet)` | `APS_DATA_REQUEST`; `BUSY` ⇒ retry with backoff inside the concurrency limit. Wait for `EVT_APS_DATA_CONFIRM` (timeout 10 s mains, which covers the NCP's own APS retries of about 6 s; with `extended_timeout`, which sets `tx_options` bit5, up to 4 × (hold + 1.5 s): about 37 s for a sleepy device behind a router, longer for a long-polling child of the NCP, see 7.3). Non-success ⇒ `DeliveryError`. `packet.source_route` ⇒ relays (zigpy already reverses `device.relays`). ZDO requests to the coordinator itself are answered locally from `DIAG_*`/`NWK_GET_INFO` (7.4). GP sink transmissions are swallowed in NCP-sink mode (7.11 step 4). |
| `permit_ncp(time_s)` | `NWK_PERMIT_JOIN{target 0x0000}` |
| `permit(time_s, node)` | `NWK_PERMIT_JOIN{target 0xFFFC or the router}` + `GP_SINK_COMMISSIONING{enter, involve proxies, time_s}` |
| `permit_with_link_key(node, key, time_s)` | `SEC_ADD_LINK_KEY{temporary}` + permit; or `SEC_ADD_INSTALL_CODE` when the host has a code; with capability bit 27 `SEC_SET_INSTALL_KEY{node, key, ttl_s ≥ time_s}` + permit (RAM only, nothing to clean up afterwards) |
| `force_remove(dev)` | `NWK_REMOVE_DEVICE` + `TBL_INVALIDATE`; for a GP device `GP_SINK_REMOVE{send RemoveGPD}` |
| `add_endpoint(desc)` | `NWK_ADD_ENDPOINT` |
| `energy_scan(channels, duration_exp, count)` | `NWK_ENERGY_SCAN` → `EVT_ENERGY_SCAN_RESULT` |
| `_move_network_to_channel(ch, update_id)` | `NWK_CHANGE_CHANNEL` |
| `_set_tx_power(dbm)` | `NWK_SET_TX_POWER` |
| `_watchdog_feed()` | `SYS_ECHO`, plus `DIAG_GET_COUNTERS` every 30 s into `state.counters` |
| `_network_scan` | `NWK_ACTIVE_SCAN` |
| `_subscribe_to_multicast_group` | `NWK_GROUP_MEMBERSHIP` |

Callbacks into zigpy:

| ZRHP event | zigpy call |
|---|---|
| `EVT_APS_DATA_INDICATION` | `packet_received(ZigbeePacket{src, src_ep, dst, dst_ep, profile_id, cluster_id, data, lqi, rssi, tsn from the ZCL/ZDP payload})` |
| `EVT_DEVICE_JOINED` (admitted) | `handle_join(nwk, ieee, parent_nwk)` |
| `EVT_DEVICE_LEFT` | `handle_leave(nwk, ieee)` |
| `EVT_ROUTE_RECORD` | `handle_relays(nwk, relays)` (same order as zigpy's `relays`) |
| `EVT_GP_FRAME` | `gp_packet_received(ZigbeeGpPacket{...})` (7.11 step 3) |
| NCP restart or link loss | **Seamless resume** (below). `connection_lost(exc)` only if reconciliation fails. |

**Seamless resume** (decision 5). The library hides an NCP reboot or a
transient link loss from zigpy whenever the NCP state can be reconciled:

| Step | Action | Failure ⇒ |
|---|---|---|
| 1. Detect | One of: `PEER_RESTARTED` (new NCP link cookie); `LINK_DOWN`; the serial port disappearing (USJ re-enumeration). | — |
| 2. Hold | New `send_packet` calls wait, bounded by zigpy's concurrency limit, within the **resume budget** (default 20 s; 60 s while an NCP firmware update is activating). In-flight requests: after `PEER_RESYNC` they are re-sent with `RETRY` (6.5); after a restart they fail with `DeliveryError("NCP restarted, delivery unknown")`. | — |
| 3. Reconnect | Reopen the port by stable identity (11.3). Handshake, then `SYS_NEGOTIATE`. A newer firmware is fine; a different major version is not. | `connection_lost` |
| 4. Reconcile | `EVT_NCP_READY` and `NWK_GET_INFO` must match zigpy's `state.node_info` / `state.network_info`: IEEE, PAN ID, EPID, channel, security level, `nwk_update_id` ≥ known, key sequence ≥ known. `network_state` must be formed (1/2) and `table_epoch` must equal the sidecar's; when formed-down, `NWK_GET_INFO` reports the stored identity (7.2) and `NWK_INIT` follows; NCP images before the Z11 fix report the network only once it is up, so `NWK_INIT` comes first with them. A higher key sequence or update ID (rotation or channel change that completed during the outage) is accepted and copied into zigpy's state. | `connection_lost` (zigpy re-initializes and may restore from backup) |
| 5. Replay | `NWK_INIT` with checkpoint floors (if not up). Then: `SEC_SET_TC_POLICY`, `NWK_ADD_ENDPOINT` ×n, `NWK_GROUP_MEMBERSHIP`, `NWK_SET_TX_POWER`, `NWK_CONCENTRATOR`, `NWK_SET_MANUFACTURER_CODE`, `GP_SINK_CONFIG`, the pending install keys (`SEC_SET_INSTALL_KEY` with their remaining lifetimes), the open permit-join (with flags bit1 if it was install-codes-only) and GP-commissioning remainders, `SEC_LOCK_KEY_EXPORT` if the user configured the lock, `TBL_SYNC`, and the GP shadow check. | `connection_lost` |
| 6. Release | Resume queued calls. Log the event and increment `state.counters["zrhp"]["ncp_resumed"]`. If the port did not come back within the budget, try the USJ hard reset (11.3) once before giving up. | `connection_lost` |

#### 12.1.1 Notes from the zigpy library (proposals, 2026-11-20)

Found while writing `faronov/zigpy-zrhp` against this chapter, the Rust NCP
(`apps/ncp-coordinator`) and its host simulator (`examples/ncp_sim.rs`).
Each item is what the library does today and a proposed spec change.

| # | Gap | Library behaviour | Proposal |
|---:|---|---|---|
| Z1 | The NCP drops a response when its per-endpoint queue (1 536 B, 1 024 B compact) is full (`let _ = queues.response(..)`), although 6.2 requires exactly one response per request and credits only bound *frames*. A burst of 4 SYSTEM frames of 64-byte `SYS_ECHO`s already overflows it. | Bounds the response bytes it has outstanding per endpoint to 1 024 (estimated per request). | The NCP returns a frame's credit only once the responses to its requests fit (`auto_credit = false`), or advertises the response budget as a capacity (new ID 19, `host_response_bytes`). |
| Z2 | `BKP_EXPORT_BEGIN` needs a running network (`INVALID_STATE` otherwise); 9.5 does not say so. | `NWK_INIT` first. | State it in 9.5, or export from NV when the network is formed but down. |
| Z3 | `BKP_RESTORE_BEGIN` with the network up is `INVALID_STATE` (9.4 rule 1 says BEGIN stops it). | `NWK_LEAVE_RESET{0x03}` first. | Implement rule 1, or document the host-side wipe. |
| Z4 | 9.5 merges exported `DEVICE` records "if its `rev` is newer", but export records carry no `rev`. | An NCP record with a link block wins; host-store keys fill records without one (paging). | Append `u32 rev` to exported `DEVICE` records, or define the presence rule. |
| Z5 | Through zigpy a Z2M backup loses "no TCLK counter" (zigpy stores 0 and re-exports `frame_counter: 0`), so the 2²⁰ rule of 9.4 cannot be applied from the OCB alone. | `aps_margin = 2²⁰` when the TCLK and every key counter are 0, `stack_specific.zigbee_rs` is absent and the backup has devices. | Adopt this rule in 9.4 rule 6 for hosts that only see a zigpy `NetworkBackup`. |
| Z6 | `stack_specific.zigbee_rs.gp_sink_table` / `gp_proxy_table` hold "hex R_GP_SINK values": TLV or value? | Record *value* (no type/length). | Say "value bytes, without the TLV header". |
| Z7 | 6.5 retries after `PEER_RESYNC`, but the retry cache belongs to the cookie *pair*: a host that reopened its port (new host cookie) sees the same NCP cookie, yet the cache is gone. | Retries only when neither cookie changed; otherwise `LINK_RESET` (zigpy then retries at its level). | "RETRY only if both cookies are unchanged." |
| Z8 | zigpy registers its GP endpoint 242 with `add_endpoint`; `NWK_ADD_ENDPOINT` refuses endpoints outside 1..=240. | Endpoint 242 is kept host-side only (the NCP owns it) and answered by the local ZDO responder. | Note in 7.2 that hosts do not register 242. |
| Z9 | 11.3 describes the DTR/RTS reset for native USJ only. On the Thread BR board the S3 bridge (`tbr-bridge`, CDC 0) maps DTR/RTS to the H2's EN/BOOT like esptool, so the same `(0,0) → (RTS 1, DTR 0) → (0,0)` sequence resets the H2 and the port does not re-enumerate. | Same sequence for both. | Add the bridge case to 11.3 and 12.1 step 6. |
| Z10 | `NWK_ENERGY_SCAN`, `NWK_GROUP_MEMBERSHIP`, `SEC_SET_TC_POLICY` and `NWK_CHANGE_CHANNEL` are not implemented by the NCP yet (`UNSUPPORTED_COMMAND`); zigpy's formation runs an energy scan. | Treats `UNSUPPORTED_COMMAND` as "not available": zero energies (zigpy then picks 11/15/20/25 by its penalties), membership and policy calls logged only. | None (implementation gap); listed so that hardware results are read correctly. |
| Z11 | A rebooted NCP reports `network_state 1` (formed, down), and `NWK_GET_INFO` then returns the live NIB: PAN ID, EPID, channel, update ID and key sequence are unset until `NWK_INIT`. Reconcile step 4 (12.1) compares exactly these fields, so a resume after `SYS_RESET` failed with "pan_id, epid differ" (H2 NCP, 2026-11-20). | When `network_state` is not 2, `NWK_INIT` with the checkpoint floors first, then `NWK_GET_INFO` and the comparison. Verified on hardware: seamless resume in 0.7 s, no `connection_lost`, ZCL traffic and reports from a joined end device afterwards. | Either `NWK_GET_INFO` reports the persisted network in state 1 (preferred: the host can decide before starting it), or step 4 says "after `NWK_INIT` when formed-down". |
| Z12 | The NCP keeps one backup export transaction; a second `BKP_EXPORT_BEGIN` replaces the first, whose `READ` then returns `NOT_FOUND`. zigpy's periodic backup and a manual one ran concurrently on hardware. | Exports and restores are serialized in the host. | State in 9.5 that there is one export transaction per NCP and that BEGIN aborts a running one (or return `BUSY`). |
| Z13 | The H2 NCP image answers `DIAG_GET_NEIGHBORS` and `DIAG_GET_CHILDREN` with `UNSUPPORTED_COMMAND`. | The local ZDO responder answers Mgmt_Lqi_req / Mgmt_Rtg_req for the coordinator with status `NOT_SUPPORTED` (allowed for Mgmt_Lqi on constrained devices; zigpy's topology scan skips it). | Implementation gap (as Z10, H6); needed for a network map. |
| Z14 | Behind the S3 bridge (CDC 0, `tbr-bridge` 0.2.2, 921 600 + RTS/CTS on the bridge side) the link sometimes stays silent for a whole 5 s handshake: 0 bytes received, although `RESET_REQ` is retransmitted. A DTR/RTS reset within the same open did not help; closing and reopening the port did, at once and without a reset (NCP cookie unchanged). Seen about 1 in 5 starts, mostly after the previous host process had failed or been killed; idle gaps up to 150 s and `kill -9` alone did not reproduce it. The bridge showed no restart, no UART errors, EN/BOOT high. Root cause unknown (bridge USB/CDC state or macOS tty). | Connect retries the configured rate with a fresh open, then a hard reset, then the fallback rate; no fallback once valid frames were received; the failure reports the receive counters. | Add to 5.5 (host open): "if no frame arrives within the handshake timeout, close and reopen the port before resetting the NCP". Investigate on the bridge: log `uart->usb`/`usb->uart` counters and line state across a silent open. |

**NCP status after `ncp-host-gaps`** (ESP32 H2/C6 and CC26x2 NCP,
host-tested; hardware gates open):

- Z1 fixed (5.10): no response is dropped; `BUSY` at admission, an
  ordered backlog for owed statuses and confirms, credits held while the
  queue is more than half full. The budget is capacity 19
  (`host_response_bytes`, 896 B; 384 B compact), below the library's
  1 024 B: hosts use the smaller value.
- Z2: kept and specified (9.5); `NWK_INIT` first is the correct host
  behaviour.
- Z3 fixed (9.4 rule 1): `BEGIN` with the network up is accepted and
  `COMMIT` stops it; the host-side `NWK_LEAVE_RESET` still works.
- Z4: presence rule specified (9.5).
- Z10: `NWK_GROUP_MEMBERSHIP` and `NWK_CHANGE_CHANNEL` implemented;
  `NWK_ENERGY_SCAN` implemented (`ncp-hub-gaps`, host-tested);
  `SEC_SET_TC_POLICY` is still `UNSUPPORTED_COMMAND`.
- Z11 fixed: with `network_state` 1, `NWK_GET_INFO` returns the stored
  identity (7.2), so reconcile can compare before `NWK_INIT`.
- Z12: one export transaction, specified (9.5).
- Z13: `DIAG_GET_NEIGHBORS`, `DIAG_GET_ROUTES` and `DIAG_GET_CHILDREN`
  implemented. The local ZDO responder still answers Mgmt_Lqi_req /
  Mgmt_Rtg_req with `NOT_SUPPORTED`.
- Z14, analysis (not reproduced; needs the BR board). The NCP cookie stayed
  the same and an H2 reset within the same open was silent too, so the
  NCP was not the one holding the bytes: the S3's UART → USB direction
  was. In `tbr-bridge` 0.2.2 `uart_to_usb` keeps retrying `usb::write` for
  as long as flow control is on and DTR is high. If the CDC IN FIFO stops
  draining, the thread never returns to the UART: RTS stays deasserted,
  the H2 pauses, and nothing reaches the host until DTR drops, which is
  what closing the port does. Proposed bridge change: bound the no-progress
  wait (e.g. 200 ms), then clear the CDC TX FIFO and count a stall; clear
  it as well on a DTR rising edge (a new session never needs the previous
  session's bytes). To confirm, read the bridge console `info` during a
  silent episode: `UART_TO_USB` should be stuck and the `Uart2Usb` mark
  should be inside the write.
- `SYS_RESET` taking about 28 s: a reset that fell due while the NCP ran a
  queued operation was handed to the product's drive loop, which ignored
  it, so the NCP kept running until the host reset it by its lines. Fixed:
  the request stays armed until carried out. This is the likely cause; it
  was not reproduced on hardware.

**Sidecar store** (decision 4).

- **Location:** SQLite file `zigbee_zrhp.db` in the same directory as
  zigpy's `database_path` (`zigbee.db`). It is opened with WAL and
  `synchronous=FULL`. HA backups of the configuration directory include it.
- **Tables:**

  | Table | Contents |
  |---|---|
  | `link_keys` | `ieee` PK, key, type, attrs, origin, key_seq, rx_floor, rev, updated |
  | `fc_checkpoints` | domain, key_seq, limit, generation, time |
  | `meta` | ncp_ieee, table_epoch, host_db_epoch, host_max_rev, last_ncp_cookie |
  | `gp_shadow` | R_GP_SINK records last seen |

- **Rollback detection.** Restoring an older HA backup rolls the sidecar
  back. `TBL_SYNC` detects this through `host_max_rev` (8.5).
- **Paging.** The library always sets `HOST_TABLES`. Standalone versus
  paging is decided by the NCP (8.1), so small networks never page.
- **Key export.** The library does not lock it by default, because HA's
  periodic backups need keys (7.5). A configuration option enables
  `SEC_LOCK_KEY_EXPORT` after each successful backup.

### 12.2 Go hub adapter (`adapter/zrhp`, adapter #8)

The ZRHP adapter has the same layers as the existing adapters:

```text
transport (serial) → link (port of zigbee-zrhp) → message layer → adapter
```

Differences from the existing adapters:

- One reader goroutine and one writer goroutine.
- A pending map keyed by `(msg_id, tid)` instead of a single slot.
- Indications are dispatched from a separate goroutine, not on the reader.
- No session retirement on a single timeout.

Required methods:

| `zigbee.Adapter` | ZRHP |
|---|---|
| `Start()` / `Stop()` | Handshake + `SYS_NEGOTIATE` / close |
| `FormNetwork(cfg)` | `NWK_FORM{cfg.ChannelMask, PanID, ExtPanID, key from NetworkKeyProvider if set}` |
| `StartNetwork()` | `NWK_INIT`; `NOT_FORMED` ⇒ wrapped `ErrNetworkNotFormed`; transport errors are returned as-is (`manager.go` contract) |
| `PermitJoin(d)` | `NWK_PERMIT_JOIN{target 0xFFFC, TC significance}` |
| `SendData(req)` | `APS_DATA_REQUEST`. `AddrMode` 0/2 → `0x02`, 1 → `0x01`, 3 → `0x03`. Returns on `SUCCESS` (accepted), matching current hub semantics. The confirm is exposed through `UnconfirmedCommandSender`. |
| `GetVersion()` | `fw` from `SYS_NEGOTIATE` |
| `GetNetworkInfo()` | `NWK_GET_INFO` |
| `ReadAttribute(...)` | Generic: ZCL over `SendData` + indication waiter |
| `Bind` / `Unbind` | ZDP `Bind_req` / `Unbind_req` over `APS_DATA_REQUEST` (profile 0), wait for the response indication |
| `LeaveRequest(...)` | `NWK_REMOVE_DEVICE` |
| `SetManufacturerCode` | `NWK_SET_MANUFACTURER_CODE` |
| `SetIndicationHandler` | — |

Optional interfaces:

| Interface | ZRHP |
|---|---|
| `GroupableAdapter`, `CoordinatorGroupTableProvider/Clearer` | `NWK_GROUP_MEMBERSHIP` |
| `NetworkKeyProvider` | `SEC_GET_NETWORK_KEY`, `NWK_FORM` key |
| `BackupExporter`, `SnapshotBackupExporter`, `BackupImporter`, `BackupRestorer`, `LinkKeyReader`, `LinkKeyImporter` | `BKP_*`, `SEC_*_LINK_KEY` |
| `NeighborTableProvider`, `RouteTableProvider` | `DIAG_GET_NEIGHBORS`, `DIAG_GET_ROUTES` |
| `TxPowerProvider` | `NWK_SET_TX_POWER` |
| `LinkHealthReporter`, `TransportCounterReporter` | Link counters (5.12) |
| `GreenPowerAdapter` | v1 uses `HOST_SINK` mode (7.11): `GPCommissioningMode` sends the hub's own GP Proxy Commissioning Mode broadcast, which the NCP's local proxy also receives. `GPSetSharedKey` → `GP_SET_SHARED_KEY`. `NCP_SINK` mode is on the roadmap after v1 (decision N2). |
| `RuntimeCapabilityReporter` | `RuntimeCapabilityStatus{Negotiated, ProtocolMajor/Minor, BuildID, CapabilityBits = ncp_caps, MaxPayload = max_asdu}`, which matches `SYS_NEGOTIATE` one-to-one |
| `InterviewableAdapter` | Not needed: ZDP passes through raw, so the generic interviewer works |

Indication mapping:

| ZRHP | Go `IndicationType` |
|---|---|
| `EVT_DEVICE_JOINED{association}` | `DeviceJoined` |
| `EVT_DEVICE_JOINED{rejoin}` | `DeviceRejoined`, **with IEEE** (fixes the ZBOSS IEEE lookup) |
| `EVT_DEVICE_AUTHORIZED` | `DeviceAuthorized` |
| `EVT_DEVICE_LEFT` | `DeviceLeft` (sets `Rejoin`) |
| `EVT_ADDRESS_CHANGED` | `AddressUpdate` |
| `EVT_LINK_KEY_UPDATED` | `TCKeyUpdate` |
| `EVT_KEY_FAILURE` | `TCKeyFailed` |
| `EVT_PAN_ID_CONFLICT` | `PanIDConflict` |
| `EVT_APS_DATA_INDICATION` | `DataReceived`. ZDO responses arrive with `ClusterID \| 0x8000` and TSN at `Data[0]`, as the generic interviewer expects. |
| New NCP cookie | `NCPReset` |

The hub's `Indication` struct cannot carry RSSI, group, destination mode,
security flags or the source IEEE on data frames. Exposing these needs
hub-side work.

Auto-detect: add `zrhp` to the probe order. The probe sends `00` +
`RESET_REQ` and expects a valid `RESET_ACK` within 500 ms. Other NCPs ignore
the bytes, because they contain no valid frame of their protocol.

**Required hub-side changes** (to be made in `~/go_zboss-ncp`, not here):

1. **Restore margin (decision 13).** `FrameCounterRestoreMargin` changes
   from 2 500 to **10 000**, and the adapter passes `nwk_margin = aps_margin
   = 10 000` (2²⁰ for APS when the backup has no TCLK counter).
2. **Resume.** The adapter implements the same seamless resume as zigpy
   (12.1). It raises `IndicationNCPReset` (→ `restartNetwork`) only when
   reconciliation fails.
3. **Richer indications.** Carrying RSSI, group, security flags and source
   IEEE requires extending `zigbee.Indication`.

### 12.3 zigbee-herdsman / Zigbee2MQTT adapter (decision 14)

**Placement.** A herdsman adapter `src/adapter/zrhp/` (TypeScript) in a
**maintained fork** of zigbee-herdsman, with Zigbee2MQTT pointed at the fork
(decision N5). No upstream PR is planned for v1. The adapter contains:

- adapter type `zrhp` in `TsType.Adapter`;
- USB discovery by the USJ VID/PID and product string once they are
  verified (11.3);
- a TypeScript port of `zigbee-zrhp`'s link and message layers, checked
  against the shared vectors;
- serial options: `path`, `baudRate` (UART: default 921 600), `rtscts`.

There is no network path (decision of 2026-11-18).

| herdsman `Adapter` | ZRHP |
|---|---|
| `start(): StartResult` | Handshake, `SYS_NEGOTIATE`, `NWK_INIT`, `NWK_GET_INFO`. See the start-result rules below. |
| `stop()` | Close the port (no NCP reset) |
| `getCoordinatorIEEE()` | `NWK_GET_INFO.ieee` (big-endian `0x…` string) |
| `getCoordinatorVersion()` | `{type: "zigbee-rs ZRHP", meta: {fw, build, chip, major, minor}}` from `SYS_NEGOTIATE` |
| `reset("soft")` / `reset("hard")` | `SYS_RESET{mode 0}` / USJ DTR/RTS hard reset (11.3); on UART-only links, `SYS_RESET` |
| `supportsBackup()` | `BACKUP_RESTORE && KEY_EXPORT && !locked` |
| `backup(ieeeAddressesInDatabase)` | `BKP_EXPORT_*` merged with the sidecar store, filtered to the IEEE list herdsman passes, converted to herdsman's internal `Models.Backup` |
| `getNetworkParameters()` | `NWK_GET_INFO` → `{panID, extendedPanID, channel, nwkUpdateID}` |
| `addInstallCode(ieee, key, hashed)` | `hashed=false` → `SEC_ADD_INSTALL_CODE`; `hashed=true` → `SEC_ADD_LINK_KEY`; or, with capability bit 27, the derived key as `SEC_SET_INSTALL_KEY` (RAM only, with a lifetime) |
| `waitFor(...)` | Host-side matcher on `zclPayload` events |
| `sendZdo(ieee, nwk, clusterId, payload, disableResponse)` | `APS_DATA_REQUEST` (profile 0, EP 0, payload with the TSN; `hasZdoMessageOverhead = true`), then wait for the `0x8000 \| cluster` indication with the same TSN. Requests to the coordinator itself are answered locally (7.4). |
| `permitJoin(seconds, networkAddress?)` | `NWK_PERMIT_JOIN{target networkAddress ?? 0xFFFC}` |
| `sendZclFrameToEndpoint(...)` | `APS_DATA_REQUEST` (NWK mode, APS ACK unless `disableResponse`), then `EVT_APS_DATA_CONFIRM`, then optionally `waitFor` the response. `disableRecovery = false` → one retry with `FORCE_ROUTE_DISCOVERY`. |
| `sendZclFrameToGroup(groupID, …)` | `APS_DATA_REQUEST{dst_mode 0x01}` |
| `sendZclFrameToAll(endpoint, …, destination)` | `APS_DATA_REQUEST{dst_mode 0x0F, dst 0xFFFF/0xFFFD/0xFFFC}` |
| `setChannelInterPAN`, `sendZclFrameInterPAN*`, `restoreChannelInterPAN` | Throw "not supported": no inter-PAN or Touchlink in v1 |

Events:

| ZRHP | herdsman event |
|---|---|
| `EVT_DEVICE_JOINED{admitted}` | `deviceJoined{networkAddress, ieeeAddr}` |
| `EVT_DEVICE_LEFT` | `deviceLeave{networkAddress, ieeeAddr}` |
| `EVT_APS_DATA_INDICATION` (profile ≠ 0) | `zclPayload{clusterID, address: src_nwk, header, data, endpoint: src_ep, linkquality: lqi, groupID, wasBroadcast, destinationEndpoint}` |
| `EVT_APS_DATA_INDICATION` (ZDO responses) | `zdoResponse(clusterId, parsed response)` |
| Link failure beyond the resume budget | `disconnected` |

The adapter performs seamless resume internally, as in 12.1.

**`start()` result rules.** herdsman passes `networkOptions` (`panID`,
`extendedPanID`, `channelList`, `networkKey`) and `backupPath`
(`coordinator_backup.json`).

| Situation | Action | Result |
|---|---|---|
| NCP formed and its parameters match `networkOptions` | — | `"resumed"` |
| NCP not formed, or parameters mismatch, and the backup file matches `networkOptions` | `BKP_RESTORE_*` from the backup (margins 10 000, or 2²⁰ for an unknown TCLK counter), then `NWK_INIT` | `"restored"` |
| Otherwise | `NWK_FORM` with `networkOptions` | `"reset"` |
| Mismatch while `forceStartWithInconsistentAdapterConfiguration` is unset | herdsman's usual refusal | — |

**Concurrency.** `AdapterOptions.concurrent` is capped at
`max_aps_inflight`.

**Host store.** herdsman has no SQLite. The adapter keeps a sidecar
append-only file `zrhp_store.jsonl` next to `database.db`. Each line is a
writeback or checkpoint record with fsync before ack. It is compacted on
start.

**Z2M OCB quirks.** herdsman's `toUnifiedBackup` writes:

- `pan_id` and `nwk_address` without zero padding;
- `metadata.internal.date`, `znpVersion` / `ezspVersion`;
- no TCLK, TC counter or TC address;
- `stack_specific` only for `zstack` / `ezsp`.

The adapter's import applies 9.1 and 9.4 (padding, `aps_margin = 2²⁰`).

**Required fork change.** To keep `stack_specific.zigbee_rs` (FC limits,
GP tables) in `coordinator_backup.json`, herdsman's
`toUnifiedBackup`/`fromUnifiedBackup` and `Models.Backup` need a pass-through
for unknown `stack_specific` sections. Without it, a Z2M backup restores the
network with margins, but GP sink entries are lost and the GPDs must
re-commission.

**GP.** herdsman's controller implements its own GP sink (proxy
commissioning, pairing). v1 runs the NCP in `HOST_SINK` mode for herdsman.
`NCP_SINK` mode with a herdsman shadow is on the roadmap after v1 (decision
N2).

**Tests.**

- herdsman-style unit tests: the adapter against the Rust reference NCP
  simulator over a PTY;
- shared vectors;
- `ocb_z2m_import.json`;
- a Z2M round trip: Z2M backup → zigbee-rs → Z2M `coordinator_backup.json`
  → zigpy import (14.3);
- hardware gate H11 (14.6).

#### 12.3.1 Notes from the zigbee-herdsman adapter (proposals, 2026-11-20)

Found while writing `src/adapter/zrhp` in `faronov/zigbee-herdsman` (branch
`zrhp`) against this chapter, the Rust NCP and `examples/ncp_sim.rs`. The
adapter's CI runs every vector file, the ARQ traces, link fault tests, the
adapter against the simulator, and Zigbee2MQTT 2.14.3 end to end on the
simulator over a PTY (bare metal and Docker). Each item is what the adapter
does today and a proposed change.

| # | Gap | Adapter behaviour | Proposal |
|---:|---|---|---|
| H1 | Extended PAN ID byte order in herdsman's `coordinator_backup.json` is adapter-specific, and 9.1 does not list it. The `ember` adapter writes the EZSP byte array, i.e. on-air order (its `getNetworkParameters` reverses it for display); `zstack` writes the reversed NIB value, i.e. big-endian as OCB requires. herdsman only compares `extended_pan_id` with `networkOptions.extendedPanID` byte for byte. | Treats the OCB hex as big-endian (OCB), and `extendedPanID` in the same order; on air it sends the reverse. | Add the quirk to the 9.1 table ("Z2M ember backups: EPID in on-air order") once a real ember-written file confirms it. A ZRHP host importing a herdsman file with `internal.ezspVersion` should then reverse the EPID, or ask. |
| H2 | 12.3 needs a Zigbee2MQTT change too, not only herdsman: Z2M validates `serial.adapter` against an enum in `lib/util/settings.schema.json` and types it as a union in `lib/types/api.ts`, so stock Z2M neither accepts nor compiles `adapter: zrhp`. | `scripts/zrhp/build-z2m.sh` and `docker/zrhp-z2m` add `zrhp` to the enum and the union, and make the fork the only zigbee-herdsman of the tree (pnpm override, also for zigbee-herdsman-converters). | Mention the Z2M schema patch in 12.3 "Placement". |
| H3 | USB discovery by VID/PID (12.3): `303a:1001` and the product string "USB JTAG/serial debug unit" are fixed by the ESP32 silicon for every USB-Serial-JTAG firmware, so they cannot identify a ZRHP NCP. | No USB fingerprint; `adapter: zrhp` and `port` are required. | Drop VID/PID discovery from 12.3, or define discovery as a ZRHP probe (`RESET_REQ` → `RESET_ACK`, 12.2) on Espressif ports only. |
| H4 | `EVT_DEVICE_JOINED` is emitted at the Trust Center decision, before the key exchange, while herdsman starts the interview on `deviceJoined`. | Emits `deviceJoined` on `EVT_DEVICE_AUTHORIZED` (or 5 s after the join, or at once for a secured rejoin). | Resolved in NCP 0.1.5: `EVT_DEVICE_AUTHORIZED` result 0 follows the device's first authenticated `Device_annce` (7.2), for joins through a router, for Trust Center rejoins and for legacy devices that never exchange a link key, which before got no `EVT_DEVICE_AUTHORIZED` at all. A host that waits for it should still keep a fallback timer, since an announcement can be lost. After NCP 0.1.5 a host that interviews at once also reaches a device behind a router neighbour: the NCP routes it through the parent named in the Update-Device. |
| H5 | `HOST_SINK` (7.11): GP Notifications groupcast to `0x0B84` reach the host only if the GP endpoint is in that group, which the NCP does only for groups of its own Proxy Table; `NWK_GROUP_MEMBERSHIP` is `UNSUPPORTED_COMMAND`. Proxies paired by an earlier sink (or before the NCP's own proxy saw the Pairing) are not heard. | Sends `GP_SINK_CONFIG{mode 0, group 0x0B84}` and `NWK_GROUP_MEMBERSHIP{add, 0x0B84, 242}` (tolerating `UNSUPPORTED_COMMAND`). | In `HOST_SINK`, the NCP joins endpoint 242 to `GP_SINK_CONFIG.group` (and implement `NWK_GROUP_MEMBERSHIP`). |
| H6 | Commands herdsman needs that the NCP answers `UNSUPPORTED_COMMAND`: `NWK_CHANGE_CHANNEL` (Z2M changes the channel when `channel` differs from the NCP at a `resumed` start), `DIAG_GET_NEIGHBORS`/`DIAG_GET_ROUTES` (the coordinator's Mgmt_Lqi/Mgmt_Rtg for the network map), `SEC_ADD_INSTALL_CODE`/`SEC_ADD_LINK_KEY`, `NWK_SET_TX_POWER`, `NWK_PERMIT_JOIN` with a router target. | Channel change fails with an explicit error; empty coordinator tables; install codes fall back to `TBL_PUSH` of a pinned `DEVICE` record with the derived key; permit join on one router is sent as ZDO Mgmt_Permit_Joining_req to it. | Implementation gaps (as Z10); `NWK_CHANGE_CHANNEL` first, since a Z2M configuration change triggers it. |
| H7 | Restore when the backup's coordinator IEEE differs and the NCP lacks `IEEE_REWRITABLE` (the simulator; any product without the identity item): zigpy refuses (`CannotWriteNetworkSettings`), herdsman has no such step. | Restores under the NCP's own IEEE and moves `tc_address` with it (`NODE.flags` bit0 clear), with a warning; herdsman then updates the coordinator's IEEE in its database. | Say in 9.4 rule 7 what a host without a refusal path does. |
| H8 | herdsman adds no NWK margin itself (zigpy adds 10 000), and its backups carry no TCLK counter unless the adapter writes `metadata.internal.network`. | `nwk_margin = 10 000`; APS 10 000 when the file has a TCLK counter **or** `stack_specific.zigbee_rs.aps_frame_counter_limit`, 2²⁰ otherwise (Z5). The adapter's own backups carry `internal.network.tc_link_key` (herdsman's pass-through of unknown `internal` keys, part of the fork). | Fold into 9.4 rule 6. |
| H9 | Native USB re-enumeration after an NCP reset changes the device node; a Docker `--device` mapping does not follow it. | Reopens the port by path for the resume budget (20 s), then reports `disconnected` (Z2M stops; a container restart policy recovers). | Add to 11.3: hosts in containers map `/dev/serial/by-id` paths and expect a restart after an NCP reset. |
| H10 | The response budget of Z1 also matters for herdsman (many parallel requests from Z2M at start). | Same 1 024-byte per-endpoint budget as the zigpy library. | As Z1. |
| H11 | `NWK_GROUP_MEMBERSHIP` (ncp-host-gaps) has no read operation, and OCB backups carry no coordinator group memberships. herdsman sends genGroups `view`/`getMembership` to the coordinator, and a restore (or a stale NV table after a host-side database reset) leaves memberships the host cannot see. | Answers genGroups `add`/`remove`/`removeAll` to the coordinator from `NWK_GROUP_MEMBERSHIP` statuses (`NO_SPACE` → ZCL `INSUFFICIENT_SPACE`); `view`/`getMembership` get no answer. Replays groups 0, 901 (endpoint 1), `0x0B84` (endpoint 242) and the groups it added, at every start and resume. | Add `op 4 list` (`u8 ep` → `u8 n, n×u16 group`), or include the APS group table in the export (`GROUP` record) so restores and host database resets keep it. |
| H12 | Channel change timing in herdsman: `Controller.changeChannel` broadcasts Mgmt_NWK_Update_req itself (disableResponse) and then waits 12 s; with `NWK_CHANGE_CHANNEL` the adapter also waits for `EVT_CHANNEL_CHANGED` (9 s), about 21 s in total. | Maps the broadcast to `NWK_CHANGE_CHANNEL`, waits for `EVT_CHANNEL_CHANGED` with the request TID (configurable, 20 s), fails if the radio stayed on the old channel; if no event comes but `NWK_GET_INFO` shows the new channel, it succeeds. | None for the NCP; for 7.4: say whether `EVT_CHANNEL_CHANGED` is also sent when the requested channel is the current one ("completes at once"). |
| H13 | `SYS_ECHO` data is limited to 64 bytes, so echo cannot exercise the response budget of capability 19 with large responses. | Load tests use many 64-byte echoes. | None; optionally allow 255 bytes for host conformance tests. |

After `ncp-host-gaps` (host-tested): H5, `NWK_GROUP_MEMBERSHIP{add, 0x0B84,
242}` is accepted (the NCP itself does not yet join 242 to
`GP_SINK_CONFIG.group` in `HOST_SINK`). H6: `NWK_CHANGE_CHANNEL`,
`DIAG_GET_NEIGHBORS` / `DIAG_GET_ROUTES` and `SEC_ADD_INSTALL_CODE` /
`SEC_ADD_LINK_KEY` (type 1) are implemented. `NWK_SET_TX_POWER` is
implemented on the ESP32 NCPs (`ncp-hub-gaps`, host-tested).
`NWK_PERMIT_JOIN` with a router target is still `UNSUPPORTED_COMMAND`.
H10: use capacity 19, as in Z1.

After `ncp-groups-h11` (host-tested; no hardware run yet): H11 takes the
second proposal. The NCP serves table `0x0D` (`APS_GROUP` records,
read-only) with `TBL_READ` and `TBL_STATS` (8.5), exports the group table
with `BKP_EXPORT_BEGIN` flags bit3, and restores it at `COMMIT` with the
9.4 rule 8 bounds; capability bit 24 and capacity 9 `group_table`
advertise it. There is no `op 4 list`: the adapter can answer genGroups
`view`/`getMembership` for an endpoint by filtering one `TBL_READ` pass
(at most 16 groups, two pages), keep the records under
`stack_specific.zigbee_rs.aps_group_table` (9.2), and reconcile its replay
list against them at start. Adapter side still open.

### 12.4 Embedded hub (`faronov/zigbee-rs-hub`, ESP32-S3)

This section is the hub's design as the protocol sees it. The hub's own
repository documents what it implements today and on which hardware.

**Placement and stack.**

- The hub is a **standalone host**. It runs on the S3 of the Thread BR board
  and speaks ZRHP over the board UART (11.5).
- It uses `zigbee-zrhp` with `std` on esp-idf-svc (FreeRTOS threads,
  `esp_timer`, UART driver with IRAM ISR or UHCI).
- It holds the ZCL/device logic and the host store. Store: raw-flash
  journal partition (3.4).
- Its user-facing interface is the hub's own WebSocket JSON API, a
  hub-level interface outside ZRHP.

**Partitions** (decision N9; full tables in 3.4). The hub detects the S3
flash size at boot:

- **8 MB (product):** hub app ×2 at 3 MiB with A/B OTA; `hubdata` 1 920 KiB.
- **4 MB (development):** one 2 944 KiB hub app slot, no OTA; one 1 MiB
  `hubdata` partition with the host store journal (128 KiB), configuration
  (32 KiB) and the declarative converter database (2 × 256 KiB, active +
  staged).
- **No NCP image partition.** NCP rollback is on the H2's A/B slots
  (8.9, decision N6 amended 2026-11-18).

**H2 layouts** (8.9): two application slots + `zbnv`.

| H2 flash | ota_0 | ota_1 | `zbnv` |
|---|---|---|---|
| 4 MB | 0x10000, 1.875 MiB | 0x1F0000, 1.875 MiB | 0x3D0000, 192 KiB |
| 2 MB | 0x10000, 896 KiB | 0xF0000, 896 KiB | 0x1D0000, 192 KiB |

**Behaviour.**

| Area | Behaviour |
|---|---|
| Profile | Embedded (3.3): RX window 8, LOG credit 0 by default |
| Paging | `HOST_TABLES` set; standalone until the NCP cache fills (8.1) |
| GP | `NCP_SINK` with the hub as GP shadow (`host_caps` bit3), security level 0x00 |
| Sleepy devices | `host_caps` bit4 when the NCP announces capability bit 25: on `EVT_CHILD_POLL` the hub marks the device awake and flushes its held frames (7.2, "Child poll events") |
| Install codes | With capability bit 27: each pending code's derived key as `SEC_SET_INSTALL_KEY` with its remaining lifetime, replayed after an NCP restart; an install-codes-only permit join sets `NWK_PERMIT_JOIN` flags bit1 (7.5) |
| PTA | `coex_enable` follows the hub's Wi-Fi state (decision N7), re-applied in resume |
| NCP images | None on the S3. Updates are streamed into `FW_*`; rollback is the H2's A/B slots and bootloader (decision N6, amended 2026-11-18). H2 flash size from `SYS_GET_INFO.flash_size` (decision N4). |
| Resume | Seamless (12.1 steps). The hub owns EN/BOOT, so after the resume budget it can reset the NCP itself. A ROM-path reflash happens only on an explicit operator request with a supplied image (11.5). |
| Backup | Binary records (9.3) in the hub store. OCB JSON is optional: streamed on request through the hub API, or converted by a desktop tool. |

---

## 13. Security of the host link

**Threat model (v1).**

- The serial link and the host are **trusted**, as with EZSP, ZNP, ZBOSS
  and deCONZ. ZRHP has no network transport, so its attack surface is
  physical (USB/UART access).
- **Embedded hub.** On the Thread BR board, the S3 hub's network exposure
  (Wi-Fi/Ethernet, its WebSocket JSON API) is a hub-level concern. A
  compromised hub has the full power of a ZRHP host.
- An attacker with access to the USB/UART link or the host already
  controls the network. They can read keys through backup, send any frame
  and reflash the NCP.
- ZRHP v1 defends against:
  - accidental corruption (CRC, 5.14);
  - stale or replayed frames from earlier sessions (epoch, cookies);
  - confused-deputy mistakes: an accidental factory reset needs a confirm
    word, firmware must be signed, and a restore is atomic.

Controls:

- **Key export** (decision 3).
  - Network and link keys are readable only with capability bit 4. It is
    **on by default** in the ESP32 NCP product, so HA backups are complete.
  - `SEC_LOCK_KEY_EXPORT` locks it until the next reboot (7.5). A host can
    drop the privilege after its backup and re-apply the lock on every
    resume.
  - A product may still build the capability out; backups then become
    incomplete (9.5).
- **NCP firmware updates** must pass the product's signature policy (MCUboot
  TLV verification, reused from the ESP32 product's signed OTA). Downgrades
  are refused unless the build is a development build.
- **Factory reset** (`SYS_RESET` mode 2) needs the confirm word. Restore
  needs an explicit `BEGIN`/`COMMIT` and keeps the old state until the
  commit.
- **Reset lines.** The USJ DTR/RTS reset (kept enabled, decision 6) and
  the BR board's EN/BOOT lines are physical-access-equivalent capabilities.
  The ROM path writes only signed images when secure boot is on, and never
  touches `zbnv` (11.5).
- **Unsecured GPDs** (decision N1). Level-0 GPDs are accepted for zigpy
  compatibility. Their commands are not authenticated: the duplicate filter
  stops replays only within 2 s, and spoofing within radio range is
  possible. Deployments that need authenticated switches set
  `security_level` 2 or 3 with `GP_SINK_CONFIG`.
- **Never logged:** keys, install codes and frame counters above debug
  level. `EVT_LOG_RECORD` must not contain key material at any level.

**Future authenticated link** (capability bit 13, reserved):

- The RESET handshake would carry an ephemeral X25519 exchange,
  authenticated by a pairing code printed on the device or by a host-pinned
  NCP public key.
- That would derive per-direction AES-128-CCM keys.
- `ctrl` would gain a `SEC` flag (taken from reserved type space), followed
  by an 8-byte MIC and a 32-bit nonce counter.
- The CRC would remain as the outer integrity check, so noise handling is
  unchanged.
- This design follows the optional CPC security model. It is not part of v1.

---

## 14. Test plan

### 14.1 Shared vectors (all implementations)

`host-protocol-vectors/`:

| File | Contents | Must pass |
|---|---|---|
| `crc32c.json` | Check value + edge inputs | Rust, Go, Python, TypeScript |
| `cobs.json` | Empty, zeros, 254/255 runs, max frame | Encode **and** decode |
| `link_frames.json` | RESET_REQ/ACK, DATA (single, batched, RETX\|POLL), ACK, NAK (gap, CRC), credits, keepalive, REJECT, max payload; epoch derivation | Build byte-exact and parse back to fields |
| `messages.json` | NEGOTIATE, NCP_READY, APS request (plain, source-routed), accept/BUSY, confirm, indication, permit join, joined, route record, install code (+ derived key), install key (`SEC_SET_INSTALL_KEY` add, remove, `NO_SPACE`), install-codes-only permit join, FC checkpoint, `EVT_CHILD_POLL` (Frame Pending known and unknown), TBL lookup/writeback, `SEC_LOCK_KEY_EXPORT`, `SYS_SET_UART`, UTF-8 `EVT_LOG_RECORD`, `GP_SINK_CONFIG` (zigpy profile), `GP_SINK_COMMISSIONING`, `EVT_GP_COMMISSIONED` with `R_GP_SINK`, `EVT_GP_FRAME` | Build and parse |
| `arq_scenarios.json` | Timed receiver and sender traces (5.9) | State machine with a virtual clock emits exactly the expected frames |
| `ocb_roundtrip.json` | OCB → records → NCP model (global APS counter) → export → OCB, restore message bytes | Host converters (Go, Python, TypeScript, Rust hub) byte- and JSON-equal |
| `ocb_z2m_import.json` | Z2M-style backup (unpadded hex, `date`, no TCLK counter) → records with `aps_margin = 2²⁰` | Same |
| `ezsp_hashed_tclk.json` | EZSP hashed-TCLK keys for both EUI64 byte orders; the on-air column is the derivation (GSDK source, 7.5) | NCP derivation (`zigbee-aps` test); hardware confirmation by gate H5 |

`generate.py --check` fails if a committed JSON file differs from the
generator output; CI runs it. Implementations load the JSON files directly;
they do not copy values. The Rust reference (`zigbee-zrhp/tests/`) drives
every file byte-exact.

### 14.2 Link conformance and property tests (Rust reference first)

1. Every scenario in `arq_scenarios.json`.
2. Additional normative cases:
   - window full;
   - `seq` wrap 255 → 0;
   - `ep_seq` wrap with credits;
   - duplicate behind the window;
   - REJECT `NO_CREDIT` and `WINDOW_VIOLATION`;
   - retry exhausted → reset;
   - simultaneous `RESET_REQ`;
   - stale-epoch frames after a reset;
   - peer restarted vs resync;
   - BULK loss not delaying ZIGBEE delivery (HOL test);
   - anti-starvation;
   - keepalive credit repair;
   - a minimum host (`rx_window` 4, LOG credit 0, BULK credit 1) receiving
     a storm of 1 000 indications with no loss beyond explicit counters;
   - `SYS_SET_UART` switch and automatic revert after 3 s without frames.
3. Property tests with seeded randomness, run in both directions:
   - for any interleaving of bit flips, byte drops, inserted `0x00`,
     duplicated chunks and stalls up to `link_timeout_ms`, every accepted
     message is delivered exactly once, in per-endpoint order;
   - no message is delivered from a frame whose CRC failed;
   - every non-delivered message is reported with an explicit status;
   - memory stays within the configured bounds.
4. Fuzzing (`cargo fuzz`) of the COBS decoder, frame parser, message parser
   and record parser. No panics, and bounded work per input byte.

### 14.3 Message-layer and host conformance (Rust, Go, Python)

- Round-trip every command and event layout. Unknown trailing bytes are
  ignored and missing trailing fields get their defaults (6.6).
- Unknown `msg_id` ⇒ `UNSUPPORTED_COMMAND`; wrong endpoint ⇒
  `WRONG_ENDPOINT`; malformed batch ⇒ `EVT_PROTOCOL_ERROR`.
- Retry cache semantics (6.5).
- OCB import vectors from real-world samples:
  - a zigpy-bellows export;
  - a zigpy-znp export with `tclk_seed`;
  - a zigpy-deconz export with the 2³⁰ counter;
  - a Z2M export with short NWK strings and `date`;
  - the OCB repository sample `z2m-sample-1.json` [OCB].

  Each must convert to the expected records, and back to JSON accepted by
  `zigpy.backups.NetworkBackup.from_dict` with `is_compatible_with(original)`
  true.
- A zigpy-level test runs `zigpy.application` tests against a simulated
  NCP: the Rust reference NCP model (`std`) behind a PTY. It covers:
  - **Seamless resume** (12.1): an NCP restart with an unchanged NIB
    resumes without `connection_lost`; a changed EPID or `table_epoch`
    raises it; a raised key sequence is adopted.
  - **GP shadow** (7.11): an NCP-commissioned GPD becomes a zigpy
    `GreenPowerDevice` with one pairing on air. zigpy's Pairing, Proxy
    Commissioning Mode, Response and alias `Device_annce` are swallowed.
    `EVT_GP_FRAME` packets pass zigpy's counter checks. Import of
    existing zigpy GP devices sends nothing on air. A level-0 GPD
    (FlowerX-GP-like Multi-Cluster Reporting) commissions and reports
    with `security_level = 0x00`. Run against stock zigpy and against the
    `faronov/zigpy` fork with the sink-on-radio hook.
  - **Sidecar rollback:** restoring an older `zigbee_zrhp.db` triggers the
    full writeback through `host_max_rev`.
  - **Key-export lock:** with the lock set, a backup is reported
    incomplete.
  - **ZDO to the coordinator itself:** answered locally, never sent.
- **zigbee-herdsman** (12.3): adapter unit tests against the same simulator;
  the start-result rules (resumed / restored / reset); a Z2M
  `coordinator_backup.json` round trip including `stack_specific.zigbee_rs`
  pass-through, which is part of the fork.
- **Embedded host:** the hub's ZRHP layer runs the vectors and the ARQ traces
  on the host (`std`). The same code on the S3 is exercised by gate H12.

### 14.4 Noise-injection bench (todo `coord-proto-bench`)

A host-side harness sits between two endpoints, over a PTY pair or a real
UART loopback through a USB-UART bridge, and injects:

- a BER from 1e-7 to 1e-3;
- burst garbage;
- byte drops;
- `0x00` insertion;
- chunk duplication;
- RTS stalls;
- USB disconnect/reconnect;
- host process kill and restart;
- **UART without flow control** with a simulated receiver stall (flash
  erase of 15–400 ms on either side), to prove the DMA/IRAM RX requirement
  of 4.1.

It drives 1000 simulated devices of traffic (reports at 1/10 s and 1/60 s,
plus join/announce storms) and reports:

- goodput;
- p50/p99/p999 message latency per endpoint;
- recovery time after a fault;
- counter consistency, i.e. that every drop was reported.

The same bench runs ASH and ZBOSS LL implementations to compare against the
prior art (a requirement of the original protocol decision). Exit
criteria for v1:

- zero undelivered-without-status messages;
- zero duplicate deliveries;
- p99 ZIGBEE latency < 20 ms at BER 1e-5 on 921 600 baud.

### 14.5 Simulation (mcuemu)

[mcuemu] has no ESP32-H2/C6 chip model yet; only register headers and the
RISC-V groundwork exist. Its nRF52840 model has UARTE, RADIO, RNG and NVMC,
and its EFR32MG21 model runs zigbee-rs images. The protocol and NCP app are
platform-independent, so the simulation plan is:

1. Build the NCP app for the nRF52840 mcuemu target with a UARTE transport.
2. Attach its UART to the host reference through mcuemu `tcp:` sinks. This
   is simulator plumbing, not a ZRHP transport.
3. Put zigbee-rs and vendor end devices (TLSR8258, EFR32MG21) on the shared
   radio medium.
4. Script these scenarios:
   - formation, joins and interview through zigpy;
   - an NCP reset in the middle of traffic;
   - a restore followed by device continuity;
   - a power cut during `BKP_RESTORE_COMMIT`, which needs a flash
     fault/power-cut model for the nRF NVMC (it exists for CC2530 only
     today).
5. UART noise injection needs a corruption option on mcuemu `links`.

This is simulation-level evidence, not hardware evidence.

### 14.6 Hardware gates

No gate is recorded as passed in full. Parts have been run in the lab (see
[`apps/ncp-coordinator/README.md`](https://github.com/faronov/zigbee-rs/blob/master/apps/ncp-coordinator/README.md)
and the platform guides): H4 in part (NCP resets with forward-only frame
counters on the ESP32-H2, the nRF52840 and the EFR32MG24), H6 in part (an
A/B update with trial, confirm and rollback on the Thread BR H2; signed
images and the trial-window expiry not run), H8 in part (as noted in its row) and
IK1 in part (a zigbee-rs router with the public example install code through
an nRF52840 NCP; no commercial install-code device).

| Gate | Evidence required |
|---|---|
| H1 | USJ throughput and latency on H2 and C6 with the Linux and macOS CDC drivers. Host-absent behaviour (no blocking, counters). Re-enumeration identity (VID/PID/serial). DTR/RTS transitions with pyserial and Go serial. |
| H2 | H2 UART maximum stable baud with RTS/CTS through a USB-UART bridge. |
| H3 | Formation, then 30+ real devices joining, interviewing and reporting via zigpy (HA) and the Go hub, with sniffer captures. |
| H4 | NCP reboot under load: no frame-counter reuse (sniffer: NWK counter strictly increasing across the reboot). Host reboot: network keeps running and queued indications are reported. |
| H5 | **Hashed-TCLK hardware verification** (decision 8): read a device's derived TCLK from a real EmberZNet coordinator (EZSP key export of a device that completed a TCLK update, or the key a zigbee-rs end device holds after joining it) and compare it with `SEC_DERIVE_EZSP_KEY` for that network's `hashed_tclk`. The on-air byte order is taken from the GSDK source (7.5); this gate confirms it on hardware. Then migrate EmberZNet → zigbee-rs NCP → EmberZNet with real devices, checking APS-secured exchanges (Verify-Key, network-key rotation) with a hashed-key device after each move. |
| H6 | NCP firmware update with trial boot, confirm, rollback and retained network state. |
| H7 | 24 h soak with noise injection on the UART variant (921 600, RTS/CTS). |
| H8 | **Thread BR board UART:** 921 600 (default) and 2 000 000 with RTS/CTS on R19/R20, and the 460 800 fallback without flow control, with both chips writing flash (`rx_overflow = 0`) under the real NCP and hub (R18–R20 fitting and an RX-stall test through the phase-0 bridge passed on 2026-11-19, 11.5; the real NCP with the H2 writing flash through the phase-0 bridge passed on 2026-11-20, 11.5; the real hub with the S3 writing flash is still open). Identify the H2 module's flash size (2 MB or 4 MB) via JEDEC ID, and check the NCP's layout-mismatch refusal. ROM-path recovery via S3 GPIO7/8 with `zbnv` preserved. |
| PTA1 | **PTA coexistence** (formerly H9; renamed because 12.3.1 uses H9 for a herdsman note): Zigbee PER and latency with S3 Wi-Fi under load, coexistence off and on. The hub's automatic enable/disable follows Wi-Fi up/down, including Ethernet-only. GP TempMaster reply behaviour with grant denied. The fail-closed OS adapter (11.5) records no fault on the production path: `coex_adapter_faults` (`0x0223`) stays 0 with coexistence on. |
| H10 | **GP combo on the NCP:** direct and proxy-tunnelled commissioning into the NCP sink with zigpy as shadow, including an unsecured (level-0) FlowerX GP / BGT1 GP; a bidirectional GPD with the NCP as its own TempMaster; Sink Table across an NCP reboot (seamless resume) and across backup/restore. |
| H11 | **Z2M end to end:** zigbee-herdsman adapter with 10+ real devices; Z2M backup → restore on a fresh NCP. |
| H12 | **Embedded hub:** S3 hub with a synthetic 2 000-device store (PSRAM budget of 3.4), paging forced by a reduced NCP cache, power cuts during writebacks, store journal recovery. Candidate NCP image that fails its trial (no `FW_CONFIRM`) → the H2 bootloader returns to the previous slot, network state retained; an image larger than the H2 slot refused with `TOO_LARGE` before any erase. Hub app within its slot (3 MiB on 8 MB, 2 944 KiB on the 4 MB development layout). |
| IK1 | **Install-code admission keys** (capability bit 27): a real device with a printed install code joins with `SEC_SET_INSTALL_KEY` (directly and through a router), the sniffer showing the Transport-Key under the install-code key-transport key and no well-known key on air; Request-Key/Verify-Key completes and the entry is dropped; a retried join after a factory reset reuses the entry; an install-codes-only window refuses a device without an entry; entries replayed by the host after an NCP reset. |

---

## 15. Implementation work and validation gates

| Step | Work | Depends on | Validation level reachable without hardware |
|---|---|---|---|
| 1 | `zigbee-zrhp`: COBS, CRC-32C, frame codec, sessions, ARQ, credits, scheduler, message/record codecs (`no_std`; `alloc`/`std` features); wire `generate.py --check` into CI | this spec | Host-tested, vectors, fuzz, property tests |
| 2 | Runtime: **global APS outgoing counter** with reservation, journal format version and migration (8.4) | existing runtime | Host-tested, including migration and power-cut tests |
| 3 | Runtime: coordinator event surface, raw APS passthrough for host endpoints, dynamic host endpoints, RSSI/last hop, APS queue with confirms, per-send source routes, ZDO forwarding/TSN rules, no-loopback guard | existing runtime | Host-tested with `MockMac` and `examples/mock-coordinator` |
| 4 | Runtime/persistence: FC checkpoint hook and floors; IEEE override; atomic restore transaction; snapshot export; TC-device cache with writeback/eviction, `host_acked_rev`, streamed TC-journal snapshots (256 entries); child journal with 1 024-byte slots (64 children); key-export lock | 2 | Host-tested with journal fault injection |
| 5 | Runtime: EZSP hashed-TCLK derivation (HMAC-MMO over the on-air EUI-64, per the GSDK source), cached with origin 4, root persisted with the TC table | 4 | Host-tested against the vectors; hardware confirmation is H5 |
| 6 | GP: NCP-sink mode surface (`EVT_GP_*`, `GP_*` commands, `R_GP_SINK` codec), sink table size as a product parameter (16), host-sink mode local-proxy hand-off | GP sink on master | Host-tested with zigpy golden vectors |
| 7 | MAC/HAL: H2/C6 UART transport with UHCI RX DMA and optional RTS/CTS; USJ non-blocking pump; PTA follower in the ESP MAC | — | Host/unit tests, builds; hardware gates H1, H2, H8, PTA1 |
| 8 | `apps/ncp-coordinator` over `TrustCenterCoordinatorApp` + GP combo | 1–6 | Host-tested against the Rust reference host over an in-memory pipe |
| 9 | `products/esp32-zigbee-ncp`: 2 MB and 4 MB layouts (8.9), NV journals, identity, transport features (`transport-usj`, `transport-uart`), boards (H2 devkit, Thread BR H2 side), signed update, size report | 7, 8 | Builds, post-link layout checks, size budget |
| 10 | Hosts: `zigpy-zrhp` (Python, under `faronov`) plus the sink-on-radio hook in the `faronov/zigpy` fork (no upstream PR; upstreaming later, with user approval), Go `adapter/zrhp` (+ margin 10 000), zigbee-herdsman fork with `zrhp` (TypeScript, plus the backup pass-through), embedded `faronov/zigbee-rs-hub` (Rust, S3) | 1 vectors | Host-tested vs vectors and the simulated NCP |
| 11 | Noise bench (14.4), mcuemu scenario (14.5) | 1, 8 | Simulation |
| 12 | Hardware gates H1–H8, H10–H12 and PTA1 (14.6) | 9, 10 | Lab, then production-path evidence |

Nothing should claim more than "lab-tested" until gates H1–H4 pass.
[Coordinator & Router](coordinator-router.md) lists the level of each
coordinator image.

---

## 16. Decisions (2026-11-18) and new open questions

The user answered all 14 open questions of the 2026-11-15 draft and added
two requirements. Each decision is applied in the sections listed.

| # | Decision | Applied in |
|---:|---|---|
| 1 | Name **ZRHP**; the endpoint and message-ID allocation of 6.7 is **final**. | 3.2, 5.10, 6.7 |
| 2 | **One reserved global outgoing APS counter**, as in EmberZNet. Includes the runtime change, migration from per-key counters and backup mapping. Host table paging carries no outgoing-counter state. | 3.1, 8.3, 8.4, 9.2, 9.3, 15 |
| 3 | **`KEY_EXPORT` on by default** in the ESP32 NCP product, with `SEC_LOCK_KEY_EXPORT` locking it until the next reboot. | 7.1, 7.5, 12.1, 13 |
| 4 | zigpy host store is a **sidecar SQLite** next to `zigbee.db`. **Standalone by default**; paging starts automatically above the NCP cache capacity. | 8.1, 8.8, 12.1 |
| 5 | NCP reboot in zigpy: **seamless resume** inside the library, with `connection_lost` only when the state cannot be reconciled. | 5.11, 8.7, 12.1 |
| 6 | USJ DTR/RTS reset **stays enabled**. | 11.3, 13 |
| 7 | Transports: **USB-Serial-JTAG and UART with RTS/CTS** from the start, UART default **921 600**. | 4.1, 4.4, 11.4 |
| 8 | **EZSP hashed TCLK in v1**, with a real ZBT-1 verification step. | 7.5, 9.6, 14.1, gate H5 |
| 9 | H2 capacities: link-key cache **256**, address-map cache **512**. `max_children` = 64 and journal sizes calculated from the H2 RAM/flash budget. | 8.9 |
| 10 | **ZDO loopback dropped** from v1 (capability 11 reserved). | 1, 6.6, 7.4 |
| 11 | **GP combo sink on the NCP** in v1, with sink events, Sink Table exposure and zigpy shadow-sink rules (no double pairing). | 3.1, 7.11, 9.2, 9.3, 12 |
| 12 | LOG endpoint carries **UTF-8 text**. | 7.10 |
| 13 | Go hub `FrameCounterRestoreMargin` **2 500 → 10 000**. This is a required change in the Go repository; this document does not edit it. | 9.4, 12.2 |
| 14 | **zigbee-herdsman / Z2M adapter in scope.** | 9.1, 9.6, 12.3, 14.3, gate H11 |
| R1 | **Embedded host** from the start: Rust hub `faronov/zigbee-rs-hub` on the ESP32-S3 of the Espressif Thread BR / Zigbee GW board, using the shared crate `zigbee-zrhp`. Covers host profiles, minimum host buffers, BR-board UART, ROM-path NCP update and PTA. | 1 (G9), 3.2–3.4, 4.1, 4.4, 11.5, 12.4, gates H8, PTA1, H12 |
| R2 | **No network transport in ZRHP** (USJ and UART only). The S3 hub's WebSocket JSON API is hub-level and out of scope. | Header, 1, 3.2, 4, 13 |

**Answers to the follow-up questions** (same day):

| # | Decision | Applied in |
|---:|---|---|
| N1 | NCP GP sink `gpsSecurityLevel` = **0x00** (zigpy-compatible): unsecured GPDs such as FlowerX GP / BGT1 GP are accepted. | 7.11, 12.4, 13, 14.3, H10, `messages.json` (`gp_sink_config_zigpy`) |
| N2 | The **"sink on radio" hook** and all zigpy / `zigpy-zrhp` work live in **our fork** (`faronov/zigpy`, `faronov/zigpy-zrhp`). No upstream zigpy PR for now; upstreaming is a later step that needs the user's approval. The Go hub and zigbee-herdsman move to `NCP_SINK` later; v1 keeps `HOST_SINK` there (roadmap). | 3, 7.11, 12.2, 12.3, 14.3, 15 |
| N3 | **No derived TCLKs** for new networks: random per-device TCLKs only. Hashed mode exists only for EZSP migration. | 7.5 |
| N4 | BR board UART: **460 800 without flow control** by default (UART part superseded by N10, 2026-11-19), DMA/IRAM RX mandatory; RTS/CTS via R19/R20 documented as an optional board mod. H2 module flash size unknown: both 2 MB/4 MB partition tables kept, size detected at runtime (checked when the board is on hwlab). | 11.5, 8.9, H8 |
| N5 | zigbee-herdsman: **maintained fork**, no upstream PR plan for v1. | 3, 12.3, 15 |
| N6 | ~~The S3 stores known-good + candidate NCP images, with rollback through the H2 ROM bootloader.~~ **Amended 2026-11-18:** rollback lives on the **H2**: A/B application slots on the H2 flash, `FW_*` writes the inactive slot, trial boot, host `FW_CONFIRM`, H2 bootloader rollback of an unconfirmed image. The S3 stores **no** NCP images. The H2 ROM-bootloader path is a manual/development recovery path with an operator-supplied image. | 7.9, 8.9, 11.5, 12.4, H12 |
| N7 | PTA **disabled by default**; the hub enables it automatically while Wi-Fi is active (off with Ethernet-only). | 7.1, 11.5, 12.4, PTA1 |
| N8 | USB identity: **keep Espressif's VID/PID**. | 4.3, 11.3, H1 |
| N9 | (2026-11-18, amended 2026-11-20) S3 flash: **detect 4 MB / 8 MB at boot, one partition table per size.** 8 MB is the product: hub app ×2 at 3 MiB (A/B OTA) + `hubdata` 1 920 KiB. 4 MB samples: development layout, one 2 944 KiB app slot without OTA + 1 MiB `hubdata` (host store, configuration, declarative converter database); no 1.5 MiB app target (superseded). No NCP image partition. | 3.4, 12.4, H12 |
| N10 | (2026-11-19, proposal) BR board UART: **921 600 with RTS/CTS** on the reserved links R19/R20 by default (verified fitted; RX stalls lose nothing with flow control and lose data without it at every rate), 2 000 000 allowed, 460 800 without flow control as the fallback. Supersedes the UART part of N4. | 4.1, 4.4, 11.5, H8 |
| N11 | (2026-12-08, measured on the lab unit, 11.6) SONOFF ZBBridge-PR2: **RTS/CTS on the spare lines** S3 GPIO15 → H2 GPIO12 (H2 CTS) and H2 GPIO11 → S3 GPIO16 (S3 CTS). The NCP image (`zbbridge-pr2`) starts at 921 600 with RTS/CTS like the BR board's and reports board `sonoff-zbbridge-pr2`; the hub raises the rate with `SYS_SET_UART` (1 500 000 added to the H2's RTS/CTS rates) and falls back to 460 800 without flow control for older images. | 4.1, 7.1, 11.6 |

**Open questions.** None block the start of implementation. The remaining
unknowns are hardware facts tracked as gates:

- the USJ VID/PID and serial-number behaviour on H2/C6 (H1);
- the H2 UART maximum rate (H2);
- the EZSP hashed-TCLK hardware key match (H5; the byte order is taken from
  the GSDK source);
- the BR board's UART under real flash-write load (H8; the flash variant and the R18–R20 fitting are known since 2026-11-18/19);
- PTA behaviour under Wi-Fi load (PTA1).

## 17. References

- [OCB] Open ZigBee Coordinator Backup format,
  <https://github.com/zigpy/open-coordinator-backup> (README, `samples/`).
- [zigpy] `zigpy/application.py`, `zigpy/backups.py`, `zigpy/state.py`,
  `zigpy/types/named.py`, <https://github.com/zigpy/zigpy> (branch `dev`).
- [bellows] `bellows/ash.py`, `bellows/ezsp/protocol.py`,
  `bellows/zigbee/application.py` (`load_network_info`,
  `write_network_info`), `bellows/zigbee/util.py` (`zha_security`, hashed
  TCLK), <https://github.com/zigpy/bellows>.
- [zigpy-znp] `zigpy_znp/api.py`, `zigpy_znp/frames.py`,
  `zigpy_znp/znp/security.py` (TCLK seed, `read_hashed_link_keys`),
  <https://github.com/zigpy/zigpy-znp>.
- [zigpy-deconz] `zigpy_deconz/zigbee/application.py`,
  <https://github.com/zigpy/zigpy-deconz>.
- [zigpy-zboss] `zigpy_zboss/frames.py`, `uart.py`, `zigbee/application.py`,
  <https://github.com/kardia-as/zigpy-zboss>.
- [UG101] Silicon Labs, *UART-EZSP Gateway Protocol Reference (ASH)*,
  <https://www.silabs.com/documents/public/user-guides/ug101-uart-gateway-protocol-reference.pdf>.
- [UG100] Silicon Labs, *EZSP Reference Guide*, protocol format,
  <https://docs.silabs.com/zigbee/8.2.0/sisdk-ezsp-reference-guide/03-protocol-format>.
- [SWRA198] Texas Instruments, *Z-Stack Monitor and Test API*.
- [deCONZ] dresden elektronik, *deCONZ Serial Protocol* v1.22,
  <https://deconz.phoscon.de/raspbian/deCONZ-Serial-Protocol_en_1.22.pdf>.
- [Spinel] OpenThread Spinel specification, `core/intro-frames.md`,
  `core/appendix-framing.md`, <https://github.com/openthread/spinel-spec>.
- [CPC] Silicon Labs Co-Processor Communication,
  <https://docs.silabs.com/gecko-platform/5.2.0/platform-cpc-overview/>,
  <https://github.com/SiliconLabs/cpc-daemon>.
- [COBS] S. Cheshire, M. Baker, "Consistent Overhead Byte Stuffing",
  IEEE/ACM Transactions on Networking 7(2), 1999.
- [Koopman] P. Koopman, CRC polynomial zoo, CRC-32C `0x8f6e37a0`,
  <https://users.ece.cmu.edu/~koopman/crc/c32/0x8f6e37a0_len.txt>.
- [RFC6298] *Computing TCP's Retransmission Timer*.
- [ESP-TRM] Espressif, ESP32-H2 and ESP32-C6 Technical Reference Manuals
  (USB Serial/JTAG controller, UART).
- [IDF-USJ] ESP-IDF, *USB Serial/JTAG Controller Console*,
  <https://docs.espressif.com/projects/esp-idf/en/latest/esp32h2/api-guides/usb-serial-jtag-console.html>.
- [esptool] `esptool/reset.py` (`USBJTAGSerialReset`, `HardReset`),
  <https://github.com/espressif/esptool>.
- [esp-hal] `esp-hal` USB-Serial-JTAG driver and issues #6587, #6787, #5799,
  <https://github.com/esp-rs/esp-hal>.
- [asukiaaa] Throughput measurement of the C3/S3 built-in USB,
  <https://asukiaaa.blogspot.com/2023/02/esp32-c3-s3-builtin-usb-can-send-700kbps.html>
  (single source, different chips).
- [ESP-TBR-HW] Espressif, ESP Thread Border Router SDK, *Hardware
  Platforms* (board features, host-to-RCP GPIO allocation, PTA, USB ports),
  <https://docs.espressif.com/projects/esp-thread-br/en/latest/hardware_platforms.html>.
- [ESP-TBR-SCH] Espressif, *ESP Thread Border Router/Zigbee Gateway Board
  schematic* v1.3 ("Interface" sheet: R14–R20, PTA R21–R24),
  <https://dl.espressif.com/dl/schematics/esp_thread_br_zigbee_gw_schematics_v1.3.pdf>.
- [ESP-TBR-RCP] Espressif, *RCP Update Mechanism*,
  <https://docs.espressif.com/projects/esp-thread-br/en/latest/dev-guide/rcp_update.html>.
- [Silabs-HLK] Silicon Labs community, *Hashed Link Keys* (AES HMAC of the
  EUI64 with the TC master key), <https://community.silabs.com/s/article/hashed-link-keys>.
- [herdsman] zigbee-herdsman `src/adapter/adapter.ts`, `src/adapter/events.ts`,
  `src/adapter/tstype.ts`, `src/utils/backup.ts`,
  <https://github.com/Koenkk/zigbee-herdsman>.
- [zigpy-zgp] zigpy `zigpy/zgp/manager.py` and `application.py`
  (`gp_packet_received`), <https://github.com/zigpy/zigpy> (branch `dev`).
- [ESP32-H2-MINI-1] Espressif module datasheet (2 MB / 4 MB in-package flash
  variants).
- [mcuemu] Local emulator `~/mcuemu`, `docs/esp32-riscv.md`,
  `docs/system-config.md`.
- zigbee-rs: `zigbee-bdb/src/security_persistence.rs`
  (`FRAME_COUNTER_RESERVATION_SIZE`), `zigbee-bdb/src/trust_center.rs`,
  `zigbee-runtime/src/trust_center_runtime.rs`,
  `zigbee-aps/src/apsde.rs`, `zigbee-nwk/src/routing.rs`,
  `zigbee-mac/src/esp/radio_phy.rs`, `vendor/esp-hal/src/usb_serial_jtag.rs`,
  `vendor/esp-hal/ld/esp32h2/memory.x`, `zigbee-runtime/src/child_store.rs`,
  `zigbee-runtime/src/trust_center_store.rs`, `zigbee-runtime/src/gp_store.rs`,
  `zigbee-gp/src/sink.rs`, [Green Power](green-power.md),
  [Coordinator & Router](coordinator-router.md), [Security](security.md).

