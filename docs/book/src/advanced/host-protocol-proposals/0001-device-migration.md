**English** | [Русский](0001-device-migration.ru.md)

# ZRHP proposal 0001: device migration between hubs

> **Status: Draft / non-normative.** This proposal describes a direction
> for review. Nothing here is part of ZRHP v1, and nothing is approved for
> implementation: a message becomes normative only when it is merged into
> [`host-protocol.md`](../host-protocol.md) with vectors, in its own pull
> request. Phase 1 (§3) is the part proposed first; §4 is deferred.

| | |
|---|---|
| Status | **Draft / non-normative** (opened 2026-12-10, restructured 2026-12-16). Not linked from the book's summary. |
| Baseline | zigbee-rs `45122c431d4b2bdd82bd946764efe1ef7f9bae88` (master, after #91); citations stay at this baseline |
| Companion | zigbee-rs-hub RFC 0002, moving devices between hubs (hub side): see [§8](#8-related-documents) |
| Labels | **[I]** implemented (with a citation), **[P]** proposed here, **[U]** unverified assumption or estimate |

Citations: `path:line` is zigbee-rs at the baseline; `§x` is a section of
`host-protocol.md`. Specifications: **[R22]** Zigbee 05-3474-22, **[R23]**
06-3474-23, **[BDB3.0.1]** 16-02828-012, **[BDB3.1]** 22-65816-030,
**[ZCL8]** 07-5123-08.

---

## 1. Problem

Zigbee has no "move to another network" command. A device moves by
leaving one network (it resets to factory-new, [BDB3.0.1] §9.3–9.4) and
joining another by ordinary network steering ([BDB3.0.1] §8.2). The hub
RFC builds a move on the target hub admitting **only the devices being
moved**, for a bounded time.

ZRHP cannot express that today. The install-code admission entries
(capability 27, `SEC_SET_INSTALL_KEY`, `NWK_PERMIT_JOIN` flags bit1; §7.5)
[I] would accept an entry holding the well-known key `ZigBeeAlliance09`:
the Trust Center takes any non-zero key (`zigbee-bdb/src/trust_center.rs:433-458`)
and treats an entry as listed (`zigbee-bdb/src/trust_center.rs:645-660`).
**It must not be used that way**: §7.5 promises that no associating device
gets the network key under the well-known key in an install-codes-only
window, and the admission would be counted as an install-key join (DIAG
`0x0506`) with origin 3. A host also cannot tell, before it opens a
window, whether the NCP will restrict it at all: firmware without
capability 27 ignores bit1 (§7.2).

## 2. Goals and non-goals

**Goals (phase 1).**

- An allow-list window: the Trust Center admits only listed IEEE
  addresses, each under the default global key or a given key, with
  per-entry lifetimes, while bit1's guarantee stays intact.
- **Capability-negotiated**: the host can tell from the capability bits
  what a window will do, and every older-firmware case fails closed or is
  avoided by a host rule.
- **Identity preservation** at the NCP: an admitted device is registered
  exactly as after an ordinary join, so backups, key exchange and the
  device's IEEE-based identity on the host are unchanged.
- **Rollback support**: the host can read entries back, correlate events
  with its job, and rely on entries disappearing by themselves (RAM-only,
  TTL) if it dies.

**Non-goals.** A "move" message, anything new on air, Touchlink joining,
key or identity merges (§5); deny entries, NCP auto-close, Touchlink
reset, the Commissioning cluster and the secured-rejoin switch are
deferred (§4).

## 3. Phase 1: Z1, capability-negotiated allow-list admission

### 3.1 Conformance

- **Admission basis.** [R22] §4.7.3 Table 4-33: the Trust Center policy
  `useWhiteList` (AIB 0xae) admits only IEEE addresses listed in
  `apsDeviceKeyPairSet` (§4.7.3.1); `allowJoins` (0xad) gates joins as a
  whole; refusing by not sending a Transport-Key is §4.7.3.4. [BDB3.0.1]
  §10.3.2: with `bdbJoinUsesInstallCodeKey` TRUE, a joiner without an
  entry is refused (step 4 → step 12); with an entry, the network key is
  transported under that entry's key (step 6). An entry holding the
  default global TCLK is an entry like any other.
- **Well-known-key joins.** [BDB3.1] §5.6.1 Table 9 suggests
  `requireInstallCodesOrPresetPassphrase` = 0x02 (require); admitting a
  joiner under the well-known key is the backwards-compatible setting that
  every ordinary ZRHP window already uses. Mode 1 entries are exactly that
  setting, restricted to listed IEEEs and to windows opened with bit2.
- **Related, not the same.** [BDB3.1] §5.6.3 `IEEELIST_JOIN` and [R22]
  Annex D.9.1.2 / Table D-4 `mibJoiningIeeeList` are MAC PIB attributes
  that routers use to filter Enhanced Beacon Requests, with a list-wide
  expiry (1–1440 min, default 5). Z1 borrows the idea and the 1440-minute
  bound; per-entry lifetimes are a ZRHP extension.
- The window is the ordinary permit-join window (`NWK_PERMIT_JOIN`,
  `Mgmt_Permit_Joining_req`). The decision is the Trust Center's, after
  the parent reports the association with Update-Device ([R22] §4.6.3.2.1,
  §4.6.3.2.2), so it holds for any parent, including third-party routers.
  A refused joiner gets no Transport-Key and tries the next suitable
  network ([BDB3.0.1] §8.2 steps 8–10).

Nothing new appears on air.

### 3.2 Capability, capacity, counters

- Capability bit **28 `JOIN_ALLOW_LIST`** (the next free bit; bit 27
  `INSTALL_KEYS` is the highest used, §6.6): `SEC_SET_ADMISSION`,
  `SEC_GET_ADMISSIONS`, `NWK_PERMIT_JOIN` flags bit2, the appended
  `EVT_DEVICE_JOINED` fields. Implies capability 27.
- Capacity **23 `admission_table`**: entries held at once, shared with
  `SEC_SET_INSTALL_KEY` (an install-key entry is a mode 2 entry). Full
  images 16, compact 8 (today's `MAX_INSTALL_KEYS` = 8,
  `zigbee-bdb/src/trust_center.rs:25`). Capacity 22 `install_key_table`
  reports the same number.
- DIAG (security group): `0x0507 allow_list_joins` (associations admitted
  by a mode 1 or 2 entry while bit2 was set), `0x0508 allow_list_refusals`
  (refused because no entry matched). `0x0509` is reserved for Z2.

**Negotiation, host side.** What a host can rely on, by what the NCP
announced:

| NCP announces | Window the host may open for a move | Allowed entries |
|---|---|---|
| 27 and 28 | bit1 + bit2 | mode 1 (global key) and mode 2 (key) |
| 27 only | bit1 alone | install-code keys only (`SEC_SET_INSTALL_KEY`) |
| neither | none | none: a move is not offered on this NCP |

Hosts re-read the capabilities after every `EVT_NCP_READY` (a reset or a
firmware update may change them) and re-negotiate before replaying.

### 3.3 `SEC_SET_ADMISSION` (`0x040C`, endpoint 2)

| Field | Size | Notes |
|---|---:|---|
| `ieee` | 8 | on-air order; all zero or all `0xFF`: `INVALID_PARAMETER` |
| `mode` | 1 | 0 remove; 1 allow with the default global TCLK; 2 allow with `key`; 3 reserved for deny entries (Z2): `INVALID_PARAMETER` in phase 1 |
| `key` | 16 | mode 2: the key (non-zero); other modes: all zero, else `INVALID_PARAMETER` |
| `ttl_s` | 4 | 1..=86400 for modes 1–2; ignored for mode 0 |
| `tag` | 2 | host cookie, echoed in `SEC_GET_ADMISSIONS` and `EVT_DEVICE_JOINED`; 0 = none |

Response: `status` only. `SUCCESS` (also for removing an absent entry);
`NO_SPACE` (capacity 23 held; replacing an entry of the same `ieee` never
needs space); `INVALID_STATE` (no network up); `UNSUPPORTED_COMMAND` (no
capability 28). Replacing an entry restarts its lifetime and clears its
consumed state (how a host re-arms it). `SEC_SET_INSTALL_KEY` (0x040B) is
unchanged and equivalent to mode 2, or mode 0 for ttl 0.

Semantics, in the Trust Center's Update-Device handling (where install-key
entries are consulted today, `zigbee-bdb/src/trust_center.rs:645-660`):

| Mode | Association (unsecured join) | Trust Center rejoin, secured rejoin |
|---|---|---|
| 1 allow, global key | admitted if the window is open; registered with the global key, **origin 0, provisional**, then treated exactly as after an ordinary join (key exchange, `tc_require_key_exchange`, config 0x000C) | not consulted |
| 2 allow, key | as today's install-key entry: origin 3, Transport-Key under its key-transport key (§7.5) | not consulted |

An allow entry becomes **consumed** when a device associating under its
IEEE is authorized (`EVT_DEVICE_AUTHORIZED` result 0 or 1); a consumed
entry admits no further association (`deny_reason` 7) and is dropped when
the window closes, at its TTL, or (mode 2) when the key exchange commits.

**What consumption proves.** For mode 2, that the device holds the key:
an impostor cannot decrypt the Transport-Key, is removed at the delivery
deadline (§7.5) and does not consume the entry. For mode 1, nothing: the
Transport-Key is under the well-known key and the IEEE is visible on air,
so an attacker that associates first consumes the entry and the real
device is refused with `deny_reason` 7. Hosts treat that refusal, and any
mismatch in the admitted device's descriptors, as an alarm. Excluding the
impostor needs more than removing it (§4.5).

### 3.4 `SEC_GET_ADMISSIONS` (`0x040D`, endpoint 2)

Request `u8 start`. Response `u8 total, u8 n, n×{[8] ieee, u8 mode, u8
state (0 waiting, 1 associated, 2 Transport-Key sent, 3 consumed), u32
remaining_s, u16 tag, u8 refused_after_consumed}` (up to 16 per page; the
last field counts `deny_reason` 7 refusals of this IEEE, saturating).
Never carries keys; not export-gated. This is the host's read-back before
it releases a device (§3.8).

### 3.5 `NWK_PERMIT_JOIN` flags

One new bit of the existing `flags` byte (§7.2, 0x0105); bit3 is reserved
for Z3. Firmware ignores flag bits it does not know: firmware with
capability 27 checks only bit1 (`apps/ncp-coordinator/src/ncp.rs:1628-1638`),
firmware **without** 27 ignores bit1 too (§7.2). So:

- **Host rule (the safety basis): hosts MUST NOT set bit2 unless the NCP
  announced capability 28.**
- Second line of defence: bit2 is defined only together with bit1. A host
  that breaks the rule on firmware with 27 gets an install-codes-only
  window (mode 1 devices refused, nothing unlisted admitted). On firmware
  without 27 the same mistake opens an **unrestricted** window, which only
  the host rule prevents. An NCP with 28 answers bit2 without bit1 with
  `INVALID_PARAMETER`.
- **bit1 alone**: unchanged (§7.5): mode 2 entries and durable install-code
  keys only; never the well-known key.
- **bit1 + bit2 `allow_list`**: an association is admitted for a mode 1
  or mode 2 entry, or a durable install-code key. Mode 1 entries get the
  network key under the well-known key; this is the one window type where
  that happens, to a listed device and to nobody else. Rejoins are decided
  as outside the window (§7.5).

The policy is volatile and ends as bit1's does (§7.5, "Install-codes-only
joining"). The host closes a window holding mode 1 entries itself, after
checking the admitted device.

### 3.6 `EVT_DEVICE_JOINED` (0x0181), appended fields

Appended per the minor-version rule (§6.6): `u8 deny_reason, u16 tag`.
`deny_reason`: 0 none (admitted); 1 joining closed or `allowJoins` false;
2 not on the allow list (bit1 + bit2 window); 3 install code required
(bit1-only window, including a mode 1 entry there); 4 reserved (Z2 deny
entry); 5 Trust Center busy (network-key deliveries full, §7.5); 6 other
policy; 7 the IEEE's allow entry was already consumed (possible impostor,
§3.3). `tag`: the matching entry's tag, 0 when none. Older hosts ignore
the trailing bytes.

### 3.7 Identity preservation at the NCP

- A mode 1 admission registers the device with **origin 0** (global), not
  origin 3: a later backup exports a correct link block (§9.3, "origin 0
  global") and the global-key rules of §7.5 apply unchanged. That is the
  one difference from the forbidden §7.5 workaround.
- The NCP never exports or accepts another Trust Center's link key for a
  move (R5); the moved device gets fresh keys from this Trust Center, and
  its IEEE (the host's identity anchor) is what the entry names.
- `tag` lets the host tie `EVT_DEVICE_JOINED` and `SEC_GET_ADMISSIONS`
  rows to its move job without keeping IEEE lists in logs.

### 3.8 Rollback support

- **Read-back.** After `SEC_SET_ADMISSION` the host compares
  `SEC_GET_ADMISSIONS` (IEEE, mode, remaining lifetime, tag) with what it
  armed before it lets the source hub send the leave.
- **Fail closed if the host dies.** Entries are RAM-only with a TTL (as
  install-key entries, §7.5); the window ends as any window does. Nothing
  stays open without a host.
- **Replay.** After `EVT_NCP_READY` the host re-reads the capabilities,
  then replays entries and the window remainder (as for install codes,
  §12.4), only if capability 28 (for mode 1) is still announced.
- **Cancel.** Mode 0 removes an entry; `NWK_PERMIT_JOIN` with duration 0
  closes the window. Neither leaves state behind.

### 3.9 Memory and implementation [U]

- One entry today: IEEE 8 + key 16 + remaining 4 + flag 1
  (`zigbee-bdb/src/trust_center.rs:144-151`), ~32 B aligned; `mode`, `tag`
  and the consumed state fit the padding. Full images: 16 entries =
  +256 B RAM. Compact images (the CC2652P7 tier): keep 8, +0 B.
- Code: a mode branch in the association decision, two commands, the
  appended event fields: ~1.5 KB of flash on Cortex-M/RISC-V. No NV.

### 3.10 Host changes and parity

zigbee-rs-hub maps its targeted admission to Z1 when capability 28 is
present; with 27 only, it admits install-code devices only (bit1 alone,
`SEC_SET_INSTALL_KEY`), never a well-known-key entry (§1). zigpy-zrhp and
zigbee-herdsman: optional (neither upstream has a "permit only this
device" API).

| Backend | Allow-list | Notes |
|---|---|---|
| ZRHP | native (Z1) | — |
| EZSP (EmberZNet) | emulated: per-EUI64 `importTransientKey` with the global or install-code key, no wildcard transient key, policy `JOINS_USE_INSTALL_CODE_KEY` | the hub does this for install codes (`zigbee-rs-hub:crates/hub-ezsp/src/coord/worker/requests.rs:459-600`) [I]; global-key use [U] |
| ZNP (Z-Stack 3.x) | emulated: `APP_CNF_BDB_ADD_INSTALLCODE` format 2, `BDB_SET_JOINUSESINSTALLCODEKEY` | as above (`zigbee-rs-hub:crates/hub-znp/src/coord/convert.rs:176-177`) [I]; global-key use [U] |

## 4. Deferred mechanisms

Each item was drafted in detail in the first version of this proposal
(its full text, with message layouts, is in the history of this file,
[#96](https://github.com/faronov/zigbee-rs/pull/96)). Deferred means
neither accepted nor allocated. The phase 1 encoding only reserves
`SEC_SET_ADMISSION` mode 3, `deny_reason` 4, DIAG `0x0509` and
`NWK_PERMIT_JOIN` bit3 for Z2 and Z3; every other ID named below
(capability 19 as `INTERPAN`, config `0x000E`, Touchlink messages) stays
free until a later proposal claims it.

### 4.1 Z2: deny entries

`SEC_SET_ADMISSION` mode 3 would quarantine an IEEE on the source hub's
Trust Center: refuse its association and Trust Center rejoin, answer a
secured rejoin with Remove-Device ([R22] §4.4.4). Limit: a deny entry
removes membership; it does not revoke a key a device still holds. Phase 1
of the hub RFC keeps the source hub's joining closed instead.

### 4.2 Z3: close the window when every entry was consumed

`NWK_PERMIT_JOIN` bit3: the NCP closes its window once all entries
present at opening are consumed. Safe only with mode 2 entries (an
impostor cannot consume one); with mode 1 entries it would let an
impostor close the window on the real device, so the host closes those.

### 4.3 Z4: Touchlink initiator subset

Scan and Identify on any NCP, Reset to Factory New only while the NCP has
no network: [BDB3.0.1] §8.6 step 10 terminates the procedure on a
centralized network, and step 11 needs an address-assignment-capable
initiator. Capability 19 `INTERPAN` would be defined. Low reliability: a
reset is accepted only within Touchlink proximity, and a target on a
centralized network MAY discard it ([BDB3.0.1] §9.2). `zigbee-bdb` has an
experimental, off-by-default initiator (`zigbee-bdb/src/touchlink.rs:1-21`)
[I].

### 4.4 Z5: ZCL Commissioning cluster on zigbee-rs devices

Not a ZRHP message: a device-runtime feature. [ZCL8] §13.2 cluster 0x0015
with writable `ExtendedPANId`, `ChannelMask` and `StartupControl` (0x03
only) and Restart Device (§13.2.2.3.1) would make zigbee-rs devices join
only the target network. Key attributes never writable or readable.

### 4.5 Z6: host switch for unknown secured rejoins, and the rotation limit

Config `0x000E tc_admit_secured_rejoins` (volatile, default 1) would let
the host stop admitting secured rejoins of unknown devices
(`zigbee-bdb/src/attributes.rs:207,297`) while it removes an impostor and
rotates the network key by **unicast** (`SEC_ROTATE_NETWORK_KEY` mode 1).
The limit, stated so hosts do not over-promise: broadcast rotation sends
the new key under the current network key, which the impostor holds
(§7.5, "No unicast network key"); unicast rotation sends it under each
member's link key, and a member still on the global link key receives it
under the well-known key. **Rotation excludes an impostor only when no
member holds the global link key.**

### 4.6 Joining-list distribution and Trust Center swap-out

D1: `Mgmt_NWK_IEEE_Joining_List_rsp` to routers ([R22] §2.4.4.4.11) filters
Enhanced Beacon Requests, which 2.4 GHz joiners do not send; revisit for
sub-GHz. D2: R23 Trust Center Swap-out ([R23] §4.7.4) concerns
whole-network replacement, not device moves.

## 5. Rejected

| ID | Idea | Reason |
|---|---|---|
| R1 | A hint in the Leave (target EPID/channel) | `Mgmt_Leave_req` ([R22] §2.4.3.3.5) has no such field; NWK Leave options bits 0–4 are reserved ([R22] §3.4.4.3.1) |
| R2 | A narrow window "on the device's last channel" | the target network exists on one channel; a factory-new device scans all channels ([BDB3.0.1] §8.2) |
| R3 | `EVT_DEVICE_SEEN_ELSEWHERE` from beacons or overheard frames | beacons carry no IEEE; other PANs and channels are filtered; the target's `EVT_DEVICE_JOINED` is authoritative |
| R4 | Merging networks by key/identity adoption | devices keep their Trust Center EUI64 and keys; a Trust Center replacement in disguise ([R23] §4.7.4) |
| R5 | Exporting a device's TCLK from one hub to another | the device discards it at the leave ([BDB3.0.1] §9.4); it is bound to the old Trust Center |
| R6 | Touchlink network start/join ("steal") | needs the Touchlink master key distributed only to certified manufacturers ([ZCL8] §13.3.4.11.5.1.1); targets may refuse ([BDB3.0.1] §8.7) |

## 6. Validation (phase 1)

- `host-protocol-vectors/messages.json`: `SEC_SET_ADMISSION` (modes 0–2,
  mode 3 refused, each error), `SEC_GET_ADMISSIONS` paging, `NWK_PERMIT_JOIN`
  with bit2 (and bit2 without bit1 refused), `EVT_DEVICE_JOINED` with and
  without the appended fields (old decoders must accept both).
- Trust Center unit tests: mode 1 registers origin 0 provisional; a bit1 +
  bit2 window refuses an unlisted association; bit1 alone refuses mode 1; a
  second association under a consumed entry is refused with `deny_reason`
  7 and a replaced entry admits again; an impostor under a mode 2 entry
  does not consume it; entries expire by TTL.
- NCP over the in-memory host link with a mock MAC: replay after
  `EVT_NCP_READY`; counters.
- Hardware gates (proposed names): **MIG1** a router admitted by a mode 1
  entry through a third-party router while an unlisted device in the same
  window is refused (sniffer: no Transport-Key to it); **MIG2** an impostor
  with a listed IEEE (a zigbee-rs router with an overridden IEEE) consumes
  a mode 1 entry, the real device gets `deny_reason` 7, a re-arm admits it;
  under a mode 2 entry the impostor is removed at the delivery deadline;
  **MIG3** old-firmware behaviour: on firmware with capability 27 only,
  bit1 + bit2 behaves as install-codes-only. The hub RFC's gates MV1–MV7
  exercise this end to end. Published evidence carries no network or
  device identifiers.

## 7. Open questions

1. Should `SEC_SET_INSTALL_KEY` reject the well-known key explicitly
   (`INVALID_PARAMETER`), so that no host can weaken a bit1 window by
   accident?
2. Is 16 entries enough on full images, or should capacity 23 follow
   `max_tc_devices`?
3. Should a consumed mode 1 entry be re-armed automatically by the NCP on
   a `deny_reason` 7 refusal (faster, but two devices could hold the same
   IEEE at once), or only by the host (proposed)?
4. Should mode 3 and `deny_reason` 4 stay reserved for Z2, or be dropped
   if the hub's permit-join lock proves enough?

## 8. Related documents

- **Companion (hub side):** zigbee-rs-hub RFC 0002, moving devices between
  hubs: `docs/rfc/0002-device-migration-between-hubs.md`
  ([faronov/zigbee-rs-hub#251](https://github.com/faronov/zigbee-rs-hub/pull/251);
  after merge
  [on main](https://github.com/faronov/zigbee-rs-hub/blob/main/docs/rfc/0002-device-migration-between-hubs.md)).
  Its phase 1 uses Z1 as `allow_list: native` and capability 27 alone as
  `install_code_only`; its deferred mechanisms use Z2–Z6.
- [Host ↔ Coordinator Protocol (ZRHP v1)](../host-protocol.md): §6.6
  capabilities, §7.2 `NWK_PERMIT_JOIN`, §7.5 install-code admission and
  key rotation, §9.3 backup records, §12.4 replay.
