# ZRHP proposal 0001: device migration between hubs

| | |
|---|---|
| Status | **Draft proposal** (2026-12-10). Not normative: nothing here is part of ZRHP v1 until it is merged into [`host-protocol.md`](../host-protocol.md) with vectors. Documentation only; no code changes. |
| Baseline | zigbee-rs `45122c431d4b2bdd82bd946764efe1ef7f9bae88` (master, after #91) |
| Context | zigbee-rs-hub RFC 0002 "Moving devices between zigbee-rs-hub instances" (`faronov/zigbee-rs-hub`, `docs/rfc/0002-device-migration-between-hubs.md`, branch `device-migration-rfc`): the hub-level design, the evaluation of every mechanism and the test plan |
| Labels | **[I]** implemented (with a citation), **[P]** proposed here, **[U]** unverified assumption or estimate |

Citations: `path:line` is zigbee-rs at the baseline; `§x` is a section of `host-protocol.md`. Specifications: **[R22]** Zigbee 05-3474-22, **[R23]** 06-3474-23, **[BDB3.0.1]** 16-02828-012, **[BDB3.1]** 22-65816-030, **[ZCL8]** 07-5123-08.

---

## 1. Why the NCP is involved

Zigbee has no "move to another network" command. A device moves by leaving one network (it resets to factory-new, [BDB3.0.1] §9.3–9.4) and joining another by ordinary network steering ([BDB3.0.1] §8.2). The hub RFC builds a device move from three NCP-level abilities:

1. **Admit only the devices being moved** into the target network for a bounded time (targeted admission).
2. **Keep a moved device out** of the source network for a while (so that it cannot fall back into the network it just left).
3. **Reset lights that ignore a leave** by Touchlink from an off-network radio, without joining them by Touchlink.

Item 1 looks possible today with the install-code admission entries (capability bit 27, `SEC_SET_INSTALL_KEY`, `NWK_PERMIT_JOIN` flags bit1; §7.5) [I] by giving an entry the well-known key `ZigBeeAlliance09`: the Trust Center accepts any non-zero key (`zigbee-bdb/src/trust_center.rs:433-458`) and treats an entry as listed (`zigbee-bdb/src/trust_center.rs:645-660`). **It must not be used that way**: §7.5 promises that no associating device gets the network key under the well-known key in an install-codes-only window, the admission would be counted as an install-key join (DIAG `0x0506`) and recorded with origin 3. This proposal adds a native allow-list (Z1) that keeps the bit1 guarantee intact, and items 2 and 3.

## 2. Summary

| ID | Proposal | Verdict | Wire | NCP RAM (full / compact) | Flash |
|---|---|---|---|---|---|
| Z1 | Allow-list admission (`IEEELIST_JOIN` at the Trust Center) | **Accept** | capability 28, `SEC_SET_ADMISSION` 0x040C, `SEC_GET_ADMISSIONS` 0x040D, `NWK_PERMIT_JOIN` flags bit2, fields appended to `EVT_DEVICE_JOINED`, capacity 23, DIAG 0x0507–0x0509 | +256 B / +0 B [U] | ~1.5 KB [U] |
| Z2 | Deny entries (quarantine an IEEE) | **Accept** | `SEC_SET_ADMISSION` mode 3 | shared with Z1 | ~0.8 KB [U] |
| Z3 | Close the window when every listed device was authorized (install-code entries only) | **Accept (optional)** | `NWK_PERMIT_JOIN` flags bit3 | ~8 B | ~0.3 KB [U] |
| Z4 | Touchlink initiator subset: scan and identify; reset to factory new only without a network | **Accept** (low priority) | capability 19 `INTERPAN` defined, `TL_SCAN` 0x010F, `TL_IDENTIFY` 0x0110, `TL_RESET_FACTORY_NEW` 0x0111 | ~0.7 KB transient [U] | 4–6 KB [U] |
| Z5 | Device-side ZCL Commissioning cluster subset (not a ZRHP message) | **Accept** | ZCL cluster 0x0015 on zigbee-rs devices | ~40 B | 2–3 KB [U] |
| Z6 | Host switch for admitting secured rejoins of unknown devices (for a key rotation after a spoof) | **Accept** | config `0x000E` | ~0 B | ~0.1 KB [U] |
| R1 | Leave with a destination hint | Reject | — | — | — |
| R2 | Narrow join window "on the device's last channel" | Reject | — | — | — |
| R3 | `EVT_DEVICE_SEEN_ELSEWHERE` from passive beacon/frame observation | Reject | — | — | — |
| R4 | Network merge by key/identity adoption | Reject | — | — | — |
| R5 | Export/import of a device's TCLK for a move | Reject | — | — | — |
| R6 | Touchlink network start/join ("steal") | Reject | — | — | — |
| D1 | Distribute the joining list to routers (`Mgmt_NWK_IEEE_Joining_List_rsp`) | Defer | — | — | — |
| D2 | R23 Trust Center Swap-out | Defer (whole-network replacement only) | — | — | — |

"Compact" is the CC2652P7-class image (144 KB RAM); "full" the ESP32-H2/C6 and EFR32MG24 images (§8.9, §6.6). Smaller parts (the CC2340R5 has 36 KB RAM, `products/cc2340-sensor/link/memory.x:10`) have no NCP image today; Z1–Z3 would fit at the compact size, Z4 would be optional there.

---

## 3. Z1: allow-list admission

### 3.1 Conformance

- **Admission basis.** [R22] §4.7.3 Table 4-33: the Trust Center policy `useWhiteList` (AIB 0xae) admits only IEEE addresses listed in `apsDeviceKeyPairSet` (§4.7.3.1); `allowJoins` (0xad) gates joins as a whole; refusing by not sending a Transport-Key is §4.7.3.4. [BDB3.0.1] §10.3.2: with `bdbJoinUsesInstallCodeKey` TRUE, a joiner without an `apsDeviceKeyPairSet` entry is refused (step 4 → step 12); with an entry, the network key is transported under that entry's key (step 6). An entry holding the default global TCLK is an entry like any other.
- **Well-known-key joins.** [BDB3.1] §5.6.1 Table 9 suggests `requireInstallCodesOrPresetPassphrase` = 0x02 (require); admitting a joiner under the well-known key is the backwards-compatible setting that every ordinary ZRHP window already uses. Mode 1 entries are exactly that setting, restricted to listed IEEEs and to windows opened with bit2.
- **Related, not the same.** [BDB3.1] §5.6.3 `IEEELIST_JOIN` and [R22] Annex D.9.1.2 / Table D-4 `mibJoiningIeeeList` are MAC PIB attributes that routers use to filter Enhanced Beacon Requests, with a **list-wide** expiry (the countdown restarts on every change; at 0 the list empties and the policy becomes `NO_JOIN`; 1–1440 min, default 5). Z1 borrows the idea and the 1440-minute bound; per-entry lifetimes are a ZRHP extension.
- The window itself is the ordinary permit-join window (`NWK_PERMIT_JOIN`, `Mgmt_Permit_Joining_req`); routers beacon with the association-permit bit as for any window. The decision is the Trust Center's, after the parent reports the association with Update-Device ([R22] §4.6.3.2.1 router operation, §4.6.3.2.2 Trust Center operation): it is valid for any parent, including third-party routers. A refused joiner gets no Transport-Key and, per [BDB3.0.1] §8.2 steps 8–10, tries the next suitable network.

Nothing new appears on air. Z1 is the `useWhiteList` Trust Center policy with per-entry lifetimes.

### 3.2 Capability, capacity, counters

- Capability bit **28 `JOIN_ALLOW_LIST`** (the next free bit: bit 27 `INSTALL_KEYS` is the highest one used, §6.6): `SEC_SET_ADMISSION`, `SEC_GET_ADMISSIONS`, `NWK_PERMIT_JOIN` flags bit2 and bit3, the appended `EVT_DEVICE_JOINED` fields. Implies capability 27.
- Capacity **23 `admission_table`**: entries held at once, shared with `SEC_SET_INSTALL_KEY` (an install-key entry is an admission entry of mode 2). Full images 16, compact 8 (today's `MAX_INSTALL_KEYS` = 8, `zigbee-bdb/src/trust_center.rs:25`). Capacity 22 `install_key_table` reports the same number; the "8" written in §6.6 (capacity 22) and §7.5 (`SEC_SET_INSTALL_KEY` `NO_SPACE`) becomes "capacity 22" when Z1 is merged. Hosts size their batches from capacity 23.
- DIAG (security group, bit4): `0x0507 allow_list_joins` (associations admitted by a mode 1 or 2 entry while bit2 was set), `0x0508 allow_list_refusals` (associations refused because no entry matched), `0x0509 deny_refusals` (Z2).

### 3.3 `SEC_SET_ADMISSION` (`0x040C`, endpoint 2)

Request:

| Field | Size | Notes |
|---|---:|---|
| `ieee` | 8 | on-air order; all zero or all `0xFF`: `INVALID_PARAMETER` |
| `mode` | 1 | 0 remove; 1 allow with the default global TCLK; 2 allow with `key`; 3 deny (Z2) |
| `key` | 16 | mode 2: the key (non-zero); other modes: all zero, else `INVALID_PARAMETER` |
| `ttl_s` | 4 | 1..=86400 for modes 1–3 (86400 s = the 1440 min maximum of `mibIeeeExpiryInterval`); ignored for mode 0 |
| `tag` | 2 | host cookie, echoed in `SEC_GET_ADMISSIONS` and `EVT_DEVICE_JOINED`; 0 = none |

Response: `status` only. `SUCCESS` (also for removing an absent entry); `NO_SPACE` (`admission_table` entries held; adding replaces an entry of the same `ieee` and never needs space); `INVALID_STATE` (no network up); `UNSUPPORTED_COMMAND` (no capability 28). Replacing an entry restarts its lifetime and clears its `admitted` and consumed state (the way a host re-arms an entry, below).

`SEC_SET_INSTALL_KEY` (0x040B) is unchanged and equivalent to mode 2 (key) or mode 0 (ttl 0).

Semantics per mode, in the Trust Center's Update-Device handling ("standard device unsecured join", the place where install-key entries are consulted today, `zigbee-bdb/src/trust_center.rs:645-660`):

| Mode | Association (unsecured join) | Trust Center (unsecured) rejoin | Secured rejoin |
|---|---|---|---|
| 1 allow, global key | admitted if joining is allowed (window open); the device is registered with the global key, **origin 0, provisional** (a legacy joiner and an R21+ joiner are then treated exactly as after an ordinary join, including the key exchange and `tc_require_key_exchange`, config 0x000C) | not consulted | not consulted |
| 2 allow, key | as today's install-key entry: admitted with the key, origin 3, Transport-Key under its key-transport key (§7.5) | not consulted | not consulted |
| 3 deny | refused (no Transport-Key) in every window | refused: no Transport-Key; Remove-Device to the reporting parent ([R22] §4.4.4) | Remove-Device to the reporting parent, or a NWK Leave (no rejoin) to a child of the NCP |

Mode 1 differs from the §7.5 workaround (an install key equal to the global key) in one way: the registration has origin 0, so a later backup exports a correct link block (§9.3: "origin 0 global") and the global-key rules of §7.5 apply unchanged.

Lifetime, RAM-only storage, replay by the host after `EVT_NCP_READY`, logging rules: exactly as install-key entries (§7.5). An allow entry becomes **consumed** when a device associating under its IEEE is authorized (`EVT_DEVICE_AUTHORIZED` result 0 or 1); a consumed entry admits no further association (`deny_reason` 7) and is dropped when the window closes, at its TTL, or (mode 2) when the key exchange commits, as today. A deny entry lives until its TTL or removal.

**What consumption proves.** For a **mode 2** entry, authorization proves the device holds the entry's key: an impostor cannot decrypt the Transport-Key and is removed at the delivery deadline (§7.5) without consuming the entry. For a **mode 1** entry it proves nothing: the Transport-Key is under the well-known key, which anyone can decrypt, and the IEEE is visible on air, so an attacker that associates first is authorized and consumes the entry; the real device is then refused with `deny_reason` 7. The host must treat that refusal (and any mismatch it detects in the admitted device's descriptors) as an alarm and **re-arm** the entry by replacing it with `SEC_SET_ADMISSION` (a replacement clears the consumed state, above), then exclude the impostor (hub RFC §11.5: remove, Z6, unicast rotation, with the limits of §6a). Mode 1 is only as strong as any well-known-key window, narrowed to one IEEE.

### 3.4 `SEC_GET_ADMISSIONS` (`0x040D`, endpoint 2)

Request `u8 start`. Response `u8 total, u8 n, n×{[8] ieee, u8 mode, u8 state (0 waiting, 1 associated, 2 Transport-Key sent, 3 consumed), u32 remaining_s, u16 tag, u8 refused_after_consumed}` (the last field counts `deny_reason` 7 refusals of this IEEE, saturating) (up to 16 per page). Never carries keys; not export-gated.

### 3.5 `NWK_PERMIT_JOIN` flags

Two new bits of the existing `flags` byte (§7.2, 0x0105). Firmware ignores flag bits it does not know: firmware with capability 27 checks only bit1 (`apps/ncp-coordinator/src/ncp.rs:1628-1638`), and firmware **without** capability 27 ignores bit1 too (§7.2, `NWK_PERMIT_JOIN`: "firmware before it ignores the bit"). The **safety basis is therefore the host rule: hosts MUST NOT set bit2 or bit3 unless the NCP announced capability 28.** As a second line of defence bit2 is defined only together with bit1, so that a host that breaks the rule on firmware with capability 27 still gets an install-codes-only window (mode 1 devices refused, nothing unlisted admitted); on firmware without capability 27 the same mistake opens an **unrestricted** window. An NCP with capability 28 answers bit2 without bit1 with `INVALID_PARAMETER`.

- **bit1 alone**: unchanged (§7.5): only mode 2 entries and durable install-code keys; never the well-known key.
- **bit1 + bit2 `allow_list`**: an association is admitted for a mode 1 or mode 2 entry, or a durable install-code key. Mode 1 entries get the network key under the well-known key; this is the one window type where that happens to a listed device and to nobody else. Rejoins are decided as outside the window (§7.5), except for deny entries.
- **bit3 `close_when_listed`** (Z3, with bit2): once every entry that existed when the window opened is consumed (§3.3), the NCP closes its own window and, if the window was opened for `0xFFFC`, broadcasts `Mgmt_Permit_Joining_req` with duration 0 to routers; then `EVT_PERMIT_JOIN_STATE {0}`. **Only for mode 2 entries:** `NWK_PERMIT_JOIN` with bit3 answers `INVALID_PARAMETER` while any mode 1 entry is held, and adding a mode 1 entry while such a window is open answers `INVALID_STATE`. With mode 2 entries an impostor cannot consume an entry (§3.3), so it cannot close the window on the real device; with mode 1 entries it could, which is why the host closes those windows itself after checking the admitted device.

The policy is volatile and ends as bit1's does (§7.5, "Install-codes-only joining").

### 3.6 `EVT_DEVICE_JOINED` (0x0181), appended fields

Appended per the minor-version rule (§6.6): `u8 deny_reason, u16 tag`.

`deny_reason`: 0 none (admitted); 1 joining closed or `allowJoins` false; 2 not on the allow list (bit1 + bit2 window); 3 install code required (bit1-only window, including a mode 1 entry there); 4 deny entry (Z2); 5 Trust Center busy (network-key deliveries full, §7.5); 6 other policy; 7 the IEEE's allow entry was already consumed (a second association under a listed IEEE: possible impostor, §3.3). `tag`: the matching entry's tag, 0 when none. Older hosts ignore the trailing bytes.

### 3.7 Memory and implementation [U]

- One entry today: IEEE 8 + key 16 + remaining 4 + flag 1 (`zigbee-bdb/src/trust_center.rs:144-151`), ~32 B with alignment. Adding `mode` and `tag` fits the padding. Full images: 16 entries = +256 B. Compact: keep 8 (+0 B).
- Code: a mode branch in the association decision, the rejoin deny checks, two commands, the appended event fields: ~1.5 KB of flash on Cortex-M/RISC-V.
- No NV: entries are RAM-only by design.

### 3.8 Host changes

zigbee-rs-hub: the ZRHP backend maps the hub's targeted admission (`allow` entries) to Z1 when capability 28 is present; without it, only install-code devices can be admitted in a restricted window (capability 27, `SEC_SET_INSTALL_KEY` with the install-code key and flags bit1 alone), never a well-known-key entry (§1, §7.5); replays entries and the window remainder after `EVT_NCP_READY` (as for install codes, §12.4). zigpy-zrhp and zigbee-herdsman: optional (a "permit only this device" API exists in neither upstream).

### 3.9 Parity with other backends

| Backend | Allow-list | Notes |
|---|---|---|
| ZRHP | native (Z1) | — |
| EZSP (EmberZNet) | emulated: per-EUI64 `importTransientKey` with the global key or the install-code key, no wildcard transient key, Trust Center policy `JOINS_USE_INSTALL_CODE_KEY` | the hub already does this for install codes (`zigbee-rs-hub:crates/hub-ezsp/src/coord/worker/requests.rs:459-600`) [I]; global-key use [U] |
| ZNP (Z-Stack 3.x) | emulated: `APP_CNF_BDB_ADD_INSTALLCODE` format 2 with the key, `BDB_SET_JOINUSESINSTALLCODEKEY` | as above (`zigbee-rs-hub:crates/hub-znp/src/coord/convert.rs:176-177`) [I]; global-key use [U] |

---

## 4. Z2: deny entries

Purpose: after a device leaves network A to move to network B, A refuses it for a few minutes, so that a device that steers into A (A opened joining by mistake, a user resets the device near A) is not re-admitted; also a user-level "block this device" with a bounded lifetime.

Conformance: the Trust Center decides admissions ([R22] §4.7.3) and may remove a device with APSME-REMOVE-DEVICE through its parent ([R22] §4.4.4; [BDB3.1] §13.4 "Removing a node on a centralized network"). A Trust Center rejoin that is not answered with a Transport-Key fails in the joiner, which continues with its rejoin or steering procedure ([BDB3.1] §10.1).

Limits (stated in §7.5 already for removed devices): a device that still holds A's network key can keep sending NWK-secured frames; a deny entry removes its membership, it does not revoke the key. Only a network-key rotation does. In the migration flow the device has reset and no longer holds the key, so the deny entry only matters for its association and Trust Center rejoin.

Wire: `SEC_SET_ADMISSION` mode 3 (§3.3). Event: `EVT_DEVICE_JOINED` decision 1, `deny_reason` 4. Counter `0x0509`.

EZSP/ZNP: an association is refused simply by not providing a transient key in a codes-only window; neither has a per-EUI rejoin deny in its host interface [U]. Hosts emulate the rest by sending `Mgmt_Leave_req` to a denied device that shows up.

---

## 5. Z4: Touchlink initiator subset

### 5.1 Scope and conformance

Included: the initiator's scan ([BDB3.0.1] §8.6 steps 1–7, with the extended channel scan required before a reset), Identify Request, and Reset to Factory New Request ([BDB3.0.1] §9.2; [ZCL8] §13.3 Touchlink commissioning cluster commands 0x00 Scan Request, 0x06 Identify Request, 0x07 Reset to Factory New Request).

**Reset only off-network.** A reset must follow the first 12 steps of the initiator procedure ([BDB3.0.1] §9.2). Step 10 terminates it with `NOT_PERMITTED` when the initiator is on a centralized security network (`apsTrustCenterAddress` set), and step 11 requires a Touchlink address-assignment-capable initiator ([BDB3.0.1] §8.6). A coordinator running its network is always on a centralized network. So `TL_RESET_FACTORY_NEW` is accepted only while the NCP has no network (`NWK_GET_INFO.state` 0, nothing in NV); otherwise `INVALID_STATE`. A hub uses an auxiliary NCP for it. Scan and identify (steps 3–7) are allowed with or without a network. Reset is unsecured by design ([BDB3.0.1] §9.2), only accepted by a target within Touchlink proximity, and a target on a centralized network MAY discard it (§9.2): the devices this is meant for are on one. Hence "low reliability" in the hub RFC.

Excluded (**R6**): Network Start, Network Join Router/End Device and Network Update requests. They carry the network key encrypted with a Touchlink key: production devices use the secret master key distributed only to certified manufacturers (key index 4, [ZCL8] §13.3.4.11.5.1.1), the published certification key (key index 15, §13.3.4.11.5.1.2) is for certification testing ([BDB3.0.1] §6.3.4 gives the bit numbers the other way round; the ZCL numbering is used here). Targets may also refuse to be "stolen" from a centralized network ([BDB3.0.1] §8.7).

### 5.2 Messages (NETWORK group, endpoint 2)

Capability bit 19 `INTERPAN` (reserved today, §6.6) is defined as "Touchlink initiator subset".

| ID | Name | Request | Response after `status` |
|---|---|---|---|
| `0x010F` | `TL_SCAN` | `u32 channel_mask` (0 = the Touchlink primary channels 11, 15, 20, 25 then the extended set, [BDB3.0.1] §5.2.3 and §5.2.6), `u8 flags` (bit0 extended scan, required before a reset; bit1 identify `target` as soon as it answers; bit2 reset `target` as soon as it answers, off-network only), `i8 min_rssi` (responses below it are dropped; -128 = none), `[8] target` (all zero: none) | Synchronous, as `NWK_ACTIVE_SCAN` (§7.2): `u32 transaction_id, u8 action (0 none, 1 identify sent, 2 reset sent, 3 target not found), u8 n, n×{[8] ieee, u8 channel, u16 pan_id, [8] ext_pan_id, i8 rssi, i8 rssi_correction, u8 zigbee_info, u8 touchlink_info, u16 key_bitmask, u32 response_id, u8 factory_new, u8 address_assignment, u16 nwk_addr, u8 sub_devices, u16 remaining_ms}` (at most 16, strongest first; `remaining_ms` = the target's remaining transaction lifetime when the response is sent). `IN_PROGRESS` while any scan runs; `INVALID_PARAMETER` for an empty or out-of-range mask; `INVALID_STATE` for bit2 with a network. Host timeout: channels × 0.25 s × 1.5 + 2 s |
| `0x0110` | `TL_IDENTIFY` | `u32 transaction_id, [8] ieee, u16 duration_s` (0 stop, 0xFFFF the target's default) | — `TIMEOUT` when that target's transaction lifetime has run out (measured from the scan request it answered); `NOT_FOUND` when `ieee` did not answer that scan |
| `0x0111` | `TL_RESET_FACTORY_NEW` | `u32 transaction_id, [8] ieee` | — sent once on the target's channel (no response exists in the protocol); `INVALID_STATE` with a network; other errors as `TL_IDENTIFY` |

Transaction lifetime: a target starts its `bdbcTLInterPANTransIdLifetime` (8 s, [BDB3.0.1] §5.2.1) when it receives the scan request ([BDB3.0.1] §8.7 step 3), and the initiator must act within that time of the start of the transaction (§8.6 step 7). An extended scan alone takes about 5 s (five repeats on the first channel, then the other primary and secondary channels, 0.25 s each), so a target found early may have only a few seconds left. The NCP timestamps each response, enforces the deadline itself, and offers the in-scan actions (flags bit1/bit2) so that identify or reset follows the target's response without a host round trip.

Behaviour: the radio leaves the operating channel for each scan channel and returns after it, as `NWK_ACTIVE_SCAN` does (frames sent to the NCP meanwhile are lost to MAC retries; sleepy children's polls are missed). `TL_IDENTIFY` and `TL_RESET_FACTORY_NEW` tune to the target's channel, send, and return. Inter-PAN frames use the Touchlink profile and cluster 0x1000 as [ZCL8] §13.3 defines; no network or APS security. Because a reset is unauthenticated and affects any Touchlink device in proximity, hosts must restrict it (the hub RFC allows it only for IEEEs in an active move job, after a user-confirmed identify, rate-limited and logged).

### 5.3 Implementation and memory [U]

- `zigbee-bdb/src/touchlink.rs` has frame constants and builders for an experimental initiator behind the off-by-default `touchlink` feature, explicitly not conformant yet (`zigbee-bdb/src/touchlink.rs:1-21`) [I]. Z4 needs the MAC's inter-PAN send/receive (PAN ID and addressing of inter-PAN frames) and the per-channel dwell; the scan loop can share the active-scan code.
- RAM: 16 responses × ~40 B ≈ 0.7 KB during a scan, freed after 8 s. Flash: 4–6 KB.
- Compact and 64 KB parts: optional (feature-gated); the capability bit tells the host.

### 5.4 Parity

ZNP (`AF_INTER_PAN_CTL` + `AF_DATA_REQUEST` with inter-PAN addressing) and EZSP (inter-PAN through raw/MAC messages) both send inter-PAN frames; zigbee-herdsman implements Touchlink scan, identify and factory reset on both [U for zigbee-rs-hub's backends, which have no inter-PAN code today]. Done from a coordinator running its network, the reset is outside [BDB3.0.1] §8.6 step 10; the same off-network restriction applies there.

---

## 6. Z5: Commissioning cluster on zigbee-rs devices (device side)

Not a ZRHP message: a zigbee-rs device runtime feature that makes our own devices deterministic movers.

- [ZCL8] §13.2: server cluster 0x0015, Startup Parameters (§13.2.2.2.1) installed and acted on by **Restart Device** (§13.2.2.3.1, options: startup mode, immediate; delay; jitter). `StartupControl` 0x03 (Table 13-5) means "start from scratch and join by MAC association", with `ExtendedPANId` and `ChannelMask` honoured.
- Mandatory set ([ZCL8] Table 13-2, all mandatory except 0x0011; Table 13-10): writable `ExtendedPANId` (0x0001), `ChannelMask` (0x0003), `StartupControl` (0x0006, only 0x03 accepted); read-only `ShortAddress` (0x0000), `PANId` (0x0002), `ProtocolVersion` (0x0004), `StackProfile` (0x0005), `TrustCenterAddress` (0x0010), `UseInsecureJoin` (0x0013, TRUE), `NetworkKeySeqNum` (0x0015), `NetworkKeyType` (0x0016), `NetworkManagerAddress` (0x0017); key attributes `NetworkKey` (0x0012) and `PreconfiguredLinkKey` (0x0014) answer `READ_ONLY` on write (allowed by [ZCL8] §13.2.2.2.1) and `NOT_AUTHORIZED` on read; optional `TrustCenterMasterKey` (0x0011) not implemented. No key ever travels through this cluster. Commands: Restart Device (0x00, startup mode 0b000) and Reset Startup Parameters (0x03), both mandatory; Save/Restore Startup Parameters (0x01/0x02, optional) answer `UNSUP_COMMAND` in their response.
- The host writes `ExtendedPANId`, `ChannelMask` and `StartupControl` = 0x03 in one Write Attributes command (as §13.2.2.2.1 recommends), then Restart Device.
- Access: writes and Restart Device accepted only from the Trust Center, APS-secured with the device's TCLK.
- Behaviour on Restart Device ([ZCL8] §13.2.2.3.1.2): Restart Device Response, then leave the current network, clear Zigbee persistent data as for a leave ([BDB3.0.1] §9.4), install the startup set (so the extended PAN ID survives the clearing), and associate **only** with that extended PAN ID on the given channels (a "suitable network" rule, application-specific per [BDB3.0.1] §8.2 step 5). The R22 startup procedure lets a device that knows an extended PAN ID try a rejoin first; the target Trust Center refuses that rejoin of an unknown device (no Transport-Key) and the association follows. If not admitted within a bounded time (proposed 10 min), the device falls back to normal steering, which reopens the neighbour race for that device only; products may disable the fall-back.
- The hub plans with it whenever a device lists server cluster 0x0015 (any vendor), not only for zigbee-rs devices.

---

## 6a. Z6: host switch for unknown secured rejoins

The Trust Center admits a secured rejoin of a device it does not know with network-level membership (§7.5, "Secured rejoins of devices the Trust Center does not know"), controlled by the zigbee-rs setting `BdbAttributes::trust_center_admit_secured_rejoins` (default true, `zigbee-bdb/src/attributes.rs:207,297`). No ZRHP command changes it today. After an impostor was admitted and removed, it still holds the network key and can come back by a secured rejoin until a key rotation completes.

- Config **`0x000E tc_admit_secured_rejoins`** (`u8` 0/1, default 1; volatile like `0x000C`: survives `NWK_LEAVE_RESET` and formations, not a reboot; the host replays it after `EVT_NCP_READY`). 0: an unknown device's secured rejoin is answered with Remove-Device, as products with the strict policy do today (§7.5). `UNSUPPORTED_COMMAND` from firmware without it.
- Use in a spoof response: set 0, remove the impostor, rotate the network key with `SEC_ROTATE_NETWORK_KEY` **mode 1 (unicast)**, wait for `EVT_NETWORK_KEY_SWITCHED`, set 1 again (or keep 0).
- Limits, stated so hosts do not over-promise: broadcast rotation (mode 0) sends the new key under the current network key, which the impostor holds, so it never excludes it (§7.5, "No unicast network key"). Unicast rotation sends the new key under each member's link key; a member still on the default global link key (legacy devices, `tc_require_key_exchange` 0 by default, config `0x000C`) receives it under the well-known key, so a listening impostor learns the new key as well. **Rotation excludes an impostor only when no member holds the global link key.**
- Conformance: refusing a rejoin and sending Remove-Device are Trust Center decisions ([R22] §4.7.3.4, §4.4.4); unicast key update is the BDB-suggested method ([BDB3.1] §5.6.1 Table 9, `networkKeyUpdateMethod` 0x01).

---

## 7. Rejected and deferred

| ID | Idea | Reason |
|---|---|---|
| R1 | A hint in the Leave (target EPID/channel), a "handoff" Leave | `Mgmt_Leave_req` ([R22] §2.4.3.3.5) has no such field; NWK Leave options bits 0–4 are reserved ([R22] §3.4.4.3.1). Z5 is the conformant alternative. |
| R2 | B opens a narrow window on the device's last channel | B's network exists on one channel. A factory-new device scans all channels ([BDB3.0.1] §8.2). Nothing to gain; channel tricks would move B. |
| R3 | `EVT_DEVICE_SEEN_ELSEWHERE` from beacons or overheard frames | Beacons carry no IEEE; frames of another PAN or channel are filtered; a promiscuous radio on another channel takes the NCP off its own network. The target hub reports the join with the IEEE (`EVT_DEVICE_JOINED`), which is authoritative. |
| R4 | Merging networks by distributing one network's key to the other and switching PAN/channel | Devices keep their Trust Center EUI64 and unique keys; the result is a Trust Center replacement in disguise ([R23] §4.7.4 handles that only with its swap-out procedure). Non-conformant, and it sends a network key across networks. |
| R5 | Exporting a device's TCLK from A and importing it on B for a move | The device discards it at the leave ([BDB3.0.1] §9.4); it is bound to A's Trust Center EUI64. Only device-owned secrets (install-code keys) are useful, and the host already has them. |
| R6 | Touchlink join/steal | §5.1. |
| D1 | `Mgmt_NWK_IEEE_Joining_List_rsp` distribution to routers ([R22] §2.4.4.4.11; [BDB3.1] §5.6.3 "MAY") | Routers use the list to filter Enhanced Beacon Requests ([R22] Annex D.9.1.2), which 2.4 GHz joiners do not send. Revisit for sub-GHz. |
| D2 | R23 Trust Center Swap-out ([R23] §4.7.4) | Relevant to whole-network replacement with a new coordinator EUI64, not to device moves. |

---

## 8. Vectors and validation

- `host-protocol-vectors/messages.json`: `SEC_SET_ADMISSION` (each mode, each error), `SEC_GET_ADMISSIONS` paging, `NWK_PERMIT_JOIN` with bits 2–3, `EVT_DEVICE_JOINED` with and without the appended fields (old decoders must accept both), `TL_*`.
- Trust Center unit tests: mode 1 registers origin 0 provisional; bit1 + bit2 window refuses an unlisted association; bit1 alone refuses mode 1; deny refuses association, Trust Center rejoin (no Transport-Key) and a secured rejoin (Remove-Device); entries expire by TTL; a second association under a consumed entry is refused with `deny_reason` 7 and a replaced entry admits again; an impostor under a mode 2 entry does not consume it; bit3 refused while a mode 1 entry is held, and closes a mode-2-only window after the last authorization; config `0x000E` 0 answers an unknown secured rejoin with Remove-Device.
- NCP over the in-memory host link with a mock MAC: replay after `EVT_NCP_READY`; counters.
- Hardware gates (proposed names): **MIG1** a router admitted by a mode 1 entry through a third-party router while an unlisted device in the same window is refused (sniffer: no Transport-Key to it); **MIG1b** an impostor with a listed IEEE (a zigbee-rs router with an overridden IEEE): consumes a mode 1 entry, the real device gets `deny_reason` 7, re-arm admits it; under a mode 2 entry the impostor is removed at the delivery deadline; **MIG2** deny entry refuses association and Trust Center rejoin of a reset device; **MIG3** Touchlink scan/identify/reset of a Touchlink-capable bulb near the NCP; **MIG4** a zigbee-rs device moved by Restart Device ignores another open network. The hub RFC's gates MV1–MV10 exercise these end to end.

## 9. Open questions

1. Should `SEC_SET_INSTALL_KEY` reject the well-known key explicitly (`INVALID_PARAMETER`), so that no host can weaken a bit1 window by accident?
2. Is 16 entries enough on full images for merges (waves of 16), or should it follow `max_tc_devices`?
3. Should Z4 live in the NETWORK group (proposed) or a new group (`0x0Bxx`, endpoint 2)?
4. Z5: should the fall-back to normal steering be configurable per product?
5. Should a consumed mode 1 entry be re-armed automatically by the NCP on a `deny_reason` 7 refusal (faster, but lets two devices hold the same IEEE at once), or only by the host (proposed)?
