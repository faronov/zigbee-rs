# ZRHP NCP 0.1.10

Changes since `ncp-v0.1.9`. ZRHP stays at protocol 1.0, and hosts written
for 0.1.9 keep working. What is new:

- **`NWK_SET_MANUFACTURER_CODE` (0x010C) is supported (#106).** A host
  can set the manufacturer code of the coordinator's node descriptor,
  the one it answers `Node_Desc_req` with. Some Xiaomi/Aqara (LUMI)
  devices read it while they join and expect LUMI's code 0x115F;
  zigbee-rs-hub's LUMI join policy uses this request.
  - The setting is volatile, like `NWK_SET_TX_POWER`: it is kept across
    `NWK_INIT` and `NWK_LEAVE_RESET`, and an NCP reset brings back the
    image's 0x0000. The host replays it after a reset (spec 12.4).
  - No new capability bit: images up to 0.1.9 answer
    `UNSUPPORTED_COMMAND`, which a host treats as unsupported.
- **`NWK_REMOVE_DEVICE` removes a child of the coordinator (#113).** Until
  now the NCP answered it `UNSUPPORTED_COMMAND`, so a device removed by
  the host stayed in the durable child table when its own Leave was not
  heard (a sleepy device's unacknowledged broadcast). After every NCP
  boot it was restored, announced and imported by the host again
  (zigbee-rs-hub #303).
  - For a current child (flags bit0 and bit1 clear), the NCP asks it to
    leave (NWK Leave request, no rejoin) and evicts it from the live and
    durable child table, also when it never answers. A removal already
    under way answers `SUCCESS` again.
  - Not a current child: `NOT_FOUND`. Bit0 (rejoin) or bit1 (remove its
    children): `INVALID_PARAMETER`.
  - Hosts that already send the request (zigbee-rs-hub's removal) need
    no change: they take `NOT_FOUND` and `UNSUPPORTED_COMMAND` alike.
- **`FW_FINISH` and `FW_ACTIVATE` keep the host link up (#107)** (the
  ESP32 NCPs; measured on the ESP32-H2). Until now the NCP verified an image in
  one step without servicing its link: about 3.4 s for `FW_FINISH` and
  1.5 s for `FW_ACTIVATE` with a 780 KB image, long enough for the host's link to
  time out and resynchronise. The NCP now hashes the transferred file, the
  bytes the signature covers and the received ESP image while they arrive,
  checks the signature when `FW_FINISH` comes, and reads the staged image
  back in 2 KiB steps between passes of its loop, as many in one pass as
  fit about 16 ms. The answer goes out when the last step is done; meanwhile the NCP acknowledges frames, sends
  keepalives and answers other requests. `FW_FINISH` takes about 2.6 s and
  `FW_ACTIVATE` about 2.3 s, and the link is never quiet for more than one
  keepalive interval (500 ms).
  The checks are unchanged: the signature covers the whole image, and
  `FW_ACTIVATE` reads the staged image back again before it selects it.
  The staged image must also carry the digest the signed bytes carry.
- **A verification under way ends cleanly.** A new `FW_BEGIN` ends it
  like `FW_ABORT`. The waiting request is answered `INVALID_STATE` only
  if it belongs to the current host session. Work that stops without a
  result releases the loop instead of keeping it polling.
- **Web flasher site (#107):** for the boards zigbee-rs-hub installs, the
  release index also carries the in-band update file (`fw_update`) with
  its signed statement. A hub without TLS can then install it through the
  browser.
- **Web flasher site (#109):** a zigbee-rs-hub release from 0.7.1 on
  ships a small signed `release-manifest.json` that names a
  `release-manifest-full.json` (size and SHA-256). The site build and the
  browser check the full manifest against that entry before they read
  boards and files from it. NCP releases keep a single manifest and read
  as before; `tools/ncp-release/sign_manifest.py` stays identical to the
  hub's.
- **Documentation:** the book has a Russian translation under `/ru/`,
  and every README an `.ru.md` pair (#104); the web flasher has an
  EN | RU switch (#103); status claims were checked against master
  (#102). The NCP images do not change.
- **ZCL constant (#105):** IAS Zone type Personal Emergency is 0x002C
  (0x002D is Vibration/Movement). No NCP code uses it.
- **Examples (#112):** the ESP32-C5, C6 and S31 sleepy sensor examples
  declare a battery power source. Not an NCP image.
- **ZRHP proposal 0001 (#96):** device migration between hubs, a
  non-normative draft (docs only).

## Hardware validation

Every probe access went through hwlab, with a full flash backup first,
and every board was restored afterwards. Test networks only.

### This release's source

zigbee-rs-hub came from its main branch (with the LUMI join policy,
zigbee-rs-hub #272) on a Mac, or from the release installed on the
board. The joiner was a zigbee-rs EFR32MG24 Router (EK2703A) built from
the same source, and an nRF52840 sniffer recorded the air traffic.

- **EFR32MG24 BRD4187A on a WSTK** (VCOM, 115,200; this pull request's
  CI image, through the J-Link):
  - **Install over 0.1.3.** The NCP logged "NV journals preserved" and
    the hub resumed the stored network. A new network was then formed.
  - **`NWK_SET_MANUFACTURER_CODE`.** The hub reported it supported. With
    the code set to 0x115F, the decrypted capture shows the
    coordinator's `Node_Desc_rsp` to the joining Router with
    **Manufacturer Code 0x115F**. After the code went back to the default
    and the Router was removed and joined again, the same answer carried
    **0x0000**.
  - **Join.** Both joins used a unique Trust Center link key:
    Transport-Key, then Request-Key, Verify-Key and Confirm-Key
    `SUCCESS` in the capture. Device_annce came through each time.
  - **Reset.** A target reset through the J-Link: the host saw a restart
    with a new cookie and resumed in 410 ms. It sent the manufacturer
    code again 0.12 s later, as the setting does not survive a reset.
- **SONOFF Dongle Max (EFR32MG24 Dongle-M)**, the release dry run's GBL:
  - **Install over 0.1.9.** The hub on the dongle (zigbee-rs-hub 0.5.0)
    took the GBL through its radio firmware update (Gecko bootloader,
    XMODEM) after a network backup, in under a minute. The NCP came up as
    0.1.10 and the hub resumed the kept network. The link showed no NAK
    and no receive overflow.
  - **Back to 0.1.9.** The same path put the `ncp-v0.1.9` GBL back, again
    keeping the network.
  - That hub predates the manufacturer code request, so it was not
    exercised here.
- **nRF52840 PCA10059** (USB CDC-ACM, 921,600; the dry run's DFU
  package, through the stock Open DFU bootloader in 19.4 s):
  - **Start.** The NCP kept the journals of an earlier NCP install, and
    the hub adopted that network; `network/reset` then formed a new one.
  - **`NWK_SET_MANUFACTURER_CODE`** was accepted (`supported: true`).
    The dongle is the lab's sniffer, so this run has no capture; the
    answer on the air was checked on the EFR32MG24 above.
  - **Join.** The Router joined with a unique Trust Center link key
    (held by the NCP and in the hub's backup); interview complete.
  - **Reset.** `SYS_RESET`, then a hub restart on its store: a new
    cookie, the NCP restored its child from the durable table, and the
    hub resumed in 321 ms and sent the manufacturer code again.
  - **Leave and join again.** `devices/remove`: the Router left, joined
    again and was interviewed. The link showed no bad frame, NAK or
    receive overflow.
- **CC2652P7:** not run (no unit in the lab); build-only.

### `NWK_REMOVE_DEVICE` (#113)

The BRD4187A NCP and the EK2703A Router built from master with #113 (the
release source), zigbee-rs-hub as above, the sniffer on the network's
channel:

- **Session and join.** The NCP kept the stored NV, the hub formed a new
  network, and the Router joined and was interviewed. With the code set
  to 0x115F, both of the Router's joins got a `Node_Desc_rsp` with
  **Manufacturer Code 0x115F** in the capture.
- **Reset.** A target reset: a new cookie, resumed in 275 ms, "Restored
  1 children", the manufacturer code sent again.
- **Removal of a child that answers.** `devices/remove` (forced): the
  capture shows the coordinator's NWK Leave command to the Router with
  request set and rejoin clear; the Router left. After an NCP reset:
  "Restored 0 children", and the hub imported nothing.
- **Removal of a child that does not answer.** The Router was paired
  again, then its application was erased, so it went silent (as a
  sleepy device that never polls again). After the forced
  `devices/remove`, the coordinator sent the Leave command until it gave
  up, and evicted the child. After an NCP reset: "Restored 0 children",
  and the hub imported nothing.
- Both boards were restored from their backups afterwards.

### `FW_FINISH` and `FW_ACTIVATE` (#107, before merge)

A development build of this source (`0.1.10-dev`, `dev-unsigned-fw`, a
throwaway key added next to the release key) was installed through the H2
ROM loader on both ESP32-H2 boards (the Thread BR board's v0.1 and the
ZBBridge-PR2's v1.2). zigbee-rs-hub's `FW_*` update job (`hubctl serve`
through the S3 in bridge mode, a full flash backup first) then ran these
updates. The times are the host's, from request to answer:

| NCP verifying | Image | `FW_FINISH` | longest link silence | `FW_ACTIVATE` | silence |
|---|---|---|---|---|---|
| 0.1.9 (release) | signed 0.1.9, reinstalled | 3.35–3.36 s | 3.26–3.30 s, link lost and resynchronised | 1.46 s | 1.46 s |
| 0.1.10-dev | its own build, signed with the throwaway key | 6.04–6.08 s | 0.51–0.52 s | 5.78 s | 0.53 s |
| 0.1.10-dev | signed 0.1.9 release (downgrade, development build) | 6.00–6.02 s | 0.52 s | 5.76–5.78 s | 0.51–0.52 s |
| 0.1.10-dev, several steps a pass | its own build, signed with the throwaway key | 2.60 s | 0.51 s | 2.31 s | 0.51 s |
| 0.1.10-dev, several steps a pass | signed 0.1.9 release (downgrade, development build) | 2.61 s | 0.50 s | 2.35 s | 0.50 s |
| 0.1.9 (release) | signed 0.1.9, reinstalled | 3.4 s | 3.3 s, link lost and resynchronised | 1.5 s | 1.5 s |

The first 0.1.10-dev build took one step per loop pass: the NCP logged
381–383 steps per verification, the longest 4.4 ms, and 0.29 s for the
signature check. The current source takes steps while 16 ms of a pass
last. It was measured on the ZBBridge-PR2 only (the last three rows). It
logged 381–383 steps in 76 passes, the longest pass 19.3 ms, and 0.29 s
for the signature check. Each trial image came back with the
network and was confirmed. Both radios were left on the signed 0.1.9
release in both slots.

## Validation

- **Host-tested:** `NWK_SET_MANUFACTURER_CODE` (set, the serialised
  `Node_Desc_rsp` bytes, kept across `NWK_LEAVE_RESET`, set back; #106);
  `NWK_REMOVE_DEVICE` of a child, of a device that is not a child, and
  with bit0 or bit1 set (#113);
  the incremental verification, its steps and its ending by `FW_BEGIN`
  or `FW_ABORT` (#107); the web flasher's full-manifest checks (#109).
- **Lab-tested on hardware:** see [Hardware validation](#hardware-validation).
- **Known issues:** unchanged from 0.1.9. The EFR32MG24 counts about a
  thousand `rx_bad_frame` when a host probes it at the wrong rate before
  it finds 460,800; these bytes arrive before the session and are
  harmless.

## Images

The release workflow's dry run of #110 against the files of the
`ncp-v0.1.9` release. #113 came after it and adds 64 B to the EFR32MG24
BRD4187 image (a local build); the published files carry it.

| Image | 0.1.9 | 0.1.10 | Change |
|---|---|---|---|
| ESP32-C6 USJ (app) | 787,344 B | 791,424 B | +4,080 B |
| ESP32-H2 USJ (app) | 770,816 B | 774,896 B | +4,080 B |
| ESP32-H2 Thread BR (app) | 779,104 B | 783,920 B | +4,816 B |
| ESP32-H2 ZBBridge-PR2 (app, of 917,504 B) | 779,088 B (84.9 %) | 783,920 B (85.4 %) | +4,832 B |
| EFR32MG24 Dongle-M (GBL) | 481,160 B | 481,520 B | +360 B |
| CC2652P7 RF-BM-2652P4I (hex data) | 470,952 B | 471,224 B | +272 B |
| nRF52840 DK (VCOM) | 474,612 B | 474,508 B | −104 B |
| nRF52840 PCA10059 | 485,412 B | 485,844 B | +432 B |
| nRF52840 other USB images | 484,720–484,796 B | 485,144–485,220 B | +412 to +424 B |

- **What grows.** On the ESP32 images, the incremental hashing and the
  stepwise read-back of `FW_FINISH`/`FW_ACTIVATE` (#107). On every image,
  `NWK_SET_MANUFACTURER_CODE` (#106).
- **Static RAM** (CI): CC2652P7 114,064 B, nRF52840 DK 168,840 B,
  nRF52840 USB images 158,276–158,308 B. The CC2652P7 NCP's resolved
  stack gap is 9,876 B. All layout and stack gates pass.

## Upgrade notes

- **Hosts.** No change is needed. A host that wants the coordinator to
  answer with another manufacturer code sends `NWK_SET_MANUFACTURER_CODE`
  in every new NCP session; an older NCP answers `UNSUPPORTED_COMMAND`.
  A host's `NWK_REMOVE_DEVICE` of a child now removes it (#113); one
  that is not a child answers `NOT_FOUND`.
- **Signed `FW_*` files.** Signed with the same key as 0.1.9, so they
  install over `FW_*` on 0.1.8 and 0.1.9.
- **Going back to 0.1.9.** No stored data format changed. On the
  Dongle-M, 0.1.9 resumed the network that 0.1.10 had kept.

