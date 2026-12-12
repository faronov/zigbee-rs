# ZRHP NCP 0.1.9

Changes since `ncp-v0.1.8`. ZRHP stays at protocol 1.0, and hosts written
for 0.1.8 keep working. What is new:

- The NCP's host link keeps its frames in shared byte pools instead of one
  640-byte slot per frame. Static RAM is about 15 KB lower on the ESP32-H2
  and EFR32MG24 images and 6 KB lower on the CC2652P7 (#76, #77).
- Every boot draws a new session cookie, so a host can tell an NCP
  restart from a link resynchronisation (#78).
- On the SONOFF ZBBridge-PR2, the H2's link to the S3 has RTS/CTS flow
  control and runs at up to 2 Mbaud (#70).
- The ESP images' flash layout is checked at build time (#81).
- This is the first release whose `FW_*` update files are signed.

## Hardware validation

Every probe access went through hwlab, with a full flash backup first.
The NCPs' network storage was kept as the new firmware had left it, so
frame counters never went back. Both ESP32-H2 boards keep this release
installed.

### Signed `FW_*` update (`ncp-v0.1.9-rc.1`)

The release candidate's own files, downloaded from its GitHub release:
the manifest signature and all 40 file statements verified with the
committed release keys, and each `-fw-signed.bin` matched the manifest's
SHA-256. `hubctl` (zigbee-rs-hub main) streamed them over `FW_*` through
the board's S3 in bridge mode. The S3's hub then resumed the network on
the trial image, and `FW_CONFIRM` went from its console (the hub confirms
by itself only a trial it started). Network frame counters only went up
across every step.

- **ESP32-H2 v0.1 (Thread BR board, 921,600 with RTS/CTS)** and **ESP32-H2
  v1.2 (ZBBridge-PR2, 2 MB, 2 Mbaud with RTS/CTS):**
  - **Update.** The 779 KB envelope went into the inactive slot,
    `FW_FINISH` verified it, and `FW_ACTIVATE` booted it on trial
    (`reset_reason` 5). The hub resumed the network with its device, and
    `FW_CONFIRM` made the slot the running one.
  - **Rollback, trial window.** On the Thread BR board a second trial was
    left unconfirmed: after the 10-minute window the NCP went back to the
    confirmed slot and the hub resumed the network.
  - **Rollback, reset.** On the PR2 a second trial was reset before
    `FW_CONFIRM`: it booted the confirmed slot again.
  - **Refused files (PR2).** An envelope with one byte of its signature
    changed was refused at `FW_FINISH` (`ACCESS_DENIED`), one with a byte
    of the image changed while it was written (`SECURITY_ERROR`). The
    target slot was left empty and the NCP kept running.
- **Upgrade from 0.1.8.** On the Thread BR board the candidate's signed
  file also went over 0.1.8 through `FW_*` and was confirmed by the hub.
- **Known issue.** `FW_FINISH` verifies the whole image from flash and
  checks the signature in one step: about 18–20 s on the ESP32-H2, during
  which the NCP does not answer its host. The host link times out and
  resynchronises with the same cookie; the hub's library then gets the
  answer and continues. A host that does not wait for the
  resynchronisation loses `FW_FINISH`'s answer; the slot is verified all
  the same (`FW_GET_SLOTS` shows it staged).

### This release's source

The images of the release pull request's dry run (unsigned), installed
on both H2 boards through the hub's radio firmware update (ROM loader,
network kept):

- Four NCP resets each (two `SYS_RESET`, two EN pulses): four restarts
  with a new cookie each, and the hub resumed the network every time.
- Echo round trips as on the candidate (13.3–13.5 ms mean); on the PR2 a
  30 s flood of 480-byte echoes at 2 Mbaud ran at 119/s with no lost or
  corrupted frame and no UART overflow.
- The PR2's joined router was interviewed again; the Thread BR board's
  battery remote kept reporting.
- **Not run on hardware with this source:** the EFR32MG24, CC2652P7 and
  nRF52840 images. #91 changed every NCP's setup code; on hardware it ran
  in the ESP32-S31 builds.

### Soak

- **ZBBridge-PR2, 0.1.9 candidate build:** about 71 h under the hub with a
  joined router: no NCP restart, no bad frame, and no link retransmission
  after the first 11 h.
- **Thread BR board, `ncp-v0.1.9-rc.1`:** about 50 h with a battery
  remote: no NCP restart, no retransmission, no bad frame.

### Candidate build (before `-rc.1`)

Builds from the release source, before the tag (version 0.1.9).
zigbee-rs-hub came from its main branch (the hub that runs the
coordinator's pump on its lifecycle thread) or from the release already
installed on each board.

- **SONOFF Dongle Max (EFR32MG24 Dongle-M).**
  - **Install.** The hub's radio firmware update (Gecko bootloader,
    XMODEM) took the GBL with no block sent again. The NCP logged
    "NV journals preserved", and the hub resumed the network with its
    devices.
  - **Back to 0.1.7 and forward again.** The same path went
    0.1.9 → 0.1.7 → 0.1.9 → 0.1.7, each time keeping the network.
  - **Session cookie.**
    - 135 NCP resets in a row while the hub stayed up gave boots 7 to
      141 of the counter, with no gaps, and 135 different cookies.
    - The hub took each reset as a restart, resumed in full each time
      (136 resumes), and the network stayed up.
    - The identity journal wrapped its sector (more than 128 records)
      without an error.
    - Five more resets, each followed by a hub restart, gave boots 2 to
      6 and five more cookies.
  - **API load.** 30 rounds of the hub's diagnostics, health, backup and
    paths requests, a 12-request burst and an energy scan, on the same
    hub image as with 0.1.7. Nothing failed, and the link showed no
    retransmissions, NAKs or overflows. Every request took as long as
    on 0.1.7 except `network/diagnostics`, which carries the counters
    added in 0.1.8 (see
    [Upgrade notes](#upgrade-notes)).
  - **Join.** A zigbee-rs EFR32MG24 router built from the release source
    joined and was interviewed.
- **ESP32-H2 v1.2 (ZBBridge-PR2, 2 MB, 2 Mbaud with RTS/CTS).**
  - **Install.** The hub's ROM-loader update wrote the app over 0.1.8
    and kept the network.
  - **Resets.** Ten NCP resets (five `SYS_RESET`, five EN pulses) were
    ten restarts with a new cookie each; the hub resumed every time.
  - **Throughput.** Echo floods were as fast as on 0.1.8: 229/s at
    64 B, 119/s at 480 B, with no link errors.
  - **Rate switch.** `SYS_SET_UART` moved the link 2 M → 1.5 M → 2 M.
  - **Flow control.** The S3's receive side was stopped for 300 ms every
    2 s under a 480-byte flood. The H2 waited on CTS: no byte was lost,
    with no UART overflow, no full receive ring and no bad frame.
  - **1 h flood at 2 Mbaud.** 423,871 echoes of 480 B, none lost or
    corrupted, 118/s throughout.
  - **Join.** A zigbee-rs EFR32MG24 router joined and was interviewed.
- **ESP32-H2 v0.1 (Espressif Thread Border Router board, 4 MB, 921,600
  with RTS/CTS).**
  - **Install.** 0.1.9 went over 0.1.7 through the hub's ROM-loader
    update, keeping the network and its device. Echo round trips were the
    same as on 0.1.7.
  - **Resets.** Ten resets were ten restarts with a new cookie each; the
    hub resumed every time.
  - **Join.** A zigbee-rs EFR32MG24 router joined and was interviewed.
- **In-band `FW_*` update (ESP32-H2, both boards).**
  - **What ran.** The NCPs ran a `dev-unsigned-fw` build of this source.
    The release app was sent to each as a plain image: 778 KB, in 27 s on
    the Thread BR board at 921,600 and 22 s on the PR2.
  - **Steps.** `FW_FINISH` verified the image and `FW_ACTIVATE` booted the
    trial (`reset_reason` 5). `FW_CONFIRM` succeeded once the hub had
    resumed the network.
  - **After confirming.** An echo stress of 18,032 frames had no
    mismatch and no retransmission.
  - The signed path is in
    [Signed `FW_*` update](#signed-fw_-update-ncp-v019-rc1).
- **Not run:** CC2652P7 (no board in the lab), ESP32-C6, nRF52840.

## Host link in byte pools (#76, #77)

- **In-order frames.** A frame that arrives in order is handed to the
  stack straight from the receive buffer; nothing is copied.
- **Storage.** Frames kept for retransmission and frames that arrive
  ahead of a lost one now share fixed byte pools in each direction:
  - 4 KiB to send and 1.25 KiB to receive;
  - `compact` images (CC2652P7): 2.5 KiB to send and 1.25 KiB to receive.
- **Effect on the link.**
  - A full send pool waits for acknowledgements, as a closed window
    always did.
  - A frame that arrives out of order and does not fit is dropped and
    counted (`rx_overflow`); the host sends it again.
  - On the wire nothing changes.
- **Fairness (#77).** An attempt that fills nothing because the send pool
  is full no longer counts against an endpoint's turn.

## A new session cookie at every boot (#78)

ZRHP spec 5.5 asks for a new random, non-zero cookie at every boot. A host
uses it to tell a restarted NCP, which needs a full resume, from a link
resynchronisation.

- **EFR32MG24.** There is no proven TRNG on this chip.
  - The NCP keeps a boot counter in its identity window and mixes it into
    the cookie. Consecutive boots never repeat a cookie.
  - Until a network is formed, the boots erase everything except the
    identity window, so the counter is kept.
  - Before this release, every boot of the Dongle-M showed the same
    cookie.
- **ESP32-H2 and ESP32-C6.** The cookie is drawn from the hardware RNG,
  using SAR-ADC entropy (`TrngSource`), and the ADC is released before
  the radio starts.
- **CC2652P7 and nRF52840.** Unchanged: they already use their hardware
  RNG.

## SONOFF ZBBridge-PR2: RTS/CTS and 2 Mbaud (#70)

- **Lines.** The H2 image built for the PR2 (`zbbridge-pr2`) uses the
  board's spare lines GPIO11 and GPIO12 for RTS and CTS.
- **Rate.** The image starts at 921,600 with flow control.
  `SYS_SET_UART` accepts 1,500,000 (RTS/CTS only) as well as 2,000,000.
  `SYS_GET_INFO.board` reports `sonoff-zbbridge-pr2`.
- **Receive ring.** A ring that fills while flow control is on no longer
  loses the bytes RTS had held back.
- **Lab image.** `uart-stall-lab` (HIL only) holds RTS for 300 ms every
  2 s to check that a host obeys CTS.

## Other changes

- **Flash layout check (#81, #79).** The ESP C6 and H2 images start
  `.text` on its own 64 KiB flash MMU page. CI checks the layout of every
  ESP image, and `esp_release.py assemble` refuses an app that would share
  a page. The NCP images' size is unchanged. #79 fixed the same problem in
  the ESP32-C5 sensor image (not an NCP image).
- **Relative source paths (#72).** Panic and log locations name sources
  relative to their package. This saves 1–4.5 KB on images that keep
  locations.
- **Internal restructuring (#71, #73, #74, #75).** The runtime, APS and
  NWK modules were split. Nothing changes in behaviour.
- **Device zoo (#69)**, an EFR32MG24 router image with rarer device kinds
  for testing hosts, and the web flasher's label for the hub's Matter
  image (#80). Neither is an NCP image.
- **ESP registers through the chip PAC (#86).** The C6/H2 MAC's AES,
  eFuse MAC and SPI0 MMU accesses use the register blocks of the chip's
  PAC instead of fixed addresses. The generated code is equivalent.
- **Not in this release:** the ESP32-S31 work (#82, #83, #85, #87–#89,
  #92). CI builds an S31 NCP image (`s31-usj`) with the same version, but
  it is not part of the release set.

## Since the release candidate (`ncp-v0.1.9-rc.1`)

- **One NCP setup for every image (#91).** The composition and run loop
  of the ESP32-H2/C6, EFR32MG24, CC2652P7 and nRF52840 NCPs moved into
  `ncp-coordinator-app` (`setup`, `serve`). Same behaviour and wire
  protocol; `.text` +190 to +440 B, no RAM change.
- **nRF52840 USB images (#99).** The PCA10059, MDK Open Bootloader and
  MDK UF2 images start their RAM after the MBR's 8 reserved bytes. Before
  this fix their USB never enumerated behind the bootloader.
- **NCP status LEDs (#100), opt-in.** The PCA10059 shows the host link,
  the network, permit join and radio activity on its LEDs. The other
  images leave it off.
- **Web flasher (#93).** An image that no unit has run
  (`hardware_tested: false`) installs only after a confirmation.
- **`boards.json` (#94, #98)** carries the UART wiring of the Thread BR
  and ZBBridge-PR2 H2 images, checked against the board crate.

## Validation

- **Host-tested:**
  - the pools: reorder, compaction and drop; in-order traffic with an
    empty receive pool; room to send; the fault property test and the
    normative ARQ traces with pools; a differential fuzz against
    per-slot storage, including retransmitted bytes;
  - the boot counter and the cookie: a blank region opened twice keeps
    the identity window, and four boots give four different cookies;
    foreign data still erases everything;
  - the PR2 UART feature sets in CI.
- **Lab-tested on hardware:** see [Hardware validation](#hardware-validation).
- **Known issues:**
  - The EFR32MG24 counts about a thousand `rx_bad_frame` when a host
    probes it at the wrong rate before it finds 460,800. The ESP32-H2
    counts the same for the ROM boot message at each reset. These bytes
    arrive before the session and are harmless. This is unchanged from
    earlier releases.

## Images

CI builds of this release's source (the release pull request, #84)
against the 0.1.8 column of the `ncp-v0.1.8` notes. The release
workflow's own builds of the same source can differ by a few bytes (the
ESP32 apps by +16 B).

| Image | 0.1.8 | 0.1.9 | Change |
|---|---|---|---|
| ESP32-C6 USJ (app) | 783,344 B | 786,528 B | +3,184 B |
| ESP32-H2 USJ (app) | 766,416 B | 770,016 B | +3,600 B |
| ESP32-H2 Thread BR (app) | 774,752 B | 778,656 B | +3,904 B |
| ESP32-H2 Thread BR, no flow control (app) | 773,584 B | 777,184 B | +3,600 B |
| ESP32-H2 Thread BR, PTA (app) | 784,672 B | 788,560 B | +3,888 B |
| ESP32-H2 Thread BR, 2 MB (app, of 917,504 B) | 774,752 B (84.4 %) | 778,656 B (84.9 %) | +3,904 B |
| ESP32-H2 ZBBridge-PR2 (app, of 917,504 B) | — | 778,656 B (84.9 %) | new image |
| EFR32MG24 Dongle-M | 476,824 B | 480,416 B | +3,592 B |
| EFR32MG24 BRD4187 | 476,848 B | 480,448 B | +3,600 B |
| EFR32MG24 RF-BM-MG24B1 | 476,656 B | 480,264 B | +3,608 B |
| CC2652P7 dongle, flash | 469,440 B | 470,816 B | +1,376 B |
| CC2652P7 RF-BM-2652P4I, flash | 469,456 B | 470,824 B | +1,368 B |
| CC2652P7, static RAM | 120,396 B | 114,036 B | −6,360 B |
| nRF52840 DK (VCOM), flash | 472,868 B | 474,056 B | +1,188 B |
| nRF52840 DK (VCOM), static RAM | 183,864 B | 168,832 B | −15,032 B |
| nRF52840 USB images, flash | 483,132–483,204 B | 484,544–484,616 B | +1,412 B |
| nRF52840 USB images, static RAM | 173,308 B | 158,276 B | −15,032 B |

- **What grows.** The byte-pool link code, the boot counter and entropy
  of the session cookie and, on the ESP32 images, the line-rate and flow
  control code.
- **What shrinks.** The link's byte pools replace the fixed-size frame
  slots: static RAM drops by 15,032 B on the ESP32-H2 and nRF52840,
  14,848 B on the EFR32MG24 and 6,360 B on the CC2652P7.
- **Stack gates.** All layout and stack gates pass. The CC2652P7 NCP's
  resolved stack gap grows to 9,560 B (0.1.8: 3,200 B; minimum 2,048 B).

## Upgrade notes

- **Hosts.** No change is needed.
  - **Cookie.** An NCP reset now always shows a new cookie, so a host
    sees a restart and resumes in full. Hosts that trusted an unchanged
    cookie after a reset (zigbee-rs-hub up to its NCP-reset fix) now
    resume correctly.
  - **Diagnostics.** A host moving from 0.1.7 gets more counters from
    `DIAG_GET_COUNTERS`. The counters came with 0.1.8: the
    concentrator's (`0x0307`–`0x030C`), Route Record events
    (`0x070B`–`0x070D`) and install-code admission (`0x0506`). On the
    Dongle-M that is 77 counters instead of 67. A host that turns each
    counter into JSON spends a little more time on the larger answer: on
    a classic ESP32 hub, `network/diagnostics` took about 9 ms more than
    with 0.1.7. Each counter group alone costs the same on both
    versions, and the link is unchanged.
- **EFR32MG24.** Every boot writes one record to the identity window:
  64 bytes in a 2 × 8 KiB journal.
- **Signed `FW_*` files.** This release's `FW_*` update files are signed
  with the key that 0.1.8 introduced, so they install over `FW_*` on
  0.1.8. An unsigned or tampered file is refused. Images up to 0.1.7 do
  not trust the key, so they move to 0.1.9 once by a serial or USB flash
  or through the hub's radio firmware update.
- **Going back to 0.1.8.** No stored data format changed. On the
  Dongle-M, 0.1.7 resumed the network from the NV that 0.1.9 had
  written, identity records included.
