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
Each board was restored afterwards. The NCPs' network storage was kept
as the new firmware had left it, so frame counters never went back.

### Release candidate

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
    on 0.1.7 except `network/diagnostics` (see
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
  - **24 h soak.** See below.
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
  - The signed path, with this release's own envelopes, is tested on the
    release candidate's assets.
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
- **Not in this release:** the S31 work.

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

<!-- sizes: from the release pull request's CI build against ncp-v0.1.8 -->

## Upgrade notes

- **Hosts.** No change is needed.
  - **Cookie.** An NCP reset now always shows a new cookie, so a host
    sees a restart and resumes in full. Hosts that trusted an unchanged
    cookie after a reset (zigbee-rs-hub up to its NCP-reset fix) now
    resume correctly.
  - **Diagnostics.** `DIAG_GET_COUNTERS` reports more counters: the
    concentrator's (`0x0307`–`0x030C`), Route Record events
    (`0x070B`–`0x070D`) and install-code admission (`0x0506`). On the
    Dongle-M that is 77 counters instead of 67. A host that turns each
    counter into JSON spends a little more time on the larger answer: on
    a classic ESP32 hub, `network/diagnostics` took about 9 ms more. Each
    counter group alone costs the same as on 0.1.8, and the link is
    unchanged.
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
