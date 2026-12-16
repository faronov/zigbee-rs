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

## Hardware validation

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
