# ZRHP NCP 0.1.18

Firmware for the Zigbee radio. **Update the hub to 0.7.10 or newer first.**

## What's new

- Battery devices that do not answer no longer block the others for minutes ([#262](https://github.com/faronov/zigbee-rs/pull/262))
- A command is sent again when the channel was busy: EFR32MG24, nRF52840, CC2652P7 ([#260](https://github.com/faronov/zigbee-rs/pull/260))
- Older ESP32-H2 chips: the levels in the channel scan are corrected ([#253](https://github.com/faronov/zigbee-rs/pull/253))

Your network and devices are kept.

## Details

Changes since `ncp-v0.1.17`. ZRHP stays at protocol 1.0, and hosts written for 0.1.17 keep
working.

## Battery devices

- **Devices that do not answer block the others for about one minute at a time, not for more
  than four (#262).** The radio keeps a message for a battery device until the device asks
  for it. It has 16 places for such messages (8 on the CC2652P7). When a hub starts and asks
  many devices whose batteries are empty, these places are all taken, and the other battery
  devices have to wait. A message that nobody fetched was repeated three times. Now it is not
  repeated, and the others get a turn about once a minute.

## Radio

- **On a busy channel a message is tried again (#260).** When other traffic left no gap, the
  radio gave a message up at once, and the command failed. Now it tries up to three more
  times, 1.5 seconds apart. This is for the EFR32MG24, nRF52840 and CC2652P7. The ESP32
  radios do not check the channel before they send.
- **ESP32-H2: the channel scan of some older chips showed the channels too quiet (#253).** The
  scan now gets the correction that received messages already had: 10 dB, a value from
  Espressif's library. It is the same for every channel.
- **A message to a group is sent once (#255).** If the host asked for a confirmation, which
  a group cannot give, the radio sent it four times.

## Updates

- **ESP32: the part that checks a new version at its first start, and goes back to the old
  one when it does not work, has moved (#261).** Other products can use it now. It works as
  before.

## Before you update

- **Network, devices and Green Power pairings are kept**, as with every update of the app.
- **Leave Green Power switches alone for a minute before the update**, as the notes of
  0.1.12 say.
- **A battery device that asks for messages less than once a minute** can miss the first
  command after a start of the radio. Send it again.
- **Signed `FW_*` files** are signed with the same key as 0.1.17.

## Going back to 0.1.17

**It is safe while the NCP has a running network.** The stored data have the same format in
both directions, and the counters only go up.

An `FW_*` update to an older version is refused, as before. Use an upload in the hub (it
goes through the ESP32-H2's boot loader) or a debug probe.

## For devices with this stack

These changes are in the same source. They reach you with the next firmware of the sensor or
router, not with this NCP.

- **On a busy channel a sensor tries again, too (#260),** and a value that was never sent is
  reported again. On a channel that stays busy this costs battery.

## For hosts

- **No new command, event or status.**
- **A busy channel no longer ends an acknowledged unicast at once with `0xD1` (route
  error).** The result is the ACK, or `NO_ACK` after about 6 seconds. `0xD1` comes when a
  later try was on air and the next device did not take it. That the NCP accepted a request
  does not mean that the frame was on air. Broadcasts and unicasts without an ACK request
  still fail at once.
- **`NO_ACK` for a silent battery device comes after about 65 seconds,** not after 262. A
  device is silent when it has not asked for messages for 64 seconds, or for longer than its
  own interval. A device that asks less often and was heard since the start is still waited
  for.
- **`tx_options` bit 0 is ignored for groups and broadcasts.**
- The details are in the
  [host protocol](https://faronov.github.io/zigbee-rs/advanced/host-protocol.html),
  section 7.3.

## Known

- **Many silent battery devices at the same time still block the others for about a minute
  (#250).** Places kept free for devices that do answer are planned.
- **Battery devices behind a router** still wait longer after a lost confirmation. The NCP
  does not see when such a device takes its message.
- **A device that leaves while the hub is away can stay in the hub's list.** The message to
  the hub is lost when the hub restarts at that moment.
- **ESP32: messages can be lost while the host searches for networks,** and no counter shows
  them.
- **An ESP32 update that hangs at its first start, or crashes very early, does not go back
  by itself.** The hub's full installation helps, or a cable. This is not new.
- **A device that starts its frame counter at 0 again without a key exchange** (older Zigbee
  devices), and a router in the radio's own range that was erased: they are refused until
  the radio restarts.
- **EFR32MG24: no dBm values in the channel scan,** only the relative energy.
- **After a restore, some devices cannot get a new network key (#165).**
- **A radio that heard almost nothing for two minutes (#156)**, seen once with an older
  version of the ESP32-H2 NCP. The cause is not known.
- **Reads that fail for some seconds after a router came back (#159).**

## Hardware validation

Builds of this source without the release signature. The Thread BR board is in daily use, the
others had a test network.

| | ESP32-H2, ZBBridge-PR2 (2 MB) | ESP32-H2, Thread BR board (4 MB) | ESP32-C6 (4 MB) | EFR32MG24, BRD4187 |
|---|---|---|---|---|
| Update to this version and back | from 0.1.16 and 0.1.17, back to 0.1.17 | from 0.1.17 and back, a remote control heard | not run | from 0.1.17 and back |
| Way back after an update that fails or is interrupted (#261) | passed | not run | passed | not on this chip |
| Silent battery devices: longest wait of another one (#262) | not run | not run | not run | 66 s, with 0.1.17 249 s |
| Busy channel: sent again afterwards (#260) | not on this chip | not on this chip | not on this chip | 10 of 10, with 0.1.17 0 of 10 |
| 30 minutes of link load, a quiet half hour | no error | not run | not run | not run |

The ESP32-C6 had a network without devices.

**The corrected channel scan (#253) is not confirmed by a measurement.** The Thread BR board has
such a chip, but the traffic on the air changed the levels by more than the correction from one
scan to the next, with the same version, too. Host tests cover the calculation.

Not run on a board: CC2652P7, nRF52840, ESP32-C5 and S31, messages to groups (#255), Green
Power, battery devices of other makers, a real power cut.

## Images

Against 0.1.17. "RAM" is the change in what is left for the stack and, on the ESP32, the
heap. Both versions come from local builds with CI's commands.

| Image | Flash 0.1.17 | Flash 0.1.18 | Change | Flash left | RAM |
|---|---:|---:|---:|---:|---:|
| ESP32-C6 USJ | 828,544 B | 830,560 B | +2,016 B | 1,135,520 B | +8 B |
| ESP32-H2 USJ | 811,984 B | 814,032 B | +2,048 B | 1,152,048 B | +8 B |
| ESP32-H2 Thread BR, 4 MB | 820,880 B | 822,848 B | +1,968 B | 1,143,232 B | +0 B |
| ESP32-H2 Thread BR, 2 MB | 820,880 B | 822,848 B | +1,968 B | 94,656 B | +0 B |
| ESP32-H2 ZBBridge-PR2 | 820,864 B | 822,848 B | +1,984 B | 94,656 B | +0 B |
| EFR32MG24 Dongle-M | 507,080 B | 507,496 B | +416 B | 876,952 B | +0 B |
| CC2652P7 | 496,116 B | 496,480 B | +364 B | 52,384 B | +0 B |
| nRF52840 DK, UART | 500,312 B | 500,616 B | +304 B | 384,120 B | -24 B |
| nRF52840 DK, USB | 510,356 B | 510,684 B | +328 B | 374,052 B | -24 B |
| nRF52840 PCA10059 | 511,028 B | 511,348 B | +320 B | 238,220 B | -24 B |
| nRF52840 MDK dongle | 510,292 B | 510,612 B | +320 B | 320,876 B | -24 B |
| nRF52840 MDK dongle, Open Bootloader | 510,364 B | 510,684 B | +320 B | 238,884 B | -24 B |
| nRF52840 ProMicro | 510,300 B | 510,620 B | +320 B | 152,932 B | -24 B |
| GTW360 | 504,092 B | 504,384 B | +292 B | 380,352 B | -24 B |
| GTW360 behind MCUboot | 445,324 B | 445,748 B | +424 B | 24,268 B | -24 B |
