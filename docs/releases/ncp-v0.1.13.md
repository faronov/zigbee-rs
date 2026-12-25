# ZRHP NCP 0.1.13

Changes since `ncp-v0.1.12`. ZRHP stays at protocol 1.0, and hosts written
for 0.1.12 keep working. A small release with one fix.

**Update if you changed or restored your Zigbee radio** and battery devices
have not answered since.

## A battery device that was lost comes back by itself (#153)

Battery devices sleep and ask their parent for messages now and then. A
radio that was replaced, reset, or restored from a backup without the device
no longer knows that it is the parent. The device does not notice: its
questions are still acknowledged, and its reports may still arrive. But
nothing sent to it does: no settings, no commands, no answer to a read.

The NCP now asks such a device to join again, as the Zigbee specification
requires. The device does that with the keys it has. Joining does not have to
be open, and nobody has to press a button.

- **How long it takes:** the NCP first listens for 3 minutes after its own
  start or a restore. Then the device has to ask twice: a sensor that asks
  every 30 seconds was back in 3 to 4 minutes, one that asks once an hour
  needs up to two hours.
- **It works for devices that asked this radio directly.** A device behind
  another router needs an update of that router if it is a zigbee-rs one.
- **It needs a device that follows the request.** The Zigbee specification
  requires that. We tried it with zigbee-rs sensors only, not with battery
  devices of other makers. One that ignores the request is no worse off than
  before.
- **A device you removed is not brought back.** If it slept while it was
  removed, it is sent away when it asks again. After a restart of the radio it
  is asked to join like a lost one, and the hub has to remove it again;
  zigbee-rs-hub does that by itself.

## Not noticeable in an NCP

- **Geniatech GTW360 behind MCUboot (`gtw360-mcuboot`):** this image now logs
  errors only, no warnings, to make room for the fix. It is still **untested:
  nobody has run it on that gateway.**
- #148, #150 and #152 change code that the NCP images contain, but nothing a
  host or a user of the NCP sees.
- Everything else since 0.1.12 (#147, #149, #154) is for routers and sensors
  built with zigbee-rs, and is not in the NCP images. That includes the
  sensor's side of a lost parent (#154): a sensor needs new firmware for it.

## Before you update

- **Network, devices and Green Power pairings are kept**, as with every update
  of the app. Hosts need no change.
- **Leave Green Power switches alone for a minute before the update**, as the
  notes of 0.1.12 say.
- **Signed `FW_*` files** are signed with the same key as 0.1.12.
- **Going back to 0.1.12** is possible with an upload in the hub (through the
  ESP32-H2's boot loader) or with a debug probe. An `FW_*` update to an older
  version is refused, as before.

## Known

- **A radio that heard almost nothing for two minutes (#156)**, seen once on an
  ESP32-H2 with 0.1.12. It recovered by itself. The cause is not known, and this
  release does not change it.

## Hardware validation

CI's builds of this version, unsigned, on three boards. Two have a test network
of their own, the third is in daily use. All were returned to what they ran
before.

**A lost battery device (#153).** A second EFR32MG24 board played a sensor that
asks for messages every 30 seconds and does not notice a lost parent by itself,
as a bought one may not. Its entry was taken out of the radio by a restore;
joining stayed closed.

| | EFR32MG24, BRD4187 | ESP32-H2, ZBBridge-PR2 |
|---|---|---|
| 0.1.12: the sensor | stayed lost for 14 min, 0 of 2 commands answered; its reports still arrived, so the hub showed it as available | stayed lost for 14 min (the run in #153) |
| 0.1.13: the sensor came back after | 3 min 26 s after the update; 3 min 22 s after a restore | 3 min 16 s after a restore |
| Commands afterwards | 6 of 6 | 3 of 3 |

On the EFR32MG24 the first line is the usual case: the sensor was lost on 0.1.12,
then the radio was updated, and nothing else was done.

**Everything else is as in 0.1.12:**

| | EFR32MG24, BRD4187 | ESP32-H2, ZBBridge-PR2 | ESP32-H2, Thread BR board |
|---|---|---|---|
| Update | through its J-Link | by the hub, 46 s | by the hub, 45 s |
| Network, key, devices kept; frame counter only up | yes | yes | yes |
| Green Power presses heard directly | 43 of 43 | 34 of 34 | not run |
| Presses that only a router hears, sent once | 91 of 95 | 29 of 30 | not run |
| The same, each sent three times | 50 of 50, none counted twice | not run | not run |
| Ignored after 40 fast presses and a hard reset | 0 | 0 | not run |
| Ignored after 40 fast presses and an announced restart | not run | 0 | not run |
| Two-way pairing answered by the NCP itself | not supported, as before | 8 of 8 | not run |
| Old counters, a wrong key, forged pairing frames | refused | refused | not run |

- **The five missed router presses** are most likely single frames lost on air:
  the test board sends such a press once, without an acknowledgement. Sent three
  times, none was missing.
- **A joined router** (ZBBridge-PR2) answered 10 of 10 reads. Seen once and not
  explained: when that router came back after about an hour away, the first 6
  reads failed with "no route", then all were answered. Four tries to repeat it,
  with shorter absences and a restart of the radio, gave 10 of 10 each time.
- The Thread BR board is in daily use, so only the update, an announced and a
  hard restart, the network and the counters were checked there. The IKEA remote
  on it was heard again afterwards.

### Not run on this version

- The ESP32-H2 and ESP32-C6 DevKit images, the EFR32MG24 image for the SONOFF
  Dongle Max (the same source as the BRD4187 build, other pins), the nRF52840
  images and the CC2652P7 (no unit). The fix does not change their radio drivers;
  it uses what they already do for their own sleeping devices.
- GTW360: untested, as before.
- A battery device of another maker as the lost one.

## Images

CI's builds of this version, against those of 0.1.12. "RAM" is what is left for
the stack and, on the ESP32, the heap.

| Image | Flash 0.1.12 | Flash 0.1.13 | Change | Flash left | RAM |
|---|---:|---:|---:|---:|---:|
| ESP32-C6 USJ | 810,112 B | 811,264 B | +1,152 B | 1,154,816 B | -104 B |
| ESP32-H2 USJ | 793,568 B | 794,720 B | +1,152 B | 1,171,360 B | -104 B |
| ESP32-H2 Thread BR, 4 MB | 803,040 B | 804,288 B | +1,248 B | 1,161,792 B | -112 B |
| ESP32-H2 Thread BR, 2 MB | 803,040 B | 804,288 B | +1,248 B | 113,216 B | -112 B |
| ESP32-H2 ZBBridge-PR2 | 803,024 B | 804,272 B | +1,248 B | 113,232 B | -104 B |
| EFR32MG24 Dongle-M | 491,616 B | 493,152 B | +1,536 B | 891,296 B | -512 B |
| CC2652P7 | 481,596 B | 483,036 B | +1,440 B | 65,828 B | -72 B |
| nRF52840 DK, UART | 485,780 B | 487,252 B | +1,472 B | 397,484 B | -104 B |
| nRF52840 DK, USB | 496,228 B | 497,732 B | +1,504 B | 387,004 B | -104 B |
| nRF52840 PCA10059 | 496,948 B | 498,452 B | +1,504 B | 251,116 B | -104 B |
| nRF52840 MDK dongle | 496,164 B | 497,668 B | +1,504 B | 333,820 B | -104 B |
| nRF52840 MDK dongle, Open Bootloader | 496,236 B | 497,740 B | +1,504 B | 251,828 B | -104 B |
| nRF52840 ProMicro | 496,172 B | 497,676 B | +1,504 B | 165,876 B | -104 B |
| GTW360 | 489,656 B | 490,864 B | +1,208 B | 393,872 B | -104 B |
| GTW360 behind MCUboot | 469,088 B | 433,604 B | -35,484 B | 36,412 B | -104 B |

All layout and stack checks pass.
