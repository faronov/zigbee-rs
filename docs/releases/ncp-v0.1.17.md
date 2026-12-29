# ZRHP NCP 0.1.17

Changes since `ncp-v0.1.16`. ZRHP stays at protocol 1.0, and hosts written for
0.1.16 keep working. This release is about battery devices: they answer again
sooner when a radio message was lost, and a device that was reset can always come
back. EFR32MG24 radios measure the channels correctly now.

> **Update your hub first.** The radio now reports a lost message sooner. A hub that then
> sends a "toggle" once more can switch a light twice. zigbee-rs hub does not do that from
> version 0.7.10 on.

## Battery devices

- **A lost confirmation no longer blocks a device for up to a minute (#247).** A battery
  device fetches its messages from the radio and confirms them. When that confirmation got
  lost, the radio noticed it only after about 10 seconds, and in the first 10 minutes
  after a restart or an update after 66. Until then a hub that sends one message at
  a time sent the device nothing. Now the radio notices it 1.5 seconds after the device
  took the message. You notice it most where other Zigbee networks or Wi-Fi are busy on
  the same channel, and right after an update.
- **A device that was reset comes back in every case (#240).** Some devices count their
  messages from 0 again after a reset. If such a device was paired again through a router
  and later wanted to talk to the radio itself, the radio took its messages for old ones
  and refused them until the next restart. Now it forgets the old number when the device
  has proved its new key.
- **A repeated message does not reach the wrong device (#249).** When a device got
  another address while a message to it was still open, the message was sent to the old
  address once more, where another device may be by now. The repetition ends now.
- **Two requests to come back, one answer (#236).** A device that asked twice, from two
  addresses, could leave its first answer behind, and another device could take it.

This holds for devices whose parent is the radio. Messages through a router are not
changed.

## Radio

- **EFR32MG24: the search for a quiet channel shows real values (#233).** A single spike of
  some millionths of a second decided the value of a channel, so a quiet one could look
  busy. The radio now takes the average, as the standard says. It also finds the channel
  busy less often before it sends. If you choose a channel by your hub's advice, look at it
  again after this update.
- **EFR32MG24: the receiver goes on after an overflow (#242).** When frames came in faster
  than they were read, the receiver could stop until the next restart. We have not seen
  this in the NCP, only in a test program and in end devices that are always on. The NCP
  now has a second safeguard and counts both.

## Storage and memory

- **The list of battery devices is checked before old data is erased (#239).** The radio
  relied on what it had read before. If the newest entry had gone bad since, the next erase
  could remove the last good one, and the list was empty after a restart.
- **About 1 KB more free memory** (#239). The table at the end has the numbers.

## Before you update

- **Network, devices and Green Power pairings are kept**, as with every update of
  the app.
- **Leave Green Power switches alone for a minute before the update**, as the notes of
  0.1.12 say.
- **Signed `FW_*` files** are signed with the same key as 0.1.16.
- **From 0.1.15 or older on an ESP32-H2:** nothing has to be unplugged after the update; see
  the notes of 0.1.16.

## Going back to 0.1.16

**It is safe while the NCP has a running network.** The stored data have the same
format in both directions, and the counters only go up. The faults listed above come
back with 0.1.16.

An `FW_*` update to an older version is refused, as before. Use an upload in the hub
(it goes through the ESP32-H2's boot loader) or a debug probe.

## For devices with this stack

These changes are in the same source. They reach you with the next firmware of the
sensor or router, not with this NCP.

- **A battery sensor takes the new address its parent gives it (#244).** It ignored that
  before and could not be reached for 3 to 4 minutes.
- **A sensor finds its network in a crowded place (#237):** one large network on another
  channel can no longer hide it. After a lost parent it also waits long enough for its key,
  and asks up to three routers.
- **A command to leave that names another device is not obeyed (#241).**
- **A router that cannot report a departed device waits 3 seconds between two attempts
  (#246).** It tried about 50 times a second before.
- **Updates over the air and settings from other makers' hubs (#238):** answers that were
  ignored are understood now.

## For hosts

- **No new command, event or status.**
- **`NO_ACK` (`0xA7`) for a battery device of the NCP comes sooner:** after 6 to 10 seconds
  if the device polls often, takes every repetition and confirms none; before, after 38
  seconds or more. It does not mean that the device did not get the message. A command that
  does something else the second time, such as a toggle, must not be sent again because of
  it.
- **`NO_ACK` also ends a message whose device got another address.**
- **A device that needs more than 1.5 seconds for its confirmation** gets repetitions now.
  Devices drop them as duplicates.
- **EFR32MG24: counters `0x0208` and `0x0209`:** receivers started again (0 on a healthy
  radio), and overflows of the receive buffer.
- The details are in the
  [host protocol](https://faronov.github.io/zigbee-rs/advanced/host-protocol.html),
  sections 7.3 and "Counters".

## Known

- **Battery devices behind a router** still wait the longer time after a lost confirmation.
  The NCP does not see when such a device takes its message.
- **A device that leaves while the hub is away can stay in the hub's list.** The NCP takes
  the router's report, but the message to the hub is lost when the hub restarts at that
  moment. The NCP only tells the hub that messages were lost, not which ones.
- **Many battery devices that are switched off can block the others (#250).** After a start
  the hub asks every device for its state. When 16 of these questions wait for devices that
  do not answer, the radio takes no further message for some minutes. This is not new in
  this version.
- **ESP32: messages can be lost while the host searches for networks,** as in 0.1.16, and no
  counter shows them.
- **A device that starts its frame counter at 0 again without a key exchange** (older Zigbee
  devices), and a router in the radio's own range that was erased: they are still refused
  until the radio restarts.
- **Two devices with the same address:** the NCP gives its battery device a new one. Sensors
  with this stack from before #244 ignore that offer and cannot be reached for up to 4
  minutes.
- **The ESP32 radios do not check whether the channel is free before they send.** This
  is not new. A change is being tested.
- **EFR32MG24: no dBm values in the channel scan,** only the relative energy, as in 0.1.16.
- **After a restore, some devices cannot get a new network key (#165),** as in 0.1.16.
- **A radio that heard almost nothing for two minutes (#156)**, seen once with an older
  version of the ESP32-H2 NCP. The cause is not known.
- **Reads that fail for some seconds after a router came back (#159),** as in 0.1.16.

## Hardware validation

Images built from the source of this version, without the release signature, on three
boards. Two have a test network of their own, the third is in daily use. The images for
the ZBBridge-PR2 were signed with a test key. After these builds the source changed in one
test file only. The signed release was tested after it was published; that is the first
point below the table.

| | ESP32-H2, ZBBridge-PR2 | EFR32MG24, BRD4187 | ESP32-H2, Thread BR board |
|---|---|---|---|
| Update from 0.1.16; network, keys, devices kept; counters only up | 8 of 8, by the hub, about 60 s | 5 of 5, through its J-Link | yes, by the hub, 45 s |
| Update from 0.1.15 | 3 of 3 | not run | not run |
| Back to 0.1.16 with a running network | 9 of 9 | 4 of 4 | yes, 45 s |
| Large table over updates, restarts and restores between both versions | 82 devices | 201 devices | not run |
| Two sleepy battery devices over an update there and back | 4 of 4, nobody had to rejoin | not run | not run |
| An end device that is always on, over an update there and back | 3 of 3, it did not rejoin | not run | not run |
| A reset at the worst moments of writing the list of battery devices (#239) | 24 of 24, no device lost | 15 of 15, no device lost | not run |
| Host link under load for 30 minutes, with flash writes | 661,279 echo requests, none wrong or refused; 453 of 453 reads | not run | not run |
| Quiet half hour with a battery device, one read a minute | 30 of 30, no restart | not run | not run |

- **The signed release, installed through the hub on the signed 0.1.16,** on the ZBBridge-PR2
  and on the Thread BR board, once each. The update took about a minute and the NCP confirmed
  it. After it and after one more restart the network, keys and devices were the same, and
  the counters only went up. On the ZBBridge-PR2 a router answered 5 of 5 reads; on the
  Thread BR board a remote control in daily use was heard.
- **A lost confirmation of a battery device (#247).** The test device lost it on purpose. Time
  until the radio sent the message again:

  | | 0.1.16, ESP32-H2 | 0.1.17, ESP32-H2 | 0.1.17, EFR32MG24 |
  |---|---|---|---|
  | In the first 9 minutes after a restart | 65.8 s, 5 of 5 | 1.54 to 1.58 s, 20 of 20 | 1.54 to 1.56 s, 7 of 7 |
  | Later than 11 minutes after it | 9.4 to 9.7 s, 5 of 5 | 1.54 to 1.56 s, 20 of 20 | 1.54 to 1.55 s, 5 of 5 |

  With three lost confirmations the device got the message four times and carried it out
  once; with four, the radio stopped after the fourth. A confirmation that came 2 seconds
  late took the waiting repetition back, 6 of 6 (ESP32-H2).
- **A device that was reset and paired again through a router (#240), ESP32-H2:** when the
  router was then taken away, it was back at the radio after 8 seconds at its first try, 3
  of 3. 0.1.15 and 0.1.16 refused it for more than 200 seconds.
- **Two devices with the same address (#244, #249), ESP32-H2:** a sensor of this version had
  its new address after 1 to 2 seconds, 4 of 4; one of 0.1.16 after 180 seconds, 2 of 2. No
  message went to the old address in the first minute.
- **A router that cannot report a departed device (#246), ESP32-H2:** one attempt every 3
  seconds, only the first pause was 2; the router of 0.1.16 tried about 50 times a second.
- **Energy scan (#233), EFR32MG24:** the eight quietest channels read 26 points lower than
  with 0.1.16 (median, on a scale to 255).
- **Sending next to other traffic (#233), EFR32MG24:** 2,710 of 2,784 requests answered, with
  0.1.16 2,709.
- **Confirmations while the flash is written, EFR32MG24, 220 writes:** none of 3,532 was late;
  the longest took 0.21 ms.
- **Weak signals, ESP32-H2:** after each of 6 updates and one more restart it acknowledged 89
  or 90 of 90 frames of a weak sender.
- **Green Power, ESP32-H2:** 20 of 20 presses and two-way pairing 8 of 8, twice; no frame
  with a wrong key or an old counter was accepted.
- **Channel change by the hub and back, ESP32-H2:** a battery device followed both times.
- **Thread BR board, in daily use:** after the update it was restarted once by command and
  once by its pin. Both devices were kept, and a remote control was heard after it.

### Not run on this version

- **A router that follows a channel change.** 0.1.16 passed that.
- **Green Power during searches for networks.** The test could not start.
- **Boards without a run:** CC2652P7, nRF52840, GTW360, ESP32-C6, C5 and S31, the ESP32-H2
  DevKit image, and the EFR32MG24 image for the SONOFF Dongle Max (the same source as the
  BRD4187 build, other pins).
- **#236, #237, #238 and #241:** host tests only.
- **#242:** no receive buffer overflowed in these runs. It was measured before, with forced
  overflows, on an image that was not this version.
- **#249:** a message that waited for the device was stopped. One that was already sent and
  not confirmed did not occur.
- **Battery devices of other makers:** only sensors with this stack.
- An always-on device that sends while the radio is being updated.
- A mesh with more than eight routers, an R23 device, a real power cut.

## Images

Against 0.1.16. "RAM" is the change in what is left for the stack and, on the ESP32, the
heap. Both versions come from local builds with CI's commands.

| Image | Flash 0.1.16 | Flash 0.1.17 | Change | Flash left | RAM |
|---|---:|---:|---:|---:|---:|
| ESP32-C6 USJ | 821,232 B | 828,544 B | +7,312 B | 1,137,536 B | +1,224 B |
| ESP32-H2 USJ | 804,656 B | 811,984 B | +7,328 B | 1,154,096 B | +1,224 B |
| ESP32-H2 Thread BR, 4 MB | 813,904 B | 820,880 B | +6,976 B | 1,145,200 B | +1,240 B |
| ESP32-H2 Thread BR, 2 MB | 813,904 B | 820,880 B | +6,976 B | 96,624 B | +1,240 B |
| ESP32-H2 ZBBridge-PR2 | 813,904 B | 820,864 B | +6,960 B | 96,640 B | +1,240 B |
| EFR32MG24 Dongle-M | 502,288 B | 507,080 B | +4,792 B | 877,368 B | +1,016 B |
| CC2652P7 | 491,688 B | 496,116 B | +4,428 B | 52,748 B | +1,304 B |
| nRF52840 DK, UART | 496,384 B | 500,312 B | +3,928 B | 384,424 B | +1,240 B |
| nRF52840 DK, USB | 506,412 B | 510,356 B | +3,944 B | 374,380 B | +1,240 B |
| nRF52840 PCA10059 | 507,084 B | 511,028 B | +3,944 B | 238,540 B | +1,240 B |
| nRF52840 MDK dongle | 506,340 B | 510,292 B | +3,952 B | 321,196 B | +1,240 B |
| nRF52840 MDK dongle, Open Bootloader | 506,420 B | 510,364 B | +3,944 B | 239,204 B | +1,240 B |
| nRF52840 ProMicro | 506,348 B | 510,300 B | +3,952 B | 153,252 B | +1,240 B |
| GTW360 | 500,312 B | 504,092 B | +3,780 B | 380,644 B | +1,240 B |
| GTW360 behind MCUboot | 441,560 B | 445,324 B | +3,764 B | 24,692 B | +1,240 B |

All layout and stack checks pass.
