# ZRHP NCP 0.1.15

> **ESP32-H2 radios: update to
> [NCP 0.1.16](https://github.com/faronov/zigbee-rs/releases/tag/ncp-v0.1.16) instead.**
> With this version and older ones, an ESP32-H2 that has restarted itself, as at the end
> of every update, can hardly hear weak devices any more, and its energy scan is wrong.
> 0.1.16 cures that by itself, also when it is installed over this version in that state:
> **after the update to 0.1.16 nothing has to be unplugged.** If you stay on 0.1.15,
> unplug the hub for about 10 seconds after every update; the network and the devices are
> kept. Found on 27 December, after the release
> ([#227](https://github.com/faronov/zigbee-rs/issues/227)).

Changes since `ncp-v0.1.14`. ZRHP stays at protocol 1.0, and hosts written for
0.1.14 keep working. This release fixes a security fault that could stop the NCP
from receiving. The rest is about reliability: battery devices, devices of other
makers, and faults that until now only a restart ended.

**Routers with this stack and another version** work with this NCP. A long answer
of such a router can take 6 seconds until both have this version; see "Long
messages" below.

## Security

**One fault, in all versions from 0.1.0 to 0.1.14. Please update.** We found it
in a code review and know of no case where it happened or was used.

**One refused request could stop the coordinator from receiving.** A device may
ask the coordinator for a key to talk to another device. If it asked while the
coordinator was still serving another pair of devices, or if it named itself as
the partner, the NCP refused the request, and from then on it dropped every
message from the devices.

- **What it looked like:** reports and answers no longer arrived, and new devices
  could not finish joining. Commands were still sent, but without an answer. The
  NCP itself looked healthy. Only a restart of the NCP reliably ended it.
- **Who could cause it:** only a device in the network. The second case takes a
  faulty or tampered device; the first can come up by itself. A flash write that
  failed at the wrong moment had the same effect. We know of no device that sends
  such requests in normal use, but we have not checked this widely.
- **What was not possible:** learning keys or sending commands to devices.
- **What to do:** nothing but the update.
- **How it was tested:** the images that ran on the boards contained this fix and
  worked normally. The refused requests and the failed write were tried in host
  tests only, not on hardware.

## Battery devices

- **A device that moved to another router stays reachable (#187).** A sleepy
  device that loses its parent looks for another one and does not tell the old
  one. If the NCP was the old parent, it kept the commands for the device in a
  queue that nobody collected, for hours. Now it notices the move and sends
  them the new way.
- **ESP32-H2 and ESP32-C6: fewer frames are sent again (#177).** An
  acknowledgement could get lost inside the driver, and a delivered frame then
  counted as not delivered. An old acknowledgement could also confirm a new
  frame that nobody had received.
- **nRF52840: no data for a device that is not listening (#185).** While the NCP
  erased a page of its flash, it could miss the acknowledgement of a battery
  device's question for data. It sent the data all the same, and the device had
  stopped listening.
- **EFR32MG24: almost no late acknowledgements (#186).** An erase could delay an
  acknowledgement by many milliseconds, long after the sender had given up. Now
  the NCP drops a frame that it can no longer answer in time, and the sender
  repeats it. So while the radio writes to its flash, a sender repeats more frames
  than before.
- **EFR32MG24: data can wait for 16 battery devices, not 8 (#180).** The ninth
  was refused.
- **A device that was silent for exactly 71 minutes could lose one frame
  (#180).** Fixed on all radios.

## Devices of other makers

- **Long messages (#182).** Most devices send a long message piece by piece and
  wait for an answer to each piece. The NCP answered only after several pieces,
  so every long message of such a device failed. Now it answers each one.
- **A command is not run twice (#182).** A device repeats a command that got no
  answer for up to about 9 seconds. The NCP recognised the repeat for 3 seconds
  only; now it does so for 10.
- **Zigbee R23 devices can join through an R23 router (#182).** The router adds
  data to its report about the new device, and the NCP refused the longer report.
- **Green Power devices with long lists of commands or reports are paired
  (#182).** The first 16 commands are kept; the NCP uses none of them.

## Mesh

- **Repeated broadcasts are accepted (#194).** A command to a group or to all
  devices is repeated by every router. If the NCP sent something else in
  between, its repeats carried an old frame counter, and the neighbours refused
  them. A device that had missed the first copy then missed the command.
- **More than eight routers around the NCP (#194):** all of them are tracked now.
  Before, repeats stopped as soon as any eight had passed the message on.
- **A busy channel is no longer taken for a dead neighbour (#194).** Routes stay
  as they are, and only the frame fails.
- **`Mgmt_Lqi_rsp` carries the Extended PAN ID in every record (#184).** Most
  records had zeros.

## Green Power

- **ESP32: a reply that got stuck no longer stops the radio until a restart
  (#198).** An energy scan or a channel change also waits now until such a reply
  is out. Before, it could go out on the wrong channel.
- **Switches that only a router hears (#200).** A switch that was reset now leaves
  the hub's list. Devices that describe themselves in several messages can be
  paired, and a switch without encryption works at once after it was out of
  reach. This needs a router with this version, or a host that is the Green Power
  sink itself, such as Zigbee2MQTT.

## The NCP itself

- **Every request gets an answer (#181),** also when the host does not read the
  events for a while. Lost events are counted and reported.
- **One device with a broken record no longer stops the others (#188).** If the
  router that a device had joined through was gone, the NCP could stop working
  for all devices, and could fail to start its network after a restart.
- **The link to the host recovers when a credit is lost (#178).** One side could
  stand still as long as other traffic was running. The host needs the same fix
  for the other direction.
- **ESP32-H2 with a serial line: receiving could stop for good (#177).** Fixed.
- **A backup that is read while a device joins or leaves (#180)** is complete, or
  it ends with an error and you repeat it. Before, a device could be missing in
  it without a warning.
- **CC2652P7: a failed change of the transmit power is reported and can be
  repeated (#180).** It was stored as done.
- **Long energy scans no longer break the link to the host (#180).**
- **EFR32MG24: a stack overflow stops the NCP at once and restarts it (#190),**
  instead of damaging other data.
- **Two address conflicts of the same device no longer block the NCP (#196).** It
  handled nothing more until that device asked for data.
- **An NCP that keeps failing says so and restarts (#199).** The host gets a
  warning after 10 seconds; after 60 seconds the NCP restarts and keeps its
  network, but not during a firmware update or a restore.

## Long messages between versions

This concerns messages that do not fit into one frame, from a router with this
stack to the NCP, such as the answer to a read of many attributes. The NCP itself
sends no such messages.

| Router | NCP | Result |
|---|---|---|
| 0.1.15 or a device of another maker | 0.1.15 | arrives at once |
| 0.1.15 | 0.1.14 or older | arrives, about 6 seconds later |
| 0.1.14 or older | 0.1.15 | arrives. **If a piece after the first is lost, the router takes the message for delivered although it is lost** |

Update both, and the last two rows are gone.

## Before you update

- **Network, devices and Green Power pairings are kept**, as with every update of
  the app. Hosts need no change.
- **Leave Green Power switches alone for a minute before the update**, as the
  notes of 0.1.12 say.
- **Signed `FW_*` files** are signed with the same key as 0.1.14.

## Going back to 0.1.14

**It is safe while the NCP has a running network.** It was done on both ESP32-H2
boards: network, key and devices stayed, and the counters went up only. For an NCP
without a network, the warning in the notes of 0.1.14 still holds for versions
before 0.1.14.

An `FW_*` update to an older version is refused, as before. Use an upload in the
hub (it goes through the ESP32-H2's boot loader) or a debug probe. The faults
listed above, including the security fault, come back with 0.1.14.

## For hosts

- **New counter `0x0209`, `mac_rx_dropped`** (ESP32): received frames for which
  there was no room (#177). `0x0208` now also counts Green Power replies that
  were given up (#198).
- **At most 640 bytes of events wait for each endpoint (#181),** before up to
  about 1,370. A host that does not read them loses events earlier.
  `EVT_INDICATIONS_DROPPED` now also covers events that were waiting when a
  session ended.
- **`LOG_CONFIG` can be sent (#181).** The NCP gave no credit for it.
- **`SYS_RESET` mode 2 has one answer (#181),** after the memory is erased. If
  that fails, the answer says so and the NCP does not restart.
- **A changed UART rate is answered at the old rate, then switched (#181).**
- **`DIAG_RESET_COUNTERS` also resets the counters of the link (#181).**
- **`BKP_EXPORT_READ` answers `CONFLICT`** when the list of devices or their link
  keys changed during the export (#180): start again.
- **Active scan repeated after a new session:** one answer, with the result (#181).
- **New event `EVT_STACK_FAILING` (`0x0084`),** and `EVT_FATAL` with kind 2 before
  the NCP restarts itself (#199). A host that does not know the new event can
  ignore it. Without a host session the NCP does not restart itself.
- **Hosts with a Green Power sink of their own** also get Commissioning
  Notifications for `0xE4` and the manufacturer's commands, and GP Notifications
  with `0xE0` or `0xE1` of paired devices (#200).
- The details are in the
  [host protocol](https://faronov.github.io/zigbee-rs/advanced/host-protocol.html).

## Known

- **The ESP32 radios do not check whether the channel is free before they send.**
  This is not new. A change is being tested.
- **After a restore, some devices cannot get a new network key (#165),** as in
  0.1.14.
- **A radio that heard almost nothing for two minutes (#156)**, seen once with an
  older version. The cause is not known.
- **Reads that fail for some seconds after a router came back (#159),** as in
  0.1.14.

## Hardware validation

Images built from the source of this version, unsigned, on three boards. Two have
a test network of their own, the third is in daily use.

| | EFR32MG24, BRD4187 | ESP32-H2, ZBBridge-PR2 | ESP32-H2, Thread BR board |
|---|---|---|---|
| Update from 0.1.14; network, key, devices kept; counters only up | yes, through its J-Link | yes, by the hub, 45 s | yes, by the hub, 47 s |
| Back to 0.1.14 with a running network | not run | yes, 46 s, and forward again | yes, 48 s |
| Restarts, network kept | 5 of 5 | yes | announced and hard |
| Restore of a network with 202 devices, also after a hard reset | all keys equal, 2.8 s | not run | not run |
| 12 resets around a restore | old table, new one or none, never a mix | not run | not run |
| New joins, 3 reads after each | not run | router 10 of 10 | not run |
| Quiet hour with a battery device, one read a minute | not run | 60 of 60, no restart | not run |

- **A battery device that moved to a router (#187), ESP32-H2:** 10 of 10 reads
  behind the router, the slowest after 1.4 s. With 0.1.14 in the same test the
  NCP kept the device as its own, and the first frame reached it after a minute.
- **Acknowledgements while the flash is written (#186), EFR32MG24, 220 writes:** 1
  of 3,573 came late, by 2.8 ms; with 0.1.14 it was 39 of 3,629, by up to 28 ms.
  304 frames got no acknowledgement and were repeated (0.1.14: 125).
- **Single changes, measured before the release** against 0.1.14 or the source
  without the change:

| | Before | With the change |
|---|---|---|
| ESP32-H2 (#177, #178): frames to a battery device without acknowledgement, quiet / with other traffic | 7.5 % / 6.3 % | 1.7 % / 1.8 % |
| ESP32-H2: the same for a router | 0.14 % / 2.7 % | 0 % / 1.0 % |
| nRF52840 (#185): frames lost after an unanswered question for data, 220 flash writes | 19 | 0 |

  One of the two runs with 0.1.14 was disturbed from outside, so the first two
  rows are partly due to that.
- **Long answers of a router (#182):** 0.2 s when both have this version, 6.2 s
  with a 0.1.14 NCP; 20 of 20 each.
- **Broadcasts (#194):** 92 copies, sent by the NCP and a router, all with rising
  frame counters. A router with 0.1.14 sent two with an older one.
- **Green Power, ESP32-H2:** two-way pairing 8 of 8. During uninterrupted energy
  scans 5 of 8, because the radio is off its channel about half of the time; every
  reply came at the right moment, and the radio worked afterwards. A switch that
  was reset left the hub's list, also when only a router reported it (#200).
- **Host link at 2 Mbaud, 30 minutes, with flash writes:** 726,000 echo requests,
  none wrong or refused, 1,650 keys stored, no lost bytes. 5 of 465 reads of a
  router stayed unanswered (0.1.14: 8 of 319): while the ESP32-H2 erases several
  flash pages in a row, its radio hears nothing for about 0.3 seconds.
- **Forced faults, EFR32MG24:** after a stack overflow and a panic the NCP restarted
  at once, reported the cause and kept its network (#190). Its stack use was at
  most 25,936 of 96,540 bytes.
- **A stack that keeps failing (#199):** on the ESP32-H2 the warning came after 10
  seconds and the restart after 60, on the EFR32MG24 the restart as well. During a
  firmware upload over that time the ESP32-H2 did not restart.

### Not run on this version

- **The requests that the security fix refuses, and the failed write:** host tests
  only. The images that ran on the boards contained the fix and worked normally.
- A mesh with more than eight routers, long messages of a device of another
  maker, an R23 device.
- **CC2652P7:** no board has run it.
- The ESP32-H2 and ESP32-C6 DevKit images, and the EFR32MG24 image for the SONOFF
  Dongle Max (the same source as the BRD4187 build, other pins). GTW360: untested,
  as before.
- A real power cut.
- A stack that keeps failing during a restore (#199): host tests only.
- **nRF52840:** the release images have run on no board, and their use of the stack
  was not measured on one. The stack check of the build passes.

## Images

CI's builds of this version, against those of 0.1.14. "RAM" is the change in
what is left for the stack and, on the ESP32, the heap (the ESP32 values are from
local builds).

| Image | Flash 0.1.14 | Flash 0.1.15 | Change | Flash left | RAM |
|---|---:|---:|---:|---:|---:|
| ESP32-C6 USJ | 819,872 B | 820,944 B | +1,072 B | 1,145,136 B | +5,448 B |
| ESP32-H2 USJ | 803,344 B | 804,368 B | +1,024 B | 1,161,712 B | +5,448 B |
| ESP32-H2 Thread BR, 4 MB | 813,168 B | 813,808 B | +640 B | 1,152,272 B | +5,448 B |
| ESP32-H2 Thread BR, 2 MB | 813,168 B | 813,808 B | +640 B | 103,696 B | +5,448 B |
| ESP32-H2 ZBBridge-PR2 | 813,168 B | 813,792 B | +624 B | 103,712 B | +5,448 B |
| EFR32MG24 Dongle-M | 500,208 B | 503,240 B | +3,032 B | 881,208 B | +3,584 B |
| CC2652P7 | 490,432 B | 493,704 B | +3,272 B | 55,160 B | +5,136 B |
| nRF52840 DK, UART | 494,808 B | 497,776 B | +2,968 B | 386,960 B | +3,536 B |
| nRF52840 DK, USB | 505,296 B | 507,668 B | +2,372 B | 377,068 B | +3,536 B |
| nRF52840 PCA10059 | 505,960 B | 508,332 B | +2,372 B | 241,236 B | +3,536 B |
| nRF52840 MDK dongle | 505,232 B | 507,596 B | +2,364 B | 323,892 B | +3,536 B |
| nRF52840 MDK dongle, Open Bootloader | 505,304 B | 507,676 B | +2,372 B | 241,892 B | +3,536 B |
| nRF52840 ProMicro | 505,240 B | 507,604 B | +2,364 B | 155,948 B | +3,536 B |
| GTW360 | 498,468 B | 501,116 B | +2,648 B | 383,620 B | +3,536 B |
| GTW360 behind MCUboot | 440,492 B | 443,192 B | +2,700 B | 26,824 B | +3,536 B |

All layout and stack checks pass.
