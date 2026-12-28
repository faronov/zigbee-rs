# ZRHP NCP 0.1.16

Changes since `ncp-v0.1.15`. ZRHP stays at protocol 1.0, and hosts written for
0.1.15 keep working. **If you have an ESP32-H2 radio, please update:** after its last
update it may hardly hear weak devices. The rest is about reliability: battery devices
that move, leave or come back, and radios that answered too late. It also leaves more
memory free. And it changes who may move the network to another channel; see
"Network management".

## ESP32-H2: weak devices are heard again after an update

**An ESP32-H2 radio that had restarted itself could hardly hear weak devices (#227).**
Every update through the hub or Home Assistant ends with such a restart. Devices near
the radio worked as before; devices farther away could become slow or unavailable. Now
the radio resets its receiver at every start (#228).

- **The energy scan was wrong in that state, too.** It showed the same strong signal on
  nearly every channel, so a hub could not recommend a channel, and a new network took
  the first one of its list.
- **Nothing has to be unplugged after this update.** It also cures a radio that comes from
  an older version in that state.
- **Which versions:** measured with 0.1.14 and 0.1.15 on a SONOFF ZBBridge-PR2; older
  ones very probably have it, too. Not every board shows it: a Thread Border Router
  board heard weak networks after the same kind of update.

  | ZBBridge-PR2, after its own restart | 0.1.14 and 0.1.15 | 0.1.16, updated from there |
  |---|---|---|
  | Frames of a weak sender that were acknowledged | 0 to 15 of 90 | 88 to 90 of 90 |
  | Beacons of three weak networks in 6 searches | 0 to 7 of 18 | 16 to 18 of 18 |

- **ESP32-C6, C5 and S31** get the same change. Whether they had the fault was not
  measured.
- **Did you choose the channel by your hub's advice?** Look at the advice once more after
  this update. If the network works well, there is no need to change: some battery devices
  do not follow a channel change and have to be paired again.

## Network management

**Only the coordinator can move the network to another channel now.** A Zigbee
command tells all routers to change the channel. Until now a router with this stack,
and the NCP itself, followed that command whichever device sent it. A device that sent
it by mistake could take routers, or the NCP, to a channel where the other devices are
not.

- **The NCP:** no device can change its channel or name another network manager over
  the air any more. Your hub still can.
- **Routers with this stack:** they follow the coordinator, and nobody else. In a
  network without a coordinator they follow anybody until a manager is known, as
  before.
- **The limit:** on a router this stops a device that makes a mistake, not an attacker
  who has the network key. The sender's address in such a command can be forged, so it
  is no proof.
- **Who could do it:** only a device in the network. We know of no case where it
  happened.
- **What to do:** nothing but the update. Channel changes by Zigbee2MQTT, ZHA and our
  hub work as before. For our hub this was tested on two boards, for the others in host
  tests with commands rebuilt from their source code.

**Another device can no longer keep the radio busy with energy scans.** One request
could make the NCP or a router measure all channels for several seconds, and it heard
nothing in that time. Now it measures one channel at a time and listens in between,
takes one request at a time, and pauses after it.

## Battery devices

- **A device that you remove and pair again right away stays (#231).** It joined, worked,
  and was asked to leave again a moment later, because the request from its removal was
  still under way. This happened when it came back within about 40 seconds. Now it gets a
  new address, and the old request ends.
- **A device that leaves and comes back at once is one device again (#226).** The NCP
  kept what it still had to do for such a device in several places. If they
  disagreed, a device could get the address of another one, or the hub was told that
  it had left after it was already back. Now this is kept in one place, and it
  survives a restart.
- **A full table no longer stops the NCP's work (#226).** A device that had left still
  took a place until that was reported. With a full table, storing then failed at
  every attempt.
- **A device that is slow to fetch its new address no longer holds up the others
  (#226).**
- **A new device's key counts as soon as the device proves it (#212).** After a
  power cut or a failed transmission in the middle of the key exchange, the NCP
  refused a correct proof until it had sent the key once more.

## Radio

- **EFR32MG24: a late acknowledgement is dropped, not sent (#214).** 0.1.15 checked the
  time only when it planned the acknowledgement; now the NCP looks at the clock again
  right before it sends.
- **ESP32: a search for networks loses far fewer messages (#220).** Frames that waited
  in the radio when an active scan began were acknowledged and then dropped. They are
  handed over first now, up to four messages and eight short commands. Of the single
  messages that arrived during searches, 0.1.15 lost about 40 %, this version 6 %; more
  than four in a row can still be lost, and no counter shows it. A search only runs when
  the host asks for one.
- **ESP32: a message that arrived just as the NCP stopped listening is kept (#217)**
  and read next time.

## More free memory

New keys of devices were kept twice, and every key had a counter that nothing used.
Both are gone (#208, #222). The memory goes to the stack and, on the ESP32, the heap.
The table at the end has the numbers.

## Before you update

- **Network, devices and Green Power pairings are kept**, as with every update of
  the app. Hosts need no change.
- **Leave Green Power switches alone for a minute before the update**, as the notes of
  0.1.12 say.
- **Signed `FW_*` files** are signed with the same key as 0.1.15.

## Going back to 0.1.15

**It is safe while the NCP has a running network.** The stored data have the same
format in both directions, and the counters only go up. The faults listed above come
back with 0.1.15.

An `FW_*` update to an older version is refused, as before. Use an upload in the hub
(it goes through the ESP32-H2's boot loader) or a debug probe.

## For hosts

- **No new command, event or status.** ZRHP stays at 1.0.
- **`SEC_GET_FRAME_COUNTERS`:** after the update the APS counter goes on at the stored
  limit. It can start 1,024 lower than 0.1.15 would have, but never below a value that
  was used.
- **`device left`** for a child comes once, and before the event that it joined again.
- **A device that asks the NCP for an energy scan** gets one report for each requested
  scan. A second request during the scan or the pause after it is answered with
  `TABLE_FULL`. Your own scans (`NWK_ENERGY_SCAN`) still run during it, but take longer.
- **A network manager other than the coordinator** is not supported in a network with a
  coordinator, as the standard says.
- The details are in the
  [host protocol](https://faronov.github.io/zigbee-rs/advanced/host-protocol.html).

## Known

- **A power cut in the moment when a device has just taken a new address (#226):** the
  NCP looks for it at the old address after the restart. The device then has to
  rejoin, which it does by itself.
- **Two devices with the same address:** the NCP gives its battery device a new one.
  Sensors built with this stack ignore that offer. They cannot be reached for up to 4
  minutes, until the NCP asks them to rejoin; then they have the new address and stay
  paired. This is not new, and will be fixed in a later version of the sensors.
- **A device that starts its frame counter at 0 again, is paired through a router and
  later moves to the radio itself** is refused there until the radio restarts. The radio
  still remembers the old counter. This is not new; a fix is planned.
- **The ESP32 radios do not check whether the channel is free before they send.** This
  is not new. A change is being tested.
- **After a restore, some devices cannot get a new network key (#165),** as in 0.1.15.
- **A radio that heard almost nothing for two minutes (#156)**, seen once with an older
  version. The cause is not known.
- **Reads that fail for some seconds after a router came back (#159),** as in 0.1.15.

## Hardware validation

Images built from the source of this version, without the release signature, on three
boards. Two have a test network of their own, the third is in daily use. The images for
the ZBBridge-PR2 were signed with a test key. The signed release was tested after it was
published; that is the first point below the table.

| | EFR32MG24, BRD4187 | ESP32-H2, ZBBridge-PR2 | ESP32-H2, Thread BR board |
|---|---|---|---|
| Update from 0.1.15; network, keys, devices kept; counters only up | 10 of 10 (1), through its J-Link | 16 of 16, by the hub, about 60 s | yes, by the hub, 46 s |
| Update from 0.1.14 | not run | 3 of 3 | not run |
| Back to 0.1.15 with a running network | 9 of 9 (1) | every time, more than 10 | yes, 45 s |
| Large table over updates, restarts and restores between both versions | 201 devices, 60 restarts (1) | 82 devices | not run |
| Two battery devices over an update there and back | not run | 5 of 5, nobody had to rejoin | not run |
| Channel change by the hub and back, with a router | yes | yes, and with a battery device | not run |
| Channel change by another device | refused | refused; 0.1.15 followed the same command | not run |
| Energy scans for another device, also during scans of the hub | all reports, second request refused | all reports, second request refused | not run |
| Quiet half hour with a battery device, one read a minute | not run | 30 of 30, no restart | not run |

(1) with the source before #230, #231 and the change of the network management. The
EFR32MG24's radio driver and the format of the stored data are the same as now.

- **The signed release, installed through the hub on the signed 0.1.15.** Network, keys and
  devices were kept, and the counters only went up. Frames of a weak sender that were
  acknowledged, of 90 each time:

  | | Before, with 0.1.15 | Right after the update | After one more restart |
  |---|---|---|---|
  | ZBBridge-PR2, 3 updates | 0, 0 and 43 | 88, 90 and 88 | 90, 90 and 90 |
  | Thread BR board, 1 update | 90 | 90 | not run |

  The remote control in daily use was heard on the Thread BR board after it.
- **Weak signals on the Thread BR board, before the release:** after the update, after
  three restarts of its own and after one by its pin it acknowledged 88 to 90 of 90 frames
  of a weak sender, and two or three networks below -70 dBm were heard each time. A remote
  control in daily use was heard with this version. This board had no fault with 0.1.15.
- **A device removed and paired again right away (#231), EFR32MG24:** stayed in 3 of 3
  rounds. With 0.1.15 it was thrown out in 3 of 3.
- **Address conflict of a battery device:** new address, still paired, 4 of 4 reads. Also
  when the device was off meanwhile and the ESP32-H2 restarted or changed its version.
- **A removal that waits for a sleeping device, and a restart, ESP32-H2:** the device was
  told to leave at its first question after the restart, 3 of 3.
- **Late acknowledgements while the flash is written (#214), EFR32MG24, 220 writes (1):**
  none of 3,540 was late; the longest took 0.25 ms.
- **Messages during searches for networks (#220), ESP32-H2,** acknowledged but lost:

| | 0.1.15 | 0.1.16 |
|---|---|---|
| Single messages, 20 a second | 103 of 272 | 17 of 274 |
| 8 in a row | 124 of 209 | 41 of 199 |

- **Green Power, ESP32-H2:** two-way pairing 8 of 8, twice, and 8 of 8 during searches
  for networks, one after the other. During those searches 13 of 20 presses of a switch
  arrived, because the radio is off its channel about half of the time; without them 20 of
  20.
- **Host link at 2 Mbaud, 30 minutes, with flash writes, ESP32-H2:** 711,828 echo
  requests, none wrong or refused, 1,650 keys stored, no lost bytes, no unexpected
  restart. All 446 reads of a battery device that had a parent were answered.

### Not run on this version

- **A bought device in an address conflict;** only sensors with this stack.
- A mesh with more than eight routers, long messages of a device of another maker, an
  R23 device.
- **CC2652P7 and nRF52840:** no board has run this version.
- ESP32-C6, C5 and S31, the ESP32-H2 DevKit image, and the EFR32MG24 image for the SONOFF
  Dongle Max (the same source as the BRD4187 build, other pins). GTW360: untested, as
  before.
- A real power cut.

## Images

Against 0.1.15. "RAM" is the change in what is left for the stack and, on the ESP32, the
heap. The sizes of 0.1.16 come from local builds with CI's commands; for 0.1.15 these
gave CI's sizes within 16 bytes.

| Image | Flash 0.1.15 | Flash 0.1.16 | Change | Flash left | RAM |
|---|---:|---:|---:|---:|---:|
| ESP32-C6 USJ | 820,944 B | 821,232 B | +288 B | 1,144,848 B | +10,720 B |
| ESP32-H2 USJ | 804,368 B | 804,656 B | +288 B | 1,161,424 B | +10,720 B |
| ESP32-H2 Thread BR, 4 MB | 813,808 B | 813,904 B | +96 B | 1,152,176 B | +10,720 B |
| ESP32-H2 Thread BR, 2 MB | 813,808 B | 813,904 B | +96 B | 103,600 B | +10,720 B |
| ESP32-H2 ZBBridge-PR2 | 813,792 B | 813,904 B | +112 B | 103,600 B | +10,720 B |
| EFR32MG24 Dongle-M | 503,240 B | 502,288 B | -952 B | 882,160 B | +11,264 B |
| CC2652P7 | 493,704 B | 491,688 B | -2,016 B | 57,176 B | +5,344 B |
| nRF52840 DK, UART | 497,776 B | 496,384 B | -1,392 B | 388,352 B | +10,848 B |
| nRF52840 DK, USB | 507,668 B | 506,412 B | -1,256 B | 378,324 B | +10,848 B |
| nRF52840 PCA10059 | 508,332 B | 507,084 B | -1,248 B | 242,484 B | +10,848 B |
| nRF52840 MDK dongle | 507,596 B | 506,340 B | -1,256 B | 325,148 B | +10,848 B |
| nRF52840 MDK dongle, Open Bootloader | 507,676 B | 506,420 B | -1,256 B | 243,148 B | +10,848 B |
| nRF52840 ProMicro | 507,604 B | 506,348 B | -1,256 B | 157,204 B | +10,848 B |
| GTW360 | 501,116 B | 500,312 B | -804 B | 384,424 B | +10,848 B |
| GTW360 behind MCUboot | 443,192 B | 441,560 B | -1,632 B | 28,456 B | +10,848 B |

All layout and stack checks pass.
