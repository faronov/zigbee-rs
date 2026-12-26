# ZRHP NCP 0.1.14

Changes since `ncp-v0.1.13`. ZRHP stays at protocol 1.0, and hosts written for
0.1.13 keep working. This release is about restoring a network: from a backup,
by an import, or when you change the radio.

**Update before you restore a backup or change the radio,** above all if your
network has more than 64 devices.

## Security

**Two faults, in all versions from 0.1.0 to 0.1.13. Please update.** We found
both in a code review and know of no case where they were used.

**1. After a restore, old encrypted messages could be accepted again.** Messages
that a device encrypts with its own link key carry a counter, and the
coordinator refuses one it has seen. A restored, imported or moved network
forgot these counters.

- **What was possible:** someone who had recorded such a message could send it
  again. An old "this device has left" could make the coordinator forget a
  device, which then had to be paired again. Without the network key this worked
  only shortly after the restore.
- **What was not possible:** learning keys or sending commands to devices.
- **Not affected:** networks that were never restored, imported or moved to
  another radio.
- **If you restored your network with an older version,** the update alone does
  not bring the lost counters back. A router is protected again as soon as a
  device joins, rejoins or leaves through it. If you do not want to wait, pair
  the router again. Please do not restore an old backup because of this.

**2. A device in the network could end it.** The coordinator accepted a removal
command that named the coordinator itself as the sender. One such message erased
the network. A false report that another device uses the coordinator's address
made the NCP stop working until it was restarted.

- **Who could do it:** only someone who has the network key, such as a tampered
  device that is already in the network. The false address report could also
  come up by itself after a move to another radio.
- **What to do:** nothing but the update.
- **How it was tested:** the images that ran on the boards contained this fix
  and worked normally. The messages it refuses were tried in host tests only,
  not on hardware.

## Restoring a network: what is better

- **A restore keeps the link keys of all devices the radio has room for (#163,
  #172):** 256 devices on the ESP32-H2, ESP32-C6, EFR32MG24 and nRF52840, 128 on
  the CC2652P7. Up to 0.1.13 it kept 64 and lost the others without a warning.
  - **The 128 on the CC2652P7 were tested on a computer only,** with simulated
    flash. No CC2652P7 board has run this version.
  - **What the loss meant:** most devices kept working. One without its key can
    no longer rejoin after it missed a change of the network key, messages it
    encrypts with its own key are dropped, and the next backup does not have the
    key any more.
  - **Keys that an earlier restore lost do not come back with the update.** If a
    device does not find its way back into the network, pair it again.
- **A power cut or a failed write no longer leaves half a network (#168).** The
  new network counts only when everything that belongs to it is stored. Until
  then there is no network, or still the old one, and you restore again. Up to
  0.1.13 a network could start normally without the keys of its devices.
  - One exception: if only the coordinator's group memberships cannot be stored,
    the network runs, the restore reports an error, and the NCP goes on trying.
- **The frame counters survive a restore (#172).** If you restore an old backup
  on the radio that ran the network until now, no counter goes back, neither the
  radio's own nor those of the devices. That also holds when a restore was
  interrupted before. A radio that was reset to factory defaults forgets the
  counters of the devices, and another radio knows only those in the backup. So
  make a fresh backup right before you change the radio.
- **A restore stores all keys in one go (#166),** not one write for each. The
  radio is busy with its flash for a shorter time.
- **A restore never mixes two networks (#171).** One that is started during a
  channel change is refused until the change is done, and a backup that is being
  read when the network is replaced ends with an error. Before, the new network
  could be moved to a channel its devices did not know, and the backup could hold
  parts of both networks.

**Not changed:** a backup of zigbee-rs-hub does not contain the pairings of Green
Power switches. After a restore you have to pair them again.

## Other fixes

- **A device that is paired again right after a failed attempt stays (#162).** If
  its first attempt did not finish within 15 seconds, the NCP removed the device,
  even when it was just joining for the second time.
- **A command that is sent again is not run twice (#169).** After an error on the
  serial line the host repeats what got no answer. The NCP ran some commands a
  second time then. A restore that had worked, for example, was reported as
  failed.
- **The NCP recovers from a failed start (#171).** When a write failed while the
  network started, only a restart of the NCP helped.

## Before you update

- **Network, devices and Green Power pairings are kept**, as with every update of
  the app. Hosts need no change.
- **Leave Green Power switches alone for a minute before the update**, as the
  notes of 0.1.12 say.
- **Signed `FW_*` files** are signed with the same key as 0.1.13.

## Going back to 0.1.13

**It is safe while the NCP has a running network.** If a restore was interrupted
on 0.1.14, or the NCP was reset to factory defaults, do not form a new network or
restore a backup on 0.1.13. If you have to go back in that state:

1. Restore your backup on 0.1.14 and wait until the network runs.
2. Then go back.

An `FW_*` update to an older version is refused, as before. Use an upload in the
hub (it goes through the ESP32-H2's boot loader) or a debug probe. The faults
listed above, including the two security faults, come back with 0.1.13.

## For hosts

- **New capacity entry 23, `max_restore_link_keys`:** how many devices with a
  link key a restore takes. An NCP without it takes 64.
- **New capability bit 28, `LINK_KEY_BATCH`:** `TBL_PUSH` stores the keys of one
  request together and only adds what the table lacks. Another key for a known
  device is `CONFLICT`; `SEC_ADD_LINK_KEY` still replaces a key.
- **New answers:** `BKP_RESTORE_COMMIT` is `STORAGE_ERROR` when the keys or the
  groups could not be stored, `BUSY` during a channel change, `NOT_FOUND` for a
  restore that was aborted. `BKP_EXPORT_READ` is `NOT_FOUND` after the network
  was replaced.
- The details are in the
  [host protocol](https://faronov.github.io/zigbee-rs/advanced/host-protocol.html),
  sections 6.5, 6.6 and 9.4.

## Known

- **A radio that heard almost nothing for two minutes (#156)**, seen once. The
  cause is not known, and this release does not change it.
- **After a restore, some devices cannot get a new network key (#165).** This
  concerns devices that are not direct children of the coordinator. As long as
  they have the current network key, they work as usual, and the first time they
  rejoin with it, the limit is gone for them. One that missed a change of the
  network key before that is refused: pair it again. This is not new in 0.1.14.
- **Reads that fail for some seconds after a router came back (#159)**, seen
  twice. The radio's log and the code point to the search for a route: one that
  finds nothing blocks a new one for 10 seconds. After that the reads work. This
  release does not change it.

## Hardware validation

Images built from the source of this version, unsigned, on three boards. Two have
a test network of their own, the third is in daily use. None of these tests cut
the power: a restore was interrupted by resets only.

| | EFR32MG24, BRD4187 | ESP32-H2, ZBBridge-PR2 | ESP32-H2, Thread BR board |
|---|---|---|---|
| Update from 0.1.13 | through its J-Link | by the hub, 46 s | by the hub, 45 s |
| Network, key, devices kept; the radio's frame counters only up | yes | yes | yes |
| Restore of a network with made-up devices | 222 of 222 keys equal, 3.7 s; 0.1.13 kept 64 | 221 of 221 keys and counters equal, 3.7 s | not run |
| 256 devices; 257 devices | all kept; 256 kept and 1 reported | not run | not run |
| Incoming counter of a real sensor after a restore | kept; 0.1.13 set it to 0 | kept | not run |
| The same with an older backup, after the counter had gone up | the higher value stays | the higher value stays | not run |
| Resets around a restore, of these inside it | 56, 35 | 36, 26 | not run |
| Afterwards the old table, the new one or no network, never a mix | yes | yes | |
| The next restore works | yes | yes | |
| A device that is paired again 14 to 15 s after a failed attempt stays | 9 of 9 | 2 of 2 | not run |

- **Lost answers:** the serial line lost everything from the radio for a second
  during a restore, 12 times. Each time the restore was reported correctly as
  done.
- **A restore during a channel change** was refused as busy. After the change it
  worked, and the network was on the channel of the backup.
- **A lost battery device (#153)** came back after 3 min 8 s, as with 0.1.13.
- **Green Power** is as in 0.1.13: single presses, 40 fast ones and presses that
  only a router hears were counted once each. Old counters, a wrong key and forged
  pairing frames were refused. Two-way pairing: 8 of 8 on the ZBBridge-PR2, not
  supported on the EFR32MG24, as before.
- **A hard reset right after 40 fast presses** made the ZBBridge-PR2 ignore the
  next 23 presses, as the notes of 0.1.12 describe. With 0.1.13 we had waited 95
  seconds before the reset, and none was ignored.
- **#159 was seen a second time:** a router came back after more than an hour, the
  first 6 reads failed with "no route", then all were answered.
- The Thread BR board is in daily use, so only the update, an announced and a hard
  restart, the network and the counters were checked there.

### Not run on this version

- **A power cut during a restore,** on any board.
- **The messages that the fix for the second security fault refuses:** host tests
  only. The images that ran on the boards contained the fix and worked normally.
- **CC2652P7:** no board has run it. This includes the 128 keys.
- The ESP32-H2 and ESP32-C6 DevKit images, the EFR32MG24 image for the SONOFF
  Dongle Max (the same source as the BRD4187 build, other pins), the nRF52840
  images. GTW360: untested, as before.
- A large network of real devices: the large tables held made-up ones.

## Images

CI's builds of this version, against those of 0.1.13. "RAM" is what is left for
the stack and, on the ESP32, the heap (the ESP32 values are from local builds).

| Image | Flash 0.1.13 | Flash 0.1.14 | Change | Flash left | RAM |
|---|---:|---:|---:|---:|---:|
| ESP32-C6 USJ | 811,264 B | 819,872 B | +8,608 B | 1,146,208 B | -8,304 B |
| ESP32-H2 USJ | 794,736 B | 803,344 B | +8,608 B | 1,162,736 B | -8,304 B |
| ESP32-H2 Thread BR, 4 MB | 804,304 B | 813,168 B | +8,864 B | 1,152,912 B | -8,304 B |
| ESP32-H2 Thread BR, 2 MB | 804,304 B | 813,168 B | +8,864 B | 104,336 B | -8,304 B |
| ESP32-H2 ZBBridge-PR2 | 804,288 B | 813,168 B | +8,880 B | 104,336 B | -8,304 B |
| EFR32MG24 Dongle-M | 493,152 B | 500,208 B | +7,056 B | 884,240 B | -8,192 B |
| CC2652P7 | 483,036 B | 490,432 B | +7,396 B | 58,432 B | -3,072 B |
| nRF52840 DK, UART | 487,260 B | 494,808 B | +7,548 B | 389,928 B | -8,192 B |
| nRF52840 DK, USB | 497,748 B | 505,296 B | +7,548 B | 379,440 B | -8,192 B |
| nRF52840 PCA10059 | 498,468 B | 505,960 B | +7,492 B | 243,608 B | -8,192 B |
| nRF52840 MDK dongle | 497,684 B | 505,232 B | +7,548 B | 326,256 B | -8,192 B |
| nRF52840 MDK dongle, Open Bootloader | 497,756 B | 505,304 B | +7,548 B | 244,264 B | -8,192 B |
| nRF52840 ProMicro | 497,692 B | 505,240 B | +7,548 B | 158,312 B | -8,192 B |
| GTW360 | 490,872 B | 498,468 B | +7,596 B | 386,268 B | -8,192 B |
| GTW360 behind MCUboot | 433,620 B | 440,492 B | +6,872 B | 29,524 B | -8,192 B |

The RAM holds the keys of a whole restore until they are stored. All layout and
stack checks pass.
