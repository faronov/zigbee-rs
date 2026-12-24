# ZRHP NCP 0.1.12

Changes since `ncp-v0.1.11`. ZRHP stays at protocol 1.0, and hosts written
for 0.1.11 keep working. This release is about Green Power (GP): battery-free
switches and other GP devices paired with the NCP.

**Update if you use Green Power.** It closes security gaps, and switches
that only a router hears now work.

## Green Power: what is better

- **Presses of a switch out of the NCP's own range arrive (#140).** Such a
  switch could be paired through a router, but the NCP then passed its
  presses to the host as ordinary messages, and nothing happened. All
  releases up to 0.1.11 have this fault in the default mode (`NCP_SINK`),
  with the default way routers send GP frames. Switches the NCP hears itself
  were not affected.
- **A restart no longer costs presses (#144).** To keep old frames from
  being accepted again, the NCP stores the number of the last press. After
  many fast presses it stored only every 64th, and after a restart it could
  ignore up to 63 real presses. Now it stores the exact number once the
  switches have been quiet for a moment (about a minute after a long burst),
  and always before a restart the host announces. What remains: a power cut,
  or any other reset without warning, within that minute.
- **The first message after pairing is kept (#144).** A keypad, for example,
  reports its battery right then. It was dropped.
- **Batteryless switches that could not be paired (#135).** Some send extra
  bytes at the end of the pairing frame. They are ignored now.
- **Pairing of switches that wait for a key works through the best router
  (#135).** The reply went through whichever router was first; now through the
  one that hears the switch best, and through another one if the switch keeps
  asking. As before, only the ESP32 images can also answer such a switch
  themselves; the EFR32MG24, CC2652P7 and nRF52840 images need a router for
  it.
- **One unreadable entry no longer costs all pairings (#145)** when the NCP
  starts, and a pairing request that is refused changes nothing.

## Green Power: security

All in #135, for the NCP's own GP sink:

- **A paired, protected switch can no longer be weakened from outside.** While
  the pairing window was open, a forged pairing frame could replace its key,
  turn its protection down or set its counter back, so that recorded presses
  were accepted again. Such frames are now refused.
- **Late copies of an unprotected frame no longer run a command twice.** A
  router can deliver a copy minutes later. The NCP remembers the last frames
  of such a device until it has been silent for 10 minutes. A GP device
  without protection can still be imitated by anyone in range: pair it with
  protection if it can.
- **Removing a device also withdraws a reply still waiting for it.**

## Other changes in the NCP

- **The coordinator lists endpoint 242 (#138)**, the Green Power endpoint, in
  its answers to Active_EP and Simple_Desc, and keeps it when the host clears
  its endpoints. Until now it used the endpoint without listing it.
- **Questions to that endpoint are answered where they came from (#142).**
  Another device that read its attributes from an endpoint of its own got the
  answer at its endpoint 242.
- **An idle NCP sleeps more (#125).** On the ESP32-H2 with a UART host, the
  processor was busy 92 % of the time with nothing to do; now about 8 %.
  Answers to the host are as fast as before. The ESP32 images also wake up at
  once when the host sends. The EFR32MG24, CC2652P7 and nRF52840 images do
  less upkeep while idle, but do not have this wake-up yet.
- **New images for the Geniatech GTW360 (#131, #132)**: `gtw360` for a
  debug probe and `gtw360-mcuboot` for the boot loader of devbis/nrf-ncp.
  **Untested: nobody has run them on that gateway.** Read its
  [guide](https://faronov.github.io/zigbee-rs/platform-guides/gtw360.html)
  first. The transmit power is limited to +6 dBm.

## Before you update

- **Once, right after the update, some presses may still be ignored.** If a
  protected switch was used a lot before the update, 0.1.11 stored its last
  press only roughly, and 0.1.12 has to take the highest possible number: up
  to 63 presses do nothing (32 in our test, after 40 fast presses). Keep
  pressing; from then on it works, also after restarts. The pairing stays,
  there is no need to pair again.
- **Later updates:** leave the switches alone for a minute before you start
  one. zigbee-rs-hub updates the ESP32-H2 through its boot loader, and that
  resets the NCP without warning.
- **A GP device that was reset** to a new key or an older counter has to be
  removed from the hub before it is paired again. That is the price of the
  first point under Security.
- **Network, devices and GP pairings are kept**, as with every update of the
  app. Hosts need no change.
- **Signed `FW_*` files** are signed with the same key as 0.1.11.
- **Going back to 0.1.11** is possible. Its faults come back with it, the
  missing presses of far switches first of all.

## Hardware validation

The images of the release pull request's dry run, unsigned, on three boards,
each on its own test network. A second EFR32MG24 board played the switches,
and the router that forwards their frames. Every board was backed up first and
returned to what it ran before.

| | ESP32-H2, ZBBridge-PR2 (`h2-pr2`) | ESP32-H2, Thread BR board (`h2-br`) | EFR32MG24, BRD4187 on a WSTK |
|---|---|---|---|
| Presses that only a router hears, **0.1.11** | 0 of 5 | 0 of 5 | 0 of 10 |
| Presses that only a router hears, **0.1.12** | 10 of 10 | 20 of 20 | 40 of 40 |
| Presses heard by the NCP itself | 20 of 20 | 20 of 20 | 20 of 20 |
| Presses that counted twice | none | none | none |
| Ignored once, right after the update and 40 fast presses | 32 | 32 | 21 |
| Ignored after 40 fast presses, 95 s of rest and a hard reset | 0, twice | 0 | 0 |
| Ignored after 40 fast presses and an announced restart at once | 0 | 0 | not run |
| Two-way pairing answered by the NCP itself | 8 of 8 | 8 of 8 | not supported, as before |

- **How the router sent them:** to the group of the switch (the NCP's
  default) on the Thread BR board and the EFR32MG24, to the fixed group 0x0B84
  on the ZBBridge-PR2. 0.1.11 lost both.
- **The gap that remains.** After 80 fast presses and a hard reset within a
  minute, 63 presses were ignored (ZBBridge-PR2).
- **Security, on all three.** Not accepted: a recorded press, and a press with
  another key. With the pairing window open, a pairing frame for the paired
  switch with an older counter, with another key, and without protection: all
  three refused, and the switch kept working. A removed switch did nothing.
- **Update.** The hub on the board installed the image on the two ESP32-H2
  boards in 46 to 49 s; the EFR32MG24 was programmed through its J-Link. The
  network, its devices and the pairings were kept, also on the way back to
  0.1.11.
- **A joined router** answered 10 of 10 reads after the update, after a hard
  reset, and again on 0.1.11 (ZBBridge-PR2). On the EFR32MG24 a factory-new
  router joined, was interviewed in 2 s, answered 100 of 100 reads after an
  NCP reset, and left when it was removed.
- **Host link** (Thread BR board, 921,600 baud, RTS/CTS): the same steps on
  0.1.11 and 0.1.12. On either, about 1,000 bad frames are counted at each
  reset, while the NCP starts, and none in a minute of rest and a minute of
  load. 0.1.12 carried out 195 backups in that minute, 0.1.11 158.

### Not run on this version

- The ESP32-H2 and ESP32-C6 DevKit images, the EFR32MG24 image for the SONOFF
  Dongle Max (the same source as the BRD4187 build, other pins), and the
  nRF52840 images.
- CC2652P7: no unit in the lab; build-only, as before. GTW360: untested.
- Two-way pairing through a router: host tests only.
- A commercial router as the forwarding one: tested with the same sink code
  run on the host (#144), not with an NCP image.
- The idle load (#125) was measured before its merge only, on the ZBBridge-PR2:
  8.0 to 8.5 % busy, 100 of 100 test frames received at 50 ms and at 10 ms
  spacing.

## Images

CI's builds of master before the version change, against the files of
`ncp-v0.1.11`:

| Image | 0.1.11 | 0.1.12 | Change |
|---|---:|---:|---:|
| ESP32-C6 USJ (app) | 791,904 B | 810,112 B | +18,208 B |
| ESP32-H2 USJ (app) | 775,360 B | 793,568 B | +18,208 B |
| ESP32-H2 Thread BR, 4 MB and 2 MB, and ZBBridge-PR2 (app) | 784,400 B | 803,040 B | +18,640 B |
| EFR32MG24 Dongle-M (GBL) | 481,704 B | 491,720 B | +10,016 B |

- The 2 MB boards have 917,504 B for the app: 87.5 % used.
- Of the other images, the CC2652P7 has 67,268 B of flash left,
  `gtw360-mcuboot` 928 B, the other nRF52840 images more than 250 KB.
- All layout and stack checks pass.
