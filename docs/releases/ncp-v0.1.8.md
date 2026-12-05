# ZRHP NCP 0.1.8

Changes since `ncp-v0.1.7`. ZRHP stays at protocol 1.0, and hosts written
for 0.1.7 keep working. What is new:

- The NCP runs as a many-to-one concentrator with source routing, on by
  default on the full-capacity images.
- It reports the Route Records it accepts to a host that asks for them.
- It takes install-code admission keys from the host and can open joining
  to install codes only.
- The Trust Center no longer re-sends a network key forever to a joiner
  that never uses it.

> **Draft: update and remove this note before tagging `ncp-v0.1.8`.** No
> release candidate has been built or run yet, and the crate versions are
> still 0.1.7. The lab runs below used images built from the pull-request
> branches, not from a release tag. A release-candidate run (at least the
> nRF52840 DK: update keeping the network, the concentrator and an
> install-code join) and the final image sizes are still to add.

## Hardware validation

The lab runs used images built from the pull-request branches. Each run is
described with the change it validated.

- **Concentrator (#44).**
  - **Setup.** An nRF52840 DK running the NCP as a high-RAM concentrator
    with the defaults, driven by zigbee-rs-hub on a Linux PC. Two EFR32MG24
    zigbee-rs routers, with a TI CC2530 sleepy end device (cc2530-zigbee
    firmware) behind one of them. A sniffer and both routers' logs on one
    timeline. The hub ran a Basic-read workload of about 75 reads and 100
    APS-acknowledged sends an hour.
  - **Runs.** A 12 h soak, then 3.1 h on the final head (with the repair
    fix below). For comparison, 3 h of the same workload on master without
    a concentrator. The first 10 minutes after each reflash or restart were
    reported separately.
  - **Air cost.** About 60 MTORRs an hour plus their relays: Route Request
    frames on air rose from 7 to about 385 an hour with two routers. The
    routers' Route Records and the source-routed frames added to that.
    Channel airtime went from 0.085 % to 0.11–0.12 %.
  - **Delivery.**
    - No hub read failed in any run.
    - APS send failures per hour: 3 of 105 on master; 6 of 102 in the last
      3 h of the soak, all from the event below; 2 of 104 on the final
      head.
    - In the first 10 minutes after a coordinator restart, master failed 4
      of 15 sends: the first unicasts to the two-hop end device failed
      while route discovery ran. The concentrator failed 0 of 24, because
      its startup MTORR gives every router its route at once.
    - Master needed three plain route discoveries in 3 h and counted 8 NWK
      replay rejects, which were repeated copies of the routers' Route
      Requests. The concentrator windows counted none.
  - **Repair fix.** In the 12 h soak, one event cut both routers off from
    the coordinator for about 80 s, costing 6 APS failures; it recovered by
    itself.
    - A Route Record went unacknowledged, and both routers reported their
      failed many-to-one route (Network Status 0x0C).
    - Two reports stayed below the route-error threshold of 3.
    - The next periodic MTORR, which is never retried, was then lost at
      both routers.

    The threshold is now 1, and an APS-acknowledged unicast that runs out of
    retries counts as a delivery failure. On the final head, repair MTORRs
    followed a source-route failure at once and a parent's 0x0C report
    within the minimum interval. No device became unavailable. The
    APS-retry trigger did not fire on hardware; host tests cover it.
  - **Child Route Records.** In the first run a parent sent a Route Record
    for its child before every relayed frame of that child. It now sends
    one per high-RAM MTORR period.
- **Route Record events (#58).** Same setup, the 3.1 h final-head run,
  the hub opting in.
  - 80 events were sent (`0x070B`), 2 held back by the per-device interval
    (`0x070C`) and none dropped (`0x070D`).
  - The hub's per-device record counts added up to the NCP's 80 events.
  - Its map showed the end device's exact path through its parent router.
- **Install-code admission keys (#59).**
  - **Setup.** The nRF52840 DK NCP and the hub, with an EFR32MG24 zigbee-rs
    router built for the lab with the public Silicon Labs example install
    code (AN1089). That build holds only the install-code key. A decrypting
    sniffer watched the air.
  - **Refused without an entry.** An install-codes-only window refused the
    device without an entry: `EVT_DEVICE_JOINED` decision 1, no
    Transport-Key on air.
  - **Joined with an entry.** With its entry the device joined, first
    through a router and then directly. Every Transport-Key went out under
    the install-code key's key-transport key, never under the well-known
    key's. Request-Key, Verify-Key and Confirm-Key completed. The hub used
    the code up on the device's announcement.
  - **NCP restart.** After an NCP restart the hub replayed the waiting entry
    and the window's remainder, still install-codes-only.
  - **Wrong code.** With an entry derived from a different valid code, each
    association got three Transport-Key attempts (0, 5 and 10 s), and the
    Trust Center removed it at the 15 s delivery deadline. Nothing went out
    after the window closed. Before this release the key was sent every
    5 s, indefinitely.
- **Boards restored.** All lab boards were restored to their previous
  flash afterwards.
- **Not run on hardware:**
  - the release candidate;
  - the ESP32-H2/C6, EFR32MG24 and CC2652P7 NCP images with these changes;
  - low-RAM concentrator mode;
  - paths with more than one router relay;
  - a commercial device with a printed install code;
  - the fixes that are host-tested only (below).

## Many-to-one concentrator with source routing (#44, #61)

A field capture showed a coordinator that never sent a many-to-one Route
Request (MTORR), received no Route Records and never source-routed. So
every unicast to a device behind routers depended on route discovery. The
EmberZNet and Z-Stack coordinators that Zigbee2MQTT and ZHA use run as
concentrators. The zigbee-rs NCP now does too.

- **Defaults.**
  - **Every image except CC2652P7 (`compact`): ESP32-H2/C6, EFR32MG24 and
    nRF52840:** high-RAM, an MTORR every 60 s, repairs no sooner than 10 s
    after the previous one, radius 30. These are the EmberZNet settings
    zigpy-bellows applies.
  - **CC2652P7 (`compact`) images:** off. Their 64-entry source-route cache
    is half the 128-device network they are sized for; a host may turn it
    on.
- **MTORRs** go out:
  - at every network start (`NWK_INIT`, `NWK_FORM`, a restore);
  - every maximum interval;
  - as a repair, no sooner than the minimum interval after the previous one.

  A repair follows:
  - a Network Status 0x0B or 0x0C report;
  - a source-routed frame that failed at its first relay;
  - an APS-acknowledged unicast that ran out of retries, except to the
    NCP's own end-device child;
  - a unicast to a device several hops away with neither a source route nor
    a route (a Route Record miss).

  Misses as a class add at most one repair per discovery period, so a
  host's burst after a reboot costs nothing beyond the startup MTORR.
- **Unicasts the NCP originates** go:
  1. directly to an end-device child or a neighbour whose link is confirmed
     both ways;
  2. otherwise over the recorded source route;
  3. otherwise by the routing table;
  4. otherwise by route discovery.

  A device's latest path replaces its older one, a join report through
  another parent drops it, and turning the concentrator off forgets every
  path (#61).
- **Host protocol.** These were defined before but are now implemented on
  every NCP image with capability bit 1 (`CONCENTRATOR`):
  - config `0x000D` `concentrator` and `NWK_CONCENTRATOR`: mode 0 off,
    1 low-RAM, 2 high-RAM, plus the minimum and maximum interval and the
    radius. A one-byte write `[0]` turns it off. The setting is volatile: a
    host that changed it replays it after `EVT_NCP_READY`;
  - `DIAG_GET_SOURCE_ROUTES`, the source-route cache in path order;
  - `DIAG_GET_COUNTERS` group bit 2 counters: `0x0307` MTORRs sent, `0x0308`
    Route Records stored, `0x0309` source-routed sends, `0x030A` Route
    Record misses, `0x030B` Network Status 0x0B/0x0C received, `0x030C`
    source-route delivery failures.
- **zigbee-rs routers** built from this source:
  - set Route Record required on every accepted MTORR (CCB 1487), so a
    concentrator that lost its paths (an NCP restart) relearns them;
  - send their end-device child's Route Record once per high-RAM MTORR
    period, not before every relayed frame of that child;
  - report a failed many-to-one route (Network Status 0x0C) through another
    router neighbour;
  - deliver a source-routed frame straight to their end-device child;
  - forget source routes on leave and reset;
  - stop blocking a concentrator that went silent after at most 300 s.

  Routers keep no source-route cache of their own: the `concentrator`
  feature is for coordinators.

## Route Record events (#58)

A ZRHP host saw a device behind routers only by its last hop. Now:

- **Capability bit 26 `ROUTE_RECORD_EVENTS`** is set on every concentrator
  image. A host that sets `host_caps` bit 5 in `SYS_NEGOTIATE` gets
  `EVT_ROUTE_RECORD` (0x0185) for each Route Record the NCP accepts.
- **Rate.** At most one event per device per discovery period, unless its
  path changed. A global budget of 16, then 10 a second, keeps a burst off
  the host link. A device whose event was not delivered is due again with
  its next record.
- **Counters.** `0x070B` events sent, `0x070C` records held back by the
  interval, `0x070D` due records dropped.
- **When records flow.** Bit 26 means the image *can* report. Records flow
  only while the concentrator runs, and a coordinator that is no
  concentrator drops Route Records addressed to it altogether: it does not
  source-route.
  - On the compact images the concentrator is off by default.
  - A host should read config `0x000D` after each resume and after each
    `NWK_CONCENTRATOR` it sends. zigbee-rs-hub does.

## Install-code admission keys (#59)

Install-code devices join only with the key derived from their install
code. zigbee-rs-hub parses the codes and derives the keys already. The
ZRHP NCP now takes such a key:

- **`SEC_SET_INSTALL_KEY` (0x040B)** `{ieee, key, ttl_s}`.
  - `ttl_s` 1–86 400 adds or replaces the device's entry; 0 removes it, and
    removing an absent entry succeeds.
  - At most 8 entries are held, in RAM only. The host replays them after an
    NCP restart.
  - The command comes with capability bit 27 `INSTALL_KEYS`, capacity 22
    `install_key_table` (8) and counter `0x0506` `install_key_joins`.
- **Admission.** While a device has an entry, its association (direct or
  through any router) is admitted with the entry's key. The Transport-Key
  goes out under that key. The usual link-key exchange follows.
- **Entries are one-time credentials for associations.** Once an entry is
  gone (used up by Verify-Key, removed, expired, or lost in a restart), the
  key it left admits no further association while install codes are
  required. The device it admitted stays a member and rejoins under that
  key.
- **`NWK_PERMIT_JOIN` flags bit 1 "install codes only"** applies for that
  window only.
  - An association without an entry or an install-code key is refused.
  - So is the association of a factory-reset device under a unique key it
    verified earlier: it no longer holds that key.
  - Rejoins are decided as at any other time. A legacy member's Trust
    Center rejoin still gets the network key under the well-known key.
  - An NCP without bit 27 ignores the flag, so hosts set it only with
    bit 27.

## Trust Center: bounded network-key delivery (#59 and this release)

These changes apply to every join, with or without install codes:

- **Delivery deadline.** Every Transport-Key admission must be followed by
  an authenticated frame from the device within
  `bdbTrustCenterNodeJoinTimeout` (15 s): its announcement, a Request-Key
  or a Verify-Key.
  - The key is re-sent every 5 s until then.
  - At the deadline a new admission is removed (Remove-Device to a router
    parent, `EVT_DEVICE_LEFT` "removed by the Trust Center").
  - A member's Trust Center rejoin only stops being sent the key.
  - Before, a joiner that could not decrypt its key (a wrong host-derived
    key) or was gone got a Transport-Key every 5 s indefinitely, across
    restarts.
- **At most 16 deliveries at once** (32 at full capacity). A further
  association or Trust Center rejoin is denied (`EVT_DEVICE_JOINED`
  decision 1) until a place frees, and the device retries. The bounded
  list replaced a per-device table and saves static RAM (see Images).
- **Members across a restart.** Deadlines are kept in RAM and re-armed
  after an NCP restart. A member's Trust Center rejoin that a restart
  interrupts stays a member's, decided by any of:
  - a verified key;
  - a device type learned from its announcement, which a member's rejoin
    now keeps;
  - for a child of the NCP restored from a backup, its type from the
    restored child table.

  A restored device that is not a child of the NCP, has not announced
  itself since the restore and holds an unverified key is still treated as
  a new admission after such a restart.
- **Library policy.** With `TrustCenterInstallCodePolicy::Required`, a
  rejoin is now admitted under an install-code, application-provisioned or
  verified unique key, never the well-known key. The NCP's
  install-codes-only window decides associations only, so this does not
  change NCP behaviour.

## Other changes

- **Docs and tests (#55, #57).** No lab network identifiers in the
  documentation; made-up identifiers in recorded frames and test vectors.
- **Web flasher (#56, #60).** `usb_erase` for boards installed from an
  empty chip (the hub lite images). HMG-01 Plus installs with an erase. The
  console sees USB-serial bridges. The web flasher still does not install
  the NCP images listed under `nrf_images` or the CC2652P7 images.

## Validation

- **Host-tested:**
  - the concentrator: MTORR scheduling, repair triggers and the miss
    window; source-route origination and its precedence; Route Record
    storage and relays;
  - the NCP over the in-memory host link with a mock MAC, on a network of
    coordinator → router → router → end device;
  - the Route Record events: per-device interval, change detection, budget,
    queue and opt-in;
  - the install-key table and the install-codes-only window;
  - the Transport-Key under the install key's key-transport key;
  - the delivery deadline: with and without a restart, members, the bound,
    a restored key without a free deadline;
  - members across a restart, including restored children;
  - the Required policy for rejoins;
  - the concentrator turned off.
- **Lab-tested on hardware:** see [Hardware validation](#hardware-validation).
- **Host-tested only:**
  - the APS-retry repair trigger;
  - a coordinator that is no concentrator dropping Route Records (#58
    follow-up);
  - turning the concentrator off (#61);
  - the bounded delivery list and restart behaviour;
  - the restored-child device type;
  - the Required policy for rejoins.
- **Known issues:**
  - A zigbee-rs router whose many-to-one route failed refuses its own
    frames to the concentrator until the next MTORR arrives, even when the
    coordinator is a confirmed direct neighbour (unchanged router
    behaviour). The repair MTORR that the router's 0x0C report triggers
    shortens this. It goes out no sooner than the minimum interval (10 s)
    after the previous MTORR.
  - After a repair for a 0x0C, the Route Record miss that follows can add
    one more repair MTORR one minimum interval later. This is the
    documented miss rule: a repair for route errors opens no miss window.
  - An MTORR is sent once and not retried (R22). If every router misses
    it, the paths wait for the next repair or period.

## Images

CI builds of master (`6a5eb6bc`, before the restored-child fix of this
release) against the `ncp-v0.1.7` tag (`6e29784a`):

| Image | 0.1.7 | 0.1.8 | Change |
|---|---|---|---|
| ESP32-C6 USJ (app) | 768,704 B | 783,136 B | +14,432 B |
| ESP32-H2 USJ (app) | 751,728 B | 766,224 B | +14,496 B |
| ESP32-H2 Thread BR (app) | 760,160 B | 774,512 B | +14,352 B |
| ESP32-H2 Thread BR, no flow control (app) | 758,976 B | 773,360 B | +14,384 B |
| ESP32-H2 Thread BR, PTA (app) | 770,112 B | 784,464 B | +14,352 B |
| ESP32-H2 Thread BR, 2 MB (app, of 917,504 B) | 760,160 B | 774,512 B (84.4 %) | +14,352 B |
| EFR32MG24 Dongle-M | 468,824 B | 476,712 B | +7,888 B |
| EFR32MG24 BRD4187 | 468,816 B | 476,752 B | +7,936 B |
| EFR32MG24 RF-BM-MG24B1 | 468,664 B | 476,544 B | +7,880 B |
| CC2652P7 dongle, flash | 461,656 B | 469,336 B | +7,680 B |
| CC2652P7 RF-BM-2652P4I, flash | 461,672 B | 469,352 B | +7,680 B |
| CC2652P7, static RAM | 121,224 B | 120,396 B | −828 B |
| nRF52840 DK (VCOM), flash | 464,632 B | 472,764 B | +8,132 B |
| nRF52840 DK (VCOM), static RAM | 185,988 B | 183,864 B | −2,124 B |
| nRF52840 USB images, flash | 474,904–474,960 B | 483,028–483,092 B | +8,124…+8,132 B |
| nRF52840 USB images, static RAM | 175,428 B | 173,308 B | −2,120 B |

- **What grows.** The concentrator, the Route Record events and the install
  keys add code to every NCP image.
- **What shrinks.** The bounded delivery list and the smaller resend
  pacing list reduce static RAM.
- **Stack gates.** All layout and stack gates pass. The CC2652P7 NCP's
  resolved stack gap is 3,200 B (0.1.7: 2,380 B; minimum 2,048 B).
- **Router images.** zigbee-rs router images do not carry the
  `concentrator` feature (no source-route cache); they carry the
  router-side fixes above.

## Upgrade notes

- **Network-wide behaviour change.** On every image except CC2652P7
  (`compact`): ESP32-H2/C6, EFR32MG24 and nRF52840, the concentrator is on
  by default. Expect:
  - an MTORR broadcast a minute;
  - each router's rebroadcast of it;
  - a Route Record from each router before its next frame to the
    coordinator after every MTORR, and from each parent for each of its
    end-device children once per period;
  - while route errors or APS delivery failures keep coming (e.g. a host
    repeatedly sending APS-acknowledged frames to a device that is gone),
    up to one repair MTORR per 10 s, i.e. 6 a minute.

  If a vendor's routers misbehave with many-to-one routing, turn it off
  with config `0x000D` `[0]` (`SYS_SET_CONFIG`) and replay that after every
  `EVT_NCP_READY`.
- **Hubs.** No change is needed. Hosts that want the new features opt in:
  - `host_caps` bit 5 for Route Record events;
  - capability bit 27 for install-code keys and the install-codes-only
    window.

  zigbee-rs-hub uses both from its release after 0.5.0 (hub API 1.11).
- **Joiners that never answer.** A device that does not announce itself or
  start the link-key exchange within 15 s of its Transport-Key is removed.
  Before, it was sent the key indefinitely. It joins again when joining is
  next open.
- **New firmware-update signing key.** The images trust a new ECDSA P-256
  key (`bootloaders/keys/own-ec-p256.*`) for signed `FW_*` updates; the
  previous key never signed a release. Images up to 0.1.7 trust only the
  previous key, so they reach a signed release over a serial or USB flash
  once; from 0.1.8 on, signed releases install over `FW_*`.
- **Going back to 0.1.7.** No stored data format changed. The concentrator
  setting, install-key entries and delivery deadlines are RAM only. A
  device admitted with an install key keeps its committed key in the
  journaled Trust Center record, as for any provisioned key.
