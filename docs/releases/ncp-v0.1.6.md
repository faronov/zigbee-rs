# ZRHP NCP 0.1.6

Changes since `ncp-v0.1.5`. ZRHP stays at protocol 1.0, and hosts written for
0.1.5 keep working. Upgrade when devices that pair through third-party
routers are not interviewed.

`ncp-v0.1.6-rc.1` is a release candidate of this version: same content,
published as a GitHub pre-release for hardware testing.

## Fix: interviews of devices that join through another router (#42)

A device that joined through a third-party router could not be reached right
after joining, so the hub's interview never got to it.

- **What happened.** The hub started the interview as soon as the NCP
  reported the join. The NCP had no route to the new device yet, so it
  broadcast a Route Request. No router answered it, and the interview failed
  with `ROUTE_DISCOVERY_FAILED`.
- **Field capture.** A SONOFF SNZB-01 joined five times through two
  third-party routers (one Tuya/Telink). Each time the NCP sent its Route
  Request 41–81 ms after it sent the network key to the parent, and
  100–350 ms before the parent passed the key on to its sleepy child. Both
  routers relayed the request; neither answered. The first interview
  request (`Node_Desc_req`) never went out.
- **The routers are right.** Until a new child has proven that it holds the
  network key, Zigbee R22 forbids its parent to answer requests on the
  child's behalf (§4.6.3.2.1). The child proves it with its first secured
  frame, usually its announcement.
- **Now.** When a router reports a device that joined or rejoined through
  it (Update-Device), the NCP routes that device through the reporting
  router. The first unicast to the device goes to its parent at once, with
  no Route Request.
  - **The parent may still hold the frame back** until the device has
    announced itself. The APS or host retry then gets through, without a new
    route discovery.
  - **Only for a parent the NCP hears directly**, with a link that works in
    both directions. A device whose parent is further away is left to route
    discovery, as before.
  - **The route is an ordinary one.** A failed delivery, a route error, a
    later Route Reply or Update-Device, or idle expiry replaces or drops it,
    as for a discovered route. A "device left" report from that parent drops
    it.
  - **Unchanged:** devices that join the NCP directly, its own children, and
    many-to-one routes.
- **Validation.** Host-tested: the field topology over the host link, where
  the interview request now goes to the parent with no Route Request (it
  fails without this change). **Pending field validation with third-party
  routers.**

## Route Requests follow Zigbee R22 (#42)

- **Sent to routers only.** Route Requests now go to the routers-only
  broadcast address `0xFFFC` instead of `0xFFFF` (R22 §3.4.1.2). Parents no
  longer forward each of them to every sleepy child.
- **Destination IEEE address.** The request carries the destination's IEEE
  address when the NCP knows it (§3.4.1.3.1).
- **Retries.** Each Route Request is sent 4 times (once and 3 retries),
  254 ms apart (§3.6.3.5.1). Before, it was sent once.

## ESP32-H2 and ESP32-C6: radio temperature tracking (#45)

- **What changed.** The ESP NCPs now let the radio correct itself for the
  chip's temperature every second, as ESP-IDF does
  (`phy_param_track_tot`). The RF PLL and the TX gain follow the
  temperature. Before, they kept the values calibrated at boot.
- **Only while the radio is idle.** The correction runs only while the
  radio is receiving with nothing in flight; a busy radio defers it to the
  next poll.
- **Statistics.** The NCP logs them to the host (ZRHP log, info level) 60 s
  after boot and then every 10 minutes:
  `[RADIO] phy-track N deferred N last N us max N us late-max N us`
  (corrections, deferrals, the last and longest correction, and the largest
  delay past the due time).
- **Not yet measured on hardware:** the time each correction takes, and the
  frequency offset and TX power over temperature.
- The ESP32-H2, ESP32-C6 and ESP32-C5 sensor firmware gets the same
  tracking.

## Other changes

- **CC2652P7 NCP: boot stack (#43).** The CC2652P7 NCP built its large
  tables on the stack at boot: a 50.4 KB call chain against 26.4 KB of
  stack, which would have overflowed on every boot. It now builds each of
  them in place, in static storage, and boot needs 10.9 KB.
  - The CC2652P7 NCP is not a release image and has not run on hardware
    yet.
  - One path the NCP never takes (a rejoin of the coordinator itself) still
    has a worst-case bound above the stack. CI caps it, and the CC26x2
    platform guide lists it as open.
- **APS initialization (#43).** One APS counter
  (`consecutive_ack_failures`) was left uninitialized when the APS layer was
  built in place. Zeroed RAM hid it; it is now set explicitly.
- **CI (#43).** A stack gate for Cortex-M images (the CC2652P7 NCP), and
  tests of the protocol crates in their reduced feature sets.

## Validation

- **Host-tested.**
  - The route through the parent: the NWK layer, the Trust Center runtime
    and the full NCP over the host link with the field topology.
  - The Route Request format, destination and three retries at 254 ms.
  - The temperature tracking schedule.
- **Pending field validation:** the route through the parent, with a device
  joining through a third-party router.
- **Not yet run on hardware:** the temperature tracking (ESP32) and the
  CC2652P7 NCP.
- **Images.** Every NCP image passes its CI layout and stack gates.
  Compared with 0.1.5:
  - **Flash.** ESP32-H2 USJ app +3,392 B, H2 Thread BR +3,152 B, ESP32-C6
    +4,528 B; MG24 Dongle-M +1,584 B; CC2652P7 +944 B.
  - **RAM.** +72 B on the ESP32-H2 USJ and ESP32-C6 images and +64 B on
    the H2 Thread BR (temperature tracking); CC2652P7 +4 B.
  - **Stack.** The static stack bound of the ESP NCPs fell by about 1.9 KB
    (#43).

## Upgrade notes

- **Hubs.** No change is needed.
  - **Interview start.** A hub that interviews at `EVT_DEVICE_JOINED` now
    reaches a device behind a router neighbour. Starting at
    `EVT_DEVICE_AUTHORIZED` (see 0.1.5) and retrying is still better: the
    parent may hold frames back until the device has announced itself.
- **Firmware version word.** `0.1.6-rc.1` and `0.1.6` share the firmware
  version word 0.1.6 in the `FW_*` update and the Gecko image. Both
  directions are therefore accepted as updates, rc to final and final to
  rc. The ZRHP version string tells them apart.
- **Going back to 0.1.5.** No stored data format changed.
