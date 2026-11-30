# ZRHP NCP 0.1.6

Changes since `ncp-v0.1.5`. ZRHP stays at protocol 1.0, and hosts written for
0.1.5 keep working.

**Recommended for networks with third-party routers** (Tuya and others): a
device that joined through such a router could not be interviewed, and this
release routes it through its parent instead (#42). That fix is host-tested
against the field topology; the lab has no third-party router, so it has not
been tested on hardware yet (see [Not tested on hardware](#not-tested-on-hardware)).

## Hardware validation

Tested with hub 0.4.4 on both lab coordinators. The runs used the release
candidate `0.1.6-rc.1`, built from the same source as this release: the
images differ only in the version string, the build ID and the build date.

- **ESP32-S3 Thread BR + ESP32-H2** (H2 Thread BR NCP image):
  - **Update and resume.** The update kept the network. The H2 was left in
    its ROM loader after the update; the hub noticed within 10 s and reset
    it, and the NCP resumed the network (PAN, channel and its sleepy child)
    in 242 ms.
  - **Radio temperature tracking.** A correction every 1 s, never deferred
    (1,853 corrections in 38 min). The longest one took 434 µs; the largest
    delay past its due time was about 9 ms.
  - **Group broadcasts.** 30 of 30 delivered.
  - **Route Requests on air** (packet capture): sent to `0xFFFC` with the
    originator's IEEE address, 4 copies 254–264 ms apart, radius 30.
  - **Stability.** 38 min without an NCP restart or host link error; the
    hub's lowest free heap was 114.6 KB.
- **SONOFF Dongle Max** (EFR32MG24 Dongle-M NCP image):
  - **Update** through the hub's NCP update (`ncp/update`, Gecko
    bootloader). The network, the sleepy ESP32-C6 child and the +8 dBm TX
    power were kept.
  - **Burst of reads to a sleepy device.** 30 pipelined ZCL reads to the
    sleepy ESP32-C6 child: 30 of 30 succeeded, in order, none
    `NOT_DELIVERED`.
  - **Route Requests on air:** the same shape as on the H2.
  - **Network restore.** Restoring a backup of the same network worked.
  - **Stability.** 31 min without an NCP restart; the host link error
    counters did not move.

### Not tested on hardware

- **The route through the parent (#42) with a third-party router.** The
  lab has no such router. Host-tested with the field topology.
- **The destination IEEE address in Route Requests (#42).** The NCP knew no
  IEEE address for the test target, so the captured requests correctly
  left it out. Host-tested.
- **The CC2652P7 NCP (#43).** No hardware; it is not a release image.
- **The ESP32-C6 and ESP32-H2 USJ NCP images** were not run in this round,
  so the temperature tracking was measured on the ESP32-H2 only.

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
  fails without this change). **Not yet tested on hardware with a
  third-party router.**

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
- **Measured on the ESP32-H2:** at most 434 µs per correction, none deferred
  in 38 min (see [Hardware validation](#hardware-validation)). **Not
  measured:** the frequency offset and TX power over temperature.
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
- **On hardware:** see [Hardware validation](#hardware-validation) and
  [Not tested on hardware](#not-tested-on-hardware).
- **Images.** Every NCP image passes its CI layout and stack gates.
  Compared with 0.1.5:
  - **Flash.** ESP32-H2 USJ app +3,392 B, H2 Thread BR +3,152 B, ESP32-C6
    +4,512 B; MG24 Dongle-M +1,576 B; CC2652P7 +944 B.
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
- **From the release candidate.** The pre-release `0.1.6-rc.1` shares the
  firmware version word 0.1.6 with this release, in the `FW_*` update and in
  the Gecko image. An NCP that runs it therefore accepts 0.1.6 as an update
  (and the other way round). Its firmware is the same apart from the version
  string; the ZRHP version string tells them apart.
- **Going back to 0.1.5.** No stored data format changed.
