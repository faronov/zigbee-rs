# ZRHP NCP 0.1.5

Changes since `ncp-v0.1.4`. ZRHP stays at protocol 1.0, and hosts written for
0.1.4 keep working. Upgrade when legacy devices drop off the network shortly
after pairing.

## Fix: legacy devices stay on the network (#40)

Legacy devices (e.g. SONOFF SNZB-01 WB01, Xiaomi) were removed ~15 s after
joining; they are now admitted.

- **What happened.** Zigbee 3.0 (R21 and later) devices ask the Trust Center
  for a unique link key right after joining. Legacy devices (pre-R21, Zigbee
  HA 1.2) never do; they keep the default global key. The NCP's Trust Center
  required that exchange, which is the BDB default. It removed a device
  that had not finished the exchange 15 s after the join:
  - it sent Remove-Device to the device's parent, and the parent told the
    device to leave;
  - the device then joined again with a new address, and the cycle
    repeated.
- **Field capture.** A SONOFF SNZB-01 (TI Z-Stack, 2020 firmware) behind a
  Tuya router got the network key, announced itself and then only polled
  its parent. 14.5 s after the join the coordinator sent its parent an APS
  command, and 80 ms later the parent sent the device a NWK Leave.
  Xiaomi/Aqara devices, older Osram/Hue lights and many Tuya devices behave
  the same way.
- **Now.** The NCP admits a device on the key it joined with and never
  removes it for skipping the exchange. EmberZNet and Z-Stack coordinators
  under Zigbee2MQTT and ZHA do the same.
  - **Devices that ask for a unique key** still get one and verify it, as
    before.
  - **An exchange that the device starts and does not finish** (no
    Verify-Key within 15 s) is dropped; the device stays on its old key
    instead of being removed.
  - **APS-secured frames to a legacy device** use the global key it holds.
    This includes the network key the Trust Center sends when the device
    rejoins after missing a network-key change.
  - **A reboot** keeps these devices as they were. Backup and restore keep
    them too (see below).
- **Strict mode.** A host that wants the BDB behaviour can set the new
  config `0x000C` `tc_require_key_exchange` to 1. The setting is volatile:
  set it after every `EVT_NCP_READY`, before `NWK_INIT` or `NWK_FORM`.
  Devices admitted before it was set stay admitted.

## Other changes

- **`EVT_DEVICE_AUTHORIZED` at the device's announcement.** The NCP now
  sends `EVT_DEVICE_AUTHORIZED` (result 0, "network key delivered") when it
  receives a new device's first authenticated `Device_annce`. This also
  covers an announcement relayed by a router. Before, a legacy device never
  got this event, and an R21 device got it only after its key exchange.
  - **Interview timing.** A host that waits for this event before it
    interviews a device can start at once. The Zigbee2MQTT adapter waits for
    it or falls back after 5 s.
  - **Why it matters.** In the field capture, the hub's first requests to a
    device behind a router went out while the device was still joining. They
    started route discoveries that no router answered.
  - **`link_key_type`.** It now reports the key the device holds: 0 for the
    global key, 1 for a key of its own.
- **Backups keep legacy devices on the global key.** A device on the global
  key is now exported with a link block: the global key, origin 0,
  provisional. Before, it had no link block, and a restore registered it
  with an unknown key. That made it a device that cannot rejoin through the
  Trust Center and whose Update-Device reports, as a router, are ignored.
  When a host imports a link block that carries the global key, the NCP
  registers the device on the global key, whatever origin the host gave it.
- **Trust Center robustness.** Before this fix, a pending removal whose
  parent had already been revoked failed the Trust Center's start and every
  later poll. Now the NCP completes the removal locally.

## Validation

- **Host-tested.**
  - The Trust Center table, the Trust Center runtime and the full NCP were
    tested over the host link with the field topology: a legacy device
    behind a router.
  - The device is reported admitted at once and authorized at its
    announcement. It stays admitted for 40 s, and nothing is sent to its
    parent.
  - It survives a reboot and a Trust Center rejoin, and keeps the global
    key through backup and restore.
  - The BDB default and strict mode still remove the device, and an R21
    device still completes its key exchange.
  - With the old default forced back in, the NCP test fails with the
    removal.
- **Not yet run on hardware with a legacy device.** The hardware check is an
  SNZB-01 or a Xiaomi sensor joining through a router and staying past 15 s.
- **Images.** Every NCP image passes its CI layout and stack gates.
  - **Flash.** +0.3 to +1.0 KiB per image (ESP32-H2 USJ app +1,008 B, MG24
    Dongle-M +400 B, CC2652P7 +896 B).
  - **RAM.** Unchanged.

## Upgrade notes

- **Hubs.** No change is needed.
  - **Interview start.** A hub should start a new device's interview at
    `EVT_DEVICE_AUTHORIZED`, not at `EVT_DEVICE_JOINED`, which comes before
    the device has the network key. Keep a fallback timer in case the
    announcement is lost.
  - **Strict mode** is available as config `0x000C`.
- **Devices caught in the leave/rejoin loop** stay once they next join. A
  device that stopped retrying needs to be paired again.
- **Backups.** OCB backups made through a hub now list the global key for
  legacy devices. Restoring one on another stack is harmless, because it is
  the key the device holds.
  - **NCP 0.1.4 or older** does not accept these link blocks. It counts them
    as host-backed, and the devices come back with an unknown key on their
    next secured rejoin.
- **Going back to 0.1.4.** No stored data format changed. Devices admitted
  under 0.1.5 stay, but 0.1.4 removes new legacy joiners again.
