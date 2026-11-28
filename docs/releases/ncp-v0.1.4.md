# ZRHP NCP 0.1.4

Changes since `ncp-v0.1.3`. ZRHP stays at protocol 1.0. Every new message,
field or behaviour a host can see is announced by a capability bit, a
capacity or a host opt-in, so hosts written for 0.1.3 keep working.

`ncp-v0.1.4-rc.1` is a release candidate of this version: same content,
published as a GitHub pre-release for hardware testing.

## Highlights

- **Child poll events (#30).** On request, the NCP tells the host when a
  sleepy child polls (`EVT_CHILD_POLL`, `0x018C`). The event carries the
  child's address, IEEE, the Frame Pending bit of the ACK to its poll, and
  how many polls were not reported. A host can then treat the device as
  awake and send what it has queued for it.
  - It is rate-limited: one event per child per 2 s, and 10 per second
    overall after a burst of 16.
  - Off unless the host asks for it (`host_caps` bit 4). The NCP advertises
    it with capability bit 25, and config `0x000B` sets the per-child
    interval.
  - The Frame Pending bit is exact on EFR32 Series 2 (MG24 NCP), ESP32,
    CC26x2 and nRF52 parents, and "unknown" where the radio cannot tell.
- **Fewer link retransmissions on UART NCPs (#29).** Acknowledgements now
  go out ahead of queued data, and the retransmission timeout has a floor
  derived from the line rate.
  - Measured on an MG24 NCP at 115 200 baud without flow control, over
    30 minutes of reads: 1 retransmission from the NCP in 85,621 frames and
    none from the host. Before this change the figures were 724 and 464 in
    35 minutes.
  - The host-side half needs the hub to tell the link its baud rate (hub
    0.4.3 or later).
- **TX power on the EFR32MG24 NCP (#28).** `NWK_SET_TX_POWER` now works on
  the MG24 (SONOFF Dongle Max): −24…+20 dBm on the 20 dBm PA, −30…+10 dBm
  on the 10 dBm PA.
  - Each request selects a power step of the radio's PA table (RAIL's
    table). The reported power is never above the request, and setting it
    again gives the same step.
  - Every NCP that can set its power (ESP32 and MG24) now reports its range
    when the host connects (`SYS_NEGOTIATE` capacities 20/21), so a hub can
    show the bounds.
- **On-time ACKs on EFR32 Series 2 (#35).** The MG24 NCP and the EFR32
  Series 2 routers send each Imm-Ack from short timed steps instead of
  holding the CPU in the radio interrupt for the whole ACK.
  - The longest radio interrupt fell from 670 µs to about 75 µs on the
    MG24 NCP.
  - ACKs now start 192 µs after the frame, as IEEE 802.15.4 specifies;
    before, some started at about 160 µs.
  - In the hardware run, sends the router never ACKed dropped from 73 to 4.
- **Children that are gone stay gone (#32).** Children restored from a
  backup, or reloaded after a reboot, now age out like any other child.
  - Backups and table reads list only live children.
  - A child whose timeout was unknown gets the standard default (256 min)
    instead of about 11 days.
- **Frame Pending on the other parents (#33).** The CC26x2, nRF52,
  TLSR8258 and BL702 parents now apply the #23 fix as well: a parent no
  longer sends a frame to a sleepy child right after telling it, in the
  ACK, that nothing was pending.

## SONOFF Dongle Max: default TX power +8 dBm

- **New default.** The Dongle-M NCP now starts at +8 dBm (0.1.3: +10 dBm).
  The host can set another power at any time with `NWK_SET_TX_POWER`, for
  example through the hub's TX power setting.
- **EU limit.** For 802.15.4 the limit that binds first in the EU is
  ETSI EN 300 328's power spectral density limit, 10 dBm/MHz EIRP, not the
  20 dBm EIRP limit on total power. About 70 % of an 802.15.4 signal's power
  falls in the busiest 1 MHz, so the PSD limit allows about 11.5 dBm EIRP.
- **What that means for the Dongle Max.** With an antenna of about 5 dBi
  (our estimate; SONOFF does not publish it), that is about +6.5 dBm
  conducted, and +6 dBm would comply by this estimate. The new +8 dBm
  default is about 1.4 dB above it, by the user's choice.
- **These are computed estimates, not a measurement.** The regional limit is
  the user's responsibility; the NCP applies no regional cap.

## Upgrade notes

- **Hub version.** Child poll events, the TX power range and the host side
  of the line-rate retransmission floor need **hub 0.4.3 or later**. Older
  hubs keep working:
  - no poll events, because the host must opt in;
  - no range shown, because unknown capacities are ignored;
  - the NCP's own retransmissions still drop, but the host's do not.
- **ESP32 NCPs.** A child poll whose ACK decision was lost is now dropped
  instead of answered, and the child polls again. This happens rarely: when
  the radio's poll log was overwritten, or with a retransmitted poll.
- **Firmware version word.** `0.1.4-rc.1` and `0.1.4` share the firmware
  version word 0.1.4 in the `FW_*` update and the Gecko image. Both
  directions are therefore accepted as updates, rc to final and final to
  rc. The ZRHP version string tells them apart.
- **Going back to 0.1.3.** No stored data format changed since 0.1.3.

## Not in the NCP images

The fast-poll activity windows for sleepy sensors (#31, measured in #34)
change the sensor firmware, not the NCP.
