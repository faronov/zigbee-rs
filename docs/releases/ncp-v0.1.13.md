# ZRHP NCP 0.1.13

Changes since `ncp-v0.1.12`. ZRHP stays at protocol 1.0, and hosts written
for 0.1.12 keep working. A small release with one fix.

**Update if you changed or restored your Zigbee radio** and battery devices
have not answered since.

## A battery device that was lost comes back by itself (#153)

Battery devices sleep and ask their parent for messages now and then. A
radio that was replaced, reset, or restored from a backup without the device
no longer knows that it is the parent. The device does not notice: its
questions are still acknowledged, and its reports may still arrive. But
nothing sent to it does: no settings, no commands, no answer to a read.

The NCP now asks such a device to join again, as the Zigbee specification
requires. The device does that with the keys it has. Joining does not have to
be open, and nobody has to press a button.

- **How long it takes:** the NCP first listens for 3 minutes after its own
  start or a restore. Then the device has to ask twice: a sensor that asks
  every 30 seconds was back after 3 min 45 s, one that asks once an hour needs
  up to two hours.
- **It works for devices that asked this radio directly.** A device behind
  another router needs an update of that router if it is a zigbee-rs one.
- **It needs a device that follows the request.** The Zigbee specification
  requires that. We tried it with zigbee-rs sensors only, not with battery
  devices of other makers. One that ignores the request is no worse off than
  before.
- **A device you removed is not brought back.** If it slept while it was
  removed, it is sent away when it asks again. After a restart of the radio it
  is asked to join like a lost one, and the hub has to remove it again;
  zigbee-rs-hub does that by itself.

## Not noticeable in an NCP

- **Geniatech GTW360 behind MCUboot (`gtw360-mcuboot`):** this image now logs
  errors only, no warnings, to make room for the fix. It is still **untested:
  nobody has run it on that gateway.**
- #148, #150 and #152 change code that the NCP images contain, but nothing a
  host or a user of the NCP sees.
- Everything else since 0.1.12 (#147, #149, #154) is for routers and sensors
  built with zigbee-rs, and is not in the NCP images. That includes the
  sensor's side of a lost parent (#154): a sensor needs new firmware for it.

## Before you update

- **Network, devices and Green Power pairings are kept**, as with every update
  of the app. Hosts need no change.
- **Leave Green Power switches alone for a minute before the update**, as the
  notes of 0.1.12 say.
- **Signed `FW_*` files** are signed with the same key as 0.1.12.
- **Going back to 0.1.12** is possible.

## Known

- **A radio that heard almost nothing for two minutes (#156)**, seen once on an
  ESP32-H2 with 0.1.12. It recovered by itself. The cause is not known, and this
  release does not change it.

## Hardware validation

To follow in this pull request.

## Images

To follow from the dry run.
