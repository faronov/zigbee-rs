**English** | [Русский](ota-own-product.ru.md)

# Zigbee updates for your own ESP32 product

For firmware outside this repository, on an ESP32-C6, H2, C5 or S31, built on
`router-app`: an always-on End Device or a router. The complete example is the
[ESP32-C6 always-on End
Device](../platform-guides/esp32.md#always-on-end-device-with-updates). Its OTA
code is in two places: `examples/esp32c6-sensor/src/ed_ota.rs` (boot check,
trial, restart) and the module `with_ota` in
`products/esp32-zigbee-devkit/src/profile.rs` (writer and OTA client). How the
parts work is in [OTA Updates](./ota.md#always-on-end-devices-and-routers).

**Status:** the example has done updates on an ESP32-C6, and came back from
broken images ([results](../platform-guides/esp32.md#always-on-end-device-with-updates)).
[An external ESP32-C6 product](https://github.com/faronov/zigbee-rs/issues/251)
also updated through ZHA. Other chips and routers are not verified.

## 1. Before you start

- **USB once more.** The chip needs a partition table with two slots, a first
  image that has OTA, and a bootloader with rollback. Everything after that can
  come over Zigbee, except the bootloader and the table.
- **Pair again in ZHA.** ZHA reads the cluster list when a device is paired. A
  device it knows without the OTA cluster gets no update entity.
- **Keep the board within reach** until your first updates have worked. An image
  that hangs does not bring the old one back by itself, unless your firmware
  runs a watchdog; the example does, from the boot check to the confirmation.

## 2. Partition table

`otadata`, two equally large application slots and one `data, undefined`
partition for the Zigbee state, in this order. Further data partitions may
follow, further applications may not. For 4 MB:

```text
otadata,  data, ota,       0x9000,   0x2000,
ota_0,    app,  ota_0,     0x10000,  0x1F0000,
ota_1,    app,  ota_1,     0x200000, 0x1F0000,
zbnv,     data, undefined, 0x3F0000, 0x10000,
```

If your device is already in a network, leave its Zigbee data where it is and
build the table around it. The same numbers go into the firmware as an
`OtaLayout`. It does not compile if they do not fit together, and an image with
another table on the chip refuses updates.

## 3. Your key

```bash
openssl ecparam -name prime256v1 -genkey -noout -out ota-key.pem
zigbee-rs/tools/package-esp-ota.py key ota-key.pem
```

The second command prints the public half as Rust code for your firmware. Keep
the file `ota-key.pem` out of your repository and make a copy: without it the
device can only be updated over USB. `KeySet` takes up to three keys, so a
second one can be built in as a spare. The keys of this repository are never
trusted.

This protects updates over Zigbee. It is not secure boot: over USB the chip
still takes anything.

## 4. Firmware

```toml
esp-ota = { path = "zigbee-rs/esp-ota", features = ["esp32c6"] }
mcuboot-image = { path = "zigbee-rs/mcuboot-image" }
router-app = { path = "zigbee-rs/apps/router", default-features = false, features = ["ota"] }
```

`esp-ota` works with esp-hal 1.0 to 1.2. `esp-ota/outside-consumer` is the
smallest product that builds. The steps:

1. At the start, **before the Zigbee state is opened**, call `check_boot` with
   `EspOtaFlash::new(driver, &LAYOUT)`. The driver is a `MultiwriteNorFlash`
   over the whole chip, for example `esp_storage::FlashStorage`. On
   `RolledBack` reset at once. On `PendingVerify` the image is on trial.
   Using `esp32-zigbee-devkit-product` as `product`? `product::ota::ota_flash()`
   already supplies the driver and `product::layout::OTA_LAYOUT`.
2. Build the writer with `signed_writer(flash, reset, KeySet::new(&KEYS),
   image_version(version))`, and an `OtaManager` whose `OtaConfig` has your
   manufacturer code, image type, hardware version and the same `version`. Wrap
   your profile in `WithOta`. Start with `block_size: 48` (bytes requested
   per block) and `auto_accept: true` (start downloading on an offer).
3. Call `RouterOta::new(RouterOtaPolicy::coordinator(endpoint), true, reset)`.
   Set `accepts_images` to `true` only with a working installer. It enables
   scheduled queries and acceptance of offers. With `auto_accept: false`,
   the client re-queries before accepting the same offer. To decline all
   offers, set **both** flags to `false`. For an image on trial call
   `begin_trial(ImageTrial::WINDOW_MS)`.
4. After every `app.step()` call `after_step`, then ask `trial_verdict`:
   - `Confirm`: call `confirm_image`. If it returns `false`, try again after a
     later step;
   - `RollBack`: call `esp_ota::roll_back` and reset.
5. When `after_step` returns `RestartReady`, call `prepare_restart` and
   `restart` **when it suits your device**. Nothing restarts before you do. If
   one of them fails, wait a minute before the next try. While waiting,
   `Active` can follow `RestartReady` if the radio gets busy again. Keep
   calling `after_step`; only `Idle` means the session ended.
6. During the trial everything that stops the image has to restart the chip.
   For a panic, `esp-backtrace` has the feature `custom-halt`: it calls your
   function `custom_halt`. For a hang you need a watchdog that the main loop
   feeds.
7. Leave `RouterPolicy::secure_rejoin_failure_limit` at 0. With a limit a new
   image could erase the network state before the old one returns.

### The trial

A new image is on trial until your OTA server has answered it, normally five
seconds after the start, and at most for 15 minutes. **Every restart before
that brings the old image back**, also a power cut or the reset button. The
update then has to be sent again. An update sent during the trial is declined.

`trial_verdict` takes one answer from you: does the product itself work? For a
bridge that is the link to the device it controls. Return `false` until it
does. The trial lasts that much longer, and an image that never gets there goes
back after 15 minutes.

Take a manufacturer code other than `0x6D6B`, which is this repository's, and
an image type of your own for each kind of device. A server offers a file to
every device that asks with the same pair.

## 5. The first installation, over USB

**Do not erase the whole flash on a paired board.** Preserve `zbnv` at
the same address. Otherwise the coordinator may reject frames after the
device loses its counters. Check the old partition table before writing.

```bash
espflash save-image --chip esp32c6 target/riscv32imac-unknown-none-elf/release/bridge bridge.bin
zigbee-rs/tools/package-esp-ota.py first bridge.bin --chip esp32c6 --partitions partitions.csv \
  --output first.bin
espflash write-bin --chip esp32c6 0x0 first.bin
```

`first.bin` is a bootloader with rollback, your table, an empty `otadata` and
the application. It writes from address 0 to the end of the application and
leaves the rest alone. The bootloader is
[`esp-ota/bootloader`](https://github.com/faronov/zigbee-rs/tree/master/esp-ota/bootloader):
ESP-IDF's own, for an ESP32-C6 with 4 MB. For another chip or size build one
the same way and pass it with `--bootloader`.

With `espflash flash` you get espflash's bootloader instead. Updates work with
it too, but an image that crashes before `check_boot` is then started again and
again, and only USB helps.

## 6. Package an update

Raise the version in your firmware first; the device ignores a file that is not
newer.

```bash
espflash save-image --chip esp32c6 target/riscv32imac-unknown-none-elf/release/bridge bridge.bin
zigbee-rs/tools/package-esp-ota.py pack bridge.bin --chip esp32c6 --partitions partitions.csv \
  --version 0x01020003 --manufacturer 0x1234 --image-type 0x0001 \
  --model "Garage bridge" --sign-key ota-key.pem --output ota/
```

Copy `ota/` to the Home Assistant configuration, for example as `zigpy_ota/`:

```yaml
zha:
  zigpy_config:
    ota:
      extra_providers:
        - type: zigpy_local
          index_file: /config/zigpy_ota/index.json
```

Restart Home Assistant and open the device's update entity. If the old
firmware had no OTA client, try **Reconfigure** in ZHA before pairing again.
The device keeps working until your firmware allows a restart.

## 7. What to try first

On a spare board, in this order:

1. a normal update. Afterwards: still in the network, no new pairing, the new
   version in ZHA;
2. a power cut in the middle of the download. The old image starts, and the
   next attempt begins from the start;
3. an image that panics three seconds after its start, before it can be
   confirmed, and one whose product check stays `false`. The old image comes
   back, the second time after 15 minutes;
4. a file signed with another key. It is downloaded and refused.
