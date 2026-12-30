**English** | [Русский](README.ru.md)

# Bootloader for products with `esp-ota`

ESP-IDF v5.5.1 second-stage bootloader with
`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`, nothing else changed. `esp-ota` works
without it; it covers one more case: an image that crashes or hangs and is
reset before its own boot check. The bootloader that espflash brings along
starts such an image again and again, this one starts the previous image.

| file | chip | flash |
|---|---|---|
| `esp32c6-4mb.bin` | ESP32-C6, all revisions | 4 MB, DIO, 80 MHz, partition table at `0x8000` |

It gets onto the chip with the first installation over USB
([guide](../../docs/book/src/advanced/ota-own-product.md)). An update over
Zigbee never writes it, so a device in the field keeps the one it has.

`build.sh` builds it again and compares the bytes; CI does that in Espressif's
`espressif/idf:v5.5.1` image whenever this directory changes. For another chip or
flash size change the target and `CONFIG_ESPTOOLPY_FLASHSIZE_*` in
`project/sdkconfig.defaults`, and pass the result to
`tools/package-esp-ota.py first --bootloader`.

The binary is built from ESP-IDF, © Espressif Systems, Apache License 2.0.
