/*
 * Start the ESP32-S31 `.text` on its own 64 KiB flash MMU page.
 *
 * esp-hal 1.2.3 (ld/esp32s31/esp32s31.x) leaves only a 0x24-byte
 * `.text_gap` between `.rodata` and `.text`, so both share an MMU page and
 * must keep the same virtual-to-flash offset. espflash pads a flash segment
 * that ends less than 0x24 bytes past a page boundary (an ESP-IDF bootloader
 * workaround). When `.rodata` ends there, that padding eats the gap and
 * espflash pads `.text` to the next page instead: the shared page then maps
 * to two flash pages (`MappingAlignment` in esp_app_image.py /
 * esp_image.rs). Same fragment as examples/esp32s31-sensor/text-page.x;
 * examples/esp32c5-sensor/text-page.x does the same for the
 * C5 (esp-hal 1.1.2).
 *
 * 64 KiB is the MMU page size of these images (application descriptor);
 * a 64 KiB boundary is also a boundary of the smaller page sizes. `.text`
 * starts 0x20 bytes into a page, where the image and segment headers put it
 * in the file.
 */
SECTIONS {
  .text_page (NOLOAD) : {
    . = . + 8;
    . = ALIGN(0x10000) + 0x20;
  } > ROM
}
INSERT BEFORE .text;
