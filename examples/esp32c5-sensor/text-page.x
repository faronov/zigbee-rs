/*
 * Start the ESP32-C5 `.text` on its own 64 KiB flash MMU page.
 *
 * esp-hal 1.1.2 leaves only a 0x24-byte `.text_gap` between `.rodata` and
 * `.text` on the C5, so both share an MMU page and must keep the same
 * virtual-to-flash offset. espflash pads a flash segment that ends less than
 * 0x24 bytes past a page boundary (an ESP-IDF bootloader workaround). When
 * `.rodata` ends there, that padding eats the gap and espflash pads `.text`
 * to the next page instead: the shared page then maps to two flash pages
 * (`MappingAlignment` in esp_app_image.py / esp_image.rs).
 *
 * esp-hal 1.1.2 already page-aligns `.text` on the C6/H2 (esp-hal #4847,
 * #4865); this applies the same layout to the C5. `.text` starts 0x20 bytes
 * into a page, where the image and segment headers put it in the file.
 */
SECTIONS {
  .text_page (NOLOAD) : {
    . = . + 8;
    . = ALIGN(0x10000) + 0x20;
  } > ROM
}
INSERT BEFORE .text;
