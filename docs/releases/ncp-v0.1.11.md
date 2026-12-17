# ZRHP NCP 0.1.11 (unreleased)

Changes since `ncp-v0.1.10` so far. ZRHP stays at protocol 1.0.

- **An image for the Thread BR board with a 2 MB H2.** The Espressif
  Thread Border Router board comes with an ESP32-H2-MINI-1 of 2 MB
  (`-H2S`) or 4 MB (`-H4S`) flash. Until now the release had only the
  4 MB image (`h2-br`). On a 2 MB H2 that image starts, but the NCP
  refuses to start the stack ("layout mismatch"), so the board had no
  working release image.
  - The new release board `h2-br-2mb` (`thread-br-h2-ncp-2mb`, files
    `zrhp-ncp-h2-br-2mb-<version>-*`) is the same build as `h2-br` (UART0
    to the S3 at 921,600, RTS/CTS on R19/R20) with the 2 MB layout
    (feature `flash-2mb`, the ZBBridge-PR2 image's partition table):
    two 896 KiB app slots and the same 192 KiB `zbnv` with every NV
    journal. It reports the same board name, so zigbee-rs-hub on the S3
    takes it as the Thread BR board's image.
  - **Web flasher:** one entry for the Thread BR board's H2. The page reads
    the H2's flash ID and offers the image that fits (2 MB or 4 MB, the
    largest first). Earlier releases join the same entry, and on a 2 MB H2
    their 4 MB image is disabled.
  - **zigbee-rs-hub on the S3:** "Install from GitHub" asks for the 4 MB
    board until the hub picks the board by the H2's flash size. Meanwhile,
    upload the `h2-br-2mb` files by hand (Settings › Zigbee radio firmware
    › Flash…): the app, the bootloader, the partition table and the blank
    `otadata`.

## Hardware validation

Not yet: see the pull request.
