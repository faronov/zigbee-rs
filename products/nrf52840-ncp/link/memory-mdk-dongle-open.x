/* ZRHP NCP memory map for the Makerdiary nRF52840 MDK USB Dongle with
 * Makerdiary's Open Bootloader, a build of Nordic's nRF5 SDK open USB
 * bootloader (MBR at 0, bootloader at 0xE0000, MBR parameters 0xFE000,
 * bootloader settings 0xFF000; DFU zip through nrfutil), as on the PCA10059.
 * The bootloader updates the application in place and keeps the 12 KiB
 * below itself as application data; the journals end at 0xE0000. (The
 * UF2 map, memory-mdk-dongle.x, would put the journals over this
 * bootloader.)
 *
 *   0x00000..0x01000   MBR (kept)
 *   0x01000..0xB8000   application (732 KiB)
 *   0xB8000..0xE0000   NV journals (160 KiB, as on the DK)
 *   0xE0000..0x100000  open bootloader, MBR parameters, settings (kept)
 *
 * Keep in sync with src/layout.rs.
 */
MEMORY
{
    MBR        : ORIGIN = 0x00000000, LENGTH = 4K
    FLASH      : ORIGIN = 0x00001000, LENGTH = 732K
    NCP_NV     : ORIGIN = 0x000B8000, LENGTH = 160K
    BOOTLOADER : ORIGIN = 0x000E0000, LENGTH = 128K
    /* The MBR keeps its interrupt forwarding address in the first 8 bytes
     * of RAM (Nordic: application RAM from 0x20000008, as the radio lab's
     * map). An application that zeroes them forwards every interrupt to
     * address 0: no USB enumeration (seen on a PCA10059). */
    RAM        : ORIGIN = 0x20000008, LENGTH = 256K - 8
}

ASSERT(ORIGIN(MBR) + LENGTH(MBR) == ORIGIN(FLASH),
  "MDK dongle (Open Bootloader) NCP: the application must start right after the MBR");
ASSERT(ORIGIN(FLASH) + LENGTH(FLASH) == ORIGIN(NCP_NV),
  "MDK dongle (Open Bootloader) NCP: the application must end at the NV journals");
ASSERT(ORIGIN(NCP_NV) + LENGTH(NCP_NV) == ORIGIN(BOOTLOADER),
  "MDK dongle (Open Bootloader) NCP: the NV journals must end at the open bootloader (0xE0000)");
ASSERT(ORIGIN(BOOTLOADER) + LENGTH(BOOTLOADER) == 0x00100000,
  "MDK dongle (Open Bootloader) NCP: bootloader, MBR parameters and settings occupy the top 128 KiB");
ASSERT(ORIGIN(RAM) == 0x20000008,
  "MDK dongle (Open Bootloader) NCP: RAM must start after the MBR's 8 reserved bytes");
ASSERT(ORIGIN(RAM) + LENGTH(RAM) == 0x20040000,
  "MDK dongle (Open Bootloader) NCP: RAM must end at the top of the 256 KiB SRAM");
ASSERT(_stack_start - __euninit >= 32K,
  "MDK dongle (Open Bootloader) NCP: static storage must leave at least 32 KiB for the stack");
