/* ZRHP NCP memory map for the Makerdiary nRF52840 MDK USB Dongle with its
 * UF2 bootloader (Adafruit layout: MBR at 0, bootloader 0xF4000..0xFE000,
 * MBR parameters and bootloader settings 0xFE000..0x100000). UF2 writes
 * only the blocks of the file.
 *
 *   0x00000..0x01000   MBR (kept)
 *   0x01000..0xCC000   application (812 KiB)
 *   0xCC000..0xF4000   NV journals (160 KiB)
 *   0xF4000..0x100000  UF2 bootloader, MBR parameters, settings (kept)
 *
 * Keep in sync with src/layout.rs.
 */
MEMORY
{
    MBR        : ORIGIN = 0x00000000, LENGTH = 4K
    FLASH      : ORIGIN = 0x00001000, LENGTH = 812K
    NCP_NV     : ORIGIN = 0x000CC000, LENGTH = 160K
    BOOTLOADER : ORIGIN = 0x000F4000, LENGTH = 48K
    RAM        : ORIGIN = 0x20000000, LENGTH = 256K
}

ASSERT(ORIGIN(MBR) + LENGTH(MBR) == ORIGIN(FLASH),
  "MDK dongle NCP: the application must start right after the MBR");
ASSERT(ORIGIN(FLASH) + LENGTH(FLASH) == ORIGIN(NCP_NV),
  "MDK dongle NCP: the application must end at the NV journals");
ASSERT(ORIGIN(NCP_NV) + LENGTH(NCP_NV) == ORIGIN(BOOTLOADER),
  "MDK dongle NCP: the NV journals must end at the UF2 bootloader (0xF4000)");
ASSERT(ORIGIN(BOOTLOADER) + LENGTH(BOOTLOADER) == 0x00100000,
  "MDK dongle NCP: bootloader, MBR parameters and settings occupy the top 48 KiB");
ASSERT(ORIGIN(RAM) + LENGTH(RAM) == 0x20040000,
  "MDK dongle NCP: RAM must end at the top of the 256 KiB SRAM");
ASSERT(_stack_start - __euninit >= 32K,
  "MDK dongle NCP: static storage must leave at least 32 KiB for the stack");
