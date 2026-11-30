/* ZRHP NCP memory map for nice!nano-compatible nRF52840 ProMicro /
 * SuperMini boards with the Adafruit UF2 bootloader and S140 v6 (MBR and
 * SoftDevice below 0x26000, kept and disabled at boot; bootloader
 * 0xF4000..0xFE000, MBR parameters and settings above; 0xF0000..0xF4000
 * kept as a guard, as by the zigbee-rs ProMicro sensor). SRAM below
 * 0x20002000 stays with the SoftDevice's interrupt forwarding.
 *
 *   0x00000..0x26000   MBR + S140 (kept)
 *   0x26000..0xC8000   application (648 KiB)
 *   0xC8000..0xF0000   NV journals (160 KiB)
 *   0xF0000..0x100000  guard, UF2 bootloader, MBR parameters, settings (kept)
 *
 * Keep in sync with src/layout.rs.
 */
MEMORY
{
    MBR_SOFTDEVICE : ORIGIN = 0x00000000, LENGTH = 152K
    FLASH          : ORIGIN = 0x00026000, LENGTH = 648K
    NCP_NV         : ORIGIN = 0x000C8000, LENGTH = 160K
    BOOTLOADER     : ORIGIN = 0x000F0000, LENGTH = 64K
    RAM            : ORIGIN = 0x20002000, LENGTH = 248K
}

ASSERT(ORIGIN(MBR_SOFTDEVICE) + LENGTH(MBR_SOFTDEVICE) == ORIGIN(FLASH),
  "ProMicro NCP: the application must start after MBR + S140 at 0x26000");
ASSERT(ORIGIN(FLASH) + LENGTH(FLASH) == ORIGIN(NCP_NV),
  "ProMicro NCP: the application must end at the NV journals");
ASSERT(ORIGIN(NCP_NV) + LENGTH(NCP_NV) == ORIGIN(BOOTLOADER),
  "ProMicro NCP: the NV journals must end at the 0xF0000 guard");
ASSERT(ORIGIN(BOOTLOADER) + LENGTH(BOOTLOADER) == 0x00100000,
  "ProMicro NCP: guard, bootloader, MBR parameters and settings occupy the top 64 KiB");
ASSERT(ORIGIN(RAM) + LENGTH(RAM) == 0x20040000,
  "ProMicro NCP: RAM must end at the top of the 256 KiB SRAM");
ASSERT(_stack_start - __euninit >= 32K,
  "ProMicro NCP: static storage must leave at least 32 KiB for the stack");
