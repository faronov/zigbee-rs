/* ZRHP NCP memory map for the Geniatech GTW360's nRF52840 behind the MCUboot
 * of devbis/nrf-ncp release 2.9.2-20251110 (the flash map compiled into that
 * bootloader, not the partitions in the repository's mcuboot.overlay):
 *
 *   0x00000..0x0C000   MCUboot (kept)
 *   0x0C000..0x0C200   image header (nrf_release.py)
 *   0x0C200..0x7EE00   application (459 KiB)
 *   0x7EE00..0x7F000   TLVs: SHA-256, key hash, signature
 *   0x7F000..0x80000   the sector swap-using-move needs (unused)
 *   0x80000..0x81000   primary slot trailer sector
 *   0x81000..0xCD000   secondary slot, unused
 *   0xCD000..0xF5000   NV journals (160 KiB), inside the secondary slot
 *   0xF5000..0xF6000   secondary slot trailer sector (never written)
 *   0xF6000..0x100000  ZBOSS NVRAM and settings of the previous firmware
 *                      (kept, never written)
 *
 * Keep in sync with src/layout.rs (asserted there and by
 * examples/nrf52840-ncp/tools/verify-layout.py).
 */
MEMORY
{
    MCUBOOT : ORIGIN = 0x00000000, LENGTH = 48K
    HEADER  : ORIGIN = 0x0000C000, LENGTH = 0x200
    FLASH   : ORIGIN = 0x0000C200, LENGTH = 0x72C00
    TLVS    : ORIGIN = 0x0007EE00, LENGTH = 0x200
    SLOT_TAIL : ORIGIN = 0x0007F000, LENGTH = 8K
    NCP_NV  : ORIGIN = 0x000CD000, LENGTH = 160K
    KEPT    : ORIGIN = 0x000F5000, LENGTH = 44K
    RAM     : ORIGIN = 0x20000000, LENGTH = 256K
}

ASSERT(ORIGIN(FLASH) == ORIGIN(HEADER) + LENGTH(HEADER),
  "GTW360 MCUboot NCP: the vector table must follow the 512-byte image header");
ASSERT(ORIGIN(FLASH) % 256 == 0,
  "GTW360 MCUboot NCP: the vector table must be aligned for VTOR");
ASSERT(ORIGIN(FLASH) + LENGTH(FLASH) == ORIGIN(TLVS)
  && ORIGIN(TLVS) + LENGTH(TLVS) == ORIGIN(SLOT_TAIL),
  "GTW360 MCUboot NCP: the application must leave room for the TLVs");
ASSERT(ORIGIN(SLOT_TAIL) + LENGTH(SLOT_TAIL) == 0x00081000,
  "GTW360 MCUboot NCP: the primary slot must end at 0x81000");
ASSERT(ORIGIN(NCP_NV) >= 0x00081000 && ORIGIN(NCP_NV) + LENGTH(NCP_NV) == ORIGIN(KEPT),
  "GTW360 MCUboot NCP: the NV journals must lie in the secondary slot below its trailer sector");
ASSERT(ORIGIN(KEPT) + LENGTH(KEPT) == 0x00100000,
  "GTW360 MCUboot NCP: the trailer sector and the ZBOSS NVRAM occupy the top 44 KiB");
ASSERT(ORIGIN(RAM) + LENGTH(RAM) == 0x20040000,
  "GTW360 MCUboot NCP: RAM must end at the top of the 256 KiB SRAM");
ASSERT(_stack_start - __euninit >= 32K,
  "GTW360 MCUboot NCP: static storage must leave at least 32 KiB for the stack");
