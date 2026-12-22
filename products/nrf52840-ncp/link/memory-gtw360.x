/* ZRHP NCP memory map for the Geniatech GTW360's nRF52840: 1 MiB flash in
 * 4 KiB pages, 256 KiB SRAM. No resident bootloader (SWD programming after a
 * mass erase, which removes an earlier MCUboot): the DK's map.
 *
 *   0x00000..0xD8000   application (864 KiB)
 *   0xD8000..0xDC000   identity/settings journal   2 x 8 KiB
 *   0xDC000..0xE0000   APS tables journal          2 x 8 KiB
 *   0xE0000..0xE4000   Green Power journal         2 x 8 KiB
 *   0xE4000..0xE8000   child-table journal         2 x 8 KiB
 *   0xE8000..0xF8000   Trust Center stream journal 2 x 32 KiB
 *   0xF8000..0x100000  security journal            2 x 16 KiB
 *
 * Keep in sync with src/layout.rs (asserted there and by
 * examples/nrf52840-ncp/tools/verify-layout.py).
 */
MEMORY
{
    FLASH  : ORIGIN = 0x00000000, LENGTH = 864K
    NCP_NV : ORIGIN = 0x000D8000, LENGTH = 160K
    RAM    : ORIGIN = 0x20000000, LENGTH = 256K
}

ASSERT(ORIGIN(FLASH) + LENGTH(FLASH) == ORIGIN(NCP_NV),
  "GTW360 NCP: the application must end at the NV journals");
ASSERT(ORIGIN(NCP_NV) + LENGTH(NCP_NV) == 0x00100000,
  "GTW360 NCP: the NV journals must end at the top of the 1 MiB flash");
ASSERT(ORIGIN(RAM) + LENGTH(RAM) == 0x20040000,
  "GTW360 NCP: RAM must end at the top of the 256 KiB SRAM");
ASSERT(_stack_start - __euninit >= 32K,
  "GTW360 NCP: static storage must leave at least 32 KiB for the stack");
