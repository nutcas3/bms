/* Bootloader memory layout — the first 8 pages of flash, mirroring
 * bms_core::flash_layout::BOOTLOADER_OFFSET/SIZE exactly. The RAM line
 * matches the embassy-generated default for stm32g474re.
 */
MEMORY
{
    FLASH : ORIGIN = 0x08000000, LENGTH = 32K
    RAM   : ORIGIN = 0x20000000, LENGTH = 128K
}
