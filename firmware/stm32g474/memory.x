/* Application memory layout — relocated behind the bootloader region.
 * FLASH origin and length mirror bms_core::flash_layout exactly; that
 * module is the single source of truth and any change there must be
 * reflected here. The RAM line is identical to the embassy-generated
 * default for stm32g474re.
 */
MEMORY
{
    FLASH : ORIGIN = 0x08009000, LENGTH = 468K
    RAM   : ORIGIN = 0x20000000, LENGTH = 128K
}
