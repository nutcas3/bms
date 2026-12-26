//! LTC6802-1/-2 command words, configuration encoding, and bus timing.
//! Validated against the LTC6802-1/LTC6802-2 datasheets (see docs/).

pub const WRCFG: u8 = 0x01;

pub const RDCFG: u8 = 0x02;

pub const RDCV: u8 = 0x04;

pub const RDFLG: u8 = 0x06;

pub const RDTMP: u8 = 0x08;

pub const STCVAD: u8 = 0x10;

pub const STCVDC: u8 = 0x60;

pub const STOWAD: u8 = 0x20;

pub const STTMPAD: u8 = 0x30;

pub const CELLS_PER_BOARD: usize = 12;

pub const CELL_REGISTER_BYTES: usize = 18;

pub const TEMPS_PER_BOARD: usize = 3;

pub const TEMP_REGISTER_BYTES: usize = 5;

pub const FLAG_REGISTER_BYTES: usize = 3;

/// Worst-case cell conversion time documented for the family; production
/// firmware should poll or use a slightly longer delay.
pub const CELL_CONVERSION_TIME_US: u32 = 26_000;

pub const fn addressed_command(address: u8, command: u8) -> [u8; 2] {
    [address, command]
}

// CFG0 bit layout validated against the LTC6802 datasheet register map as
// implemented in the PowerStat Arduino library.
pub const CFG0_WDT: u8 = 0x80;

pub const CFG0_GPIO2: u8 = 0x40;

pub const CFG0_GPIO1: u8 = 0x20;

pub const CFG0_LVLPL: u8 = 0x10;

pub const CFG0_CELL10: u8 = 0x08;

/// Comparator duty-cycle field in the low three bits of CFG0.
pub const CFG0_CDC_MASK: u8 = 0x07;

/// Encodes the configuration register. GPIO1/2 configuration bits are set
/// high, which the datasheet documents as disabling the GPIO pull-downs —
/// the safe default because an active pull-down would back-feed the
/// measurement network. The comparator duty cycle is set to the fastest
/// continuous mode so the hardware UV/OV flags track reality closely.
///
/// Layout validated against datasheet Table 10: CFGR1 carries DCC1-8,
/// CFGR2 carries DCC9-12 in the low nibble with the MC1I-MC4I interrupt
/// mask bits in the high nibble (zero = interrupts enabled, the correct
/// default for a monitored pack), CFGR3 carries MC5I-MC12I, and CFGR4/5
/// are the VUV/VOV comparison bytes. Writing zero VUV/VOV would make the
/// hardware flags meaningless (OV permanently set), so both thresholds are
/// encoded from millivolt inputs.
pub fn encode_config(discharge_bits: u16, uv_mv: u16, ov_mv: u16) -> [u8; 6] {
    [
        CFG0_GPIO1 | CFG0_GPIO2 | 0x01,
        (discharge_bits & 0xff) as u8,
        ((discharge_bits >> 8) & 0x0f) as u8,
        0,
        encode_threshold_24mv(uv_mv),
        encode_threshold_24mv(ov_mv),
    ]
}

pub fn discharge_bits(mask: impl IntoIterator<Item = bool>) -> u16 {
    let mut bits = 0u16;
    for (index, enabled) in mask.into_iter().take(CELLS_PER_BOARD).enumerate() {
        if enabled {
            bits |= 1 << index;
        }
    }
    bits
}

/// Encodes a UV/OV comparison value: the datasheet specifies the comparison
/// voltage as VxV * 16 * 1.5 mV = VxV * 24 mV. Values that do not land
/// exactly on a step are rounded toward the safer direction by the caller's
/// choice of input; the conversion here rounds to nearest.
pub fn encode_threshold_24mv(mv: u16) -> u8 {
    ((mv as u32 + 12) / 24).min(255) as u8
}

/// Encodes the LTC6802-2 addressed-command first byte: datasheet network
/// layer specifies 4 bits of value 1000 followed by the 4 address bits.
pub const fn dash2_address_byte(address: u8) -> u8 {
    0x80 | (address & 0x0F)
}

/// Maximum boards supported by the chain driver. The -2 parallel bus
/// allows 16 addresses; 8 keeps chain buffers small and covers realistic
/// pack sizes for this legacy family.
pub const MAX_CHAIN: usize = 8;

/// Bytes per device in a chain read of the cell group: 18 data + 1 PEC.
pub const CELL_GROUP_PEC_BYTES: usize = CELL_REGISTER_BYTES + 1;
