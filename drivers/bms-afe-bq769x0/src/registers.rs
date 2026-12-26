//! BQ769x0 register addresses and bitfield constants. Validated against the
//! bq76920/76930/76940 datasheet register map.

pub const SYS_STAT: u8 = 0x00;

pub const CELLBAL1: u8 = 0x01;

pub const CELLBAL2: u8 = 0x02;

pub const CELLBAL3: u8 = 0x03;

pub const SYS_CTRL1: u8 = 0x04;

pub const SYS_CTRL2: u8 = 0x05;

pub const PROTECT1: u8 = 0x06;

pub const PROTECT2: u8 = 0x07;

pub const PROTECT3: u8 = 0x08;

pub const OV_TRIP: u8 = 0x09;

pub const UV_TRIP: u8 = 0x0a;

pub const CC_CFG: u8 = 0x0b;

pub const VC1_HI: u8 = 0x0c;

pub const BAT_HI: u8 = 0x2a;

pub const TS1_HI: u8 = 0x2c;

pub const TS2_HI: u8 = 0x2e;

pub const TS3_HI: u8 = 0x30;

pub const CC_HI: u8 = 0x32;

pub const ADCGAIN1: u8 = 0x50;

pub const ADCOFFSET: u8 = 0x51;

pub const ADCGAIN2: u8 = 0x59;

// SYS_STAT bits.
pub const STAT_CC_READY: u8 = 0x80;

pub const STAT_DEVICE_XREADY: u8 = 0x20;

pub const STAT_OVRD_ALERT: u8 = 0x10;

pub const STAT_UV: u8 = 0x08;

pub const STAT_OV: u8 = 0x04;

pub const STAT_SCD: u8 = 0x02;

pub const STAT_OCD: u8 = 0x01;

// SYS_CTRL2 bits.
pub const CTRL2_DELAY_DIS: u8 = 0x80;

pub const CTRL2_CC_EN: u8 = 0x40;

pub const CTRL2_CC_ONESHOT: u8 = 0x20;

pub const CTRL2_DSG_ON: u8 = 0x02;

pub const CTRL2_CHG_ON: u8 = 0x01;

pub const MAX_DEVICE_CELLS: usize = 15;
