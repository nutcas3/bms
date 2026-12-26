//! CRC-8 (polynomial 0x07) for CRC-enabled transactions. The first byte of a
//! read covers slave-address+data; subsequent bytes cover data only. Writes
//! cover address+register+data. Enabling CRC is itself a non-CRC write.

/// CRC-8 (polynomial 0x07, MSB-first) as used by the BQ769x0 in CRC-enabled
/// I2C mode. The CRC covers address/register/data bytes per transaction.
pub fn crc8(data: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &byte in data {
        crc ^= byte;
        for _ in 0..8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ 0x07
            } else {
                crc << 1
            };
        }
    }
    crc
}
