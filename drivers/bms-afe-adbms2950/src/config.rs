//! CFGA/CFGB configuration register encoders, validated against datasheet
//! Tables 69-72 (docs/adbms2950b.pdf). Bits documented as `0` in the
//! register map must be written as zero — the encoders enforce this by
//! construction.

/// Reference potential selection for V1/V2 measurements (VS1/VS2 are
/// 2-bit fields; V3-V10 only support the first two options).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum VReference {
    /// Measure against signal ground (default).
    #[default]
    SignalGround,
    /// Measure against the 1.25 V reference — ratiometric mode for
    /// NTC-style resistor dividers biased from VREF1P25.
    Vref1p25,
    /// V1/V2 only: differential measurement against V3.
    V3,
    /// V1/V2 only: differential measurement against V4.
    V4,
}

/// Accumulation count for the IxACC/VBxACC averaging registers:
/// ACCN = 4 x (acci + 1) per datasheet Table 70.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum Accumulation {
    #[default]
    N4,
    N8,
    N12,
    N16,
    N20,
    N24,
    N28,
    N32,
}

impl Accumulation {
    /// The ACCI field encoding.
    pub const fn acci(self) -> u8 {
        self as u8
    }

    /// The actual sample count.
    pub const fn count(self) -> u8 {
        4 * (self as u8 + 1)
    }
}

/// Soak time before VxADC conversions, allowing external RC filters to
/// settle (datasheet Table 70, SOAK field).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum SoakTime {
    #[default]
    Disabled,
    Us100,
    Us500,
    Ms1,
    Ms2,
    Ms5,
    Ms10,
    Ms150,
}

/// Overcurrent deglitch filter per datasheet Table 72 (OCDGT field).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum OcDeglitch {
    /// No deglitching: events progress directly, minimum latency.
    #[default]
    None,
    /// Two out of three subsequent samples above threshold.
    TwoOfThree,
    /// Four out of eight subsequent samples above threshold.
    FourOfEight,
    /// Seven out of eight subsequent samples above threshold.
    SevenOfEight,
}

/// OCA/OCB output mode per datasheet Table 72 (OCMODE field).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum OcOutputMode {
    /// Outputs disabled, high impedance.
    #[default]
    Disabled,
    Pwm1,
    Pwm2,
    Static,
}

/// CFGA configuration, Table 69 byte layout:
/// - byte0: OCEN, VS5-VS3, VS2[1:0], VS1[1:0]
/// - byte1: injection diagnostics (kept zero — production config)
/// - byte2: SOAK[2:0], VS10-VS6
/// - byte3: 0, GPO6C[1:0], GPO5C-GPO1C
/// - byte4: SPI3W, GPIO1FE, GPO6OD-GPO1OD
/// - byte5: VB2MUX, VB1MUX, SNAPST, REFUP, COMMBK, ACCI[2:0]
///   (SNAPST/REFUP/COMMBK are read-only/status — written as zero)
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct ConfigA {
    /// Enable the three overcurrent ADCs. Any 0-to-1 transition latches
    /// the OC configuration until the next transition, so configure CFGB
    /// before enabling.
    pub ocen: bool,
    /// Per-channel reference selection for V1/V2 (2-bit fields).
    pub vs1: VReference,
    pub vs2: VReference,
    /// Per-channel reference selection for V3-V10 (false = SGND,
    /// true = VREF1P25 ratiometric).
    pub vs_ratiometric: [bool; 8],
    /// VxADC soak time.
    pub soak: SoakTime,
    /// Accumulation count for the averaging registers.
    pub acci: Accumulation,
    /// VB1ADC input multiplexer: false = VBAT1 vs SGND, true = VBAT1 vs
    /// VBAT2 (differential). Takes effect with the next ADI1 command.
    pub vb1mux_differential: bool,
    /// VB2ADC input multiplexer: false = VBAT2 vs SGND, true = VBAT2 vs
    /// VBAT1 (double polarity inversion with the negative LSB).
    pub vb2mux_differential: bool,
    /// GPO output control, bit n = GPOn+1 pulls down when false / driver
    /// disabled when true. GPO6 uses a 2-bit field not modeled here.
    pub gpo_disabled: u8,
    /// GPO open-drain enables, bit n = GPOn+1.
    pub gpo_open_drain: u8,
    /// Route the fault output onto GPIO1.
    pub gpio1_fault_enable: bool,
    /// Three-wire SPI mode (no MISO) — almost certainly false in practice.
    pub spi_3wire: bool,
}

impl ConfigA {
    /// Encodes the 6-byte CFGA payload. Read-only/status bits (byte5
    /// SNAPST/REFUP/COMMBK, byte1 injection fields) are written zero per
    /// the register-map note.
    pub fn encode(&self) -> [u8; 6] {
        let mut out = [0u8; 6];
        // byte0: OCEN | VS5 VS4 VS3 | VS2[1:0] | VS1[1:0]
        let vs1 = match self.vs1 {
            VReference::SignalGround => 0,
            VReference::Vref1p25 => 1,
            VReference::V3 => 2,
            VReference::V4 => 3,
        };
        let vs2 = match self.vs2 {
            VReference::SignalGround => 0,
            VReference::Vref1p25 => 1,
            VReference::V3 => 2,
            VReference::V4 => 3,
        };
        out[0] = (self.ocen as u8) << 7
            | (self.vs_ratiometric[2] as u8) << 6 // VS5
            | (self.vs_ratiometric[1] as u8) << 5 // VS4
            | (self.vs_ratiometric[0] as u8) << 4 // VS3
            | vs2 << 2
            | vs1;
        // byte1: injection diagnostics — zero in production
        // byte2: SOAK[2:0] | VS10 VS9 VS8 VS7 VS6
        out[2] = (self.soak as u8) << 5
            | (self.vs_ratiometric[7] as u8) << 4 // VS10
            | (self.vs_ratiometric[6] as u8) << 3 // VS9
            | (self.vs_ratiometric[5] as u8) << 2 // VS8
            | (self.vs_ratiometric[4] as u8) << 1 // VS7
            | (self.vs_ratiometric[3] as u8); // VS6
        // byte3: 0 | GPO6C[1:0] | GPO5C..GPO1C — GPO6C written zero
        out[3] = self.gpo_disabled & 0x1F;
        // byte4: SPI3W | GPIO1FE | GPO6OD..GPO1OD
        out[4] = (self.spi_3wire as u8) << 7
            | (self.gpio1_fault_enable as u8) << 6
            | (self.gpo_open_drain & 0x3F);
        // byte5: VB2MUX | VB1MUX | 0 0 0 | ACCI[2:0]
        out[5] = (self.vb2mux_differential as u8) << 7
            | (self.vb1mux_differential as u8) << 6
            | self.acci.acci();
        out
    }
}

/// CFGB configuration, Table 71 byte layout:
/// - byte0-2: 0, OCxTH[6:0]
/// - byte3: 0 0 0 0 OCDP 0 OCDGT[1:0]
/// - byte4: OCBX OCAX OCMODE[1:0] OC3GC OC2GC OC1GC OCOD
/// - byte5: GPIO4C-GPIO1C GPIO2EOC DIAGSEL[2:0]
///
/// The overcurrent comparators are a hardware protection layer independent
/// of the MCU loop: the OCxADCs compare at 16 kHz and assert the OCA/OCB
/// pins even if the processor is wedged.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct ConfigB {
    /// Per-channel 7-bit thresholds. Asserted when |OCxR| >= threshold;
    /// zero asserts irrespective of the measured value, and any value
    /// with bit6 set deasserts the output — the encoder clamps to 1-63
    /// for active thresholds; use `None` to disable the channel.
    pub oc_threshold: [Option<u8>; 3],
    /// Per-channel gain: false = 5 mV/LSB (±300 mV range), true =
    /// 2.5 mV/LSB (±140 mV range).
    pub oc_gain2x: [bool; 3],
    /// Shared deglitch filter.
    pub deglitch: OcDeglitch,
    /// OCA/OCB output mode.
    pub output_mode: OcOutputMode,
    /// Polarity inversion per output.
    pub invert_a: bool,
    pub invert_b: bool,
    /// Open-drain outputs (external pull-up required) vs push-pull.
    pub open_drain: bool,
    /// Reduced safety interval (3 instead of 10 conversion cycles) from
    /// OCEN rising edge to output driver activation.
    pub fast_output_enable: bool,
    /// GPIO output control, bit n = GPIOn+1: false = pull down to GND,
    /// true = driver disabled.
    pub gpio_disabled: u8,
    /// Route end-of-conversion signaling onto GPIO2.
    pub gpio2_eoc: bool,
    /// Diagnostic select for ADI1/ADI2 diagnostic commands. Zero in
    /// production (no current injection, regular inputs).
    pub diagsel: u8,
}

impl ConfigB {
    /// Encodes the 6-byte CFGB payload.
    pub fn encode(&self) -> [u8; 6] {
        let mut out = [0u8; 6];
        for (ch, threshold) in self.oc_threshold.iter().enumerate() {
            out[ch] = match threshold {
                // bit6 clear values 1-63 are active thresholds; clamp.
                Some(t) => (*t).clamp(1, 63),
                // 1xxxxxx deasserts the output per Table 72.
                None => 0x40,
            };
        }
        out[3] = (self.fast_output_enable as u8) << 3 | (self.deglitch as u8);
        out[4] = (self.invert_b as u8) << 7
            | (self.invert_a as u8) << 6
            | ((self.output_mode as u8) << 4)
            | (self.oc_gain2x[2] as u8) << 3
            | (self.oc_gain2x[1] as u8) << 2
            | (self.oc_gain2x[0] as u8) << 1
            | (self.open_drain as u8);
        out[5] = ((self.gpio_disabled & 0x0F) << 4)
            | (self.gpio2_eoc as u8) << 3
            | (self.diagsel & 0x07);
        out
    }

    /// LSB values in microvolts for all three channels, for `decode_rdoc`'s
    /// per-channel scaling.
    pub fn oc_lsb_uv(&self) -> [i32; 3] {
        [
            if self.oc_gain2x[0] { 2_500 } else { 5_000 },
            if self.oc_gain2x[1] { 2_500 } else { 5_000 },
            if self.oc_gain2x[2] { 2_500 } else { 5_000 },
        ]
    }

    /// Computes the threshold encoding for a shunt-voltage trip point in
    /// microvolts: the comparator asserts when |OCxR| >= threshold, so
    /// threshold = trip_uv / lsb_uv, clamped to the 1-63 active range.
    pub fn threshold_for_uv(trip_uv: u32, gain2x: bool) -> Option<u8> {
        let lsb = if gain2x { 2_500 } else { 5_000 };
        let counts = trip_uv / lsb;
        if counts == 0 || counts > 63 {
            return None;
        }
        Some(counts as u8)
    }
}
