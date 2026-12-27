use bms_hal::{DeciCelsius, MilliAmps, MilliVolts};

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Chemistry {
    Lfp,
    Nmc,
    LiIon,
    Custom,
}

#[derive(Clone, Debug)]
pub struct ProtectionConfig {
    pub cell_ov: MilliVolts,
    pub cell_ov_recover: MilliVolts,
    pub cell_uv: MilliVolts,
    pub cell_uv_recover: MilliVolts,
    pub max_charge_current: MilliAmps,
    pub max_discharge_current: MilliAmps,
    /// Per-cell end-of-charge voltage: the charger target is this times
    /// the series count. Must sit strictly below the overvoltage fault
    /// threshold — charging regulation is control, not protection, and
    /// a target at the trip point would use the fault as the feedback
    /// mechanism (guaranteed nuisance trips at every full charge).
    pub charge_cell_mv: MilliVolts,
    /// Termination taper current: end-of-charge completes when the
    /// fullest cell has reached the target and actual charge current
    /// has fallen to this level — the standard CV-tail criterion.
    pub charge_taper_ma: MilliAmps,
    pub max_temp: DeciCelsius,
    pub min_temp: DeciCelsius,
    pub max_cell_delta: MilliVolts,
    pub fault_trip_ms: u32,
    pub fault_recover_ms: u32,
    /// Time allowed for the load/charger to react to zeroed current limits
    /// before the contactors are opened under load.
    pub contactor_open_delay_ms: u32,
    /// Current magnitude below which contactors may be opened immediately
    /// without waiting for the soft-disconnect delay.
    pub safe_open_current: MilliAmps,
    /// Maximum allowed divergence between the summed cell voltages and the
    /// independently measured pack voltage, in percent of the nominal pack
    /// voltage. The two measurement paths share no hardware, so a persistent
    /// divergence means one of them is lying — treated as invalid
    /// measurements since the core can no longer trust what it protects with.
    pub pack_sum_divergence_percent: u32,
}

#[derive(Clone, Debug)]
pub struct BalancingConfig {
    pub enabled: bool,
    pub min_cell_voltage: MilliVolts,
    pub delta_threshold: MilliVolts,
    pub max_simultaneous_cells: usize,
    pub max_per_segment: usize,
    pub max_temp: DeciCelsius,
    pub avoid_adjacent: bool,
    pub refresh_ms: u32,
}

#[derive(Clone, Debug)]
pub struct PrechargeConfig {
    pub timeout_ms: u32,
    pub negative_settle_ms: u32,
    pub minimum_rise_percent: u32,
    pub welded_detect_percent: u32,
    /// Time the precharge contactor remains closed in parallel with the main
    /// contactor before it is released.
    pub main_overlap_ms: u32,
    /// Time after opening before the post-open welded-contactor voltage check
    /// is evaluated, allowing the DC link to decay.
    pub weld_check_ms: u32,
    /// Minimum command age before contactor auxiliary feedback is compared,
    /// covering the physical actuation time of the contactors.
    pub feedback_timeout_ms: u32,
}

#[derive(Clone, Debug)]
pub struct EstimatorConfig {
    pub rest_current_threshold: MilliAmps,
    pub rest_time_ms: u32,
    pub ocv_correction_percent: u32,
    pub capacity_mah: u32,
    /// When present, SoC estimation runs the 2-RC extended Kalman filter:
    /// continuous voltage-feedback correction during operation instead of
    /// rest-only OCV correction. None preserves the legacy coulomb-count
    /// plus rest-correction behavior exactly.
    pub ekf: Option<crate::ekf::EkfParams>,
}

#[derive(Clone, Debug)]
pub struct TelemetryConfig {
    pub base_can_id: u32,
    pub charger_can_id: u32,
    pub fast_frame_period_ms: u32,
    pub slow_frame_period_ms: u32,
    /// CAN identifier for diagnostic trouble code broadcasts.
    pub dtc_id: u32,
}

#[derive(Clone, Debug)]
pub struct PackConfig {
    pub series_count: usize,
    pub parallel_count: usize,
    pub cells_per_segment: usize,
    pub chemistry: Chemistry,
    pub protection: ProtectionConfig,
    pub balancing: BalancingConfig,
    pub precharge: PrechargeConfig,
    pub estimator: EstimatorConfig,
    pub telemetry: TelemetryConfig,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ConfigError {
    NoCells,
    TooManyCells,
    NoParallelCells,
    InvalidSegmentLayout,
    InvalidVoltageLimits,
    InvalidCurrentLimits,
    InvalidTemperatureLimits,
    InvalidCapacity,
    InvalidPrecharge,
    InvalidBalancing,
}

impl PackConfig {
    pub fn segment_count(&self) -> usize {
        if self.cells_per_segment == 0 {
            0
        } else {
            self.series_count.div_ceil(self.cells_per_segment)
        }
    }

    pub fn validate(&self) -> Result<(), ConfigError> {
        if self.series_count == 0 {
            return Err(ConfigError::NoCells);
        }
        if self.series_count > bms_hal::MAX_CELLS {
            return Err(ConfigError::TooManyCells);
        }
        if self.parallel_count == 0 {
            return Err(ConfigError::NoParallelCells);
        }
        if self.cells_per_segment == 0 || self.cells_per_segment > self.series_count {
            return Err(ConfigError::InvalidSegmentLayout);
        }
        if self.protection.cell_uv >= self.protection.cell_ov
            || self.protection.cell_uv_recover <= self.protection.cell_uv
            || self.protection.cell_ov_recover >= self.protection.cell_ov
        {
            return Err(ConfigError::InvalidVoltageLimits);
        }
        if self.protection.charge_cell_mv >= self.protection.cell_ov {
            return Err(ConfigError::InvalidVoltageLimits);
        }
        if self.protection.max_charge_current <= MilliAmps::ZERO
            || self.protection.max_discharge_current <= MilliAmps::ZERO
        {
            return Err(ConfigError::InvalidCurrentLimits);
        }
        if self.protection.min_temp >= self.protection.max_temp {
            return Err(ConfigError::InvalidTemperatureLimits);
        }
        if self.estimator.capacity_mah == 0 {
            return Err(ConfigError::InvalidCapacity);
        }
        if self.precharge.timeout_ms == 0
            || self.precharge.minimum_rise_percent == 0
            || self.precharge.minimum_rise_percent > 100
            || self.precharge.welded_detect_percent > 100
        {
            return Err(ConfigError::InvalidPrecharge);
        }
        if self.balancing.enabled
            && (self.balancing.max_simultaneous_cells == 0
                || self.balancing.max_per_segment == 0
                || self.balancing.delta_threshold <= MilliVolts::ZERO)
        {
            return Err(ConfigError::InvalidBalancing);
        }
        Ok(())
    }
}

/// Halves a millivolt quantity, used for balancing hysteresis exit thresholds.
pub const fn mv_half(value: MilliVolts) -> MilliVolts {
    MilliVolts(value.raw() / 2)
}
