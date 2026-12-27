use bms_hal::{DeciCelsius, MilliAmps, MilliVolts};

use crate::config::{
    BalancingConfig, Chemistry, EstimatorConfig, PackConfig, PrechargeConfig, ProtectionConfig,
    TelemetryConfig,
};

fn base(
    series_count: usize,
    cells_per_segment: usize,
    chemistry: Chemistry,
    capacity_mah: u32,
    cell_ov: i32,
    cell_uv: i32,
) -> PackConfig {
    PackConfig {
        series_count,
        parallel_count: 1,
        cells_per_segment,
        chemistry,
        protection: ProtectionConfig {
            cell_ov: MilliVolts(cell_ov),
            cell_ov_recover: MilliVolts(cell_ov - 120),
            cell_uv: MilliVolts(cell_uv),
            cell_uv_recover: MilliVolts(cell_uv + 150),
            max_charge_current: MilliAmps(50_000),
            max_discharge_current: MilliAmps(100_000),
            // End-of-charge targets sit 50-200 mV below the overvoltage
            // fault threshold per chemistry: LFP charges to 3.45 against
            // a 3.65 trip, lithium-ion/NMC to 4.15 against 4.20. Charging
            // slightly under the absolute maximum also buys cycle life.
            charge_cell_mv: MilliVolts(if chemistry == Chemistry::Lfp {
                3_450
            } else {
                4_150
            }),
            // C/20 taper against the 50 A default limit.
            charge_taper_ma: MilliAmps(2_500),
            max_temp: DeciCelsius(600),
            min_temp: DeciCelsius(-100),
            max_cell_delta: MilliVolts(300),
            fault_trip_ms: 100,
            fault_recover_ms: 1_000,
            contactor_open_delay_ms: 200,
            safe_open_current: MilliAmps(2_000),
            pack_sum_divergence_percent: 2,
        },
        balancing: BalancingConfig {
            enabled: true,
            min_cell_voltage: MilliVolts(if chemistry == Chemistry::Lfp {
                3_350
            } else {
                3_800
            }),
            delta_threshold: MilliVolts(30),
            max_simultaneous_cells: 8,
            max_per_segment: 4,
            max_temp: DeciCelsius(550),
            avoid_adjacent: true,
            refresh_ms: 1_000,
        },
        precharge: PrechargeConfig {
            timeout_ms: 1_000,
            negative_settle_ms: 20,
            minimum_rise_percent: 90,
            welded_detect_percent: 80,
            main_overlap_ms: 20,
            weld_check_ms: 500,
            feedback_timeout_ms: 50,
        },
        estimator: EstimatorConfig {
            rest_current_threshold: MilliAmps(500),
            rest_time_ms: 30_000,
            ocv_correction_percent: 10,
            capacity_mah,
            // EKF on by default: validated against the 2-RC simulator truth
            // model at 0.3-1.3% RMSE versus 20% for legacy coulomb counting
            // under realistic sensor offset. EkfParams::default_for scales
            // with the profile capacity.
            ekf: Some(crate::ekf::EkfParams::default_for(
                chemistry,
                capacity_mah,
                1,
            )),
        },
        telemetry: TelemetryConfig {
            base_can_id: 0xB000,
            charger_can_id: 0x1806E5F4,
            fast_frame_period_ms: 10,
            slow_frame_period_ms: 100,
            dtc_id: 0xB000 + 0x40,
        },
    }
}

pub fn lfp_16s_48v() -> PackConfig {
    base(16, 16, Chemistry::Lfp, 100_000, 3_650, 2_500)
}

pub fn liion_32s_ev() -> PackConfig {
    base(32, 12, Chemistry::LiIon, 100_000, 4_200, 2_800)
}

pub fn formula_hv_7x16_nmc() -> PackConfig {
    let mut config = base(112, 16, Chemistry::Nmc, 8_000, 4_200, 3_000);
    config.protection.max_charge_current = MilliAmps(20_000);
    config.protection.max_discharge_current = MilliAmps(80_000);
    config.balancing.max_simultaneous_cells = 28;
    config.balancing.max_per_segment = 4;
    config
}

pub fn synthetic_test() -> PackConfig {
    let mut config = base(4, 4, Chemistry::Custom, 10_000, 4_200, 2_800);
    config.precharge.negative_settle_ms = 1;
    config.precharge.timeout_ms = 100;
    config.precharge.main_overlap_ms = 0;
    config.precharge.weld_check_ms = 20;
    config.protection.fault_trip_ms = 10;
    config.protection.fault_recover_ms = 20;
    config.balancing.min_cell_voltage = MilliVolts(3_200);
    config
}
