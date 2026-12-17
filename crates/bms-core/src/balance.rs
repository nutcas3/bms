use bms_hal::{CellBalancingMask, MeasurementFrame, Milliseconds};

use crate::config::PackConfig;
use crate::fault::FaultSet;
use crate::state::PackState;
use crate::stats::collect;

pub fn plan_balancing(
    config: &PackConfig,
    frame: &MeasurementFrame,
    active_faults: FaultSet,
    state: PackState,
) -> CellBalancingMask {
    let mut mask = CellBalancingMask::new(config.series_count);
    if !config.balancing.enabled
        || !state.balancing_allowed_state()
        || !active_faults.is_empty()
        || !frame.measurements_valid()
    {
        return mask;
    }

    let Some(stats) = collect(frame) else {
        return mask;
    };
    if stats
        .max_temp
        .is_some_and(|temp| temp >= config.balancing.max_temp)
    {
        return mask;
    }

    let threshold = stats.min_cell + config.balancing.delta_threshold;
    let mut enabled_total = 0usize;
    let mut enabled_in_segment = [0usize; 16];
    let segment_count = config.segment_count().min(enabled_in_segment.len());

    for (index, cell) in frame.cells.iter().take(config.series_count).enumerate() {
        if enabled_total >= config.balancing.max_simultaneous_cells {
            break;
        }
        if !cell.valid || cell.open_wire || cell.voltage < config.balancing.min_cell_voltage {
            continue;
        }
        if cell.voltage <= threshold {
            continue;
        }
        if config.balancing.avoid_adjacent && index > 0 && mask.get(index - 1) {
            continue;
        }
        let segment = index.checked_div(config.cells_per_segment).unwrap_or(0);
        if segment < segment_count
            && enabled_in_segment[segment] >= config.balancing.max_per_segment
        {
            continue;
        }
        if mask.set(index, true) {
            enabled_total += 1;
            if segment < segment_count {
                enabled_in_segment[segment] += 1;
            }
        }
    }

    mask
}

/// Stateful balancing controller adding enter/exit hysteresis and refresh
/// scheduling on top of the pure [`plan_balancing`] computation.
///
/// A cell enters balancing when it exceeds the minimum cell voltage by the
/// configured delta, and only leaves once it falls below half of that delta.
/// The mask is otherwise held stable between refresh intervals so the AFE
/// discharge registers are not rewritten every measurement cycle.
pub struct BalancingController {
    mask: CellBalancingMask,
    last_refresh: Option<Milliseconds>,
}

impl Default for BalancingController {
    fn default() -> Self {
        Self::new()
    }
}

impl BalancingController {
    pub fn new() -> Self {
        Self {
            mask: CellBalancingMask::new(0),
            last_refresh: None,
        }
    }

    pub fn update(
        &mut self,
        config: &PackConfig,
        frame: &MeasurementFrame,
        active_faults: FaultSet,
        state: PackState,
        now: Milliseconds,
    ) -> CellBalancingMask {
        let inhibit = !config.balancing.enabled
            || !state.balancing_allowed_state()
            || !active_faults.is_empty()
            || !frame.measurements_valid();
        if inhibit {
            self.mask = CellBalancingMask::new(config.series_count);
            self.last_refresh = None;
            return self.mask.clone();
        }

        let elapsed = self
            .last_refresh
            .map(|last| now.raw().saturating_sub(last.raw()));
        let refresh_due = elapsed.is_none_or(|e| e >= config.balancing.refresh_ms as u64);
        if !refresh_due {
            // Hold the mask stable, but drop any cell whose measurement has
            // become invalid or open-wire in the meantime.
            for (index, cell) in frame.cells.iter().enumerate() {
                if self.mask.get(index) && (!cell.valid || cell.open_wire) {
                    self.mask.set(index, false);
                }
            }
            return self.mask.clone();
        }
        self.last_refresh = Some(now);

        let Some(stats) = collect(frame) else {
            self.mask = CellBalancingMask::new(config.series_count);
            return self.mask.clone();
        };

        // Hysteresis: cells already balancing are held until they fall below
        // half the entry delta above the minimum cell voltage.
        let stop_threshold =
            stats.min_cell + crate::config::mv_half(config.balancing.delta_threshold);
        let mut kept = self.mask.clone();
        kept.clear();
        for (index, cell) in frame.cells.iter().take(config.series_count).enumerate() {
            if self.mask.get(index)
                && cell.valid
                && !cell.open_wire
                && cell.voltage > stop_threshold
            {
                kept.set(index, true);
            }
        }

        let mut mask = plan_balancing(config, frame, active_faults, state);
        for (index, enabled) in kept.iter().enumerate() {
            if enabled && !mask.get(index) {
                mask.set(index, true);
            }
        }
        self.mask = mask;
        self.mask.clone()
    }
}
