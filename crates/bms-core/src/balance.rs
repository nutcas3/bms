use bms_hal::{CellBalancingMask, MeasurementFrame};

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
