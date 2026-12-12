use bms_hal::{DeciCelsius, MeasurementFrame, MilliVolts};

#[derive(Copy, Clone, Debug, Default)]
pub struct PackStats {
    pub min_cell: MilliVolts,
    pub max_cell: MilliVolts,
    pub delta_cell: MilliVolts,
    pub sum_cell_voltage: MilliVolts,
    pub min_cell_index: usize,
    pub max_cell_index: usize,
    pub min_temp: Option<DeciCelsius>,
    pub max_temp: Option<DeciCelsius>,
}

pub fn collect(frame: &MeasurementFrame) -> Option<PackStats> {
    let mut stats = PackStats {
        min_cell: MilliVolts(i32::MAX),
        max_cell: MilliVolts(i32::MIN),
        ..PackStats::default()
    };
    let mut count = 0usize;

    for (index, cell) in frame.cells.iter().enumerate() {
        if !cell.valid || cell.open_wire {
            continue;
        }
        count += 1;
        stats.sum_cell_voltage = stats.sum_cell_voltage + cell.voltage;
        if cell.voltage < stats.min_cell {
            stats.min_cell = cell.voltage;
            stats.min_cell_index = index;
        }
        if cell.voltage > stats.max_cell {
            stats.max_cell = cell.voltage;
            stats.max_cell_index = index;
        }
    }

    if count == 0 {
        return None;
    }

    stats.delta_cell = stats.max_cell - stats.min_cell;
    stats.min_temp = frame.temperatures.iter().copied().min();
    stats.max_temp = frame.temperatures.iter().copied().max();
    Some(stats)
}
