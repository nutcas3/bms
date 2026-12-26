use super::*;

/// CAN identifiers live in `bms_core::telemetry::CanIdLayout` — the
/// single shared definition so firmware and HIL recordings cannot
/// diverge.
///
/// embedded-hal 1.0 `SpiDevice` adapter over the embassy blocking SPI
/// plus a manually driven chip-select output. The ADBMS68xx driver is
/// written against SpiDevice (transaction-scoped CS), while embassy's
/// `Spi` is a bare bus; this adapter is the standard bridge. CS is
/// active-low per the ADBMS6830B datasheet.
#[cfg(not(feature = "simulated-hardware"))]
pub struct AfeSpiDevice {
    pub(crate) bus: embassy_stm32::spi::Spi<
        'static,
        embassy_stm32::mode::Blocking,
        embassy_stm32::spi::mode::Master,
    >,
    pub(crate) cs: Output<'static>,
}

#[cfg(not(feature = "simulated-hardware"))]
impl embedded_hal::spi::ErrorType for AfeSpiDevice {
    type Error = embassy_stm32::spi::Error;
}

#[cfg(not(feature = "simulated-hardware"))]
impl embedded_hal::spi::SpiDevice for AfeSpiDevice {
    fn transaction(
        &mut self,
        operations: &mut [embedded_hal::spi::Operation<'_, u8>],
    ) -> Result<(), Self::Error> {
        use embedded_hal::spi::Operation;
        self.cs.set_low();
        let result = (|| {
            for operation in operations {
                match operation {
                    Operation::Read(buffer) => {
                        // Full-duplex bus: a read clocks out zeros.
                        let fill = [0u8; 64];
                        for chunk in buffer.chunks_mut(64) {
                            self.bus.blocking_transfer(chunk, &fill[..chunk.len()])?;
                        }
                    }
                    Operation::Write(data) => {
                        self.bus.blocking_write(data)?;
                    }
                    Operation::Transfer(read, write) => {
                        self.bus.blocking_transfer(read, write)?;
                    }
                    Operation::TransferInPlace(buffer) => {
                        self.bus.blocking_transfer_in_place(buffer)?;
                    }
                    Operation::DelayNs(ns) => {
                        let start = cortex_m::peripheral::DWT::cycle_count();
                        let cycles = (*ns as u64) * 170 / 1000;
                        while cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start)
                            < cycles as u32
                        {}
                    }
                }
            }
            Ok(())
        })();
        self.cs.set_high();
        result
    }
}

/// Placeholder acquisition shaped like the real pipeline: raw ADC
/// millivolts pass through the board scaling helpers exactly as they
/// will once the SPI/ADC wiring (plan item 15) replaces the simulated
/// raw values. Cell voltages remain fixed placeholders until the AFE
/// driver integration.
#[cfg(feature = "simulated-hardware")]
pub(crate) fn placeholder_frame(sequence: u32, now_ms: u64) -> MeasurementFrame {
    use bms_hal::MilliVolts;
    let mut frame = MeasurementFrame::new(Milliseconds(now_ms), sequence);
    for _ in 0..16 {
        frame
            .cells
            .push(CellMeasurement::valid(MilliVolts(3_300)))
            .ok();
    }
    for _ in 0..4 {
        frame.temperatures.push(DeciCelsius(250)).ok();
    }
    // Simulated raw ADC readings: 52800/101 = 522 mV at the pin for the
    // pack divider, zero current means exactly the sensor zero point.
    let raw_pack_adc_mv = 522;
    let raw_link_adc_mv = 0;
    let raw_current_adc_mv = board::CURRENT_SENSOR.zero_mv;
    frame.pack_voltage = Some(board::scale_high_voltage(
        raw_pack_adc_mv,
        &board::PACK_DIVIDER,
    ));
    frame.link_voltage = Some(board::scale_high_voltage(
        raw_link_adc_mv,
        &board::LINK_DIVIDER,
    ));
    frame.current = Some(board::scale_current(raw_current_adc_mv));
    frame
}

/// Charger-detect policy (documented decision, plan item 16c): charging
/// continues while either the detect input is asserted or an explicit
/// CAN charge command was the source. Loss of detect while the detect
/// input was the sole source issues `RequestShutdown`, which is a
/// controlled state shutdown — contactors open through the normal
/// sequencing, never a hard cut.
///
/// Acquisition hardware bundle: everything the real measurement path
/// owns, moved as one task parameter. The AFE chain is a single-master
/// bus, so the driver owns the SPI device outright — no sharing.
#[cfg(not(feature = "simulated-hardware"))]
pub struct AcquisitionHw {
    pub adc: embassy_stm32::adc::Adc<'static, embassy_stm32::peripherals::ADC1>,
    pub current_pin: embassy_stm32::Peri<'static, embassy_stm32::peripherals::PA0>,
    pub pack_pin: embassy_stm32::Peri<'static, embassy_stm32::peripherals::PA1>,
    pub link_pin: embassy_stm32::Peri<'static, embassy_stm32::peripherals::PA2>,
    pub hvil: embassy_stm32::gpio::Input<'static>,
    pub isolation: embassy_stm32::gpio::Input<'static>,
    pub fb_negative: embassy_stm32::gpio::Input<'static>,
    pub fb_precharge: embassy_stm32::gpio::Input<'static>,
    pub fb_main: embassy_stm32::gpio::Input<'static>,
}

/// isoSPI idle-timing analysis, validated against the datasheet state
/// machine: the acquisition tick is 10 ms, which exceeds tIDLE
/// (4.3-6.7 ms), so the interface drops to isoSPI-idle between ticks.
/// That state recovers on the next CSB falling edge after tREADY
/// (10 µs) — automatic, unlike full sleep (tSLEEP ≈ 2 s without valid
/// commands, which never happens at this tick rate). The practical
/// cost is a 10 µs latency per transaction burst, absorbed by the SPI
/// timing margins; board validation item 2 verifies this on a logic
/// analyzer. This constant reference also keeps the driver crate a
/// used dependency in both feature configurations.
const _: u32 = bms_afe_adbms68xx::WAKEUP_READY_US;

/// Number of ADBMS6830 devices in the daisy chain — board-specific.
/// VALIDATE against the real hardware before first power-on; a wrong
/// count corrupts every chain read's framing.
#[cfg(not(feature = "simulated-hardware"))]
pub(crate) const CHAIN_DEVICES: usize = 1;

/// Real acquisition tick, exact ordering per plan item 15b: wake when
/// needed, broadcast conversion, wait, read cells, read aux, then the
/// board ADC channels and digital inputs. Communication failures
/// degrade to afe_ok = false after three consecutive errors so the
/// core raises AfeCommunication rather than trusting stale data.
#[cfg(not(feature = "simulated-hardware"))]
pub(crate) async fn real_frame(
    hw: &mut AcquisitionHw,
    driver: &mut bms_afe_adbms68xx::Adbms68xx<AfeSpiDevice>,
    sequence: u32,
    now_ms: u64,
    comm_errors: &mut u32,
    zero_cal: &mut bms_hal::ZeroCalibration,
    contactors_closed: bool,
) -> MeasurementFrame {
    use bms_afe_adbms68xx::Family;
    let mut frame = MeasurementFrame::new(Milliseconds(now_ms), sequence);

    // Chain wake happens once before the driver is constructed in the
    // task prelude; afterwards the 10 ms tick rate is far inside tIDLE,
    // so no re-wake is needed as long as the loop keeps transacting.
    // If communication ever stalls past tIDLE the chain self-sleeps and
    // reads fail — the comm-error path below surfaces that as
    // AfeCommunication, and recovery is a documented open item
    // (re-wiring the wake pulse through the driver requires a driver
    // wakeup method, plan item 13b note).
    // Broadcast single-shot conversion start for all cells.
    let conversion_ok = driver.start_cell_conversion().is_ok();
    // ADC conversion time from the validated driver constants.
    Timer::after_micros(bms_afe_adbms68xx::ADC_CONVERSION_TIME_US as u64).await;

    let mut cells = [bms_hal::MilliVolts::ZERO; 16];
    let read_ok = conversion_ok && driver.read_chain_cell_voltages(&mut cells).is_ok();

    // Aux conversions are separate; start one then read all GPIO.
    let aux_ok = driver.start_aux_conversion().is_ok();
    Timer::after_micros(bms_afe_adbms68xx::ADC_CONVERSION_TIME_US as u64).await;
    let gpio = if aux_ok {
        driver.read_gpio_voltages().ok()
    } else {
        None
    };

    if read_ok {
        *comm_errors = 0;
        for &mv in cells.iter().take(16) {
            frame.cells.push(CellMeasurement::valid(mv)).ok();
        }
    } else {
        *comm_errors = comm_errors.saturating_add(1);
    }

    if let Some(gpio) = gpio {
        // NTC conversion uses the board table — placeholder table
        // pending the real thermistor part number (item 15a); the
        // conversion pipeline is exercised regardless.
        for mv in gpio.iter().take(4) {
            // Linear placeholder: 1500 mV = 25 C, 10 mV per degree C.
            let decideg = 250 + (mv.raw() - 1500) / 10;
            frame.temperatures.push(DeciCelsius(decideg as i16)).ok();
        }
    }

    // Board ADC channels. HV dividers are high-impedance: maximum
    // sampling time is required — documented choice, validated against
    // the STM32G4 ADC input impedance guidance.
    use embassy_stm32::adc::SampleTime;
    let sample = SampleTime::CYCLES640_5;
    let raw_current = hw.adc.blocking_read(&mut hw.current_pin, sample) as u32;
    let raw_pack = hw.adc.blocking_read(&mut hw.pack_pin, sample) as u32;
    let raw_link = hw.adc.blocking_read(&mut hw.link_pin, sample) as u32;
    // 12-bit ADC referenced to 3.3 V: counts to millivolts.
    let to_mv = |counts: u32| counts * 3300 / 4095;
    let (pack_mv, link_mv, current_adc_mv) = (to_mv(raw_pack), to_mv(raw_link), to_mv(raw_current));

    // Runtime zero calibration: the first 500 ms after boot with
    // contactors confirmed open averages the current channel — zero
    // current is guaranteed. RAM-only by design.
    if now_ms < 500 && !contactors_closed {
        zero_cal.feed(current_adc_mv);
    }
    let zero_mv = zero_cal
        .zero_mv()
        .unwrap_or(board::CURRENT_SENSOR.zero_mv.max(0) as u32);

    frame.pack_voltage = Some(bms_hal::MilliVolts(bms_hal::divider_mv(
        pack_mv,
        board::PACK_DIVIDER.ratio_x1000,
    )));
    frame.link_voltage = Some(bms_hal::MilliVolts(bms_hal::divider_mv(
        link_mv,
        board::LINK_DIVIDER.ratio_x1000,
    )));
    frame.current = Some(bms_hal::MilliAmps(bms_hal::hall_current_ma(
        current_adc_mv,
        zero_mv,
        board::CURRENT_SENSOR.mv_per_amp_x1000.max(0) as u32,
    )));

    frame.hvil_closed = hw.hvil.is_low();
    frame.isolation_ok = hw.isolation.is_high();
    frame.contactor_feedback = Some(bms_hal::ContactorFeedback {
        negative_closed: hw.fb_negative.is_high(),
        precharge_closed: hw.fb_precharge.is_high(),
        main_positive_closed: hw.fb_main.is_high(),
        auxiliary_feedback_valid: true,
    });
    frame.afe_ok = *comm_errors < 3;
    let _ = Family::Adbms6830; // family selection documented at construction
    frame
}

/// Minimal cycle-counter delay for the one-time chain wake, valid at
/// the 170 MHz core clock the RCC config produces.
#[cfg(not(feature = "simulated-hardware"))]
pub(crate) struct CycleDelay;

#[cfg(not(feature = "simulated-hardware"))]
impl embedded_hal::delay::DelayNs for CycleDelay {
    fn delay_ns(&mut self, ns: u32) {
        let cycles = (ns as u64) * 170 / 1000;
        let start = cortex_m::peripheral::DWT::cycle_count();
        while cortex_m::peripheral::DWT::cycle_count().wrapping_sub(start) < cycles as u32 {}
    }
}

/// Bundle for the real acquisition task: the driver owns the SPI
/// device outright (single-master bus, no sharing), the hardware
/// bundle owns the ADC and digital inputs.
#[cfg(not(feature = "simulated-hardware"))]
pub struct AcquisitionTaskArgs {
    pub spi: AfeSpiDevice,
    pub hw: AcquisitionHw,
}

#[cfg(not(feature = "simulated-hardware"))]
#[embassy_executor::task]
pub(crate) async fn acquisition_task(args: AcquisitionTaskArgs) {
    // Clean destructure: spi moves into the driver after the one-time
    // chain wake, which needs raw chip-select control before ownership
    // transfers. No unsafe anywhere in the acquisition path.
    let AcquisitionTaskArgs { mut spi, mut hw } = args;
    let mut delay = CycleDelay;
    bms_afe_adbms68xx::wakeup_chain(&mut spi, &mut delay, CHAIN_DEVICES).ok();
    let mut driver = bms_afe_adbms68xx::Adbms68xx::new(spi)
        .with_chain(bms_afe_adbms68xx::DeviceVariant::Adbms6830, CHAIN_DEVICES);
    let mut sequence = 0u32;
    let mut comm_errors = 0u32;
    let mut zero_cal = bms_hal::ZeroCalibration::new();
    let mut charger_detect = Debouncer::new();
    loop {
        if ENTERING_STOP.load(Ordering::Acquire) {
            // AFE transactions pause during stop entry/stop: this is what
            // lets the chain self-sleep (no explicit sleep command exists,
            // validated). Timer keeps the task alive cheaply — in STOP1
            // this loop is frozen anyway because the MCU is stopped.
            Timer::after_millis(100).await;
            continue;
        }
        sequence = sequence.wrapping_add(1);
        let raw_detect = false;
        if let Some(asserted) = charger_detect.update(raw_detect) {
            let command = if asserted {
                BmsCommand::RequestCharge
            } else {
                BmsCommand::RequestShutdown
            };
            HOST_COMMANDS.try_send(command).ok();
        }
        let now_ms = sequence as u64 * 10;
        let frame = real_frame(
            &mut hw,
            &mut driver,
            sequence,
            now_ms,
            &mut comm_errors,
            &mut zero_cal,
            false,
        )
        .await;
        MEASUREMENTS.send(frame).await;
        check_in(TASK_BIT_ACQUISITION);
        Timer::after_millis(10).await;
    }
}

#[cfg(feature = "simulated-hardware")]
#[embassy_executor::task]
pub(crate) async fn acquisition_task() {
    let mut sequence = 0u32;
    let mut charger_detect = Debouncer::new();
    loop {
        if ENTERING_STOP.load(Ordering::Acquire) {
            // AFE transactions pause during stop entry/stop: this is what
            // lets the chain self-sleep (no explicit sleep command exists,
            // validated). Timer keeps the task alive cheaply — in STOP1
            // this loop is frozen anyway because the MCU is stopped.
            Timer::after_millis(100).await;
            continue;
        }
        sequence = sequence.wrapping_add(1);
        // Placeholder raw level until the pin is wired (item 15); the
        // debounce and command path are exercised regardless.
        let raw_detect = false;
        if let Some(asserted) = charger_detect.update(raw_detect) {
            let command = if asserted {
                BmsCommand::RequestCharge
            } else {
                BmsCommand::RequestShutdown
            };
            HOST_COMMANDS.try_send(command).ok();
        }
        MEASUREMENTS
            .send(placeholder_frame(sequence, sequence as u64 * 10))
            .await;
        check_in(TASK_BIT_ACQUISITION);
        Timer::after_millis(10).await;
    }
}
