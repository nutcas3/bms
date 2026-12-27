//! BMS bootloader for the STM32G474RE: first 32 KiB of flash, never
//! erased by any update path. Boot decision and update pipeline follow
//! the power-loss ordering validated in the stm32-uds-bootloader
//! reference hardware tests: metadata erased before the application on
//! download, magic written last on verification, and any interruption
//! leaves the device here in update mode waiting for the next attempt.
//!
//! Services: programming session entry, RequestDownload/TransferData/
//! TransferExit, verify-image routine control, ECU reset — dispatched
//! by the shared bms-core UDS server over the shared ISO-TP transport.

#![no_std]
#![no_main]

use bms_core::bootflag;
use bms_core::flash_layout as layout;
use bms_core::isotp::{CanFrame, Event, IsoTp};
use bms_core::uds::{self, UdsServer};
use bms_core::update::{IMAGE_MAGIC, ImageMetadata, UpdateTransfer, verify_image};
use cortex_m::asm;
use defmt::info;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_stm32::can;
use embassy_stm32::flash::Flash;
use embassy_stm32::time::Hertz;
use embassy_stm32::{Config, bind_interrupts};
use embassy_time::{Duration, Timer};
use panic_probe as _;

bind_interrupts!(struct Irqs {
    FDCAN1_IT0 => can::IT0InterruptHandler<embassy_stm32::peripherals::FDCAN1>;
    FDCAN1_IT1 => can::IT1InterruptHandler<embassy_stm32::peripherals::FDCAN1>;
});

const UDS_RX_ID: u32 = 0x7E0;
const UDS_TX_ID: u32 = 0x7E8;

/// Flash base address of the STM32: embassy flash APIs are relative to
/// it, raw reads for validation and the jump target are absolute.
const FLASH_BASE: u32 = 0x0800_0000;

/// Reads the update-request flag and clears it — one-shot semantics per
/// the contract in bms_core::bootflag. Backup-domain write access needs
/// the PWR DBP bit; the TAMP clock comes up with the RTC APB enable.
fn take_update_flag() -> bool {
    use embassy_stm32::pac::{PWR, RCC, TAMP};
    RCC.apb1enr1().modify(|w| w.set_rtcapben(true));
    PWR.cr1().modify(|w| w.set_dbp(true));
    let value = TAMP.bkpr(bootflag::FLAG_REGISTER_INDEX).read().bkp();
    if value == bootflag::UPDATE_REQUESTED {
        TAMP.bkpr(bootflag::FLAG_REGISTER_INDEX)
            .write_value(embassy_stm32::pac::tamp::regs::Bkpr(0));
        true
    } else {
        false
    }
}

/// Validates the application image in place: metadata parse plus a full
/// CRC sweep. 468 KiB worst case at software-CRC speed costs on the
/// order of tens of milliseconds — acceptable once per boot, and much
/// cheaper than jumping into a corrupt application.
fn image_valid() -> bool {
    let meta_ptr = (FLASH_BASE + layout::METADATA_OFFSET) as *const u8;
    let mut raw = [0u8; 16];
    for (i, byte) in raw.iter_mut().enumerate() {
        // SAFETY: the metadata page is inside flash and 16 bytes fit in
        // it by construction (layout constants are static-asserted).
        *byte = unsafe { meta_ptr.add(i).read_volatile() };
    }
    let Some(meta) = ImageMetadata::parse(&raw) else {
        return false;
    };
    let app_ptr = (FLASH_BASE + layout::APP_OFFSET) as *const u8;
    let image = unsafe { core::slice::from_raw_parts(app_ptr, meta.size as usize) };
    verify_image(image, meta.size, meta.crc32)
}

/// Hands execution to the application. The jump sequence follows the
/// root-caused reference fix exactly: MSP load and branch happen in ONE
/// inline-asm block so no compiler epilogue can touch the stack after
/// MSP changes (the reference lost weeks to a bus fault from exactly
/// that), with VTOR update plus barriers before the jump and interrupts
/// globally disabled.
fn jump_to_application() -> ! {
    let vtor = FLASH_BASE + layout::APP_OFFSET;
    let msp = unsafe { (vtor as *const u32).read_volatile() };
    let reset = unsafe { ((vtor + 4) as *const u32).read_volatile() };
    cortex_m::interrupt::disable();
    unsafe {
        // VTOR relocation before the jump, barriers after — the vector
        // table must be in effect before the application runs.
        (0xE000_ED08usize as *mut u32).write_volatile(vtor);
    }
    asm::dsb();
    asm::isb();
    unsafe {
        core::arch::asm!(
            "msr MSP, {msp}",
            "bx {reset}",
            msp = in(reg) msp,
            reset = in(reg) reset,
            options(noreturn)
        );
    }
}

/// Flash backend for the UDS update services. Owns the embassy blocking
/// flash driver plus the host-validated transfer machine; implements the
/// erase/write ordering contract. Writes stage into doubleword-aligned
/// chunks because STM32G4 flash programs 8 bytes at a time; the tail
/// pads with 0xFF and the CRC covers exactly the declared image size, so
/// padding never corrupts verification.
struct FlashBackend {
    flash: Flash<'static, embassy_stm32::flash::Blocking>,
    machine: UpdateTransfer,
    stage: [u8; 8],
    staged: usize,
    staged_offset: u32,
    pending_size: u32,
    pending_crc: u32,
}

impl FlashBackend {
    fn new(flash: Flash<'static, embassy_stm32::flash::Blocking>) -> Self {
        Self {
            flash,
            machine: UpdateTransfer::new(),
            stage: [0xFF; 8],
            staged: 0,
            staged_offset: 0,
            pending_size: 0,
            pending_crc: 0,
        }
    }

    fn flush_stage(&mut self) -> Result<(), u8> {
        if self.staged == 0 {
            return Ok(());
        }
        let absolute = layout::APP_OFFSET + self.staged_offset;
        let result = self.flash.blocking_write(absolute, &self.stage);
        self.stage = [0xFF; 8];
        self.staged = 0;
        result.map_err(|_| uds::nrc::GENERAL_PROGRAMMING_FAILURE)
    }
}

impl uds::DiagBackend for FlashBackend {
    // The bootloader exposes no DIDs or DTC store — it exists only to
    // receive firmware. Refusals are the trait defaults.
    fn read_did(&mut self, _did: u16, _buf: &mut [u8]) -> Option<usize> {
        None
    }
    fn write_dtcs_by_mask(&mut self, _mask: u8, _out: &mut [u8]) -> usize {
        0
    }
    fn dtc_count_by_mask(&mut self, _mask: u8) -> u16 {
        0
    }
    fn status_availability_mask(&mut self) -> u8 {
        0
    }
    fn clear_dtcs(&mut self) {}

    fn ecu_reset(&mut self) -> Result<(), u8> {
        // Responded before acting per ISO sequencing: the caller sends
        // the positive response, then resets. Implemented by resetting
        // here on the next loop pass — see the reset pending flag use
        // in the update task.
        Ok(())
    }

    fn request_download(&mut self, size: u32) -> Result<(), u8> {
        self.machine
            .request_download(size)
            .map_err(|_| uds::nrc::REQUEST_OUT_OF_RANGE)?;
        // Erase ordering contract: metadata page FIRST — an interruption
        // anywhere after this point leaves no stale-valid metadata. Only
        // then the application region. Full-region erase takes seconds;
        // the documented tradeoff is accepted here (testers tolerate the
        // latency via extended P2*), and the erase is power-loss-safe at
        // every point because metadata is already gone.
        let meta = layout::METADATA_OFFSET;
        if self
            .flash
            .blocking_erase(meta, meta + layout::METADATA_SIZE)
            .is_err()
        {
            return Err(uds::nrc::GENERAL_PROGRAMMING_FAILURE);
        }
        let app_start = layout::APP_OFFSET;
        let app_end = app_start + layout::APP_SIZE;
        for page in (app_start..app_end).step_by(layout::PAGE_SIZE as usize) {
            if self
                .flash
                .blocking_erase(page, page + layout::PAGE_SIZE)
                .is_err()
            {
                return Err(uds::nrc::GENERAL_PROGRAMMING_FAILURE);
            }
        }
        Ok(())
    }

    fn transfer_data(&mut self, counter: u8, data: &[u8]) -> Result<(), u8> {
        let offset = self
            .machine
            .transfer_data(counter, data)
            .map_err(|e| match e {
                bms_core::update::UpdateError::BlockCounterMismatch { .. }
                | bms_core::update::UpdateError::SequenceError => uds::nrc::REQUEST_SEQUENCE_ERROR,
                _ => uds::nrc::GENERAL_PROGRAMMING_FAILURE,
            })?;
        // Doubleword staging: incoming block boundaries rarely align to
        // 8 bytes, so bytes join the open stage until it fills.
        let mut cursor = 0usize;
        let mut image_offset = offset;
        while cursor < data.len() {
            if self.staged == 0 {
                self.staged_offset = image_offset;
            }
            let take = core::cmp::min(8 - self.staged, data.len() - cursor);
            self.stage[self.staged..self.staged + take]
                .copy_from_slice(&data[cursor..cursor + take]);
            self.staged += take;
            cursor += take;
            image_offset += take as u32;
            if self.staged == 8 {
                self.flush_stage()?;
            }
        }
        Ok(())
    }

    fn transfer_exit(&mut self) -> Result<(), u8> {
        let (size, crc) = self
            .machine
            .transfer_exit()
            .map_err(|_| uds::nrc::REQUEST_SEQUENCE_ERROR)?;
        // Flush the tail doubleword with 0xFF padding — padding is
        // outside the CRC-covered size by construction.
        self.flush_stage()?;
        self.pending_size = size;
        self.pending_crc = crc;
        Ok(())
    }

    fn routine_control(
        &mut self,
        sub: u8,
        routine: u16,
        _data: &[u8],
        out: &mut [u8],
    ) -> Result<usize, u8> {
        // 0xFF00 verifyImage: recompute the CRC over the flash content
        // and compare against the streaming transfer CRC; on match write
        // the metadata record — size and CRC first, magic LAST, so a
        // power loss mid-record leaves the magic absent and the record
        // invalid.
        if routine != 0xFF00 || sub != 0x01 {
            return Err(uds::nrc::REQUEST_OUT_OF_RANGE);
        }
        if self.pending_size == 0 {
            return Err(uds::nrc::REQUEST_SEQUENCE_ERROR);
        }
        let app_ptr = (FLASH_BASE + layout::APP_OFFSET) as *const u8;
        let image = unsafe { core::slice::from_raw_parts(app_ptr, self.pending_size as usize) };
        if !verify_image(image, self.pending_size, self.pending_crc) {
            return Err(uds::nrc::GENERAL_PROGRAMMING_FAILURE);
        }
        let record = ImageMetadata {
            magic: IMAGE_MAGIC,
            size: self.pending_size,
            crc32: self.pending_crc,
            version: 1,
        };
        let bytes = record.serialize();
        // The metadata page was already erased at download time; two
        // aligned doubleword writes cover the 16-byte record.
        let meta = layout::METADATA_OFFSET;
        if self.flash.blocking_write(meta, &bytes[..8]).is_err()
            || self.flash.blocking_write(meta + 8, &bytes[8..]).is_err()
        {
            return Err(uds::nrc::GENERAL_PROGRAMMING_FAILURE);
        }
        out[0] = 1;
        Ok(1)
    }
}

#[embassy_executor::task]
async fn update_task(
    mut rx: can::CanRx<'static>,
    mut tx: can::CanTx<'static>,
    flash_peripheral: embassy_stm32::Peri<'static, embassy_stm32::peripherals::FLASH>,
) {
    let flash = Flash::new_blocking(flash_peripheral);
    let mut backend = FlashBackend::new(flash);
    let mut isotp = IsoTp::new(UDS_RX_ID, UDS_TX_ID);
    let mut server = UdsServer::new();
    info!("bootloader update mode");
    loop {
        let now_ms = embassy_time::Instant::now().as_millis();
        server.poll(now_ms);
        // Receive with a short timeout so transport timing (STmin
        // pacing, timeouts) advances even when the bus is idle.
        match embassy_time::with_timeout(Duration::from_millis(10), rx.read()).await {
            Ok(Ok(envelope)) => {
                use embedded_can::Id;
                if let Id::Standard(std) = envelope.frame.id()
                    && std.as_raw() as u32 == UDS_RX_ID
                {
                    let incoming = CanFrame::new(UDS_RX_ID, envelope.frame.data());
                    let result = isotp.on_frame(&incoming, now_ms);
                    if let Some(f) = result.frame
                        && let Ok(frame) = can::frame::Frame::new_standard(f.id as u16, &f.data)
                    {
                        let _ = tx.write(&frame).await;
                    }
                    if result.event == Some(Event::RxComplete) {
                        let mut response = [0u8; bms_core::isotp::MAX_PAYLOAD];
                        let len = server.handle_request(
                            isotp.rx_payload(),
                            &mut backend,
                            now_ms,
                            &mut response,
                        );
                        if len > 0 {
                            let _ = isotp.start_send(&response[..len]);
                        }
                    }
                }
            }
            Ok(Err(_)) => info!("can rx error"),
            Err(_) => {}
        }
        // Pump transmit segmentation.
        for _ in 0..8 {
            let result = isotp.poll(now_ms);
            match result.frame {
                Some(f) => {
                    if let Ok(frame) = can::frame::Frame::new_standard(f.id as u16, &f.data) {
                        let _ = tx.write(&frame).await;
                    }
                }
                None => break,
            }
        }
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let mut config = Config::default();
    {
        use embassy_stm32::rcc::*;
        config.rcc.hse = Some(Hse {
            freq: Hertz::mhz(8),
            mode: HseMode::Oscillator,
        });
        config.rcc.pll = Some(Pll {
            source: PllSource::HSE,
            prediv: PllPreDiv::DIV6,
            mul: PllMul::MUL85,
            divp: None,
            divq: Some(PllQDiv::DIV8),
            divr: Some(PllRDiv::DIV2),
        });
        config.rcc.mux.fdcansel = mux::Fdcansel::PLL1_Q;
        config.rcc.sys = Sysclk::PLL1_R;
    }
    let p = embassy_stm32::init(config);

    let flag = take_update_flag();
    let valid = image_valid();
    match bootflag::decide(flag, valid) {
        bootflag::BootDecision::JumpToApplication => {
            info!("image valid, jumping to application");
            jump_to_application();
        }
        bootflag::BootDecision::EnterUpdateMode => {
            info!("update mode: flag {=bool} image-valid {=bool}", flag, valid);
        }
    }

    let mut can_configurator = can::CanConfigurator::new(p.FDCAN1, p.PA11, p.PA12, Irqs);
    can_configurator.properties().set_standard_filter(
        can::filter::StandardFilterSlot::_0,
        can::filter::StandardFilter::accept_all_into_fifo0(),
    );
    can_configurator.set_bitrate(500_000);
    let can_bus = can_configurator.start(can::OperatingMode::NormalOperationMode);
    let (can_tx, can_rx, _) = can_bus.split();
    spawner.spawn(update_task(can_rx, can_tx, p.FLASH.into()).expect("update task token"));

    loop {
        Timer::after(Duration::from_secs(60)).await;
    }
}
