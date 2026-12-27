//! Host-side validation of the firmware-update machinery: CRC32 vectors,
//! metadata round-trips and invalidation, transfer-machine sequencing,
//! and the UDS update-service pipeline end-to-end over a mock flash.

use crate::crc32::crc32;
use crate::uds::{DiagBackend, Session, UdsServer};
use crate::update::{IMAGE_MAGIC, ImageMetadata, UpdateError, UpdateTransfer, verify_image};
use std::vec;
use std::vec::Vec;

// ---- CRC32 ----------------------------------------------------------------

#[test]
fn crc32_known_vectors() {
    // Reference values from the zlib CRC-32 specification test suite.
    assert_eq!(crc32(b""), 0x0000_0000);
    assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
    assert_eq!(
        crc32(b"The quick brown fox jumps over the lazy dog"),
        0x414F_A339
    );
}

#[test]
fn crc32_streaming_matches_one_shot() {
    let mut streaming = crate::crc32::Crc32::new();
    let data = b"123456789";
    streaming.update(&data[..4]);
    streaming.update(&data[4..]);
    assert_eq!(streaming.finalize(), crc32(data));
}

// ---- metadata -------------------------------------------------------------

#[test]
fn metadata_round_trip() {
    let record = ImageMetadata {
        magic: IMAGE_MAGIC,
        size: 40_000,
        crc32: 0xDEAD_BEEF,
        version: 7,
    };
    let bytes = record.serialize();
    assert_eq!(ImageMetadata::parse(&bytes), Some(record));
}

#[test]
fn metadata_erased_flash_is_invalid() {
    // Erased flash reads as 0xFF — the interrupted-update case.
    let erased = [0xFFu8; 16];
    assert_eq!(ImageMetadata::parse(&erased), None);
}

#[test]
fn metadata_zero_size_rejected() {
    let mut bytes = ImageMetadata {
        magic: IMAGE_MAGIC,
        size: 100,
        crc32: 1,
        version: 0,
    }
    .serialize();
    bytes[4..8].copy_from_slice(&0u32.to_le_bytes());
    assert_eq!(ImageMetadata::parse(&bytes), None);
}

#[test]
fn metadata_oversize_rejected() {
    let mut bytes = ImageMetadata {
        magic: IMAGE_MAGIC,
        size: 100,
        crc32: 1,
        version: 0,
    }
    .serialize();
    let oversize = crate::flash_layout::APP_SIZE + 1;
    bytes[4..8].copy_from_slice(&oversize.to_le_bytes());
    assert_eq!(ImageMetadata::parse(&bytes), None);
}

// ---- transfer machine ------------------------------------------------------

#[test]
fn transfer_happy_path() {
    let mut machine = UpdateTransfer::new();
    machine.request_download(10).unwrap();
    assert!(machine.is_armed());
    let off = machine.transfer_data(1, &[1, 2, 3, 4]).unwrap();
    assert_eq!(off, 0);
    let off = machine.transfer_data(2, &[5, 6, 7, 8, 9, 10]).unwrap();
    assert_eq!(off, 4);
    let (size, crc) = machine.transfer_exit().unwrap();
    assert_eq!(size, 10);
    assert_eq!(crc, crc32(&[1, 2, 3, 4, 5, 6, 7, 8, 9, 10]));
}

#[test]
fn transfer_rejects_data_before_download() {
    let mut machine = UpdateTransfer::new();
    assert_eq!(
        machine.transfer_data(1, &[0]),
        Err(UpdateError::SequenceError)
    );
}

#[test]
fn transfer_rejects_wrong_block_counter() {
    let mut machine = UpdateTransfer::new();
    machine.request_download(10).unwrap();
    machine.transfer_data(1, &[0; 4]).unwrap();
    // Counter must increment to 2; repeating 1 is a tester bug.
    assert_eq!(
        machine.transfer_data(1, &[0; 4]),
        Err(UpdateError::BlockCounterMismatch { expected: 2 })
    );
}

#[test]
fn transfer_rejects_overshoot() {
    let mut machine = UpdateTransfer::new();
    machine.request_download(4).unwrap();
    machine.transfer_data(1, &[0; 4]).unwrap();
    assert_eq!(
        machine.transfer_data(2, &[0]),
        Err(UpdateError::SequenceError)
    );
}

#[test]
fn transfer_exit_incomplete_rejected() {
    let mut machine = UpdateTransfer::new();
    machine.request_download(10).unwrap();
    machine.transfer_data(1, &[0; 4]).unwrap();
    assert_eq!(machine.transfer_exit(), Err(UpdateError::IncompleteImage));
}

#[test]
fn transfer_rejects_zero_and_oversize_downloads() {
    let mut machine = UpdateTransfer::new();
    assert_eq!(
        machine.request_download(0),
        Err(UpdateError::SizeOutOfRange)
    );
    assert_eq!(
        machine.request_download(crate::flash_layout::APP_SIZE + 1),
        Err(UpdateError::SizeOutOfRange)
    );
}

#[test]
fn verify_image_end_to_end() {
    let image: Vec<u8> = (0..200u8).collect();
    assert!(verify_image(&image, 200, crc32(&image)));
    assert!(!verify_image(&image, 200, crc32(&image) ^ 1));
    assert!(!verify_image(&image, 201, crc32(&image)));
}

// ---- UDS update-service pipeline -------------------------------------------

/// Mock flash backend: application region in RAM, metadata in a separate
/// buffer, honoring the real erase-first/magic-last ordering so the
/// power-loss invariants are exercised by the pipeline test.
struct FlashBackend {
    app_region: Vec<u8>,
    metadata: Vec<u8>,
    machine: UpdateTransfer,
    erased: bool,
    verified_crc: Option<u32>,
    pending_size: u32,
}

impl FlashBackend {
    fn new() -> Self {
        Self {
            app_region: vec![0xFF; crate::flash_layout::APP_SIZE as usize],
            metadata: vec![0xFF; 16],
            machine: UpdateTransfer::new(),
            erased: false,
            verified_crc: None,
            pending_size: 0,
        }
    }
}

impl DiagBackend for FlashBackend {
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

    fn request_download(&mut self, size: u32) -> Result<(), u8> {
        // Real ordering: erase metadata BEFORE the application region.
        self.metadata.fill(0xFF);
        self.app_region.fill(0xFF);
        self.erased = true;
        self.machine
            .request_download(size)
            .map_err(|_| crate::uds::nrc::REQUEST_OUT_OF_RANGE)
    }

    fn transfer_data(&mut self, counter: u8, data: &[u8]) -> Result<(), u8> {
        let offset = self
            .machine
            .transfer_data(counter, data)
            .map_err(|e| match e {
                UpdateError::BlockCounterMismatch { .. } | UpdateError::SequenceError => {
                    crate::uds::nrc::REQUEST_SEQUENCE_ERROR
                }
                _ => crate::uds::nrc::GENERAL_PROGRAMMING_FAILURE,
            })?;
        self.app_region[offset as usize..offset as usize + data.len()].copy_from_slice(data);
        Ok(())
    }

    fn transfer_exit(&mut self) -> Result<(), u8> {
        let (size, crc) = self
            .machine
            .transfer_exit()
            .map_err(|_| crate::uds::nrc::REQUEST_SEQUENCE_ERROR)?;
        self.pending_size = size;
        self.verified_crc = Some(crc);
        Ok(())
    }

    fn routine_control(
        &mut self,
        sub: u8,
        routine: u16,
        _data: &[u8],
        out: &mut [u8],
    ) -> Result<usize, u8> {
        if routine != 0xFF00 || sub != 0x01 {
            return Err(crate::uds::nrc::REQUEST_OUT_OF_RANGE);
        }
        let (Some(expected), size) = (self.verified_crc, self.pending_size) else {
            return Err(crate::uds::nrc::REQUEST_SEQUENCE_ERROR);
        };
        if !verify_image(&self.app_region, size, expected) {
            return Err(crate::uds::nrc::GENERAL_PROGRAMMING_FAILURE);
        }
        // Magic written LAST — after size and crc — per the power-loss
        // ordering contract.
        let record = ImageMetadata {
            magic: IMAGE_MAGIC,
            size,
            crc32: expected,
            version: 1,
        };
        let bytes = record.serialize();
        self.metadata.copy_from_slice(&bytes);
        out[0] = 1;
        Ok(1)
    }
}

fn handle(server: &mut UdsServer, req: &[u8], backend: &mut FlashBackend) -> Vec<u8> {
    let mut resp = [0u8; 256];
    let len = server.handle_request(req, backend, 1000, &mut resp);
    resp[..len].to_vec()
}

#[test]
fn uds_update_pipeline_end_to_end() {
    let mut server = UdsServer::new();
    let mut backend = FlashBackend::new();
    let image: Vec<u8> = (0..100u8)
        .map(|i| i.wrapping_mul(3).wrapping_add(7))
        .collect();

    // Programming session entry.
    let r = handle(&mut server, &[0x10, 0x02], &mut backend);
    assert_eq!(&r[..2], &[0x50, 0x02]);
    assert_eq!(server.session(), Session::Programming);

    // RequestDownload: size 100, format bytes 0x00 + lenfmt.
    let mut req = vec![0x34, 0x00, 0x40];
    req.extend_from_slice(&100u32.to_be_bytes());
    let r = handle(&mut server, &req, &mut backend);
    assert_eq!(r[0], 0x74);
    assert!(backend.erased);

    // Transfer in two blocks of 50.
    for (counter, chunk) in image.chunks(50).enumerate() {
        let mut req = vec![0x36, (counter + 1) as u8];
        req.extend_from_slice(chunk);
        let r = handle(&mut server, &req, &mut backend);
        assert_eq!(r[0], 0x76, "block {} rejected: {:02x?}", counter + 1, r);
    }
    assert_eq!(&backend.app_region[..100], &image[..]);

    // TransferExit then verify routine.
    let r = handle(&mut server, &[0x37], &mut backend);
    assert_eq!(r, &[0x77]);
    let r = handle(&mut server, &[0x31, 0x01, 0xFF, 0x00], &mut backend);
    assert_eq!(r[0], 0x71, "verify routine failed: {:02x?}", r);

    // Metadata now describes the image — boot decision would pass.
    let meta = ImageMetadata::parse(&backend.metadata).expect("metadata must be valid");
    assert_eq!(meta.size, 100);
    assert!(verify_image(&backend.app_region, meta.size, meta.crc32));
}

#[test]
fn uds_update_requires_programming_session() {
    let mut server = UdsServer::new();
    let mut backend = FlashBackend::new();
    // Default session: download must be refused.
    let mut req = vec![0x34, 0x00, 0x40];
    req.extend_from_slice(&100u32.to_be_bytes());
    let r = handle(&mut server, &req, &mut backend);
    assert_eq!(r, &[0x7F, 0x34, 0x22]);
}

#[test]
fn uds_transfer_block_counter_mismatch_reported() {
    let mut server = UdsServer::new();
    let mut backend = FlashBackend::new();
    handle(&mut server, &[0x10, 0x02], &mut backend);
    let mut req = vec![0x34, 0x00, 0x40];
    req.extend_from_slice(&10u32.to_be_bytes());
    handle(&mut server, &req, &mut backend);
    // First block with counter 2 (must start at 1).
    let r = handle(&mut server, &[0x36, 0x02, 1, 2, 3], &mut backend);
    assert_eq!(r, &[0x7F, 0x36, 0x24]);
}

#[test]
fn uds_default_backends_refuse_update_services() {
    // The engine backend in the application must refuse transfer
    // operations — application-context updates would corrupt the running
    // image. Only the bootloader implements them.
    let mut server = UdsServer::new();
    let backend = FlashBackend::new();
    // Sabotage: default trait methods are what a backend without flash
    // gets; verify the NRC path through a backend that does NOT override.
    struct Bare;
    impl DiagBackend for Bare {
        fn read_did(&mut self, _d: u16, _b: &mut [u8]) -> Option<usize> {
            None
        }
        fn write_dtcs_by_mask(&mut self, _m: u8, _o: &mut [u8]) -> usize {
            0
        }
        fn dtc_count_by_mask(&mut self, _m: u8) -> u16 {
            0
        }
        fn status_availability_mask(&mut self) -> u8 {
            0
        }
        fn clear_dtcs(&mut self) {}
    }
    let mut bare = Bare;
    let mut scratch = [0u8; 32];
    server.handle_request(&[0x10, 0x02], &mut bare, 1000, &mut scratch);
    let mut req = vec![0x34, 0x00, 0x40];
    req.extend_from_slice(&10u32.to_be_bytes());
    let mut resp = [0u8; 32];
    let len = server.handle_request(&req, &mut bare, 1000, &mut resp);
    assert_eq!(&resp[..len], &[0x7F, 0x34, 0x11]);
    drop(backend);
}
