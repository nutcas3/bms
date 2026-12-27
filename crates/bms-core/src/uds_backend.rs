//! Bridge from the engine's diagnostic model onto the UDS server backend
//! interface. Owns the byte-level decisions: which data identifiers exist
//! and how project-internal fault state maps onto the ISO 14229 DTC
//! status byte.
//!
//! Status byte mapping (documented approximation of ISO semantics):
//! - bit0 testFailed: fault active right now
//! - bit1 testFailedThisOperationCycle: active now or recorded since boot
//! - bit2 pending: active but not yet recorded (debouncing)
//! - bit3 confirmed: occurrence recorded in the diagnostic log. In this
//!   fault model only permanent-latch faults enter the latched set —
//!   recoverable trips stay active while present — so the latched set
//!   cannot be the confirmed signal; storage in the log is.
//! - bit4 testNotCompletedSinceLastClear: always 0 — the core does not
//!   track per-test completion cycles, reported as completed
//! - bit5 testFailedSinceLastClear: occurrence count nonzero
//! - bit6 testNotCompletedThisOperationCycle: always 0, same reason
//! - bit7 warningIndicatorRequested: active now (driver-visible)
//!
//! Data identifier map (manufacturer range 0xF2xx):
//! - 0xF200 pack summary: state byte, fault counts, balancing count
//! - 0xF201 state of charge (percent-milli u32 BE) + SoH percent (u16)
//! - 0xF202 cell voltage extremes: min/max mV u16 each
//! - 0xF203 pack voltage mV u32 + current mA i32, both BE
//! - 0xF204 temperature extremes: min/max deci-Celsius i16 BE each
//! - 0xF210 diagnostic protocol version: [1, 0, 0]

use crate::diagnostics::dtc_code;
use crate::engine::{BmsEngine, EngineOutput};
use crate::fault::{FaultKind, FaultSet};
use crate::uds::DiagBackend;

pub const DID_PACK_SUMMARY: u16 = 0xF200;
pub const DID_SOC_SOH: u16 = 0xF201;
pub const DID_CELL_EXTREMES: u16 = 0xF202;
pub const DID_PACK_VOLTAGE_CURRENT: u16 = 0xF203;
pub const DID_TEMPERATURE_EXTREMES: u16 = 0xF204;
pub const DID_PROTOCOL_VERSION: u16 = 0xF210;

/// The ISO availability mask this server can honestly report: bits
/// 0/1/2/3/5/7 are meaningful per the mapping above.
pub const STATUS_AVAILABILITY: u8 = 0x01 | 0x02 | 0x04 | 0x08 | 0x20 | 0x80;

fn status_byte(kind: FaultKind, active: FaultSet, _latched: FaultSet, occurrences: u16) -> u8 {
    let mut byte = 0u8;
    let is_active = active.contains(kind);
    if is_active {
        byte |= 0x01 | 0x02 | 0x80;
    }
    if occurrences > 0 {
        // Recorded in the log: confirmed and failed-since-clear. Pending
        // (bit2) is deliberately not set once confirmed.
        byte |= 0x02 | 0x08 | 0x20;
    } else if is_active {
        byte |= 0x04;
    }
    byte
}

fn all_kinds() -> impl Iterator<Item = FaultKind> {
    // FaultSet bit positions are dense over the fault-kind enum; iterate
    // through a full mask so every defined kind is covered without a
    // handwritten variant list that can drift.
    FaultSet(u32::MAX).iter_kinds()
}

/// Backend over a mutable engine reference plus the latest stepped
/// output. The host constructs this fresh around each diagnostic
/// dispatch: the output snapshot supplies fault status and measurements,
/// the engine supplies the diagnostic log and clears. Mutable access is
/// required because ClearDiagnosticInformation mutates the log.
pub struct EngineDiagBackend<'a> {
    pub engine: &'a mut BmsEngine,
    pub output: &'a EngineOutput,
}

impl EngineDiagBackend<'_> {
    fn status_for(&self, kind: FaultKind) -> u8 {
        status_byte(
            kind,
            self.output.active_faults,
            self.output.latched_faults,
            self.engine.diagnostics().occurrence_count(kind),
        )
    }

    /// Whether a DTC counts as stored: any history or current presence.
    /// Never-triggered kinds are not stored records but are still listed
    /// by reportSupportedDTCs with a zero status byte.
    fn is_stored(&self, kind: FaultKind) -> bool {
        self.engine.diagnostics().occurrence_count(kind) > 0
            || self.output.active_faults.contains(kind)
            || self.output.latched_faults.contains(kind)
    }

    fn record_bytes(&self, kind: FaultKind, status: u8) -> [u8; 4] {
        let code = dtc_code(kind);
        [
            (code >> 8) as u8,
            code as u8,
            0, // failure-type byte unused in this code space
            status,
        ]
    }
}

impl DiagBackend for EngineDiagBackend<'_> {
    fn read_did(&mut self, did: u16, buf: &mut [u8]) -> Option<usize> {
        let snap = &self.output.telemetry;
        match did {
            DID_PACK_SUMMARY => {
                if buf.len() < 4 {
                    return None;
                }
                buf[0] = self.output.state as u8;
                buf[1] = self.output.active_faults.iter_kinds().count() as u8;
                buf[2] = self.output.latched_faults.iter_kinds().count() as u8;
                buf[3] = snap.balancing_count;
                Some(4)
            }
            DID_SOC_SOH => {
                if buf.len() < 6 {
                    return None;
                }
                buf[0..4].copy_from_slice(&(snap.soc.raw() as u32).to_be_bytes());
                let soh = self
                    .engine
                    .state_of_health()
                    .capacity_percent
                    .raw()
                    .clamp(0, u16::MAX as i32) as u16;
                buf[4..6].copy_from_slice(&soh.to_be_bytes());
                Some(6)
            }
            DID_CELL_EXTREMES => {
                if buf.len() < 4 {
                    return None;
                }
                buf[0..2].copy_from_slice(&(snap.min_cell.raw() as u16).to_be_bytes());
                buf[2..4].copy_from_slice(&(snap.max_cell.raw() as u16).to_be_bytes());
                Some(4)
            }
            DID_PACK_VOLTAGE_CURRENT => {
                if buf.len() < 8 {
                    return None;
                }
                buf[0..4].copy_from_slice(&(snap.pack_voltage.raw() as u32).to_be_bytes());
                buf[4..8].copy_from_slice(&snap.current.raw().to_be_bytes());
                Some(8)
            }
            DID_PROTOCOL_VERSION => {
                if buf.len() < 3 {
                    return None;
                }
                buf[0..3].copy_from_slice(&[1, 0, 0]);
                Some(3)
            }
            _ => None,
        }
    }

    fn write_dtcs_by_mask(&mut self, mask: u8, out: &mut [u8]) -> usize {
        let mut written = 0usize;
        for kind in all_kinds() {
            if written + 4 > out.len() {
                break;
            }
            if !self.is_stored(kind) {
                continue;
            }
            let status = self.status_for(kind);
            if status & mask == 0 {
                continue;
            }
            out[written..written + 4].copy_from_slice(&self.record_bytes(kind, status));
            written += 4;
        }
        written
    }

    fn dtc_count_by_mask(&mut self, mask: u8) -> u16 {
        all_kinds()
            .filter(|kind| self.is_stored(*kind))
            .filter(|kind| self.status_for(*kind) & mask != 0)
            .count() as u16
    }

    fn status_availability_mask(&mut self) -> u8 {
        STATUS_AVAILABILITY
    }

    fn clear_dtcs(&mut self) {
        self.engine.clear_diagnostics();
    }
}
