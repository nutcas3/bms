//! ISO 15765-2 (ISO-TP) transport for classic 8-byte CAN, normal
//! addressing, no FD. Facts cross-checked against mature open
//! implementations (can-iso-tp, Linux can-isotp) — PCI byte structure,
//! sequence numbering, flow control, and timing parameters are
//! functional protocol facts.
//!
//! Frame layout:
//! - Single Frame:      byte0 = 0x0|len (len <= 7), data bytes 1..=len
//! - First Frame:       byte0 = 0x10|len_hi, byte1 = len_lo, 6 data bytes
//! - Consecutive Frame: byte0 = 0x20|sn, sn starts at 1 after FF, wraps
//!   modulo 16, data bytes 1..=7
//! - Flow Control:      byte0 = 0x30|status, byte1 = block size,
//!   byte2 = STmin (0-127 ms direct, 0xF1-0xF9 = 100-900 us)
//!
//! Timing parameters (standard defaults): N_As/N_Ar/N_Bs/N_Cr = 1000 ms.
//! The endpoint handles one receive and one transmit concurrently, which
//! covers the diagnostic server use case: request in, response out.

/// Maximum reassembled payload. Sized for the firmware-update pipeline:
/// TransferData blocks carry up to 2046 image bytes plus the service
/// header, so blocks never fragment below the ISO-TP layer. The cost is
/// two buffers per endpoint (rx+tx), 4 KiB total — acceptable on the
/// G4's 128 KiB SRAM, and the lockstep transfer protocol means only one
/// transfer exists at a time.
pub const MAX_PAYLOAD: usize = 2048;

/// Time without an expected frame before a multi-frame transfer aborts.
/// ISO 15765-2 specifies 1000 ms for N_Bs/N_Cr; implemented as one shared
/// constant since both uses are the same order and the distinction is
/// not behaviorally meaningful at this scale.
pub const TRANSFER_TIMEOUT_MS: u64 = 1_000;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct CanFrame {
    pub id: u32,
    pub data: [u8; 8],
    pub len: u8,
}

impl CanFrame {
    pub fn new(id: u32, data: &[u8]) -> Self {
        let mut frame = Self {
            id,
            data: [0; 8],
            len: data.len().min(8) as u8,
        };
        frame.data[..frame.len as usize].copy_from_slice(&data[..frame.len as usize]);
        frame
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum RxState {
    Idle,
    Receiving {
        next_sn: u8,
        copied: usize,
        total: usize,
        block_remaining: u8,
        deadline_ms: u64,
    },
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum TxState {
    Idle,
    WaitFlowControl {
        offset: usize,
        deadline_ms: u64,
        wait_frames: u8,
    },
    Sending {
        next_sn: u8,
        offset: usize,
        block_remaining: u8,
        stmin_ms: u64,
        next_earliest_ms: u64,
        block_size: u8,
    },
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Event {
    /// A complete message was reassembled into the receive buffer.
    RxComplete,
    /// A receive transfer was aborted (sequence error, overflow, timeout,
    /// or a new first frame interrupting the transfer).
    RxAborted,
    /// The transmit message was fully sent and flow-control completed.
    TxComplete,
    /// Transmit aborted: flow control overflow, wait-limit, or timeout.
    TxAborted,
}

/// What the endpoint produced from processing: frames to transmit on the
/// bus, plus optional state events for the caller.
pub struct Output {
    pub frame: Option<CanFrame>,
    pub event: Option<Event>,
}

impl Output {
    const NONE: Self = Self {
        frame: None,
        event: None,
    };
    fn event(event: Event) -> Self {
        Self {
            frame: None,
            event: Some(event),
        }
    }
}

pub struct IsoTp {
    rx_id: u32,
    tx_id: u32,
    rx_state: RxState,
    rx_buf: [u8; MAX_PAYLOAD],
    rx_total: usize,
    rx_block_size: u8,
    rx_stmin_ms: u8,
    tx_state: TxState,
    tx_buf: [u8; MAX_PAYLOAD],
    tx_len: usize,
}

impl IsoTp {
    /// rx_id is the CAN identifier this endpoint listens on (tester to
    /// server), tx_id the identifier it answers on.
    pub fn new(rx_id: u32, tx_id: u32) -> Self {
        Self {
            rx_id,
            tx_id,
            rx_state: RxState::Idle,
            rx_buf: [0; MAX_PAYLOAD],
            rx_total: 0,
            // Receive-side flow control advertisement: no block limit,
            // no inter-frame pacing requirement. The G4 can absorb
            // back-to-back classic frames at diagnostic rates.
            rx_block_size: 0,
            rx_stmin_ms: 0,
            tx_state: TxState::Idle,
            tx_buf: [0; MAX_PAYLOAD],
            tx_len: 0,
        }
    }

    /// Completed receive payload, valid after an RxComplete event until
    /// the next first/single frame arrives. Returns empty while a
    /// multi-frame transfer is still in progress: the buffer holds
    /// partial bytes at full length during reassembly (the total is
    /// known from the first frame), so exposing it then would hand
    /// callers a slice of mostly-unwritten garbage.
    pub fn rx_payload(&self) -> &[u8] {
        if self.rx_state != RxState::Idle || self.rx_total == 0 {
            return &[];
        }
        // After completion the state is Idle with rx_total set; after
        // abort both are reset together.
        &self.rx_buf[..self.rx_total]
    }

    /// True while a transmit is in progress; the caller must not start a
    /// new one. Diagnostic responses are transactional so overlap only
    /// occurs on pathological tester behavior.
    pub fn tx_busy(&self) -> bool {
        self.tx_state != TxState::Idle
    }

    /// Queues a payload for transmission. Returns false without starting
    /// if a transmission is already in progress or the payload exceeds
    /// the buffer. Empty payloads and single-frame sizes are valid.
    pub fn start_send(&mut self, payload: &[u8]) -> bool {
        if self.tx_busy() || payload.len() > MAX_PAYLOAD || payload.len() > 4095 {
            return false;
        }
        self.tx_buf[..payload.len()].copy_from_slice(payload);
        self.tx_len = payload.len();
        // The state machine picks the transfer up on the next poll and
        // emits the SF or FF; this keeps all frame emission in one place.
        self.tx_state = TxState::Sending {
            next_sn: 0,
            offset: 0,
            block_remaining: 0,
            stmin_ms: 0,
            next_earliest_ms: 0,
            block_size: 0,
        };
        true
    }

    fn flow_control_frame(&self, status: u8) -> CanFrame {
        let bs = if status == 0 { self.rx_block_size } else { 0 };
        let stmin = if status == 0 { self.rx_stmin_ms } else { 0 };
        CanFrame::new(self.tx_id, &[0x30 | status, bs, stmin])
    }

    /// Feeds one received CAN frame. Frames not matching this endpoint's
    /// receive identifier are ignored, so the caller can broadcast its
    /// whole receive queue without per-endpoint filtering.
    pub fn on_frame(&mut self, frame: &CanFrame, now_ms: u64) -> Output {
        if frame.id != self.rx_id {
            return Output::NONE;
        }
        let data = &frame.data[..frame.len as usize];
        if data.is_empty() {
            return Output::NONE;
        }
        match data[0] >> 4 {
            0x0 => {
                // Single frame: length in low nibble.
                let len = (data[0] & 0x0F) as usize;
                if len == 0 || len > 7 || frame.len as usize <= len {
                    return Output::NONE;
                }
                self.abort_rx();
                let payload_len = len.min(MAX_PAYLOAD);
                self.rx_buf[..payload_len].copy_from_slice(&data[1..1 + payload_len]);
                self.rx_total = payload_len;
                Output::event(Event::RxComplete)
            }
            0x1 => {
                // First frame: total length in 12 bits, up to 6 data bytes.
                if (frame.len as usize) < 8 {
                    // FF must use a full classic frame per the standard.
                    return Output::NONE;
                }
                let total = (((data[0] & 0x0F) as usize) << 8) | data[1] as usize;
                if total <= 7 || total > MAX_PAYLOAD {
                    // 0-length is illegal in FF; oversized transfers are
                    // refused with flow-control overflow per the standard.
                    self.abort_rx();
                    return Output {
                        frame: Some(self.flow_control_frame(2)),
                        event: Some(Event::RxAborted),
                    };
                }
                let copied = 6.min(total);
                self.rx_buf[..copied].copy_from_slice(&data[2..2 + copied]);
                self.rx_total = total;
                self.rx_state = RxState::Receiving {
                    next_sn: 1,
                    copied,
                    total,
                    block_remaining: self.rx_block_size,
                    deadline_ms: now_ms + TRANSFER_TIMEOUT_MS,
                };
                Output {
                    frame: Some(self.flow_control_frame(0)),
                    event: None,
                }
            }
            0x2 => {
                let RxState::Receiving {
                    next_sn,
                    copied,
                    total,
                    block_remaining,
                    ..
                } = self.rx_state
                else {
                    // Unsolicited consecutive frame: ignore silently.
                    return Output::NONE;
                };
                let sn = data[0] & 0x0F;
                if sn != next_sn {
                    self.abort_rx();
                    return Output::event(Event::RxAborted);
                }
                let want = (total - copied).min(7);
                let available = (frame.len as usize).saturating_sub(1).min(want);
                if available < want {
                    // Short consecutive frame mid-stream: ISO-TP requires
                    // full frames except possibly in the final position,
                    // and accepting a short one would misalign every
                    // following byte — silent image corruption during
                    // firmware update. Aborting is the only safe response.
                    self.abort_rx();
                    return Output::event(Event::RxAborted);
                }
                self.rx_buf[copied..copied + available].copy_from_slice(&data[1..1 + available]);
                let copied = copied + available;
                let next_sn = (next_sn + 1) & 0x0F;
                if copied >= total {
                    self.rx_state = RxState::Idle;
                    return Output::event(Event::RxComplete);
                }
                // Block-size bookkeeping: a nonzero block size means the
                // sender must pause after that many frames for new flow
                // control. Zero means unlimited.
                let mut frame_out = None;
                let mut block_remaining = block_remaining;
                if self.rx_block_size != 0 {
                    block_remaining = block_remaining.saturating_sub(1);
                    if block_remaining == 0 {
                        block_remaining = self.rx_block_size;
                        frame_out = Some(self.flow_control_frame(0));
                    }
                }
                self.rx_state = RxState::Receiving {
                    next_sn,
                    copied,
                    total,
                    block_remaining,
                    deadline_ms: now_ms + TRANSFER_TIMEOUT_MS,
                };
                Output {
                    frame: frame_out,
                    event: None,
                }
            }
            0x3 => {
                // Flow control: only meaningful while transmitting.
                let status = data[0] & 0x0F;
                match self.tx_state {
                    TxState::WaitFlowControl { offset, .. } | TxState::Sending { offset, .. } => {
                        let block_size = data[1];
                        let stmin = data[2];
                        let stmin_ms = stmin_to_ms(stmin);
                        match status {
                            0 => {
                                // Clear to send.
                                self.tx_state = TxState::Sending {
                                    next_sn: 1,
                                    offset,
                                    block_remaining: block_size,
                                    stmin_ms,
                                    next_earliest_ms: now_ms + stmin_ms,
                                    block_size,
                                };
                                Output::NONE
                            }
                            1 => {
                                // Wait: hold for another flow control,
                                // restarting the N_Bs timeout. Repeated
                                // waits beyond 10 abort (WFTmax default in
                                // most implementations).
                                let wait_frames = match self.tx_state {
                                    TxState::WaitFlowControl { wait_frames, .. } => wait_frames + 1,
                                    _ => 1,
                                };
                                if wait_frames > 10 {
                                    self.tx_state = TxState::Idle;
                                    return Output::event(Event::TxAborted);
                                }
                                self.tx_state = TxState::WaitFlowControl {
                                    offset,
                                    deadline_ms: now_ms + TRANSFER_TIMEOUT_MS,
                                    wait_frames,
                                };
                                Output::NONE
                            }
                            _ => {
                                // Overflow or reserved: abort transmission.
                                self.tx_state = TxState::Idle;
                                Output::event(Event::TxAborted)
                            }
                        }
                    }
                    TxState::Idle => Output::NONE,
                }
            }
            _ => Output::NONE,
        }
    }

    /// Periodic service: emits due consecutive frames, handles transfer
    /// timeouts, and produces the first frame of newly queued messages.
    pub fn poll(&mut self, now_ms: u64) -> Output {
        // Receive timeout.
        if let RxState::Receiving { deadline_ms, .. } = self.rx_state
            && now_ms >= deadline_ms
        {
            self.abort_rx();
            return Output::event(Event::RxAborted);
        }

        match self.tx_state {
            TxState::WaitFlowControl { deadline_ms, .. } => {
                if now_ms >= deadline_ms {
                    self.tx_state = TxState::Idle;
                    return Output::event(Event::TxAborted);
                }
                Output::NONE
            }
            TxState::Sending {
                next_sn,
                offset,
                block_remaining,
                stmin_ms,
                next_earliest_ms,
                block_size,
            } => {
                if now_ms < next_earliest_ms {
                    return Output::NONE;
                }
                if offset == 0 {
                    // Transfer start: single or first frame.
                    if self.tx_len <= 7 {
                        let mut data = [self.tx_len as u8; 8];
                        data[1..1 + self.tx_len].copy_from_slice(&self.tx_buf[..self.tx_len]);
                        self.tx_state = TxState::Idle;
                        return Output {
                            frame: Some(CanFrame::new(self.tx_id, &data[..1 + self.tx_len])),
                            event: Some(Event::TxComplete),
                        };
                    }
                    let len = self.tx_len;
                    let mut data = [0u8; 8];
                    data[0] = 0x10 | ((len >> 8) as u8 & 0x0F);
                    data[1] = len as u8;
                    data[2..8].copy_from_slice(&self.tx_buf[..6]);
                    self.tx_state = TxState::WaitFlowControl {
                        offset: 6,
                        deadline_ms: now_ms + TRANSFER_TIMEOUT_MS,
                        wait_frames: 0,
                    };
                    return Output {
                        frame: Some(CanFrame::new(self.tx_id, &data)),
                        event: None,
                    };
                }
                // Consecutive frames.
                if block_size != 0 && block_remaining == 0 {
                    // Block exhausted: wait for new flow control.
                    self.tx_state = TxState::WaitFlowControl {
                        offset,
                        deadline_ms: now_ms + TRANSFER_TIMEOUT_MS,
                        wait_frames: 0,
                    };
                    return Output::NONE;
                }
                let chunk = (self.tx_len - offset).min(7);
                let mut data = [0x20 | (next_sn & 0x0F); 8];
                data[1..1 + chunk].copy_from_slice(&self.tx_buf[offset..offset + chunk]);
                let new_offset = offset + chunk;
                if new_offset >= self.tx_len {
                    self.tx_state = TxState::Idle;
                    return Output {
                        frame: Some(CanFrame::new(self.tx_id, &data[..1 + chunk])),
                        event: Some(Event::TxComplete),
                    };
                }
                self.tx_state = TxState::Sending {
                    next_sn: (next_sn + 1) & 0x0F,
                    offset: new_offset,
                    block_remaining: block_remaining.saturating_sub(1),
                    stmin_ms,
                    next_earliest_ms: now_ms + stmin_ms,
                    block_size,
                };
                Output {
                    frame: Some(CanFrame::new(self.tx_id, &data[..1 + chunk])),
                    event: None,
                }
            }
            TxState::Idle => Output::NONE,
        }
    }

    fn abort_rx(&mut self) {
        self.rx_state = RxState::Idle;
        self.rx_total = 0;
    }
}

/// STmin byte decoding: 0x00-0x7F is milliseconds directly, 0xF1-0xF9 is
/// 100-900 microseconds (rounded up to 1 ms here — the pacing clock is
/// millisecond-granular anyway), reserved values mean zero.
fn stmin_to_ms(encoded: u8) -> u64 {
    match encoded {
        0x00..=0x7F => encoded as u64,
        0xF1..=0xF9 => 1,
        _ => 0,
    }
}
