//! The messages of the serial link.
//!
//! All fields are little-endian and have a fixed position;
//! `docs/wire_protocol.md` gives the layout. New fields go to the end of a
//! message: a reader ignores the bytes after the fields that it knows.

use crate::wire::{self, MAX_FRAME};

pub const PROTOCOL_VERSION: u8 = 1;

/// Values of `Status::radio_fault`.
pub const RADIO_OK: u8 = 0;
/// The radio chip did not answer after its reset.
pub const RADIO_NO_CHIP: u8 = 1;
/// The configuration of the chip (clock lock or calibration) failed.
pub const RADIO_CONFIG_FAILED: u8 = 2;
/// An access to the chip failed after its set-up.
pub const RADIO_BUS_FAULT: u8 = 3;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum RangeStatus {
    #[default]
    Ok = 0,
    /// The responder did not answer the poll.
    NoResponse = 1,
    /// The radio reported a receive error.
    RxError = 2,
    /// A frame came, but not the expected one.
    BadFrame = 3,
    /// The delayed transmission missed its start time.
    TxLate = 4,
    /// The responder did not send the last frame.
    NoReport = 5,
}

/// Host to module: do one ranging exchange with one responder.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RangeRequest {
    pub request_id: u32,
    pub responder_address: u16,
    pub double_sided: bool,
}

/// Module to host: the result of one [`RangeRequest`].
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct RangeReport {
    pub request_id: u32,
    pub status: RangeStatus,
    pub double_sided: bool,
    pub initiator_address: u16,
    pub responder_address: u16,
    /// Module clock [us since boot] at the reception of the response frame.
    pub measure_time_us: u64,
    /// Module clock [us since boot] immediately before the frame goes to
    /// the UART.
    pub send_time_us: u64,
    /// Distance [m] from the time of flight, with the antenna delays of the
    /// two modules applied.
    pub range: f64,
    /// Initiator: poll sent to response received [DW3000 time units].
    pub round1: u32,
    /// Responder: poll received to response sent.
    pub reply1: u32,
    /// Responder: response sent to final received.
    pub round2: u32,
    /// Initiator: response received to final sent.
    pub reply2: u32,
    /// Clock offset of the responder as the radio reports it [2^-26].
    pub clock_offset: i32,
    /// Receiver diagnostics of the last frame of the exchange.
    pub cir_power: u32,
    pub first_path_amp1: u32,
    pub first_path_amp2: u32,
    pub first_path_amp3: u32,
    pub accum_count: u16,
    pub dgc_decision: u8,
}

/// Module to host: sent after boot and then one time each second.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Status {
    pub address: u16,
    pub protocol_version: u8,
    pub radio_ok: bool,
    pub firmware_version: u32,
    pub send_time_us: u64,
    pub tx_antenna_delay: u16,
    pub rx_antenna_delay: u16,
    pub polls_answered: u32,
    pub ranges_ok: u32,
    pub ranges_failed: u32,
    pub bad_serial_frames: u32,
    /// Why the radio does not operate; see the `RADIO_*` constants.
    pub radio_fault: u8,
}

const RANGE_REQUEST_SIZE: usize = 7;
const RANGE_REPORT_SIZE: usize = 73;
const STATUS_SIZE: usize = 37;

struct Writer<const N: usize> {
    buf: [u8; N],
    at: usize,
}

impl<const N: usize> Writer<N> {
    fn new() -> Self {
        Self { buf: [0; N], at: 0 }
    }
    fn put<const M: usize>(mut self, bytes: [u8; M]) -> Self {
        self.buf[self.at..self.at + M].copy_from_slice(&bytes);
        self.at += M;
        self
    }
    fn finish(self) -> [u8; N] {
        debug_assert_eq!(self.at, N);
        self.buf
    }
}

struct Reader<'a> {
    data: &'a [u8],
}

impl Reader<'_> {
    fn get<const M: usize>(&mut self) -> [u8; M] {
        let (head, tail) = self.data.split_at(M);
        self.data = tail;
        head.try_into().unwrap()
    }
}

impl RangeRequest {
    pub fn encode(&self, out: &mut [u8; MAX_FRAME]) -> usize {
        let payload = Writer::<RANGE_REQUEST_SIZE>::new()
            .put(self.request_id.to_le_bytes())
            .put(self.responder_address.to_le_bytes())
            .put([self.double_sided as u8])
            .finish();
        wire::encode_frame(wire::TYPE_RANGE_REQUEST, &payload, out).unwrap()
    }

    pub fn decode(payload: &[u8]) -> Option<Self> {
        if payload.len() < RANGE_REQUEST_SIZE {
            return None;
        }
        let mut r = Reader { data: payload };
        Some(Self {
            request_id: u32::from_le_bytes(r.get()),
            responder_address: u16::from_le_bytes(r.get()),
            double_sided: r.get::<1>()[0] & 1 != 0,
        })
    }
}

impl RangeReport {
    /// Makes the frame of the report in `out` and returns its length.
    pub fn encode(&self, out: &mut [u8; MAX_FRAME]) -> usize {
        let payload = Writer::<RANGE_REPORT_SIZE>::new()
            .put(self.request_id.to_le_bytes())
            .put([self.status as u8, self.double_sided as u8])
            .put(self.initiator_address.to_le_bytes())
            .put(self.responder_address.to_le_bytes())
            .put(self.measure_time_us.to_le_bytes())
            .put(self.send_time_us.to_le_bytes())
            .put(self.range.to_le_bytes())
            .put(self.round1.to_le_bytes())
            .put(self.reply1.to_le_bytes())
            .put(self.round2.to_le_bytes())
            .put(self.reply2.to_le_bytes())
            .put(self.clock_offset.to_le_bytes())
            .put(self.cir_power.to_le_bytes())
            .put(self.first_path_amp1.to_le_bytes())
            .put(self.first_path_amp2.to_le_bytes())
            .put(self.first_path_amp3.to_le_bytes())
            .put(self.accum_count.to_le_bytes())
            .put([self.dgc_decision])
            .finish();
        wire::encode_frame(wire::TYPE_RANGE_REPORT, &payload, out).unwrap()
    }

    pub fn decode(payload: &[u8]) -> Option<Self> {
        if payload.len() < RANGE_REPORT_SIZE {
            return None;
        }
        let mut r = Reader { data: payload };
        Some(Self {
            request_id: u32::from_le_bytes(r.get()),
            status: match r.get::<1>()[0] {
                0 => RangeStatus::Ok,
                1 => RangeStatus::NoResponse,
                2 => RangeStatus::RxError,
                3 => RangeStatus::BadFrame,
                4 => RangeStatus::TxLate,
                5 => RangeStatus::NoReport,
                _ => return None,
            },
            double_sided: r.get::<1>()[0] & 1 != 0,
            initiator_address: u16::from_le_bytes(r.get()),
            responder_address: u16::from_le_bytes(r.get()),
            measure_time_us: u64::from_le_bytes(r.get()),
            send_time_us: u64::from_le_bytes(r.get()),
            range: f64::from_le_bytes(r.get()),
            round1: u32::from_le_bytes(r.get()),
            reply1: u32::from_le_bytes(r.get()),
            round2: u32::from_le_bytes(r.get()),
            reply2: u32::from_le_bytes(r.get()),
            clock_offset: i32::from_le_bytes(r.get()),
            cir_power: u32::from_le_bytes(r.get()),
            first_path_amp1: u32::from_le_bytes(r.get()),
            first_path_amp2: u32::from_le_bytes(r.get()),
            first_path_amp3: u32::from_le_bytes(r.get()),
            accum_count: u16::from_le_bytes(r.get()),
            dgc_decision: r.get::<1>()[0],
        })
    }
}

impl Status {
    /// Makes the frame of the status in `out` and returns its length.
    pub fn encode(&self, out: &mut [u8; MAX_FRAME]) -> usize {
        let payload = Writer::<STATUS_SIZE>::new()
            .put(self.address.to_le_bytes())
            .put([self.protocol_version, self.radio_ok as u8])
            .put(self.firmware_version.to_le_bytes())
            .put(self.send_time_us.to_le_bytes())
            .put(self.tx_antenna_delay.to_le_bytes())
            .put(self.rx_antenna_delay.to_le_bytes())
            .put(self.polls_answered.to_le_bytes())
            .put(self.ranges_ok.to_le_bytes())
            .put(self.ranges_failed.to_le_bytes())
            .put(self.bad_serial_frames.to_le_bytes())
            .put([self.radio_fault])
            .finish();
        wire::encode_frame(wire::TYPE_STATUS, &payload, out).unwrap()
    }

    pub fn decode(payload: &[u8]) -> Option<Self> {
        if payload.len() < STATUS_SIZE {
            return None;
        }
        let mut r = Reader { data: payload };
        Some(Self {
            address: u16::from_le_bytes(r.get()),
            protocol_version: r.get::<1>()[0],
            radio_ok: r.get::<1>()[0] & 1 != 0,
            firmware_version: u32::from_le_bytes(r.get()),
            send_time_us: u64::from_le_bytes(r.get()),
            tx_antenna_delay: u16::from_le_bytes(r.get()),
            rx_antenna_delay: u16::from_le_bytes(r.get()),
            polls_answered: u32::from_le_bytes(r.get()),
            ranges_ok: u32::from_le_bytes(r.get()),
            ranges_failed: u32::from_le_bytes(r.get()),
            bad_serial_frames: u32::from_le_bytes(r.get()),
            radio_fault: r.get::<1>()[0],
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire::Deframer;
    use std::collections::HashMap;

    // The messages of protocol/golden_frames.txt. The tests of the host
    // driver (dwm3000_ros/test/test_wire.cpp) have the same messages; the
    // two sides must give the same bytes.
    fn golden_request() -> RangeRequest {
        RangeRequest {
            request_id: 0x0102_0304,
            responder_address: 0x0021,
            double_sided: true,
        }
    }

    fn golden_report() -> RangeReport {
        RangeReport {
            request_id: 0xA1B2_C3D4,
            status: RangeStatus::NoReport,
            double_sided: true,
            initiator_address: 0x0010,
            responder_address: 0x0021,
            measure_time_us: 0x0102_0304_0506_0708,
            send_time_us: 0x1112_1314_1516_1718,
            range: -12.345,
            round1: 0x2122_2324,
            reply1: 0x3132_3334,
            round2: 0x4142_4344,
            reply2: 0x5152_5354,
            clock_offset: -1234,
            cir_power: 0x6162_6364,
            first_path_amp1: 0x7172_7374,
            first_path_amp2: 0x8182_8384,
            first_path_amp3: 0x9192_9394,
            accum_count: 0x0A0B,
            dgc_decision: 6,
        }
    }

    fn golden_status() -> Status {
        Status {
            address: 0x0010,
            protocol_version: 1,
            radio_ok: true,
            firmware_version: 0x0001_0203,
            send_time_us: 0x2122_2324_2526_2728,
            tx_antenna_delay: 16385,
            rx_antenna_delay: 16390,
            polls_answered: 1,
            ranges_ok: 2,
            ranges_failed: 3,
            bad_serial_frames: 4,
            radio_fault: 2,
        }
    }

    fn golden() -> HashMap<&'static str, Vec<u8>> {
        include_str!("../../../protocol/golden_frames.txt")
            .lines()
            .map(|line| {
                let (name, hex) = line.split_once(' ').unwrap();
                let bytes = (0..hex.len())
                    .step_by(2)
                    .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
                    .collect();
                (name, bytes)
            })
            .collect()
    }

    fn payload_of(frame: &[u8], kind: u8) -> Vec<u8> {
        let mut deframer = Deframer::new();
        let mut out = None;
        for &byte in frame {
            if let Some(f) = deframer.push(byte) {
                assert_eq!(f.kind, kind);
                out = Some(f.payload.to_vec());
            }
        }
        out.expect("no frame")
    }

    #[test]
    fn golden_frames_encode_to_the_same_bytes() {
        let golden = golden();
        assert_eq!(golden.len(), 4);
        let mut out = [0u8; MAX_FRAME];
        let n = golden_request().encode(&mut out);
        assert_eq!(out[..n], golden["request"][..]);
        let n = golden_report().encode(&mut out);
        assert_eq!(out[..n], golden["report"][..]);
        let n = RangeReport::default().encode(&mut out);
        assert_eq!(out[..n], golden["report_zero"][..]);
        let n = golden_status().encode(&mut out);
        assert_eq!(out[..n], golden["status"][..]);
    }

    #[test]
    fn golden_frames_decode_to_the_same_messages() {
        let golden = golden();
        assert_eq!(
            RangeRequest::decode(&payload_of(&golden["request"], wire::TYPE_RANGE_REQUEST)),
            Some(golden_request())
        );
        assert_eq!(
            RangeReport::decode(&payload_of(&golden["report"], wire::TYPE_RANGE_REPORT)),
            Some(golden_report())
        );
        assert_eq!(
            RangeReport::decode(&payload_of(&golden["report_zero"], wire::TYPE_RANGE_REPORT)),
            Some(RangeReport::default())
        );
        assert_eq!(
            Status::decode(&payload_of(&golden["status"], wire::TYPE_STATUS)),
            Some(golden_status())
        );
    }

    #[test]
    fn short_payload_is_refused_and_long_payload_is_accepted() {
        let mut payload = payload_of(&golden()["report"], wire::TYPE_RANGE_REPORT);
        assert!(RangeReport::decode(&payload[..payload.len() - 1]).is_none());
        payload.extend_from_slice(&[1, 2, 3, 4]);
        assert_eq!(RangeReport::decode(&payload), Some(golden_report()));
        assert!(Status::decode(&[0; 36]).is_none());
        assert!(Status::decode(&[0; 37]).is_some());
        assert!(RangeRequest::decode(&[0; 6]).is_none());
        assert!(RangeRequest::decode(&[0; 7]).is_some());
    }
}
