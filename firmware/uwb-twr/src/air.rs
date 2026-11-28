//! The frames that two modules exchange on the radio.
//!
//! A frame is 14 bytes; the radio adds the 2-byte frame check sequence.
//!
//! | Bytes | Content                                         |
//! |-------|-------------------------------------------------|
//! | 0-1   | Frame control, `0x41 0x88`                      |
//! | 2     | Sequence number of the exchange                 |
//! | 3-4   | PAN identifier, `0xDECA`                        |
//! | 5-6   | Destination address                             |
//! | 7-8   | Source address                                  |
//! | 9     | Function code                                   |
//! | 10-13 | Value of the function, least significant first  |

pub const FRAME_LEN: usize = 14;

const HEADER: [u8; 2] = [0x41, 0x88];
const PAN: [u8; 2] = [0xCA, 0xDE];
const FUNC_POLL: u8 = 0xE2;
const FUNC_RESP: u8 = 0xE3;
const FUNC_FINAL: u8 = 0xE4;
const FUNC_REPORT: u8 = 0xE5;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// The initiator starts an exchange.
    Poll { double_sided: bool },
    /// The responder answers; `reply1` is its time from the reception of the
    /// poll to the transmission of this frame.
    Resp { reply1: u32 },
    /// The initiator answers the response (double-sided ranging only).
    Final,
    /// The responder gives its time from the transmission of the response to
    /// the reception of the final frame.
    Report { round2: u32 },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    pub seq: u8,
    pub dest: u16,
    pub src: u16,
    pub kind: Kind,
}

impl Frame {
    pub fn encode(&self) -> [u8; FRAME_LEN] {
        let (func, value) = match self.kind {
            Kind::Poll { double_sided } => (FUNC_POLL, double_sided as u32),
            Kind::Resp { reply1 } => (FUNC_RESP, reply1),
            Kind::Final => (FUNC_FINAL, 0),
            Kind::Report { round2 } => (FUNC_REPORT, round2),
        };
        let mut out = [0u8; FRAME_LEN];
        out[0..2].copy_from_slice(&HEADER);
        out[2] = self.seq;
        out[3..5].copy_from_slice(&PAN);
        out[5..7].copy_from_slice(&self.dest.to_le_bytes());
        out[7..9].copy_from_slice(&self.src.to_le_bytes());
        out[9] = func;
        out[10..14].copy_from_slice(&value.to_le_bytes());
        out
    }

    /// Reads a frame without its frame check sequence. Returns `None` if the
    /// bytes are not a frame of this protocol.
    pub fn decode(data: &[u8]) -> Option<Self> {
        if data.len() != FRAME_LEN || data[0..2] != HEADER || data[3..5] != PAN {
            return None;
        }
        let value = u32::from_le_bytes([data[10], data[11], data[12], data[13]]);
        let kind = match data[9] {
            FUNC_POLL => Kind::Poll {
                double_sided: value & 1 != 0,
            },
            FUNC_RESP => Kind::Resp { reply1: value },
            FUNC_FINAL => Kind::Final,
            FUNC_REPORT => Kind::Report { round2: value },
            _ => return None,
        };
        Some(Self {
            seq: data[2],
            dest: u16::from_le_bytes([data[5], data[6]]),
            src: u16::from_le_bytes([data[7], data[8]]),
            kind,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip_of_each_kind() {
        for kind in [
            Kind::Poll { double_sided: true },
            Kind::Poll {
                double_sided: false,
            },
            Kind::Resp {
                reply1: 0xDEAD_BEEF,
            },
            Kind::Final,
            Kind::Report {
                round2: 123_456_789,
            },
        ] {
            let frame = Frame {
                seq: 200,
                dest: 0x1234,
                src: 0xFFFE,
                kind,
            };
            assert_eq!(Frame::decode(&frame.encode()), Some(frame));
        }
    }

    #[test]
    fn other_bytes_are_refused() {
        let good = Frame {
            seq: 1,
            dest: 2,
            src: 3,
            kind: Kind::Final,
        }
        .encode();
        assert!(Frame::decode(&good[..13]).is_none());
        for i in [0, 1, 3, 4, 9] {
            let mut bad = good;
            bad[i] ^= 0x10;
            assert!(Frame::decode(&bad).is_none(), "byte {i}");
        }
    }
}
