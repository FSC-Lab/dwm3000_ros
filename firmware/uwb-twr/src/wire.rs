//! Framing of the serial link: `0x00 | COBS(type | payload | crc) | 0x00`.
//!
//! This is the Rust side of `wire/uwb_wire.h`; `docs/wire_protocol.md` gives
//! the format. The CRC is CRC-16/CCITT-FALSE of type and payload, least
//! significant byte first.

pub const MAX_PAYLOAD: usize = 200;
const MAX_BODY: usize = MAX_PAYLOAD + 3;
const MAX_ENCODED: usize = MAX_BODY + 1;
/// Length of the longest frame, delimiters included.
pub const MAX_FRAME: usize = MAX_ENCODED + 2;

pub const TYPE_RANGE_REQUEST: u8 = 1;
pub const TYPE_RANGE_REPORT: u8 = 2;
pub const TYPE_STATUS: u8 = 3;

pub fn crc16(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &byte in data {
        crc ^= (byte as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// Makes a full frame, delimiters included, in `out`.
///
/// Returns the length of the frame, or `None` if the payload is longer than
/// [`MAX_PAYLOAD`].
pub fn encode_frame(kind: u8, payload: &[u8], out: &mut [u8; MAX_FRAME]) -> Option<usize> {
    if payload.len() > MAX_PAYLOAD {
        return None;
    }
    let mut body = [0u8; MAX_BODY];
    let len = payload.len() + 3;
    body[0] = kind;
    body[1..len - 2].copy_from_slice(payload);
    let crc = crc16(&body[..len - 2]);
    body[len - 2..len].copy_from_slice(&crc.to_le_bytes());

    // COBS: each group starts with the distance to the next zero of the
    // input. The body is shorter than 254 bytes, thus no group is full.
    out[0] = 0;
    let mut code_at = 1;
    let mut n = 2;
    for &byte in &body[..len] {
        if byte == 0 {
            out[code_at] = (n - code_at) as u8;
            code_at = n;
        } else {
            out[n] = byte;
        }
        n += 1;
    }
    out[code_at] = (n - code_at) as u8;
    out[n] = 0;
    Some(n + 1)
}

/// One valid frame.
#[derive(Debug, PartialEq, Eq)]
pub struct Frame<'a> {
    pub kind: u8,
    pub payload: &'a [u8],
}

/// Finds the frames in the bytes of the serial port.
pub struct Deframer {
    buf: [u8; MAX_ENCODED],
    len: usize,
    overflow: bool,
    /// Number of byte runs that were not a valid frame.
    pub bad_frames: u32,
}

impl Default for Deframer {
    fn default() -> Self {
        Self::new()
    }
}

impl Deframer {
    pub const fn new() -> Self {
        Self {
            buf: [0; MAX_ENCODED],
            len: 0,
            overflow: false,
            bad_frames: 0,
        }
    }

    /// Adds one byte. Returns the frame that the byte completed.
    pub fn push(&mut self, byte: u8) -> Option<Frame<'_>> {
        if byte != 0 {
            if self.len < self.buf.len() {
                self.buf[self.len] = byte;
                self.len += 1;
            } else {
                self.overflow = true;
            }
            return None;
        }
        let len = core::mem::take(&mut self.len);
        let overflow = core::mem::take(&mut self.overflow);
        if len == 0 {
            return None;
        }
        let decoded = if overflow {
            None
        } else {
            decode_in_place(&mut self.buf[..len])
        };
        match decoded {
            Some(n) => Some(Frame {
                kind: self.buf[0],
                payload: &self.buf[1..n - 2],
            }),
            None => {
                self.bad_frames += 1;
                None
            }
        }
    }
}

/// Removes the COBS encoding in place and examines the CRC. Returns the
/// length of type, payload and CRC.
fn decode_in_place(buf: &mut [u8]) -> Option<usize> {
    let len = buf.len();
    let mut read = 0;
    let mut write = 0;
    while read < len {
        let code = buf[read] as usize;
        read += 1;
        if read + code - 1 > len {
            return None;
        }
        // The output is behind the input, thus the copy does not overwrite
        // bytes that are not read.
        buf.copy_within(read..read + code - 1, write);
        read += code - 1;
        write += code - 1;
        if code != 0xFF && read < len {
            buf[write] = 0;
            write += 1;
        }
    }
    if write < 3 {
        return None;
    }
    let crc = u16::from_le_bytes([buf[write - 2], buf[write - 1]]);
    (crc == crc16(&buf[..write - 2])).then_some(write)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frames(deframer: &mut Deframer, data: &[u8]) -> Vec<(u8, Vec<u8>)> {
        let mut out = Vec::new();
        for &byte in data {
            if let Some(frame) = deframer.push(byte) {
                out.push((frame.kind, frame.payload.to_vec()));
            }
        }
        out
    }

    #[test]
    fn crc_matches_the_standard_check_value() {
        assert_eq!(crc16(b"123456789"), 0x29B1);
    }

    #[test]
    fn round_trip_of_all_payload_lengths() {
        let mut deframer = Deframer::new();
        let mut out = [0u8; MAX_FRAME];
        for len in 0..=MAX_PAYLOAD {
            let payload: Vec<u8> = (0..len)
                .map(|i| if (i * 7 + len) % 5 == 0 { 0 } else { i as u8 })
                .collect();
            let n = encode_frame(3, &payload, &mut out).unwrap();
            assert_eq!(out[0], 0);
            assert_eq!(out[n - 1], 0);
            assert!(out[1..n - 1].iter().all(|&b| b != 0));
            assert_eq!(frames(&mut deframer, &out[..n]), vec![(3, payload)]);
        }
        assert_eq!(deframer.bad_frames, 0);
        assert!(encode_frame(1, &[1; MAX_PAYLOAD + 1], &mut out).is_none());
    }

    #[test]
    fn each_damaged_byte_is_detected() {
        let mut out = [0u8; MAX_FRAME];
        let n = encode_frame(2, &[10, 20, 0, 30, 40], &mut out).unwrap();
        for i in 1..n - 1 {
            for flip in [0x01, 0x80, 0xFF] {
                let mut bad = out;
                bad[i] ^= flip;
                let mut deframer = Deframer::new();
                assert!(frames(&mut deframer, &bad[..n]).is_empty());
                assert!(deframer.bad_frames >= 1);
            }
        }
    }

    #[test]
    fn recovers_after_noise_and_after_a_long_run() {
        let mut stream = b"rst:0x1 (POWERON_RESET)\r\n".to_vec();
        stream.extend([0x55; 1000]);
        let mut out = [0u8; MAX_FRAME];
        let n = encode_frame(2, &[1, 2, 3], &mut out).unwrap();
        stream.extend_from_slice(&out[..n]);
        let mut deframer = Deframer::new();
        assert_eq!(frames(&mut deframer, &stream), vec![(2, vec![1, 2, 3])]);
        assert_eq!(deframer.bad_frames, 1);
    }
}
