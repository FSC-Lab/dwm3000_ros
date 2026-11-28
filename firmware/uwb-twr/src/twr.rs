//! Two-way ranging between two modules.
//!
//! One module (the initiator) measures the distance to a second module (the
//! responder) when its host requests it. All other time, a module listens
//! and answers as a responder.
//!
//! ```text
//! initiator                     responder
//!     | ---------- poll ----------> |      round1 = t(resp rx) - t(poll tx)
//!     | <--------- resp(reply1) --- |      reply1 = t(resp tx) - t(poll rx)
//!     | ---------- final ---------> |      reply2 = t(final tx) - t(resp rx)
//!     | <--------- report(round2) - |      round2 = t(final rx) - t(resp tx)
//! ```
//!
//! Single-sided ranging stops after the response and corrects the clock
//! offset of the responder with the estimate of the radio. Double-sided
//! ranging uses the four intervals and needs no such estimate.
//!
//! [`Node`] holds the state of the exchange. The firmware calls it with the
//! requests of the host and the events of the radio; no call blocks.

use crate::air::{self, Kind};
use crate::proto::{RangeReport, RangeRequest, RangeStatus, Status, PROTOCOL_VERSION};

/// Number of DW3000 time units in one second.
pub const DTU_PER_SECOND: f64 = 499.2e6 * 128.0;
/// Speed of light in air [m/s].
pub const SPEED_OF_LIGHT: f64 = 299_702_547.0;

const DTU_PER_US: u64 = 63_898;
/// The DW3000 timestamps have 40 bits.
const TIME_MASK: u64 = (1 << 40) - 1;
/// The radio ignores the 9 low bits of the start time of a transmission.
const START_TIME_MASK: u64 = !0x1FF;
/// A module that listens starts its receiver again after this time without
/// an event [us].
const LISTEN_REFRESH_US: u64 = 1_000_000;
/// Time for one frame on the air and the margin of the response timeout.
const RESPONSE_MARGIN_US: u32 = 1500;

/// Receiver diagnostics of one frame (raw registers of the radio).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Diagnostics {
    pub cir_power: u32,
    pub accum_count: u16,
    pub first_path_amp: [u32; 3],
    pub dgc_decision: u8,
}

/// The result of one reception.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event<'a> {
    /// A frame with a correct check sequence, without the check sequence,
    /// and its 40-bit receive timestamp.
    Frame { data: &'a [u8], rx_time: u64 },
    /// No frame came before the timeout of the receiver.
    Timeout,
    /// The receiver found an error in a frame.
    Error,
}

/// The operations that the ranging needs from the radio.
///
/// The receiver stops after each [`Event`]. The node starts it again with
/// [`Radio::listen`] or [`Radio::send`].
pub trait Radio {
    type Error;

    /// Stops the current operation and starts the receiver without timeout.
    fn listen(&mut self) -> Result<(), Self::Error>;

    /// Stops the current operation, sends `frame` and then starts the
    /// receiver.
    ///
    /// `at` is the 40-bit start time of the transmission; `None` sends
    /// immediately. `response_timeout_us` is the timeout of the receiver;
    /// `None` is no timeout. Returns `false` if the start time is in the
    /// past; the radio is then idle.
    fn send(
        &mut self,
        frame: &[u8],
        at: Option<u64>,
        response_timeout_us: Option<u32>,
    ) -> Result<bool, Self::Error>;

    /// The 40-bit timestamp of the last transmitted frame.
    fn tx_time(&mut self) -> Result<u64, Self::Error>;

    /// The clock offset of the sender of the last received frame [2^-26].
    fn clock_offset(&mut self) -> Result<i32, Self::Error>;

    /// The diagnostics of the last received frame.
    fn diagnostics(&mut self) -> Result<Diagnostics, Self::Error>;
}

/// The constants of one module.
#[derive(Debug, Clone, Copy)]
pub struct Config {
    pub address: u16,
    pub firmware_version: u32,
    /// Antenna delays that the radio uses [DW3000 time units].
    pub tx_antenna_delay: u16,
    pub rx_antenna_delay: u16,
    /// Time from the reception of a frame to the transmission of its answer
    /// [us]. It must be sufficient for the processing of the frame on the
    /// two modules, and less than 60 ms.
    pub reply_delay_us: u32,
}

/// Time of flight [DW3000 time units] of a single-sided exchange.
pub fn single_sided_tof(round1: u32, reply1: u32, clock_offset: i32) -> f64 {
    let ratio = clock_offset as f64 / (1u32 << 26) as f64;
    (round1 as f64 - reply1 as f64 * (1.0 - ratio)) / 2.0
}

/// Time of flight [DW3000 time units] of a double-sided exchange.
pub fn double_sided_tof(round1: u32, reply1: u32, round2: u32, reply2: u32) -> f64 {
    let (ra, da, rb, db) = (round1 as f64, reply2 as f64, round2 as f64, reply1 as f64);
    (ra * rb - da * db) / (ra + rb + da + db)
}

/// Distance [m] of a time of flight [DW3000 time units].
pub fn tof_to_range(tof: f64) -> f64 {
    tof / DTU_PER_SECOND * SPEED_OF_LIGHT
}

/// The interval between two 40-bit timestamps that are less than 67 ms apart.
fn interval(later: u64, earlier: u64) -> u32 {
    (later.wrapping_sub(earlier) & TIME_MASK) as u32
}

#[derive(Debug, Clone, Copy)]
enum State {
    Listening,
    /// Initiator: the poll is sent.
    AwaitResp {
        seq: u8,
        report: RangeReport,
        since_us: u64,
    },
    /// Initiator: the final frame is sent.
    AwaitReport {
        seq: u8,
        report: RangeReport,
        since_us: u64,
    },
    /// Responder: the response of a double-sided exchange is sent.
    AwaitFinal {
        peer: u16,
        seq: u8,
        resp_tx: u64,
        since_us: u64,
    },
}

/// The ranging state of one module.
pub struct Node {
    cfg: Config,
    state: State,
    seq: u8,
    polls_answered: u32,
    ranges_ok: u32,
    ranges_failed: u32,
    /// Time of the last event or request [us].
    active_us: u64,
}

impl Node {
    pub fn new(cfg: Config) -> Self {
        assert!(cfg.reply_delay_us > 0 && cfg.reply_delay_us < 60_000);
        Self {
            cfg,
            state: State::Listening,
            seq: 0,
            polls_answered: 0,
            ranges_ok: 0,
            ranges_failed: 0,
            active_us: 0,
        }
    }

    /// True while an exchange is in progress.
    pub fn busy(&self) -> bool {
        !matches!(self.state, State::Listening)
    }

    /// The status message of the module, without its send time.
    pub fn status(&self, radio_ok: bool, bad_serial_frames: u32) -> Status {
        Status {
            address: self.cfg.address,
            protocol_version: PROTOCOL_VERSION,
            radio_ok,
            firmware_version: self.cfg.firmware_version,
            send_time_us: 0,
            tx_antenna_delay: self.cfg.tx_antenna_delay,
            rx_antenna_delay: self.cfg.rx_antenna_delay,
            polls_answered: self.polls_answered,
            ranges_ok: self.ranges_ok,
            ranges_failed: self.ranges_failed,
            bad_serial_frames,
            radio_fault: 0,
        }
    }

    /// Starts the exchange of a host request. An exchange in progress is
    /// abandoned.
    ///
    /// The report comes from a later call of [`Node::on_event`] or
    /// [`Node::on_tick`], or from this call if the exchange cannot start.
    pub fn start<R: Radio>(
        &mut self,
        radio: &mut R,
        request: &RangeRequest,
        now_us: u64,
    ) -> Result<Option<RangeReport>, R::Error> {
        if matches!(
            self.state,
            State::AwaitResp { .. } | State::AwaitReport { .. }
        ) {
            self.ranges_failed += 1;
        }
        self.active_us = now_us;
        self.seq = self.seq.wrapping_add(1);
        let report = RangeReport {
            request_id: request.request_id,
            initiator_address: self.cfg.address,
            responder_address: request.responder_address,
            double_sided: request.double_sided,
            ..Default::default()
        };
        let poll = air::Frame {
            seq: self.seq,
            dest: request.responder_address,
            src: self.cfg.address,
            kind: Kind::Poll {
                double_sided: request.double_sided,
            },
        };
        if !radio.send(&poll.encode(), None, Some(self.response_timeout_us()))? {
            return self.fail(radio, report, RangeStatus::TxLate).map(Some);
        }
        self.state = State::AwaitResp {
            seq: self.seq,
            report,
            since_us: now_us,
        };
        Ok(None)
    }

    /// Processes one event of the receiver. Returns the report of the host
    /// request if the event completed it.
    pub fn on_event<R: Radio>(
        &mut self,
        radio: &mut R,
        event: Event<'_>,
        now_us: u64,
    ) -> Result<Option<RangeReport>, R::Error> {
        self.active_us = now_us;
        let frame = match event {
            Event::Frame { data, rx_time } => air::Frame::decode(data)
                .filter(|frame| frame.dest == self.cfg.address)
                .map(|frame| (frame, rx_time)),
            _ => None,
        };

        match self.state {
            State::Listening => {
                if let Some((frame, rx_time)) = frame {
                    if let Kind::Poll { double_sided } = frame.kind {
                        self.answer_poll(radio, frame, double_sided, rx_time, now_us)?;
                        return Ok(None);
                    }
                }
                radio.listen()?;
                Ok(None)
            }

            State::AwaitFinal {
                peer, seq, resp_tx, ..
            } => {
                self.state = State::Listening;
                match frame {
                    Some((frame, rx_time))
                        if frame.kind == Kind::Final && frame.src == peer && frame.seq == seq =>
                    {
                        let report = air::Frame {
                            seq,
                            dest: peer,
                            src: self.cfg.address,
                            kind: Kind::Report {
                                round2: interval(rx_time, resp_tx),
                            },
                        };
                        let at = self.reply_time(rx_time);
                        if !radio.send(&report.encode(), Some(at), None)? {
                            radio.listen()?;
                        }
                    }
                    _ => radio.listen()?,
                }
                Ok(None)
            }

            State::AwaitResp {
                seq, mut report, ..
            } => {
                let (frame, rx_time) = match frame {
                    Some(found) => found,
                    None => return self.fail(radio, report, failure_of(event, false)).map(Some),
                };
                let reply1 = match frame.kind {
                    Kind::Resp { reply1 }
                        if frame.src == report.responder_address && frame.seq == seq =>
                    {
                        reply1
                    }
                    _ => return self.fail(radio, report, RangeStatus::BadFrame).map(Some),
                };
                report.measure_time_us = now_us;
                report.round1 = interval(rx_time, radio.tx_time()?);
                report.reply1 = reply1;
                report.clock_offset = radio.clock_offset()?;

                if !report.double_sided {
                    let tof = single_sided_tof(report.round1, reply1, report.clock_offset);
                    return self.finish(radio, report, tof).map(Some);
                }

                let at = self.reply_time(rx_time);
                report.reply2 = interval(self.tx_timestamp(at), rx_time);
                let fin = air::Frame {
                    seq,
                    dest: report.responder_address,
                    src: self.cfg.address,
                    kind: Kind::Final,
                };
                if !radio.send(&fin.encode(), Some(at), Some(self.response_timeout_us()))? {
                    return self.fail(radio, report, RangeStatus::TxLate).map(Some);
                }
                self.state = State::AwaitReport {
                    seq,
                    report,
                    since_us: now_us,
                };
                Ok(None)
            }

            State::AwaitReport {
                seq, mut report, ..
            } => {
                let frame = match frame {
                    Some((frame, _)) => frame,
                    None => return self.fail(radio, report, failure_of(event, true)).map(Some),
                };
                match frame.kind {
                    Kind::Report { round2 }
                        if frame.src == report.responder_address && frame.seq == seq =>
                    {
                        report.round2 = round2;
                        let tof = double_sided_tof(
                            report.round1,
                            report.reply1,
                            report.round2,
                            report.reply2,
                        );
                        self.finish(radio, report, tof).map(Some)
                    }
                    _ => self.fail(radio, report, RangeStatus::BadFrame).map(Some),
                }
            }
        }
    }

    /// Ends an exchange that had no event for too long. Call it regularly.
    pub fn on_tick<R: Radio>(
        &mut self,
        radio: &mut R,
        now_us: u64,
    ) -> Result<Option<RangeReport>, R::Error> {
        let since_us = match self.state {
            State::Listening => {
                // A receiver that stopped without an event (for example
                // after a transmission that the radio did not start) would
                // make the module deaf. Start it again when nothing came
                // for some time.
                if now_us.saturating_sub(self.active_us) >= LISTEN_REFRESH_US {
                    self.active_us = now_us;
                    radio.listen()?;
                }
                return Ok(None);
            }
            State::AwaitResp { since_us, .. }
            | State::AwaitReport { since_us, .. }
            | State::AwaitFinal { since_us, .. } => since_us,
        };
        if now_us.saturating_sub(since_us) < self.guard_us() {
            return Ok(None);
        }
        self.on_event(radio, Event::Timeout, now_us)
    }

    fn answer_poll<R: Radio>(
        &mut self,
        radio: &mut R,
        poll: air::Frame,
        double_sided: bool,
        rx_time: u64,
        now_us: u64,
    ) -> Result<(), R::Error> {
        let at = self.reply_time(rx_time);
        let resp_tx = self.tx_timestamp(at);
        let resp = air::Frame {
            seq: poll.seq,
            dest: poll.src,
            src: self.cfg.address,
            kind: Kind::Resp {
                reply1: interval(resp_tx, rx_time),
            },
        };
        let timeout = double_sided.then(|| self.response_timeout_us());
        if !radio.send(&resp.encode(), Some(at), timeout)? {
            return radio.listen();
        }
        self.polls_answered += 1;
        if double_sided {
            self.state = State::AwaitFinal {
                peer: poll.src,
                seq: poll.seq,
                resp_tx,
                since_us: now_us,
            };
        }
        Ok(())
    }

    fn finish<R: Radio>(
        &mut self,
        radio: &mut R,
        mut report: RangeReport,
        tof: f64,
    ) -> Result<RangeReport, R::Error> {
        let diagnostics = radio.diagnostics()?;
        report.status = RangeStatus::Ok;
        report.range = tof_to_range(tof);
        report.cir_power = diagnostics.cir_power;
        report.accum_count = diagnostics.accum_count;
        report.first_path_amp1 = diagnostics.first_path_amp[0];
        report.first_path_amp2 = diagnostics.first_path_amp[1];
        report.first_path_amp3 = diagnostics.first_path_amp[2];
        report.dgc_decision = diagnostics.dgc_decision;
        self.ranges_ok += 1;
        self.state = State::Listening;
        radio.listen()?;
        Ok(report)
    }

    fn fail<R: Radio>(
        &mut self,
        radio: &mut R,
        mut report: RangeReport,
        status: RangeStatus,
    ) -> Result<RangeReport, R::Error> {
        report.status = status;
        self.ranges_failed += 1;
        self.state = State::Listening;
        radio.listen()?;
        Ok(report)
    }

    /// The start time of the answer to a frame received at `rx_time`.
    fn reply_time(&self, rx_time: u64) -> u64 {
        (rx_time + self.cfg.reply_delay_us as u64 * DTU_PER_US) & TIME_MASK & START_TIME_MASK
    }

    /// The timestamp of a frame that starts at `at`.
    fn tx_timestamp(&self, at: u64) -> u64 {
        (at + self.cfg.tx_antenna_delay as u64) & TIME_MASK
    }

    fn response_timeout_us(&self) -> u32 {
        self.cfg.reply_delay_us + RESPONSE_MARGIN_US
    }

    /// The radio gives a timeout event before this time [us]; a longer wait
    /// is a fault of the radio.
    fn guard_us(&self) -> u64 {
        2 * self.response_timeout_us() as u64 + 5000
    }
}

fn failure_of(event: Event<'_>, report_expected: bool) -> RangeStatus {
    match event {
        Event::Timeout if report_expected => RangeStatus::NoReport,
        Event::Timeout => RangeStatus::NoResponse,
        Event::Error => RangeStatus::RxError,
        // A frame for a different module, or not of this protocol.
        Event::Frame { .. } => RangeStatus::BadFrame,
    }
}
