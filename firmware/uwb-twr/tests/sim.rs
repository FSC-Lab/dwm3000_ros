//! Two modules that range through a simulated radio channel.
//!
//! Each module has its own clock (rate and phase), as two crystals have. The
//! channel gives each frame the timestamps that the DW3000 would give: 40-bit
//! counters that wrap, in the time units of the local clock.
//!
//! The clock offset that the simulated radio reports is (rate of the sender
//! minus rate of the receiver), the sign for which the single-sided equation
//! of the firmware is correct. The sign of the real radio must be confirmed
//! on hardware (docs/bringup.md).

use uwb_twr::air::{Frame, Kind};
use uwb_twr::proto::{RangeReport, RangeRequest, RangeStatus};
use uwb_twr::twr::{Config, Diagnostics, Event, Node, Radio, DTU_PER_SECOND, SPEED_OF_LIGHT};

const MASK: u64 = (1 << 40) - 1;
const DTU_PER_US: f64 = DTU_PER_SECOND / 1e6;
const ANTENNA_DELAY: u16 = 16385;
/// Time that a module needs to process an event before it acts [us].
const PROCESSING_US: f64 = 300.0;

struct Pending {
    data: Vec<u8>,
    /// True time of the transmission [DW3000 time units of an ideal clock].
    emitted: f64,
}

struct SimRadio {
    rate: f64,
    phase: u64,
    /// True time of the last event that this module processed.
    now: f64,
    outbox: Option<Pending>,
    tx_time: u64,
    clock_offset: i32,
    listens: u32,
}

impl SimRadio {
    fn new(ppm: f64, phase: u64) -> Self {
        Self {
            rate: 1.0 + ppm * 1e-6,
            phase,
            now: 0.0,
            outbox: None,
            tx_time: 0,
            clock_offset: 0,
            listens: 0,
        }
    }

    fn local(&self, true_time: f64) -> u64 {
        ((true_time * self.rate) as u64).wrapping_add(self.phase) & MASK
    }
}

impl Radio for SimRadio {
    type Error = ();

    fn listen(&mut self) -> Result<(), ()> {
        self.listens += 1;
        Ok(())
    }

    fn send(&mut self, frame: &[u8], at: Option<u64>, _timeout: Option<u32>) -> Result<bool, ()> {
        let ready = self.now + PROCESSING_US * DTU_PER_US;
        let emitted = match at {
            None => ready,
            Some(at) => {
                assert_eq!(at & 0x1FF, 0, "the radio ignores the 9 low bits");
                let wait = at.wrapping_sub(self.local(ready)) & MASK;
                if wait > MASK / 2 {
                    return Ok(false);
                }
                ready + wait as f64 / self.rate
            }
        };
        // The timestamp of a frame is the start time plus the antenna delay.
        self.tx_time = match at {
            None => self.local(emitted),
            Some(at) => (at + ANTENNA_DELAY as u64) & MASK,
        };
        self.outbox = Some(Pending {
            data: frame.to_vec(),
            emitted,
        });
        Ok(true)
    }

    fn tx_time(&mut self) -> Result<u64, ()> {
        Ok(self.tx_time)
    }

    fn clock_offset(&mut self) -> Result<i32, ()> {
        Ok(self.clock_offset)
    }

    fn diagnostics(&mut self) -> Result<Diagnostics, ()> {
        Ok(Diagnostics {
            cir_power: 4000,
            accum_count: 120,
            first_path_amp: [9, 8, 7],
            dgc_decision: 3,
        })
    }
}

struct Module {
    node: Node,
    radio: SimRadio,
}

impl Module {
    fn new(address: u16, ppm: f64, phase: u64, reply_delay_us: u32) -> Self {
        let cfg = Config {
            address,
            firmware_version: 1,
            tx_antenna_delay: ANTENNA_DELAY,
            rx_antenna_delay: ANTENNA_DELAY,
            reply_delay_us,
        };
        Self {
            node: Node::new(cfg),
            radio: SimRadio::new(ppm, phase),
        }
    }

    fn now_us(&self) -> u64 {
        (self.radio.now / DTU_PER_US) as u64
    }
}

struct World {
    a: Module,
    b: Module,
    distance: f64,
    /// Decides if the channel loses a frame.
    lose: Box<dyn Fn(&Frame) -> bool>,
    /// The frames that the channel carried.
    log: Vec<Kind>,
}

impl World {
    fn new(distance: f64, ppm_a: f64, ppm_b: f64) -> Self {
        Self {
            a: Module::new(0x10, ppm_a, 0x12_3456_789A, 2000),
            b: Module::new(0x20, ppm_b, 0xAB_CDEF_0123, 2000),
            distance,
            lose: Box::new(|_| false),
            log: Vec::new(),
        }
    }

    /// Moves the pending frame of one module to the other module. Returns the
    /// report if the initiator `a` completed its exchange.
    fn deliver(&mut self, from_a: bool) -> Option<RangeReport> {
        let (from, to) = if from_a {
            (&mut self.a, &mut self.b)
        } else {
            (&mut self.b, &mut self.a)
        };
        let pending = from.radio.outbox.take().unwrap();
        let frame = Frame::decode(&pending.data).unwrap();
        self.log.push(frame.kind);
        if (self.lose)(&frame) {
            return None;
        }
        // The timestamp of the transmission is that of the antenna, thus the
        // frame is on the air one antenna delay after the start time.
        let delay = if matches!(frame.kind, Kind::Poll { .. }) {
            0.0
        } else {
            ANTENNA_DELAY as f64
        };
        let arrival = pending.emitted
            + delay / from.radio.rate
            + self.distance / SPEED_OF_LIGHT * DTU_PER_SECOND;
        to.radio.now = arrival;
        to.radio.clock_offset =
            ((from.radio.rate - to.radio.rate) * (1u32 << 26) as f64).round() as i32;
        let rx_time = to.radio.local(arrival);
        let now_us = to.now_us();
        let report = to
            .node
            .on_event(
                &mut to.radio,
                Event::Frame {
                    data: &pending.data,
                    rx_time,
                },
                now_us,
            )
            .unwrap();
        if from_a {
            assert!(report.is_none(), "the responder gives no report");
        }
        report
    }

    /// Does one exchange from `a` to `b`.
    fn range(&mut self, double_sided: bool) -> RangeReport {
        self.range_to(0x20, double_sided)
    }

    fn range_to(&mut self, responder: u16, double_sided: bool) -> RangeReport {
        let request = RangeRequest {
            request_id: 77,
            responder_address: responder,
            double_sided,
        };
        let now_us = self.a.now_us();
        if let Some(report) = self
            .a
            .node
            .start(&mut self.a.radio, &request, now_us)
            .unwrap()
        {
            return report;
        }
        loop {
            if self.a.radio.outbox.is_some() {
                self.deliver(true);
            } else if self.b.radio.outbox.is_some() {
                if let Some(report) = self.deliver(false) {
                    self.settle();
                    return report;
                }
            } else {
                break;
            }
        }
        // A frame was lost: the receivers that wait get their timeout.
        self.settle();
        let now_us = self.a.now_us() + 10_000;
        self.a
            .node
            .on_event(&mut self.a.radio, Event::Timeout, now_us)
            .unwrap()
            .expect("the initiator reports after a timeout")
    }

    /// Ends the wait of the responder for a frame that does not come.
    fn settle(&mut self) {
        if self.b.node.busy() {
            let now_us = self.b.now_us();
            assert!(self
                .b
                .node
                .on_event(&mut self.b.radio, Event::Timeout, now_us)
                .unwrap()
                .is_none());
        }
        // Time goes on between two exchanges.
        let later = self.a.radio.now.max(self.b.radio.now) + 50_000.0 * DTU_PER_US;
        self.a.radio.now = later;
        self.b.radio.now = later;
    }
}

#[test]
fn double_sided_range_is_correct_with_clock_drift() {
    for &distance in &[0.3, 1.0, 5.0, 37.5, 120.0] {
        for &(ppm_a, ppm_b) in &[(0.0, 0.0), (20.0, -20.0), (-20.0, 20.0), (5.0, 12.0)] {
            let mut world = World::new(distance, ppm_a, ppm_b);
            let report = world.range(true);
            assert_eq!(report.status, RangeStatus::Ok);
            assert!(
                (report.range - distance).abs() < 0.015,
                "distance {distance}, clocks {ppm_a}/{ppm_b}: {}",
                report.range
            );
            assert_eq!(report.request_id, 77);
            assert_eq!(report.initiator_address, 0x10);
            assert_eq!(report.responder_address, 0x20);
            assert!(report.double_sided);
            assert_eq!(report.dgc_decision, 3);
            assert!(report.round2 > 0 && report.reply2 > 0);
            assert_eq!(
                world.log,
                [
                    Kind::Poll { double_sided: true },
                    world.log[1],
                    Kind::Final,
                    world.log[3]
                ]
            );
        }
    }
}

#[test]
fn single_sided_range_needs_and_uses_the_clock_offset() {
    for &(ppm_a, ppm_b) in &[(0.0, 0.0), (20.0, -20.0), (-20.0, 20.0)] {
        let mut world = World::new(10.0, ppm_a, ppm_b);
        let report = world.range(false);
        assert_eq!(report.status, RangeStatus::Ok);
        assert!((report.range - 10.0).abs() < 0.02, "{}", report.range);
        assert_eq!(world.log.len(), 2);
        assert_eq!((report.round2, report.reply2), (0, 0));

        // Without the correction, 40 ppm on a 2 ms reply is 12 m.
        let raw = uwb_twr::twr::tof_to_range(uwb_twr::twr::single_sided_tof(
            report.round1,
            report.reply1,
            0,
        ));
        if ppm_a != ppm_b {
            assert!((raw - 10.0).abs() > 5.0, "{raw}");
        }
    }
}

#[test]
fn range_is_correct_when_the_timestamps_wrap() {
    // The 40-bit counters wrap after 17.2 s. Start each clock a different
    // time before its wrap, so that each timestamp of the exchange is the
    // first one after a wrap in some run.
    for step in 0..40u64 {
        let mut world = World::new(8.0, 15.0, -10.0);
        world.a.radio.phase = MASK - step * 15_000_000;
        world.b.radio.phase = MASK - (39 - step) * 15_000_000;
        for double_sided in [true, false] {
            let report = world.range(double_sided);
            assert_eq!(report.status, RangeStatus::Ok, "step {step}");
            assert!(
                (report.range - 8.0).abs() < 0.02,
                "step {step}: {}",
                report.range
            );
        }
    }
}

#[test]
fn repeated_exchanges_count_and_stay_correct() {
    let mut world = World::new(2.5, 3.0, -7.0);
    for _ in 0..300 {
        let report = world.range(true);
        assert_eq!(report.status, RangeStatus::Ok);
        assert!((report.range - 2.5).abs() < 0.015);
    }
    let status_a = world.a.node.status(true, 0);
    let status_b = world.b.node.status(true, 0);
    assert_eq!((status_a.ranges_ok, status_a.ranges_failed), (300, 0));
    assert_eq!(status_b.polls_answered, 300);
    assert_eq!(status_a.address, 0x10);
    assert_eq!(status_a.tx_antenna_delay, ANTENNA_DELAY);
}

/// Decides if the channel loses a frame.
type Lose = fn(&Frame) -> bool;

#[test]
fn each_lost_frame_gives_its_status_and_the_next_exchange_works() {
    let cases: [(Lose, RangeStatus); 4] = [
        (
            |f| matches!(f.kind, Kind::Poll { .. }),
            RangeStatus::NoResponse,
        ),
        (
            |f| matches!(f.kind, Kind::Resp { .. }),
            RangeStatus::NoResponse,
        ),
        (|f| f.kind == Kind::Final, RangeStatus::NoReport),
        (
            |f| matches!(f.kind, Kind::Report { .. }),
            RangeStatus::NoReport,
        ),
    ];
    for (lose, status) in cases {
        let mut world = World::new(4.0, 10.0, -10.0);
        world.lose = Box::new(lose);
        let report = world.range(true);
        assert_eq!(report.status, status);
        assert_eq!(report.request_id, 77);
        assert!(!world.a.node.busy() && !world.b.node.busy());

        world.lose = Box::new(|_| false);
        let report = world.range(true);
        assert_eq!(report.status, RangeStatus::Ok);
        assert!((report.range - 4.0).abs() < 0.015);
        assert_eq!(world.a.node.status(true, 0).ranges_failed, 1);
    }
}

#[test]
fn poll_for_a_different_module_gets_no_answer() {
    let mut world = World::new(4.0, 0.0, 0.0);
    let report = world.range_to(0x21, true);
    assert_eq!(report.status, RangeStatus::NoResponse);
    assert_eq!(world.log, [Kind::Poll { double_sided: true }]);
    assert_eq!(world.b.node.status(true, 0).polls_answered, 0);
    // The responder started its receiver again after the frame.
    assert_eq!(world.b.radio.listens, 1);
}

#[test]
fn receiver_error_and_wrong_frame_end_the_exchange() {
    let request = RangeRequest {
        request_id: 5,
        responder_address: 0x20,
        double_sided: true,
    };
    let mut a = Module::new(0x10, 0.0, 0, 2000);

    assert!(a.node.start(&mut a.radio, &request, 0).unwrap().is_none());
    let report = a
        .node
        .on_event(&mut a.radio, Event::Error, 100)
        .unwrap()
        .unwrap();
    assert_eq!(report.status, RangeStatus::RxError);

    // A response with the sequence number of an older exchange.
    assert!(a.node.start(&mut a.radio, &request, 0).unwrap().is_none());
    let poll = Frame::decode(&a.radio.outbox.take().unwrap().data).unwrap();
    let stale = Frame {
        seq: poll.seq.wrapping_sub(1),
        dest: 0x10,
        src: 0x20,
        kind: Kind::Resp { reply1: 1000 },
    };
    let event = Event::Frame {
        data: &stale.encode(),
        rx_time: 5000,
    };
    let report = a.node.on_event(&mut a.radio, event, 100).unwrap().unwrap();
    assert_eq!(report.status, RangeStatus::BadFrame);

    // Bytes that are not a frame of this protocol.
    assert!(a.node.start(&mut a.radio, &request, 0).unwrap().is_none());
    let event = Event::Frame {
        data: &[1, 2, 3],
        rx_time: 5000,
    };
    let report = a.node.on_event(&mut a.radio, event, 100).unwrap().unwrap();
    assert_eq!(report.status, RangeStatus::BadFrame);
    assert!(!a.node.busy());
}

#[test]
fn late_final_frame_gives_tx_late() {
    let mut world = World::new(4.0, 0.0, 0.0);
    let request = RangeRequest {
        request_id: 9,
        responder_address: 0x20,
        double_sided: true,
    };
    assert!(world
        .a
        .node
        .start(&mut world.a.radio, &request, 0)
        .unwrap()
        .is_none());
    world.deliver(true);
    // The initiator processes the response 5 ms late; its reply time is past.
    let pending = world.b.radio.outbox.take().unwrap();
    let arrival = pending.emitted + 5000.0 * DTU_PER_US;
    let rx_time = world.a.radio.local(pending.emitted);
    world.a.radio.now = arrival;
    let event = Event::Frame {
        data: &pending.data,
        rx_time,
    };
    let report = world
        .a
        .node
        .on_event(&mut world.a.radio, event, 0)
        .unwrap()
        .unwrap();
    assert_eq!(report.status, RangeStatus::TxLate);
    assert!(!world.a.node.busy());
}

#[test]
fn idle_module_starts_its_receiver_again() {
    let mut a = Module::new(0x10, 0.0, 0, 2000);
    assert!(a.node.on_tick(&mut a.radio, 500_000).unwrap().is_none());
    assert_eq!(a.radio.listens, 0);
    assert!(a.node.on_tick(&mut a.radio, 1_000_000).unwrap().is_none());
    assert_eq!(a.radio.listens, 1);
    assert!(a.node.on_tick(&mut a.radio, 1_500_000).unwrap().is_none());
    assert_eq!(a.radio.listens, 1);

    // An event is activity: the next start is one second after it.
    let other = Frame {
        seq: 1,
        dest: 0x99,
        src: 0x20,
        kind: Kind::Final,
    };
    let event = Event::Frame {
        data: &other.encode(),
        rx_time: 0,
    };
    assert!(a
        .node
        .on_event(&mut a.radio, event, 1_900_000)
        .unwrap()
        .is_none());
    assert_eq!(a.radio.listens, 2);
    assert!(a.node.on_tick(&mut a.radio, 2_500_000).unwrap().is_none());
    assert_eq!(a.radio.listens, 2);
    assert!(a.node.on_tick(&mut a.radio, 2_900_000).unwrap().is_none());
    assert_eq!(a.radio.listens, 3);
}

#[test]
fn guard_ends_an_exchange_when_the_radio_gives_no_event() {
    let request = RangeRequest {
        request_id: 5,
        responder_address: 0x20,
        double_sided: false,
    };
    let mut a = Module::new(0x10, 0.0, 0, 2000);
    assert!(a
        .node
        .start(&mut a.radio, &request, 1_000_000)
        .unwrap()
        .is_none());
    assert!(a.node.on_tick(&mut a.radio, 1_005_000).unwrap().is_none());
    let report = a.node.on_tick(&mut a.radio, 1_020_000).unwrap().unwrap();
    assert_eq!(report.status, RangeStatus::NoResponse);
    assert!(a.node.on_tick(&mut a.radio, 2_000_000).unwrap().is_none());

    // The responder leaves its wait for the final frame in the same way.
    let mut b = Module::new(0x20, 0.0, 0, 2000);
    let poll = Frame {
        seq: 1,
        dest: 0x20,
        src: 0x10,
        kind: Kind::Poll { double_sided: true },
    };
    let event = Event::Frame {
        data: &poll.encode(),
        rx_time: 1 << 20,
    };
    assert!(b.node.on_event(&mut b.radio, event, 0).unwrap().is_none());
    assert!(b.node.busy());
    assert!(b.node.on_tick(&mut b.radio, 20_000).unwrap().is_none());
    assert!(!b.node.busy());
}
