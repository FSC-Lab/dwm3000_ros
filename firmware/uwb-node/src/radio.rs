//! The DW3000 as the radio of the two-way ranging.
//!
//! `dw3000-ng` does the set-up of the chip. The exchange uses the registers
//! directly, because it needs a transmission that is followed by a reception
//! with a timeout, which the high-level functions of the driver do not give.

use dw3000_ng::configs::{
    BitRate, Config, PreambleLength, PulseRepetitionFrequency, SfdSequence, UwbChannel,
};
use dw3000_ng::hl::Ready;
use dw3000_ng::{FastCommand, DW3000};
use embedded_hal::delay::DelayNs;
use embedded_hal::spi::SpiDevice;
use uwb_twr::proto::{RADIO_BUS_FAULT, RADIO_CONFIG_FAILED, RADIO_NO_CHIP};
use uwb_twr::twr::{Diagnostics, Event, Radio};

/// Length of the longest frame that the firmware reads, check sequence
/// included.
pub const MAX_RX: usize = 32;

/// Transmit power setting of the flight-tested firmware (channel 5).
const TX_POWER: u32 = 0xFDFD_FDFD;

const PREAMBLE_THRESHOLD: u32 = 0xAF5F_584C;
const PAC_8_SYMBOLS: u8 = 0;
/// Value of the state register when a delayed transmission did not start.
const PMSC_STATE_TX_ERROR: u8 = 0x0D;

/// The same radio settings as the flight-tested firmware: channel 5, 128
/// preamble symbols, preamble code 9, Decawave SFD, 6.8 Mbit/s.
fn radio_config() -> Config {
    Config {
        channel: UwbChannel::Channel5,
        sfd_sequence: SfdSequence::Decawave8,
        pulse_repetition_frequency: PulseRepetitionFrequency::Mhz64,
        preamble_length: PreambleLength::Symbols128,
        bitrate: BitRate::Kbps6800,
        sfd_timeout: 129,
        tx_preamble_code: Some(9),
        rx_preamble_code: Some(9),
        ..Default::default()
    }
}

/// An event of the receiver; the frame is in the buffer of the caller.
pub enum RxEvent {
    Frame { len: usize, rx_time: u64 },
    Timeout,
    Error,
}

impl RxEvent {
    pub fn as_event<'a>(&self, buf: &'a [u8]) -> Event<'a> {
        match *self {
            RxEvent::Frame { len, rx_time } => Event::Frame {
                data: &buf[..len],
                rx_time,
            },
            RxEvent::Timeout => Event::Timeout,
            RxEvent::Error => Event::Error,
        }
    }
}

pub struct Dw3000Radio<SPI: SpiDevice> {
    dw: DW3000<SPI, Ready>,
    config: Config,
    /// The receive timeout that the chip has now; `None` is no timeout.
    timeout_us: Option<u32>,
}

/// A failure of the SPI bus or of the chip.
pub struct Fault;

impl<SPI: SpiDevice> Dw3000Radio<SPI> {
    /// Sets up the chip. A failure gives the `radio_fault` value of the
    /// status message.
    ///
    /// `rx_after_tx_us` is the time from the end of a transmission to the
    /// start of the receiver. It must be less than the time to the answer.
    pub fn new(
        spi: SPI,
        antenna_delay: u16,
        rx_after_tx_us: u32,
        delay: impl DelayNs,
    ) -> Result<Self, u8> {
        let config = radio_config();
        let dw = DW3000::new(spi).init().map_err(|_| RADIO_NO_CHIP)?;
        let dw = dw.config(config, delay).map_err(|_| RADIO_CONFIG_FAILED)?;
        Self::settings(dw, config, antenna_delay, rx_after_tx_us).map_err(|_| RADIO_BUS_FAULT)
    }

    fn settings(
        mut dw: DW3000<SPI, Ready>,
        config: Config,
        antenna_delay: u16,
        rx_after_tx_us: u32,
    ) -> Result<Self, Fault> {
        dw.set_antenna_delay(antenna_delay, antenna_delay)
            .map_err(|_| Fault)?;
        dw.set_full_cia_diagnostics(true).map_err(|_| Fault)?;
        dw.ll()
            .tx_power()
            .write(|w| w.value(TX_POWER))
            .map_err(|_| Fault)?;
        // The driver sets the receiver for frames without data. These are
        // the values of the flight-tested firmware: the preamble detection
        // threshold for frames with data, and a preamble acquisition chunk
        // of 8 symbols.
        dw.ll()
            .dtune3()
            .write(|w| w.value(PREAMBLE_THRESHOLD))
            .map_err(|_| Fault)?;
        dw.ll()
            .dtune0()
            .modify(|_, w| w.pac(PAC_8_SYMBOLS))
            .map_err(|_| Fault)?;
        // A receiver that starts long before the answer finds noise.
        dw.ll()
            .ack_resp()
            .modify(|_, w| w.w4r_tim(rx_after_tx_us))
            .map_err(|_| Fault)?;
        dw.ll()
            .sys_cfg()
            .modify(|_, w| w.rxwtoe(0).ffen(0))
            .map_err(|_| Fault)?;
        // The four pins that can have lights are outputs of the firmware.
        dw.ll()
            .clk_ctrl()
            .modify(|_, w| w.gpio_clk_en(1).gpio_dclk_en(1).gpio_drst_n(1))
            .map_err(|_| Fault)?;
        dw.ll()
            .gpio_mode()
            .modify(|_, w| w.msgp0(0).msgp1(0).msgp2(0).msgp3(0))
            .map_err(|_| Fault)?;
        dw.ll()
            .gpio_dir()
            .modify(|_, w| w.gpd0(0).gpd1(0).gpd2(0).gpd3(0))
            .map_err(|_| Fault)?;
        Ok(Self {
            dw,
            config,
            timeout_us: None,
        })
    }

    /// The SPI device of the chip, for a change of its clock rate.
    pub fn bus(&mut self) -> &mut SPI {
        self.dw.ll().bus()
    }

    /// Sets the lights of the module (GPIO0 to GPIO3 of the chip). The other
    /// pins of the chip are inputs, thus their output value has no effect.
    pub fn set_lights(&mut self, on: bool) -> Result<(), Fault> {
        let level = on as u8;
        self.dw
            .ll()
            .gpio_out()
            .write(|w| w.gop0(level).gop1(level).gop2(level).gop3(level))
            .map_err(|_| Fault)
    }

    /// Looks for an event of the receiver. Copies a received frame, without
    /// its check sequence, to `buf`.
    pub fn poll(&mut self, buf: &mut [u8; MAX_RX]) -> Result<Option<RxEvent>, Fault> {
        let status = self.dw.ll().sys_status().read().map_err(|_| Fault)?;
        let event = if status.rxfcg() != 0 {
            let len = self.dw.ll().rx_finfo().read().map_err(|_| Fault)?.rxflen() as usize;
            let rx_time = self.dw.ll().rx_time().read().map_err(|_| Fault)?.rx_stamp();
            if (2..=MAX_RX).contains(&len) {
                let frame = self.dw.ll().rx_buffer_0().read().map_err(|_| Fault)?;
                buf[..len - 2].copy_from_slice(&frame.data()[..len - 2]);
                RxEvent::Frame {
                    len: len - 2,
                    rx_time,
                }
            } else {
                RxEvent::Error
            }
        } else if status.rxfto() != 0 || status.rxpto() != 0 {
            RxEvent::Timeout
        } else if status.rxphe() != 0
            || status.rxfce() != 0
            || status.rxfsl() != 0
            || status.rxsto() != 0
        {
            RxEvent::Error
        } else {
            return Ok(None);
        };
        self.clear_events()?;
        Ok(Some(event))
    }

    fn clear_events(&mut self) -> Result<(), Fault> {
        self.dw
            .ll()
            .sys_status()
            .write(|w| {
                w.txfrb(1)
                    .txprs(1)
                    .txphs(1)
                    .txfrs(1)
                    .rxprd(1)
                    .rxsfdd(1)
                    .ciadone(1)
                    .rxphd(1)
                    .rxphe(1)
                    .rxfr(1)
                    .rxfcg(1)
                    .rxfce(1)
                    .rxfsl(1)
                    .rxfto(1)
                    .ciaerr(1)
                    .rxpto(1)
                    .rxsto(1)
                    .hpdwarn(1)
                    .arfe(1)
            })
            .map_err(|_| Fault)
    }

    fn set_timeout(&mut self, timeout_us: Option<u32>) -> Result<(), Fault> {
        if timeout_us == self.timeout_us {
            return Ok(());
        }
        if let Some(us) = timeout_us {
            // The unit of the register is 1.026 us.
            self.dw
                .ll()
                .rx_fwto()
                .write(|w| w.value(us))
                .map_err(|_| Fault)?;
        }
        self.dw
            .ll()
            .sys_cfg()
            .modify(|_, w| w.rxwtoe(timeout_us.is_some() as u8))
            .map_err(|_| Fault)?;
        self.timeout_us = timeout_us;
        Ok(())
    }
}

impl<SPI: SpiDevice> Radio for Dw3000Radio<SPI> {
    type Error = Fault;

    fn listen(&mut self) -> Result<(), Fault> {
        self.dw.force_idle().map_err(|_| Fault)?;
        self.clear_events()?;
        self.set_timeout(None)?;
        self.dw.fast_cmd(FastCommand::CMD_RX).map_err(|_| Fault)
    }

    fn send(
        &mut self,
        frame: &[u8],
        at: Option<u64>,
        response_timeout_us: Option<u32>,
    ) -> Result<bool, Fault> {
        self.dw.force_idle().map_err(|_| Fault)?;
        self.clear_events()?;
        self.set_timeout(response_timeout_us)?;

        self.dw
            .ll()
            .tx_buffer()
            .write(|w| {
                w.data()[..frame.len()].copy_from_slice(frame);
                w
            })
            .map_err(|_| Fault)?;
        let config = self.config;
        self.dw
            .ll()
            .tx_fctrl()
            .write(|w| {
                // The length includes the 2-byte check sequence of the chip.
                w.txflen(frame.len() as u16 + 2)
                    .txbr(config.bitrate as u8)
                    .tr(1)
                    .txb_offset(0)
                    .txpsr(config.preamble_length as u8)
                    .fine_plen(0)
            })
            .map_err(|_| Fault)?;

        match at {
            None => self
                .dw
                .fast_cmd(FastCommand::CMD_TX_W4R)
                .map_err(|_| Fault)?,
            Some(at) => {
                self.dw
                    .ll()
                    .dx_time()
                    .write(|w| w.value((at >> 8) as u32))
                    .map_err(|_| Fault)?;
                self.dw
                    .fast_cmd(FastCommand::CMD_DTX_W4R)
                    .map_err(|_| Fault)?;
                // The chip sets the flag if the start time is less than a
                // half period of its clock in the future, that is, in the
                // past. The state shows a transmission that did not start
                // for a different cause.
                let warned = self
                    .dw
                    .ll()
                    .sys_status()
                    .read()
                    .map_err(|_| Fault)?
                    .hpdwarn()
                    != 0;
                let state = self.dw.ll().sys_state().read().map_err(|_| Fault)?;
                let stopped = state.pmsc_state() == PMSC_STATE_TX_ERROR
                    && state.tx_state() == 0
                    && state.rx_state() == 0;
                if warned || stopped {
                    self.dw.force_idle().map_err(|_| Fault)?;
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }

    fn tx_time(&mut self) -> Result<u64, Fault> {
        Ok(self.dw.ll().tx_time().read().map_err(|_| Fault)?.tx_stamp())
    }

    fn clock_offset(&mut self) -> Result<i32, Fault> {
        // A signed number of 13 bits.
        let raw = self
            .dw
            .ll()
            .cia_diag_0()
            .read()
            .map_err(|_| Fault)?
            .coe_ppm();
        Ok(((raw << 3) as i16 >> 3) as i32)
    }

    fn diagnostics(&mut self) -> Result<Diagnostics, Fault> {
        let ll = self.dw.ll();
        Ok(Diagnostics {
            cir_power: ll.ip_diag_1().read().map_err(|_| Fault)?.ip_carea(),
            accum_count: ll.ip_diag_12().read().map_err(|_| Fault)?.ip_nacc(),
            first_path_amp: [
                ll.ip_diag_2().read().map_err(|_| Fault)?.ip_fp1m(),
                ll.ip_diag_3().read().map_err(|_| Fault)?.ip_fp2m(),
                ll.ip_diag_4().read().map_err(|_| Fault)?.ip_fp3m(),
            ],
            dgc_decision: ll.dgc_dbg().read().map_err(|_| Fault)?.dgc_decision(),
        })
    }
}
