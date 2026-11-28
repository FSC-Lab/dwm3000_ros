//! Firmware of the ESP32 + DWM3000 ranging module (Makerfabs ESP32 UWB
//! DW3000).
//!
//! The module listens on the radio and answers the polls of other modules.
//! When the host sends a range request on the serial port, the module does
//! one two-way ranging exchange and sends the report. `uwb-twr` holds the
//! ranging and the serial protocol; this crate connects it to the hardware.
//!
//! The serial port carries only frames of the protocol. The firmware prints
//! no text, because text would damage the frames.
//!
//! Build-time settings (environment variables):
//!
//! - `UWB_ADDRESS` (necessary): address of the module, for example `0x10`.
//! - `UWB_ANTENNA_DELAY`: antenna delay [DW3000 time units], default 16385.
#![no_std]
#![no_main]

mod radio;

use embedded_hal_bus::spi::ExclusiveDevice;
use esp_hal::clock::CpuClock;
use esp_hal::delay::Delay;
use esp_hal::gpio::{DriveMode, Level, Output, OutputConfig};
use esp_hal::spi::master::{Config as SpiConfig, Spi};
use esp_hal::spi::Mode;
use esp_hal::time::{Instant, Rate};
use esp_hal::uart::{Config as UartConfig, Uart};
use esp_hal::Blocking;
use uwb_twr::proto::{RangeReport, RangeRequest, RADIO_BUS_FAULT, RADIO_OK};
use uwb_twr::twr::{Config, Node, Radio};
use uwb_twr::wire::{Deframer, MAX_FRAME, TYPE_RANGE_REQUEST};

use crate::radio::Dw3000Radio;

esp_bootloader_esp_idf::esp_app_desc!();

const FIRMWARE_VERSION: u32 = 1;
const BAUD: u32 = 115_200;
const ADDRESS: u16 = parse_u16(env!(
    "UWB_ADDRESS",
    "set UWB_ADDRESS to the address of the module, for example UWB_ADDRESS=0x10"
));
const ANTENNA_DELAY: u16 = match option_env!("UWB_ANTENNA_DELAY") {
    Some(text) => parse_u16(text),
    None => 16385,
};
/// Time from the reception of a frame to the transmission of its answer.
const REPLY_DELAY_US: u32 = 3000;
const STATUS_PERIOD_US: u64 = 1_000_000;
/// The module starts again after this time without a working radio. In this
/// time its status frames tell the host about the failure.
const RADIO_RETRY_US: u64 = 5_000_000;
/// The chip accepts 7 MHz before its set-up and 38 MHz after it.
const SPI_SETUP_MHZ: u32 = 2;
const SPI_RUN_MHZ: u32 = 8;
/// The lights show the address: the number of flashes in a group is the
/// first hexadecimal digit of the address (`0x10` 1 flash, `0x20` 2 flashes).
const LIGHT_FLASHES: u64 = ((ADDRESS >> 4) & 0xF) as u64;
const LIGHT_STEP_US: u64 = 250_000;
const LIGHT_ON_US: u64 = 100_000;
/// Number of steps without a flash between two groups.
const LIGHT_PAUSE_STEPS: u64 = 4;

/// The state of the lights at a time.
fn lights_on(now_us: u64) -> bool {
    let phase = now_us % ((LIGHT_FLASHES + LIGHT_PAUSE_STEPS) * LIGHT_STEP_US);
    phase / LIGHT_STEP_US < LIGHT_FLASHES && phase % LIGHT_STEP_US < LIGHT_ON_US
}

/// Reads a decimal or `0x` hexadecimal number at compile time.
const fn parse_u16(text: &str) -> u16 {
    let bytes = text.as_bytes();
    let (radix, mut i) = if bytes.len() > 2 && bytes[0] == b'0' && (bytes[1] | 0x20) == b'x' {
        (16, 2)
    } else {
        (10, 0)
    };
    assert!(i < bytes.len(), "the number is empty");
    let mut value: u32 = 0;
    while i < bytes.len() {
        let digit = match bytes[i] {
            c @ b'0'..=b'9' => c - b'0',
            c @ (b'a'..=b'f' | b'A'..=b'F') => (c | 0x20) - b'a' + 10,
            _ => panic!("the number has a character that is not a digit"),
        } as u32;
        assert!(digit < radix, "the number has a digit of a different radix");
        value = value * radix + digit;
        assert!(value <= 0xFFFF, "the number is too large");
        i += 1;
    }
    value as u16
}

/// A panic starts the module again; the host sees a new status frame.
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    esp_hal::system::software_reset()
}

fn spi_config(mhz: u32) -> SpiConfig {
    SpiConfig::default()
        .with_frequency(Rate::from_mhz(mhz))
        .with_mode(Mode::_0)
}

fn write_all(uart: &mut Uart<'_, Blocking>, mut data: &[u8]) {
    while !data.is_empty() {
        match uart.write(data) {
            Ok(written) => data = &data[written..],
            Err(_) => return,
        }
    }
}

/// Sends the frame of a report with its send time.
fn send_report(uart: &mut Uart<'_, Blocking>, mut report: RangeReport) {
    let mut frame = [0u8; MAX_FRAME];
    report.send_time_us = now_us();
    let len = report.encode(&mut frame);
    write_all(uart, &frame[..len]);
}

fn now_us() -> u64 {
    Instant::now().duration_since_epoch().as_micros()
}

#[esp_hal::main]
fn main() -> ! {
    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    let delay = Delay::new();

    let mut uart = Uart::new(peripherals.UART0, UartConfig::default().with_baudrate(BAUD))
        .unwrap()
        .with_tx(peripherals.GPIO1)
        .with_rx(peripherals.GPIO3);

    // The reset line of the DW3000 must not be driven high.
    let mut reset = Output::new(
        peripherals.GPIO27,
        Level::Low,
        OutputConfig::default().with_drive_mode(DriveMode::OpenDrain),
    );
    delay.delay_millis(2);
    reset.set_high();
    delay.delay_millis(5);

    let spi = Spi::new(peripherals.SPI2, spi_config(SPI_SETUP_MHZ))
        .unwrap()
        .with_sck(peripherals.GPIO18)
        .with_mosi(peripherals.GPIO23)
        .with_miso(peripherals.GPIO19);
    let chip_select = Output::new(peripherals.GPIO4, Level::High, OutputConfig::default());
    let spi = ExclusiveDevice::new(spi, chip_select, delay).unwrap();

    let mut node = Node::new(Config {
        address: ADDRESS,
        firmware_version: FIRMWARE_VERSION,
        tx_antenna_delay: ANTENNA_DELAY,
        rx_antenna_delay: ANTENNA_DELAY,
        reply_delay_us: REPLY_DELAY_US,
    });
    let mut radio_fault = RADIO_OK;
    let mut radio = match Dw3000Radio::new(spi, ANTENNA_DELAY, REPLY_DELAY_US / 2, delay) {
        Ok(radio) => Some(radio),
        Err(fault) => {
            radio_fault = fault;
            None
        }
    };
    if let Some(active) = radio.as_mut() {
        let fast = active
            .bus()
            .bus_mut()
            .apply_config(&spi_config(SPI_RUN_MHZ))
            .is_ok();
        if !fast || active.listen().is_err() {
            radio_fault = RADIO_BUS_FAULT;
            radio = None;
        }
    }
    let mut radio_lost_us = None;
    let mut deframer = Deframer::new();
    let mut next_status_us = 0;
    let mut lights_are_on = false;

    loop {
        let now = now_us();

        if radio.is_none() && now - *radio_lost_us.get_or_insert(now) > RADIO_RETRY_US {
            esp_hal::system::software_reset();
        }

        if let Some(active) = radio.as_mut() {
            let mut rx = [0u8; radio::MAX_RX];
            let result = match active.poll(&mut rx) {
                Ok(Some(event)) => node.on_event(active, event.as_event(&rx), now),
                Ok(None) => node.on_tick(active, now),
                Err(error) => Err(error),
            };
            match result {
                Ok(Some(report)) => send_report(&mut uart, report),
                Ok(None) => {}
                // A failure of the bus: the status shows it to the host.
                Err(_) => {
                    radio_fault = RADIO_BUS_FAULT;
                    radio = None;
                }
            }
        }

        // A change of the lights waits for the end of an exchange.
        let lights = lights_on(now);
        if lights != lights_are_on && !node.busy() {
            if let Some(active) = radio.as_mut() {
                lights_are_on = lights;
                if active.set_lights(lights).is_err() {
                    radio_fault = RADIO_BUS_FAULT;
                    radio = None;
                }
            }
        }

        let mut byte = [0u8; 1];
        while uart.read_ready() {
            if uart.read(&mut byte).is_err() {
                break;
            }
            let request = match deframer.push(byte[0]) {
                Some(f) if f.kind == TYPE_RANGE_REQUEST => RangeRequest::decode(f.payload),
                _ => None,
            };
            if let (Some(request), Some(active)) = (request, radio.as_mut()) {
                match node.start(active, &request, now_us()) {
                    Ok(Some(report)) => send_report(&mut uart, report),
                    Ok(None) => {}
                    Err(_) => {
                        radio_fault = RADIO_BUS_FAULT;
                        radio = None;
                    }
                }
            }
        }

        // The status waits for the end of an exchange, because the time to
        // send it would make the answer of this module late.
        if now >= next_status_us && (!node.busy() || radio.is_none()) {
            next_status_us = now + STATUS_PERIOD_US;
            let mut frame = [0u8; MAX_FRAME];
            let mut status = node.status(radio.is_some(), deframer.bad_frames);
            status.radio_fault = radio_fault;
            status.send_time_us = now_us();
            let len = status.encode(&mut frame);
            write_all(&mut uart, &frame[..len]);
        }
    }
}
