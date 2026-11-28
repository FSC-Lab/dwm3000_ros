//! Two-way ranging between DWM3000 modules and the serial protocol to the
//! host computer.
//!
//! The crate has no dependency on the hardware. The firmware gives it a
//! [`twr::Radio`] and the bytes of the serial port; the tests give it a
//! simulated radio.
#![cfg_attr(not(test), no_std)]

pub mod air;
pub mod proto;
pub mod twr;
pub mod wire;
