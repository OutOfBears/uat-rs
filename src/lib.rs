//! UAT (978 MHz) decoder for 8-bit IQ from an RTL-SDR
//!
//! ```no_run
//! use uat_rs::{Demodulator, FrameKind, downlink, uplink};
//! use std::io::Read;
//!
//! let mut demod = Demodulator::new();
//! let mut buf = vec![0u8; 1 << 19];
//! let mut input = std::io::stdin();
//! while let Ok(n @ 1..) = input.read(&mut buf) {
//!     for frame in demod.feed_u8(&buf[..n]) {
//!         match frame.kind {
//!             FrameKind::Uplink => println!("{:?}", uplink::decode(&frame.payload)),
//!             _ => println!("{:?}", downlink::decode(&frame.payload)),
//!         }
//!     }
//! }
//! demod.finish();
//! ```

pub mod demod;
pub mod downlink;
pub mod reader;
pub mod rs;
pub mod synth;
pub mod uplink;

pub use demod::{Demodulator, Frame, FrameKind, Iq, Stats};
pub use reader::{Frames, read_frames};

pub const SYNC_DOWN: u64 = 0xEACDDA4E2;
pub const SYNC_UP: u64 = 0x153225B1D;

pub const SYNC_BITS: usize = 36;
pub const MAX_SYNC_ERRORS: u32 = 4;

pub const SAMPLE_RATE: u32 = 2_083_334;

pub const LONG_BITS: usize = 384;
pub const BASIC_BITS: usize = 240;
pub const UPLINK_BITS: usize = 4416;

#[cfg(test)]
mod tests;
