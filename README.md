<h1 align="center">
	uat-rs
</h1>

<div align="center">

[![Version](https://img.shields.io/crates/v/uat-rs.svg?style=flat-square)](https://github.com/outofbears/uat-rs/releases)
[![License](https://img.shields.io/github/license/outofbears/uat-rs.svg?style=flat-square)](https://github.com/outofbears/uat-rs/blob/main/LICENSE.md)
[![Stars](https://img.shields.io/github/stars/outofbears/uat-rs.svg?style=flat-square)](https://github.com/outofbears/uat-rs/stargazers)
[![Forks](https://img.shields.io/github/forks/outofbears/uat-rs.svg?style=flat-square)](https://github.com/outofbears/uat-rs/network/members)
[![Watchers](https://img.shields.io/github/watchers/outofbears/uat-rs.svg?style=flat-square)](https://github.com/outofbears/uat-rs/watchers)
[![Issues](https://img.shields.io/github/issues/outofbears/uat-rs.svg?style=flat-square)](https://github.com/outofbears/uat-rs/issues)
[![Pull Requests](https://img.shields.io/github/issues-pr/outofbears/uat-rs.svg?style=flat-square)](https://github.com/outofbears/uat-rs/pulls)
[![Last Commit](https://img.shields.io/github/last-commit/outofbears/uat-rs.svg?style=flat-square)](https://github.com/outofbears/uat-rs/commits/main)


</div>

<br />

`uat-rs` is a Rust library for decoding **UAT (Universal Access Transceiver)** broadcasts on 978 MHz from raw RTL-SDR samples.

It takes the 8-bit IQ stream that `rtl_sdr` writes and returns error-corrected frames: aircraft position reports (ADS-B, TIS-B, ADS-R) and ground-station weather broadcasts (FIS-B). It is receive-only.


## ✨ Features

- Streaming demodulator: feed samples in chunks of any size
- Reads from any `std::io::Read`: `Cursor`, `&[u8]`, files, stdin
- Reads `rtl_sdr` output directly (interleaved unsigned 8-bit I/Q at 2.083334 MS/s)
- Reed-Solomon error correction for all three UAT frame types
- Tolerates tuning offsets and up to 4 bit errors in the sync word
- Decodes:
  - Basic and long downlink frames (aircraft, TIS-B, ADS-R)
  - Address, position, altitude (barometric or geometric), ground speed, track, vertical rate
  - Callsign or squawk, emitter category, emergency state
  - Uplink (FIS-B) frames: ground station position and the products it carries
  - Text products (METAR, TAF, PIREP) in DLAC encoding
- Signal synthesis helpers for testing without a radio

## 📦 Installation

```toml
[dependencies]
uat-rs = "0.1.0"
```


## 🚀 Quick start

### Decode live from an RTL-SDR

```sh
rtl_sdr -f 978000000 -s 2083334 -g 48 - | cargo run --release --example live
```

```rust
use uat_rs::{downlink, read_frames, uplink, FrameKind};

fn main() -> std::io::Result<()> {
    for frame in read_frames(std::io::stdin().lock()) {
        let frame = frame?;
        match frame.kind {
            FrameKind::Uplink => {
                let Some(u) = uplink::decode(&frame.payload) else { continue };
                println!("FIS-B station {:?}, products {:?}", u.position, u.products);
                for text in &u.texts {
                    println!("  {text}");
                }
            }
            _ => {
                let Some(m) = downlink::decode(&frame.payload) else { continue };
                let call = m.mode_status.as_ref().and_then(|s| s.callsign.as_deref());
                println!(
                    "{:06X} {:<8} alt {:?} pos {:?} [RS fixed {}]",
                    m.address,
                    call.unwrap_or(""),
                    m.altitude.map(|a| a.feet),
                    m.position,
                    frame.errors
                );
            }
        }
    }
    Ok(())
}
```

### Decode a recording

```sh
rtl_sdr -f 978000000 -s 2083334 -g 48 -n 187500000 capture.iq   # about 90 seconds
```

```rust
let file = std::io::BufReader::new(std::fs::File::open("capture.iq")?);
let frames: Vec<uat_rs::Frame> = uat_rs::read_frames(file).collect::<std::io::Result<_>>()?;
println!("{} frames", frames.len());
```

### Decode bytes already in memory

`read_frames` takes any `std::io::Read`, so a `Cursor` (or a plain `&[u8]`) works too:

```rust
use std::io::Cursor;

let mut frames = uat_rs::read_frames(Cursor::new(&bytes));
for frame in frames.by_ref() {
    let frame = frame?;
    println!("{:?} at {:.3} s", frame.kind, frame.seconds());
}
println!("{:?}", frames.stats());
```

To feed samples yourself instead (for example from a callback-based SDR driver), call `Demodulator::feed_u8` or `Demodulator::feed` with each chunk and `Demodulator::finish` at the end.


## 📐 What you get

The `Demodulator` returns a `Frame` for every transmission that passes error correction:

* `kind`: `Basic` (18-byte payload), `Long` (34 bytes) or `Uplink` (432 bytes)
* `payload`: the corrected bytes, parity removed
* `errors`: how many byte errors Reed-Solomon fixed
* `sample` / `seconds()`: where the frame started in the stream

Pass the payload to `downlink::decode` or `uplink::decode` for the fields. Fields the transmitter did not send come back as `None`.

Lower-level pieces are public too: `rs` (Reed-Solomon over GF(256)), `synth` (frame building and CPFSK modulation for tests), and the `Stats` counters (sync hits, frames, rejections).


## 🛠️ Common use cases

* Show nearby general-aviation traffic that broadcasts on 978 MHz instead of 1090 MHz
* Read FIS-B weather text (METARs and TAFs) straight from ground stations
* Feed a map, TUI or logging tool with decoded aircraft
* Measure reception: corrected-error counts show signal quality per frame



## 📚 Sources

* [flightaware/dump978](https://github.com/flightaware/dump978): FlightAware's C++ UAT decoder
* [mutability/dump978](https://github.com/mutability/dump978): the original dump978, now archived
* [rand-projects/fisb-978](https://github.com/rand-projects/fisb-978): FIS-B decoding in Python
* [Osmocom rtl-sdr](https://osmocom.org/projects/rtl-sdr/wiki): the `rtl_sdr` tool that produces the input samples


## 💖 Contribution

uat-rs was developed by [@Bear](https://github.com/OutOfBears)

## 📝 License

This project is licensed under the MIT License - see the [`LICENSE`](LICENSE.md) file for details.
