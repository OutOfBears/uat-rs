//! Signal synthesis for tests and loopback checks: builds on-air frames and
//! modulates them as CPFSK at 2 samples per bit

use crate::{Iq, SAMPLE_RATE, SYNC_BITS, SYNC_DOWN, SYNC_UP, rs};

pub const DEVIATION_HZ: f64 = 312_500.0;

pub fn word_bits(word: u64, nbits: usize) -> Vec<u8> {
    (0..nbits)
        .map(|i| ((word >> (nbits - 1 - i)) & 1) as u8)
        .collect()
}

pub fn bytes_bits(bytes: &[u8]) -> Vec<u8> {
    bytes
        .iter()
        .flat_map(|&b| (0..8).map(move |i| (b >> (7 - i)) & 1))
        .collect()
}

pub fn downlink_bits(payload: &[u8]) -> Vec<u8> {
    let nroots = if payload.len() == 18 { 12 } else { 14 };
    let mut bits = word_bits(SYNC_DOWN, SYNC_BITS);
    bits.extend(bytes_bits(&rs::encode(payload, nroots)));
    bits
}

pub fn uplink_bits(payload: &[u8; 432]) -> Vec<u8> {
    let mut air = [0u8; 552];

    for blk in 0..6 {
        let cw = rs::encode(&payload[blk * 72..(blk + 1) * 72], 20);

        for (i, &v) in cw.iter().enumerate() {
            air[i * 6 + blk] = v;
        }
    }

    let mut bits = word_bits(SYNC_UP, SYNC_BITS);
    bits.extend(bytes_bits(&air));
    bits
}

pub fn modulate(bits: &[u8], offset_hz: f64) -> Vec<Iq> {
    let mut phase = 0.0f64;
    let mut out = Vec::with_capacity(bits.len() * 2);

    for &bit in bits {
        let f = if bit != 0 {
            DEVIATION_HZ
        } else {
            -DEVIATION_HZ
        } + offset_hz;
        for _ in 0..2 {
            phase += 2.0 * std::f64::consts::PI * f / SAMPLE_RATE as f64;
            out.push(Iq::new(phase.cos() as f32, phase.sin() as f32));
        }
    }

    out
}

pub fn to_u8(samples: &[Iq], scale: f32) -> Vec<u8> {
    let q = |v: f32| (v * scale + 127.5).round().clamp(0.0, 255.0) as u8;
    samples.iter().flat_map(|s| [q(s.re), q(s.im)]).collect()
}
