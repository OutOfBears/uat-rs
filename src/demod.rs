//! Demodulation: IQ samples -> FM discriminator -> sync search -> bit slicing
//! -> Reed-Solomon correction -> raw frame payloads.

use crate::rs;
use crate::{
    BASIC_BITS, LONG_BITS, MAX_SYNC_ERRORS, SAMPLE_RATE, SYNC_BITS, SYNC_DOWN, SYNC_UP, UPLINK_BITS,
};

const SYNC_MASK: u64 = (1 << SYNC_BITS) - 1;
const LOOKAHEAD: usize = 2 * UPLINK_BITS + 2;
const DEDUPE_SAMPLES: u64 = 6;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Iq {
    pub re: f32,
    pub im: f32,
}

impl Iq {
    pub const fn new(re: f32, im: f32) -> Self {
        Self { re, im }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameKind {
    Basic,
    Long,
    Uplink,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Frame {
    pub kind: FrameKind,
    pub payload: Vec<u8>,
    pub errors: usize,
    pub sample: u64,
}

impl Frame {
    pub fn seconds(&self) -> f64 {
        self.sample as f64 / SAMPLE_RATE as f64
    }

    pub fn is_uplink(&self) -> bool {
        self.kind == FrameKind::Uplink
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    pub samples: u64,
    pub sync: u64,
    pub downlink: u64,
    pub uplink: u64,
    pub rs_fail: u64,
}

/// Streaming UAT demodulator. Feed it samples in chunks of any size; call
/// [`Demodulator::finish`] at the end of the stream to flush the last frames.
#[derive(Debug, Default)]
pub struct Demodulator {
    prev: Option<Iq>,
    pending_byte: Option<u8>,
    soft: Vec<f32>,
    base: u64,
    next: u64,
    regs: [u64; 2],
    recent: Vec<u64>,
    last_tried: Option<u64>,
    stats: Stats,
}

impl Demodulator {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn stats(&self) -> Stats {
        self.stats
    }

    pub fn feed_u8(&mut self, raw: &[u8]) -> Vec<Frame> {
        let mut samples = Vec::with_capacity(raw.len() / 2 + 1);
        let mut rest = raw;

        if let Some(i) = self.pending_byte.take() {
            match rest.split_first() {
                Some((&q, tail)) => {
                    samples.push(u8_iq(i, q));
                    rest = tail;
                }
                None => {
                    self.pending_byte = Some(i);
                    return Vec::new();
                }
            }
        }

        let mut pairs = rest.chunks_exact(2);
        samples.extend(pairs.by_ref().map(|p| u8_iq(p[0], p[1])));

        if let [i] = pairs.remainder() {
            self.pending_byte = Some(*i);
        }

        self.feed(&samples)
    }

    pub fn feed(&mut self, samples: &[Iq]) -> Vec<Frame> {
        self.stats.samples += samples.len() as u64;

        for &x in samples {
            if let Some(p) = self.prev {
                let re = x.re * p.re + x.im * p.im;
                let im = x.im * p.re - x.re * p.im;

                self.soft.push(im.atan2(re));
            }

            self.prev = Some(x);
        }

        self.process(false)
    }

    pub fn finish(&mut self) -> Vec<Frame> {
        self.process(true)
    }

    fn process(&mut self, final_: bool) -> Vec<Frame> {
        let mut frames = Vec::new();
        let end = self.base + self.soft.len() as u64;

        while self.next < end {
            let t = self.next;
            if !final_ && t + (LOOKAHEAD as u64) > end {
                break;
            }

            let bit = (self.soft[(t - self.base) as usize] > 0.0) as u64;
            let reg = &mut self.regs[(t & 1) as usize];
            *reg = ((*reg << 1) | bit) & SYNC_MASK;

            let word = *reg;
            self.next += 1;

            let span = 2 * (SYNC_BITS as u64 - 1);
            if t < span {
                continue;
            }
            let start = t - span;
            let uplink = match (word ^ SYNC_DOWN).count_ones() {
                e if e <= MAX_SYNC_ERRORS => false,
                e if e >= SYNC_BITS as u32 - MAX_SYNC_ERRORS => true,
                _ => continue,
            };

            if self.last_tried.is_some_and(|l| start <= l)
                || self
                    .recent
                    .iter()
                    .any(|&r| r.abs_diff(start) < DEDUPE_SAMPLES)
            {
                continue;
            }

            self.stats.sync += 1;
            let mut candidates = vec![start];

            if start + 1 + span < end {
                let other = start + 1;
                if self.sync_score(other, uplink) > self.sync_score(start, uplink) {
                    candidates.insert(0, other);
                } else {
                    candidates.push(other);
                }
            }

            self.last_tried = candidates.iter().max().copied();
            match candidates
                .into_iter()
                .find_map(|s| self.try_frame(s, uplink))
            {
                Some(frame) => {
                    self.recent.push(frame.sample);
                    frames.push(frame);
                }
                None => self.stats.rs_fail += 1,
            }
        }

        self.trim();
        frames
    }

    fn trim(&mut self) {
        let keep_from = self.next.saturating_sub(2 * SYNC_BITS as u64);

        if keep_from > self.base {
            let drop = (keep_from - self.base) as usize;

            self.soft.drain(..drop);
            self.base = keep_from;
        }

        let base = self.base;
        self.recent.retain(|&r| r + 64 > base);
    }

    fn sync_score(&self, start: u64, uplink: bool) -> f32 {
        let at = (start - self.base) as usize;
        let expected = if uplink { SYNC_UP } else { SYNC_DOWN };

        (0..SYNC_BITS)
            .map(|j| {
                let v = self.soft[at + 2 * j];
                let term = if (expected >> (SYNC_BITS - 1 - j)) & 1 == 1 {
                    v
                } else {
                    -v
                };
                // Cap each bit so one wild sample from before the frame cannot win.
                term.min(1.2)
            })
            .sum()
    }

    fn slice(&self, start: u64, nbits: usize, uplink: bool) -> Option<Vec<u8>> {
        let at = (start - self.base) as usize;
        let expected = if uplink { SYNC_UP } else { SYNC_DOWN };

        let (mut hi, mut nhi, mut lo, mut nlo) = (0.0f32, 0, 0.0f32, 0);

        for j in 0..SYNC_BITS {
            let v = self.soft[at + 2 * j];

            if (expected >> (SYNC_BITS - 1 - j)) & 1 == 1 {
                hi += v;
                nhi += 1;
            } else {
                lo += v;
                nlo += 1;
            }
        }

        let centre = (hi / nhi as f32 + lo / nlo as f32) / 2.0;
        let data = at + 2 * SYNC_BITS;

        if data + 2 * (nbits - 1) >= self.soft.len() {
            return None;
        }

        let mut bytes = vec![0u8; nbits / 8];
        for i in 0..nbits {
            if self.soft[data + 2 * i] > centre {
                bytes[i / 8] |= 0x80 >> (i % 8);
            }
        }

        Some(bytes)
    }

    fn try_frame(&mut self, start: u64, uplink: bool) -> Option<Frame> {
        if uplink {
            let raw = self.slice(start, UPLINK_BITS, true)?;
            let mut payload = Vec::with_capacity(432);
            let mut errors = 0;

            for blk in 0..6 {
                let mut block: Vec<u8> = (0..92).map(|i| raw[i * 6 + blk]).collect();
                errors += rs::decode(&mut block, 20)?;
                payload.extend_from_slice(&block[..72]);
            }

            self.stats.uplink += 1;
            return Some(Frame {
                kind: FrameKind::Uplink,
                payload,
                errors,
                sample: start,
            });
        }

        let raw = self
            .slice(start, LONG_BITS, false)
            .or_else(|| self.slice(start, BASIC_BITS, false))?;

        if raw.len() >= 48 {
            let mut long = raw[..48].to_vec();

            if let Some(errors) = rs::decode(&mut long, 14)
                && long[0] >> 3 != 0
            {
                long.truncate(34);
                self.stats.downlink += 1;

                return Some(Frame {
                    kind: FrameKind::Long,
                    payload: long,
                    errors,
                    sample: start,
                });
            }
        }

        let mut basic = raw[..30].to_vec();
        match rs::decode(&mut basic, 12) {
            Some(errors) if basic[0] >> 3 == 0 => {
                basic.truncate(18);
                self.stats.downlink += 1;
                Some(Frame {
                    kind: FrameKind::Basic,
                    payload: basic,
                    errors,
                    sample: start,
                })
            }
            _ => None,
        }
    }
}

fn u8_iq(i: u8, q: u8) -> Iq {
    Iq::new(i as f32 - 127.5, q as f32 - 127.5)
}
