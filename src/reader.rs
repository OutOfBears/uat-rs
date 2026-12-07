//! Decode straight from any [`std::io::Read`] source

use std::collections::VecDeque;
use std::io::{self, Read};

use crate::{Demodulator, Frame, Stats};

const CHUNK: usize = 1 << 19;

pub struct Frames<R> {
    reader: R,
    demod: Demodulator,
    buf: Vec<u8>,
    queue: VecDeque<Frame>,
    done: bool,
}

/// Iterate over the frames in `reader`, which must yield `rtl_sdr`-format
/// samples (interleaved unsigned 8-bit I/Q at 2.083334 MS/s).
///
/// ```
/// use std::io::Cursor;
///
/// let iq: Vec<u8> = vec![127; 4096];
/// let frames = uat_rs::read_frames(Cursor::new(iq)).collect::<std::io::Result<Vec<_>>>()?;
/// assert!(frames.is_empty());
/// # Ok::<(), std::io::Error>(())
/// ```
pub fn read_frames<R: Read>(reader: R) -> Frames<R> {
    Demodulator::new().frames(reader)
}

impl Demodulator {
    pub fn frames<R: Read>(self, reader: R) -> Frames<R> {
        Frames {
            reader,
            demod: self,
            buf: vec![0; CHUNK],
            queue: VecDeque::new(),
            done: false,
        }
    }
}

impl<R> Frames<R> {
    pub fn stats(&self) -> Stats {
        self.demod.stats()
    }

    pub fn into_inner(self) -> (R, Demodulator) {
        (self.reader, self.demod)
    }
}

impl<R: Read> Iterator for Frames<R> {
    type Item = io::Result<Frame>;

    fn next(&mut self) -> Option<Self::Item> {
        loop {
            if let Some(frame) = self.queue.pop_front() {
                return Some(Ok(frame));
            }
            if self.done {
                return None;
            }
            match self.reader.read(&mut self.buf) {
                Ok(0) => {
                    self.done = true;
                    self.queue.extend(self.demod.finish());
                }
                Ok(n) => self.queue.extend(self.demod.feed_u8(&self.buf[..n])),
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => {
                    self.done = true;
                    return Some(Err(e));
                }
            }
        }
    }
}
