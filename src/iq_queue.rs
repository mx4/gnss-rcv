//! Sample queue between a live rtl-sdr reader thread (USB or `rtl_tcp`) and the
//! receiver, plus the rtl-sdr byte-to-I/Q conversion.

use rustfft::num_complex::Complex32;
use std::collections::VecDeque;
use std::sync::{Condvar, Mutex};

/// Convert rtl-sdr samples (interleaved unsigned 8-bit I, Q) to complex: one
/// output sample per byte pair.
pub fn rtlsdr_bytes_to_iq(bytes: &[u8]) -> impl Iterator<Item = Complex32> + '_ {
    bytes.as_chunks::<2>().0.iter().map(|&[i, q]| Complex32 {
        re: (i as f32 - 127.3) / 128.0,
        im: (q as f32 - 127.3) / 128.0,
    })
}

#[derive(Default)]
struct Inner {
    samples: VecDeque<Complex32>,
    num_total: usize,
    closed: bool,
}

/// Contiguous sample FIFO: reads are independent of how the source chunked the
/// stream.
#[derive(Default)]
pub struct IqQueue {
    inner: Mutex<Inner>,
    ready: Condvar,
}

impl IqQueue {
    /// Append a block of raw rtl-sdr bytes.
    pub fn push_rtlsdr_bytes(&self, bytes: &[u8]) {
        let mut q = self.inner.lock().unwrap();
        q.samples.extend(rtlsdr_bytes_to_iq(bytes));
        q.num_total += bytes.len() / 2;
        self.ready.notify_one();
    }

    /// Mark the end of the stream, waking a blocked `read`.
    pub fn close(&self) {
        self.inner.lock().unwrap().closed = true;
        self.ready.notify_one();
    }

    /// Take the next `num_samples`, blocking until they are available. `None`
    /// once the stream is closed with fewer than that left.
    pub fn read(&self, num_samples: usize) -> Option<Vec<Complex32>> {
        let q = self.inner.lock().unwrap();
        let mut q = self
            .ready
            .wait_while(q, |q| q.samples.len() < num_samples && !q.closed)
            .unwrap();
        if q.samples.len() < num_samples {
            return None;
        }
        Some(q.samples.drain(..num_samples).collect())
    }

    /// Samples waiting to be read.
    pub fn num_pending(&self) -> usize {
        self.inner.lock().unwrap().samples.len()
    }

    /// Samples received since the start.
    pub fn num_total(&self) -> usize {
        self.inner.lock().unwrap().num_total
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ramp(num_bytes: usize) -> Vec<u8> {
        (0..num_bytes).map(|i| (i % 251) as u8).collect()
    }

    #[test]
    fn converts_one_sample_per_byte_pair() {
        let iq: Vec<_> = rtlsdr_bytes_to_iq(&[0, 255, 127, 128]).collect();
        assert_eq!(iq.len(), 2);
        assert!((iq[0].re - -127.3 / 128.0).abs() < 1e-6);
        assert!((iq[0].im - 127.7 / 128.0).abs() < 1e-6);
        assert!(iq[1].norm() < 0.01);
    }

    /// The stream comes out gap-free whatever the block size, including reads
    /// spanning more than two blocks (2046-sample reads of 2036-sample blocks).
    #[test]
    fn reads_are_contiguous_across_blocks() {
        let bytes = ramp(2036 * 2 * 20);
        let expected: Vec<_> = rtlsdr_bytes_to_iq(&bytes).collect();
        for block_bytes in [500, 2036 * 2, 16384] {
            let q = IqQueue::default();
            for block in bytes.chunks(block_bytes) {
                q.push_rtlsdr_bytes(block);
            }
            q.close();
            assert_eq!(q.num_total(), expected.len());
            let mut got = vec![];
            while let Some(v) = q.read(2046) {
                assert_eq!(v.len(), 2046);
                got.extend(v);
            }
            assert_eq!(got.len(), expected.len() / 2046 * 2046);
            assert_eq!(got[..], expected[..got.len()]);
        }
    }

    #[test]
    fn close_wakes_a_blocked_read() {
        let q = IqQueue::default();
        std::thread::scope(|s| {
            let reader = s.spawn(|| q.read(10));
            q.push_rtlsdr_bytes(&ramp(8));
            q.close();
            assert!(reader.join().unwrap().is_none());
        });
    }
}
