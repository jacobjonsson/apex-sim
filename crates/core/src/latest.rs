//! A latest-value buffer between two threads (docs/ARCHITECTURE.md, rule
//! 6): one thread publishes its newest value, the other takes the newest
//! whenever it wants one. Neither ever waits for the other, and a reader
//! always gets the latest value published before it reads (none is
//! dropped because the other side was busy).
//!
//! The physics thread hands the renderer its snapshot and the audio
//! thread its sound frame through one each (`tools/drive`); a new
//! consumer thread uses one too.
//!
//! A triple buffer (the `triple_buffer` crate): three copies of the
//! value, swapped by one atomic index. The writer fills its own copy and
//! swaps it in; the reader swaps out the newest. Each side owns its half
//! (`&mut` to use it), so a half lives on its thread, not behind a shared
//! reference.

// Run every step, frame or audio buffer: no Arc, Mutex, RefCell or HashMap.
#![deny(clippy::disallowed_types)]

use std::fmt;

/// A latest-value buffer holding `initial`: its writer half (one thread
/// publishes) and its reader half (another reads).
pub fn latest<T: Clone + Send>(initial: &T) -> (LatestWriter<T>, LatestReader<T>) {
    let (input, output) = triple_buffer::triple_buffer(initial);
    (LatestWriter(input), LatestReader(output))
}

/// The publishing half of a [`latest`] buffer.
pub struct LatestWriter<T: Send>(triple_buffer::Input<T>);

impl<T: Clone + Send> LatestWriter<T> {
    /// Publish `value`: the reader's next read sees it. Never waits.
    pub fn publish(&mut self, value: &T) {
        self.0.input_buffer_mut().clone_from(value);
        self.0.publish();
    }
}

/// The reading half of a [`latest`] buffer.
pub struct LatestReader<T: Send>(triple_buffer::Output<T>);

impl<T: Send> LatestReader<T> {
    /// The latest value published (the initial one before any). Never
    /// waits.
    pub fn read(&mut self) -> &T {
        self.0.read()
    }
}

impl<T: Send> fmt::Debug for LatestWriter<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("LatestWriter")
    }
}

impl<T: Send> fmt::Debug for LatestReader<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("LatestReader")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
    use std::thread;

    /// About the render snapshot's size: 128 words, each the publish's
    /// number, so a value mixed from two publishes shows.
    type Frame = [u64; 128];

    #[test]
    fn a_reader_sees_the_initial_value_then_the_latest_published() {
        let (mut w, mut r) = latest(&7u32);
        assert_eq!(*r.read(), 7);
        w.publish(&1);
        w.publish(&2);
        w.publish(&3);
        assert_eq!(*r.read(), 3);
        assert_eq!(*r.read(), 3);
        w.publish(&4);
        assert_eq!(*r.read(), 4);
    }

    /// Both sides hammer the buffer at once: every read is one whole
    /// publish (never torn), never older than the last read, and once
    /// the writer is done the reader has its last value. The writer goes
    /// on past its 200,000 publishes until the reader has seen a few
    /// while they were being made: on a busy machine the reader's thread
    /// may not run at all during the first 200,000.
    #[test]
    fn hammered_from_both_sides_nothing_is_torn_or_goes_back() {
        const PUBLISHES: u64 = 200_000;
        const FRESH: u64 = 3;
        let (mut w, mut r) = latest(&[0u64; 128]);
        let done = AtomicBool::new(false);
        let (seen, published) = (AtomicU64::new(0), AtomicU64::new(0));
        thread::scope(|s| {
            s.spawn(|| {
                let mut frame: Frame = [0; 128];
                let mut n = 0;
                while n < PUBLISHES || (seen.load(Ordering::Relaxed) < FRESH && n < 100 * PUBLISHES) {
                    n += 1;
                    frame.fill(n);
                    w.publish(&frame);
                }
                published.store(n, Ordering::Relaxed);
                done.store(true, Ordering::Release);
            });
            let (mut last, mut reads, mut fresh) = (0u64, 0u64, 0u64);
            loop {
                let finished = done.load(Ordering::Acquire);
                let f = r.read();
                let n = f[0];
                assert!(f.iter().all(|&v| v == n), "read {reads}: torn, {n} and {:?}", f.iter().find(|&&v| v != n));
                assert!(n >= last, "read {reads}: {n} after {last}");
                if n > last && !finished {
                    fresh += 1;
                    seen.store(fresh, Ordering::Relaxed);
                }
                (last, reads) = (n, reads + 1);
                if finished {
                    break;
                }
            }
            assert_eq!(last, published.load(Ordering::Relaxed), "the last publish is read after the writer is done");
            assert!(fresh >= FRESH, "the reader saw publishes while they were being made ({reads} reads)");
        });
    }
}
