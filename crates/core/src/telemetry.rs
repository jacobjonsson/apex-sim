//! Telemetry recording.
//!
//! Every subsystem exposes its internals as named, unit-tagged channels so
//! they can be logged, plotted and compared against real-world data. This is
//! the in-memory recorder; [`stream`] sends rows live to a plotter
//! (`tools/telemetry-plot`).

pub mod stream;

use std::io::{self, Write};
use std::sync::mpsc::{self, Receiver, SyncSender, TrySendError};
use std::thread;
use std::time::Duration;

#[derive(Debug, Clone, PartialEq)]
pub struct Channel {
    pub name: String,
    pub unit: String,
}

impl Channel {
    pub fn new(name: impl Into<String>, unit: impl Into<String>) -> Self {
        Self { name: name.into(), unit: unit.into() }
    }
}

/// Rows per chunk of a [`Recorder`]: 10 s of `drive`'s 100 Hz log. Not a
/// power of two: a row's values lie this many `f64`s apart, and a
/// power-of-two stride puts them all in the same few cache sets (1024
/// rows made `record` ~15x slower, 620 against 40 ns, APE-396).
pub const CHUNK_ROWS: usize = 1000;
/// Chunks a real-time recorder's pool keeps ready (each ~10 s of `drive`'s
/// log, ~0.8 MB): how long the refill thread may stall before the
/// recorder has to allocate one itself.
const POOL_DEPTH: usize = 2;
/// How often the refill thread looks for room in a full pool.
const REFILL_POLL: Duration = Duration::from_millis(100);

/// Sample storage in fixed-size column chunks: [`CHUNK_ROWS`] rows of every
/// channel per chunk, one channel after another, so a channel's samples
/// are contiguous within a chunk. Recording fills the last chunk, then
/// starts a new one. A chunk is never moved or copied, so growing costs
/// only the new chunk.
///
/// A real-time thread's recorder ([`Self::real_time`]) takes its new
/// chunks ready from a pool that a helper thread fills, so `record`
/// neither allocates nor copies. Other recorders ([`Self::new`],
/// [`Self::with_capacity`]) allocate a chunk when they need one.
#[derive(Debug)]
pub struct Recorder {
    channels: Vec<Channel>,
    /// `chunks[k][c * CHUNK_ROWS + r]` is channel `c` of row
    /// `k * CHUNK_ROWS + r`. Chunks past the last row are spares.
    chunks: Vec<Box<[f64]>>,
    rows: usize,
    pool: Option<ChunkPool>,
    /// Chunks a pooled recorder allocated itself because the pool was dry.
    pool_misses: u64,
}

impl Recorder {
    pub fn new(channels: Vec<Channel>) -> Self {
        Self::with_capacity(channels, 0)
    }

    /// A recorder with chunks for `rows` rows allocated now.
    pub fn with_capacity(channels: Vec<Channel>, rows: usize) -> Self {
        assert!(!channels.is_empty(), "a recorder needs at least one channel");
        let len = channels.len() * CHUNK_ROWS;
        let chunks = (0..rows.div_ceil(CHUNK_ROWS)).map(|_| vec![0.0; len].into_boxed_slice()).collect();
        Self { channels, chunks, rows: 0, pool: None, pool_misses: 0 }
    }

    /// A recorder for a real-time thread: `record` takes each new chunk
    /// ready from a pool that a helper thread (`telemetry chunks`) keeps
    /// filled, so it never allocates or copies. The list of chunks is
    /// sized for `rows` rows (16 bytes a chunk); past that it grows by
    /// copying the list, not the samples.
    ///
    /// If the pool is ever dry (the helper starved for ~20 s), the
    /// recorder allocates the chunk itself and counts it
    /// ([`Self::pool_misses`]): one allocation in that step, rather than a
    /// gap in the log that a replay of it would run through.
    pub fn real_time(channels: Vec<Channel>, rows: usize) -> io::Result<Self> {
        assert!(!channels.is_empty(), "a recorder needs at least one channel");
        let len = channels.len() * CHUNK_ROWS;
        let pool = ChunkPool::start(len)?;
        let mut chunks = Vec::with_capacity(rows.div_ceil(CHUNK_ROWS).max(1));
        chunks.push(mapped_chunk(len));
        Ok(Self { channels, chunks, rows: 0, pool: Some(pool), pool_misses: 0 })
    }

    pub fn channels(&self) -> &[Channel] {
        &self.channels
    }

    pub fn channel_index(&self, name: &str) -> Option<usize> {
        self.channels.iter().position(|c| c.name == name)
    }

    pub fn rows(&self) -> usize {
        self.rows
    }

    /// Chunks a [`Self::real_time`] recorder allocated on the recording
    /// thread because its pool was dry (0 for the others).
    pub fn pool_misses(&self) -> u64 {
        self.pool_misses
    }

    /// Append one row. `row` must have exactly one value per channel.
    pub fn record(&mut self, row: &[f64]) {
        assert_eq!(row.len(), self.channels.len(), "telemetry row width mismatch");
        let (k, r) = (self.rows / CHUNK_ROWS, self.rows % CHUNK_ROWS);
        if k == self.chunks.len() {
            self.add_chunk();
        }
        for (slot, &v) in self.chunks[k][r..].iter_mut().step_by(CHUNK_ROWS).zip(row) {
            *slot = v;
        }
        self.rows += 1;
    }

    /// The next chunk: from the pool if there is one, else allocated here.
    #[cold]
    fn add_chunk(&mut self) {
        let chunk = match self.pool.as_ref().and_then(ChunkPool::take) {
            Some(chunk) => chunk,
            None => {
                if self.pool.is_some() {
                    self.pool_misses += 1;
                }
                vec![0.0; self.channels.len() * CHUNK_ROWS].into_boxed_slice()
            }
        };
        self.chunks.push(chunk);
    }

    /// Channel `channel` of row `row`.
    pub fn value(&self, row: usize, channel: usize) -> f64 {
        assert!(row < self.rows, "row out of range");
        assert!(channel < self.channels.len(), "channel index out of range");
        self.chunks[row / CHUNK_ROWS][channel * CHUNK_ROWS + row % CHUNK_ROWS]
    }

    /// Row `i`'s values, one per channel.
    pub fn row(&self, i: usize) -> impl Iterator<Item = f64> + '_ {
        assert!(i < self.rows, "row out of range");
        self.chunks[i / CHUNK_ROWS][i % CHUNK_ROWS..].iter().step_by(CHUNK_ROWS).copied()
    }

    /// One channel's samples as contiguous slices, a chunk at a time.
    pub fn column_chunks(&self, index: usize) -> impl Iterator<Item = &[f64]> + '_ {
        assert!(index < self.channels.len(), "channel index out of range");
        let rows = self.rows;
        self.chunks[..rows.div_ceil(CHUNK_ROWS)].iter().enumerate().map(move |(k, chunk)| {
            let n = (rows - k * CHUNK_ROWS).min(CHUNK_ROWS);
            &chunk[index * CHUNK_ROWS..index * CHUNK_ROWS + n]
        })
    }

    pub fn column(&self, index: usize) -> impl Iterator<Item = f64> + '_ {
        self.column_chunks(index).flat_map(|s| s.iter().copied())
    }

    /// CSV with a `name [unit]` header row. Values use Rust's shortest
    /// round-trip float formatting, so nothing is lost.
    pub fn write_csv<W: Write>(&self, mut w: W) -> io::Result<()> {
        let header: Vec<String> =
            self.channels.iter().map(|c| format!("{} [{}]", c.name, c.unit)).collect();
        writeln!(w, "{}", header.join(","))?;
        for i in 0..self.rows {
            let mut first = true;
            for v in self.row(i) {
                if !first {
                    w.write_all(b",")?;
                }
                write!(w, "{v}")?;
                first = false;
            }
            w.write_all(b"\n")?;
        }
        w.flush()
    }
}

/// A chunk with every page written, so the recording thread's first touch
/// of it maps nothing (a zeroed allocation's pages are mapped on first
/// write).
fn mapped_chunk(len: usize) -> Box<[f64]> {
    vec![f64::NAN; len].into_boxed_slice()
}

/// Chunks made ready by a helper thread and handed over through a bounded
/// channel. The helper only ever `try_send`s, and sleeps while the pool is
/// full, so no sender ever waits on the channel and the recording
/// thread's `try_recv` is atomics only: no lock, no wake-up, no
/// allocation. The helper exits when the recorder (the receiver) is
/// dropped.
#[derive(Debug)]
struct ChunkPool {
    ready: Receiver<Box<[f64]>>,
}

impl ChunkPool {
    fn start(len: usize) -> io::Result<Self> {
        let (tx, ready) = mpsc::sync_channel(POOL_DEPTH);
        thread::Builder::new().name("telemetry chunks".into()).spawn(move || Self::refill(&tx, len))?;
        Ok(Self { ready })
    }

    fn refill(tx: &SyncSender<Box<[f64]>>, len: usize) {
        loop {
            let mut chunk = mapped_chunk(len);
            loop {
                match tx.try_send(chunk) {
                    Ok(()) => break,
                    Err(TrySendError::Full(c)) => {
                        chunk = c;
                        thread::sleep(REFILL_POLL);
                    }
                    Err(TrySendError::Disconnected(_)) => return,
                }
            }
        }
    }

    fn take(&self) -> Option<Box<[f64]>> {
        self.ready.try_recv().ok()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    fn sample() -> Recorder {
        let mut r = Recorder::new(vec![Channel::new("t", "s"), Channel::new("fy", "N")]);
        r.record(&[0.0, 10.0]);
        r.record(&[0.001, -2.5]);
        r
    }

    #[test]
    fn columns_and_rows() {
        let r = sample();
        assert_eq!(r.rows(), 2);
        assert_eq!(r.channel_index("fy"), Some(1));
        assert_eq!(r.column(1).collect::<Vec<_>>(), vec![10.0, -2.5]);
        assert_eq!(r.row(1).collect::<Vec<_>>(), vec![0.001, -2.5]);
        assert_eq!(r.value(0, 1), 10.0);
    }

    #[test]
    fn csv_output() {
        let mut buf = Vec::new();
        sample().write_csv(&mut buf).unwrap();
        assert_eq!(String::from_utf8(buf).unwrap(), "t [s],fy [N]\n0,10\n0.001,-2.5\n");
    }

    #[test]
    #[should_panic(expected = "width mismatch")]
    fn rejects_wrong_width() {
        sample().record(&[1.0]);
    }

    fn channels(n: usize) -> Vec<Channel> {
        (0..n).map(|i| Channel::new(format!("ch{i}"), "-")).collect()
    }

    /// Row `i`, channel `c`: varied bits (signs, exponents, NaN, infinity,
    /// subnormals, -0) from a fixed hash, so any misplaced value shows.
    fn value(i: usize, c: usize) -> f64 {
        let mut x = (i as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ (c as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F);
        x ^= x >> 29;
        x = x.wrapping_mul(0xBF58_476D_1CE4_E5B9);
        x ^= x >> 32;
        match x % 16 {
            0 => f64::from_bits(x),
            1 => -0.0,
            2 => f64::from_bits(x >> 12),
            3 => f64::NAN,
            4 => f64::NEG_INFINITY,
            _ => (x % 1_000_000) as f64 * 1e-3 - 500.0,
        }
    }

    /// The row-major recorder's CSV writer (before APE-396), kept to show
    /// the column chunks write the same bytes.
    fn row_major_csv(channels: &[Channel], samples: &[f64]) -> Vec<u8> {
        let mut w = Vec::new();
        let header: Vec<String> = channels.iter().map(|c| format!("{} [{}]", c.name, c.unit)).collect();
        writeln!(w, "{}", header.join(",")).unwrap();
        for row in samples.chunks(channels.len()) {
            let mut first = true;
            for v in row {
                if !first {
                    w.write_all(b",").unwrap();
                }
                write!(w, "{v}").unwrap();
                first = false;
            }
            w.write_all(b"\n").unwrap();
        }
        w
    }

    /// Every way to make a recorder stores the same rows: columns, rows,
    /// values and the CSV's bytes match the row-major recorder's, across
    /// chunk boundaries.
    #[test]
    fn column_chunks_read_and_write_as_the_rows_went_in() {
        let width = 97;
        let n = 2 * CHUNK_ROWS + 5;
        let rows: Vec<Vec<f64>> = (0..n).map(|i| (0..width).map(|c| value(i, c)).collect()).collect();
        let expected = row_major_csv(&channels(width), &rows.concat());
        let recorders = [
            Recorder::new(channels(width)),
            Recorder::with_capacity(channels(width), 3 * CHUNK_ROWS + 1),
            Recorder::real_time(channels(width), 10).unwrap(),
        ];
        for mut rec in recorders {
            for row in &rows {
                rec.record(row);
            }
            assert_eq!(rec.rows(), n);
            for c in [0, 1, 50, width - 1] {
                let column: Vec<u64> = rec.column(c).map(f64::to_bits).collect();
                assert_eq!(column, rows.iter().map(|r| r[c].to_bits()).collect::<Vec<_>>());
                let lengths: Vec<usize> = rec.column_chunks(c).map(<[f64]>::len).collect();
                assert_eq!(lengths, [CHUNK_ROWS, CHUNK_ROWS, 5]);
            }
            for i in [0, CHUNK_ROWS - 1, CHUNK_ROWS, n - 1] {
                let row: Vec<u64> = rec.row(i).map(f64::to_bits).collect();
                assert_eq!(row, rows[i].iter().map(|v| v.to_bits()).collect::<Vec<_>>());
                assert_eq!(rec.value(i, 7).to_bits(), rows[i][7].to_bits());
            }
            let mut csv = Vec::new();
            rec.write_csv(&mut csv).unwrap();
            assert!(csv == expected, "the CSV's bytes changed");
        }
        let empty = Recorder::with_capacity(channels(2), 10);
        assert_eq!(empty.column(1).count(), 0);
        let mut csv = Vec::new();
        empty.write_csv(&mut csv).unwrap();
        assert_eq!(csv, b"ch0 [-],ch1 [-]\n");
    }

    /// A pooled recorder whose pool holds `ready` chunks and is never
    /// refilled (the sender is returned, so the pool is not disconnected).
    fn stocked(width: usize, ready: usize) -> (Recorder, SyncSender<Box<[f64]>>) {
        let (tx, rx) = mpsc::sync_channel(ready.max(1));
        for _ in 0..ready {
            tx.try_send(mapped_chunk(width * CHUNK_ROWS)).unwrap();
        }
        let rec = Recorder {
            channels: channels(width),
            chunks: Vec::with_capacity(64),
            rows: 0,
            pool: Some(ChunkPool { ready: rx }),
            pool_misses: 0,
        };
        (rec, tx)
    }

    /// A dry pool doesn't stop the log: the chunk is allocated and counted.
    #[test]
    fn a_dry_pool_allocates_and_counts() {
        let (mut rec, _tx) = stocked(3, 1);
        for i in 0..2 * CHUNK_ROWS + 1 {
            rec.record(&[i as f64, 0.0, 1.0]);
        }
        assert_eq!(rec.pool_misses(), 2);
        assert_eq!(rec.column(0).last(), Some((2 * CHUNK_ROWS) as f64));
    }

    /// `drive`'s log past its old 10 minutes (60,000 rows of 97 channels,
    /// when the row-major `Vec` doubled, copying ~47 MB inside a step):
    /// the chunks come from the pool, and no chunk ever moves. Prints the
    /// slowest `record` (`cargo test -p apex-core --release slowest_record
    /// -- --nocapture`).
    #[test]
    fn sixty_thousand_rows_never_move_a_chunk_slowest_record() {
        let (width, n) = (97, 60_001usize);
        let (mut rec, _tx) = stocked(width, n.div_ceil(CHUNK_ROWS));
        let mut row: Vec<f64> = (0..width).map(|c| c as f64).collect();
        let mut first_address = Vec::new();
        let mut slowest = (Duration::ZERO, 0);
        for i in 0..n {
            row[0] = i as f64;
            let t = Instant::now();
            rec.record(&row);
            let took = t.elapsed();
            if took > slowest.0 {
                slowest = (took, i);
            }
            if i % CHUNK_ROWS == 0 {
                first_address.push(rec.chunks[i / CHUNK_ROWS].as_ptr());
            }
        }
        println!("{n} rows of {width} channels: slowest record {:.1} us (row {})", slowest.0.as_secs_f64() * 1e6, slowest.1);
        assert_eq!(rec.pool_misses(), 0);
        let now: Vec<*const f64> = rec.chunks.iter().map(|c| c.as_ptr()).collect();
        assert_eq!(now, first_address, "a chunk moved");
        assert!(rec.column(0).eq((0..n).map(|i| i as f64)));
        assert!(rec.row(n - 1).skip(1).eq((1..width).map(|c| c as f64)));
    }
}
