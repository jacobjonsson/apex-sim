//! Telemetry recording.
//!
//! Every subsystem exposes its internals as named, unit-tagged channels so
//! they can be logged, plotted and compared against real-world data.
//! [`Recorder`] keeps its rows in memory; [`CsvRecorder`] is a real-time
//! thread's log, written to CSV by a helper thread as it goes; [`stream`]
//! sends rows live to a plotter (`tools/telemetry-plot`).

pub mod stream;

use std::collections::VecDeque;
use std::io::{self, Write};
use std::mem;
use std::sync::mpsc::{self, Receiver, SyncSender, TryRecvError, TrySendError};
use std::thread::{self, JoinHandle};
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

/// Rows per chunk of a [`Recorder`] or [`CsvRecorder`]: 10 s of `drive`'s
/// 100 Hz log. Not a power of two: a row's values lie this many `f64`s
/// apart, and a power-of-two stride puts them all in the same few cache
/// sets (1024 rows made `record` ~15x slower, 620 against 40 ns, APE-396).
pub const CHUNK_ROWS: usize = 1000;
/// Empty chunks a [`CsvRecorder`]'s pool keeps ready (each ~10 s of
/// `drive`'s log, ~0.8 MB): how long the writer thread may stall before
/// the recorder has to allocate one itself.
const POOL_DEPTH: usize = 2;
/// Full chunks a [`CsvRecorder`] can hand its writer thread before it
/// holds them back in its backlog.
const FULL_DEPTH: usize = 2;
/// Full chunks a [`CsvRecorder`] can hold back without allocating while
/// its writer is behind (an hour of `drive`'s log; 16 bytes each).
const BACKLOG_CHUNKS: usize = 360;
/// How often a [`CsvRecorder`]'s writer looks for full chunks and room in
/// the pool.
const WRITER_POLL: Duration = Duration::from_millis(100);

/// Sample storage in fixed-size column chunks: [`CHUNK_ROWS`] rows of every
/// channel per chunk, one channel after another, so a channel's samples
/// are contiguous within a chunk. Recording fills the last chunk, then
/// allocates a new one. A chunk is never moved or copied, so growing costs
/// only the new chunk. Every row stays in memory, to be read back or
/// written out; a real-time thread's log is a [`CsvRecorder`].
#[derive(Debug)]
pub struct Recorder {
    channels: Vec<Channel>,
    /// `chunks[k][c * CHUNK_ROWS + r]` is channel `c` of row
    /// `k * CHUNK_ROWS + r`. Chunks past the last row are spares.
    chunks: Vec<Box<[f64]>>,
    rows: usize,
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
        Self { channels, chunks, rows: 0 }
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

    /// Append one row. `row` must have exactly one value per channel.
    pub fn record(&mut self, row: &[f64]) {
        assert_eq!(row.len(), self.channels.len(), "telemetry row width mismatch");
        let (k, r) = (self.rows / CHUNK_ROWS, self.rows % CHUNK_ROWS);
        if k == self.chunks.len() {
            self.add_chunk();
        }
        put_row(&mut self.chunks[k], r, row);
        self.rows += 1;
    }

    #[cold]
    fn add_chunk(&mut self) {
        self.chunks.push(vec![0.0; self.channels.len() * CHUNK_ROWS].into_boxed_slice());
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
        w.write_all(csv_header(&self.channels).as_bytes())?;
        for (k, chunk) in self.chunks[..self.rows.div_ceil(CHUNK_ROWS)].iter().enumerate() {
            write_csv_rows(&mut w, chunk, (self.rows - k * CHUNK_ROWS).min(CHUNK_ROWS))?;
        }
        w.flush()
    }
}

/// Stores `row` as row `r` of `chunk`.
#[inline]
fn put_row(chunk: &mut [f64], r: usize, row: &[f64]) {
    for (slot, &v) in chunk[r..].iter_mut().step_by(CHUNK_ROWS).zip(row) {
        *slot = v;
    }
}

/// The CSV's header line: `name [unit]` per channel, then a newline.
fn csv_header(channels: &[Channel]) -> String {
    let header: Vec<String> = channels.iter().map(|c| format!("{} [{}]", c.name, c.unit)).collect();
    header.join(",") + "\n"
}

/// The first `rows` rows of `chunk` as CSV lines, values in Rust's
/// shortest round-trip float formatting.
fn write_csv_rows<W: Write>(w: &mut W, chunk: &[f64], rows: usize) -> io::Result<()> {
    for r in 0..rows {
        for (c, v) in chunk[r..].iter().step_by(CHUNK_ROWS).enumerate() {
            if c > 0 {
                w.write_all(b",")?;
            }
            write!(w, "{v}")?;
        }
        w.write_all(b"\n")?;
    }
    Ok(())
}

/// A chunk with every page written, so the recording thread's first touch
/// of it maps nothing (a zeroed allocation's pages are mapped on first
/// write).
fn mapped_chunk(len: usize) -> Box<[f64]> {
    vec![f64::NAN; len].into_boxed_slice()
}

/// A chunk on its way to the writer, and its rows ([`CHUNK_ROWS`] but for
/// the last).
#[derive(Debug)]
struct Filled {
    chunk: Box<[f64]>,
    rows: usize,
}

/// A real-time thread's log, written to CSV as it goes (APE-400). Rows go
/// into column chunks as a [`Recorder`]'s do; each full chunk goes to a
/// helper thread (`telemetry log`) that writes its rows and puts it back
/// in the pool of empty chunks the recorder takes from. Memory stays at a
/// few chunks however long the session, and a crash loses only the rows
/// of the chunk being filled (up to 10 s of `drive`'s log). The bytes are
/// [`Recorder::write_csv`]'s for the same rows.
///
/// `record` neither waits nor allocates: empty and full chunks pass
/// through bounded channels the recording thread only `try_recv`s and
/// `try_send`s, and the writer only polls them (every 100 ms), so no
/// thread is ever parked on them for the recording thread to wake.
///
/// If the pool is ever dry (the writer starved for ~20 s), the recorder
/// allocates the chunk itself and counts it ([`Self::pool_misses`]): one
/// allocation in that step, rather than a gap in the log. If the writer
/// is behind, full chunks wait in a backlog with room for an hour.
///
/// [`Self::finish`] hands over the last rows and returns the writer once
/// everything is written. Dropping the recorder does the same, without
/// the result.
#[derive(Debug)]
pub struct CsvRecorder<W: Write + Send + 'static> {
    width: usize,
    /// The chunk being filled (`chunk[c * CHUNK_ROWS + r]`) and its rows.
    chunk: Box<[f64]>,
    filled: usize,
    rows: u64,
    pool: Receiver<Box<[f64]>>,
    /// To the writer; `None` once the last rows are handed over.
    full: Option<SyncSender<Filled>>,
    /// Full chunks the writer had no room for yet, oldest first.
    backlog: VecDeque<Box<[f64]>>,
    writer: Option<JoinHandle<io::Result<W>>>,
    pool_misses: u64,
}

impl<W: Write + Send + 'static> CsvRecorder<W> {
    /// Starts the writer thread, which writes the header to `w` at once
    /// and each chunk's rows when it fills.
    pub fn start(channels: Vec<Channel>, w: W) -> io::Result<Self> {
        let (mut rec, writer) = Self::parts(&channels, w, POOL_DEPTH, FULL_DEPTH);
        let handle = thread::Builder::new().name("telemetry log".into()).spawn(move || writer.run())?;
        rec.writer = Some(handle);
        Ok(rec)
    }

    /// The recorder and its writer, the writer not yet running.
    fn parts(channels: &[Channel], w: W, pool_depth: usize, full_depth: usize) -> (Self, ChunkWriter<W>) {
        assert!(!channels.is_empty(), "a recorder needs at least one channel");
        let len = channels.len() * CHUNK_ROWS;
        let (pool_tx, pool) = mpsc::sync_channel(pool_depth);
        let (full, full_rx) = mpsc::sync_channel(full_depth);
        let rec = Self {
            width: channels.len(),
            chunk: mapped_chunk(len),
            filled: 0,
            rows: 0,
            pool,
            full: Some(full),
            backlog: VecDeque::with_capacity(BACKLOG_CHUNKS),
            writer: None,
            pool_misses: 0,
        };
        let writer = ChunkWriter {
            w,
            header: Some(csv_header(channels)),
            full: full_rx,
            pool: Some(pool_tx),
            spare: None,
            len,
            result: Ok(()),
        };
        (rec, writer)
    }

    /// Rows recorded.
    pub fn rows(&self) -> u64 {
        self.rows
    }

    /// Chunks allocated on the recording thread because the pool was dry.
    pub fn pool_misses(&self) -> u64 {
        self.pool_misses
    }

    /// Append one row. `row` must have exactly one value per channel.
    pub fn record(&mut self, row: &[f64]) {
        assert_eq!(row.len(), self.width, "telemetry row width mismatch");
        put_row(&mut self.chunk, self.filled, row);
        self.filled += 1;
        self.rows += 1;
        if self.filled == CHUNK_ROWS {
            self.hand_off();
        }
    }

    /// The full chunk to the writer (after any held back), the next from
    /// the pool.
    #[cold]
    fn hand_off(&mut self) {
        let next = self.pool.try_recv().unwrap_or_else(|_| {
            self.pool_misses += 1;
            mapped_chunk(self.width * CHUNK_ROWS)
        });
        self.backlog.push_back(mem::replace(&mut self.chunk, next));
        self.filled = 0;
        let Some(full) = &self.full else { return };
        while let Some(chunk) = self.backlog.pop_front() {
            match full.try_send(Filled { chunk, rows: CHUNK_ROWS }) {
                Ok(()) => {}
                Err(TrySendError::Full(f)) => {
                    self.backlog.push_front(f.chunk);
                    break;
                }
                // The writer is gone (it panicked); `finish` says so.
                Err(TrySendError::Disconnected(_)) => {}
            }
        }
    }

    /// Hands the writer the backlog and the last rows, and closes the
    /// channel, which ends the writer once it has written them.
    fn hand_over_rest(&mut self) {
        let Some(full) = self.full.take() else { return };
        let held = self.backlog.drain(..).map(|chunk| Filled { chunk, rows: CHUNK_ROWS });
        let last = Filled { chunk: mem::take(&mut self.chunk), rows: self.filled };
        for f in held.chain((last.rows > 0).then_some(last)) {
            if full.send(f).is_err() {
                break;
            }
        }
    }

    fn close(&mut self) -> Option<io::Result<W>> {
        self.hand_over_rest();
        let handle = self.writer.take()?;
        Some(handle.join().unwrap_or_else(|_| Err(io::Error::other("the telemetry writer panicked"))))
    }

    /// Writes the last rows and flushes; returns the writer, or the first
    /// error writing met.
    pub fn finish(mut self) -> io::Result<W> {
        self.close().expect("the writer runs until the recorder finishes")
    }
}

impl<W: Write + Send + 'static> Drop for CsvRecorder<W> {
    fn drop(&mut self) {
        let _ = self.close();
    }
}

/// A [`CsvRecorder`]'s writer: writes the full chunks in the order they
/// came, flushing after each, and puts them back in the pool, allocating
/// new ones only when it has none to reuse. It only `try_recv`s and
/// `try_send`s, and sleeps between rounds.
#[derive(Debug)]
struct ChunkWriter<W> {
    w: W,
    /// Written in the first round.
    header: Option<String>,
    full: Receiver<Filled>,
    /// `None` once the recorder has gone.
    pool: Option<SyncSender<Box<[f64]>>>,
    /// An empty chunk the pool had no room for.
    spare: Option<Box<[f64]>>,
    len: usize,
    /// The first write error. The writer goes on taking and recycling
    /// chunks after one, so the recording thread is never held up.
    result: io::Result<()>,
}

impl<W: Write> ChunkWriter<W> {
    fn run(mut self) -> io::Result<W> {
        while self.round() {
            thread::sleep(WRITER_POLL);
        }
        self.result.and_then(|()| self.w.flush()).map(|()| self.w)
    }

    /// Writes the chunks that have filled and tops up the pool; false
    /// once the recorder has handed over its last rows and they are
    /// written.
    fn round(&mut self) -> bool {
        if let Some(header) = self.header.take() {
            self.write(|w| w.write_all(header.as_bytes()).and_then(|()| w.flush()));
        }
        loop {
            match self.full.try_recv() {
                Ok(f) => {
                    self.write(|w| write_csv_rows(w, &f.chunk, f.rows).and_then(|()| w.flush()));
                    if let Some(chunk) = self.offer(f.chunk) {
                        self.spare.get_or_insert(chunk);
                    }
                }
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => return false,
            }
        }
        while self.pool.is_some() {
            let chunk = self.spare.take().unwrap_or_else(|| mapped_chunk(self.len));
            if let Some(chunk) = self.offer(chunk) {
                self.spare = Some(chunk);
                break;
            }
        }
        true
    }

    /// Puts `chunk` in the pool; gives it back if there is no room.
    fn offer(&mut self, chunk: Box<[f64]>) -> Option<Box<[f64]>> {
        let pool = self.pool.as_ref()?;
        match pool.try_send(chunk) {
            Ok(()) => None,
            Err(TrySendError::Full(c)) => Some(c),
            Err(TrySendError::Disconnected(c)) => {
                self.pool = None;
                Some(c)
            }
        }
    }

    fn write(&mut self, f: impl FnOnce(&mut W) -> io::Result<()>) {
        if self.result.is_ok() {
            self.result = f(&mut self.w);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;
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

    fn rows(n: usize, width: usize) -> Vec<Vec<f64>> {
        (0..n).map(|i| (0..width).map(|c| value(i, c)).collect()).collect()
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

    /// Both ways to make a recorder store the same rows: columns, rows,
    /// values and the CSV's bytes match the row-major recorder's, across
    /// chunk boundaries.
    #[test]
    fn column_chunks_read_and_write_as_the_rows_went_in() {
        let width = 97;
        let n = 2 * CHUNK_ROWS + 5;
        let rows = rows(n, width);
        let expected = row_major_csv(&channels(width), &rows.concat());
        let recorders = [Recorder::new(channels(width)), Recorder::with_capacity(channels(width), 3 * CHUNK_ROWS + 1)];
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

    /// The log written as it goes is byte for byte the row-major
    /// recorder's file, for a partial last chunk, whole chunks only, and
    /// no rows at all.
    #[test]
    fn a_csv_recorder_writes_the_same_bytes() {
        let width = 97;
        for n in [2 * CHUNK_ROWS + 5, 2 * CHUNK_ROWS, 0] {
            let rows = rows(n, width);
            let mut rec = CsvRecorder::start(channels(width), Vec::new()).unwrap();
            for row in &rows {
                rec.record(row);
            }
            assert_eq!(rec.rows(), n as u64);
            let csv = rec.finish().unwrap();
            assert!(csv == row_major_csv(&channels(width), &rows.concat()), "the CSV's bytes changed ({n} rows)");
        }
    }

    /// Runs the writer's rounds until it has written everything handed
    /// over, and returns what it wrote.
    fn written<W: Write>(mut writer: ChunkWriter<W>) -> W {
        while writer.round() {}
        writer.result.unwrap();
        writer.w
    }

    /// Each written chunk goes back to the pool: over 20 chunks of log the
    /// recorder fills the same three, and never allocates one.
    #[test]
    fn written_chunks_are_reused() {
        let width = 5;
        let (mut rec, mut writer) = CsvRecorder::parts(&channels(width), Vec::new(), POOL_DEPTH, FULL_DEPTH);
        writer.round();
        let rows = rows(20 * CHUNK_ROWS + 3, width);
        let mut filled = HashSet::new();
        for (i, row) in rows.iter().enumerate() {
            filled.insert(rec.chunk.as_ptr());
            rec.record(row);
            if (i + 1) % CHUNK_ROWS == 0 {
                writer.round();
            }
        }
        assert_eq!(rec.pool_misses(), 0);
        assert_eq!(filled.len(), 3, "chunks filled");
        rec.hand_over_rest();
        assert!(written(writer) == row_major_csv(&channels(width), &rows.concat()));
    }

    /// A writer that never runs: the recorder allocates its chunks and
    /// counts them, holds back what the writer has no room for, and the
    /// file still comes out whole and in order once the writer runs.
    #[test]
    fn a_stalled_writer_costs_allocations_not_rows() {
        let width = 3;
        let (mut rec, writer) = CsvRecorder::parts(&channels(width), Vec::new(), POOL_DEPTH, 1);
        let rows = rows(5 * CHUNK_ROWS + 7, width);
        for row in &rows {
            rec.record(row);
        }
        assert_eq!(rec.pool_misses(), 5);
        assert_eq!(rec.backlog.len(), 4, "one chunk in the channel, four held back");
        rec.writer = Some(thread::spawn(move || writer.run()));
        let csv = rec.finish().unwrap();
        assert!(csv == row_major_csv(&channels(width), &rows.concat()));
    }

    /// A writer whose output fails: the recorder goes on, and `finish`
    /// returns the error.
    #[test]
    fn a_write_error_comes_back_from_finish() {
        #[derive(Debug)]
        struct Failing;
        impl Write for Failing {
            fn write(&mut self, _: &[u8]) -> io::Result<usize> {
                Err(io::Error::other("disk full"))
            }
            fn flush(&mut self) -> io::Result<()> {
                Ok(())
            }
        }
        let mut rec = CsvRecorder::start(channels(2), Failing).unwrap();
        for i in 0..3 * CHUNK_ROWS {
            rec.record(&[i as f64, 0.0]);
        }
        let err = rec.finish().unwrap_err();
        assert_eq!(err.to_string(), "disk full");
    }

    /// `drive`'s log past its old 10 minutes (60,000 rows of 97 channels,
    /// when the row-major `Vec` doubled, copying ~47 MB inside a step):
    /// each chunk filled is one from the pool, handed to the writer as it
    /// was, never moved. Prints the slowest `record`, a hand-off included
    /// (`cargo test -p apex-core --release slowest_record -- --nocapture`).
    #[test]
    fn sixty_thousand_rows_never_move_a_chunk_slowest_record() {
        let (width, n) = (97, 60_001usize);
        let chunks = n.div_ceil(CHUNK_ROWS);
        let (mut rec, mut writer) = CsvRecorder::parts(&channels(width), io::sink(), chunks, chunks);
        writer.round();
        let mut row: Vec<f64> = (0..width).map(|c| c as f64).collect();
        let mut filled = Vec::new();
        let mut slowest = (Duration::ZERO, 0);
        for i in 0..n {
            row[0] = i as f64;
            if i % CHUNK_ROWS == 0 {
                filled.push(rec.chunk.as_ptr());
            }
            let t = Instant::now();
            rec.record(&row);
            let took = t.elapsed();
            if took > slowest.0 {
                slowest = (took, i);
            }
        }
        println!("{n} rows of {width} channels: slowest record {:.1} us (row {})", slowest.0.as_secs_f64() * 1e6, slowest.1);
        assert_eq!(rec.pool_misses(), 0);
        rec.hand_over_rest();
        let handed: Vec<Filled> = writer.full.try_iter().collect();
        assert_eq!(handed.iter().map(|f| f.chunk.as_ptr()).collect::<Vec<_>>(), filled, "a chunk moved");
        assert_eq!(handed.iter().map(|f| f.rows).sum::<usize>(), n);
        for (k, f) in handed.iter().enumerate() {
            assert!(f.chunk[..f.rows].iter().eq(&(k * CHUNK_ROWS..k * CHUNK_ROWS + f.rows).map(|i| i as f64).collect::<Vec<_>>()));
            assert!(f.chunk[f.rows - 1..].iter().step_by(CHUNK_ROWS).skip(1).eq(&(1..width).map(|c| c as f64).collect::<Vec<_>>()));
        }
    }
}
