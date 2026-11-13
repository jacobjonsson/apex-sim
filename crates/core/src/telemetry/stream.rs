//! Live telemetry streaming: rows from a running sim to a plotter, over UDP
//! on localhost.
//!
//! The sim side must never wait on it. A real-time thread (physics at
//! 1 kHz) pushes each row into a fixed-size single-producer ring with
//! atomic stores only: no lock, no allocation, no system call. When the
//! ring is full the row is dropped and counted. A background `telemetry`
//! thread drains the ring and sends datagrams; a slow or missing listener
//! only ever costs that thread.
//!
//! Every row carries the producer's sequence number (counting dropped rows
//! too), so a receiver sees both kinds of loss (ring overflow and UDP) as
//! gaps.
//!
//! Wire format, little endian, one message per datagram:
//!
//! ```text
//! header   "APXT" | version u8 = 1 | kind u8 | reserved u16 | session u32
//! kind 0   schema: rate_hz f64 | n u16 | n x (name: len u8 + utf-8,
//!          unit: len u8 + utf-8)          (resent every second)
//! kind 1   rows:   n u16 | rows u16 | rows x (seq u64 | n x f64)
//! ```
//!
//! `session` changes each time a sim starts, so a plotter can tell a
//! restarted sim from a gap.

use super::Channel;
use crate::profile_scope;
use std::io;
use std::net::{SocketAddr, ToSocketAddrs, UdpSocket};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

/// Default UDP port the plotter listens on.
pub const DEFAULT_PORT: u16 = 47_474;
const MAGIC: &[u8; 4] = b"APXT";
const VERSION: u8 = 1;
const KIND_SCHEMA: u8 = 0;
const KIND_ROWS: u8 = 1;
const HEADER_BYTES: usize = 12;
/// Datagrams stay well under the 64 KiB UDP limit.
pub const MAX_DATAGRAM: usize = 8192;
/// How often the schema is resent, so a plotter can join at any time.
const SCHEMA_INTERVAL: Duration = Duration::from_secs(1);
/// Sender's sleep when the ring is empty: bounds the added delay.
const IDLE_SLEEP: Duration = Duration::from_millis(4);

// ------------------------------------------------------------------- ring

/// Fixed-size single-producer, single-consumer ring of rows. Values are
/// stored as f64 bits in atomics, so it is safe code throughout.
#[derive(Debug)]
struct Ring {
    width: usize,
    capacity: u64,
    /// `capacity * (1 + width)` slots: the row's sequence number, then values.
    slots: Box<[AtomicU64]>,
    /// Rows pushed (producer) and popped (consumer); `head - tail <= capacity`.
    head: AtomicU64,
    tail: AtomicU64,
    /// Rows offered, including dropped ones: the next sequence number.
    offered: AtomicU64,
    dropped: AtomicU64,
    closed: AtomicBool,
}

impl Ring {
    fn new(width: usize, capacity: usize) -> Self {
        assert!(width > 0 && capacity > 0);
        let slots = (0..capacity * (1 + width)).map(|_| AtomicU64::new(0)).collect();
        Self {
            width,
            capacity: capacity as u64,
            slots,
            head: AtomicU64::new(0),
            tail: AtomicU64::new(0),
            offered: AtomicU64::new(0),
            dropped: AtomicU64::new(0),
            closed: AtomicBool::new(false),
        }
    }

    fn slot(&self, index: u64) -> &[AtomicU64] {
        let n = 1 + self.width;
        let i = (index % self.capacity) as usize * n;
        &self.slots[i..i + n]
    }

    /// Producer only. Never blocks: a full ring drops the row.
    fn push(&self, row: &[f64]) -> bool {
        let seq = self.offered.fetch_add(1, Ordering::Relaxed);
        let head = self.head.load(Ordering::Relaxed);
        if head - self.tail.load(Ordering::Acquire) >= self.capacity {
            self.dropped.fetch_add(1, Ordering::Relaxed);
            return false;
        }
        let slot = self.slot(head);
        slot[0].store(seq, Ordering::Relaxed);
        for (s, v) in slot[1..].iter().zip(row) {
            s.store(v.to_bits(), Ordering::Relaxed);
        }
        self.head.store(head + 1, Ordering::Release);
        true
    }

    /// Consumer only: the oldest row's sequence number, its values appended
    /// to `out`.
    fn pop(&self, out: &mut Vec<f64>) -> Option<u64> {
        let tail = self.tail.load(Ordering::Relaxed);
        if tail == self.head.load(Ordering::Acquire) {
            return None;
        }
        let slot = self.slot(tail);
        let seq = slot[0].load(Ordering::Relaxed);
        out.extend(slot[1..].iter().map(|s| f64::from_bits(s.load(Ordering::Relaxed))));
        self.tail.store(tail + 1, Ordering::Release);
        Some(seq)
    }
}

// ----------------------------------------------------------------- sender

/// Counters from a [`Streamer`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct StreamStats {
    /// Rows offered by the producer.
    pub rows: u64,
    /// Rows dropped because the ring was full.
    pub dropped: u64,
}

/// The real-time side of a telemetry stream: push rows, never wait.
///
/// Dropping it stops the sender thread (after it sends what is queued).
#[derive(Debug)]
pub struct Streamer {
    ring: Arc<Ring>,
    sender: Option<thread::JoinHandle<()>>,
}

impl Streamer {
    /// Start a stream of `channels` rows at a nominal `rate_hz`, sent to
    /// `target` (normally `127.0.0.1:47474`). `capacity` is the ring size in
    /// rows: how long the sender thread may stall before rows are dropped.
    pub fn start(channels: Vec<Channel>, rate_hz: f64, target: impl ToSocketAddrs, capacity: usize) -> io::Result<Self> {
        let target = target
            .to_socket_addrs()?
            .next()
            .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "no address for telemetry target"))?;
        let bind: SocketAddr = if target.is_ipv4() { ([127, 0, 0, 1], 0).into() } else { "[::1]:0".parse().unwrap() };
        let socket = UdpSocket::bind(bind)?;
        socket.set_nonblocking(true)?;
        let session = session_id();
        let schema = encode_schema(session, rate_hz, &channels);
        let ring = Arc::new(Ring::new(channels.len(), capacity));
        let sender = {
            let ring = Arc::clone(&ring);
            thread::Builder::new()
                .name("telemetry".into())
                .spawn(move || send_loop(&ring, &socket, target, session, &schema))?
        };
        Ok(Self { ring, sender: Some(sender) })
    }

    /// Number of channels per row.
    pub fn width(&self) -> usize {
        self.ring.width
    }

    /// Queue one row (one value per channel). Lock-free and wait-free; a
    /// full ring drops the row and returns false.
    pub fn push(&self, row: &[f64]) -> bool {
        debug_assert_eq!(row.len(), self.ring.width, "telemetry row width mismatch");
        self.ring.push(row)
    }

    pub fn stats(&self) -> StreamStats {
        StreamStats {
            rows: self.ring.offered.load(Ordering::Relaxed),
            dropped: self.ring.dropped.load(Ordering::Relaxed),
        }
    }
}

impl Drop for Streamer {
    fn drop(&mut self) {
        self.ring.closed.store(true, Ordering::Release);
        if let Some(t) = self.sender.take() {
            let _ = t.join();
        }
    }
}

fn session_id() -> u32 {
    let ns = SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_nanos());
    (ns as u32) ^ ((ns >> 32) as u32) ^ std::process::id().rotate_left(16)
}

fn send_loop(ring: &Ring, socket: &UdpSocket, target: SocketAddr, session: u32, schema: &[u8]) {
    crate::profile::thread_name("telemetry");
    let mut last_schema: Option<Instant> = None;
    let mut values = Vec::new();
    let mut seqs = Vec::new();
    let mut packet = Vec::with_capacity(MAX_DATAGRAM);
    let per_packet = rows_per_datagram(ring.width);
    loop {
        // Read `closed` before draining, so rows pushed before the close
        // are all sent.
        let closed = ring.closed.load(Ordering::Acquire);
        if last_schema.is_none_or(|t| t.elapsed() >= SCHEMA_INTERVAL) {
            // A send error (no route, buffer full) only loses this datagram.
            let _ = socket.send_to(schema, target);
            last_schema = Some(Instant::now());
        }
        let mut sent_any = false;
        loop {
            values.clear();
            seqs.clear();
            while seqs.len() < per_packet {
                match ring.pop(&mut values) {
                    Some(seq) => seqs.push(seq),
                    None => break,
                }
            }
            if seqs.is_empty() {
                break;
            }
            profile_scope!("telemetry send");
            encode_rows(&mut packet, session, ring.width, &seqs, &values);
            let _ = socket.send_to(&packet, target);
            sent_any = true;
        }
        if closed {
            return;
        }
        if !sent_any {
            thread::sleep(IDLE_SLEEP);
        }
    }
}

// --------------------------------------------------------------- protocol

/// Rows of `width` channels that fit in one datagram.
pub fn rows_per_datagram(width: usize) -> usize {
    ((MAX_DATAGRAM - HEADER_BYTES - 4) / (8 + 8 * width)).clamp(1, usize::from(u16::MAX))
}

fn header(buf: &mut Vec<u8>, kind: u8, session: u32) {
    buf.extend_from_slice(MAGIC);
    buf.push(VERSION);
    buf.push(kind);
    buf.extend_from_slice(&0u16.to_le_bytes());
    buf.extend_from_slice(&session.to_le_bytes());
}

fn push_str(buf: &mut Vec<u8>, s: &str) {
    // Truncate at a char boundary to fit the u8 length.
    let mut end = s.len().min(255);
    while !s.is_char_boundary(end) {
        end -= 1;
    }
    buf.push(end as u8);
    buf.extend_from_slice(&s.as_bytes()[..end]);
}

/// The schema datagram: channel names and units, and the nominal row rate.
pub fn encode_schema(session: u32, rate_hz: f64, channels: &[Channel]) -> Vec<u8> {
    let mut buf = Vec::new();
    header(&mut buf, KIND_SCHEMA, session);
    buf.extend_from_slice(&rate_hz.to_le_bytes());
    buf.extend_from_slice(&(channels.len() as u16).to_le_bytes());
    for c in channels {
        push_str(&mut buf, &c.name);
        push_str(&mut buf, &c.unit);
    }
    buf
}

/// A rows datagram into `buf` (cleared first). `values` holds
/// `seqs.len() * width` values, row-major.
pub fn encode_rows(buf: &mut Vec<u8>, session: u32, width: usize, seqs: &[u64], values: &[f64]) {
    assert_eq!(values.len(), seqs.len() * width, "telemetry rows width mismatch");
    buf.clear();
    header(buf, KIND_ROWS, session);
    buf.extend_from_slice(&(width as u16).to_le_bytes());
    buf.extend_from_slice(&(seqs.len() as u16).to_le_bytes());
    for (seq, row) in seqs.iter().zip(values.chunks(width.max(1))) {
        buf.extend_from_slice(&seq.to_le_bytes());
        for v in row {
            buf.extend_from_slice(&v.to_le_bytes());
        }
    }
}

/// A decoded datagram.
#[derive(Debug, Clone, PartialEq)]
pub enum Message {
    Schema { session: u32, rate_hz: f64, channels: Vec<Channel> },
    /// `values` holds `seqs.len() * width` values, row-major.
    Rows { session: u32, width: usize, seqs: Vec<u64>, values: Vec<f64> },
}

struct Reader<'a>(&'a [u8]);

impl<'a> Reader<'a> {
    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        if self.0.len() < n {
            return None;
        }
        let (a, b) = self.0.split_at(n);
        self.0 = b;
        Some(a)
    }
    fn u8(&mut self) -> Option<u8> {
        self.take(1).map(|b| b[0])
    }
    fn u16(&mut self) -> Option<u16> {
        self.take(2).map(|b| u16::from_le_bytes([b[0], b[1]]))
    }
    fn u32(&mut self) -> Option<u32> {
        self.take(4).map(|b| u32::from_le_bytes(b.try_into().unwrap()))
    }
    fn u64(&mut self) -> Option<u64> {
        self.take(8).map(|b| u64::from_le_bytes(b.try_into().unwrap()))
    }
    fn f64(&mut self) -> Option<f64> {
        self.u64().map(f64::from_bits)
    }
    fn str(&mut self) -> Option<String> {
        let n = usize::from(self.u8()?);
        self.take(n).map(|b| String::from_utf8_lossy(b).into_owned())
    }
}

/// Decode one datagram; `None` for anything that is not a well-formed
/// version-1 message (stray traffic on the port is ignored).
pub fn decode(datagram: &[u8]) -> Option<Message> {
    let mut r = Reader(datagram);
    if r.take(4)? != MAGIC || r.u8()? != VERSION {
        return None;
    }
    let kind = r.u8()?;
    r.u16()?;
    let session = r.u32()?;
    let msg = match kind {
        KIND_SCHEMA => {
            let rate_hz = r.f64()?;
            let n = r.u16()?;
            let mut channels = Vec::with_capacity(usize::from(n));
            for _ in 0..n {
                let name = r.str()?;
                let unit = r.str()?;
                channels.push(Channel { name, unit });
            }
            Message::Schema { session, rate_hz, channels }
        }
        KIND_ROWS => {
            let width = usize::from(r.u16()?);
            let rows = usize::from(r.u16()?);
            let mut seqs = Vec::with_capacity(rows);
            let mut values = Vec::with_capacity(rows * width);
            for _ in 0..rows {
                seqs.push(r.u64()?);
                for _ in 0..width {
                    values.push(r.f64()?);
                }
            }
            Message::Rows { session, width, seqs, values }
        }
        _ => return None,
    };
    r.0.is_empty().then_some(msg)
}

// --------------------------------------------------------------- receiver

/// The plotter's side: a UDP socket on the stream port.
#[derive(Debug)]
pub struct Receiver {
    socket: UdpSocket,
    buf: Vec<u8>,
}

impl Receiver {
    /// Listen on `127.0.0.1:port`.
    pub fn bind(port: u16) -> io::Result<Self> {
        let socket = UdpSocket::bind(("127.0.0.1", port))?;
        socket.set_nonblocking(true)?;
        Ok(Self { socket, buf: vec![0; 65_536] })
    }

    pub fn local_addr(&self) -> io::Result<SocketAddr> {
        self.socket.local_addr()
    }

    /// Every message waiting now (never blocks).
    pub fn poll(&mut self) -> Vec<Message> {
        let mut out = Vec::new();
        loop {
            match self.socket.recv_from(&mut self.buf) {
                Ok((n, _)) => out.extend(decode(&self.buf[..n])),
                // WouldBlock: nothing left. Windows also reports an earlier
                // ICMP "port unreachable" here (ConnectionReset): skip it.
                Err(e) if e.kind() == io::ErrorKind::ConnectionReset => continue,
                Err(_) => break,
            }
        }
        out
    }

    /// Wait up to `timeout` for the first message, then take what else is
    /// waiting.
    pub fn wait(&mut self, timeout: Duration) -> Vec<Message> {
        let deadline = Instant::now() + timeout;
        loop {
            let m = self.poll();
            if !m.is_empty() || Instant::now() >= deadline {
                return m;
            }
            thread::sleep(Duration::from_millis(1));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn channels() -> Vec<Channel> {
        vec![Channel::new("time", "s"), Channel::new("steering_torque", "N m"), Channel::new("ünït", "°")]
    }

    #[test]
    fn schema_round_trips() {
        let buf = encode_schema(7, 100.0, &channels());
        assert_eq!(decode(&buf), Some(Message::Schema { session: 7, rate_hz: 100.0, channels: channels() }));
    }

    #[test]
    fn rows_round_trip_bit_exact() {
        let values = [0.0, -1.5, f64::MIN_POSITIVE, 1e300, f64::NAN, -0.0];
        let mut buf = Vec::new();
        encode_rows(&mut buf, 9, 3, &[4, 6], &values);
        let Some(Message::Rows { session, width, seqs, values: got }) = decode(&buf) else { panic!("no rows") };
        assert_eq!((session, width, seqs), (9, 3, vec![4, 6]));
        let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
        assert_eq!(bits(&got), bits(&values));
    }

    #[test]
    fn malformed_datagrams_are_ignored() {
        let mut buf = Vec::new();
        encode_rows(&mut buf, 1, 2, &[0], &[1.0, 2.0]);
        assert!(decode(&buf[..buf.len() - 1]).is_none(), "truncated");
        let mut long = buf.clone();
        long.push(0);
        assert!(decode(&long).is_none(), "trailing bytes");
        buf[0] = b'X';
        assert!(decode(&buf).is_none(), "bad magic");
        assert!(decode(&[]).is_none());
    }

    #[test]
    fn a_full_datagram_fits() {
        let width = 30;
        let n = rows_per_datagram(width);
        let mut buf = Vec::new();
        encode_rows(&mut buf, 1, width, &vec![0; n], &vec![0.0; n * width]);
        assert!(buf.len() <= MAX_DATAGRAM && buf.len() + 8 + 8 * width > MAX_DATAGRAM, "{} rows, {} bytes", n, buf.len());
    }

    #[test]
    fn full_ring_drops_without_blocking() {
        let ring = Ring::new(2, 4);
        for i in 0..10 {
            assert_eq!(ring.push(&[i as f64, 0.0]), i < 4);
        }
        assert_eq!(ring.dropped.load(Ordering::Relaxed), 6);
        let mut out = Vec::new();
        assert_eq!(ring.pop(&mut out), Some(0));
        // Room for one more: it gets the next sequence number, so the gap
        // (rows 4..=9 dropped) is visible downstream.
        assert!(ring.push(&[10.0, 0.0]));
        let mut seqs = Vec::new();
        while let Some(s) = ring.pop(&mut out) {
            seqs.push(s);
        }
        assert_eq!(seqs, vec![1, 2, 3, 10]);
        assert_eq!(out.iter().step_by(2).copied().collect::<Vec<_>>(), vec![0.0, 1.0, 2.0, 3.0, 10.0]);
    }

    #[test]
    fn ring_keeps_rows_whole_across_threads() {
        // Producer and consumer race; every row popped must be one the
        // producer wrote (values all equal its sequence number).
        let ring = Arc::new(Ring::new(8, 16));
        let producer = {
            let ring = Arc::clone(&ring);
            thread::spawn(move || {
                for i in 0..200_000u64 {
                    ring.push(&[i as f64; 8]);
                }
                ring.closed.store(true, Ordering::Release);
            })
        };
        let mut out = Vec::new();
        let mut last = None;
        let mut popped = 0u64;
        loop {
            let closed = ring.closed.load(Ordering::Acquire);
            out.clear();
            match ring.pop(&mut out) {
                Some(seq) => {
                    assert!(out.iter().all(|&v| v == seq as f64), "torn row {seq}: {out:?}");
                    assert!(last.is_none_or(|l| seq > l), "out of order");
                    last = Some(seq);
                    popped += 1;
                }
                None if closed => break,
                None => thread::yield_now(),
            }
        }
        producer.join().unwrap();
        assert_eq!(popped + ring.dropped.load(Ordering::Relaxed), 200_000);
    }

    #[test]
    fn streams_to_a_receiver_over_localhost() {
        let mut rx = Receiver::bind(0).unwrap();
        let port = rx.local_addr().unwrap().port();
        let streamer = Streamer::start(channels(), 1000.0, ("127.0.0.1", port), 1024).unwrap();
        for i in 0..500 {
            assert!(streamer.push(&[i as f64 * 1e-3, i as f64, -(i as f64)]));
        }
        let stats = streamer.stats();
        drop(streamer); // flushes the queue
        assert_eq!(stats, StreamStats { rows: 500, dropped: 0 });
        let mut schema = None;
        let mut seqs = Vec::new();
        let deadline = Instant::now() + Duration::from_secs(2);
        while (schema.is_none() || seqs.len() < 500) && Instant::now() < deadline {
            for m in rx.wait(Duration::from_millis(100)) {
                match m {
                    Message::Schema { channels, rate_hz, .. } => schema = Some((channels, rate_hz)),
                    Message::Rows { seqs: s, values, width, .. } => {
                        for (seq, row) in s.iter().zip(values.chunks(width)) {
                            assert_eq!(row[1], *seq as f64);
                        }
                        seqs.extend(s);
                    }
                }
            }
        }
        assert_eq!(schema, Some((channels(), 1000.0)));
        assert_eq!(seqs, (0..500).collect::<Vec<_>>());
    }

    #[test]
    fn push_costs_no_more_than_a_few_microseconds() {
        // The physics thread pays only for the atomic stores. Nobody listens
        // on the target port; the sender's failures are its own problem.
        let streamer = Streamer::start(vec![Channel::new("x", "-"); 30], 1000.0, ("127.0.0.1", 9), 4096).unwrap();
        let row = [1.0; 30];
        let t = Instant::now();
        let n = 10_000;
        for _ in 0..n {
            streamer.push(&row);
            std::hint::spin_loop();
        }
        let per_push = t.elapsed() / n;
        // Generous for a debug build on a loaded CI machine; ~50 ns optimised.
        assert!(per_push < Duration::from_micros(5), "{per_push:?} per push");
    }
}
