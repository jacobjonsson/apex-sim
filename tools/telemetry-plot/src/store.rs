//! The plotter's history: the last few seconds of every channel of the
//! current stream, with loss accounting from the rows' sequence numbers.

use apex_core::telemetry::Channel;
use apex_core::telemetry::stream::Message;
use std::collections::VecDeque;

#[derive(Debug, Clone)]
pub struct Store {
    /// Seconds of history kept (and plotted).
    pub window: f64,
    session: Option<u32>,
    rate_hz: f64,
    channels: Vec<Channel>,
    seqs: VecDeque<u64>,
    columns: Vec<VecDeque<f64>>,
    expected: Option<u64>,
    /// Rows received in this session.
    pub received: u64,
    /// Rows missing in this session (sequence gaps: queue overflow in the
    /// sim or UDP loss).
    pub lost: u64,
    /// Rows thrown away because their stream's schema had not arrived yet.
    pub unidentified: u64,
    /// Streams seen (a restarted sim is a new stream).
    pub sessions: u32,
}

impl Store {
    pub fn new(window: f64) -> Self {
        assert!(window > 0.0);
        Self {
            window,
            session: None,
            rate_hz: 0.0,
            channels: Vec::new(),
            seqs: VecDeque::new(),
            columns: Vec::new(),
            expected: None,
            received: 0,
            lost: 0,
            unidentified: 0,
            sessions: 0,
        }
    }

    pub fn session(&self) -> Option<u32> {
        self.session
    }

    pub fn rate_hz(&self) -> f64 {
        self.rate_hz
    }

    pub fn channels(&self) -> &[Channel] {
        &self.channels
    }

    pub fn channel_index(&self, name: &str) -> Option<usize> {
        self.channels.iter().position(|c| c.name == name)
    }

    #[cfg(test)]
    pub fn rows(&self) -> usize {
        self.seqs.len()
    }

    pub fn ingest(&mut self, msg: Message) {
        match msg {
            Message::Schema { session, rate_hz, channels } => {
                if self.session != Some(session) || self.channels != channels || self.rate_hz != rate_hz {
                    // A new stream (or a sim restarted with other channels).
                    self.session = Some(session);
                    self.rate_hz = if rate_hz.is_finite() && rate_hz > 0.0 { rate_hz } else { 1.0 };
                    self.columns = vec![VecDeque::new(); channels.len()];
                    self.channels = channels;
                    self.seqs.clear();
                    self.expected = None;
                    self.received = 0;
                    self.lost = 0;
                    self.sessions += 1;
                }
            }
            Message::Rows { session, width, seqs, values } => {
                if self.session != Some(session) || width != self.channels.len() {
                    self.unidentified += seqs.len() as u64;
                    return;
                }
                for (seq, row) in seqs.into_iter().zip(values.chunks(width.max(1))) {
                    if let Some(e) = self.expected {
                        if seq < e {
                            continue; // duplicate or reordered: already past it
                        }
                        self.lost += seq - e;
                    }
                    self.expected = Some(seq + 1);
                    self.received += 1;
                    self.seqs.push_back(seq);
                    for (col, v) in self.columns.iter_mut().zip(row) {
                        col.push_back(*v);
                    }
                }
                self.trim();
            }
        }
    }

    /// Keep the rows within `window` of the newest.
    fn trim(&mut self) {
        let Some(&last) = self.seqs.back() else { return };
        let span = (self.window * self.rate_hz).ceil() as u64;
        while self.seqs.front().is_some_and(|&s| s + span < last) {
            self.seqs.pop_front();
            for c in &mut self.columns {
                c.pop_front();
            }
        }
    }

    /// Stream time of the newest row [s] (sequence number over the rate).
    pub fn latest_time(&self) -> Option<f64> {
        self.seqs.back().map(|&s| s as f64 / self.rate_hz)
    }

    pub fn latest(&self, channel: usize) -> Option<f64> {
        self.columns.get(channel)?.back().copied()
    }

    /// Finite minimum and maximum of a channel over the kept history.
    pub fn range(&self, channel: usize) -> Option<(f64, f64)> {
        self.columns.get(channel)?.iter().filter(|v| v.is_finite()).fold(None, |acc, &v| match acc {
            None => Some((v, v)),
            Some((lo, hi)) => Some((lo.min(v), hi.max(v))),
        })
    }

    /// The channel binned into `n` columns spanning the last `window`
    /// seconds (oldest left): each column's finite (min, max), or None
    /// where it has no samples. This is how a strip chart draws thousands
    /// of samples per pixel without losing a spike.
    pub fn bins(&self, channel: usize, n: usize) -> Vec<Option<(f64, f64)>> {
        let mut out = vec![None; n];
        let (Some(col), Some(t_end)) = (self.columns.get(channel), self.latest_time()) else { return out };
        if n == 0 {
            return out;
        }
        let t0 = t_end - self.window;
        for (&seq, &v) in self.seqs.iter().zip(col) {
            if !v.is_finite() {
                continue;
            }
            let x = (seq as f64 / self.rate_hz - t0) / self.window;
            if !(0.0..=1.0).contains(&x) {
                continue;
            }
            let i = ((x * n as f64) as usize).min(n - 1);
            out[i] = Some(match out[i] {
                None => (v, v),
                Some((lo, hi)) => (v.min(lo), v.max(hi)),
            });
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn schema(session: u32) -> Message {
        Message::Schema {
            session,
            rate_hz: 100.0,
            channels: vec![Channel::new("time", "s"), Channel::new("x", "m")],
        }
    }

    fn rows(session: u32, seqs: &[u64]) -> Message {
        Message::Rows {
            session,
            width: 2,
            seqs: seqs.to_vec(),
            values: seqs.iter().flat_map(|&s| [s as f64 / 100.0, (s as f64).sin()]).collect(),
        }
    }

    #[test]
    fn counts_gaps_as_lost_rows() {
        let mut st = Store::new(10.0);
        st.ingest(rows(1, &[0, 1])); // before the schema: cannot be read
        st.ingest(schema(1));
        st.ingest(rows(1, &[5, 6, 7]));
        st.ingest(rows(1, &[10]));
        st.ingest(rows(1, &[9, 10])); // late and duplicate: skipped
        assert_eq!((st.unidentified, st.received, st.lost, st.rows()), (2, 4, 2, 4));
        assert_eq!(st.latest(0), Some(0.1));
    }

    #[test]
    fn a_new_session_starts_over() {
        let mut st = Store::new(10.0);
        st.ingest(schema(1));
        st.ingest(rows(1, &[0, 1, 2]));
        st.ingest(schema(1)); // the periodic resend changes nothing
        assert_eq!(st.rows(), 3);
        st.ingest(schema(2));
        assert_eq!((st.rows(), st.received, st.sessions), (0, 0, 2));
        st.ingest(rows(1, &[3])); // the old sim's last datagram
        assert_eq!(st.rows(), 0);
        st.ingest(rows(2, &[0]));
        assert_eq!(st.rows(), 1);
    }

    #[test]
    fn keeps_only_the_window() {
        let mut st = Store::new(1.0);
        st.ingest(schema(1));
        st.ingest(rows(1, &(0..500).collect::<Vec<_>>()));
        // 1 s at 100 Hz: rows 399..=499.
        assert_eq!(st.rows(), 101);
        assert_eq!(st.latest_time(), Some(4.99));
    }

    #[test]
    fn bins_keep_every_extreme() {
        let mut st = Store::new(10.0);
        st.ingest(schema(1));
        // 10 s of a 1 Hz sine at 100 Hz, with one single-sample spike.
        let seqs: Vec<u64> = (0..=1000).collect();
        let values = seqs
            .iter()
            .flat_map(|&s| {
                let t = s as f64 / 100.0;
                [t, if s == 333 { 5.0 } else { (std::f64::consts::TAU * t).sin() }]
            })
            .collect();
        st.ingest(Message::Rows { session: 1, width: 2, seqs, values });
        let bins = st.bins(1, 50); // 20 samples per bin
        assert!(bins.iter().all(Option::is_some));
        let hi = bins.iter().flatten().map(|b| b.1).fold(f64::MIN, f64::max);
        assert_eq!(hi, 5.0, "a one-sample spike survives binning");
        // Bin 16 holds t = 3.2 .. 3.4 s (the spike at 3.33 s).
        assert_eq!(bins[16].unwrap().1, 5.0);
        let (lo, _) = st.range(1).unwrap();
        assert!((lo + 1.0).abs() < 1e-9);
        // Time channel: bins run oldest to newest, left to right.
        let t = st.bins(0, 10);
        assert!(t.windows(2).all(|w| w[0].unwrap().1 <= w[1].unwrap().0));
    }
}
