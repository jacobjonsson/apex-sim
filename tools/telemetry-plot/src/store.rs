use apex_core::telemetry::Channel;
use apex_core::telemetry::stream::Message;
use std::collections::VecDeque;

#[derive(Debug, Clone)]
pub struct Store {
    pub window: f64,
    session: Option<u32>,
    rate_hz: f64,
    channels: Vec<Channel>,
    seqs: VecDeque<u64>,
    columns: Vec<VecDeque<f64>>,
    expected: Option<u64>,
    pub received: u64,
    pub lost: u64,
    pub unidentified: u64,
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
            Message::Schema { session, rate_hz, channels, .. } => {
                if self.session != Some(session) || self.channels != channels || self.rate_hz != rate_hz {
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
            Message::Rows { session, width, seqs, values, .. } => {
                if self.session != Some(session) || width != self.channels.len() {
                    self.unidentified += seqs.len() as u64;
                    return;
                }
                for (seq, row) in seqs.into_iter().zip(values.chunks(width.max(1))) {
                    if let Some(e) = self.expected {
                        if seq < e {
                            continue;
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

    pub fn latest_time(&self) -> Option<f64> {
        self.seqs.back().map(|&s| s as f64 / self.rate_hz)
    }

    pub fn samples(&self, channel: usize) -> impl Iterator<Item = (u64, f64)> + '_ {
        self.columns.get(channel).into_iter().flat_map(|c| self.seqs.iter().copied().zip(c.iter().copied()))
    }

    pub fn latest(&self, channel: usize) -> Option<f64> {
        self.columns.get(channel)?.back().copied()
    }

    pub fn range(&self, channel: usize) -> Option<(f64, f64)> {
        self.columns.get(channel)?.iter().filter(|v| v.is_finite()).fold(None, |acc, &v| match acc {
            None => Some((v, v)),
            Some((lo, hi)) => Some((lo.min(v), hi.max(v))),
        })
    }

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

const MAX_LANES: usize = 16;

#[derive(Debug, Clone)]
pub struct Streams {
    window: f64,
    lanes: Vec<Store>,
}

impl Streams {
    pub fn new(window: f64) -> Self {
        Self { window, lanes: vec![Store::new(window)] }
    }

    pub fn primary(&self) -> &Store {
        &self.lanes[0]
    }

    pub fn lanes(&self) -> &[Store] {
        &self.lanes
    }

    pub fn lane(&self, lane: usize) -> Option<&Store> {
        self.lanes.get(lane)
    }

    pub fn session(&self) -> Option<u32> {
        self.lanes.iter().find_map(Store::session)
    }

    pub fn find(&self, name: &str) -> Option<(usize, usize)> {
        self.lanes.iter().enumerate().find_map(|(lane, st)| st.channel_index(name).map(|c| (lane, c)))
    }

    pub fn ingest(&mut self, msg: Message) {
        let (Message::Schema { lane, .. } | Message::Rows { lane, .. }) = &msg;
        let lane = usize::from(*lane);
        if lane >= MAX_LANES {
            return;
        }
        while self.lanes.len() <= lane {
            self.lanes.push(Store::new(self.window));
        }
        if let Message::Schema { session, .. } = &msg {
            for (i, st) in self.lanes.iter_mut().enumerate() {
                if i != lane && st.session().is_some_and(|s| s != *session) {
                    *st = Store::new(self.window);
                }
            }
        }
        self.lanes[lane].ingest(msg);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn schema(session: u32) -> Message {
        Message::Schema {
            session,
            lane: 0,
            rate_hz: 100.0,
            channels: vec![Channel::new("time", "s"), Channel::new("x", "m")],
        }
    }

    fn rows(session: u32, seqs: &[u64]) -> Message {
        Message::Rows {
            session,
            lane: 0,
            width: 2,
            seqs: seqs.to_vec(),
            values: seqs.iter().flat_map(|&s| [s as f64 / 100.0, (s as f64).sin()]).collect(),
        }
    }

    #[test]
    fn counts_gaps_as_lost_rows() {
        let mut st = Store::new(10.0);
        st.ingest(rows(1, &[0, 1]));
        st.ingest(schema(1));
        st.ingest(rows(1, &[5, 6, 7]));
        st.ingest(rows(1, &[10]));
        st.ingest(rows(1, &[9, 10]));
        assert_eq!((st.unidentified, st.received, st.lost, st.rows()), (2, 4, 2, 4));
        assert_eq!(st.latest(0), Some(0.1));
    }

    #[test]
    fn a_new_session_starts_over() {
        let mut st = Store::new(10.0);
        st.ingest(schema(1));
        st.ingest(rows(1, &[0, 1, 2]));
        st.ingest(schema(1));
        assert_eq!(st.rows(), 3);
        st.ingest(schema(2));
        assert_eq!((st.rows(), st.received, st.sessions), (0, 0, 2));
        st.ingest(rows(1, &[3]));
        assert_eq!(st.rows(), 0);
        st.ingest(rows(2, &[0]));
        assert_eq!(st.rows(), 1);
    }

    #[test]
    fn keeps_only_the_window() {
        let mut st = Store::new(1.0);
        st.ingest(schema(1));
        st.ingest(rows(1, &(0..500).collect::<Vec<_>>()));
        assert_eq!(st.rows(), 101);
        assert_eq!(st.latest_time(), Some(4.99));
    }

    #[test]
    fn bins_keep_every_extreme() {
        let mut st = Store::new(10.0);
        st.ingest(schema(1));
        let seqs: Vec<u64> = (0..=1000).collect();
        let values = seqs
            .iter()
            .flat_map(|&s| {
                let t = s as f64 / 100.0;
                [t, if s == 333 { 5.0 } else { (std::f64::consts::TAU * t).sin() }]
            })
            .collect();
        st.ingest(Message::Rows { session: 1, lane: 0, width: 2, seqs, values });
        let bins = st.bins(1, 50);
        assert!(bins.iter().all(Option::is_some));
        let hi = bins.iter().flatten().map(|b| b.1).fold(f64::MIN, f64::max);
        assert_eq!(hi, 5.0, "a one-sample spike survives binning");
        assert_eq!(bins[16].unwrap().1, 5.0);
        let (lo, _) = st.range(1).unwrap();
        assert!((lo + 1.0).abs() < 1e-9);
        let t = st.bins(0, 10);
        assert!(t.windows(2).all(|w| w[0].unwrap().1 <= w[1].unwrap().0));
    }

    fn lane_msg(session: u32, lane: u16, seqs: &[u64], value: f64) -> [Message; 2] {
        [
            Message::Schema { session, lane, rate_hz: 1000.0, channels: vec![Channel::new(format!("lane{lane}"), "-")] },
            Message::Rows { session, lane, width: 1, seqs: seqs.to_vec(), values: vec![value; seqs.len()] },
        ]
    }

    #[test]
    fn lanes_are_kept_apart() {
        let mut st = Streams::new(10.0);
        for m in lane_msg(1, 1, &[0, 1, 2, 5], 2.0).into_iter().chain(lane_msg(1, 0, &[0, 1], 1.0)) {
            st.ingest(m);
        }
        assert_eq!(st.find("lane0"), Some((0, 0)));
        assert_eq!(st.find("lane1"), Some((1, 0)));
        assert_eq!(st.find("nope"), None);
        let ffb = st.lane(1).unwrap();
        assert_eq!((ffb.received, ffb.lost, st.primary().received, st.primary().lost), (4, 2, 2, 0));
        assert_eq!(ffb.samples(0).collect::<Vec<_>>(), vec![(0, 2.0), (1, 2.0), (2, 2.0), (5, 2.0)]);
        st.ingest(lane_msg(2, 0, &[], 0.0)[0].clone());
        assert_eq!(st.lane(1).unwrap().session(), None);
        assert_eq!(st.session(), Some(2));
        st.ingest(lane_msg(2, 999, &[0], 0.0)[0].clone());
        assert_eq!(st.lanes().len(), 2);
    }
}
