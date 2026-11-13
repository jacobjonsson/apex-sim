//! Telemetry recording.
//!
//! Every subsystem exposes its internals as named, unit-tagged channels so
//! they can be logged, plotted and compared against real-world data. This is
//! the in-memory recorder; [`stream`] sends rows live to a plotter
//! (`tools/telemetry-plot`).

pub mod stream;

use std::io::{self, Write};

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

/// Row-major sample storage: one row per recorded instant, one column per channel.
#[derive(Debug, Clone)]
pub struct Recorder {
    channels: Vec<Channel>,
    samples: Vec<f64>,
}

impl Recorder {
    pub fn new(channels: Vec<Channel>) -> Self {
        Self::with_capacity(channels, 0)
    }

    pub fn with_capacity(channels: Vec<Channel>, rows: usize) -> Self {
        assert!(!channels.is_empty(), "a recorder needs at least one channel");
        let samples = Vec::with_capacity(rows * channels.len());
        Self { channels, samples }
    }

    pub fn channels(&self) -> &[Channel] {
        &self.channels
    }

    pub fn channel_index(&self, name: &str) -> Option<usize> {
        self.channels.iter().position(|c| c.name == name)
    }

    pub fn rows(&self) -> usize {
        self.samples.len() / self.channels.len()
    }

    /// Append one row. `row` must have exactly one value per channel.
    pub fn record(&mut self, row: &[f64]) {
        assert_eq!(row.len(), self.channels.len(), "telemetry row width mismatch");
        self.samples.extend_from_slice(row);
    }

    pub fn row(&self, i: usize) -> &[f64] {
        let n = self.channels.len();
        &self.samples[i * n..(i + 1) * n]
    }

    pub fn column(&self, index: usize) -> impl Iterator<Item = f64> + '_ {
        assert!(index < self.channels.len(), "channel index out of range");
        self.samples.iter().skip(index).step_by(self.channels.len()).copied()
    }

    /// CSV with a `name [unit]` header row. Values use Rust's shortest
    /// round-trip float formatting, so nothing is lost.
    pub fn write_csv<W: Write>(&self, mut w: W) -> io::Result<()> {
        let header: Vec<String> =
            self.channels.iter().map(|c| format!("{} [{}]", c.name, c.unit)).collect();
        writeln!(w, "{}", header.join(","))?;
        for i in 0..self.rows() {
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

#[cfg(test)]
mod tests {
    use super::*;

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
}
