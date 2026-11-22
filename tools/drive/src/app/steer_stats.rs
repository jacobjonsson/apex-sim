//! The steering torque over each lap of `drive lap` (APE-371): the FF1600's
//! force-feedback baseline without a device.
//!
//! The signal is the physics' rim torque at 1 kHz (`CarOutput::
//! steering_torque`, N m), what the FFB thread is handed before its gain,
//! soft lock and column feel (those are device-side and not in a headless
//! lap), faded in over the FFB thread's ramp-in after the session starts as
//! the thread does (`FfbConfig::ramp_in`, 0.5 s): a device never gets the
//! step from nothing to the car's settled torque as it drops onto the grid
//! (8.3 N m in 10 ms without it). Per lap: the peak, 99th percentile and mean of |T|; the slew rate
//! |dT/dt| between steps, its peak and 99th percentile; the largest change
//! of T over any 10 ms; and the spikes, each time that 10 ms change rises
//! past [`SPIKE_STEP_NM`]. The same again over only the steps a front
//! wheel's contact patch is on a kerb, so a kerb strike can be told from a
//! fault.

use serde::Serialize;

/// Steps in the window of the largest change [1 kHz steps: 10 ms].
pub(crate) const WINDOW: usize = 10;

/// A change of rim torque over 10 ms larger than this is a spike [N m].
/// Half the FF1600's steady ramp-steer peak (9.6 N m, chassis-rig): a
/// step a driver's hands feel as a knock rather than a load building up.
pub(crate) const SPIKE_STEP_NM: f64 = 5.0;

/// What one lap's steering torque did, over all its steps or only those
/// on a kerb.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize)]
pub(crate) struct TorqueStats {
    /// Steps counted [1 kHz].
    pub steps: usize,
    pub peak_nm: f64,
    pub p99_nm: f64,
    pub mean_nm: f64,
    /// |dT/dt| between steps [N m/s].
    pub peak_slew_nm_s: f64,
    /// When it came, into the lap [s].
    pub peak_slew_at_s: f64,
    /// Where: the car's lap distance [m] (APE-376).
    pub peak_slew_at_m: f64,
    pub p99_slew_nm_s: f64,
    /// Largest |T(t) - T(t - 10 ms)| [N m].
    pub max_step_10ms_nm: f64,
    /// When it ended, into the lap [s].
    pub max_step_at_s: f64,
    /// Where: the car's lap distance [m].
    pub max_step_at_m: f64,
    /// Times the 10 ms change rose past [`SPIKE_STEP_NM`].
    pub spikes: usize,
}

/// One lap's steering torque.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize)]
pub(crate) struct SteeringLap {
    pub all: TorqueStats,
    /// Only the steps a front wheel is on a kerb.
    pub kerb: TorqueStats,
}

#[derive(Debug, Default)]
struct Samples {
    torque: Vec<f64>,
    slew: Vec<f64>,
    max_step: f64,
    max_step_at: f64,
    max_step_at_m: f64,
    peak_slew: f64,
    peak_slew_at: f64,
    peak_slew_at_m: f64,
    spikes: usize,
}

impl Samples {
    fn stats(&mut self) -> TorqueStats {
        let n = self.torque.len();
        if n == 0 {
            return TorqueStats::default();
        }
        let mean = self.torque.iter().sum::<f64>() / n as f64;
        TorqueStats {
            steps: n,
            peak_nm: percentile(&mut self.torque, 1.0),
            p99_nm: percentile(&mut self.torque, 0.99),
            mean_nm: mean,
            peak_slew_nm_s: percentile(&mut self.slew, 1.0),
            peak_slew_at_s: self.peak_slew_at,
            peak_slew_at_m: self.peak_slew_at_m,
            p99_slew_nm_s: percentile(&mut self.slew, 0.99),
            max_step_10ms_nm: self.max_step,
            max_step_at_s: self.max_step_at,
            max_step_at_m: self.max_step_at_m,
            spikes: self.spikes,
        }
    }
}

/// The value below which `q` of `v` lie (nearest rank); 0 when empty.
fn percentile(v: &mut [f64], q: f64) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    v.sort_unstable_by(f64::total_cmp);
    let rank = ((q * v.len() as f64).ceil() as usize).clamp(1, v.len());
    v[rank - 1]
}

/// Watches the steering torque step by step; [`SteeringWatch::take`] ends
/// a lap. The signal runs on across laps (the slew and the 10 ms window
/// at a lap's start look back into the last).
#[derive(Debug)]
pub(crate) struct SteeringWatch {
    dt: f64,
    /// The FFB thread's fade-in from the session's start [s].
    ramp_in: f64,
    /// The last [`WINDOW`] + 1 torques, oldest first once full.
    ring: [f64; WINDOW + 1],
    seen: usize,
    /// Steps into the lap.
    lap_steps: usize,
    over: bool,
    all: Samples,
    kerb: Samples,
}

impl SteeringWatch {
    pub(crate) fn new(dt: f64, ramp_in: f64) -> Self {
        Self { dt, ramp_in, ring: [0.0; WINDOW + 1], seen: 0, lap_steps: 0, over: false, all: Samples::default(), kerb: Samples::default() }
    }

    /// One physics step: the rim torque [N m], whether a front wheel is
    /// on a kerb, and the car's lap distance [m].
    pub(crate) fn add(&mut self, torque: f64, on_kerb: bool, s: f64) {
        let since_start = self.seen as f64 * self.dt;
        let torque = if self.ramp_in > 0.0 { torque * (since_start / self.ramp_in).min(1.0) } else { torque };
        let k = self.seen % (WINDOW + 1);
        self.ring[k] = torque;
        let prev = (self.seen > 0).then(|| self.ring[(k + WINDOW) % (WINDOW + 1)]);
        let back = (self.seen >= WINDOW).then(|| self.ring[(k + 1) % (WINDOW + 1)]);
        self.seen += 1;
        self.lap_steps += 1;
        let at = self.lap_steps as f64 * self.dt;
        let slew = prev.map_or(0.0, |p| (torque - p).abs() / self.dt);
        let step = back.map_or(0.0, |b| (torque - b).abs());
        let over = step > SPIKE_STEP_NM;
        let spike = over && !self.over;
        self.over = over;
        for m in std::iter::once(&mut self.all).chain(on_kerb.then_some(&mut self.kerb)) {
            m.torque.push(torque.abs());
            if prev.is_some() {
                m.slew.push(slew);
                if slew > m.peak_slew {
                    m.peak_slew = slew;
                    m.peak_slew_at = at;
                    m.peak_slew_at_m = s;
                }
            }
            if step > m.max_step {
                m.max_step = step;
                m.max_step_at = at;
                m.max_step_at_m = s;
            }
            m.spikes += usize::from(spike);
        }
    }

    /// The lap's numbers; starts the next lap.
    pub(crate) fn take(&mut self) -> SteeringLap {
        let lap = SteeringLap { all: self.all.stats(), kerb: self.kerb.stats() };
        self.all = Samples::default();
        self.kerb = Samples::default();
        self.lap_steps = 0;
        lap
    }
}

impl SteeringLap {
    /// The console's line for the lap.
    pub(crate) fn text(&self) -> String {
        let a = &self.all;
        let k = &self.kerb;
        let kerb = if k.steps == 0 {
            "no kerbs".to_string()
        } else {
            format!(
                "on kerbs {:.2} s: peak {:.2}, p99 slew {:.0}, 10 ms step {:.2} N m, {} spikes",
                k.steps as f64 * 1e-3,
                k.peak_nm,
                k.p99_slew_nm_s,
                k.max_step_10ms_nm,
                k.spikes
            )
        };
        format!(
            "steering torque |T| peak {:.2} / p99 {:.2} / mean {:.2} N m, slew peak {:.0} at {:.2} s (s = {:.0} m) / p99 {:.0} N m/s, largest 10 ms step {:.2} N m at {:.2} s (s = {:.0} m), {} spikes (> {SPIKE_STEP_NM:.0} N m in 10 ms); {kerb}",
            a.peak_nm,
            a.p99_nm,
            a.mean_nm,
            a.peak_slew_nm_s,
            a.peak_slew_at_s,
            a.peak_slew_at_m,
            a.p99_slew_nm_s,
            a.max_step_10ms_nm,
            a.max_step_at_s,
            a.max_step_at_m,
            a.spikes
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f64 = 1e-3;

    #[test]
    fn a_ramp_has_its_slope_and_no_spikes() {
        let mut w = SteeringWatch::new(DT, 0.0);
        for i in 0..1000 {
            w.add(f64::from(i) * 0.002, false, 0.0); // 2 N m/s
        }
        let l = w.take();
        assert_eq!(l.all.steps, 1000);
        assert!((l.all.peak_nm - 1.998).abs() < 1e-9);
        assert!((l.all.mean_nm - 0.999).abs() < 1e-9);
        assert!((l.all.peak_slew_nm_s - 2.0).abs() < 1e-9, "{}", l.all.peak_slew_nm_s);
        assert!((l.all.max_step_10ms_nm - 0.02).abs() < 1e-9);
        assert_eq!(l.all.spikes, 0);
        assert_eq!(l.kerb, TorqueStats::default());
    }

    #[test]
    fn a_knock_on_a_kerb_counts_once_there_and_overall() {
        let mut w = SteeringWatch::new(DT, 0.0);
        for i in 0..200 {
            let t = if (100..120).contains(&i) { 8.0 } else { 1.0 };
            // 10 m a step: where it happened, along the lap.
            w.add(t, (95..125).contains(&i), 10.0 * f64::from(i));
        }
        let l = w.take();
        assert_eq!(l.all.peak_slew_at_m, 1000.0);
        assert_eq!(l.all.max_step_at_m, 1000.0);
        // Up 7 N m at step 100 and down at 120: two spikes.
        assert_eq!(l.all.spikes, 2);
        assert_eq!(l.kerb.spikes, 2);
        assert_eq!(l.kerb.steps, 30);
        assert!((l.all.peak_slew_nm_s - 7000.0).abs() < 1e-6);
        assert!((l.all.max_step_10ms_nm - 7.0).abs() < 1e-12);
        assert!((l.all.max_step_at_s - 0.101).abs() < 1e-12, "{}", l.all.max_step_at_s);
        assert!((l.kerb.peak_nm - 8.0).abs() < 1e-12);
        // The next lap starts clean but the signal carries on.
        w.add(1.0, false, 0.0);
        let next = w.take();
        assert_eq!(next.all.steps, 1);
        assert_eq!(next.all.spikes, 0);
        assert_eq!(next.all.peak_slew_nm_s, 0.0);
    }

    /// A car that starts with 8 N m on the rim is faded in, as the FFB
    /// thread does, so the start is no spike.
    #[test]
    fn the_start_is_faded_in() {
        let mut w = SteeringWatch::new(DT, 0.5);
        for _ in 0..1000 {
            w.add(8.0, false, 0.0);
        }
        let l = w.take();
        assert_eq!(l.all.spikes, 0);
        assert!((l.all.max_step_10ms_nm - 0.16).abs() < 1e-9, "{}", l.all.max_step_10ms_nm);
        assert!((l.all.peak_nm - 8.0).abs() < 1e-12);
    }

    #[test]
    fn percentiles_by_nearest_rank() {
        let mut v: Vec<f64> = (1..=100).map(f64::from).collect();
        assert_eq!(percentile(&mut v, 0.99), 99.0);
        assert_eq!(percentile(&mut v, 1.0), 100.0);
        assert_eq!(percentile(&mut [], 0.5), 0.0);
    }
}
