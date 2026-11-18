//! Time per phase of a physics step, measured headless (APE-318).
//!
//! The Tracy zones in [`crate::profile`] show the split only with the
//! `tracy` feature and the profiler attached. This module measures a few
//! named phases in every build, cheaply enough to leave on in `drive
//! preview` and `drive lap`, and reports each phase's time per step as
//! p50 / p95 / p99 in their `--summary`.
//!
//! The times are exclusive: entering a phase pauses the one it is nested
//! in (the ground queries inside the car's step are charged to
//! [`Phase::Surface`], not to [`Phase::Car`] as well), and the time inside
//! a step that no phase claims is [`Phase::Other`]. So a step's phases add
//! up to the whole step.
//!
//! Use:
//!
//! ```
//! use apex_core::phase::{self, Phase, PhaseTimes};
//!
//! phase::record_on_this_thread(true);
//! let mut times = PhaseTimes::new();
//! for _ in 0..3 {
//!     phase::begin_step();
//!     {
//!         let _phase = phase::enter(Phase::Car);
//!         // ... the car's step; a nested phase::enter pauses Car ...
//!     }
//!     phase::end_step(&mut times);
//! }
//! assert_eq!(times.steps(), 3);
//! ```
//!
//! Off (the default on every thread) [`enter`] reads one thread-local
//! flag and returns a guard that does nothing, so the car's step costs the
//! same in tests and tools that never turn it on. On, each phase boundary
//! reads the clock once (`Instant::now`, ~25 ns on Windows); a step of the
//! FF1600 crosses about 20 of them.
//!
//! The clock is wall time. It is only ever read into [`PhaseTimes`]: the
//! physics never sees it, so stepping is the same with it on or off
//! (CONVENTIONS, "Time").
//!
//! The per-thread state is fixed-size `Cell`s and [`PhaseTimes`] fixed
//! histograms allocated once, so timing a step allocates nothing.

// Run every step: no Arc, Mutex, RefCell or HashMap (docs/ARCHITECTURE.md).
#![deny(clippy::disallowed_types)]

use std::cell::Cell;
use std::time::{Duration, Instant};

/// A named part of a physics step. The numbering is the order of
/// [`Phase::ALL`] and of the summaries' tables.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(u8)]
pub enum Phase {
    /// In the step, in no named phase: the lap timer, the FFB command,
    /// the replay tape, the tool's own statistics.
    Other,
    /// The car's own step: kinematics, suspension, aero, brakes, fuel and
    /// the body's integration (`Car::step` less the phases below).
    Car,
    /// Ground queries under the wheels: the surface and the tire's
    /// envelope over it.
    Surface,
    /// The tire model: contact forces, slip, bristles and heat
    /// (`Wheel::update_contact`).
    Tires,
    /// The driveline solve and the wheels' spin (`Drivetrain::step`,
    /// `Wheel::integrate_spin`, the shafts' twist).
    Drivetrain,
    /// The barrier walls: contact before the step, impulse and scrape
    /// after it.
    Barriers,
    /// The robot driver's controls.
    Robot,
    /// The robot's marshal: is the car stuck or off, and where it goes
    /// back on.
    Marshal,
    /// The sound tap: the audio frame for the synth.
    Sound,
    /// Telemetry: building the row and publishing it (stream, recorder).
    Telemetry,
}

/// How many phases there are.
pub const COUNT: usize = 10;

impl Phase {
    /// Every phase, in order.
    pub const ALL: [Phase; COUNT] = [
        Phase::Other,
        Phase::Car,
        Phase::Surface,
        Phase::Tires,
        Phase::Drivetrain,
        Phase::Barriers,
        Phase::Robot,
        Phase::Marshal,
        Phase::Sound,
        Phase::Telemetry,
    ];

    /// The phase's key in summaries.
    pub const fn name(self) -> &'static str {
        match self {
            Phase::Other => "other",
            Phase::Car => "car",
            Phase::Surface => "surface",
            Phase::Tires => "tires",
            Phase::Drivetrain => "drivetrain",
            Phase::Barriers => "barriers",
            Phase::Robot => "robot",
            Phase::Marshal => "marshal",
            Phase::Sound => "sound",
            Phase::Telemetry => "telemetry",
        }
    }

    const fn index(self) -> usize {
        self as usize
    }
}

/// The calling thread's clock: whether it records, the phase it is in,
/// since when, and each phase's time in this step so far [ns]; with an
/// allocation count to read, each phase's allocations too.
struct Clock {
    on: Cell<bool>,
    current: Cell<Phase>,
    since: Cell<Option<Instant>>,
    spent: [Cell<u64>; COUNT],
    crossings: Cell<u32>,
    allocations: Cell<Option<fn() -> u64>>,
    allocated_at: Cell<u64>,
    allocated: [Cell<u64>; COUNT],
}

impl Clock {
    /// Charge the time (and allocations) since the last boundary to the
    /// current phase.
    #[inline]
    fn charge(&self, now: Instant) {
        let k = self.current.get().index();
        if let Some(since) = self.since.get() {
            let cell = &self.spent[k];
            cell.set(cell.get() + nanos(now.saturating_duration_since(since)));
        }
        if let Some(count) = self.allocations.get() {
            let n = count();
            let cell = &self.allocated[k];
            cell.set(cell.get() + n.saturating_sub(self.allocated_at.get()));
            self.allocated_at.set(n);
        }
        self.since.set(Some(now));
        self.crossings.set(self.crossings.get() + 1);
    }
}

thread_local! {
    static CLOCK: Clock = const {
        Clock {
            on: Cell::new(false),
            current: Cell::new(Phase::Other),
            since: Cell::new(None),
            spent: [const { Cell::new(0) }; COUNT],
            crossings: Cell::new(0),
            allocations: Cell::new(None),
            allocated_at: Cell::new(0),
            allocated: [const { Cell::new(0) }; COUNT],
        }
    };
}

/// Count each phase's heap allocations too, on the calling thread:
/// `count` is the thread's allocations so far (`apex_platform::alloc_count`
/// in a binary that installs its counting allocator; this crate cannot
/// install one). [`end_step`] returns them.
pub fn count_allocations_with(count: Option<fn() -> u64>) {
    CLOCK.with(|c| c.allocations.set(count));
}

fn nanos(d: Duration) -> u64 {
    u64::try_from(d.as_nanos()).unwrap_or(u64::MAX)
}

/// Turn the phase clock on or off on the calling thread (off on every
/// thread until turned on).
pub fn record_on_this_thread(on: bool) {
    CLOCK.with(|c| {
        c.on.set(on);
        c.since.set(None);
        c.current.set(Phase::Other);
    });
}

/// Whether the calling thread records phases.
pub fn recording() -> bool {
    CLOCK.with(|c| c.on.get())
}

/// Whether the environment allows the clock: `APEX_PHASE_TIMES=0` turns
/// it off, to measure what it costs (the run's busy time with and without).
pub fn allowed_by_env() -> bool {
    std::env::var_os("APEX_PHASE_TIMES").is_none_or(|v| v != "0")
}

/// While held, the calling thread's time goes to the phase it entered;
/// dropped, back to the phase it was in.
#[derive(Debug)]
#[must_use = "the phase ends when the guard is dropped"]
pub struct PhaseGuard {
    /// The phase to go back to; None when the clock is off.
    back_to: Option<Phase>,
}

/// Enter `phase` until the guard drops. Does nothing (one flag read)
/// while the calling thread does not record.
#[inline]
pub fn enter(phase: Phase) -> PhaseGuard {
    let back_to = CLOCK.with(|c| {
        if !c.on.get() || c.since.get().is_none() {
            return None;
        }
        c.charge(Instant::now());
        Some(c.current.replace(phase))
    });
    PhaseGuard { back_to }
}

impl Drop for PhaseGuard {
    #[inline]
    fn drop(&mut self) {
        if let Some(back_to) = self.back_to {
            CLOCK.with(|c| {
                if c.since.get().is_some() {
                    c.charge(Instant::now());
                    c.current.set(back_to);
                }
            });
        }
    }
}

/// Start a step on the calling thread: every phase's time to zero, the
/// clock running in [`Phase::Other`]. Does nothing while off.
#[inline]
pub fn begin_step() {
    CLOCK.with(|c| {
        if !c.on.get() {
            return;
        }
        for (s, a) in c.spent.iter().zip(&c.allocated) {
            s.set(0);
            a.set(0);
        }
        if let Some(count) = c.allocations.get() {
            c.allocated_at.set(count());
        }
        c.current.set(Phase::Other);
        c.crossings.set(0);
        c.since.set(Some(Instant::now()));
    });
}

/// End the step begun by [`begin_step`] and add its phases to `times`.
/// Returns each phase's allocations in the step (zeros without
/// [`count_allocations_with`]). Does nothing while off, or outside a
/// step.
#[inline]
pub fn end_step(times: &mut PhaseTimes) -> [u64; COUNT] {
    CLOCK.with(|c| {
        if !c.on.get() || c.since.get().is_none() {
            return [0; COUNT];
        }
        c.charge(Instant::now());
        let spent: [u64; COUNT] = std::array::from_fn(|i| c.spent[i].get());
        // The step's own end is not a phase boundary.
        times.add(&spent, c.crossings.get() - 1);
        c.since.set(None);
        c.current.set(Phase::Other);
        std::array::from_fn(|i| c.allocated[i].get())
    })
}

/// Buckets of the log-linear histogram: exact below 64 ns, then 32 per
/// power of two (each ~3 % wide) up to 2^40 ns (~18 min).
const LINEAR: usize = 64;
const SUB: usize = 32;
const OCTAVES: usize = 34;
const BUCKETS: usize = LINEAR + OCTAVES * SUB;

/// The bucket of a time [ns].
fn bucket(ns: u64) -> usize {
    if ns < LINEAR as u64 {
        return ns as usize;
    }
    let e = 63 - ns.leading_zeros() as usize; // >= 6
    if e >= 6 + OCTAVES {
        return BUCKETS - 1;
    }
    let m = ((ns >> (e - 5)) as usize) & (SUB - 1);
    LINEAR + (e - 6) * SUB + m
}

/// The middle of a bucket [ns].
fn bucket_mid(b: usize) -> f64 {
    if b < LINEAR {
        return b as f64;
    }
    let (e, m) = ((b - LINEAR) / SUB + 6, (b - LINEAR) % SUB);
    let width = (1u64 << (e - 5)) as f64;
    (SUB + m) as f64 * width + 0.5 * width
}

/// One phase's time per step [us]: the mean (exact) and percentiles
/// (from the histogram, within ~1.5 %).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Spread {
    pub mean: f64,
    pub p50: f64,
    pub p95: f64,
    pub p99: f64,
    pub max: f64,
}

/// A histogram of time per step for each phase and the whole step,
/// allocated once (~50 kB), then filled without allocating.
#[derive(Debug, Clone)]
pub struct PhaseTimes {
    /// `COUNT` phases, then the step's total.
    counts: Box<[[u32; BUCKETS]; COUNT + 1]>,
    sum_ns: [u64; COUNT + 1],
    max_ns: [u64; COUNT + 1],
    steps: u64,
    crossings: u64,
}

impl Default for PhaseTimes {
    fn default() -> Self {
        Self::new()
    }
}

impl PhaseTimes {
    pub fn new() -> Self {
        Self { counts: Box::new([[0; BUCKETS]; COUNT + 1]), sum_ns: [0; COUNT + 1], max_ns: [0; COUNT + 1], steps: 0, crossings: 0 }
    }

    /// Add one step: each phase's time in it [ns] and the phase
    /// boundaries it crossed.
    pub fn add(&mut self, spent: &[u64; COUNT], crossings: u32) {
        let total: u64 = spent.iter().sum();
        for (k, &ns) in spent.iter().chain(std::iter::once(&total)).enumerate() {
            let b = &mut self.counts[k][bucket(ns)];
            *b = b.saturating_add(1);
            self.sum_ns[k] += ns;
            self.max_ns[k] = self.max_ns[k].max(ns);
        }
        self.steps += 1;
        self.crossings += u64::from(crossings);
    }

    /// Steps added.
    pub fn steps(&self) -> u64 {
        self.steps
    }

    /// Phase boundaries crossed per step, on average: what the clock
    /// costs is about this many clock reads.
    pub fn crossings_per_step(&self) -> f64 {
        if self.steps == 0 { 0.0 } else { self.crossings as f64 / self.steps as f64 }
    }

    /// A phase's time per step [us]; zeros before the first step.
    pub fn spread(&self, phase: Phase) -> Spread {
        self.spread_of(phase.index())
    }

    /// The whole step's time [us].
    pub fn total(&self) -> Spread {
        self.spread_of(COUNT)
    }

    fn spread_of(&self, k: usize) -> Spread {
        if self.steps == 0 {
            return Spread::default();
        }
        let counts = &self.counts[k];
        let quantile = |p: f64| {
            let rank = ((self.steps as f64 * p).ceil() as u64).max(1);
            let mut seen = 0u64;
            for (b, &n) in counts.iter().enumerate() {
                seen += u64::from(n);
                if seen >= rank {
                    return bucket_mid(b).min(self.max_ns[k] as f64) * 1e-3;
                }
            }
            self.max_ns[k] as f64 * 1e-3
        };
        Spread {
            mean: self.sum_ns[k] as f64 / self.steps as f64 * 1e-3,
            p50: quantile(0.50),
            p95: quantile(0.95),
            p99: quantile(0.99),
            max: self.max_ns[k] as f64 * 1e-3,
        }
    }

    /// One line per phase that took any time, for the console.
    pub fn lines(&self) -> Vec<String> {
        let mut lines = Vec::new();
        let row = |name: &str, s: Spread| format!("  {name:<11} mean {:6.2}  p50 {:6.2}  p95 {:6.2}  p99 {:6.2}  max {:7.1} us", s.mean, s.p50, s.p95, s.p99, s.max);
        for p in Phase::ALL {
            let s = self.spread(p);
            if s.max > 0.0 {
                lines.push(row(p.name(), s));
            }
        }
        lines.push(row("step", self.total()));
        lines
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spin(d: Duration) {
        let t = Instant::now();
        while t.elapsed() < d {
            std::hint::spin_loop();
        }
    }

    #[test]
    fn buckets_are_ordered_and_hold_their_values() {
        let mut last = 0;
        for ns in (0..100_000u64).chain([1 << 20, 1 << 30, (1 << 40) - 1]) {
            let b = bucket(ns);
            assert!(b >= last, "{ns}");
            last = b;
            let mid = bucket_mid(b);
            assert!((mid - ns as f64).abs() <= 0.02 * ns as f64 + 0.5, "{ns} -> {mid}");
        }
        assert_eq!(bucket(u64::MAX), BUCKETS - 1);
    }

    #[test]
    fn phases_are_exclusive_and_add_up_to_the_step() {
        record_on_this_thread(true);
        let mut times = PhaseTimes::new();
        for _ in 0..5 {
            begin_step();
            {
                let _car = enter(Phase::Car);
                spin(Duration::from_micros(200));
                {
                    let _ground = enter(Phase::Surface);
                    spin(Duration::from_micros(100));
                }
            }
            end_step(&mut times);
        }
        record_on_this_thread(false);
        assert_eq!(times.steps(), 5);
        let (car, ground, total) = (times.spread(Phase::Car), times.spread(Phase::Surface), times.total());
        // At least as long as spun (the mean is exact; a percentile is
        // its bucket's middle, within ~1.6 %), and not much more.
        assert!(car.mean >= 200.0 && car.mean < 400.0 && car.p50 >= 0.98 * 200.0, "{car:?}");
        assert!(ground.mean >= 100.0 && ground.mean < 300.0 && ground.p50 >= 0.98 * 100.0, "{ground:?}");
        // The parts add up to the whole (means are exact).
        let sum: f64 = Phase::ALL.iter().map(|&p| times.spread(p).mean).sum();
        assert!((sum - total.mean).abs() < 1e-6, "{sum} vs {}", total.mean);
        // Four boundaries per step: into Car, into Surface, out of both.
        assert_eq!(times.crossings_per_step(), 4.0);
    }

    #[test]
    fn allocations_go_to_the_phase_that_made_them() {
        thread_local! {
            static MADE: Cell<u64> = const { Cell::new(0) };
        }
        let make = |n: u64| MADE.with(|m| m.set(m.get() + n));
        record_on_this_thread(true);
        count_allocations_with(Some(|| MADE.with(Cell::get)));
        let mut times = PhaseTimes::new();
        make(5); // before the step: not counted
        begin_step();
        make(1);
        {
            let _tires = enter(Phase::Tires);
            make(2);
            {
                let _ground = enter(Phase::Surface);
                make(3);
            }
        }
        let by_phase = end_step(&mut times);
        record_on_this_thread(false);
        count_allocations_with(None);
        let mut want = [0; COUNT];
        (want[Phase::Other.index()], want[Phase::Tires.index()], want[Phase::Surface.index()]) = (1, 2, 3);
        assert_eq!(by_phase, want);
    }

    #[test]
    fn off_it_records_nothing() {
        record_on_this_thread(false);
        let mut times = PhaseTimes::new();
        begin_step();
        let guard = enter(Phase::Tires);
        assert!(guard.back_to.is_none());
        drop(guard);
        end_step(&mut times);
        assert_eq!(times.steps(), 0);
        assert_eq!(times.total(), Spread::default());
    }

    #[test]
    fn a_phase_outside_a_step_is_not_charged() {
        record_on_this_thread(true);
        let mut times = PhaseTimes::new();
        {
            let _robot = enter(Phase::Robot);
        }
        begin_step();
        end_step(&mut times);
        record_on_this_thread(false);
        assert_eq!(times.steps(), 1);
        assert_eq!(times.spread(Phase::Robot), Spread::default());
    }
}
