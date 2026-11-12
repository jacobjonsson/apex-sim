//! Fixed-step simulation clock.
//!
//! Physics always advances in identical steps, independent of frame rate.
//! Wall-clock time is fed in by the caller; the clock answers "how many
//! physics steps should run now" and "how far between the last two physics
//! states is the present" (for render interpolation).
//!
//! Time is accumulated in integer nanoseconds so step scheduling is exact and
//! reproducible: the same sequence of `advance` calls always yields the same
//! sequence of step counts.

use std::time::Duration;

#[derive(Debug, Clone)]
pub struct FixedStep {
    step_ns: u64,
    accumulator_ns: u64,
    max_steps_per_advance: u32,
    tick: u64,
}

/// What the caller should do after an [`FixedStep::advance`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StepPlan {
    /// Number of physics steps to run now.
    pub steps: u32,
    /// Fraction (0..1) of a step that has elapsed beyond the last step:
    /// interpolate rendered state between the previous and current physics state.
    pub alpha: f64,
    /// Wall time thrown away because the simulation could not keep up
    /// (more than `max_steps_per_advance` were due). Non-zero means a hitch.
    pub dropped: Duration,
}

impl FixedStep {
    /// `rate_hz` physics steps per second. `max_steps_per_advance` bounds the
    /// catch-up work after a stall so a slow frame cannot snowball.
    pub fn from_rate_hz(rate_hz: u32, max_steps_per_advance: u32) -> Self {
        assert!(rate_hz > 0, "physics rate must be positive");
        assert!(max_steps_per_advance > 0, "must allow at least one step");
        Self {
            step_ns: 1_000_000_000 / u64::from(rate_hz),
            accumulator_ns: 0,
            max_steps_per_advance,
            tick: 0,
        }
    }

    /// Step length in seconds. This is exactly the value physics integrates with.
    pub fn dt(&self) -> f64 {
        self.step_ns as f64 * 1e-9
    }

    pub fn step_duration(&self) -> Duration {
        Duration::from_nanos(self.step_ns)
    }

    /// Total number of steps scheduled so far.
    pub fn tick(&self) -> u64 {
        self.tick
    }

    /// Simulation time in seconds at the current tick.
    pub fn sim_time(&self) -> f64 {
        (u128::from(self.tick) * u128::from(self.step_ns)) as f64 * 1e-9
    }

    pub fn advance(&mut self, elapsed: Duration) -> StepPlan {
        let elapsed_ns = u64::try_from(elapsed.as_nanos()).unwrap_or(u64::MAX);
        self.accumulator_ns = self.accumulator_ns.saturating_add(elapsed_ns);

        let due = self.accumulator_ns / self.step_ns;
        let steps = due.min(u64::from(self.max_steps_per_advance));
        self.accumulator_ns -= steps * self.step_ns;

        let mut dropped_ns = 0;
        if due > steps {
            let keep = self.accumulator_ns % self.step_ns;
            dropped_ns = self.accumulator_ns - keep;
            self.accumulator_ns = keep;
        }

        self.tick += steps;
        StepPlan {
            steps: steps as u32,
            alpha: self.accumulator_ns as f64 / self.step_ns as f64,
            dropped: Duration::from_nanos(dropped_ns),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: Duration = Duration::from_millis(1);
    const US: Duration = Duration::from_micros(1);

    #[test]
    fn schedules_whole_steps_and_carries_remainder() {
        let mut c = FixedStep::from_rate_hz(1000, 10);
        let p = c.advance(2500 * US);
        assert_eq!(p.steps, 2);
        assert!((p.alpha - 0.5).abs() < 1e-12);

        let p = c.advance(500 * US);
        assert_eq!(p.steps, 1);
        assert!(p.alpha.abs() < 1e-12);
        assert_eq!(c.tick(), 3);
        assert!((c.sim_time() - 0.003).abs() < 1e-12);
    }

    #[test]
    fn drops_time_after_a_stall_instead_of_spiralling() {
        let mut c = FixedStep::from_rate_hz(1000, 5);
        let p = c.advance(Duration::from_secs(1) + 300 * US);
        assert_eq!(p.steps, 5);
        assert_eq!(p.dropped, 995 * MS);
        assert!((p.alpha - 0.3).abs() < 1e-12);
    }

    #[test]
    fn identical_inputs_give_identical_schedules() {
        let frames: Vec<Duration> = (0..1000).map(|i| (16_000 + (i * 7919) % 2000) * US).collect();
        let run = || {
            let mut c = FixedStep::from_rate_hz(360, 8);
            frames.iter().map(|&f| c.advance(f).steps).collect::<Vec<_>>()
        };
        assert_eq!(run(), run());
    }
}
