use apex_core::phase::{self, COUNT, Phase, PhaseTimes, Spread};
use apex_platform::alloc_count::{self, Allocations};
use serde::Serialize;
use std::collections::BTreeMap;

pub(crate) const TIMED_EVERY: u64 = 7;

pub(crate) const WARMUP_STEPS: u64 = 1000;

#[derive(Debug, Clone, Default, Serialize)]
pub(crate) struct AllocTally {
    pub(crate) steps: u64,
    pub(crate) steps_allocating: u64,
    pub(crate) allocations: u64,
    pub(crate) bytes: u64,
    pub(crate) most_in_a_step: u64,
    pub(crate) first_allocating_step: Option<u64>,
    pub(crate) by_phase: BTreeMap<&'static str, u64>,
}

impl AllocTally {
    fn add(&mut self, step: u64, a: Allocations, by_phase: &[u64; COUNT]) {
        self.steps += 1;
        if a.count > 0 {
            self.steps_allocating += 1;
            self.allocations += a.count;
            self.bytes += a.bytes;
            self.most_in_a_step = self.most_in_a_step.max(a.count);
            self.first_allocating_step.get_or_insert(step);
            for (p, &n) in Phase::ALL.iter().zip(by_phase).filter(|(_, n)| **n > 0) {
                *self.by_phase.entry(p.name()).or_default() += n;
            }
        }
    }
}

#[derive(Debug, Clone, Default, Serialize)]
pub(crate) struct FrameAllocations {
    warmup_frames: u64,
    warmup: AllocTally,
    pub(crate) steady: AllocTally,
    shots: AllocTally,
}

#[derive(Debug)]
pub(crate) struct FrameMeter {
    counting: bool,
    at_begin: Allocations,
    frame: u64,
    tally: FrameAllocations,
}

impl FrameMeter {
    pub(crate) fn on_this_thread() -> Self {
        Self { counting: alloc_count::installed(), at_begin: Allocations::default(), frame: 0, tally: FrameAllocations::default() }
    }

    #[inline]
    pub(crate) fn begin(&mut self) {
        self.at_begin = alloc_count::this_thread();
    }

    #[inline]
    pub(crate) fn end(&mut self, warmup: bool, shot: bool) {
        let made = alloc_count::this_thread() - self.at_begin;
        let t = &mut self.tally;
        let tally = if shot {
            &mut t.shots
        } else if warmup {
            t.warmup_frames += 1;
            &mut t.warmup
        } else {
            &mut t.steady
        };
        tally.add(self.frame, made, &[0; COUNT]);
        self.frame += 1;
    }

    pub(crate) fn allocations(&self) -> Option<FrameAllocations> {
        (self.counting && self.frame > 0).then(|| self.tally.clone())
    }

    pub(crate) fn print(&self) {
        if !self.counting || self.frame == 0 {
            return;
        }
        let (s, t) = (&self.tally.steady, &self.tally);
        let first = s.first_allocating_step.map_or(String::new(), |k| format!(", the first in frame {k}"));
        println!(
            "heap allocations on the render thread: {} in {} of {} frames after the first second, {} bytes, at most {} in a frame{first}; {} in the first {} frames; {} in {} screenshot and video frames",
            s.allocations, s.steps_allocating, s.steps, s.bytes, s.most_in_a_step, t.warmup.allocations, t.warmup_frames, t.shots.allocations, t.shots.steps
        );
    }
}

#[derive(Debug, Clone, Copy, Serialize)]
pub(crate) struct PhaseSpread {
    mean: f64,
    p50: f64,
    p95: f64,
    p99: f64,
    max: f64,
}

impl From<Spread> for PhaseSpread {
    fn from(s: Spread) -> Self {
        Self { mean: s.mean, p50: s.p50, p95: s.p95, p99: s.p99, max: s.max }
    }
}

#[derive(Debug, Clone, Serialize)]
pub(crate) struct PhaseSummary {
    steps: u64,
    timed_every: u64,
    crossings_per_step: f64,
    phases: BTreeMap<&'static str, PhaseSpread>,
    step: PhaseSpread,
}

#[derive(Debug, Clone, Serialize)]
pub(crate) struct AllocSummary {
    warmup_steps: u64,
    warmup: AllocTally,
    pub(crate) steady: AllocTally,
}

#[derive(Debug)]
pub(crate) struct StepMeter {
    times: PhaseTimes,
    timing: bool,
    counting: bool,
    at_begin: Allocations,
    step: u64,
    timed: bool,
    warmup: AllocTally,
    steady: AllocTally,
}

fn allocations_so_far() -> u64 {
    alloc_count::this_thread().count
}

impl StepMeter {
    pub(crate) fn on_this_thread() -> Self {
        let timing = phase::allowed_by_env();
        let counting = alloc_count::installed();
        phase::record_on_this_thread(timing);
        phase::count_allocations_with(counting.then_some(allocations_so_far as fn() -> u64));
        Self {
            times: PhaseTimes::new(),
            timing,
            counting,
            at_begin: Allocations::default(),
            step: 0,
            timed: false,
            warmup: AllocTally::default(),
            steady: AllocTally::default(),
        }
    }

    #[inline]
    pub(crate) fn begin(&mut self) {
        self.timed = self.timing && self.step.is_multiple_of(TIMED_EVERY);
        if self.timed {
            phase::begin_step();
        }
        self.at_begin = alloc_count::this_thread();
    }

    #[inline]
    pub(crate) fn end(&mut self) {
        let made = alloc_count::this_thread() - self.at_begin;
        let by_phase = if self.timed { phase::end_step(&mut self.times) } else { [0; COUNT] };
        let tally = if self.step < WARMUP_STEPS { &mut self.warmup } else { &mut self.steady };
        tally.add(self.step, made, &by_phase);
        self.step += 1;
    }

    pub(crate) fn phases(&self) -> Option<PhaseSummary> {
        (self.timing && self.times.steps() > 0).then(|| PhaseSummary {
            steps: self.times.steps(),
            timed_every: TIMED_EVERY,
            crossings_per_step: self.times.crossings_per_step(),
            phases: Phase::ALL.iter().map(|&p| (p.name(), self.times.spread(p).into())).collect(),
            step: self.times.total().into(),
        })
    }

    pub(crate) fn allocations(&self) -> Option<AllocSummary> {
        (self.counting && self.step > 0).then(|| AllocSummary { warmup_steps: WARMUP_STEPS, warmup: self.warmup.clone(), steady: self.steady.clone() })
    }

    pub(crate) fn print(&self) {
        if self.timing && self.times.steps() > 0 {
            println!(
                "physics per step by phase, exclusive ({} steps timed, one in {TIMED_EVERY}; {:.0} phase boundaries per step):",
                self.times.steps(),
                self.times.crossings_per_step()
            );
            for line in self.times.lines() {
                println!("{line}");
            }
        } else if !self.timing {
            println!("physics per step by phase: not timed (APEX_PHASE_TIMES=0)");
        }
        if self.counting && self.step > 0 {
            let s = &self.steady;
            let first = s.first_allocating_step.map_or(String::new(), |k| format!(", the first at step {k}"));
            let by: Vec<String> = s.by_phase.iter().map(|(p, n)| format!("{p} {n}")).collect();
            let by = if by.is_empty() { String::new() } else { format!(" ({})", by.join(", ")) };
            println!(
                "heap allocations on the physics thread: {}{by} in {} of {} steps after the first {WARMUP_STEPS}, {} bytes, at most {} in a step{first}; {} in the first {WARMUP_STEPS}",
                s.allocations, s.steps_allocating, s.steps, s.bytes, s.most_in_a_step, self.warmup.allocations
            );
        }
    }
}

impl Drop for StepMeter {
    fn drop(&mut self) {
        phase::record_on_this_thread(false);
        phase::count_allocations_with(None);
    }
}
