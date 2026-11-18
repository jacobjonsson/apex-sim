//! What each physics step costs, headless (APE-318): time per phase
//! (`apex_core::phase`) and heap allocations (`apex_platform::alloc_count`,
//! the drive binary's global allocator), for the preview's and the lap's
//! `--summary` and console; and the render thread's allocations per frame
//! (`FrameMeter`, APE-326).
//!
//! The preview's `physics_busy_us` is the whole loop (several steps when
//! it catches up, the snapshot to the renderer); this is per step, split
//! by phase. `APEX_PHASE_TIMES=0` turns the phase clock off, to measure
//! what it costs (compare the busy time, or the lap's real-time factor).
//!
//! The clock times every [`TIMED_EVERY`]th step: a timed step crosses
//! ~30 phase boundaries at a clock read each, ~2 us of a ~50 us step, so
//! timing every step showed in the preview's busy time (+2.3 us at p50).
//! Allocations are counted every step (two thread-local reads); which
//! phase made them is known in the timed steps.

use apex_core::phase::{self, COUNT, Phase, PhaseTimes, Spread};
use apex_platform::alloc_count::{self, Allocations};
use serde::Serialize;
use std::collections::BTreeMap;

/// The phase clock times one step in this many: 7, prime to the sound
/// tap's 5-step period and the like, so no stage is always or never in
/// the timed steps. 12 s of preview still gives ~1700 timed steps.
pub(crate) const TIMED_EVERY: u64 = 7;

/// Steps before allocations count as the steady state's: the first
/// second, while buffers grow to their size (the robot's plan, the lap
/// timer's first lap, the tape's first block).
pub(crate) const WARMUP_STEPS: u64 = 1000;

/// Allocations over a run of steps.
#[derive(Debug, Clone, Default, Serialize)]
pub(crate) struct AllocTally {
    pub(crate) steps: u64,
    /// Steps that allocated at all.
    pub(crate) steps_allocating: u64,
    pub(crate) allocations: u64,
    pub(crate) bytes: u64,
    pub(crate) most_in_a_step: u64,
    /// The first step that allocated (counted from the run's first).
    pub(crate) first_allocating_step: Option<u64>,
    /// Where they were made, in the timed steps (one in [`TIMED_EVERY`],
    /// with the phase clock on): the phases that allocated.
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

/// The render thread's heap allocations per frame (APE-326): the whole
/// loop, from the window's messages to the shot written. The first
/// second's frames apart (buffers growing to their size, the track's
/// maps laid), and the screenshot and video frames (a shot is copied out
/// and encoded). The tallies count frames where they say steps.
#[derive(Debug, Clone, Default, Serialize)]
pub(crate) struct FrameAllocations {
    warmup_frames: u64,
    warmup: AllocTally,
    pub(crate) steady: AllocTally,
    shots: AllocTally,
}

/// Counts the render thread's allocations frame by frame, for the
/// summary's `render_allocations` and the console.
#[derive(Debug)]
pub(crate) struct FrameMeter {
    counting: bool,
    at_begin: Allocations,
    frame: u64,
    tally: FrameAllocations,
}

impl FrameMeter {
    /// On the render thread, before its loop.
    pub(crate) fn on_this_thread() -> Self {
        Self { counting: alloc_count::installed(), at_begin: Allocations::default(), frame: 0, tally: FrameAllocations::default() }
    }

    #[inline]
    pub(crate) fn begin(&mut self) {
        self.at_begin = alloc_count::this_thread();
    }

    /// The frame ends: in the first second (or one that laid the track's
    /// maps), a screenshot or video frame, or a steady one.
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

    /// None unless the counting allocator is installed.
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

/// One phase's time per step [us].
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

/// The summary's `physics_phases_us`.
#[derive(Debug, Clone, Serialize)]
pub(crate) struct PhaseSummary {
    /// Steps timed: one in `timed_every`.
    steps: u64,
    timed_every: u64,
    /// Phase boundaries crossed per step: about as many clock reads.
    crossings_per_step: f64,
    /// Each phase's exclusive time per step; they add up to `step`.
    phases: BTreeMap<&'static str, PhaseSpread>,
    step: PhaseSpread,
}

/// The summary's `physics_allocations`: after the first second, and in it.
#[derive(Debug, Clone, Serialize)]
pub(crate) struct AllocSummary {
    warmup_steps: u64,
    warmup: AllocTally,
    pub(crate) steady: AllocTally,
}

/// Times and counts each step of the physics thread it is made on.
#[derive(Debug)]
pub(crate) struct StepMeter {
    times: PhaseTimes,
    timing: bool,
    counting: bool,
    at_begin: Allocations,
    step: u64,
    /// This step is timed.
    timed: bool,
    warmup: AllocTally,
    steady: AllocTally,
}

fn allocations_so_far() -> u64 {
    alloc_count::this_thread().count
}

impl StepMeter {
    /// On the physics thread, before its loop: turns this thread's phase
    /// clock on (unless `APEX_PHASE_TIMES=0`).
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
        // Untimed steps leave the clock stopped: their phases cost a
        // flag read each.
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

    /// The phases' times; None with the clock off or before a step.
    pub(crate) fn phases(&self) -> Option<PhaseSummary> {
        (self.timing && self.times.steps() > 0).then(|| PhaseSummary {
            steps: self.times.steps(),
            timed_every: TIMED_EVERY,
            crossings_per_step: self.times.crossings_per_step(),
            phases: Phase::ALL.iter().map(|&p| (p.name(), self.times.spread(p).into())).collect(),
            step: self.times.total().into(),
        })
    }

    /// The allocations; None unless the counting allocator is installed.
    pub(crate) fn allocations(&self) -> Option<AllocSummary> {
        (self.counting && self.step > 0).then(|| AllocSummary { warmup_steps: WARMUP_STEPS, warmup: self.warmup.clone(), steady: self.steady.clone() })
    }

    /// Both, for the console.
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
