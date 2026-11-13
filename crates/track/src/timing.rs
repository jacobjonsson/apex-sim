//! Lap timing: the start/finish line, three sectors and track limits.
//!
//! **Sectors.** The lap is split at two lines across the track (`sectors`
//! in the track file, default thirds of the lap). Each line crossing is
//! interpolated between steps, like the start/finish line.
//!
//! **Track limits.** The track is the asphalt including its painted edge
//! line: the edge is `width / 2` from the centreline. A tire is beyond the
//! limit when none of its tread touches the track (its inner tread edge is
//! past the line), and the car is beyond the limit when all four tires
//! are. The first excursion of a lap invalidates it; later ones are counted.
//! Kerbs are outside the edge, so riding one with two wheels is legal and
//! with four is not.
//!
//! **Validity.** An invalid lap is still timed and reported, but neither its
//! time nor its sectors count towards the best lap or the best sectors.
//! Reversing over the start/finish line voids the lap in progress; reversing
//! over a sector line takes that sector back (it is timed again when the
//! car crosses forward). A sector line that was never crossed (the car got
//! from one sector to the next some other way) invalidates the lap.

use crate::Track;
use apex_core::math::Vec3;

/// Sectors per lap.
pub const SECTORS: usize = 3;

/// The four tires' contact points (world, centre of each patch) and tread
/// widths, in the car's corner order.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WheelContacts {
    pub points: [Vec3; 4],
    /// Tread width [m]; 0 treats the tire as a point.
    pub tread_widths: [f64; 4],
}

/// Where the tires are relative to the track edge, from the last update.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LimitStatus {
    /// How far each tire's inner tread edge is past the track edge [m]:
    /// positive = that tire is wholly off the track.
    pub beyond: [f64; 4],
}

impl LimitStatus {
    pub fn wheels_off(&self) -> usize {
        self.beyond.iter().filter(|&&b| b > 0.0).count()
    }

    /// All four tires off the track: beyond the limit.
    pub fn all_off(&self) -> bool {
        self.wheels_off() == 4
    }

    /// The most-inside tire's distance past the edge [m]: the car is beyond
    /// the limit when this is positive; negative is the margin left.
    pub fn margin(&self) -> f64 {
        self.beyond.iter().copied().fold(f64::INFINITY, f64::min)
    }
}

/// Why a lap does not count.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InvalidReason {
    /// All four tires left the track.
    TrackLimits,
    /// A sector line was not crossed.
    MissedSector,
}

impl InvalidReason {
    pub fn describe(self) -> &'static str {
        match self {
            Self::TrackLimits => "track limits",
            Self::MissedSector => "missed a sector",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Invalidation {
    pub reason: InvalidReason,
    /// Where on the lap it happened [m].
    pub s: f64,
}

/// A completed lap.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lap {
    pub time: f64,
    /// Sector times [s]; they add up to `time`.
    pub sectors: [f64; SECTORS],
    /// Why the lap does not count, if it does not.
    pub invalid: Option<Invalidation>,
    /// Separate times all four tires left the track on this lap.
    pub excursions: u32,
}

impl Lap {
    pub fn valid(&self) -> bool {
        self.invalid.is_none()
    }
}

/// The lap being driven.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LapInProgress {
    /// When it started [s].
    pub start: f64,
    /// Times the sector lines were crossed [s] (index 0: end of sector 1).
    pub splits: [Option<f64>; SECTORS - 1],
    pub invalid: Option<Invalidation>,
    pub excursions: u32,
}

impl LapInProgress {
    fn new(start: f64) -> Self {
        Self { start, splits: [None; SECTORS - 1], invalid: None, excursions: 0 }
    }

    /// Sector times completed so far on this lap [s].
    pub fn sector_times(&self) -> [Option<f64>; SECTORS] {
        let mut out = [None; SECTORS];
        let mut prev = self.start;
        for (k, split) in self.splits.iter().enumerate() {
            if let Some(t) = *split {
                out[k] = Some(t - prev);
                prev = t;
            }
        }
        out
    }

    fn invalidate(&mut self, reason: InvalidReason, s: f64) -> Option<Invalidation> {
        if self.invalid.is_some() {
            return None;
        }
        let inv = Invalidation { reason, s };
        self.invalid = Some(inv);
        Some(inv)
    }
}

/// A sector just completed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SectorSplit {
    /// 0 = sector 1.
    pub index: usize,
    pub time: f64,
    /// Faster than the best valid lap's sector so far (and the lap is still
    /// valid). The best sectors themselves only change when a valid lap
    /// completes.
    pub personal_best: bool,
}

/// What happened in one update.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TimingEvents {
    pub sector: Option<SectorSplit>,
    pub lap: Option<Lap>,
    /// The lap in progress was just invalidated.
    pub invalidated: Option<Invalidation>,
}

/// Lap timing at the start/finish line (s = 0) and the sector lines, with
/// track limits.
#[derive(Debug, Clone, Default)]
pub struct LapTimer {
    hint: Option<usize>,
    last: Option<(f64, f64)>, // (s, time)
    lap: Option<LapInProgress>,
    limits: LimitStatus,
    /// The current spell with all four tires off has been counted against
    /// the lap in progress.
    off_counted: bool,
    best_sectors: [Option<f64>; SECTORS],
    pub laps: Vec<Lap>,
}

impl LapTimer {
    pub fn new() -> Self {
        Self::default()
    }

    /// Time into the current lap, if one is being timed.
    pub fn current(&self, time: f64) -> Option<f64> {
        self.lap.map(|l| time - l.start)
    }

    /// The lap being timed, if any.
    pub fn in_progress(&self) -> Option<&LapInProgress> {
        self.lap.as_ref()
    }

    /// Best valid lap time.
    pub fn best(&self) -> Option<f64> {
        self.laps.iter().filter(|l| l.valid()).map(|l| l.time).reduce(f64::min)
    }

    /// Best sector times over the valid laps.
    pub fn best_sectors(&self) -> [Option<f64>; SECTORS] {
        self.best_sectors
    }

    /// Sum of the best sectors: the lap the best sectors add up to.
    pub fn ideal(&self) -> Option<f64> {
        self.best_sectors.iter().copied().sum()
    }

    /// Tires against the track edge at the last update with wheels.
    pub fn limits(&self) -> LimitStatus {
        self.limits
    }

    /// Forget the lap in progress (after a reset); the next crossing starts
    /// a new one.
    pub fn abort(&mut self) {
        self.lap = None;
        self.last = None;
        self.hint = None;
        self.limits = LimitStatus::default();
        self.off_counted = false;
    }

    /// Feed the car's position (and, for track limits, its tires); returns
    /// what happened this step. Without `wheels` limits are not checked.
    pub fn update(&mut self, track: &Track, position: Vec3, wheels: Option<&WheelContacts>, time: f64) -> TimingEvents {
        let loc = track.locate(position, self.hint);
        self.hint = Some(loc.index);
        let length = track.length();
        let lines = track.sector_starts();
        let mut ev = TimingEvents::default();
        if let Some((s0, t0)) = self.last {
            // Progress this step, wrapped into [-L/2, L/2).
            let ds = (loc.s - s0 + 0.5 * length).rem_euclid(length) - 0.5 * length;
            // A jump of a quarter lap is not driving (a teleport, or the
            // nearest station flipping across an infield): ignore it.
            if ds.abs() < 0.25 * length && ds != 0.0 {
                for (k, &line) in lines.iter().enumerate() {
                    if ds > 0.0 {
                        // Forward: the line in (s0, s0 + ds].
                        let ahead = (line - s0).rem_euclid(length);
                        if ahead > 0.0 && ahead <= ds {
                            let crossing = t0 + ahead / ds * (time - t0);
                            self.forward(k, crossing, line, &mut ev);
                        }
                    } else {
                        // Backward: the line in (s0 + ds, s0] (the mirror of
                        // forward: standing on a line counts as past it).
                        let behind = (s0 - line).rem_euclid(length);
                        if behind < -ds {
                            self.backward(k);
                        }
                    }
                }
            }
        }
        self.last = Some((loc.s, time));

        if let Some(w) = wheels {
            for (i, (&p, &tread)) in w.points.iter().zip(&w.tread_widths).enumerate() {
                let at = track.locate(p, Some(loc.index));
                self.limits.beyond[i] = at.offset.abs() - 0.5 * tread - track.edge_offset_at(at.index);
            }
            if !self.limits.all_off() {
                self.off_counted = false;
            } else if !self.off_counted
                && let Some(lap) = &mut self.lap
            {
                // Each spell off counts once per lap: a lap started while
                // off (over the line on the grass) counts it too.
                self.off_counted = true;
                lap.excursions += 1;
                if let Some(inv) = lap.invalidate(InvalidReason::TrackLimits, loc.s) {
                    ev.invalidated = Some(inv);
                }
            }
        }
        ev
    }

    /// Crossed line `k` (0 = start/finish) forwards at `crossing`.
    fn forward(&mut self, k: usize, crossing: f64, s: f64, ev: &mut TimingEvents) {
        if k == 0 {
            if let Some(mut lap) = self.lap.take() {
                if lap.splits.iter().any(Option::is_none) {
                    ev.invalidated = ev.invalidated.or(lap.invalidate(InvalidReason::MissedSector, s));
                }
                let mut sectors = [0.0; SECTORS];
                let mut prev = lap.start;
                for (k, split) in lap.splits.iter().enumerate() {
                    if let Some(t) = *split {
                        sectors[k] = t - prev;
                        prev = t;
                    }
                }
                sectors[SECTORS - 1] = crossing - prev;
                let done = Lap { time: crossing - lap.start, sectors, invalid: lap.invalid, excursions: lap.excursions };
                ev.sector = Some(self.split(SECTORS - 1, sectors[SECTORS - 1], done.valid()));
                if done.valid() {
                    for (best, &t) in self.best_sectors.iter_mut().zip(&sectors) {
                        *best = Some(best.map_or(t, |b| b.min(t)));
                    }
                }
                self.laps.push(done);
                ev.lap = Some(done);
            }
            self.lap = Some(LapInProgress::new(crossing));
            self.off_counted = false;
            return;
        }
        let Some(mut lap) = self.lap else { return };
        if lap.splits[..k - 1].iter().any(Option::is_none)
            && let Some(inv) = lap.invalidate(InvalidReason::MissedSector, s)
        {
            ev.invalidated = Some(inv);
        }
        if lap.splits[k - 1].is_none() {
            let prev = lap.splits[..k - 1].iter().rev().find_map(|&t| t).unwrap_or(lap.start);
            lap.splits[k - 1] = Some(crossing);
            ev.sector = Some(self.split(k - 1, crossing - prev, lap.invalid.is_none()));
        }
        self.lap = Some(lap);
    }

    /// Crossed line `k` backwards.
    fn backward(&mut self, k: usize) {
        if k == 0 {
            self.lap = None;
        } else if let Some(lap) = &mut self.lap {
            lap.splits[k - 1] = None;
        }
    }

    fn split(&self, index: usize, time: f64, valid: bool) -> SectorSplit {
        let personal_best = valid && self.best_sectors[index].is_none_or(|b| time < b);
        SectorSplit { index, time, personal_best }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const OVAL: &str = r#"
        name = "test oval"
        width = 10.0
        roughness = 0.0
        points = [[0, 0, 0], [100, 0, 0], [200, 0, 0], [260, 60, 0], [200, 120, 0], [100, 120, 0], [0, 120, 0], [-60, 60, 0]]
    "#;

    fn oval() -> Track {
        Track::from_toml_str(OVAL).unwrap()
    }

    /// Centreline point at distance `s` (interpolated), `offset` m left.
    fn at(t: &Track, s: f64, offset: f64) -> Vec3 {
        let st = t.stations();
        let n = st.len();
        let ds = t.length() / n as f64;
        let s = s.rem_euclid(t.length());
        let i = (s / ds).floor() as usize % n;
        let f = s / ds - (s / ds).floor();
        let (a, b) = (st[i], st[(i + 1) % n]);
        a.centre + (b.centre - a.centre) * f + (a.left + (b.left - a.left) * f) * offset
    }

    /// A car-sized rectangle of contact points (1.3 m track, 2.4 m
    /// wheelbase) centred `offset` m left of the line at `s`.
    fn wheels(t: &Track, s: f64, offset: f64, tread: f64) -> WheelContacts {
        let points = [(1.2, 0.65), (1.2, -0.65), (-1.2, 0.65), (-1.2, -0.65)].map(|(x, y)| at(t, s + x, offset + y));
        WheelContacts { points, tread_widths: [tread; 4] }
    }

    struct Drive {
        timer: LapTimer,
        events: Vec<(f64, TimingEvents)>,
        time: f64,
        s: f64,
    }

    impl Drive {
        /// Start `before` m before the line (the out lap).
        fn new(t: &Track, before: f64) -> Self {
            Self { timer: LapTimer::new(), events: Vec::new(), time: 0.0, s: t.length() - before }
        }

        /// Drive `distance` m (negative: reverse) at `speed`, `offset` m left.
        fn run(&mut self, t: &Track, distance: f64, speed: f64, offset: impl Fn(f64) -> f64) {
            let dt = 0.01;
            let steps = (distance.abs() / (speed * dt)).round() as usize;
            let step = distance.signum() * speed * dt;
            for _ in 0..steps {
                self.time += dt;
                self.s += step;
                let off = offset(self.s.rem_euclid(t.length()));
                let w = wheels(t, self.s, off, 0.15);
                let ev = self.timer.update(t, at(t, self.s, off), Some(&w), self.time);
                if ev != TimingEvents::default() {
                    self.events.push((self.time, ev));
                }
            }
        }
    }

    #[test]
    fn sectors_split_the_lap_and_add_up() {
        let t = oval();
        let lines = t.sector_starts();
        let l = t.length();
        assert_eq!(lines[0], 0.0);
        assert!((lines[1] - l / 3.0).abs() < 1e-9 && (lines[2] - 2.0 * l / 3.0).abs() < 1e-9, "{lines:?}");
        let speed = 40.0;
        let mut d = Drive::new(&t, 30.0);
        d.run(&t, 30.0 + 2.0 * l + 10.0, speed, |_| 0.0);
        let laps = &d.timer.laps;
        assert_eq!(laps.len(), 2, "out lap untimed, then two laps");
        for lap in laps {
            assert!(lap.valid() && lap.excursions == 0);
            assert!((lap.time - l / speed).abs() < 0.02, "{} vs {}", lap.time, l / speed);
            for s in lap.sectors {
                assert!((s - l / 3.0 / speed).abs() < 0.02, "{:?}", lap.sectors);
            }
            assert!((lap.sectors.iter().sum::<f64>() - lap.time).abs() < 1e-9);
        }
        // Six sector events; the first lap's are all personal bests, the
        // second's (same pace, a hair either side) only where faster.
        let splits: Vec<SectorSplit> = d.events.iter().filter_map(|(_, e)| e.sector).collect();
        assert_eq!(splits.iter().map(|s| s.index).collect::<Vec<_>>(), [0, 1, 2, 0, 1, 2]);
        assert!(splits[..3].iter().all(|s| s.personal_best));
        let best = d.timer.best_sectors().map(Option::unwrap);
        for (k, s) in splits[3..].iter().enumerate() {
            assert_eq!(s.personal_best, s.time < laps[0].sectors[k], "{s:?}");
            assert_eq!(best[k], laps[0].sectors[k].min(laps[1].sectors[k]));
        }
        assert!((d.timer.ideal().unwrap() - best.iter().sum::<f64>()).abs() < 1e-12);
        assert!(d.timer.ideal().unwrap() <= d.timer.best().unwrap() + 1e-12);
    }

    /// Sector lines from the track file, and bad ones rejected.
    #[test]
    fn sector_lines_from_the_track_file() {
        let custom = OVAL.replace("roughness = 0.0", "roughness = 0.0\nsectors = [100.0, 400.0]");
        let t = Track::from_toml_str(&custom).unwrap();
        assert_eq!(t.sector_starts(), [0.0, 100.0, 400.0]);
        let speed = 50.0;
        let mut d = Drive::new(&t, 20.0);
        d.run(&t, 20.0 + t.length() + 5.0, speed, |_| 0.0);
        let s = d.timer.laps[0].sectors;
        assert!((s[0] - 2.0).abs() < 0.01 && (s[1] - 6.0).abs() < 0.01, "{s:?}");
        for bad in ["[400.0, 100.0]", "[100.0]", "[0.0, 100.0]", "[100.0, 1e6]"] {
            let text = OVAL.replace("roughness = 0.0", &format!("roughness = 0.0\nsectors = {bad}"));
            assert!(matches!(Track::from_toml_str(&text), Err(crate::TrackError::Invalid(_))), "{bad}");
        }
    }

    /// Two wheels over the edge (riding a kerb) is legal; four is not. The
    /// edge line is part of the track, and so is any tire touching it.
    #[test]
    fn track_limits_need_all_four_tires_off() {
        let t = oval();
        let edge = t.edge_offset_at(t.locate(at(&t, 50.0, 0.0), None).index);
        assert_eq!(edge, 5.0);
        assert_eq!(t.edge_offset_range(), (5.0, 5.0));
        let mut timer = LapTimer::new();
        let s = 50.0; // on the bottom straight
        let check = |timer: &mut LapTimer, offset: f64, tread: f64| {
            timer.update(&t, at(&t, s, offset), Some(&wheels(&t, s, offset, tread)), 0.0);
            timer.limits()
        };
        // Centred: 4.35 m to spare on each side less half a tread.
        let l = check(&mut timer, 0.0, 0.15);
        assert_eq!(l.wheels_off(), 0);
        // (the oval's straight is a spline, straight to ~0.3 mm).
        assert!((l.margin() + (edge - 0.65 + 0.075)).abs() < 1e-3, "{l:?}");
        // Left tires on the kerb, right tires on the asphalt.
        let l = check(&mut timer, 5.0, 0.15);
        assert_eq!(l.wheels_off(), 2);
        assert!(!l.all_off());
        // Inner tires' tread still touching the line: 5.0 + 0.65 - 0.075...
        let l = check(&mut timer, edge + 0.65 + 0.07, 0.15);
        assert_eq!(l.wheels_off(), 2, "{l:?}");
        // ...and just clear of it.
        let l = check(&mut timer, edge + 0.65 + 0.08, 0.15);
        assert!(l.all_off() && (l.margin() - 0.005).abs() < 1e-3, "{l:?}");
        // A point tire is off sooner; the right side mirrors the left.
        assert!(check(&mut timer, -(edge + 0.66), 0.0).all_off());
        assert!(!check(&mut timer, -(edge + 0.66), 0.15).all_off());
    }

    /// Cutting a corner invalidates the lap; it is still timed but does not
    /// count for the best lap or sectors. The next lap is valid again.
    #[test]
    fn excursion_invalidates_the_lap() {
        let t = oval();
        let l = t.length();
        let speed = 40.0;
        let mut d = Drive::new(&t, 30.0);
        // Lap 1: two excursions, 6.5 m left around s = 400 m and 600 m
        // (inner tires 5.85 - 0.075 m out); lap 2 clean; lap 3 off once.
        let lap1 = |s: f64| if (400.0..420.0).contains(&s) || (600.0..610.0).contains(&s) { 6.5 } else { 0.0 };
        d.run(&t, 30.0 + l, speed, lap1);
        d.run(&t, l, speed, |_| 0.0);
        d.run(&t, l + 5.0, speed, |s| if (100.0..105.0).contains(&s) { -6.5 } else { 0.0 });
        let laps = &d.timer.laps;
        assert_eq!(laps.len(), 3);
        let inv = laps[0].invalid.expect("lap 1 invalid");
        assert_eq!(inv.reason, InvalidReason::TrackLimits);
        assert!((inv.s - 400.0).abs() < 1.0, "{inv:?}");
        assert_eq!(laps[0].excursions, 2);
        assert!(laps[1].valid());
        assert_eq!((laps[2].invalid.map(|i| i.reason), laps[2].excursions), (Some(InvalidReason::TrackLimits), 1));
        // One invalidation event per invalid lap, at the first excursion.
        let invalidations: Vec<f64> = d.events.iter().filter_map(|(_, e)| e.invalidated.map(|i| i.s)).collect();
        assert_eq!(invalidations.len(), 2, "{invalidations:?}");
        // Only lap 2 counts.
        assert_eq!(d.timer.best(), Some(laps[1].time));
        assert_eq!(d.timer.best_sectors(), laps[1].sectors.map(Some));
        // A sector of an invalid lap is never a personal best.
        let lap3_splits: Vec<SectorSplit> = d.events.iter().filter_map(|(_, e)| e.sector).skip(6).collect();
        assert_eq!(lap3_splits.len(), 3);
        assert!(lap3_splits.iter().all(|s| !s.personal_best));
        // Off at the out lap counts for nothing.
        let mut d = Drive::new(&t, 30.0);
        d.run(&t, 25.0, speed, |_| 7.0);
        assert!(d.timer.limits().all_off() && d.timer.in_progress().is_none());
        d.run(&t, 10.0 + l, speed, |_| 0.0);
        assert!(d.timer.laps[0].valid());
        // Over the line off the track: the new lap is invalid at once.
        let mut d = Drive::new(&t, 30.0);
        d.run(&t, 40.0, speed, |s| if (20.0..l - 40.0).contains(&s) { 0.0 } else { 7.0 });
        let inv = d.timer.in_progress().unwrap().invalid.expect("invalid from the line");
        assert!(inv.s < 1.0, "{inv:?}");
        assert_eq!(d.timer.in_progress().unwrap().excursions, 1);
    }

    /// Reversing over a sector line takes the sector back; reversing over
    /// the start/finish line voids the lap.
    #[test]
    fn reversing_takes_back_sectors_and_voids_laps() {
        let t = oval();
        let l = t.length();
        let speed = 20.0;
        let mut d = Drive::new(&t, 10.0);
        d.run(&t, 10.0 + l / 3.0 + 20.0, speed, |_| 0.0);
        assert!(d.timer.in_progress().unwrap().splits[0].is_some());
        d.run(&t, -40.0, speed, |_| 0.0);
        assert!(d.timer.in_progress().unwrap().splits[0].is_none(), "sector 1 taken back");
        d.run(&t, 2.0 * l / 3.0 + 20.0, speed, |_| 0.0);
        let lap = d.timer.laps[0];
        // Sector 1 includes the 2 s back and 2 s forward again.
        assert!(lap.valid());
        assert!((lap.sectors[0] - (l / 3.0 / speed + 4.0)).abs() < 0.05, "{:?}", lap.sectors);
        assert!((lap.sectors.iter().sum::<f64>() - lap.time).abs() < 1e-9);
        // Over the line backwards: no lap in progress until the next forward
        // crossing.
        d.run(&t, -30.0, speed, |_| 0.0);
        assert!(d.timer.in_progress().is_none());
        d.run(&t, 30.0 + l - 5.0, speed, |_| 0.0);
        assert_eq!(d.timer.laps.len(), 1, "voided lap not reported");
        assert!(d.timer.in_progress().is_some());
    }

    /// Jumping past a sector line (a teleport, or the hint skipping across
    /// the infield) is not driving it: the lap is invalid.
    #[test]
    fn skipping_a_sector_line_invalidates() {
        let t = oval();
        let l = t.length();
        let mut timer = LapTimer::new();
        let mut time = 0.0;
        let mut feed = |timer: &mut LapTimer, s: f64| {
            time += 0.1;
            timer.update(&t, at(&t, s, 0.0), None, time)
        };
        feed(&mut timer, l - 1.0);
        feed(&mut timer, 1.0); // lap starts
        feed(&mut timer, l / 3.0 - 30.0);
        // Over a quarter lap in one step: ignored, so line 1 is never seen.
        timer.abort_hint_only();
        let ev = feed(&mut timer, 2.0 * l / 3.0 - 10.0);
        assert_eq!(ev, TimingEvents::default());
        let ev = feed(&mut timer, 2.0 * l / 3.0 + 1.0);
        assert_eq!(ev.invalidated.map(|i| i.reason), Some(InvalidReason::MissedSector));
        assert_eq!(ev.sector.map(|s| s.index), Some(1));
        feed(&mut timer, 2.0 * l / 3.0 + 40.0);
        feed(&mut timer, 2.0 * l / 3.0 + 80.0);
        feed(&mut timer, 2.0 * l / 3.0 + 120.0);
        feed(&mut timer, 2.0 * l / 3.0 + 160.0);
        feed(&mut timer, l - 1.0);
        let ev = feed(&mut timer, 1.0);
        let lap = ev.lap.unwrap();
        assert!(!lap.valid() && (lap.sectors.iter().sum::<f64>() - lap.time).abs() < 1e-9, "{lap:?}");
        assert_eq!(timer.best(), None);
    }

    impl LapTimer {
        /// Forget only the location hint (the jump in the test above would
        /// otherwise be outside the hint's search window).
        fn abort_hint_only(&mut self) {
            self.hint = None;
        }
    }
}
