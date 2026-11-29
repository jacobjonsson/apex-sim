use crate::laps::{self, wheel_contacts};
use crate::replay::{self, Tape};
use crate::walls::Barriers;
use apex_track::LapTimer;
use apex_tire::thermal::ZERO_CELSIUS;
use apex_vehicle::{Car, CarOutput, Controls};
use std::path::Path;
use std::time::Instant;
use super::AnyResult;
use super::trajectory::TrajectoryLog;
use super::venue::{Venue, surface_text, track_mismatch};

pub(crate) struct Playback<'a> {
    player: replay::Player<'a>,
    venue: &'a Venue,
    pub(crate) dt: f64,
    pub(crate) car: Car,
    pub(crate) out: CarOutput,
    pub(crate) controls: Controls,
    pub(crate) timer: LapTimer,
    barriers: Option<Barriers>,
    pub(crate) touch: (f64, f64),
    pub(crate) wear: crate::wear::Wear,
}

impl<'a> Playback<'a> {
    pub(crate) fn new(tape: &'a Tape, venue: &'a Venue) -> Self {
        let car = venue.new_car();
        let barriers = venue.barriers();
        Self {
            player: tape.player(),
            venue,
            dt: tape.header.dt,
            car,
            out: CarOutput::default(),
            controls: Controls::default(),
            timer: LapTimer::new(),
            barriers,
            touch: (0.0, 0.0),
            wear: crate::wear::Wear::default(),
        }
    }

    pub(crate) fn steps(&self) -> u64 {
        self.player.steps()
    }

    pub(crate) fn time(&self) -> f64 {
        self.steps() as f64 * self.dt
    }

    pub(crate) fn step(&mut self, lines: &mut Vec<String>) -> bool {
        let resets = self.player.resets();
        let venue = self.venue;
        let Some(c) = self.player.next_step(&mut self.car, |old| venue.reset_car(old)) else {
            return false;
        };
        if self.player.resets() != resets {
            self.timer.abort();
            lines.push("-- reset --".into());
        }
        self.controls = c;
        crate::walls::before_step(&mut self.barriers, &mut self.car);
        self.out = self.car.step(&c, self.dt);
        self.wear = self.wear.grown(&crate::wear::Exposure::of(&self.car, &self.out, self.dt));
        self.touch = crate::walls::impulse_and_scrape(&self.barriers, &self.car, self.dt);
        if let Some(track) = &self.venue.track {
            let t = self.time();
            let ev = self.timer.update(track, self.car.state.position, Some(&wheel_contacts(&self.car, &self.out)), t);
            lines.extend(laps::event_lines(&ev, &self.timer));
        }
        true
    }

    pub(crate) fn verdict(&self, tape: &Tape) -> AnyResult<String> {
        let digest = self.car.state_digest();
        match tape.end {
            Some(e) if self.steps() < e.steps => {
                Ok(format!("stopped after {} of {} steps: nothing to compare", self.steps(), e.steps))
            }
            Some(e) if digest == e.digest => Ok(format!(
                "ends bit-identical to the recording: state digest {digest:016x} after {} steps ({:.3} s)",
                e.steps,
                self.time()
            )),
            Some(e) => Err(format!(
                "replay DIVERGED: state digest {digest:016x} after {} steps, recording ended at {:016x} \
                 (different build, or changed car, tire or track data?)",
                self.steps(),
                e.digest
            )
            .into()),
            None => Ok(format!(
                "the file has no end marker (session cut short): {} steps played, state digest {digest:016x}",
                self.steps()
            )),
        }
    }
}

pub(crate) fn open(path: &Path) -> AnyResult<(Tape, Venue)> {
    let tape = Tape::read(path)?;
    let h = &tape.header;
    let venue = Venue::from_replay(h, Path::new("data"))?;
    println!(
        "replay {}: {} steps ({:.1} s) by {}, {} bytes",
        path.display(),
        tape.steps(),
        tape.steps() as f64 * h.dt,
        h.source,
        tape.size_bytes()
    );
    println!(
        "  car {}, {}; air {:.0} degC, road {:.0} degC, tires {}, brakes {}{}{}",
        h.car,
        match &venue.track {
            Some(t) => format!("{} [{}] ({})", t.name(), h.track_id.as_deref().or(h.track.as_deref()).unwrap_or("?"), surface_text(t)),
            None => "proving ground".into(),
        },
        h.air - ZERO_CELSIUS,
        h.road - ZERO_CELSIUS,
        if h.warm_tires { "warm" } else { "at ambient" },
        if h.warm_brakes { "warm" } else { "at ambient" },
        if h.thermal_grip { "" } else { " (grip not affected)" },
        if h.auto_start { "" } else { ", no auto-start" },
    );
    if h.cold_engine {
        println!("  engine started cold, at the air's temperature");
    }
    if venue.new_car().state_digest() != h.start_digest {
        println!("  WARNING: the car as set up now differs from the recording's (changed car or tire data?): it will not replay exactly");
    }
    if let Some(w) = track_mismatch(h, &venue) {
        println!("  WARNING: {w}");
    }
    Ok((tape, venue))
}

pub(crate) fn play_headless(path: &Path, trajectory: Option<&Path>) -> AnyResult<()> {
    let (tape, venue) = open(path)?;
    let h = &tape.header;
    let wall = Instant::now();
    let mut pb = Playback::new(&tape, &venue);
    let mut log = trajectory.map(|p| TrajectoryLog::create(p, h.dt, &format!("drive replay {} ({})", path.display(), h.source))).transpose()?;
    let mut lines = Vec::new();
    while pb.step(&mut lines) {
        if let Some(log) = &mut log {
            log.push(&pb.car, &pb.out, &pb.controls)?;
        }
        for line in lines.drain(..) {
            println!("  {line}");
        }
    }
    println!("{:.0} s played in {:.2} s", pb.time(), wall.elapsed().as_secs_f64());
    if let (Some(log), Some(p)) = (log, trajectory) {
        println!("trajectory: {} steps to {}", log.finish()?, p.display());
    }
    println!("{}", pb.verdict(&tape)?);
    Ok(())
}
