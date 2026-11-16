//! The car in focus among the field: contacts, marshals, the race and
//! its results, and the field published to the renderer.

use crate::autopilot::Autopilot;
use crate::race;
use crate::replay::{Command, TapeWriter};
use crate::field::board::FocusContact;
use crate::field;
use crate::scene::Snapshot;
use apex_vehicle::{Car, CarOutput};
use std::fs;
use super::AnyResult;
use super::shared::Shared;
use super::venue::Venue;

pub(crate) fn format_lap(t: f64) -> String {
    format!("{}:{:06.3}", (t / 60.0).floor(), t % 60.0)
}

/// The other cars' contacts on the car in focus before its step.
pub(crate) fn touch_before(contact: &mut Option<FocusContact>, car: &mut Car) {
    if let Some(c) = contact {
        c.before_step(car);
    }
}

/// R or the wheel's reset button (APE-31): back on the track where the
/// car is (clear of the other cars), at rest, tires and damage kept;
/// on the proving ground, back to the start. Recorded for the replay.
pub(crate) fn recover(venue: &Venue, car: &mut Car, tape: &mut TapeWriter, contact: &Option<FocusContact>) {
    match venue.recovery_pose(car, traffic(contact)) {
        Some((x, y, yaw)) => {
            tape.command(Command::Recover(x, y, yaw));
            car.place(x, y, yaw);
            let s = venue.track.as_ref().map_or(0.0, |t| t.locate(car.position, None).s);
            println!("-- back on the track at s = {s:.0} m --");
        }
        None => {
            tape.command(Command::Reset);
            *car = venue.reset_car(car);
            println!("-- reset --");
        }
    }
}

/// The `--ai-level` whose robots lap like `yours` [s], theirs being
/// `theirs` at `level` [%]: lap time goes about as pace^-0.3 (measured
/// at Brands Hatch Indy, levels 90 to 105), clamped to 50 .. 110.
pub(crate) fn suggested_level(level: f64, theirs: f64, yours: f64) -> f64 {
    (level * (theirs / yours).powf(1.0 / 0.3)).clamp(50.0, 110.0)
}

/// The robot in focus stuck, beached or spun round (APE-36): back on
/// the track in a gap, as the field's robots are; recorded for the
/// replay. Only on a track.
pub(crate) fn marshal_focus(m: &mut field::marshal::Marshal, venue: &Venue, car: &mut Car, contact: &Option<FocusContact>, tape: &mut TapeWriter, pilot: &mut Autopilot, dt: f64) {
    let Some(track) = &venue.track else { return };
    let others = traffic(contact);
    let here = match others.first() {
        Some(t) => *t,
        None => {
            let loc = track.locate(car.position, None);
            let t = track.stations()[loc.index].tangent;
            crate::autopilot::Traffic { s: loc.s, offset: loc.offset, speed: car.velocity.x * t.x + car.velocity.y * t.y }
        }
    };
    let alone = [here];
    let traffic = if others.is_empty() { &alone[..] } else { others };
    if let Some((x, y, yaw)) = m.step(track, car, &here, traffic, 0, pilot.self_help(), dt) {
        tape.command(Command::Recover(x, y, yaw));
        car.place(x, y, yaw);
        pilot.reset();
    }
}

/// Every car where it was after the last step, for a robot in focus.
pub(crate) fn traffic(contact: &Option<FocusContact>) -> &[crate::autopilot::Traffic] {
    contact.as_ref().map_or(&[], |c| c.traffic.as_slice())
}

/// Its state for the others after its step; the contacts' kick on the
/// steering added to `out`'s (what the force feedback and the
/// telemetry get, APE-30).
/// Returns the contacts' impulse [N s] and friction power [W] for the
/// sound (`SoundTap::touch`).
pub(crate) fn touch_after(contact: &mut Option<FocusContact>, car: &Car, out: &mut CarOutput, dt: f64) -> (f64, f64) {
    match contact {
        Some(c) => {
            c.after_step(car);
            out.steering_torque += c.steering_kick(car);
            c.impulse_and_scrape(car, dt)
        }
        None => (0.0, 0.0),
    }
}

/// The contact board's waits (the physics thread's, and the field's).
pub(crate) fn print_contact(contact: &Option<FocusContact>) {
    if let Some((n, mean, gave_up)) = contact.as_ref().and_then(FocusContact::waits) {
        println!("contact: {n} reads waited for another thread (mean {mean:.0} us), {gave_up} gave up");
    }
}

/// Renderer check with no devices and no force feedback: a robot drives
/// (round the track, or in circles on the proving ground) and the window
/// closes after `seconds`. The second half is seen from the chase camera.
/// The preview: what it measured and the GPU against its budget (empty
/// without GPU timestamps).
/// Hand the other cars to the render and audio threads: `shots` and
/// `sounds` are the field's cars from index `first` on (a field
/// thread's share).
pub(crate) fn publish_field(shared: &Shared, first: usize, shots: &[Snapshot], sounds: &[apex_audio::OtherCar]) {
    if let Ok(mut f) = shared.field.lock() {
        if f.len() < first + shots.len() {
            f.resize(first + shots.len(), Snapshot::default());
        }
        f[first..first + shots.len()].copy_from_slice(shots);
    }
    shared.field_sound.publish(first, sounds);
}

/// The race (APE-37) after the car in focus's contacts this step: a
/// robot in focus (`pilot`) drives to it, its news goes to the
/// console; where the car stands, for the HUD.
pub(crate) fn race_step(contact: &mut Option<FocusContact>, pilot: Option<&mut Autopilot>) -> Option<race::RaceView> {
    let race = contact.as_mut()?.race.as_mut()?;
    if let Some(p) = pilot {
        race.drive(0, p);
    }
    for e in race.events.drain(..) {
        println!("race {:.1} s: {e}", race.time);
    }
    Some(race.view(0))
}

/// The session's classification to the console and to
/// out/drive/qualifying.csv or results.csv.
pub(crate) fn finish_session(contact: &Option<FocusContact>) -> AnyResult<()> {
    let Some(race) = contact.as_ref().and_then(|c| c.race.as_ref()) else { return Ok(()) };
    if race.is_qualifying() {
        println!("qualifying, {:.0} minutes:", f64::from(race.setup.qualifying) / 60.0);
    } else {
        println!("a {}-lap race, lights out at {:.2} s:", race.setup.laps, race.setup.go());
    }
    for line in race.results() {
        println!("  {line}");
    }
    fs::create_dir_all("out/drive")?;
    let path = if race.is_qualifying() { "out/drive/qualifying.csv" } else { "out/drive/results.csv" };
    fs::write(path, race.csv())?;
    println!("results: {path}");
    Ok(())
}

/// Qualifying is over once every car is in, or this long after the
/// flag [s].
pub(crate) const QUALIFYING_GRACE: f64 = 150.0;
