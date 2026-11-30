use apex_core::fmath::PortableMath;
use apex_core::math::Vec3;
use apex_core::telemetry::stream;
#[cfg(windows)]
use apex_core::telemetry::Recorder;
use crate::autopilot::Autopilot;
use crate::laps::{self, wheel_contacts};
use crate::replay::{self, Command, Tape, TapeWriter, Taped};
use crate::quality::Quality;
use crate::scene::Snapshot;
use apex_track::{LapTimer, Track, TrackLibrary};
#[cfg(windows)]
use apex_vehicle::car::{FL, RL, RR};
#[cfg(windows)]
use apex_vehicle::steering::ColumnParams;
use apex_tire::Ambient;
use apex_tire::thermal::ZERO_CELSIUS;
#[cfg(windows)]
use apex_vehicle::AeroOutput;
use apex_vehicle::{Car, CarDefinition, CarOutput, Controls, DriverAids, PedalSensor, TireModel};
use std::path::{Path, PathBuf};
use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};
#[cfg(windows)]
use super::calibrate::BUTTON_PROMPTS;
#[cfg(windows)]
use super::config::ButtonMap;
use super::config::{ControlsConfig, DisplayConfig, Place, ShifterMap, SkyConfig, TripleScreenConfig, gear_label};
use super::display::{DisplayArgs, ShotView, frame_screens};
use super::{Cli, DEFAULT_AIR_C, DEFAULT_CAR, FuelArg, Mode, Options, ROAD_ABOVE_AIR_C, parse};
use super::playback::Playback;
#[cfg(windows)]
use super::session::{StarterButton, column_feel};
use super::shared::{PHYSICS_HZ, REPEATABLE_FPS, REPEATABLE_FRAME_STEPS, Shared, handoffs, lockstep_steps, repeatable_steps};
#[cfg(windows)]
use super::telemetry::{FfbRow, telemetry_channels, telemetry_row};
use super::targets::{BAND_PACE_SHARE, CarTargets};
use super::venue::{PadsArg, Pace, Robot, TireStart, Venue, format_lap, recover, track_mismatch};

#[test]
fn every_track_has_a_place_and_the_default_sky_is_a_summer_afternoon() {
    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
    let library = TrackLibrary::load(&data).unwrap();
    for t in &library.tracks {
        let place = Place::of(&data, Some(&t.id)).unwrap_or_else(|e| panic!("{}: {e}", t.id));
        let [lat, lon] = place.location;
        assert!((35.0..61.0).contains(&lat) && (-10.0..20.0).contains(&lon), "{}: {lat} {lon}", t.id);
        assert!(place.true_north_deg.abs() < 5.0, "{}", t.id);
    }
    assert_eq!(Place::of(&data, None).unwrap().id, library.tracks[0].id);
    assert_eq!(Place::of(&data, Some("no_such_track")).unwrap().id, library.tracks[0].id);

    let zandvoort = Place::of(&data, Some("zandvoort")).unwrap();
    let (sky, from) = SkyConfig::default().settings(&zandvoort).unwrap();
    let (e, b) = (sky.sun_elevation.to_degrees(), (sky.sun_bearing.to_degrees() - zandvoort.true_north_deg).rem_euclid(360.0));
    assert!((59.5..61.5).contains(&e) && (182.0..195.0).contains(&b), "{e} up at {b}");
    assert!(from.starts_with("2026-06-20 14:00 local at zandvoort (52.39 N, 4.54 E)"), "{from}");
    assert!((sky.sun_bearing.to_degrees() - (b + zandvoort.true_north_deg)).abs() < 1e-9);
    let evening = SkyConfig { time: "21:00".into(), ..SkyConfig::default() }.settings(&zandvoort).unwrap().0;
    assert!(evening.sun_elevation.to_degrees() < 15.0 && evening.sun_bearing.to_degrees().rem_euclid(360.0) > 280.0);
    let by_hand = SkyConfig { sun_elevation_deg: Some(30.0), sun_bearing_deg: Some(90.0), ..SkyConfig::default() };
    let (sky, from) = by_hand.settings(&zandvoort).unwrap();
    assert!((sky.sun_elevation.to_degrees() - 30.0).abs() < 1e-9 && from == "placed by hand");
    assert!(SkyConfig { sun_elevation_deg: Some(30.0), ..SkyConfig::default() }.settings(&zandvoort).is_err());
    assert!(SkyConfig { time: "25:00".into(), ..SkyConfig::default() }.settings(&zandvoort).is_err());
    let config = DisplayConfig { sky: by_hand.clone(), ..DisplayConfig::default() };
    let timed = DisplayArgs { time: Some("09:30".into()), ..DisplayArgs::default() }.apply(config.clone());
    assert_eq!((timed.sky.time.as_str(), timed.sky.sun_elevation_deg), ("09:30", None));
    let placed = DisplayArgs { sun: Some((10.0, 250.0)), ..DisplayArgs::default() }.apply(DisplayConfig::default());
    assert_eq!((placed.sky.sun_elevation_deg, placed.sky.sun_bearing_deg), (Some(10.0), Some(250.0)));
    let rainy = DisplayArgs { rain: Some(1.0), ..DisplayArgs::default() }.apply(DisplayConfig::default());
    let (wet, _) = rainy.sky.settings(&zandvoort).unwrap();
    assert!(wet.cloud_cover >= 0.999 && wet.visibility <= 3500.0, "{wet:?}");
    let light = SkyConfig { rain: 0.2, ..SkyConfig::default() }.settings(&zandvoort).unwrap().0;
    assert!(light.cloud_cover >= 0.88 && light.visibility < 12_000.0 && light.visibility > 8_000.0, "{light:?}");
    let dry = SkyConfig::default().settings(&zandvoort).unwrap().0;
    assert_eq!((dry.cloud_cover, dry.visibility), (0.25, 30_000.0));
    assert!(SkyConfig { rain: 1.5, ..SkyConfig::default() }.settings(&zandvoort).is_err());
}

fn venue(tires: TireStart) -> Venue {
    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
    Venue {
        def: CarDefinition::load(&data, DEFAULT_CAR).unwrap(),
        track: None,
        tires,
        auto_start: true,
        car_file: DEFAULT_CAR.into(),
        track_file: None,
        track_id: None,
        wet: None,
        damage: false,
        walls: Arc::default(),
        fuel_arg: None,
        fuel: None,
        fuel_plan: Arc::default(),
        pads_arg: None,
        pads: None,
        brake_pedal: PedalSensor::Force,
        aids: DriverAids::default(),
        fluid_water: None,
        pit_start: false,
    }
}

#[test]
fn every_library_track_has_a_valid_robot_lap() {
    const LAPS: usize = 3;
    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
    let library = TrackLibrary::load(&data).expect("library");
    let tires = TireStart { ambient: Ambient::from_celsius(DEFAULT_AIR_C, DEFAULT_AIR_C + ROAD_ABOVE_AIR_C), ..TireStart::default() };
    let cars = CarTargets::all(&data).expect("target files");
    assert!(cars.iter().any(|t| t.car == DEFAULT_CAR && !t.robot_lap.is_empty()), "the default car {DEFAULT_CAR} has no robot lap windows");
    const LEARNED_SLOWER: f64 = 0.05;
    let wall = Instant::now();
    let results: Vec<_> = thread::scope(|s| {
        let window_runs = cars.iter().filter(|t| !t.robot_lap.is_empty()).flat_map(|t| library.tracks.iter().map(move |entry| (t, None::<Pace>, entry)));
        let band_runs = cars.iter().flat_map(|t| library.tracks.iter().filter(|e| t.lap_band(&e.id).is_some()).map(move |entry| (t, Some(Pace::Grip(BAND_PACE_SHARE)), entry)));
        let runs: Vec<_> = window_runs
            .chain(band_runs)
            .map(|(targets, pace, entry)| {
                let car_file = targets.car.as_str();
                let data = &data;
                let robot = Robot { centreline: false, pace, kerbs: None };
                s.spawn(move || {
                    let venue = Venue::open(data, car_file, Some(Some(&entry.id)), tires, true, None).expect("venue");
                    let track = venue.track.clone().expect("track");
                    let mut car = venue.new_car();
                    let mut pilot = robot.pilot(&venue);
                    let mut timer = LapTimer::new();
                    let mut out = CarOutput::default();
                    let dt = 1.0 / f64::from(PHYSICS_HZ);
                    let mut t = 0.0;
                    while timer.laps.len() < LAPS && t < 300.0 * LAPS as f64 {
                        let controls = pilot.controls(&track, &mut car, &out, dt);
                        out = car.step(&controls, dt);
                        t += dt;
                        timer.update(&track, car.state.position, Some(&wheel_contacts(&car, &out)), t);
                    }
                    (targets, pace, entry, timer.laps)
                })
            })
            .collect();
        runs.into_iter().map(|r| r.join().expect("robot thread")).collect()
    });
    let mut failures = Vec::new();
    for (targets, pace, entry, laps) in &results {
        let id = format!("{} in {}{}", entry.id, targets.car, pace.map_or(String::new(), |p| format!(" at {p:?}")));
        let times: Vec<String> = laps.iter().map(|l| format!("{} {}", format_lap(l.time), laps::validity_text(l))).collect();
        println!("{id}: {}", times.join(", "));
        let window = targets.robot_lap(&entry.id);
        if pace.is_none() && window.is_none() {
            failures.push(format!(
                "{id}: no robot lap window for {} in {}: a car with robot lap windows needs one for every library track; measure lap 2 with `drive lap 3 --car {} --track {}` and add [[robot_lap]] track = \"{}\", lap_s = [lap - 0.5, lap + 0.5]",
                entry.id, targets.file, targets.car, entry.id, entry.id
            ));
        }
        if laps.len() < LAPS {
            failures.push(format!("{id}: only {} of {LAPS} laps finished", laps.len()));
            continue;
        }
        if let (Some(Pace::Grip(_)), Some(band)) = (pace, targets.lap_band(&entry.id)) {
            match laps.iter().filter(|l| l.valid()).map(|l| l.time).min_by(f64::total_cmp) {
                Some(best) if band.contains(best) => {}
                Some(best) => failures.push(format!("{id}: best lap {} outside the lap band {}: {}", format_lap(best), band.text(), band.verdict(best))),
                None => failures.push(format!("{id}: no valid lap to judge against the lap band {}", band.text())),
            }
        }
        for (k, lap) in laps.iter().enumerate() {
            if !lap.valid() {
                failures.push(format!("{id}: lap {} {}", k + 1, laps::validity_text(lap)));
            }
            if k == 0 || pace.is_some() {
                continue;
            }
            if let (1, Some([fastest, slowest])) = (k, window)
                && !(fastest..=slowest).contains(&lap.time)
            {
                failures.push(format!("{id}: lap {} {} outside the window {fastest:.3} .. {slowest:.3} s ({})", k + 1, format_lap(lap.time), targets.file));
            }
            if k > 1 && lap.time > laps[k - 1].time + LEARNED_SLOWER {
                failures.push(format!("{id}: lap {} {} slower than lap {} {} (learning)", k + 1, format_lap(lap.time), k, format_lap(laps[k - 1].time)));
            }
        }
    }
    println!("{} runs, {LAPS} laps each, in {:.1} s", results.len(), wall.elapsed().as_secs_f64());
    assert!(failures.is_empty(), "{}", failures.join("\n"));
}

#[cfg(windows)]
#[test]
fn calibrate_buttons_asks_for_the_starter_and_pause() {
    let found = [Some(12), Some(13), Some(19), Some(7), Some(8)];
    let mut buttons = ButtonMap { reset: Some(2), ..ButtonMap::default() };
    for (prompt, b) in BUTTON_PROMPTS.iter().zip(found) {
        prompt.take(&mut buttons, b);
    }
    assert!(BUTTON_PROMPTS[3].what.contains("STARTER") && BUTTON_PROMPTS[3].optional);
    assert!(BUTTON_PROMPTS[4].what.contains("PAUSE") && BUTTON_PROMPTS[4].optional);
    assert_eq!(
        (buttons.upshift, buttons.downshift, buttons.reset, buttons.starter, buttons.pause),
        (Some(12), Some(13), Some(19), Some(7), Some(8))
    );
    let text = toml::to_string(&buttons).unwrap();
    assert_eq!(text, "upshift = 12\ndownshift = 13\nreset = 19\nstarter = 7\npause = 8\n");
    for (prompt, b) in BUTTON_PROMPTS.iter().zip([Some(12), Some(13), None, None, None]) {
        prompt.take(&mut buttons, b);
    }
    assert_eq!((buttons.reset, buttons.starter, buttons.pause), (None, Some(7), Some(8)));
}

#[cfg(windows)]
#[test]
fn starter_press_cranks_until_the_engine_runs() {
    let v = Venue { auto_start: false, ..venue(TireStart::default()) };
    let mut car = v.new_car();
    car.set_lever(Some(1));
    for _ in 0..2000 {
        car.step(&Controls { clutch: Some(0.0), ..Default::default() }, 1e-3);
    }
    assert!(car.drivetrain().stalled());
    car = v.reset_car(&car);
    assert!(!car.drivetrain().auto_start());
    car.set_lever(Some(1));
    for _ in 0..2000 {
        car.step(&Controls { clutch: Some(0.0), ..Default::default() }, 1e-3);
    }
    let mut starter = StarterButton::default();
    let mut t = 0.0;
    for _ in 0..500 {
        car.set_starter(starter.update(&car, false, false, t));
        car.step(&Controls { clutch: Some(1.0), ..Default::default() }, 1e-3);
        t += 1e-3;
    }
    assert!(car.drivetrain().stalled());
    let mut pressed = true;
    let mut cranked = 0;
    while starter.update(&car, pressed, false, t) {
        pressed = false;
        car.set_starter(true);
        car.step(&Controls { clutch: Some(1.0), ..Default::default() }, 1e-3);
        t += 1e-3;
        cranked += 1;
        assert!(cranked < 3000, "never ran");
    }
    car.set_starter(false);
    assert!(!car.drivetrain().stalled() && car.drivetrain().rpm() > 500.0);
    assert!((50..1000).contains(&cranked), "cranked {cranked} ms");
    assert!(!starter.update(&car, true, true, t));
}

#[cfg(windows)]
#[test]
fn tires_start_at_ambient_and_survive_a_reset() {
    let ambient = Ambient::from_celsius(12.0, 18.0);
    let v = venue(TireStart { ambient, ..TireStart::default() });
    let mut car = v.new_car();
    for t in car.tire_temperatures() {
        assert_eq!((t.surface, t.carcass, t.gas), (ambient.air, ambient.air, ambient.air));
    }
    assert_eq!(car.wheel(FL).ambient(), &ambient);
    assert_eq!(car.brake_temperatures(), Some([apex_vehicle::BrakeTemperatures::uniform(ambient.air); 4]));
    let c = Controls { steering_wheel_angle: 0.6, throttle: 0.4, ..Default::default() };
    for _ in 0..3000 {
        car.step(&c, 1e-3);
    }
    for _ in 0..500 {
        car.step(&Controls { brake: 0.5, ..c }, 1e-3);
    }
    let warmed = car.tire_temperatures();
    assert!(warmed[FL].surface > ambient.air, "no heating");
    let braked = car.brake_temperatures().unwrap();
    assert!(braked[FL].disc > ambient.air + 1.0, "no brake heating: {braked:?}");
    let reset = v.reset_car(&car);
    assert_eq!(reset.tire_temperatures(), warmed);
    assert_eq!(reset.brake_temperatures(), Some(braked));
    assert!(car.pad_thickness().unwrap()[FL] < car.definition().params.brakes.front.as_ref().unwrap().pad.thickness().unwrap(), "no pad wear");
    assert_eq!(reset.pad_thickness(), car.pad_thickness(), "the pads keep their wear");
    let warm = venue(TireStart { warm: true, ..TireStart::default() }).new_car();
    assert_eq!(warm.wheel(RL).thermal(), &warm.wheel(RL).tire().thermal.warm());
    let air = TireStart::default().ambient.air;
    assert_eq!(warm.brake_temperatures(), Some([apex_vehicle::BrakeTemperatures::uniform(air); 4]));
    let warm = venue(TireStart { warm_brakes: true, ..TireStart::default() }).new_car();
    assert_eq!(warm.wheel(RL).thermal().surface, air);
    let front = warm.definition().params.brakes.front.clone().unwrap();
    assert_eq!(warm.brake_temperatures().unwrap()[FL], front.warm());
    let ambient = Ambient::from_celsius(5.0, 8.0);
    let v = venue(TireStart { ambient, cold_engine: true, ..TireStart::default() });
    let cold = v.new_car();
    let warm_oil = cold.definition().params.engine.oil.warm;
    assert!(cold.engine_temperature() == ambient.air && cold.drivetrain().stalled());
    assert_eq!(Venue { tires: TireStart { cold_engine: false, ..v.tires }, ..v.clone() }.new_car().engine_temperature(), warm_oil);
    assert_eq!(cold.clutch_temperature(), ambient.air);
    let mut cooked = cold.clone();
    cooked.set_clutch_temperature(ambient.air + 200.0);
    cooked.set_clutch_lining(Some(0.4e-3));
    let reset = v.reset_car(&cooked);
    assert_eq!(reset.clutch_lining(), Some(0.4e-3), "a reset keeps the clutch's wear");
    assert!(reset.engine_temperature() == ambient.air && !reset.drivetrain().stalled());
    assert_eq!(reset.clutch_temperature(), ambient.air + 200.0, "a reset keeps the clutch's heat");
    assert_eq!(venue(TireStart::default()).new_car().engine_temperature(), warm_oil);

    let mut row = Vec::new();
    telemetry_row(&mut row, 0.0, &car, &CarOutput::default(), &c, FfbRow::command(0.0), None, &mut None);
    let channels = telemetry_channels();
    assert_eq!(channels.len(), 106);
    assert_eq!(row.len(), channels.len());
    let at = |name: &str| row[channels.iter().position(|ch| ch.name == name).unwrap()];
    assert!(at("ffb_final").is_nan() && at("ffb_soft_lock_peak").is_nan(), "no FFB thread behind a replayed row");
    assert!((at("tire_surface_fl") - (warmed[FL].surface - ZERO_CELSIUS)).abs() < 1e-9);
    assert!((at("brake_disc_fl") - (braked[FL].disc - ZERO_CELSIUS)).abs() < 1e-9);
    assert!((at("tire_pressure_rr") - car.wheel(RR).pressure() / 1e3).abs() < 1e-9);
    assert_eq!(at("crank_angle"), car.drivetrain().crank_angle().to_degrees());
    assert_eq!((at("dog_impulse"), at("dog_bounces")), (car.drivetrain().last_dog().0, 0.0));
    assert_eq!((at("dog_ratchets"), at("knocked_out"), at("firing_torque")), (0.0, 0.0, 0.0));
    assert_eq!(at("brake_vapour_rr"), braked[RR].vapour * 1e6);
    assert_eq!((at("brake_pressure_fl"), at("abs_active"), at("tc_torque_cap"), at("esc_active")), (0.0, 0.0, 0.0, 0.0));
    let o = CarOutput { rack_torque: 3.0, assist_torque: 2.0, steering_torque: 1.0, ..CarOutput::default() };
    telemetry_row(&mut row, 0.0, &car, &o, &c, FfbRow::command(0.0), None, &mut None);
    let at = |name: &str| row[channels.iter().position(|ch| ch.name == name).unwrap()];
    assert_eq!(at("rack_torque"), 3.0);
    assert_eq!(at("assist_torque"), 2.0);
    let last: Vec<&str> = channels[channels.len() - 9..].iter().map(|c| c.name.as_str()).collect();
    assert_eq!(last, ["clutch_temperature", "clutch_power", "clutch_lining", "boost", "wastegate", "ffb_final", "ffb_final_min", "ffb_final_max", "ffb_soft_lock_peak"]);
    assert_eq!((at("boost"), at("wastegate")), (0.0, 0.0), "no turbo on the FF1600");
    assert_eq!(at("clutch_temperature"), car.clutch_temperature() - ZERO_CELSIUS);
    assert_eq!(at("clutch_lining"), car.clutch_lining().unwrap() * 1e3);
}

#[cfg(windows)]
#[test]
fn aero_channels_reach_the_session_log() {
    let channels = telemetry_channels();
    let names: Vec<&str> = channels.iter().map(|c| c.name.as_str()).collect();
    assert_eq!(names.iter().position(|n| *n == "crank_angle"), Some(50), "older columns moved");
    let aero = AeroOutput::telemetry_channels();
    assert_eq!(aero.len(), AeroOutput::TELEMETRY_WIDTH);
    assert_eq!(&channels[51..51 + aero.len()], &aero[..]);
    for ch in &aero {
        for read in ["time", "speed", "steering_wheel", "throttle", "brake", "gear", "track_"] {
            assert!(!ch.name.starts_with(read), "{} would shadow {read}", ch.name);
        }
        assert_eq!(names.iter().filter(|n| **n == ch.name).count(), 1, "{} twice", ch.name);
    }

    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
    let mut car = Car::new(CarDefinition::load(&data, DEFAULT_CAR).unwrap());
    car.set_speed(60.0);
    let c = Controls { throttle: 1.0, ..Default::default() };
    let mut rec = Recorder::new(channels.clone());
    let (mut row, mut last) = (Vec::new(), CarOutput::default());
    for step in 0..1000 {
        last = car.step(&c, 1e-3);
        if step % 10 == 9 {
            telemetry_row(&mut row, step as f64 * 1e-3, &car, &last, &c, FfbRow::command(0.0), None, &mut None);
            rec.record(&row);
        }
    }
    let mut csv = Vec::new();
    rec.write_csv(&mut csv).unwrap();
    let text = String::from_utf8(csv).unwrap();
    let mut lines = text.lines();
    let header: Vec<&str> = lines.next().unwrap().split(',').collect();
    let values: Vec<f64> = lines.last().unwrap().split(',').map(|v| v.parse().unwrap()).collect();
    let col = |name: &str| values[header.iter().position(|h| h.starts_with(&format!("{name} ["))).unwrap()];
    let a = &last.aero;
    assert_eq!(col("ride_height_front"), a.attitude.ride_height[0] * 1e3);
    assert_eq!(col("ride_height_rear"), a.attitude.ride_height[1] * 1e3);
    assert_eq!(col("downforce_front"), a.downforce[0]);
    assert_eq!(col("downforce_rear"), a.downforce[1]);
    assert!(a.drag > 0.0, "drag {}", a.drag);
    assert_eq!(col("drag"), a.drag);
    assert_eq!(col("cla_front"), a.coefficients.front);
    assert_eq!(col("cda"), a.coefficients.drag);
    assert!(col("aero_yaw") >= 0.0 && col("aero_roll") >= 0.0);
}

#[test]
fn replay_header_rebuilds_the_venue_and_plays_back() {
    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
    let (sel, mut track) = Track::open(&data, Some("zandvoort")).unwrap();
    track.set_wetness(0.35);
    let digest = track.data_digest();
    let v = Venue {
        track: Some(Arc::new(track)),
        track_file: Some(sel.file),
        track_id: sel.id,
        wet: Some(0.35),
        auto_start: false,
        fuel: Some(3.0),
        ..venue(TireStart { ambient: Ambient::from_celsius(9.0, 14.0), warm: false, warm_brakes: false, cold_engine: true, thermal_grip: false, model: TireModel::MagicFormula })
    };
    let h = v.replay_header("test");
    assert_eq!((h.track.as_deref(), h.track_id.as_deref(), h.track_digest), (Some("tracks/zandvoort.toml"), Some("zandvoort"), Some(digest)));
    let bytes = TapeWriter::new(&h).finish(&v.new_car());
    let tape = Tape::parse(bytes).unwrap();
    assert_eq!(tape.header, h);
    let back = Venue::from_replay(&tape.header, &data).unwrap();
    assert_eq!((&back.car_file, &back.track_file, back.wet, back.auto_start), (&v.car_file, &v.track_file, v.wet, false));
    assert_eq!(back.track_id.as_deref(), Some("zandvoort"));
    assert_eq!(track_mismatch(&tape.header, &back), None);
    let changed = replay::Header { track_digest: Some(digest ^ 1), ..tape.header.clone() };
    assert!(track_mismatch(&changed, &back).is_some_and(|w| w.contains("track data changed")));
    assert_eq!(back.track.as_ref().unwrap().conditions().wetness, 0.35);
    assert_eq!((back.tires.ambient, back.tires.warm, back.tires.thermal_grip), (v.tires.ambient, false, false));
    assert_eq!(back.new_car().state_digest(), h.start_digest);
    assert_eq!((back.fuel, back.new_car().fuel()), (Some(3.0), Some(3.0)));
    let braked = Venue { brake_pedal: PedalSensor::Travel { reserve: 0.25 }, ..v.clone() }.with_brakes(Some(PadsArg::Millimetres(6.0)), Some(9.0)).unwrap();
    let hb = braked.replay_header("test");
    let tb = Tape::parse(TapeWriter::new(&hb).finish(&braked.new_car())).unwrap();
    let bb = Venue::from_replay(&tb.header, &data).unwrap();
    assert_eq!((bb.pads, bb.fluid_water, bb.brake_pedal), (Some([6e-3; 4]), Some(1.5), PedalSensor::Travel { reserve: 0.25 }));
    assert_eq!(bb.def.params.brakes.fluid.unwrap().water_percent, 1.5);
    assert_eq!(bb.new_car().state_digest(), hb.start_digest);
    assert_ne!(hb.start_digest, h.start_digest);

    let mut car = v.new_car();
    let mut tape = TapeWriter::new(&h);
    let mut pilot = Autopilot::new();
    let mut out = CarOutput::default();
    let track = v.track.clone().unwrap();
    for k in 0..8000 {
        if k == 5000 {
            tape.command(Command::Reset);
            car = v.reset_car(&car);
            pilot.reset();
        }
        if k == 6500 {
            recover(&v, &mut car, &mut tape);
            pilot.reset();
        }
        let c = pilot.controls(&track, &mut Taped { car: &mut car, tape: &mut tape }, &out, 1e-3);
        tape.step(&c);
        out = car.step(&c, 1e-3);
    }
    let tape = Tape::parse(tape.finish(&car)).unwrap();
    let mut pb = Playback::new(&tape, &back);
    let mut lines = Vec::new();
    while pb.step(&mut lines) {}
    assert_eq!(pb.steps(), 8000);
    assert_eq!(lines.iter().filter(|l| *l == "-- reset --").count(), 2, "the reset and the recovery");
    assert!(pb.verdict(&tape).unwrap().starts_with("ends bit-identical"));
    assert_eq!(pb.car.state_digest(), car.state_digest());
}

#[test]
fn the_session_sets_the_fuel() {
    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
    let (sel, track) = Track::open(&data, Some("zandvoort")).unwrap();
    let v = Venue { track: Some(Arc::new(track)), track_file: Some(sel.file), track_id: sel.id, ..venue(TireStart::default()) };
    let tank = v.def.params.fuel.unwrap();
    let fuel = |arg: Option<FuelArg>| Venue { fuel_arg: arg, ..v.clone() }.refuel().map(|v| v.fuel);
    assert_eq!(fuel(None).unwrap(), None, "practice: the car as weighed");
    let (per_lap, lap) = v.fuel_estimate().unwrap();
    assert!((0.4..0.6).contains(&per_lap) && (110.0..130.0).contains(&lap), "{per_lap} kg a lap, {lap} s");
    assert_eq!(fuel(Some(FuelArg::Full)).unwrap(), Some(tank.capacity()));
    assert_eq!(fuel(Some(FuelArg::Litres(10.0))).unwrap(), Some(10.0 * tank.density_kg_per_l));
    assert_eq!(fuel(Some(FuelArg::Share(0.4))).unwrap(), Some(0.4 * tank.capacity()), "the menu's share");
    assert!(fuel(Some(FuelArg::Litres(tank.capacity_l + 1.0))).is_err(), "more than the tank holds");
    let fuelled = Venue { fuel_arg: Some(FuelArg::Litres(10.0)), ..v.clone() }.refuel().unwrap();
    assert_eq!(fuelled.new_car().fuel(), Some(10.0 * tank.density_kg_per_l));
    let mut bare = v.clone();
    bare.def.params.fuel = None;
    bare.fuel_plan = Arc::default();
    assert_eq!(bare.clone().refuel().unwrap().fuel, None);
    assert!(Venue { fuel_arg: Some(FuelArg::Full), ..bare }.refuel().is_err());
}

#[test]
fn practice_starts_in_the_pit_lane() {
    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
    let (sel, track) = Track::open(&data, Some("zandvoort")).unwrap();
    let track = Arc::new(track);
    let v = Venue { track: Some(track.clone()), track_file: Some(sel.file), track_id: sel.id, pit_start: true, ..venue(TireStart::default()) };
    let (x, y, _) = track.pit_start().expect("zandvoort has a pit lane");
    let from = |car: &Car, (x, y): (f64, f64)| (car.state.position.x - x).phypot(car.state.position.y - y);
    let at = |car: &Car| from(car, (x, y));
    let mut car = v.new_car();
    assert!(at(&car) < 1e-9, "the driver starts in the pit box");
    let mut timer = LapTimer::new();
    for k in 0..2000 {
        car.step(&Controls { brake: 0.3, ..Default::default() }, 1e-3);
        let _ = timer.update(&track, car.state.position, None, f64::from(k) * 1e-3);
    }
    assert!(at(&car) < 0.05, "parked: moved {:.3} m", at(&car));
    assert!(timer.in_progress().is_none(), "no lap from the pit box");
    let reset = v.reset_car(&car);
    assert!(at(&reset) < 1e-9, "a reset goes back to the pit box");
    let h = v.replay_header("test");
    assert!(h.pit_start);
    let back = Venue::from_replay(&h, &data).unwrap();
    assert_eq!(back.new_car().state_digest(), h.start_digest);
    let (sx, sy, _) = track.start_position();
    let robot_mode = Venue { pit_start: false, ..v };
    assert!(from(&robot_mode.new_car(), (sx, sy)) < 1e-9);
    assert!(!robot_mode.replay_header("test").pit_start);
}

#[test]
fn shifter_slots_decode_to_gears() {
    let map = ShifterMap { device: "shifter".into(), gears: vec![0, 1, 2, 3], reverse: Some(6) };
    assert_eq!(map.lever(0), 0);
    assert_eq!(map.lever(1 << 0), 1);
    assert_eq!(map.lever(1 << 3), 4);
    assert_eq!(map.lever(1 << 6), -1);
    assert_eq!(map.lever(1 << 5), 0, "unmapped button is neutral");
    let no_reverse = ShifterMap { reverse: None, ..map };
    assert_eq!(no_reverse.lever(1 << 6), 0);
}

#[test]
fn configs_without_clutch_or_shifter_still_load() {
    let minimal = r#"
                wheel_device = "W"
                pedal_device = "P"
                wheel_rotation_deg = 900.0
                base_max_torque_nm = 12.0
                ffb_gain = 0.5
                ffb_max_output = 0.8
                [throttle]
                axis = 2
                released = -1.0
                pressed = 1.0
                [brake]
                axis = 99
                released = -1.0
                pressed = 1.0
            "#;
    let cfg: ControlsConfig = toml::from_str(minimal).unwrap();
    assert!(cfg.clutch.is_none() && cfg.shifter.is_none());
    assert_eq!(cfg.brake.read_axes(&[0.0; 8]), 0.0);
    assert!(!toml::to_string(&cfg).unwrap().contains("shifter"));

    let with_shifter = format!("{minimal}\n[shifter]\ndevice = \"H\"\ngears = [0, 1, 2, 3]\n");
    let cfg: ControlsConfig = toml::from_str(&with_shifter).unwrap();
    assert_eq!(cfg.shifter.as_ref().unwrap().reverse, None);

    let cfg: ControlsConfig = toml::from_str(minimal).unwrap();
    assert_eq!(cfg.display, DisplayConfig::default());
    assert!(!cfg.display.triple_screen.enabled && cfg.display.hud && cfg.display.preset().msaa_samples == 4);
    assert!(cfg.display.preset().shadows, "shadows on by default");
    assert_eq!(cfg.display.quality, Quality::High);
    let older = format!("{minimal}
[display]
msaa_samples = 4
hud = true
");
    assert!(toml::from_str::<ControlsConfig>(&older).unwrap().display.preset().shadows);
    let off = format!("{minimal}
[display]
shadows = false
");
    assert!(!toml::from_str::<ControlsConfig>(&off).unwrap().display.preset().shadows);
    let low = format!("{minimal}
[display]
quality = \"low\"
msaa_samples = 4
");
    let d = toml::from_str::<ControlsConfig>(&low).unwrap().display;
    assert_eq!(d.quality, Quality::Low);
    let p = d.preset();
    assert!(p.msaa_samples == 4 && !p.ambient_occlusion && p.shadow_map_size == 1024);
    #[cfg(windows)]
    {
        let o = d.render_options();
        assert!(o.msaa_samples == 4 && o.anisotropy == 4 && o.detail_distance == 0.5 && o.shadow_map_size == 1024);
    }
    assert!(toml::from_str::<ControlsConfig>(&format!("{minimal}\n[display]\nquality = \"ultra\"\n")).is_err());
    let written = toml::to_string(&cfg).unwrap();
    assert!(written.contains("quality = \"high\"") && !written.contains("msaa_samples"), "{written}");
    let triple = format!("{minimal}\n[display.triple_screen]\nenabled = true\nbezel_mm = 30.0\n");
    let cfg: ControlsConfig = toml::from_str(&triple).unwrap();
    let t = &cfg.display.triple_screen;
    assert!(t.enabled && t.bezel_mm == 30.0 && t.distance_mm == 650.0);
    let g = t.geometry().unwrap();
    assert!((g.bezel - 0.030).abs() < 1e-12 && (g.side_angle - 60f64.to_radians()).abs() < 1e-12);
    assert!(toml::from_str::<ControlsConfig>(&format!("{minimal}\n[display]\nmsaa = 4\n")).is_err());
    let flat_out = TripleScreenConfig { side_angle_deg: 95.0, ..TripleScreenConfig::default() };
    assert!(flat_out.geometry().is_err());
}

#[test]
fn repeatable_frames_see_the_same_states_however_the_threads_are_timed() {
    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
    let tires = TireStart { ambient: Ambient::from_celsius(DEFAULT_AIR_C, DEFAULT_AIR_C + ROAD_ABOVE_AIR_C), ..TireStart::default() };
    let venue = Venue::open(&data, DEFAULT_CAR, Some(None), tires, true, None).expect("venue");
    let track = venue.track.clone().expect("track");
    let robot = Robot { centreline: false, pace: None, kerbs: None };
    let dt = 1.0 / f64::from(PHYSICS_HZ);
    let total = repeatable_steps(0.8);
    assert_eq!(total, 800);
    let run = |physics_pause: u64, render_pause: u64| -> Vec<[u64; 7]> {
        let shared = Shared::default();
        let (mut to_render, mut from_physics) = handoffs();
        thread::scope(|s| {
            let physics = s.spawn(|| {
                let (mut car, mut pilot) = (venue.new_car(), robot.pilot(&venue));
                let mut snap = Snapshot::default();
                let (mut out, mut c, mut steps, mut publishes) = (CarOutput::default(), Controls::default(), 0u64, 0u64);
                while steps < total {
                    let Some(wanted) = shared.wanted_steps(steps) else { break };
                    while steps < wanted.min(total) {
                        c = pilot.controls(&track, &mut car, &out, dt);
                        out = car.step(&c, dt);
                        steps += 1;
                    }
                    snap = Snapshot::of(&car, &out, &c, steps as f64 * dt, &snap);
                    to_render.snapshot.publish(&snap);
                    publishes += 1;
                    if physics_pause > 0 && publishes.is_multiple_of(physics_pause) {
                        thread::sleep(Duration::from_millis(1));
                    }
                    shared.steps_done(steps);
                }
            });
            let mut seen = Vec::new();
            for frame in 0..total / REPEATABLE_FRAME_STEPS + 3 {
                shared.want_steps((frame * REPEATABLE_FRAME_STEPS).min(total));
                if render_pause > 0 && frame.is_multiple_of(render_pause) {
                    thread::sleep(Duration::from_millis(1));
                }
                shared.wait_for_steps(|| physics.is_finished()).expect("lockstep");
                let s = *from_physics.snapshot.read();
                let shown = (frame * REPEATABLE_FRAME_STEPS).min(total) as f64 * dt;
                assert!((s.time - shown).abs() < 1e-12, "frame {frame}: {} s, not {shown} s", s.time);
                let w = &s.wheels[0];
                seen.push([s.time, s.position.x, s.position.y, s.orientation.w, w.spin, s.acceleration.z, s.steering_wheel_angle].map(f64::to_bits));
            }
            shared.stop.store(true, Ordering::SeqCst);
            seen
        })
    };
    let steady = run(0, 0);
    let last = steady.last().map(|v| v.map(f64::from_bits)).expect("frames");
    assert!(last[4] != 0.0 && steady.first() != steady.last());
    assert!(steady == run(3, 0), "physics paused now and then");
    assert!(steady == run(0, 5), "frames paused now and then");
}

#[test]
fn shots_with_their_own_camera_skip_the_triple_projection() {
    let triple = Some(TripleScreenConfig::default().geometry().unwrap());
    let aspect = 16.0 / 9.0;
    let orbit = ShotView::Orbit { bearing: 0.0, distance: 5.0, height: 1.0, target: Vec3::ZERO };
    let fixed = ShotView::Fixed(apex_render::Camera { position: Vec3::ZERO, orientation: apex_core::math::Quat::IDENTITY, vertical_fov: 1.0 });
    let sun = ShotView::SunOrbit { bearing: 0.0, distance: 5.0, height: 1.0, target: Vec3::ZERO };
    for own in [ShotView::Mirror(0.25), orbit, sun, fixed, ShotView::Scenery("preview_scenery_gantry.png")] {
        assert!(frame_screens(triple, Some(own), aspect).is_none(), "{own:?}");
    }
    for rig in [ShotView::Live, ShotView::Cockpit, ShotView::CockpitPosed(1.0)] {
        assert!(frame_screens(triple, Some(rig), aspect).is_some(), "{rig:?}");
    }
    assert!(frame_screens(triple, None, aspect).is_some());
    assert!(frame_screens(None, None, aspect).is_none() && frame_screens(None, Some(ShotView::Cockpit), aspect).is_none());
}

#[test]
fn display_args_override_the_config() {
    let args = DisplayArgs { triple: true, msaa: Some(1), no_hud: true, no_shadows: true, ..Default::default() };
    let d = args.apply(DisplayConfig::default());
    assert!(d.triple_screen.enabled && !d.hud && d.preset().msaa_samples == 1 && !d.preset().shadows);
    let cfg = DisplayConfig { msaa_samples: Some(8), ..DisplayConfig::default() };
    assert_eq!(DisplayArgs::default().apply(cfg.clone()), cfg);
    let medium = DisplayArgs { quality: Some(Quality::Medium), ..Default::default() }.apply(cfg.clone());
    assert_eq!(medium.preset(), Quality::Medium.preset());
    let p = DisplayArgs { quality: Some(Quality::Medium), no_ao: true, msaa: Some(4), ..Default::default() }.apply(cfg).preset();
    assert!(p.msaa_samples == 4 && !p.ambient_occlusion && p.anisotropy == 8);
}

#[test]
fn gear_labels() {
    assert_eq!(gear_label(-1), "R");
    assert_eq!(gear_label(0), "N");
    assert_eq!(gear_label(3), "3");
}

fn cli(args: &[&str]) -> Result<Cli, String> {
    parse(&args.iter().map(|a| a.to_string()).collect::<Vec<_>>())
}

fn runs(args: &[&str]) -> (Mode, Options) {
    match cli(args) {
        Ok(Cli::Run(mode, options)) => (mode, *options),
        other => panic!("{args:?}: {other:?}"),
    }
}

fn refused(args: &[&str]) -> String {
    match cli(args) {
        Err(e) => e,
        Ok(c) => panic!("{args:?} parsed as {c:?}"),
    }
}

#[test]
fn a_slip_on_the_command_line_is_an_error_not_a_drive() {
    assert!(refused(&["drive", "menu"]).contains("\"drive\""));
    assert!(refused(&["drive"]).contains("\"drive\""));
    assert!(refused(&["menu", "extra"]).contains("\"extra\""));
    assert!(refused(&["--trak", "x"]).contains("\"--trak\""));
    assert!(refused(&["preview", "abc"]).contains("\"abc\""));
    assert!(refused(&["bench", "--quality"]).contains("--quality"));
    assert!(refused(&["bench", "--quality", "ultra"]).contains("\"ultra\""));
    assert!(refused(&["--triple", "menu"]).contains("comes first"));
    assert!(refused(&["--track", "zandvoort", "preview"]).contains("comes first"));
    assert!(refused(&["menu", "drive"]).contains("comes first"));
    assert!(refused(&["preview", "10", "lap"]).contains("comes first"));
    for args in [
        &["menuu"][..],
        &["-x"],
        &["--track"],
        &["--track", "--triple"],
        &["preview", "10", "20"],
        &["preview", "-5"],
        &["preview", "0"],
        &["bench", "inf"],
        &["lap", "0"],
        &["lap", "2.5"],
        &["lap", "1", "2"],
        &["replay"],
        &["replay", "a.replay", "b.replay"],
        &["audio", "a.replay", "x"],
        &["audio", "30", "40"],
        &["calibrate", "fanatec", "pedals"],
        &["calibrate-buttons", "x"],
        &["calibrate-shifter", "x"],
        &["calibrate-menu", "x"],
        &["menu-preview", "x"],
        &["menu-preview", "--shots"],
        &["tracks", "extra"],
        &["tracks", "--track", "x"],
        &["dash-beacon", "x"],
        &["textures", "bogus"],
        &["textures", "standin", "a", "b"],
        &["textures", "standin", "--dry-run"],
        &["textures", "fetch", "--dryrun"],
        &["--size", "1920"],
        &["--size", "0x1080"],
        &["--date", "13-40"],
        &["--time", "25:00"],
        &["--sun", "20"],
        &["--sun", "95,270"],
        &["--skies", "june,march"],
        &["--clouds", "2"],
        &["--visibility", "0"],
        &["--rain", "-0.5"],
        &["--volume", "1.5"],
        &["--msaa", "four"],
        &["--camera", "drone"],
        &["--field", "12"],
        &["--race", "5"],
        &["--qualify", "10"],
        &["--ai-level", "95"],
        &["--follow", "2"],
        &["--listen-at", "300"],
        &["--fuel", "-1"],
        &["--fuel", "half"],
        &["--fuel"],
        &["--gpu-budget", "0"],
        &["--wet", "2"],
        &["--pace", "0"],
        &["--pace", "grip:0"],
        &["--pace", "grip0.9"],
        &["--pace", "fast"],
        &["--kerbs"],
        &["--kerbs", "-0.1"],
        &["--kerbs", "3"],
        &["--gain", "nan"],
        &["--ambient", "warm"],
        &["--stream-port", "70000"],
        &["replay", "a.replay", "--speed", "0"],
    ] {
        refused(args);
    }
}

#[test]
fn the_documented_command_lines_parse() {
    let (mode, o) = runs(&[]);
    assert_eq!(mode, Mode::Drive);
    assert!(o.track.is_none() && !o.proving_ground && o.car_file == DEFAULT_CAR && o.stream_port == Some(stream::DEFAULT_PORT));
    assert!(o.robot.pace.is_none() && !o.robot.centreline && o.auto_start && o.speed == 1.0);
    let (mode, o) = runs(&["--track", "zandvoort", "--triple"]);
    assert!(mode == Mode::Drive && o.track.as_deref() == Some("zandvoort") && o.display.triple);

    let (mode, o) = runs(&["preview", "20", "--track", "zandvoort", "--shots", "DIR", "--repeatable"]);
    assert_eq!(mode, Mode::Preview { seconds: 20.0 });
    assert!(o.display.shots == Some(PathBuf::from("DIR")) && o.display.repeatable);
    assert_eq!(runs(&["preview"]).0, Mode::Preview { seconds: 10.0 });
    assert_eq!(runs(&["preview", "3"]).0, Mode::Preview { seconds: 3.0 });
    let (_, o) = runs(&["preview", "--textures", "out/textures/standin"]);
    assert_eq!(o.display.textures.as_deref(), Some("out/textures/standin"));

    let (mode, o) = runs(&["bench", "--lap", "--date", "01-15"]);
    assert!(mode == Mode::Bench { seconds: 20.0 } && o.display.lap && o.display.date.as_deref() == Some("01-15"));
    let (mode, o) = runs(&["bench", "10", "--quality", "low", "--size", "5760x1080", "--gpu-budget", "2.083", "--count-pixels", "--skies", "june,evening"]);
    assert_eq!(mode, Mode::Bench { seconds: 10.0 });
    let d = &o.display;
    assert!(d.quality == Some(Quality::Low) && d.size == Some((5760, 1080)) && d.gpu_budget == Some(2.083) && d.count_pixels);
    assert_eq!(runs(&["bench", "--skies", "all"]).1.display.skies.as_deref(), Some("all"));

    assert_eq!(runs(&["lap"]).0, Mode::Lap { laps: 2 });
    let (_, o) = runs(&["lap", "--camera", "tv"]);
    assert_eq!(o.display.camera.as_deref(), Some("tv"));
    let (mode, o) = runs(&["lap", "3", "--track", "zandvoort"]);
    assert!(mode == Mode::Lap { laps: 3 } && o.track.as_deref() == Some("zandvoort"));
    let (_, o) = runs(&["lap", "1", "--pace", "0.9", "--centreline"]);
    assert!(o.robot.pace == Some(Pace::G(0.9)) && o.robot.centreline);
    assert_eq!(runs(&["lap", "--pace", "grip"]).1.robot.pace, Some(Pace::Grip(Autopilot::GRIP_SHARE)));
    assert_eq!(runs(&["lap", "--pace", "grip:0.9"]).1.robot.pace, Some(Pace::Grip(0.9)));
    assert_eq!(runs(&["lap", "3", "--track", "zandvoort", "--kerbs", "0.4"]).1.robot.kerbs, Some(0.4));
    assert_eq!(runs(&["lap"]).1.robot.kerbs, None);
    assert_eq!(runs(&["lap", "--fuel", "full"]).1.fuel, Some(FuelArg::Full));
    assert_eq!(runs(&["lap", "--fuel", "12.5"]).1.fuel, Some(FuelArg::Litres(12.5)));
    assert_eq!(runs(&["lap"]).1.fuel, None);

    assert_eq!(runs(&["audio"]).0, Mode::Audio { file: None, seconds: None });
    assert_eq!(runs(&["audio", "30"]).0, Mode::Audio { file: None, seconds: Some(30.0) });
    let (mode, o) = runs(&["audio", "out/drive/session.replay", "12", "--record", "out/a.wav", "--volume", "0.5"]);
    assert_eq!(mode, Mode::Audio { file: Some(PathBuf::from("out/drive/session.replay")), seconds: Some(12.0) });
    assert!(o.record == Some(PathBuf::from("out/a.wav")) && o.display.sound.volume == 0.5 && o.display.volume_set);
    assert_eq!(runs(&["audio", "x.replay"]).0, Mode::Audio { file: Some(PathBuf::from("x.replay")), seconds: None });

    let (mode, o) = runs(&["replay", "out/drive/session.replay", "--headless", "--speed", "4"]);
    assert!(mode == Mode::Replay { file: PathBuf::from("out/drive/session.replay") } && o.headless && o.speed == 4.0);
    assert_eq!(runs(&["replay", "x.replay", "--headless", "--trajectory", "out/x.traj"]).1.trajectory, Some(PathBuf::from("out/x.traj")));
    assert!(refused(&["replay", "x.replay", "--trajectory", "t"]).contains("--headless"));
    assert!(refused(&["lap", "--trajectory", "t"]).contains("drive replay"));

    assert_eq!(runs(&["menu"]).0, Mode::Menu);
    assert_eq!(runs(&["menu", "--track", "zandvoort", "--triple"]).0, Mode::Menu);
    let (mode, o) = runs(&["menu-preview", "--shots", "DIR", "--triple", "--test-library"]);
    assert!(mode == Mode::MenuPreview && o.display.shots.is_some() && o.display.triple && o.display.test_library);
    assert_eq!(runs(&["calibrate"]).0, Mode::Calibrate { device: None });
    assert_eq!(runs(&["calibrate", "Fanatec"]).0, Mode::Calibrate { device: Some("Fanatec".into()) });
    assert_eq!(runs(&["calibrate-buttons"]).0, Mode::CalibrateButtons);
    assert_eq!(runs(&["calibrate-shifter"]).0, Mode::CalibrateShifter);
    assert_eq!(runs(&["calibrate-menu"]).0, Mode::CalibrateMenu);

    assert!(matches!(cli(&["tracks"]), Ok(Cli::Tracks)));
    assert!(matches!(cli(&["dash-beacon"]), Ok(Cli::DashBeacon)));
    assert!(matches!(cli(&["--help"]), Ok(Cli::Help)));
    assert!(matches!(cli(&["preview", "-h"]), Ok(Cli::Help)));
    use crate::textures::Action;
    assert!(matches!(cli(&["textures"]), Ok(Cli::Textures(Action::List))));
    assert!(matches!(cli(&["textures", "standin"]), Ok(Cli::Textures(Action::Standin(d))) if d == Path::new(crate::textures::STANDIN_ROOT)));
    assert!(matches!(cli(&["textures", "standin", "out/x"]), Ok(Cli::Textures(Action::Standin(d))) if d == Path::new("out/x")));
    assert!(matches!(cli(&["textures", "fetch", "--dry-run"]), Ok(Cli::Textures(Action::Fetch(f))) if f.dry_run && !f.force && f.only.is_empty()));
    assert!(matches!(
        cli(&["textures", "fetch", "--force", "--optional", "asphalt", "grass"]),
        Ok(Cli::Textures(Action::Fetch(f))) if f.force && f.optional && f.only == ["asphalt", "grass"]
    ));
}

#[test]
fn a_preview_records_a_video_or_frames() {
    let (mode, o) = runs(&[
        "preview", "251", "--track", "zandvoort", "--camera", "cockpit", "--size", "1920x1080", "--no-hud", "--video", "out/video/lap.mp4", "--clip",
        "124.5,250.5",
    ]);
    assert_eq!(mode, Mode::Preview { seconds: 251.0 });
    let (d, r) = (&o.display, &o.display.record);
    assert!(d.repeatable && d.no_hud && d.size == Some((1920, 1080)) && d.camera.as_deref() == Some("cockpit"));
    assert!(r.on() && r.video == Some(PathBuf::from("out/video/lap.mp4")) && r.frames.is_none() && r.fps() == 60 && r.clip == Some((124.5, 250.5)));
    assert!(!r.wants(124.49) && r.wants(124.5) && r.wants(250.5) && !r.past(250.5) && r.past(250.52));
    let (_, o) = runs(&["preview", "20", "--frames", "DIR", "--fps", "30", "--ffmpeg", "C:/ffmpeg/bin/ffmpeg.exe"]);
    let r = &o.display.record;
    assert!(r.frames == Some(PathBuf::from("DIR")) && r.fps() == 30 && r.clip.is_none() && r.wants(0.0) && !r.past(1e6));
    assert!(o.display.repeatable && r.ffmpeg == Some(PathBuf::from("C:/ffmpeg/bin/ffmpeg.exe")));
    let (_, o) = runs(&["preview", "20"]);
    assert!(!o.display.record.on() && !o.display.repeatable);
    for args in [
        &["lap", "--video", "a.mp4"][..],
        &["bench", "--frames", "DIR"],
        &["--video", "a.mp4"],
        &["preview", "--video"],
        &["preview", "--fps", "60"],
        &["preview", "--clip", "1,2"],
        &["preview", "--ffmpeg", "ffmpeg.exe"],
        &["preview", "--video", "a.mp4", "--fps", "5"],
        &["preview", "--video", "a.mp4", "--fps", "sixty"],
        &["preview", "--video", "a.mp4", "--clip", "5"],
        &["preview", "--video", "a.mp4", "--clip", "5,2"],
        &["preview", "--video", "a.mp4", "--clip", "-1,2"],
        &["preview", "10", "--video", "a.mp4", "--clip", "2,11"],
        &["preview", "--video", "a.mp4", "--shots", "DIR"],
    ] {
        refused(args);
    }
    assert!((0..1000).all(|k| lockstep_steps(k, REPEATABLE_FPS) == k * REPEATABLE_FRAME_STEPS));
    assert_eq!((1..=6).map(|k| lockstep_steps(k, 60)).collect::<Vec<_>>(), [17, 33, 50, 67, 83, 100]);
    assert_eq!(lockstep_steps(60 * 125, 60), 125 * u64::from(PHYSICS_HZ));
}

#[test]
fn every_option_parses() {
    let (mode, o) = runs(&[
        "--car", "cars/x.toml", "--track", "t", "--proving-ground", "--gain", "0.8", "--quality", "medium", "--msaa", "1", "--no-hud",
        "--no-shadows", "--no-ao", "--no-auto-exposure", "--head-movement", "--date", "2026-01-15", "--time", "18:30", "--sun", "-5,270",
        "--clouds", "0.5", "--visibility", "12", "--rain", "0.3", "--test-scene", "--ambient", "-5", "--track-temp", "10",
        "--warm-tires", "--no-thermal-grip", "--wet", "0.5", "--no-auto-start", "--record", "out/x.replay", "--stream-port", "5000",
        "--no-sound", "--volume", "0", "--no-dash", "--damage",
    ]);
    assert_eq!(mode, Mode::Drive);
    assert!(o.car_file == "cars/x.toml" && o.track.as_deref() == Some("t") && o.proving_ground && o.gain == Some(0.8));
    let d = &o.display;
    assert!(d.quality == Some(Quality::Medium) && d.msaa == Some(1) && d.no_hud && d.no_shadows && d.no_ao && d.no_auto_exposure);
    assert!(d.head_movement && d.date.as_deref() == Some("2026-01-15") && d.time.as_deref() == Some("18:30") && d.sun == Some((-5.0, 270.0)));
    assert!(d.clouds == Some(0.5) && d.visibility == Some(12.0) && d.rain == Some(0.3) && d.test_scene && !d.sound.enabled && d.volume_set);
    assert!(o.tires.warm && !o.tires.warm_brakes && !o.tires.thermal_grip && o.tires.ambient == Ambient::from_celsius(-5.0, 10.0));
    assert!(o.wet == Some(0.5) && !o.auto_start && o.record == Some(PathBuf::from("out/x.replay")) && o.stream_port == Some(5000) && o.no_dash);
    assert!(o.damage);
    let (_, o) = runs(&["--ambient", "10", "--no-stream", "--proving-ground", "--track", "t"]);
    assert!(o.tires.ambient == Ambient::from_celsius(10.0, 15.0) && o.stream_port.is_none() && !o.proving_ground);
    let (_, o) = runs(&["--warm-brakes"]);
    assert!(o.tires.warm_brakes && !o.tires.warm, "--warm-brakes warms the brakes only (APE-222)");
    let (_, o) = runs(&["--cold-engine"]);
    assert!(o.tires.cold_engine && !TireStart::default().cold_engine);
    let (_, o) = runs(&["--pads", "carried", "--fluid-age", "6"]);
    assert_eq!((o.pads, o.fluid_age), (Some(PadsArg::Carried), Some(6.0)));
    assert_eq!(runs(&["--pads", "4.5"]).1.pads, Some(PadsArg::Millimetres(4.5)));
    assert_eq!(runs(&["--pads", "new"]).1.pads, Some(PadsArg::New));
    assert!(refused(&["--pads", "worn"]).contains("--pads"));
    assert!(refused(&["--fluid-age", "-1"]).contains("--fluid-age"));
}

#[test]
fn fluid_age_and_pads_set_the_driver_s_brakes() {
    let v = venue(TireStart::default()).with_brakes(Some(PadsArg::Millimetres(4.0)), Some(12.0)).unwrap();
    let f = v.def.params.brakes.fluid.unwrap();
    assert!((f.water_percent - 2.0).abs() < 1e-12 && v.fluid_water == Some(f.water_percent));
    assert!(f.boiling_point() < f.dry_boiling_point_c + ZERO_CELSIUS - 40.0, "{}", f.boiling_point());
    assert_eq!(v.new_car().pad_thickness(), Some([4e-3; 4]));
    assert_eq!(Venue { pads: None, ..v.clone() }.new_car().pad_thickness(), Some([12e-3; 4]), "new pads unless set");
    assert!(v.brakes_text().starts_with("pads 4.00 / 4.00"), "{}", v.brakes_text());
    assert!(venue(TireStart::default()).with_brakes(Some(PadsArg::Millimetres(30.0)), None).is_err());
    let new = venue(TireStart::default()).with_brakes(Some(PadsArg::New), None).unwrap();
    assert_eq!((new.pads, new.fluid_water), (None, None));
    assert_eq!(new.new_car().state_digest(), venue(TireStart::default()).new_car().state_digest());
}

#[cfg(windows)]
#[test]
fn column_feel_is_the_car_column_through_the_gain() {
    let column = ColumnParams { inertia: 0.025, friction: 0.3, damping: 0.2, friction_speed: 0.3 };
    let (gain, base, half) = (0.5, 12.0, 450f64.to_radians());
    let feel = column_feel(&column, gain, base, half);
    for omega in [-6.0, -1.0, -0.2, 0.0, 0.05, 0.4, 3.0] {
        let device = feel.force(-omega / half);
        let expected = -column.torque(omega) * gain / base;
        assert!((device - expected).abs() < 1e-12, "omega {omega}: {device} vs {expected}");
    }
}

#[cfg(windows)]
#[test]
fn a_steady_robot_step_allocates_nothing() {
    use apex_core::phase::{self, Phase, PhaseTimes};
    use apex_platform::alloc_count;
    use crate::sound::SoundTap;
    assert!(alloc_count::installed());
    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
    let tires = TireStart { ambient: Ambient::from_celsius(DEFAULT_AIR_C, DEFAULT_AIR_C + ROAD_ABOVE_AIR_C), ..TireStart::default() };
    let venue = Venue::open(&data, DEFAULT_CAR, Some(Some("zandvoort")), tires, true, None).expect("venue");
    let track = venue.track.clone().expect("track");
    let mut car = venue.new_car();
    let mut pilot = Robot::default().pilot(&venue);
    let mut barriers = venue.barriers();
    assert!(barriers.is_some(), "Zandvoort has barriers");
    let mut marshal = crate::marshal::Marshal::default();
    let mut tape = TapeWriter::new(&venue.replay_header("robot (allocation test)"));
    let mut sound = SoundTap::new(&car);
    let mut row = Vec::with_capacity(telemetry_channels().len());
    let mut hint = None;
    let mut out = CarOutput::default();
    let dt = 1.0 / f64::from(PHYSICS_HZ);
    let mut step = |k: u64, car: &mut Car, out: &mut CarOutput| {
        crate::walls::before_step(&mut barriers, car);
        super::venue::marshal_robot(&mut marshal, &venue, car, &mut tape, &mut pilot, dt);
        let c = pilot.controls(&track, &mut Taped { car, tape: &mut tape }, out, dt);
        tape.step(&c);
        *out = car.step(&c, dt);
        let (impulse, scrape) = crate::walls::impulse_and_scrape(&barriers, car, dt);
        sound.touch(impulse, scrape);
        sound.update(car, out, &c, Some(&track), dt);
        let _phase = phase::enter(Phase::Telemetry);
        telemetry_row(&mut row, k as f64 * dt, car, out, &c, FfbRow::command(0.0), Some(&track), &mut hint);
    };
    for k in 0..6000 {
        step(k, &mut car, &mut out);
    }
    let allocations = || alloc_count::this_thread().count;
    phase::record_on_this_thread(true);
    phase::count_allocations_with(Some(allocations));
    let mut times = PhaseTimes::new();
    let mut by_phase = [0u64; phase::COUNT];
    let before = allocations();
    for k in 6000..10_000 {
        phase::begin_step();
        step(k, &mut car, &mut out);
        for (sum, n) in by_phase.iter_mut().zip(phase::end_step(&mut times)) {
            *sum += n;
        }
    }
    let made = allocations() - before;
    phase::record_on_this_thread(false);
    phase::count_allocations_with(None);
    assert!(car.body_velocity().x > 20.0, "the robot is lapping: {:?}", car.body_velocity());
    let by: Vec<String> = Phase::ALL.iter().zip(by_phase).filter(|(_, n)| *n > 0).map(|(p, n)| format!("{} {n}", p.name())).collect();
    assert_eq!(made, 0, "4000 steps allocated {made} times: {}", by.join(", "));
    for p in [Phase::Car, Phase::Surface, Phase::Tires, Phase::Drivetrain, Phase::Barriers, Phase::Robot, Phase::Marshal, Phase::Sound, Phase::Telemetry] {
        assert!(times.spread(p).mean > 0.0, "{p:?} timed");
    }
}

fn replayed_trajectory(tape: &Tape, venue: &Venue, nudge_at: Option<usize>) -> apex_core::trajectory::Trajectory {
    let mut t = apex_core::trajectory::Trajectory::new(tape.header.dt, "test", super::trajectory::trajectory_channels());
    let mut pb = Playback::new(tape, venue);
    let (mut lines, mut row, mut yaw) = (Vec::new(), Vec::new(), None);
    let mut step = 0;
    loop {
        if nudge_at == Some(step) {
            pb.car.state.angular_velocity.z += 1e-3;
        }
        if !pb.step(&mut lines) {
            break;
        }
        super::trajectory::trajectory_row(&mut row, &pb.car, &pb.out, &pb.controls, &mut yaw);
        t.push(&row);
        step += 1;
    }
    t
}

#[test]
fn a_replayed_trajectory_finds_the_step_a_nudge_was_given_and_what_it_moved_first() {
    use apex_core::trajectory::compare;
    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
    let (sel, track) = Track::open(&data, Some("zandvoort")).unwrap();
    let v = Venue { track: Some(Arc::new(track)), track_file: Some(sel.file), track_id: sel.id, ..venue(TireStart::default()) };
    let mut car = v.new_car();
    let mut tape = TapeWriter::new(&v.replay_header("test"));
    let mut pilot = Autopilot::new();
    let mut out = CarOutput::default();
    let track = v.track.clone().unwrap();
    for _ in 0..6000 {
        let c = pilot.controls(&track, &mut Taped { car: &mut car, tape: &mut tape }, &out, 1e-3);
        tape.step(&c);
        out = car.step(&c, 1e-3);
    }
    let tape = Tape::parse(tape.finish(&car)).unwrap();
    let base = replayed_trajectory(&tape, &v, None);
    assert_eq!(base.rows(), 6000);
    assert!(compare(&base, &replayed_trajectory(&tape, &v, None)).unwrap().identical(), "a replay is bit for bit");

    let d = compare(&base, &replayed_trajectory(&tape, &v, Some(4200))).unwrap();
    let first = d.first_difference.as_ref().unwrap();
    assert_eq!(first.step, 4200, "{}", d.headline());
    assert!(first.deltas.iter().all(|x| x.group != "input"), "the inputs are the tape's: {:?}", first.groups());
    assert!(first.deltas.iter().any(|x| x.name == "yaw_rate"));
    let beyond = d.first_beyond.as_ref().unwrap();
    assert_eq!(beyond.step, 4200, "a 0.057 deg/s nudge is beyond yaw rate's 0.05");
    assert_eq!(beyond.deltas[0].name, "yaw_rate", "{}", d.markdown(8));
    assert!(d.channels.iter().filter(|c| c.group == "input").all(|c| c.first_difference.is_none()));
    assert!(d.channels.iter().filter(|c| c.first_difference.is_some()).all(|c| c.first_difference >= Some(4200)));
    assert!(d.markdown(8).contains("step 4201 (4.201 s)"));
}
