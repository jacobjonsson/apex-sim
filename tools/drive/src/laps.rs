use crate::hud::{LapInfo, SectorInfo, lap_text, sector_text};
use apex_track::{Lap, LapTimer, SECTORS, TimingEvents, WheelContacts};
use apex_vehicle::{Car, CarOutput};

pub fn wheel_contacts(car: &Car, out: &CarOutput) -> WheelContacts {
    let def = car.definition();
    let (f, r) = (def.front_tire.structure.tread_width, def.rear_tire.structure.tread_width);
    WheelContacts { points: out.corners.map(|c| c.contact), tread_widths: [f, f, r, r] }
}

pub fn sectors_text(sectors: &[f64; SECTORS]) -> String {
    sectors.iter().map(|&s| sector_text(Some(s))).collect::<Vec<_>>().join(" / ")
}

pub fn validity_text(lap: &Lap) -> String {
    match lap.invalid {
        None => "valid".into(),
        Some(i) => {
            let more = if lap.excursions > 1 { format!(", {} excursions", lap.excursions) } else { String::new() };
            format!("INVALID ({} at s = {:.0} m{more})", i.reason.describe(), i.s)
        }
    }
}

pub fn event_lines(ev: &TimingEvents, timer: &LapTimer) -> Vec<String> {
    let mut lines = Vec::new();
    if let Some(i) = ev.invalidated {
        lines.push(format!("{} at s = {:.0} m: lap invalid", i.reason.describe().to_uppercase(), i.s));
    }
    if let Some(s) = ev.sector
        && s.index + 1 < SECTORS
    {
        lines.push(format!("  S{} {}{}", s.index + 1, sector_text(Some(s.time)), if s.personal_best { "  (best)" } else { "" }));
    }
    if let Some(lap) = ev.lap {
        let best = lap.valid() && timer.best() == Some(lap.time);
        lines.push(format!(
            "LAP {}: {}{}  {}  {}",
            timer.laps.len(),
            lap_text(Some(lap.time)),
            if best { "  (best)" } else { "" },
            sectors_text(&lap.sectors),
            validity_text(&lap)
        ));
    }
    lines
}

pub fn lap_info(timer: &LapTimer, time: f64) -> LapInfo {
    let current = timer.current(time);
    let lap = timer.in_progress();
    let last = timer.laps.last();
    let best = timer.best_sectors();
    let this = lap.map(|l| l.sector_times()).unwrap_or_default();
    let valid = lap.is_some_and(|l| l.invalid.is_none());
    let sectors = std::array::from_fn(|k| match (this[k], last) {
        (Some(t), _) => SectorInfo { time: Some(t), this_lap: true, best: valid && best[k].is_none_or(|b| t < b) },
        (None, Some(l)) => SectorInfo { time: Some(l.sectors[k]), this_lap: false, best: l.valid() && best[k] == Some(l.sectors[k]) },
        (None, None) => SectorInfo::default(),
    });
    LapInfo {
        number: if current.is_some() { timer.laps.len() + 1 } else { 0 },
        current,
        last: last.map(|l| l.time),
        best: timer.best(),
        invalid: lap.is_some_and(|l| l.invalid.is_some()),
        sectors,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_core::fmath::PortableMath;
    use crate::autopilot::Autopilot;
    use apex_track::Track;
    use apex_vehicle::CarDefinition;
    use std::path::Path;
    use std::sync::Arc;

    #[test]
    fn robot_laps_are_valid_with_sectors() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Arc::new(Track::load(&data, "tracks/zandvoort.toml").expect("track"));
        let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car");
        let mut car = Car::new(def);
        car.set_surface(track.clone());
        let (x, y, yaw) = track.start_position();
        car.place(x, y, yaw);
        let mut pilot = Autopilot::new();
        let mut timer = LapTimer::new();
        let mut out = CarOutput::default();
        let (dt, mut t) = (1e-3, 0.0);
        let mut closest = f64::NEG_INFINITY;
        let mut lines = Vec::new();
        let mut mid_lap = None;
        while timer.laps.len() < 2 && t < 400.0 {
            let c = pilot.controls(&track, &mut car, &out, dt);
            out = car.step(&c, dt);
            t += dt;
            let ev = timer.update(&track, car.state.position, Some(&wheel_contacts(&car, &out)), t);
            closest = closest.max(timer.limits().margin());
            lines.extend(event_lines(&ev, &timer));
            if timer.laps.len() == 1 && mid_lap.is_none() && timer.in_progress().is_some_and(|l| l.splits[1].is_some()) {
                mid_lap = Some(lap_info(&timer, t));
            }
        }
        for l in &lines {
            println!("{l}");
        }
        println!("closest to the track limits: the most-inside tire {:.2} m inside the edge", -closest);
        assert_eq!(timer.laps.len(), 2);
        for lap in &timer.laps {
            assert!(lap.valid() && lap.excursions == 0, "{lap:?}");
            assert!((lap.sectors.iter().sum::<f64>() - lap.time).abs() < 1e-9);
            assert!(lap.sectors.iter().all(|&s| (45.0..60.0).contains(&s)), "{:?}", lap.sectors);
        }
        assert!(closest < -2.0, "{closest}");
        let ideal = timer.ideal().unwrap();
        assert!(ideal <= timer.best().unwrap() + 1e-9);
        assert_eq!(lines.len(), 6, "{lines:?}");
        assert!(lines[2].starts_with("LAP 1: ") && lines[2].ends_with("valid"), "{}", lines[2]);
        let info = mid_lap.unwrap();
        assert_eq!(info.number, 2);
        assert!(!info.invalid);
        assert!(info.sectors[0].this_lap && info.sectors[1].this_lap && !info.sectors[2].this_lap);
        assert_eq!(info.sectors[2].time, Some(timer.laps[0].sectors[2]));
        assert!(info.sectors[2].best, "lap 1's S3 is the best so far");
    }

    #[test]
    fn real_car_off_the_edge_invalidates_its_lap() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Arc::new(Track::load(&data, "tracks/zandvoort.toml").expect("track"));
        let new_car = |offset: f64| {
            let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car");
            let mut car = Car::new(def);
            car.set_surface(track.clone());
            let (x, y, yaw) = track.start_position();
            car.place(x - offset * yaw.psin(), y + offset * yaw.pcos(), yaw);
            car
        };
        let mut car = new_car(8.5);
        let mut timer = LapTimer::new();
        let mut events = Vec::new();
        let dt = 1e-3;
        let c = apex_vehicle::Controls { throttle: 0.4, ..Default::default() };
        for k in 1..=8000 {
            let out = car.step(&c, dt);
            let ev = timer.update(&track, car.state.position, Some(&wheel_contacts(&car, &out)), f64::from(k) * dt);
            events.extend(ev.invalidated);
        }
        let lap = timer.in_progress().expect("over the line");
        println!("on the grass: margin {:.3} m, {:?}", timer.limits().margin(), lap.invalid);
        assert!(timer.limits().all_off());
        assert_eq!(events.len(), 1, "{events:?}");
        assert_eq!(events[0].reason, apex_track::InvalidReason::TrackLimits);
        assert!(events[0].s < 1.0, "invalid from the line: {:?}", events[0]);
        assert_eq!(lap.excursions, 1);

        let mut car = new_car(0.0);
        let def = car.definition().clone();
        let onto = 0.4;
        let mut pilot = Autopilot::racing(&track, &def, Autopilot::reference_pace(&def), Some(onto));
        let mut timer = LapTimer::new();
        let mut out = CarOutput::default();
        let (mut t, mut outermost, mut closest) = (0.0, f64::NEG_INFINITY, f64::NEG_INFINITY);
        while timer.laps.is_empty() && t < 300.0 {
            let c = pilot.controls(&track, &mut car, &out, dt);
            out = car.step(&c, dt);
            t += dt;
            timer.update(&track, car.state.position, Some(&wheel_contacts(&car, &out)), t);
            let l = timer.limits();
            outermost = outermost.max(l.beyond.iter().copied().fold(f64::NEG_INFINITY, f64::max));
            closest = closest.max(l.margin());
        }
        let lap = timer.laps[0];
        println!(
            "kerb line: {} {}, outer tire up to {outermost:.2} m past the edge, inner tire at least {:.2} m inside",
            lap_text(Some(lap.time)),
            validity_text(&lap),
            -closest
        );
        assert!(lap.valid(), "{lap:?}");
        assert!(outermost > 0.5 * onto, "the kerb line's wheels {outermost:.2} m past the edge, planned up to {onto} m");
        let narrowest = def.params.geometry.track_front.min(def.params.geometry.track_rear);
        let inside = 0.5 * (narrowest - onto);
        assert!(-closest > inside, "the most-inside tire {:.2} m inside the edge, at least {inside:.2} m wanted", -closest);
    }

    #[test]
    fn gravel_trap_stops_a_car_that_can_still_drive_out() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let text = r#"
            name = "gravel test"
            width = 12.0
            terrain = false
            points = [[0, 0, 0], [250, 0, 0], [500, 0, 0], [600, 150, 0], [500, 300, 0], [0, 300, 0], [-100, 150, 0]]
            [[runoff]]
            surface = "gravel"
            side = "right"
            from = 50.0
            to = 450.0
            depth = 25.0
            [[runoff]]
            surface = "asphalt"
            side = "left"
            from = 50.0
            to = 450.0
            depth = 15.0
        "#;
        let track = Arc::new(Track::from_toml_str(text).expect("track"));
        let plain = Arc::new(Track::from_toml_str(text.split("[[runoff]]").next().unwrap()).expect("track"));
        let run = |track: &Arc<Track>, offset: f64, v0: f64, controls: apex_vehicle::Controls, seconds: f64| {
            let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car");
            let mut car = Car::new(def);
            car.set_surface(track.clone());
            let st = track.stations()[track.station_index(150.0)];
            let p = st.centre + st.left * offset;
            car.place(p.x, p.y, st.tangent.y.patan2(st.tangent.x));
            let settle = apex_vehicle::Controls { clutch: Some(1.0), ..Default::default() };
            for _ in 0..500 {
                car.step(&settle, 1e-3);
            }
            car.set_speed(v0);
            let material = track.material_at(car.state.position);
            for _ in 0..(seconds * 1e3) as usize {
                car.step(&controls, 1e-3);
            }
            (car.body_velocity().x, material)
        };
        let coast = apex_vehicle::Controls { clutch: Some(1.0), ..Default::default() };
        let decel = |track: &Arc<Track>, offset: f64| {
            let (v, m) = run(track, offset, 25.0, coast, 1.0);
            (25.0 - v, m)
        };
        let (gravel, m_gravel) = decel(&track, -16.0);
        let (paved, m_paved) = decel(&track, 14.0);
        let (track_decel, _) = decel(&track, 0.0);
        let (grass, m_grass) = decel(&plain, -8.0);
        assert_eq!(m_grass, apex_track::Material::Grass);
        println!("rolling from 25 m/s, speed lost in 1 s: gravel {gravel:.2}, grass {grass:.2}, paved run-off {paved:.2}, track {track_decel:.2} m/s");
        assert_eq!((m_gravel, m_paved), (apex_track::Material::Gravel, apex_track::Material::RunoffAsphalt));
        assert!(gravel > 2.5 && gravel > 3.0 * grass, "gravel {gravel:.2} vs grass {grass:.2}");
        assert!((paved - track_decel).abs() < 0.1, "paved run-off {paved:.2} vs track {track_decel:.2}");
        let full = apex_vehicle::Controls { throttle: 1.0, ..Default::default() };
        let (v, _) = run(&track, -16.0, 0.0, full, 4.0);
        println!("from a standstill in the gravel, 4 s of full throttle in first: {v:.2} m/s");
        assert!(v > 1.0, "stuck: {v:.2} m/s");
    }

    #[test]
    fn invalid_lap_line_says_why() {
        let lap = Lap {
            time: 71.5,
            sectors: [25.0, 24.0, 22.5],
            invalid: Some(apex_track::Invalidation { reason: apex_track::InvalidReason::TrackLimits, s: 412.3 }),
            excursions: 2,
        };
        assert_eq!(validity_text(&lap), "INVALID (track limits at s = 412 m, 2 excursions)");
        assert_eq!(sectors_text(&lap.sectors), "25.000 / 24.000 / 22.500");
    }

    #[test]
    fn painted_lines_change_the_robot_lap_only_at_the_lines() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let painted = Track::load(&data, "tracks/zandvoort.toml").expect("track");
        let mut unpainted = Track::load(&data, "tracks/zandvoort.toml").expect("track");
        unpainted.set_conditions(apex_track::SurfaceConditions { line_grip: 1.0, ..painted.conditions() });
        let run = |track: Track| {
            let track = Arc::new(track);
            let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car");
            let mut car = Car::new(def);
            car.set_surface(track.clone());
            let (x, y, yaw) = track.start_position();
            car.place(x, y, yaw);
            let mut pilot = Autopilot::new();
            let mut timer = LapTimer::new();
            let mut out = CarOutput::default();
            let (dt, mut t) = (1e-3, 0.0);
            let (mut path, mut on_line) = (Vec::new(), Vec::new());
            while timer.laps.len() < 2 && t < 400.0 {
                let c = pilot.controls(&track, &mut car, &out, dt);
                out = car.step(&c, dt);
                t += dt;
                timer.update(&track, car.state.position, Some(&wheel_contacts(&car, &out)), t);
                path.push((car.state.position, out.steering_torque));
                on_line.push(out.corners.iter().any(|c| track.material_at(c.contact) == apex_track::Material::Line));
            }
            (timer.laps.iter().map(|l| l.time).collect::<Vec<_>>(), path, on_line)
        };
        let (laps_a, path_a, line_a) = run(unpainted);
        let (laps_b, path_b, line_b) = run(painted);
        let first = line_a.iter().position(|&l| l).expect("crosses the start/finish line");
        assert_eq!(line_a[..=first], line_b[..=first]);
        assert_eq!(path_a[..first], path_b[..first], "identical before the first line");
        let steps_on_lines = line_b.iter().filter(|&&l| l).count();
        let torque = |p: &[(apex_core::math::Vec3, f64)]| p.iter().map(|x| x.1.abs()).sum::<f64>() / p.len() as f64;
        println!(
            "first tire on paint at step {first}; {steps_on_lines} steps with a tire on paint; laps {laps_a:?} unpainted vs {laps_b:?} painted; mean |torque| {:.4} vs {:.4} N m",
            torque(&path_a),
            torque(&path_b)
        );
        assert_eq!(laps_a.len(), 2);
        for (a, b) in laps_a.iter().zip(&laps_b) {
            assert!((a - b).abs() < 3e-3, "lap {a} vs {b}");
        }
        assert!(steps_on_lines < 400, "{steps_on_lines} steps on paint");
    }
}
