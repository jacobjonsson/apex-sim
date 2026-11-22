use apex_core::math::Vec3;
use apex_track::{Material, SurfaceConditions, Track, wet_blend};
use apex_vehicle::{Car, CarDefinition, Controls};
use std::path::Path;
use std::sync::Arc;

fn straight_track(width: f64, surface: &str) -> Track {
    Track::from_toml_str(&format!(
        r#"
        name = "braking straight"
        width = {width}
        roughness = 0.0
        terrain = false
        points = [[0, 0, 0], [100, 0, 0], [200, 0, 0], [300, 0, 0], [400, 0, 0], [460, 60, 0], [400, 120, 0], [200, 120, 0], [0, 120, 0], [-60, 60, 0]]
        {surface}
        "#
    ))
    .expect("track")
}

#[derive(Debug, Clone, Copy)]
struct Stop {
    distance: f64,
    on_lines: usize,
    steps: usize,
}

const V0: f64 = 25.0;

fn stop_at(track: &Arc<Track>, pedal: f64) -> Stop {
    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
    let mut car = Car::new(CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car"));
    car.set_surface(track.clone());
    car.place(100.0, 0.0, 0.0);
    let coast = Controls { clutch: Some(1.0), ..Default::default() };
    for _ in 0..500 {
        car.step(&coast, 1e-3);
    }
    car.set_speed(V0);
    let start = car.state.position;
    let brake = Controls { brake: pedal, clutch: Some(1.0), ..Default::default() };
    let (mut on_lines, mut steps) = (0, 0);
    while car.body_velocity().x > 0.5 {
        let out = car.step(&brake, 1e-3);
        steps += 1;
        if out.corners.iter().all(|c| track.material_at(c.contact) == Material::Line) {
            on_lines += 1;
        }
        assert!(steps < 10_000, "never stopped");
    }
    let d = car.state.position - start;
    Stop { distance: Vec3::new(d.x, d.y, 0.0).length(), on_lines, steps }
}

fn stop_on(track: Track) -> Stop {
    let track = Arc::new(track);
    let best = |pedals: Vec<f64>| {
        let stops: Vec<Stop> = std::thread::scope(|s| {
            let track = &track;
            let runs: Vec<_> = pedals.iter().map(|&p| s.spawn(move || stop_at(track, p))).collect();
            runs.into_iter().map(|r| r.join().unwrap_or_else(|e| std::panic::resume_unwind(e))).collect()
        });
        pedals.into_iter().zip(stops).min_by(|a, b| a.1.distance.total_cmp(&b.1.distance)).unwrap()
    };
    let (coarse, _) = best((8..=20).map(|k| 0.05 * f64::from(k)).collect());
    best((-4..=4).map(|k| (coarse + 0.01 * f64::from(k)).min(1.0)).collect()).1
}

#[test]
fn braking_on_painted_lines_is_longer_than_on_asphalt() {
    let lines = stop_on(straight_track(1.7, ""));
    let unpainted = stop_on(straight_track(1.7, "[surface]\nline_grip = 1.0"));
    let asphalt = stop_on(straight_track(10.0, ""));
    let asphalt_low_lines = stop_on(straight_track(10.0, "[surface]\nline_grip = 0.5"));
    println!(
        "25 m/s to rest: on the lines (0.90) {:.2} m, unpainted lines (1.00) {:.2} m, asphalt {:.2} m",
        lines.distance, unpainted.distance, asphalt.distance
    );
    assert_eq!(lines.on_lines, lines.steps, "all four tires on the lines the whole stop");
    assert_eq!(asphalt.on_lines, 0);
    assert!((unpainted.distance - asphalt.distance).abs() < 0.01, "{unpainted:?} vs {asphalt:?}");
    assert_eq!(asphalt.distance, asphalt_low_lines.distance, "lines elsewhere do not matter");
    let ratio = lines.distance / asphalt.distance;
    assert!((1.08..1.18).contains(&ratio), "line / asphalt stopping distance {ratio:.3}");
}

#[test]
fn braking_wet_is_longer_than_dry() {
    let dry = stop_on(straight_track(10.0, ""));
    let damp = stop_on(straight_track(10.0, "[surface]\nwetness = 0.5"));
    let wet = stop_on(straight_track(10.0, "[surface]\nwetness = 1.0"));
    let mut set = straight_track(10.0, "");
    set.set_wetness(1.0);
    let wet_set = stop_on(set);
    println!("25 m/s to rest: dry {:.2} m, damp {:.2} m, wet {:.2} m", dry.distance, damp.distance, wet.distance);
    assert_eq!(wet.distance, wet_set.distance, "set_wetness = the track file's");
    let (r_damp, r_wet) = (damp.distance / dry.distance, wet.distance / dry.distance);
    assert!((1.25..1.45).contains(&r_damp), "damp / dry {r_damp:.3}");
    assert!((1.40..1.60).contains(&r_wet), "wet / dry {r_wet:.3}");
    let wet_lines = stop_on(straight_track(1.7, "[surface]\nwetness = 1.0"));
    println!("wet lines {:.2} m", wet_lines.distance);
    let r = wet_lines.distance / wet.distance;
    assert!((1.25..1.45).contains(&r), "wet line / wet asphalt {r:.3}");
    assert!((wet_blend(0.5) - 0.75).abs() < 1e-12);
    let c = SurfaceConditions::default();
    assert_eq!((c.line_grip, c.wetness), (0.9, 0.0));
}
