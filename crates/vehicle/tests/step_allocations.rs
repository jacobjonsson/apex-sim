//! A car's step at steady state allocates nothing (APE-318): the FF1600
//! driven round a circle on flat ground, its allocations counted per
//! phase of the step after it has settled. Also with power steering, whose
//! boost curve was built afresh every step before APE-392.
//!
//! A test binary of its own, so the counting allocator is its global one;
//! the counts are the test thread's alone.

use apex_core::phase::{self, Phase, PhaseTimes};
use apex_platform::alloc_count::{self, CountingAlloc};
use apex_vehicle::steering::AssistParams;
use apex_vehicle::{Car, CarDefinition, Controls};
use std::path::Path;

#[global_allocator]
static ALLOC: CountingAlloc = CountingAlloc;

fn allocations() -> u64 {
    alloc_count::this_thread().count
}

fn ff1600() -> CarDefinition {
    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
    CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car")
}

#[test]
fn a_steady_car_step_allocates_nothing() {
    steady_step_allocates_nothing(ff1600());
}

/// The FF1600 with a road car's power steering (APE-265): the assist's
/// boost curve is read in place, not built every step.
#[test]
fn a_steady_step_with_power_steering_allocates_nothing() {
    let mut def = ff1600();
    def.params.steering.assist = Some(AssistParams {
        speeds_kmh: vec![0.0, 100.0],
        driver_torque: vec![0.0, 0.5, 1.0, 2.0, 4.0],
        assist: vec![vec![0.0, 0.0, 2.0, 12.0, 50.0], vec![0.0, 0.0, 0.5, 3.0, 15.0]],
        max_torque: 60.0,
        bandwidth_hz: 15.0,
        inertia: 0.01,
        friction: 0.2,
        damping: 0.3,
    });
    let assist = steady_step_allocates_nothing(def);
    assert!(assist > 0.1, "the assist works: {assist} N m");
}

/// Drives `def` round a circle until it settles, then counts a steady
/// window's allocations by phase (none allowed); returns the largest
/// power-steering assist in the window [N m].
fn steady_step_allocates_nothing(def: CarDefinition) -> f64 {
    assert!(alloc_count::installed());
    let mut car = Car::new(def);
    let dt = 1e-3;
    // Away, then round a circle in second gear: every corner loaded,
    // the tires slipping, the driveline turning.
    let mut c = Controls { steering_wheel_angle: 0.0, throttle: 0.0, brake: 0.0, clutch: None };
    for k in 0..3000 {
        if k == 200 {
            car.shift_up();
        }
        if k == 1500 {
            car.shift_up();
        }
        c.throttle = if k < 200 { 0.0 } else { 0.5 };
        c.steering_wheel_angle = if k < 1000 { 0.0 } else { 0.8 };
        car.step(&c, dt);
    }
    phase::record_on_this_thread(true);
    phase::count_allocations_with(Some(allocations));
    let mut times = PhaseTimes::new();
    let mut by_phase = [0u64; phase::COUNT];
    let mut assist: f64 = 0.0;
    let before = allocations();
    // A shift up and back down in the window: a gear change is a
    // steady step too.
    for k in 0..2000 {
        if k == 500 {
            car.shift_up();
        }
        if k == 1200 {
            car.shift_down();
        }
        phase::begin_step();
        assist = assist.max(car.step(&c, dt).assist_torque.abs());
        for (sum, n) in by_phase.iter_mut().zip(phase::end_step(&mut times)) {
            *sum += n;
        }
    }
    let made = allocations() - before;
    phase::record_on_this_thread(false);
    phase::count_allocations_with(None);
    assert!(car.body_velocity().x > 3.0, "the car drives: {:?}", car.body_velocity());
    let by: Vec<String> = Phase::ALL.iter().zip(by_phase).filter(|(_, n)| *n > 0).map(|(p, n)| format!("{} {n}", p.name())).collect();
    assert_eq!(made, 0, "2000 steps allocated {made} times: {}", by.join(", "));
    // The car's own phases were timed.
    for p in [Phase::Car, Phase::Surface, Phase::Tires, Phase::Drivetrain] {
        assert!(times.spread(p).mean > 0.0, "{p:?}");
    }
    assist
}
