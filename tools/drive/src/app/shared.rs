use crate::hud::{self, FfbMeter, HudData};
use crate::laps;
use crate::scene::Snapshot;
use apex_audio::AudioFrame;
use apex_core::latest::{LatestReader, LatestWriter, latest};
use apex_track::LapTimer;
use apex_tire::thermal::ZERO_CELSIUS;
use apex_vehicle::car::{FL, RL};
use apex_vehicle::{Car, CarDefinition, CarOutput, Controls, DriverAids};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Condvar, Mutex};
use std::time::Duration;
use super::AnyResult;

pub(crate) const PHYSICS_HZ: u32 = 1000;
#[derive(Debug, Default)]
pub(crate) struct Shared {
    pub(crate) stop: AtomicBool,
    pub(crate) reset: AtomicBool,
    pub(crate) shift_up: AtomicU32,
    pub(crate) shift_down: AtomicU32,
    pub(crate) start: AtomicBool,
    pub(crate) rendering: AtomicBool,
    lockstep: Mutex<Lockstep>,
    lockstep_moved: Condvar,
    pub(crate) paused: AtomicBool,
    pub(crate) restart: AtomicBool,
}

#[derive(Debug)]
pub(crate) struct PhysicsOut {
    pub(crate) snapshot: LatestWriter<Snapshot>,
    pub(crate) sound: LatestWriter<AudioFrame>,
}

#[derive(Debug)]
pub(crate) struct RenderIn {
    pub(crate) snapshot: LatestReader<Snapshot>,
    pub(crate) sound: LatestReader<AudioFrame>,
}

pub(crate) fn handoffs() -> (PhysicsOut, RenderIn) {
    let (snapshot_out, snapshot_in) = latest(&Snapshot::default());
    let (sound_out, sound_in) = latest(&AudioFrame::default());
    (PhysicsOut { snapshot: snapshot_out, sound: sound_out }, RenderIn { snapshot: snapshot_in, sound: sound_in })
}

#[derive(Debug, Default)]
struct Lockstep {
    wanted: u64,
    done: u64,
}

pub(crate) const REPEATABLE_FRAME_STEPS: u64 = 4;
pub(crate) const REPEATABLE_FPS: u32 = PHYSICS_HZ / REPEATABLE_FRAME_STEPS as u32;

pub(crate) fn lockstep_steps(frame: u64, fps: u32) -> u64 {
    let fps = u64::from(fps.max(1));
    (frame * u64::from(PHYSICS_HZ) + fps / 2) / fps
}

pub(crate) fn repeatable_steps(seconds: f64) -> u64 {
    (seconds * f64::from(PHYSICS_HZ)).round().max(0.0) as u64
}

impl Shared {
    pub(crate) fn wanted_steps(&self, steps: u64) -> Option<u64> {
        let mut l = self.lockstep.lock().ok()?;
        loop {
            if self.stop.load(Ordering::SeqCst) {
                return None;
            }
            if l.wanted > steps {
                return Some(l.wanted);
            }
            l = self.lockstep_moved.wait_timeout(l, Duration::from_millis(20)).ok()?.0;
        }
    }

    pub(crate) fn steps_done(&self, steps: u64) {
        if let Ok(mut l) = self.lockstep.lock() {
            l.done = steps;
        }
        self.lockstep_moved.notify_all();
    }

    pub(crate) fn want_steps(&self, wanted: u64) {
        if let Ok(mut l) = self.lockstep.lock() {
            l.wanted = wanted;
        }
        self.lockstep_moved.notify_all();
    }

    pub(crate) fn wait_for_steps(&self, gone: impl Fn() -> bool) -> AnyResult<()> {
        let mut l = self.lockstep.lock().map_err(|_| "lockstep lock poisoned")?;
        while l.done < l.wanted && !gone() {
            l = self.lockstep_moved.wait_timeout(l, Duration::from_millis(20)).map_err(|_| "lockstep lock poisoned")?.0;
        }
        Ok(())
    }
}

pub(crate) const SIMULATED_WRITE_TIME: Duration = Duration::from_millis(1);
pub(crate) const PHYSICS_LOOP_SLEEP: Duration = Duration::from_micros(500);
pub(crate) const PREVIEW_FFB_SCALE: f64 = 0.1;

pub(crate) fn steering_lock_deg(def: &CarDefinition) -> f64 {
    def.params.steering.lock().to_degrees()
}

pub(crate) fn hud_data(
    car: &Car,
    out: &CarOutput,
    controls: &Controls,
    steering_lock_deg: f64,
    ffb: Option<FfbMeter>,
    timer: &LapTimer,
    sim_time: f64,
) -> HudData {
    HudData {
        speed_kmh: car.body_velocity().x * 3.6,
        gear: out.drivetrain.gear,
        rpm: out.drivetrain.mean_rpm,
        rev_limit: car.model().drivetrain().engine.rev_limit_rpm,
        stalled: out.drivetrain.stalled,
        cranking: out.drivetrain.cranking,
        grinding: out.drivetrain.grinding,
        knocked_out: out.drivetrain.knocked_out,
        throttle: controls.throttle,
        brake: controls.brake,
        clutch: controls.clutch,
        steering_deg: controls.steering_wheel_angle.to_degrees(),
        steering_lock_deg,
        ffb,
        lap: laps::lap_info(timer, sim_time),
        paused: false,
        fuel_l: car.fuel().zip(car.definition().params.fuel).map(|(kg, t)| kg / t.density_kg_per_l),
        clutch_heat: car.model().drivetrain().clutch.thermal.as_ref().map(|th| {
            let t = car.clutch_temperature();
            hud::ClutchHud { temperature_c: t - ZERO_CELSIUS, fade: th.fade(t) }
        }),
        brakes: brake_hud(car, out),
        aids: car.aids().map(|(fitted, on)| hud::AidsHud { fitted, on, acting: DriverAids { abs: out.aids.abs_active(), tc: out.aids.tc_active, esc: out.aids.esc_active } }),
    }
}

fn brake_hud(car: &Car, out: &CarOutput) -> Option<hud::BrakeHud> {
    let t = car.brake_temperatures()?;
    let b = &car.definition().params.brakes;
    let axle = |i: usize| [i, i + 1];
    let new = |a: &Option<apex_vehicle::brakes::AxleBrakeParams>| a.as_ref().and_then(|a| a.pad.thickness()).map_or(0.0, |m| m * 1e3);
    Some(hud::BrakeHud {
        caliper_c: [FL, RL].map(|i| axle(i).map(|j| t[j].caliper).into_iter().fold(f64::MIN, f64::max) - ZERO_CELSIUS),
        boiling_c: b.boiling_point().map(|k| k - ZERO_CELSIUS),
        vapour_cm3: [FL, RL].map(|i| axle(i).map(|j| t[j].vapour).iter().sum::<f64>() * 1e6),
        pedal_travel: out.corners[FL].brake.pedal_travel.max(out.corners[RL].brake.pedal_travel),
        pad_mm: car.pad_thickness().map(|p| [FL, RL].map(|i| p[i].min(p[i + 1]) * 1e3)),
        pad_new_mm: [new(&b.front), new(&b.rear)],
    })
}
