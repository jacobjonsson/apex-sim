//! What the physics thread hands the render thread (`Shared`, and the
//! latest-value buffers of [`handoffs`]), the lockstep for repeatable
//! frames, and the HUD from the physics state.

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
/// State shared between the physics and render threads: flags and
/// counters. The physics state itself goes through [`handoffs`].
#[derive(Debug, Default)]
pub(crate) struct Shared {
    pub(crate) stop: AtomicBool,
    pub(crate) reset: AtomicBool,
    /// Keyboard shift requests, counted on the render thread.
    pub(crate) shift_up: AtomicU32,
    pub(crate) shift_down: AtomicU32,
    /// Starter key pressed (S), taken by the physics thread.
    pub(crate) start: AtomicBool,
    /// Set by the render loop as it starts drawing. The preview's physics
    /// waits for it, so the robot's run and the screenshots share one
    /// clock (APE-139).
    pub(crate) rendering: AtomicBool,
    /// `preview --repeatable`: the physics steps the render loop has
    /// asked for and those done; `lockstep_moved` wakes either side.
    lockstep: Mutex<Lockstep>,
    lockstep_moved: Condvar,
    /// Paused (P, APE-42): no physics steps; and a restart asked for
    /// (F5).
    pub(crate) paused: AtomicBool,
    pub(crate) restart: AtomicBool,
}

/// The physics thread's ends of its latest-value buffers (APE-395): it
/// publishes its snapshot and sound frame and never waits on a reader.
#[derive(Debug)]
pub(crate) struct PhysicsOut {
    pub(crate) snapshot: LatestWriter<Snapshot>,
    pub(crate) sound: LatestWriter<AudioFrame>,
}

/// The render thread's ends: it reads the snapshot each frame and moves
/// the sound frames' reader to the audio thread.
#[derive(Debug)]
pub(crate) struct RenderIn {
    pub(crate) snapshot: LatestReader<Snapshot>,
    pub(crate) sound: LatestReader<AudioFrame>,
}

/// The latest-value buffers from the physics thread to the render and
/// audio threads, each holding its default until the first publish.
pub(crate) fn handoffs() -> (PhysicsOut, RenderIn) {
    let (snapshot_out, snapshot_in) = latest(&Snapshot::default());
    let (sound_out, sound_in) = latest(&AudioFrame::default());
    (PhysicsOut { snapshot: snapshot_out, sound: sound_out }, RenderIn { snapshot: snapshot_in, sound: sound_in })
}

/// `drive preview --repeatable` (APE-148): instead of keeping up with
/// the clock, the preview's physics steps to where the render loop asks
/// for each frame, [`REPEATABLE_FRAME_STEPS`] at a time, so frame k
/// always shows the car at k of them, and every shot is taken at the
/// same simulated time whatever the frame rate.
#[derive(Debug, Default)]
struct Lockstep {
    /// Physics steps the next frame is to show.
    wanted: u64,
    /// Physics steps done, their state in the snapshot.
    done: u64,
}

/// `--repeatable`: physics steps per frame (1 ms each): 250 frames a
/// simulated second, near the rig's 240 Hz, so the spray, the spokes'
/// blur and the exposure's adapting look as in a normal run.
pub(crate) const REPEATABLE_FRAME_STEPS: u64 = 4;
/// `--repeatable`: frames per simulated second (250).
pub(crate) const REPEATABLE_FPS: u32 = PHYSICS_HZ / REPEATABLE_FRAME_STEPS as u32;

/// The physics steps frame `frame` shows in lockstep at `fps` frames
/// per simulated second: `frame` * [`REPEATABLE_FRAME_STEPS`] at
/// [`REPEATABLE_FPS`]; at a video's 60 the nearest step to each
/// 1/60 s (16 or 17 steps a frame, APE-352).
pub(crate) fn lockstep_steps(frame: u64, fps: u32) -> u64 {
    let fps = u64::from(fps.max(1));
    (frame * u64::from(PHYSICS_HZ) + fps / 2) / fps
}

/// `--repeatable`: the physics steps in a run of `seconds`.
pub(crate) fn repeatable_steps(seconds: f64) -> u64 {
    (seconds * f64::from(PHYSICS_HZ)).round().max(0.0) as u64
}

impl Shared {
    /// The preview's physics under `--repeatable`: wait until the render
    /// loop wants more than `steps` steps done and say how many; None
    /// once the run is stopped.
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

    /// Physics under `--repeatable`: `steps` are done and published.
    pub(crate) fn steps_done(&self, steps: u64) {
        if let Ok(mut l) = self.lockstep.lock() {
            l.done = steps;
        }
        self.lockstep_moved.notify_all();
    }

    /// The render loop under `--repeatable`: ask for `wanted` steps
    /// done.
    pub(crate) fn want_steps(&self, wanted: u64) {
        if let Ok(mut l) = self.lockstep.lock() {
            l.wanted = wanted;
        }
        self.lockstep_moved.notify_all();
    }

    /// The render loop under `--repeatable`: wait until the steps asked
    /// for are done (or `gone` says physics has stopped).
    pub(crate) fn wait_for_steps(&self, gone: impl Fn() -> bool) -> AnyResult<()> {
        let mut l = self.lockstep.lock().map_err(|_| "lockstep lock poisoned")?;
        while l.done < l.wanted && !gone() {
            l = self.lockstep_moved.wait_timeout(l, Duration::from_millis(20)).map_err(|_| "lockstep lock poisoned")?.0;
        }
        Ok(())
    }
}

/// Simulated force writes block this long (Alpha EVO, measured).
pub(crate) const SIMULATED_WRITE_TIME: Duration = Duration::from_millis(1);
/// Physics loop pacing: sleep this long after each pass.
pub(crate) const PHYSICS_LOOP_SLEEP: Duration = Duration::from_micros(500);
/// Device units per N m in the preview without a config (gain 1 on a
/// 10 N m base).
pub(crate) const PREVIEW_FFB_SCALE: f64 = 0.1;

/// The car's steering lock at the steering wheel [deg].
pub(crate) fn steering_lock_deg(def: &CarDefinition) -> f64 {
    def.params.steering.lock().to_degrees()
}

/// HUD contents from the physics thread's state.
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
        rpm: out.drivetrain.mean_rpm, // as the ECU counts it (APE-245)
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
        brakes: brake_hud(car, out),
        aids: car.aids().map(|(fitted, on)| hud::AidsHud { fitted, on, acting: DriverAids { abs: out.aids.abs_active(), tc: out.aids.tc_active, esc: out.aids.esc_active } }),
    }
}

/// The brakes for the HUD (APE-238): each axle's hotter caliper,
/// vapour and thinner pad, the longer pedal travel. None for
/// constant-friction brakes.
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
