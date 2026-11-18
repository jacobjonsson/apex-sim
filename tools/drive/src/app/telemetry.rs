//! Telemetry channels and rows, the UDP stream, FFB stats and the latency
//! summary.

use apex_core::latency::{self, Measured};
use apex_core::telemetry::stream::{Lane, Streamer};
use apex_core::telemetry::Channel;
use apex_platform::ffb::{self, FfbConfig, FfbLatency, FfbStats};
use apex_track::Track;
use apex_vehicle::car::{FL, FR, RL, RR};
use apex_tire::thermal::ZERO_CELSIUS;
use apex_vehicle::{AeroOutput, Car, CarOutput, Controls, GRAVITY};
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::Path;
use std::time::Duration;
use super::AnyResult;
use super::shared::PHYSICS_HZ;

/// Live telemetry stream: rows queued for the sender thread. Enough for
/// half a second of 1 kHz rows before a stalled sender drops any.
const STREAM_QUEUE_ROWS: usize = 512;
/// The stream lane carrying the FFB thread's output (lane 0: physics).
pub(crate) const FFB_LANE: usize = 1;

pub(crate) fn telemetry_channels() -> Vec<Channel> {
    let mut ch = vec![
        Channel::new("time", "s"),
        Channel::new("speed", "km/h"),
        Channel::new("steering_wheel", "deg"),
        Channel::new("throttle", "-"),
        Channel::new("brake", "-"),
        Channel::new("lat_accel", "g"),
        Channel::new("long_accel", "g"),
        Channel::new("yaw_rate", "deg/s"),
        Channel::new("steering_torque", "N m"),
        Channel::new("ffb_output", "-"),
    ];
    for c in ["fl", "fr", "rl", "rr"] {
        ch.push(Channel::new(format!("fz_{c}"), "N"));
    }
    for c in ["fl", "fr", "rl", "rr"] {
        ch.push(Channel::new(format!("slip_angle_{c}"), "deg"));
    }
    // Every wheel's: front- and all-wheel-drive cars spin the fronts.
    for c in ["fl", "fr", "rl", "rr"] {
        ch.push(Channel::new(format!("slip_ratio_{c}"), "-"));
    }
    ch.push(Channel::new("rpm", "rpm"));
    ch.push(Channel::new("gear", "-"));
    ch.push(Channel::new("track_distance", "m"));
    ch.push(Channel::new("track_offset", "m"));
    ch.push(Channel::new("clutch", "-"));
    ch.push(Channel::new("shaft_torque", "N m"));
    for c in ["fl", "fr", "rl", "rr"] {
        ch.push(Channel::new(format!("tire_surface_{c}"), "degC"));
    }
    for c in ["fl", "fr", "rl", "rr"] {
        ch.push(Channel::new(format!("tire_pressure_{c}"), "kPa"));
    }
    // Fuel aboard and its flow (APE-189; 0 when none is carried).
    ch.push(Channel::new("fuel", "kg"));
    ch.push(Channel::new("fuel_flow", "g/s"));
    // Brakes (APE-188): disc temperature (0 for a car with
    // constant-friction brakes) and the pads' friction relative to
    // their window's (1 in it).
    for c in ["fl", "fr", "rl", "rr"] {
        ch.push(Channel::new(format!("brake_disc_{c}"), "degC"));
    }
    for c in ["fl", "fr", "rl", "rr"] {
        ch.push(Channel::new(format!("brake_friction_{c}"), "-"));
    }
    // Driveline (APE-75): gearbox input shaft; the last dog engagement's
    // impulse and impact energy, held until the next (an engagement is
    // one step, the log takes every tenth), and how many have bounced
    // out; the crank angle over the four-stroke cycle.
    ch.push(Channel::new("input_rpm", "rpm"));
    ch.push(Channel::new("dog_impulse", "N m s"));
    ch.push(Channel::new("dog_energy", "J"));
    ch.push(Channel::new("dog_bounces", "-"));
    ch.push(Channel::new("crank_angle", "deg"));
    // Aero (APE-212): ride heights, yaw and roll the map was looked up
    // with, the coefficients in use, balance, downforce per axle and
    // drag. Appended, so older logs keep their column positions.
    ch.extend(AeroOutput::telemetry_channels());
    // Brakes (APE-222): each caliper's temperature (with its fluid),
    // the friction material left on its pads (0 without pad wear) and
    // the pedal's travel in each axle's master cylinder (long as the
    // fluid boils).
    for c in ["fl", "fr", "rl", "rr"] {
        ch.push(Channel::new(format!("brake_caliper_{c}"), "degC"));
    }
    for c in ["fl", "fr", "rl", "rr"] {
        ch.push(Channel::new(format!("brake_pad_{c}"), "mm"));
    }
    ch.push(Channel::new("brake_pedal_travel_front", "-"));
    ch.push(Channel::new("brake_pedal_travel_rear", "-"));
    // Driveline (APE-230), appended: how many times a barrel shift's
    // dogs have ratcheted, the H-pattern lever knocked out of its slot
    // (1) and the running engine's firing pulses about its mean (0 with
    // them off).
    ch.push(Channel::new("dog_ratchets", "-"));
    ch.push(Channel::new("knocked_out", "-"));
    ch.push(Channel::new("firing_torque", "N m"));
    // Fuel in its tank (APE-220; 0 without a tank box or fuel): how far
    // the slosh has moved its centre of mass forward and left, the
    // fuel over the pickup, the collector, and 1 while starved.
    ch.push(Channel::new("fuel_slosh_x", "mm"));
    ch.push(Channel::new("fuel_slosh_y", "mm"));
    ch.push(Channel::new("fuel_pickup", "mm"));
    ch.push(Channel::new("fuel_collector", "l"));
    ch.push(Channel::new("fuel_starved", "-"));
    // Plank (APE-236), appended: the skids' friction power (what
    // scrapes and sparks) and the deepest any skid has worn.
    ch.push(Channel::new("plank_power", "kW"));
    ch.push(Channel::new("plank_wear", "um"));
    // The brake fluid's vapour in each caliper (APE-238; 0 without the
    // fluid modelled).
    for c in ["fl", "fr", "rl", "rr"] {
        ch.push(Channel::new(format!("brake_vapour_{c}"), "cm3"));
    }
    // The driver aids (APE-264; all 0 for a car without them): each
    // wheel's pressure through the hydraulic unit as a share of full
    // pedal, the ABS acting on any wheel, the torque traction control
    // lets the engine give, ESC braking a wheel.
    for c in ["fl", "fr", "rl", "rr"] {
        ch.push(Channel::new(format!("brake_pressure_{c}"), "-"));
    }
    ch.push(Channel::new("abs_active", "-"));
    ch.push(Channel::new("tc_torque_cap", "-"));
    ch.push(Channel::new("esc_active", "-"));
    // The steering (APE-275), appended: the rack's torque at the rim
    // (tires and contacts) and the power steering's share of it;
    // `steering_torque` is the driver's, the rest. 0 assist without
    // `[steering.assist]`.
    ch.push(Channel::new("rack_torque", "N m"));
    ch.push(Channel::new("assist_torque", "N m"));
    ch
}

/// One telemetry row (the channels of `telemetry_channels`) into `row`,
/// reusing its storage: no allocation on the physics thread once warm.
#[allow(clippy::too_many_arguments)]
pub(crate) fn telemetry_row(
    row: &mut Vec<f64>,
    time: f64,
    car: &Car,
    out: &CarOutput,
    controls: &Controls,
    ffb_out: f64,
    track: Option<&Track>,
    hint: &mut Option<usize>,
) {
    let v = car.body_velocity();
    row.clear();
    row.extend([
        time,
        v.x * 3.6,
        controls.steering_wheel_angle.to_degrees(),
        controls.throttle,
        controls.brake,
        out.acceleration.y / GRAVITY,
        out.acceleration.x / GRAVITY,
        car.state.angular_velocity.z.to_degrees(),
        out.steering_torque,
        ffb_out,
    ]);
    row.extend([FL, FR, RL, RR].map(|i| out.corners[i].fz));
    row.extend([FL, FR, RL, RR].map(|i| out.corners[i].wheel.slip_angle.to_degrees()));
    row.extend([FL, FR, RL, RR].map(|i| out.corners[i].wheel.slip_ratio));
    row.extend([out.drivetrain.rpm, out.drivetrain.gear as f64]);
    let (s, offset) = match track {
        Some(track) => {
            let loc = track.locate(car.state.position, *hint);
            *hint = Some(loc.index);
            (loc.s, loc.offset)
        }
        None => (0.0, 0.0),
    };
    row.extend([s, offset]);
    row.extend([controls.clutch.unwrap_or(0.0), out.drivetrain.shaft_torque]);
    row.extend([FL, FR, RL, RR].map(|i| car.wheel(i).thermal().surface - ZERO_CELSIUS));
    row.extend([FL, FR, RL, RR].map(|i| car.wheel(i).pressure() / 1e3));
    row.extend([car.fuel().unwrap_or(0.0), out.fuel_flow * 1e3]);
    let brakes = car.brake_temperatures();
    row.extend([FL, FR, RL, RR].map(|i| brakes.map_or(0.0, |b| b[i].disc - ZERO_CELSIUS)));
    row.extend([FL, FR, RL, RR].map(|i| out.corners[i].brake.friction));
    let d = car.drivetrain();
    let (impulse, energy) = d.last_dog();
    row.extend([out.drivetrain.input_rpm, impulse, energy, f64::from(d.dog_bounces()), d.crank_angle().to_degrees()]);
    row.extend(out.aero.telemetry_row());
    row.extend([FL, FR, RL, RR].map(|i| brakes.map_or(0.0, |b| b[i].caliper - ZERO_CELSIUS)));
    row.extend([FL, FR, RL, RR].map(|i| out.corners[i].brake.pad_left.unwrap_or(0.0) * 1e3));
    row.extend([out.corners[FL].brake.pedal_travel, out.corners[RL].brake.pedal_travel]);
    row.extend([f64::from(d.dog_ratchets()), f64::from(u8::from(d.knocked_out())), out.drivetrain.firing_torque]);
    let t = &out.fuel_tank;
    row.extend([t.slosh[0] * 1e3, t.slosh[1] * 1e3, t.pickup_depth * 1e3, t.collector, f64::from(u8::from(t.starved))]);
    row.extend([out.aero.plank_power / 1e3, out.aero.plank_wear * 1e6]);
    row.extend([FL, FR, RL, RR].map(|i| brakes.map_or(0.0, |b| b[i].vapour * 1e6)));
    let a = &out.aids;
    row.extend(a.pressure);
    row.extend([f64::from(u8::from(a.abs_active())), a.torque_cap, f64::from(u8::from(a.esc_active))]);
    row.extend([out.rack_torque, out.assist_torque]);
}

/// The live telemetry stream, if wanted. Failing to start it is not
/// fatal: driving matters more than plotting. With `ffb_lane`, lane
/// [`FFB_LANE`] is for the FFB thread's output tap (take its producer
/// for [`FfbConfig::output_tap`]).
pub(crate) fn start_stream(port: Option<u16>, ffb_lane: bool) -> Option<Streamer> {
    let port = port?;
    let mut lanes = vec![Lane { channels: telemetry_channels(), rate_hz: f64::from(PHYSICS_HZ), capacity: STREAM_QUEUE_ROWS }];
    if ffb_lane {
        lanes.push(Lane { channels: ffb::tap_channels(), rate_hz: f64::from(FfbConfig::default().rate_hz), capacity: STREAM_QUEUE_ROWS });
    }
    match Streamer::start_lanes(lanes, ("127.0.0.1", port)) {
        Ok(s) => {
            let ffb = if ffb_lane { format!(" + FFB output ({} channels per tick)", ffb::TAP_WIDTH) } else { String::new() };
            println!("telemetry: streaming {} channels at {PHYSICS_HZ} Hz{ffb} to 127.0.0.1:{port} (telemetry-plot)", s.width());
            Some(s)
        }
        Err(e) => {
            eprintln!("warning: no live telemetry: {e}");
            None
        }
    }
}

pub(crate) fn print_stream_stats(streamer: Option<&Streamer>) {
    if let Some(s) = streamer {
        let st = s.stats();
        println!("telemetry stream: {} rows, {} dropped (queue full)", st.rows, st.dropped);
        if let Some(st) = s.lane_stats(FFB_LANE) {
            println!("telemetry stream, FFB output: {} rows, {} dropped (queue full)", st.rows, st.dropped);
        }
    }
}

pub(crate) fn print_ffb_stats(stats: &FfbStats) {
    println!(
        "ffb: {} ticks, {} writes, max write {:.2} ms, {} late, {} stale, {} errors",
        stats.ticks,
        stats.writes,
        stats.write_time_max.as_secs_f64() * 1e3,
        stats.late_ticks,
        stats.stale_ticks,
        stats.errors
    );
}

/// The FFB chain's latency, for the summary file.
pub(crate) fn ffb_measured(l: &FfbLatency) -> Vec<Measured> {
    vec![Measured::targeted(latency::INPUT_TO_FORCE, l.input_to_write), Measured::targeted(latency::SET_TO_FORCE, l.set_to_write)]
}

/// Write a session's latency summary (`apex_core::latency::write_summary_csv`).
pub(crate) fn write_latency_summary(path: &Path, rows: &[Measured]) -> AnyResult<()> {
    if let Some(dir) = path.parent() {
        fs::create_dir_all(dir)?;
    }
    let mut w = BufWriter::new(File::create(path)?);
    latency::write_summary_csv(&mut w, rows)?;
    w.flush()?;
    println!("latency summary: {}", path.display());
    Ok(())
}

/// Time the physics thread spends per loop iteration on car steps (and
/// telemetry rows): what streaming must not visibly add to.
#[derive(Debug, Default)]
pub(crate) struct PhysicsStepTime {
    samples_us: Vec<f64>,
}

impl PhysicsStepTime {
    pub(crate) fn add(&mut self, d: Duration) {
        if self.samples_us.len() < 1_000_000 {
            self.samples_us.push(d.as_secs_f64() * 1e6);
        }
    }

    /// The busy time's p50, p99 and max [us] and the loops counted; None
    /// before the first.
    pub(crate) fn percentiles(&mut self) -> Option<super::summary::BusyTime> {
        let v = &mut self.samples_us;
        if v.is_empty() {
            return None;
        }
        v.sort_by(f64::total_cmp);
        let q = |p: f64| v[((v.len() - 1) as f64 * p).round() as usize];
        Some(super::summary::BusyTime { loops: v.len() as u64, p50: q(0.5), p99: q(0.99), max: q(1.0) })
    }

    pub(crate) fn print(&mut self, streaming: bool) {
        if let Some(b) = self.percentiles() {
            println!(
                "physics busy per loop ({}): p50 {:.1} us, p99 {:.1} us, max {:.0} us over {} loops",
                if streaming { "streaming" } else { "not streaming" },
                b.p50,
                b.p99,
                b.max,
                b.loops
            );
        }
    }
}

/// The FFB chain's latency against its targets.
pub(crate) fn print_ffb_latency(l: &FfbLatency) {
    println!("  {}", latency::INPUT_TO_FORCE.report(&l.input_to_write));
    println!("  {}", latency::SET_TO_FORCE.report(&l.set_to_write));
}
