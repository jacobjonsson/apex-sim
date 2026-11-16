//! Force-feedback output thread.
//!
//! Measured on the SIMAGIC Alpha EVO: every change of force magnitude blocks
//! the caller for ~1 ms (one USB frame). Physics must never wait on that, so
//! the wheelbase gets a dedicated thread:
//!
//! ```text
//!   physics thread(s)                    FFB thread (time-critical priority)
//!   ----------------                     ----------------------------------
//!   set_torque(t) --> [atomic target] --> read target, apply safety policy
//!   wheel_position() <-- [atomic pos] <-- poll wheel, publish position
//!                                         write force if it changed (~1 ms)
//!                                         sleep to the next 1 kHz tick
//! ```
//!
//! Only the latest value matters: there is no queue, so a slow consumer
//! never builds up latency. The DirectInput device is created *on* the FFB
//! thread and never leaves it (COM objects here are not `Send`).
//!
//! Safety policy, applied on the FFB thread so it holds even if physics
//! hangs or crashes: the physics target is clamped to -1..=1 and then
//! *scaled* by `max_output` (so 1 maps to `max_output`, not to full scale),
//! ramped in at start, and cut to zero if physics stops updating for
//! `stale_timeout`. The soft lock and column feel are added unscaled on
//! top, and the sum is clamped to +-`max_output`, so `max_output` is also
//! a hard cap on what the wheel gets.
//!
//! Latency (APE-12): every wheel poll is stamped
//! ([`ForceFeedback::wheel_position_stamped`]); physics hands the stamp of the
//! oldest input a torque depends on back with
//! [`ForceFeedback::set_torque_stamped`], and this thread records input to
//! write-returned and set to write-returned in histograms
//! ([`ForceFeedback::latency`]). [`SimulatedWheel`] runs the same thread
//! against no device, for device-free timing checks.
//!
//! Output tap (optional, [`FfbConfig::output_tap`]): once per tick, after
//! the write, the thread pushes what it computed (the final output after
//! the soft lock and column feel, and each part of it; see
//! [`tap_channels`]) into a live-telemetry lane. The push is a handful of
//! atomic stores into a fixed ring, never waits, and drops the row when the
//! ring is full; it reads the tick's values and changes none of them.

use crate::dinput::{self, Access, Device, DeviceInfo, DirectInput};
use crate::timing::{PreciseSleeper, set_current_thread_time_critical};
use apex_core::latency::{self, Histogram, NO_STAMP, Summary};
use apex_core::telemetry::Channel;
use apex_core::telemetry::stream::Producer;
use std::fmt;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

/// Consecutive device errors (~1 per ms) before the thread gives up.
const MAX_CONSECUTIVE_ERRORS: u32 = 500;

#[derive(Debug, Clone)]
pub enum DeviceSelector {
    /// First attached device that reports force feedback.
    FirstForceFeedback,
    /// First device whose product name contains this (case-insensitive).
    ProductNameContains(String),
}

#[derive(Debug)]
pub struct FfbConfig {
    pub device: DeviceSelector,
    /// Output scale and hard cap, as a fraction of the base's maximum
    /// torque. The physics target (`set_torque`, clamped to -1..=1) is
    /// multiplied by it, so raising it makes the rack force stronger and a
    /// target of 1 reaches it; the total after the soft lock and column
    /// feel is clamped to +-`max_output`. Physics therefore clips at a
    /// target of 1 whatever this is.
    pub max_output: f64,
    /// Output drops to zero if `set_torque` is not called for this long.
    pub stale_timeout: Duration,
    /// Output scales from 0 to 1 over this time after start.
    pub ramp_in: Duration,
    /// Tick rate when the force is unchanged (writes self-pace at ~1 kHz).
    pub rate_hz: u32,
    /// Virtual end stop, rendered on this thread (see [`SoftLock`]).
    pub soft_lock: Option<SoftLock>,
    /// Steering column friction and damping, rendered on this thread (see
    /// [`ColumnFeel`]).
    pub column: Option<ColumnFeel>,
    /// Live-telemetry lane of [`tap_channels`] rows, one per tick (see the
    /// module docs). None: no tap.
    pub output_tap: Option<Producer>,
}

/// Channels of the output tap's rows ([`FfbConfig::output_tap`]), in order.
/// Output values are fractions of the base's maximum torque, as written.
pub fn tap_channels() -> Vec<Channel> {
    vec![
        Channel::new("ffb_time", "s"),
        Channel::new("ffb_final", "-"),
        Channel::new("ffb_physics", "-"),
        Channel::new("ffb_soft_lock", "-"),
        Channel::new("ffb_column", "-"),
        Channel::new("ffb_wheel", "-"),
        Channel::new("ffb_wheel_speed", "1/s"),
        Channel::new("ffb_written", "-"),
        Channel::new("ffb_write_ms", "ms"),
        Channel::new("ffb_stale", "-"),
    ]
}

/// Number of [`tap_channels`].
pub const TAP_WIDTH: usize = 10;

impl Default for FfbConfig {
    fn default() -> Self {
        Self {
            device: DeviceSelector::FirstForceFeedback,
            max_output: 1.0,
            stale_timeout: Duration::from_millis(50),
            ramp_in: Duration::from_millis(500),
            rate_hz: 1000,
            soft_lock: None,
            column: None,
            output_tap: None,
        }
    }
}

/// A virtual end stop at the car's steering lock.
///
/// It is rendered on the FFB thread, from the freshest wheel position, because
/// a stiff wall is a stability problem: with loop delay `T`, a wall of
/// stiffness `K` needs damping above roughly `K * T / 2` or it bounces
/// (Colgate & Schenkel's passivity condition for sampled virtual walls).
/// Computed here, T is about one tick; computed in physics, it was several ms
/// plus a velocity filter, and the wall chattered at ~10 Hz.
///
/// Units are the wheel axis (-1..=1 of full rotation) and output fractions.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SoftLock {
    /// Axis position where the stop begins (0..1).
    pub position: f64,
    /// Output per axis unit beyond `position` (saturates at 1).
    pub stiffness: f64,
    /// Output per axis unit/s of wheel speed, applied inside the stop.
    pub damping: f64,
}

impl SoftLock {
    /// A stop at `lock` of `half_rotation` (same angle units), reaching full
    /// force `ramp` beyond it, damped well inside the passivity limit.
    pub fn new(lock: f64, half_rotation: f64, ramp: f64) -> Self {
        let position = (lock / half_rotation).clamp(0.0, 1.0);
        let stiffness = half_rotation / ramp;
        // Damping time constant 40 ms: about critically damped (zeta ~0.7)
        // for a hands-off rim on a ~12 N m base, and ~20x the passivity
        // minimum (stiffness * delay / 2 with ~4 ms effective delay).
        let damping = 0.04 * stiffness;
        Self { position, stiffness, damping }
    }

    /// Output contribution at axis `pos` moving at `vel` (axis units/s).
    pub fn force(&self, pos: f64, vel: f64) -> f64 {
        let excess = pos.abs() - self.position;
        if excess <= 0.0 {
            return 0.0;
        }
        let spring = -pos.signum() * (self.stiffness * excess).min(1.0);
        (spring - self.damping * vel).clamp(-1.0, 1.0)
    }
}

/// Steering column friction and viscous damping: the car's rack and column
/// losses, in device units.
///
/// Rendered here rather than in physics for the same reason as the soft
/// lock: they depend only on the rim's own motion, and they want the
/// freshest velocity. Friction especially: it changes sign with velocity,
/// and with physics' several ms of delay and a 10 ms velocity filter it
/// lags the rim's reversals and fights it. Both terms only dissipate, so
/// like the soft lock they stay on when physics stalls.
///
/// Units: output fractions, axis units (-1..=1) and axis units/s.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ColumnFeel {
    /// Coulomb friction (output fraction), reached well above `friction_speed`.
    pub friction: f64,
    /// Output per axis unit/s.
    pub damping: f64,
    /// Speed over which friction builds up (tanh) [axis units/s].
    pub friction_speed: f64,
}

impl ColumnFeel {
    /// Output contribution at wheel speed `vel` (axis units/s).
    pub fn force(&self, vel: f64) -> f64 {
        let friction = if self.friction_speed > 0.0 { self.friction * (vel / self.friction_speed).tanh() } else { 0.0 };
        (-(friction + self.damping * vel)).clamp(-1.0, 1.0)
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FfbStats {
    /// Loop iterations.
    pub ticks: u64,
    /// Force writes actually sent to the device (unchanged values are skipped).
    pub writes: u64,
    pub write_time_total: Duration,
    pub write_time_max: Duration,
    /// Ticks that overran by more than a full period.
    pub late_ticks: u64,
    /// Ticks where the target was stale and output was forced to zero.
    pub stale_ticks: u64,
    pub errors: u64,
}

#[derive(Debug, Clone)]
pub struct FfbError(pub String);

impl fmt::Display for FfbError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for FfbError {}

/// What the FFB thread drives: a DirectInput wheel, or a stand-in.
pub trait FfbDevice {
    /// Steering axis (-1..=1) and button mask.
    fn poll(&mut self) -> Result<(f64, u128), FfbError>;
    /// Constant force, -1..=1 of the device's maximum.
    fn set_force(&mut self, fraction: f64) -> Result<(), FfbError>;
}

impl FfbDevice for Device {
    fn poll(&mut self) -> Result<(f64, u128), FfbError> {
        let s = Device::poll(self)?;
        Ok((s.axes[0], s.button_mask()))
    }
    fn set_force(&mut self, fraction: f64) -> Result<(), FfbError> {
        Ok(Device::set_force(self, fraction)?)
    }
}

/// A steering axis value shared with a [`SimulatedWheel`] (set it from the
/// thread that "turns the wheel").
#[derive(Debug, Clone, Default)]
pub struct SimulatedAxis(Arc<AtomicF64>);

impl SimulatedAxis {
    pub fn set(&self, value: f64) {
        self.0.store(value);
    }
    pub fn get(&self) -> f64 {
        self.0.load()
    }
}

/// No device at all: a wheel whose position is a [`SimulatedAxis`] and whose
/// force writes block for `write_time`, as the Alpha EVO's do when the value
/// changes (~1 ms, one USB frame). For device-free latency checks.
#[derive(Debug)]
pub struct SimulatedWheel {
    pub axis: SimulatedAxis,
    pub write_time: Duration,
    /// Last force written.
    pub last_force: SimulatedAxis,
    sleeper: Option<PreciseSleeper>,
}

impl SimulatedWheel {
    /// Create it on the thread that uses it (the sleeper's timer stays there).
    pub fn new(axis: SimulatedAxis, write_time: Duration) -> Self {
        Self { axis, write_time, last_force: SimulatedAxis::default(), sleeper: PreciseSleeper::new().ok() }
    }
}

impl FfbDevice for SimulatedWheel {
    fn poll(&mut self) -> Result<(f64, u128), FfbError> {
        Ok((self.axis.get(), 0))
    }
    fn set_force(&mut self, fraction: f64) -> Result<(), FfbError> {
        let deadline = Instant::now() + self.write_time;
        match &self.sleeper {
            Some(s) => s.sleep_until(deadline),
            None => thread::sleep(self.write_time),
        }
        self.last_force.set(fraction);
        Ok(())
    }
}

/// Latency through the FFB thread so far.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FfbLatency {
    /// Oldest input a torque depended on (wheel poll or pedal poll) to the
    /// write carrying it returning.
    pub input_to_write: Summary,
    /// `set_torque` to the write carrying it returning.
    pub set_to_write: Summary,
}

impl From<dinput::Error> for FfbError {
    fn from(e: dinput::Error) -> Self {
        Self(format!("DirectInput: {e}"))
    }
}

#[derive(Debug, Default)]
pub(crate) struct AtomicF64(AtomicU64);

impl AtomicF64 {
    fn load(&self) -> f64 {
        f64::from_bits(self.0.load(Ordering::Acquire))
    }
    fn store(&self, v: f64) {
        self.0.store(v.to_bits(), Ordering::Release);
    }
}

const NEVER: u64 = u64::MAX;

#[derive(Debug)]
struct Shared {
    epoch: Instant,
    target: AtomicF64,
    /// ns since `epoch` of the last `set_torque`, or NEVER.
    target_time_ns: AtomicU64,
    /// Latency stamp of the oldest input behind `target`.
    target_input: AtomicU64,
    position: AtomicF64,
    /// Latency stamp of the poll that read `position`.
    position_stamp: AtomicU64,
    input_to_write: Histogram,
    set_to_write: Histogram,
    /// Bit i set = button i pressed: low and high 64 of 128 buttons.
    buttons: [AtomicU64; 2],
    stop: AtomicBool,
    ticks: AtomicU64,
    writes: AtomicU64,
    write_ns_total: AtomicU64,
    write_ns_max: AtomicU64,
    late: AtomicU64,
    stale: AtomicU64,
    errors: AtomicU64,
}

impl Shared {
    fn now_ns(&self) -> u64 {
        u64::try_from(self.epoch.elapsed().as_nanos()).unwrap_or(NEVER - 1)
    }
}

/// Handle to the running FFB thread. Dropping it stops the thread and zeroes
/// the force.
#[derive(Debug)]
pub struct ForceFeedback {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<Result<(), FfbError>>>,
    device_name: String,
}

impl ForceFeedback {
    /// Open the device and start the thread. Returns once the device is
    /// acquired and the effect is running (or failed to).
    pub fn start(config: FfbConfig) -> Result<Self, FfbError> {
        let device = config.device.clone();
        Self::start_with(config, move || setup(&device))
    }

    /// Run the FFB thread with no device: a [`SimulatedWheel`] built on the
    /// thread from `axis` and `write_time`. Nothing touches any hardware.
    pub fn start_simulated(config: FfbConfig, axis: SimulatedAxis, write_time: Duration) -> Result<Self, FfbError> {
        Self::start_with(config, move || Ok((SimulatedWheel::new(axis, write_time), "simulated wheel".to_string())))
    }

    /// Start the thread on the device `open` creates (on the thread itself:
    /// COM devices are not `Send`).
    fn start_with<D: FfbDevice>(
        config: FfbConfig,
        open: impl FnOnce() -> Result<(D, String), FfbError> + Send + 'static,
    ) -> Result<Self, FfbError> {
        if !(0.0..=1.0).contains(&config.max_output) {
            return Err(FfbError("max_output must be within 0..=1".into()));
        }
        if config.rate_hz == 0 {
            return Err(FfbError("rate_hz must be positive".into()));
        }
        let shared = Arc::new(Shared {
            epoch: Instant::now(),
            target: AtomicF64::default(),
            target_time_ns: AtomicU64::new(NEVER),
            target_input: AtomicU64::new(NO_STAMP),
            position: AtomicF64::default(),
            position_stamp: AtomicU64::new(NO_STAMP),
            input_to_write: Histogram::new(),
            set_to_write: Histogram::new(),
            buttons: [AtomicU64::new(0), AtomicU64::new(0)],
            stop: AtomicBool::new(false),
            ticks: AtomicU64::new(0),
            writes: AtomicU64::new(0),
            write_ns_total: AtomicU64::new(0),
            write_ns_max: AtomicU64::new(0),
            late: AtomicU64::new(0),
            stale: AtomicU64::new(0),
            errors: AtomicU64::new(0),
        });
        let (ready_tx, ready_rx) = mpsc::sync_channel(1);
        let thread_shared = Arc::clone(&shared);
        let thread = thread::Builder::new()
            .name("ffb".into())
            .spawn(move || run(config, thread_shared, ready_tx, open))
            .map_err(|e| FfbError(format!("spawning FFB thread: {e}")))?;

        match ready_rx.recv() {
            Ok(Ok(device_name)) => Ok(Self { shared, thread: Some(thread), device_name }),
            Ok(Err(e)) => {
                let _ = thread.join();
                Err(e)
            }
            Err(_) => Err(FfbError("FFB thread exited during startup".into())),
        }
    }

    pub fn device_name(&self) -> &str {
        &self.device_name
    }

    /// Request steering torque as a fraction of the base's maximum (-1..=1,
    /// positive pushes toward +X). Never blocks. Call it from every physics
    /// step: if calls stop, the FFB thread cuts the force.
    pub fn set_torque(&self, fraction: f64) {
        self.set_torque_stamped(fraction, NO_STAMP);
    }

    /// [`Self::set_torque`], saying when the oldest input this torque depends
    /// on was sampled (an [`apex_core::latency`] stamp, e.g. from
    /// [`Self::wheel_position_stamped`]), for the latency histograms.
    pub fn set_torque_stamped(&self, fraction: f64, input_stamp: u64) {
        self.shared.target_input.store(input_stamp, Ordering::Release);
        self.shared.target.store(fraction);
        self.shared.target_time_ns.store(self.shared.now_ns(), Ordering::Release);
    }

    /// [`Self::wheel_position`] and the [`apex_core::latency`] stamp of the
    /// poll that read it ([`NO_STAMP`] before the first poll).
    pub fn wheel_position_stamped(&self) -> (f64, u64) {
        let stamp = self.shared.position_stamp.load(Ordering::Acquire);
        (self.shared.position.load(), stamp)
    }

    /// Latency histograms so far (see [`FfbLatency`]).
    pub fn latency(&self) -> FfbLatency {
        FfbLatency { input_to_write: self.shared.input_to_write.summary(), set_to_write: self.shared.set_to_write.summary() }
    }

    /// Latest steering axis reading (-1..=1 of full lock), at most ~1 ms old.
    pub fn wheel_position(&self) -> f64 {
        self.shared.position.load()
    }

    /// Buttons on the force-feedback device (rim buttons on most bases):
    /// bit i set = button i held. At most ~1 ms old.
    pub fn wheel_buttons(&self) -> u128 {
        let [lo, hi] = &self.shared.buttons;
        u128::from(lo.load(Ordering::Acquire)) | (u128::from(hi.load(Ordering::Acquire)) << 64)
    }

    pub fn stats(&self) -> FfbStats {
        let s = &self.shared;
        let get = |a: &AtomicU64| a.load(Ordering::Relaxed);
        FfbStats {
            ticks: get(&s.ticks),
            writes: get(&s.writes),
            write_time_total: Duration::from_nanos(get(&s.write_ns_total)),
            write_time_max: Duration::from_nanos(get(&s.write_ns_max)),
            late_ticks: get(&s.late),
            stale_ticks: get(&s.stale),
            errors: get(&s.errors),
        }
    }

    /// False once the thread has exited (stopped, or failed: see [`Self::stop`]).
    pub fn is_running(&self) -> bool {
        self.thread.as_ref().is_some_and(|t| !t.is_finished())
    }

    /// Stop the thread, zero the force, and report how the thread ended.
    pub fn stop(mut self) -> Result<(), FfbError> {
        self.shutdown()
    }

    fn shutdown(&mut self) -> Result<(), FfbError> {
        self.shared.stop.store(true, Ordering::Release);
        match self.thread.take() {
            Some(t) => t.join().map_err(|_| FfbError("FFB thread panicked".into()))?,
            None => Ok(()),
        }
    }
}

impl Drop for ForceFeedback {
    fn drop(&mut self) {
        let _ = self.shutdown();
    }
}

/// The safety policy: what the wheel actually gets for a requested target,
/// before the soft lock and column feel: the target clamped to -1..=1,
/// scaled by `max_output` and the ramp-in. Returns the output and whether
/// the target was stale.
fn policy(target: f64, target_age: Option<Duration>, running_for: Duration, cfg: &FfbConfig) -> (f64, bool) {
    let stale = target_age.is_none_or(|age| age > cfg.stale_timeout);
    if stale || !target.is_finite() {
        return (0.0, stale);
    }
    (target.clamp(-1.0, 1.0) * cfg.max_output * ramp(running_for, cfg), false)
}

/// 0 -> 1 over `cfg.ramp_in` after start.
fn ramp(running_for: Duration, cfg: &FfbConfig) -> f64 {
    if cfg.ramp_in.is_zero() { 1.0 } else { (running_for.as_secs_f64() / cfg.ramp_in.as_secs_f64()).min(1.0) }
}

/// Wheel-speed low-pass time constant for soft-lock damping [s]. Short: every
/// ms of filter delay eats into the wall's stability margin.
const VELOCITY_FILTER_TAU: f64 = 0.003;

fn select(di: &DirectInput, selector: &DeviceSelector) -> Result<DeviceInfo, FfbError> {
    let devices = di.devices()?;
    let found = match selector {
        DeviceSelector::FirstForceFeedback => devices.into_iter().find(|d| {
            di.open(d, Access::Shared).is_ok_and(|dev| dev.capabilities().force_feedback)
        }),
        DeviceSelector::ProductNameContains(name) => {
            let needle = name.to_lowercase();
            devices.into_iter().find(|d| d.product_name.to_lowercase().contains(&needle))
        }
    };
    found.ok_or_else(|| FfbError(format!("no device matching {selector:?}")))
}

fn setup(device: &DeviceSelector) -> Result<(Device, String), FfbError> {
    let di = DirectInput::new()?;
    let info = select(&di, device)?;
    let mut dev = di.open(&info, Access::ExclusiveForceFeedback)?;
    dev.start_constant_force()?;
    Ok((dev, info.product_name))
}

fn run<D: FfbDevice>(
    cfg: FfbConfig,
    shared: Arc<Shared>,
    ready: mpsc::SyncSender<Result<String, FfbError>>,
    open: impl FnOnce() -> Result<(D, String), FfbError>,
) -> Result<(), FfbError> {
    let opened = open().and_then(|(dev, name)| Ok((dev, PreciseSleeper::new()?, name)));
    let (mut dev, sleeper, name) = match opened {
        Ok(v) => v,
        Err(e) => {
            let _ = ready.send(Err(e.clone()));
            return Err(e);
        }
    };
    let _ = set_current_thread_time_critical(); // best effort
    apex_core::profile::thread_name("ffb");
    let _ = ready.send(Ok(name));

    let period = Duration::from_secs_f64(1.0 / f64::from(cfg.rate_hz));
    let start = Instant::now();
    let mut deadline = start;
    let mut last_sent: Option<i32> = None;
    let mut consecutive_errors = 0u32;
    let mut last_position: Option<(Instant, f64)> = None;
    let mut velocity = 0.0; // axis units/s, low-passed
    let mut last_recorded_input = NO_STAMP;

    let result = loop {
        apex_core::profile_frame!("ffb");
        apex_core::profile_scope!("ffb tick");
        if shared.stop.load(Ordering::Acquire) {
            break Ok(());
        }
        if consecutive_errors >= MAX_CONSECUTIVE_ERRORS {
            break Err(FfbError(format!("{consecutive_errors} consecutive device errors; giving up")));
        }

        let mut ok = true;
        let mut polled = false;
        let poll = {
            apex_core::profile_scope!("ffb poll");
            dev.poll()
        };
        match poll {
            Ok((pos, mask)) => {
                polled = true;
                let now = Instant::now();
                if let Some((t, p)) = last_position {
                    let dt = (now - t).as_secs_f64();
                    if dt > 0.0 {
                        velocity += ((pos - p) / dt - velocity) * (1.0 - (-dt / VELOCITY_FILTER_TAU).exp());
                    }
                }
                last_position = Some((now, pos));
                shared.position.store(pos);
                shared.position_stamp.store(latency::stamp(now), Ordering::Release);
                shared.buttons[0].store(mask as u64, Ordering::Release);
                shared.buttons[1].store((mask >> 64) as u64, Ordering::Release);
            }
            Err(_) => ok = false,
        }

        let t_ns = shared.target_time_ns.load(Ordering::Acquire);
        let input_stamp = shared.target_input.load(Ordering::Acquire);
        let age = (t_ns != NEVER).then(|| Duration::from_nanos(shared.now_ns().saturating_sub(t_ns)));
        let (mut output, stale) = policy(shared.target.load(), age, start.elapsed(), &cfg);
        if stale {
            shared.stale.fetch_add(1, Ordering::Relaxed);
        }
        // The parts are kept only for the output tap.
        let physics_part = output;
        let (mut soft_lock_part, mut column_part) = (0.0, 0.0);
        // The end stop is local and safe on its own, so it stays active even
        // when physics is stale; the output cap still applies.
        if let (Some(lock), Some((_, pos))) = (cfg.soft_lock, last_position) {
            soft_lock_part = lock.force(pos, velocity) * ramp(start.elapsed(), &cfg);
            output += soft_lock_part;
            output = output.clamp(-cfg.max_output, cfg.max_output);
        }
        // Column losses: local and dissipative, so also on while stale. Only
        // on a fresh wheel speed: a speed frozen by a failed poll would hold
        // a constant push on the rim, which is no longer dissipative.
        if let (Some(column), true) = (cfg.column, polled) {
            column_part = column.force(velocity) * ramp(start.elapsed(), &cfg);
            output += column_part;
            output = output.clamp(-cfg.max_output, cfg.max_output);
        }

        let q = dinput::quantize_force(output);
        let mut written_ns = None;
        if last_sent != Some(q) {
            let t0 = Instant::now();
            let write = {
                apex_core::profile_scope!("ffb write");
                dev.set_force(output)
            };
            apex_core::profile_plot!("ffb output", output);
            match write {
                Ok(()) => {
                    let ns = u64::try_from(t0.elapsed().as_nanos()).unwrap_or(u64::MAX);
                    shared.writes.fetch_add(1, Ordering::Relaxed);
                    shared.write_ns_total.fetch_add(ns, Ordering::Relaxed);
                    shared.write_ns_max.fetch_max(ns, Ordering::Relaxed);
                    last_sent = Some(q);
                    written_ns = Some(ns);
                    // Latency of the physics torque this write carries (a
                    // stale target carries none).
                    // Only the first write carrying a given physics update counts:
                    // later ones (soft lock or column changes on an unchanged
                    // target) are not delivering anything new.
                    if !stale && input_stamp != NO_STAMP && input_stamp != last_recorded_input {
                        last_recorded_input = input_stamp;
                        shared.input_to_write.record_between(input_stamp, latency::now());
                        if t_ns != NEVER {
                            // target_time_ns is on this module's own epoch.
                            shared.set_to_write.record(Duration::from_nanos(shared.now_ns().saturating_sub(t_ns)));
                        }
                    }
                }
                Err(_) => {
                    ok = false;
                    last_sent = None; // force a resend once the device recovers
                }
            }
        }

        if ok {
            consecutive_errors = 0;
        } else {
            consecutive_errors += 1;
            shared.errors.fetch_add(1, Ordering::Relaxed);
        }
        shared.ticks.fetch_add(1, Ordering::Relaxed);
        if let Some(tap) = &cfg.output_tap {
            // Wait-free; a full ring drops the row.
            tap.push(&[
                start.elapsed().as_secs_f64(),
                output,
                physics_part,
                soft_lock_part,
                column_part,
                last_position.map_or(f64::NAN, |(_, p)| p),
                velocity,
                if written_ns.is_some() { 1.0 } else { 0.0 },
                written_ns.map_or(0.0, |ns| ns as f64 * 1e-6),
                if stale { 1.0 } else { 0.0 },
            ]);
        }

        deadline += period;
        let now = Instant::now();
        if now > deadline + period {
            shared.late.fetch_add(1, Ordering::Relaxed);
            deadline = now; // resync rather than burst to catch up
        }
        apex_core::profile_scope!("ffb sleep");
        sleeper.sleep_until(deadline);
    };

    let _ = dev.set_force(0.0);
    drop(dev); // a DirectInput device stops and unloads its effect here
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: Duration = Duration::from_millis(1);

    fn cfg() -> FfbConfig {
        FfbConfig { max_output: 0.5, stale_timeout: 50 * MS, ramp_in: 500 * MS, ..Default::default() }
    }

    #[test]
    fn caps_output() {
        assert_eq!(policy(1.0, Some(MS), 10 * 500 * MS, &cfg()), (0.5, false));
        assert_eq!(policy(-3.0, Some(MS), 10 * 500 * MS, &cfg()), (-0.5, false));
    }

    /// `max_output` scales the physics target, it does not only cap it (as
    /// the docs once said): with 0.5, a target of 0.5 gives 0.25, not 0.5,
    /// and the output clips at a target of 1 whatever `max_output` is.
    #[test]
    fn max_output_scales_the_target() {
        for max_output in [0.5, 0.8, 1.0] {
            let cfg = FfbConfig { max_output, ..cfg() };
            for target in [0.25, 0.5, 0.9, 1.0] {
                let (out, _) = policy(target, Some(MS), 10 * 500 * MS, &cfg);
                assert!((out - target * max_output).abs() < 1e-15, "{target} x {max_output} -> {out}");
            }
            assert_eq!(policy(1.5, Some(MS), 10 * 500 * MS, &cfg).0, max_output);
        }
    }

    #[test]
    fn ramps_in() {
        let (out, _) = policy(1.0, Some(MS), 250 * MS, &cfg());
        assert!((out - 0.25).abs() < 1e-12);
    }

    #[test]
    fn stale_or_missing_target_is_zero() {
        assert_eq!(policy(1.0, None, 10 * 500 * MS, &cfg()), (0.0, true));
        assert_eq!(policy(1.0, Some(51 * MS), 10 * 500 * MS, &cfg()), (0.0, true));
    }

    #[test]
    fn soft_lock_pushes_back_only_past_the_lock() {
        let lock = SoftLock::new(200.0, 450.0, 10.0);
        let at = |deg: f64| lock.force(deg / 450.0, 0.0);
        assert_eq!(at(150.0), 0.0);
        assert!(at(205.0) < -0.4 && at(205.0) > -0.6, "half force 5 deg in: {}", at(205.0));
        assert_eq!(at(230.0), -1.0);
        assert_eq!(at(-230.0), 1.0);
        // Damping opposes motion inside the stop.
        assert!(lock.force(205.0 / 450.0, 1.0) < at(205.0));
    }

    /// Rim (0.05 kg m^2) on a 12 N m base hits the stop at 3 rad/s while a
    /// steady 2 N m (car torque, a hand) keeps pushing it into the stop, as in
    /// the logged session. The controller samples at 1 kHz and its output
    /// lands `delay_ms` later.
    /// Returns how many times the wheel reverses direction after contact.
    fn bounces(lock: SoftLock, delay_ms: usize, velocity_tau: f64) -> usize {
        let (inertia, torque, half_rot) = (0.05, 12.0, 450f64.to_radians());
        let (mut angle, mut speed) = (lock.position * half_rot - 0.01, 3.0);
        let mut pipeline = vec![0.0; delay_ms + 1];
        let (mut filtered, mut last_pos) = (0.0, angle / half_rot);
        let mut reversals = 0;
        let mut last_sign = 1.0;
        for ms in 0..2000 {
            let pos = angle / half_rot;
            filtered += ((pos - last_pos) / 1e-3 - filtered) * (1.0 - (-1e-3 / velocity_tau).exp());
            last_pos = pos;
            pipeline.push(lock.force(pos, filtered));
            let applied = pipeline[ms] * torque + 2.0;
            for _ in 0..10 {
                speed += applied / inertia * 1e-4;
                angle += speed * 1e-4;
            }
            if speed.abs() > 0.05 && speed.signum() != last_sign {
                reversals += 1;
                last_sign = speed.signum();
            }
        }
        reversals
    }

    #[test]
    fn soft_lock_settles_where_the_old_one_chattered() {
        let old = SoftLock { position: 200.0 / 450.0, stiffness: 450.0 / 5.0, damping: 0.0 };
        assert!(bounces(old, 12, 0.010) >= 5, "old wall should chatter");
        let new = SoftLock::new(200.0, 450.0, 10.0);
        let n = bounces(new, 2, VELOCITY_FILTER_TAU);
        assert!(n <= 1, "new wall reversed {n} times");
    }

    #[test]
    fn column_feel_opposes_motion() {
        let c = ColumnFeel { friction: 0.02, damping: 0.05, friction_speed: 0.1 };
        assert_eq!(c.force(0.0), 0.0);
        assert!(c.force(0.5) < 0.0 && c.force(-0.5) > 0.0);
        assert!((c.force(1.0) + 0.02 + 0.05).abs() < 1e-6);
        assert_eq!(c.force(1e3), -1.0);
        let none = ColumnFeel { friction: 0.02, damping: 0.0, friction_speed: 0.0 };
        assert_eq!(none.force(1.0), 0.0);
    }

    /// Device-free regression check of the input-to-force chain: the real
    /// FFB thread on a simulated wheel whose writes block 1 ms (like the
    /// Alpha EVO), driven by a stand-in physics loop paced like `drive`'s
    /// (0.5 ms sleeps, time-critical priority), stamping each torque with
    /// the wheel poll it read.
    ///
    /// The thread writes only when the torque changes, so the write count
    /// follows the stand-in loop. At normal priority a loaded machine
    /// starved it (APE-251: 646 steps in 600 ms instead of ~1130, 354
    /// writes), so the loop runs at `drive`'s priority, and until it has
    /// `WRITES` writes rather than for a fixed time.
    #[test]
    fn simulated_wheel_input_to_force_latency() {
        const WRITES: u64 = 500;
        let axis = SimulatedAxis::default();
        let ffb = ForceFeedback::start_simulated(FfbConfig { ramp_in: Duration::ZERO, ..Default::default() }, axis.clone(), MS)
            .expect("simulated FFB thread");
        let start = Instant::now();
        let steps = thread::scope(|s| {
            s.spawn(|| {
                let _ = set_current_thread_time_critical();
                let sleeper = PreciseSleeper::new().unwrap();
                let mut i = 0u32;
                while ffb.stats().writes < WRITES && start.elapsed() < Duration::from_secs(10) {
                    let now = Instant::now();
                    // The "driver" turns the wheel; the torque changes every step.
                    axis.set((f64::from(i) * 1e-3).sin());
                    let (pos, stamp) = ffb.wheel_position_stamped();
                    ffb.set_torque_stamped(0.3 * pos + 1e-3 * f64::from(i % 7), stamp);
                    i += 1;
                    sleeper.sleep_until(now + Duration::from_micros(500));
                }
                i
            })
            .join()
            .unwrap()
        });
        let elapsed = start.elapsed();
        let lat = ffb.latency();
        let stats = ffb.stats();
        ffb.stop().unwrap();
        assert!(stats.writes >= WRITES, "{steps} steps in {elapsed:?}: {stats:?}");
        let s = lat.input_to_write;
        // Nearly every write carries a new physics torque.
        assert!(s.count >= WRITES * 9 / 10, "{s}");
        // A write takes 1 ms, so nothing can arrive sooner; the budget is
        // ~2-3.5 ms. Bounds are loose so a loaded test machine passes.
        assert!(s.p50 >= MS, "{s}");
        assert!(s.p50 <= 6 * MS, "{s}");
        assert!(lat.set_to_write.p50 >= MS && lat.set_to_write.p50 <= lat.input_to_write.p50, "{lat:?}");
    }

    #[test]
    fn non_finite_target_is_zero() {
        assert_eq!(policy(f64::NAN, Some(MS), 10 * 500 * MS, &cfg()).0, 0.0);
        assert_eq!(dinput::quantize_force(f64::INFINITY), 0);
    }

    #[test]
    fn tap_channels_match_the_row_width() {
        assert_eq!(tap_channels().len(), TAP_WIDTH);
    }

    /// The output tap sees every tick (minus ring overflow, counted) and
    /// carries exactly what the thread computed: the final output is the
    /// physics part plus the soft lock and column parts, capped, and the
    /// rows flagged as written are exactly the thread's writes.
    #[test]
    fn output_tap_streams_every_tick() {
        use apex_core::telemetry::stream::{Lane, Message, Receiver, Streamer};
        let mut rx = Receiver::bind(0).unwrap();
        let port = rx.local_addr().unwrap().port();
        let lanes = vec![
            Lane { channels: vec![Channel::new("unused", "-")], rate_hz: 1000.0, capacity: 4 },
            Lane { channels: tap_channels(), rate_hz: 1000.0, capacity: 4096 },
        ];
        let mut streamer = Streamer::start_lanes(lanes, ("127.0.0.1", port)).unwrap();
        // The wheel sits past the soft lock, so the stop pushes back; the
        // column has friction and damping but the wheel does not move.
        let lock = SoftLock::new(200.0, 450.0, 10.0);
        let axis = SimulatedAxis::default();
        axis.set(205.0 / 450.0);
        let config = FfbConfig {
            ramp_in: Duration::ZERO,
            max_output: 0.8,
            soft_lock: Some(lock),
            column: Some(ColumnFeel { friction: 0.02, damping: 0.05, friction_speed: 0.1 }),
            output_tap: streamer.take_producer(1),
            ..Default::default()
        };
        let mut ffb = ForceFeedback::start_simulated(config, axis.clone(), Duration::from_micros(200)).unwrap();
        let start = Instant::now();
        while start.elapsed() < Duration::from_millis(300) {
            ffb.set_torque(0.3);
            thread::sleep(MS);
        }
        // Join the thread before reading either counter, so no tick lands
        // between the two reads.
        ffb.shutdown().unwrap();
        let stats = ffb.stats();
        let lane = streamer.lane_stats(1).unwrap();
        drop(ffb);
        drop(streamer);
        assert_eq!(lane.rows, stats.ticks, "one row per tick");
        assert_eq!(lane.dropped, 0);

        let mut rows: Vec<Vec<f64>> = Vec::new();
        let deadline = Instant::now() + Duration::from_secs(2);
        while (rows.len() as u64) < lane.rows && Instant::now() < deadline {
            for m in rx.wait(Duration::from_millis(50)) {
                if let Message::Rows { lane: 1, width, values, .. } = m {
                    rows.extend(values.chunks(width).map(<[f64]>::to_vec));
                }
            }
        }
        assert_eq!(rows.len() as u64, lane.rows);
        let col = |name: &str| tap_channels().iter().position(|c| c.name == name).unwrap();
        let (t, fin, phys, sl, colm, wheel) =
            (col("ffb_time"), col("ffb_final"), col("ffb_physics"), col("ffb_soft_lock"), col("ffb_column"), col("ffb_wheel"));
        // Time runs forward, about one tick apart.
        assert!(rows.windows(2).all(|w| w[1][t] > w[0][t]));
        let span = rows.last().unwrap()[t] - rows[0][t];
        assert!((span / (rows.len() - 1) as f64 - 1e-3).abs() < 0.5e-3, "mean tick {span}");
        let fresh: Vec<_> = rows.iter().filter(|r| r[col("ffb_stale")] == 0.0).collect();
        assert!(fresh.len() > 200, "{} fresh rows", fresh.len());
        for r in &fresh {
            assert!((r[phys] - 0.3 * 0.8).abs() < 1e-12, "{r:?}");
            assert!((r[wheel] - 205.0 / 450.0).abs() < 1e-12);
            assert!((r[sl] - lock.force(205.0 / 450.0, 0.0)).abs() < 1e-9, "{r:?}");
            let sum = ((r[phys] + r[sl]).clamp(-0.8, 0.8) + r[colm]).clamp(-0.8, 0.8);
            assert_eq!(r[fin], sum, "{r:?}");
        }
        // The stop wins: about -0.5 of soft lock against +0.24 of physics.
        assert!(fresh[fresh.len() / 2][fin] < -0.2);
        let last_written = rows.iter().rev().find(|r| r[col("ffb_written")] == 1.0).unwrap();
        assert!(last_written[col("ffb_write_ms")] >= 0.199, "{last_written:?}");
        let writes = rows.iter().filter(|r| r[col("ffb_written")] == 1.0).count() as u64;
        assert_eq!(writes, stats.writes);
    }
}
