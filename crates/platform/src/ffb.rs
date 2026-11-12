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
//! hangs or crashes: output is capped at `max_output`, ramped in at start,
//! and cut to zero if physics stops updating for `stale_timeout`.

use crate::dinput::{self, Access, Device, DeviceInfo, DirectInput};
use crate::timing::{PreciseSleeper, set_current_thread_time_critical};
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

#[derive(Debug, Clone)]
pub struct FfbConfig {
    pub device: DeviceSelector,
    /// Safety cap on output, as a fraction of the base's maximum torque.
    pub max_output: f64,
    /// Output drops to zero if `set_torque` is not called for this long.
    pub stale_timeout: Duration,
    /// Output scales from 0 to 1 over this time after start.
    pub ramp_in: Duration,
    /// Tick rate when the force is unchanged (writes self-pace at ~1 kHz).
    pub rate_hz: u32,
}

impl Default for FfbConfig {
    fn default() -> Self {
        Self {
            device: DeviceSelector::FirstForceFeedback,
            max_output: 1.0,
            stale_timeout: Duration::from_millis(50),
            ramp_in: Duration::from_millis(500),
            rate_hz: 1000,
        }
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

impl From<dinput::Error> for FfbError {
    fn from(e: dinput::Error) -> Self {
        Self(format!("DirectInput: {e}"))
    }
}

#[derive(Debug, Default)]
struct AtomicF64(AtomicU64);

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
    position: AtomicF64,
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
            position: AtomicF64::default(),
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
            .spawn(move || run(config, thread_shared, ready_tx))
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
        self.shared.target.store(fraction);
        self.shared.target_time_ns.store(self.shared.now_ns(), Ordering::Release);
    }

    /// Latest steering axis reading (-1..=1 of full lock), at most ~1 ms old.
    pub fn wheel_position(&self) -> f64 {
        self.shared.position.load()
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

/// The safety policy: what the wheel actually gets for a requested target.
/// Returns the output and whether the target was stale.
fn policy(target: f64, target_age: Option<Duration>, running_for: Duration, cfg: &FfbConfig) -> (f64, bool) {
    let stale = target_age.is_none_or(|age| age > cfg.stale_timeout);
    if stale || !target.is_finite() {
        return (0.0, stale);
    }
    let ramp = if cfg.ramp_in.is_zero() {
        1.0
    } else {
        (running_for.as_secs_f64() / cfg.ramp_in.as_secs_f64()).min(1.0)
    };
    (target.clamp(-1.0, 1.0) * cfg.max_output * ramp, false)
}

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

fn setup(cfg: &FfbConfig) -> Result<(Device, PreciseSleeper, String), FfbError> {
    let di = DirectInput::new()?;
    let info = select(&di, &cfg.device)?;
    let mut dev = di.open(&info, Access::ExclusiveForceFeedback)?;
    dev.start_constant_force()?;
    let sleeper = PreciseSleeper::new()?;
    Ok((dev, sleeper, info.product_name))
}

fn run(cfg: FfbConfig, shared: Arc<Shared>, ready: mpsc::SyncSender<Result<String, FfbError>>) -> Result<(), FfbError> {
    let (mut dev, sleeper, name) = match setup(&cfg) {
        Ok(v) => v,
        Err(e) => {
            let _ = ready.send(Err(e.clone()));
            return Err(e);
        }
    };
    let _ = set_current_thread_time_critical(); // best effort
    let _ = ready.send(Ok(name));

    let period = Duration::from_secs_f64(1.0 / f64::from(cfg.rate_hz));
    let start = Instant::now();
    let mut deadline = start;
    let mut last_sent: Option<i32> = None;
    let mut consecutive_errors = 0u32;

    let result = loop {
        if shared.stop.load(Ordering::Acquire) {
            break Ok(());
        }
        if consecutive_errors >= MAX_CONSECUTIVE_ERRORS {
            break Err(FfbError(format!("{consecutive_errors} consecutive device errors; giving up")));
        }

        let mut ok = true;
        match dev.poll() {
            Ok(state) => shared.position.store(state.axes[0]),
            Err(_) => ok = false,
        }

        let t_ns = shared.target_time_ns.load(Ordering::Acquire);
        let age = (t_ns != NEVER).then(|| Duration::from_nanos(shared.now_ns().saturating_sub(t_ns)));
        let (output, stale) = policy(shared.target.load(), age, start.elapsed(), &cfg);
        if stale {
            shared.stale.fetch_add(1, Ordering::Relaxed);
        }

        let q = dinput::quantize_force(output);
        if last_sent != Some(q) {
            let t0 = Instant::now();
            match dev.set_force(output) {
                Ok(()) => {
                    let ns = u64::try_from(t0.elapsed().as_nanos()).unwrap_or(u64::MAX);
                    shared.writes.fetch_add(1, Ordering::Relaxed);
                    shared.write_ns_total.fetch_add(ns, Ordering::Relaxed);
                    shared.write_ns_max.fetch_max(ns, Ordering::Relaxed);
                    last_sent = Some(q);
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

        deadline += period;
        let now = Instant::now();
        if now > deadline + period {
            shared.late.fetch_add(1, Ordering::Relaxed);
            deadline = now; // resync rather than burst to catch up
        }
        sleeper.sleep_until(deadline);
    };

    let _ = dev.set_force(0.0);
    drop(dev); // stops and unloads the effect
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
    fn non_finite_target_is_zero() {
        assert_eq!(policy(f64::NAN, Some(MS), 10 * 500 * MS, &cfg()).0, 0.0);
        assert_eq!(dinput::quantize_force(f64::INFINITY), 0);
    }
}
