//! Precise loop timing for kHz-rate threads (physics, force feedback).
//!
//! `std::thread::sleep` on Windows has ~1 ms+ granularity, which is useless at
//! 1 kHz. We sleep on a high-resolution waitable timer until shortly before
//! the deadline, then spin the last stretch. That gives microsecond-level
//! wakeups without burning a whole core.

use std::time::{Duration, Instant};
use windows::Win32::Foundation::{CloseHandle, HANDLE};
use windows::Win32::System::Threading::{
    CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, CreateWaitableTimerExW, GetCurrentThread, INFINITE,
    SetThreadPriority, SetWaitableTimer, THREAD_PRIORITY_TIME_CRITICAL, TIMER_ALL_ACCESS,
    WaitForSingleObject,
};
use windows::core::PCWSTR;

/// Below this much remaining time we spin instead of asking the OS.
const SPIN_THRESHOLD: Duration = Duration::from_micros(250);

#[derive(Debug)]
pub struct PreciseSleeper {
    timer: HANDLE,
}

impl PreciseSleeper {
    pub fn new() -> windows::core::Result<Self> {
        // SAFETY: plain object creation; handle is owned and closed in Drop.
        let timer = unsafe {
            CreateWaitableTimerExW(
                None,
                PCWSTR::null(),
                CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,
                TIMER_ALL_ACCESS.0,
            )?
        };
        Ok(Self { timer })
    }

    pub fn sleep_until(&self, deadline: Instant) {
        loop {
            let now = Instant::now();
            if now >= deadline {
                return;
            }
            let remaining = deadline - now;
            if remaining > SPIN_THRESHOLD {
                let sleep = remaining - SPIN_THRESHOLD;
                // Negative due time = relative, in 100 ns units.
                let due = -((sleep.as_nanos() / 100) as i64).max(1);
                // SAFETY: `self.timer` is a valid timer handle owned by us.
                let armed = unsafe { SetWaitableTimer(self.timer, &due, 0, None, None, false) };
                if armed.is_ok() {
                    // SAFETY: same handle; the timer was just armed so this returns.
                    unsafe { WaitForSingleObject(self.timer, INFINITE) };
                    continue;
                }
            }
            std::hint::spin_loop();
        }
    }
}

impl Drop for PreciseSleeper {
    fn drop(&mut self) {
        // SAFETY: we own the handle and close it exactly once.
        unsafe {
            let _ = CloseHandle(self.timer);
        }
    }
}

/// Raise the calling thread to time-critical priority (FFB / physics threads).
pub fn set_current_thread_time_critical() -> windows::core::Result<()> {
    // SAFETY: GetCurrentThread returns a pseudo-handle valid for this call.
    unsafe { SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL) }
}
