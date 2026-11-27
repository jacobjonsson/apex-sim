use std::time::Instant;
use windows::Win32::Foundation::FILETIME;
use windows::Win32::System::Threading::{GetCurrentProcess, GetProcessTimes, GetSystemTimes};

const FILETIME_TICKS_PER_SECOND: f64 = 1e7;

#[derive(Debug, Clone, Copy)]
pub struct CpuClock {
    machine_busy_s: f64,
    process_s: f64,
    at: Instant,
}

fn seconds(t: FILETIME) -> f64 {
    ((u64::from(t.dwHighDateTime) << 32) | u64::from(t.dwLowDateTime)) as f64 / FILETIME_TICKS_PER_SECOND
}

impl CpuClock {
    pub fn now() -> Option<Self> {
        let (mut idle, mut kernel, mut user) = (FILETIME::default(), FILETIME::default(), FILETIME::default());
        // SAFETY: the three out-pointers are valid FILETIMEs on this stack frame.
        unsafe { GetSystemTimes(Some(&mut idle), Some(&mut kernel), Some(&mut user)) }.ok()?;
        let (mut created, mut exited, mut own_kernel, mut own_user) = (FILETIME::default(), FILETIME::default(), FILETIME::default(), FILETIME::default());
        // SAFETY: GetCurrentProcess returns a pseudo-handle valid for this call; the out-pointers are valid FILETIMEs on this stack frame.
        unsafe { GetProcessTimes(GetCurrentProcess(), &mut created, &mut exited, &mut own_kernel, &mut own_user) }.ok()?;
        Some(Self { machine_busy_s: seconds(kernel) + seconds(user) - seconds(idle), process_s: seconds(own_kernel) + seconds(own_user), at: Instant::now() })
    }

    pub fn other_processes_share_since(&self, start: &Self) -> Option<f64> {
        let wall = self.at.duration_since(start.at).as_secs_f64();
        let cpus = std::thread::available_parallelism().ok()?.get() as f64;
        let others = (self.machine_busy_s - start.machine_busy_s) - (self.process_s - start.process_s);
        (wall > 0.0).then(|| (others / (wall * cpus)).clamp(0.0, 1.0))
    }
}
