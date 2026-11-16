//! A machine-wide lock on the GPU, so runs that measure it take turns.
//!
//! Several agents (and Jacob) work on this machine at once, and two
//! `drive preview` or `bench` runs, or two `cargo test` runs of the
//! renderer's GPU tests, sharing the one GPU skew each other's timings.
//! [`acquire`] queues them: a Windows named mutex, waited on until the
//! holder lets go. A holder that crashes or is killed releases it as it
//! dies (the next waiter sees it abandoned and says so), so a dead run
//! never leaves the GPU locked.
//!
//! The holder writes who it is (PID, label, command line, start time,
//! directory) to a small file in the temp directory; a waiter prints it:
//! `waiting for the GPU: held by PID 1234 (drive bench) since 12:03:41`.
//!
//! `drive`, a person at the wheel, never waits: the person comes first.
//! It holds a second named object instead ([`DriveLive`]) and a lock
//! holder watches for it, so a preview or bench that ran beside `drive`
//! says its timings are unreliable ([`GpuLock::summary`]).
//!
//! `APEX_GPU_LOCK=0` skips the lock (the run still notes `drive`);
//! `APEX_GPU_LOCK_TIMEOUT=SECONDS` gives up waiting after that long with
//! an error naming the holder.
//!
//! The lock is per thread as well as per process (each [`acquire`] opens
//! its own handle), so GPU tests running on the test harness's threads
//! take turns too. Taking it again on a thread that holds it returns at
//! once (`bench` holding it over the previews it runs).

use std::cell::RefCell;
use std::fs;
use std::marker::PhantomData;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use windows::Win32::Foundation::{CloseHandle, ERROR_FILE_NOT_FOUND, HANDLE, WAIT_ABANDONED, WAIT_OBJECT_0, WAIT_TIMEOUT};
use windows::Win32::System::SystemInformation::GetLocalTime;
use windows::Win32::System::Threading::{CreateMutexW, OpenMutexW, ReleaseMutex, SYNCHRONIZATION_SYNCHRONIZE, WaitForSingleObject};
use windows::core::HSTRING;

/// `APEX_GPU_LOCK=0` (or `off`, `false`, `no`) skips the lock.
pub const SKIP_ENV: &str = "APEX_GPU_LOCK";
/// `APEX_GPU_LOCK_TIMEOUT=SECONDS`: wait at most this long.
pub const TIMEOUT_ENV: &str = "APEX_GPU_LOCK_TIMEOUT";

/// How often a waiter wakes to check the holder and its timeout, and the
/// lock's holder looks for `drive`.
const POLL: Duration = Duration::from_millis(250);

/// The kernel object names behind the lock: the machine's
/// ([`Names::machine`]), or a test's own.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Names {
    /// The GPU lock's mutex.
    pub gpu: String,
    /// The object `drive` holds open while it runs.
    pub live: String,
}

impl Names {
    /// The machine-wide names every apex-sim run uses (`Global\`: every
    /// session on the machine).
    pub fn machine() -> Self {
        Self { gpu: r"Global\apex-sim-gpu".into(), live: r"Global\apex-sim-drive-live".into() }
    }

    /// The holder's info file: `%TEMP%/apex-sim-gpu.holder.txt` for the
    /// machine's lock.
    pub fn holder_file(&self) -> PathBuf {
        let stem: String = self.gpu.rsplit('\\').next().unwrap_or(&self.gpu).chars().map(|c| if c.is_ascii_alphanumeric() || c == '-' || c == '_' { c } else { '_' }).collect();
        std::env::temp_dir().join(format!("{stem}.holder.txt"))
    }
}

/// Who holds the lock, as its holder wrote it down.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Holder {
    pub pid: u32,
    pub label: String,
    /// Local wall-clock time it took the lock, `HH:MM:SS`.
    pub since: String,
    pub command: String,
    pub dir: String,
}

impl Holder {
    fn me(label: &str) -> Self {
        Self {
            pid: std::process::id(),
            label: label.into(),
            since: local_time(false),
            command: std::env::args().collect::<Vec<_>>().join(" "),
            dir: std::env::current_dir().map(|d| d.display().to_string()).unwrap_or_default(),
        }
    }

    fn to_text(&self) -> String {
        format!("pid={}\nlabel={}\nsince={}\ncommand={}\ndir={}\n", self.pid, self.label, self.since, self.command, self.dir)
    }

    fn parse(text: &str) -> Option<Self> {
        let field = |key: &str| text.lines().find_map(|l| l.strip_prefix(key)?.strip_prefix('=')).map(str::to_owned);
        Some(Self { pid: field("pid")?.parse().ok()?, label: field("label")?, since: field("since")?, command: field("command").unwrap_or_default(), dir: field("dir").unwrap_or_default() })
    }

    fn read(names: &Names) -> Option<Self> {
        Self::parse(&fs::read_to_string(names.holder_file()).ok()?)
    }

    /// `PID 1234 (drive bench) since 12:03:41: <command> in <dir>`.
    pub fn describe(&self) -> String {
        format!("PID {} ({}) since {}: {} in {}", self.pid, self.label, self.since, self.command, self.dir)
    }
}

/// The GPU lock, held until dropped (the RAII guard [`acquire`] returns).
/// It belongs to the thread that took it (a Windows mutex does), so it is
/// not `Send`.
#[derive(Debug)]
pub struct GpuLock {
    /// The mutex this guard took; `None` when nested in another guard on
    /// this thread, or when the lock is skipped.
    mutex: Option<OwnedHandle>,
    names: Names,
    waited: Duration,
    held_since: Instant,
    skipped: bool,
    /// The previous holder died holding it (and who it was, if known).
    abandoned_by: Option<Option<Holder>>,
    /// `drive` was seen running while this run held the lock.
    drive_seen: Arc<AtomicBool>,
    watcher: Option<(Arc<AtomicBool>, JoinHandle<()>)>,
    _not_send: PhantomData<*const ()>,
}

/// One held lock on this thread: its names, the outer guard's wait and
/// its `drive` flag (a nested guard reports them).
struct Held {
    gpu: String,
    waited: Duration,
    drive_seen: Arc<AtomicBool>,
}

thread_local! {
    static HELD: RefCell<Vec<Held>> = const { RefCell::new(Vec::new()) };
}

/// Takes the machine's GPU lock for `label` (e.g. `"drive bench"`),
/// waiting for its holder, printing who that is and then how long it
/// waited. `APEX_GPU_LOCK=0` skips it; `APEX_GPU_LOCK_TIMEOUT` bounds the
/// wait.
pub fn acquire(label: &str) -> Result<GpuLock, String> {
    let names = Names::machine();
    if skip_requested() {
        eprintln!("gpu lock: skipped ({SKIP_ENV}=0): GPU timings may be shared with other runs");
        return Ok(GpuLock::skipped(names));
    }
    let timeout = match std::env::var(TIMEOUT_ENV) {
        Ok(s) => Some(s.trim().parse::<f64>().ok().filter(|t| t.is_finite() && *t >= 0.0).map(Duration::from_secs_f64).ok_or_else(|| format!("{TIMEOUT_ENV}={s:?} is not a number of seconds"))?),
        Err(_) => None,
    };
    acquire_with(&names, label, timeout)
}

/// [`acquire`] for a GPU test: labelled with the test binary and the test
/// (the harness names each test's thread), panicking when it cannot take
/// the lock.
pub fn for_test() -> GpuLock {
    let exe = std::env::current_exe().ok().and_then(|p| p.file_stem().map(|s| s.to_string_lossy().into_owned())).unwrap_or_default();
    let label = format!("test {exe} {}", thread::current().name().unwrap_or("?"));
    acquire(&label).unwrap_or_else(|e| panic!("{e}"))
}

/// Whether `APEX_GPU_LOCK` asks to skip the lock.
fn skip_requested() -> bool {
    std::env::var(SKIP_ENV).is_ok_and(|v| matches!(v.trim().to_ascii_lowercase().as_str(), "0" | "off" | "false" | "no"))
}

/// Takes the lock named by `names`, waiting at most `timeout` (`None`:
/// for as long as it takes). Ignores `APEX_GPU_LOCK`.
pub fn acquire_with(names: &Names, label: &str, timeout: Option<Duration>) -> Result<GpuLock, String> {
    // Already held on this thread: a nested guard that holds nothing.
    let outer = HELD.with(|h| h.borrow().iter().find(|held| held.gpu == names.gpu).map(|held| (held.waited, held.drive_seen.clone())));
    if let Some((waited, drive_seen)) = outer {
        return Ok(GpuLock { mutex: None, names: names.clone(), waited, held_since: Instant::now(), skipped: false, abandoned_by: None, drive_seen, watcher: None, _not_send: PhantomData });
    }
    let mutex = OwnedHandle::mutex(&names.gpu).map_err(|e| format!("gpu lock: could not open {} ({e}); set {SKIP_ENV}=0 to run without it", names.gpu))?;
    let start = Instant::now();
    let mut announced: Option<String> = None;
    let mut wait_ms = 0;
    let abandoned_by = loop {
        match mutex.wait(wait_ms) {
            Wait::Acquired => break None,
            Wait::Abandoned => break Some(Holder::read(names)),
            Wait::Busy => {
                let holder = Holder::read(names).map_or_else(|| "another process (it has not written who it is yet)".to_owned(), |h| h.describe());
                if announced.as_ref() != Some(&holder) {
                    eprintln!("waiting for the GPU: held by {holder}");
                    announced = Some(holder.clone());
                }
                let left = match timeout {
                    Some(t) if start.elapsed() >= t => {
                        return Err(format!("gpu lock: gave up after {:.1} s waiting for the GPU ({TIMEOUT_ENV}), held by {holder}; set {SKIP_ENV}=0 to run without the lock", start.elapsed().as_secs_f64()));
                    }
                    Some(t) => t - start.elapsed(),
                    None => POLL,
                };
                wait_ms = left.min(POLL).as_millis() as u32;
            }
            Wait::Failed(e) => return Err(format!("gpu lock: waiting on {} failed ({e})", names.gpu)),
        }
    };
    let waited = start.elapsed();
    if let Some(dead) = &abandoned_by {
        let who = dead.as_ref().map_or_else(|| "unknown".to_owned(), Holder::describe);
        eprintln!("gpu lock: the previous holder exited without releasing it ({who}); taken over");
    }
    eprintln!("gpu lock: acquired at {} after waiting {:.1} s ({label})", local_time(true), waited.as_secs_f64());
    // Who holds it now, for the next waiter's message. Not fatal: the
    // lock works without it.
    let _ = fs::write(names.holder_file(), Holder::me(label).to_text());
    let mut lock = GpuLock { mutex: Some(mutex), names: names.clone(), waited, held_since: Instant::now(), skipped: false, abandoned_by, drive_seen: Arc::new(AtomicBool::new(false)), watcher: None, _not_send: PhantomData };
    lock.watch_for_drive();
    HELD.with(|h| h.borrow_mut().push(Held { gpu: names.gpu.clone(), waited, drive_seen: lock.drive_seen.clone() }));
    Ok(lock)
}

impl GpuLock {
    fn skipped(names: Names) -> Self {
        let mut lock = Self { mutex: None, names, waited: Duration::ZERO, held_since: Instant::now(), skipped: true, abandoned_by: None, drive_seen: Arc::new(AtomicBool::new(false)), watcher: None, _not_send: PhantomData };
        lock.watch_for_drive();
        lock
    }

    /// Checks for `drive` now (warning at once) and then on a watcher
    /// thread every 250 ms while the lock is held.
    fn watch_for_drive(&mut self) {
        let seen = self.drive_seen.clone();
        let names = self.names.clone();
        let check = move || {
            if drive_live_with(&names) && !seen.swap(true, Ordering::SeqCst) {
                eprintln!("warning: `drive` is running (someone is driving): this run's GPU timings are unreliable");
            }
        };
        check();
        let stop = Arc::new(AtomicBool::new(false));
        let stopped = stop.clone();
        let watcher = thread::Builder::new().name("gpu-lock: drive watch".into()).spawn(move || {
            while !stopped.load(Ordering::SeqCst) {
                check();
                thread::park_timeout(POLL);
            }
        });
        if let Ok(handle) = watcher {
            self.watcher = Some((stop, handle));
        }
    }

    /// How long this run waited for the GPU (a nested guard: its outer
    /// guard's wait).
    pub fn waited(&self) -> Duration {
        self.waited
    }

    /// Whether `APEX_GPU_LOCK=0` skipped the lock.
    pub fn is_skipped(&self) -> bool {
        self.skipped
    }

    /// Whether the previous holder died holding the lock.
    pub fn took_over_abandoned(&self) -> bool {
        self.abandoned_by.is_some()
    }

    /// Whether `drive` ran at any time while the lock was held (checked
    /// every 250 ms).
    pub fn drive_seen(&self) -> bool {
        self.drive_seen.load(Ordering::SeqCst)
    }

    /// A line for a run's report: how long it waited for the GPU, and a
    /// warning when `drive` ran beside it.
    pub fn summary(&self) -> String {
        let lock = if self.skipped { format!("skipped ({SKIP_ENV}=0)") } else { format!("waited {:.1} s for the GPU", self.waited.as_secs_f64()) };
        let drive = if self.drive_seen() { "; WARNING: `drive` ran during this run, GPU timings unreliable" } else { "" };
        format!("gpu lock: {lock}{drive}")
    }
}

impl Drop for GpuLock {
    fn drop(&mut self) {
        if let Some((stop, handle)) = self.watcher.take() {
            stop.store(true, Ordering::SeqCst);
            handle.thread().unpark();
            let _ = handle.join();
        }
        let Some(mutex) = self.mutex.take() else { return };
        HELD.with(|h| h.borrow_mut().retain(|held| held.gpu != self.names.gpu));
        // The info file goes before the mutex: the next holder writes its
        // own after taking it.
        if Holder::read(&self.names).is_some_and(|h| h.pid == std::process::id()) {
            let _ = fs::remove_file(self.names.holder_file());
        }
        mutex.release();
        eprintln!("gpu lock: released at {} after {:.1} s", local_time(true), self.held_since.elapsed().as_secs_f64());
    }
}

/// `drive`'s mark that a person is driving: a named object held open
/// while `drive` runs, never waited on. GPU lock holders look for it
/// ([`drive_live`]). It goes when the process does, however it ends.
#[derive(Debug)]
pub struct DriveLive(Option<OwnedHandle>);

impl DriveLive {
    /// Marks `drive` as running until dropped. Never blocks and never
    /// fails the caller: without the mark, benchmarks just cannot warn.
    pub fn hold() -> Self {
        Self::hold_with(&Names::machine())
    }

    /// [`DriveLive::hold`] on `names.live`.
    pub fn hold_with(names: &Names) -> Self {
        match OwnedHandle::mutex(&names.live) {
            Ok(h) => Self(Some(h)),
            Err(e) => {
                eprintln!("warning: could not mark `drive` as running for GPU benchmarks ({e})");
                Self(None)
            }
        }
    }

    /// Whether the mark is up (false when it could not be made).
    pub fn is_marked(&self) -> bool {
        self.0.is_some()
    }
}

/// Whether `drive` is running on this machine.
pub fn drive_live() -> bool {
    drive_live_with(&Names::machine())
}

/// Whether anything holds `names.live` open.
pub fn drive_live_with(names: &Names) -> bool {
    OwnedHandle::exists(&names.live)
}

/// The local wall-clock time, `HH:MM:SS` (`.mmm` with `ms`).
fn local_time(ms: bool) -> String {
    // SAFETY: no arguments; returns the time by value.
    let t = unsafe { GetLocalTime() };
    let hms = format!("{:02}:{:02}:{:02}", t.wHour, t.wMinute, t.wSecond);
    if ms { format!("{hms}.{:03}", t.wMilliseconds) } else { hms }
}

/// What one wait on a mutex came to.
enum Wait {
    Acquired,
    /// Acquired; its last owner exited holding it.
    Abandoned,
    Busy,
    Failed(windows::core::Error),
}

/// A mutex handle, closed on drop.
#[derive(Debug)]
struct OwnedHandle(HANDLE);

impl OwnedHandle {
    /// Opens the named mutex, creating it unowned if it does not exist.
    fn mutex(name: &str) -> windows::core::Result<Self> {
        // SAFETY: default security, not owned, the name outlives the call;
        // the handle is ours to close.
        unsafe { CreateMutexW(None, false, &HSTRING::from(name)) }.map(Self)
    }

    /// Whether the named mutex exists (anything has it open).
    fn exists(name: &str) -> bool {
        // SAFETY: the name outlives the call; a handle opened is closed
        // on drop.
        match unsafe { OpenMutexW(SYNCHRONIZATION_SYNCHRONIZE, false, &HSTRING::from(name)) } {
            Ok(h) => {
                drop(Self(h));
                true
            }
            // Open but not ours to open still means it is there.
            Err(e) => e.code() != ERROR_FILE_NOT_FOUND.to_hresult(),
        }
    }

    fn wait(&self, ms: u32) -> Wait {
        // SAFETY: a valid handle owned by self.
        match unsafe { WaitForSingleObject(self.0, ms) } {
            WAIT_OBJECT_0 => Wait::Acquired,
            WAIT_ABANDONED => Wait::Abandoned,
            WAIT_TIMEOUT => Wait::Busy,
            _ => Wait::Failed(windows::core::Error::from_thread()),
        }
    }

    /// Releases the mutex (owned by this thread) and closes it.
    fn release(self) {
        // SAFETY: a valid handle; fails harmlessly if this thread does not
        // own it (then the mutex is abandoned when the thread exits).
        let _ = unsafe { ReleaseMutex(self.0) };
    }
}

impl Drop for OwnedHandle {
    fn drop(&mut self) {
        // SAFETY: the handle is ours and closed once.
        let _ = unsafe { CloseHandle(self.0) };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn holder_info_round_trips() {
        let h = Holder { pid: 1234, label: "drive bench".into(), since: "12:03:41".into(), command: "drive.exe bench 8".into(), dir: r"C:\x".into() };
        assert_eq!(Holder::parse(&h.to_text()), Some(h.clone()));
        assert!(h.describe().starts_with("PID 1234 (drive bench) since 12:03:41"));
        assert_eq!(Holder::parse("label=x\n"), None);
    }

    #[test]
    fn the_machine_holder_file_sits_in_temp() {
        let f = Names::machine().holder_file();
        assert!(f.starts_with(std::env::temp_dir()) && f.ends_with("apex-sim-gpu.holder.txt"), "{}", f.display());
    }
}
