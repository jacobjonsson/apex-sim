//! The GPU lock across threads and processes: a second taker waits for
//! the first, a holder killed while holding it does not block the next,
//! a timeout names the holder, and `drive`'s mark is seen by a holder.
//!
//! Each test uses its own lock names (never the machine's), so these run
//! beside real previews and benches without waiting on them. The child
//! processes are this test binary run again on `child`, told what to do
//! by environment variables.
#![cfg(windows)]

use std::io::{BufRead, BufReader};
use std::process::{Child, Command, Stdio};
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};

use apex_platform::gpu_lock::{DriveLive, Names, acquire_with, drive_live_with};

const CHILD_ENV: &str = "APEX_GPU_LOCK_TEST_CHILD";
const NAME_ENV: &str = "APEX_GPU_LOCK_TEST_NAME";

fn names(tag: &str) -> Names {
    let base = format!(r"Local\apex-sim-test-{}-{tag}", std::process::id());
    Names { gpu: format!("{base}-gpu"), live: format!("{base}-live") }
}

fn names_from_env() -> Names {
    let base = std::env::var(NAME_ENV).expect("child without names");
    Names { gpu: format!("{base}-gpu"), live: format!("{base}-live") }
}

/// The child's side: `hold MS` takes the lock and lets go after MS ms
/// (`hold forever`: until killed); `live` holds `drive`'s mark until
/// killed. Prints `ready` once it holds what it was told to. Without the
/// variable (a plain `cargo test`) it does nothing.
#[test]
fn child() {
    let Ok(what) = std::env::var(CHILD_ENV) else { return };
    let names = names_from_env();
    let ready = || println!("ready");
    match what.split_whitespace().collect::<Vec<_>>().as_slice() {
        ["hold", ms] => {
            let lock = acquire_with(&names, "test child", None).unwrap();
            ready();
            let ms = if *ms == "forever" { 600_000 } else { ms.parse().unwrap() };
            thread::sleep(Duration::from_millis(ms));
            drop(lock);
        }
        ["live"] => {
            let _live = DriveLive::hold_with(&names);
            ready();
            thread::sleep(Duration::from_secs(600));
        }
        other => panic!("unknown child task {other:?}"),
    }
}

/// Starts this binary's `child` test doing `what` on `names`, and returns
/// once it says it is ready.
fn spawn_child(names: &Names, what: &str) -> Child {
    let base = names.gpu.strip_suffix("-gpu").unwrap();
    let mut child = Command::new(std::env::current_exe().unwrap())
        .args(["child", "--exact", "--nocapture", "--test-threads=1"])
        .env(CHILD_ENV, what)
        .env(NAME_ENV, base)
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let out = BufReader::new(child.stdout.take().unwrap());
    let (tx, rx) = mpsc::channel();
    thread::spawn(move || {
        for line in out.lines().map_while(Result::ok) {
            if line.trim_end().ends_with("ready") {
                let _ = tx.send(());
            }
        }
    });
    rx.recv_timeout(Duration::from_secs(30)).expect("child never got ready");
    child
}

#[test]
fn a_second_thread_waits_for_the_first() {
    let names = names("threads");
    let (held_tx, held_rx) = mpsc::channel();
    let holder = {
        let names = names.clone();
        thread::spawn(move || {
            let lock = acquire_with(&names, "first", None).unwrap();
            held_tx.send(()).unwrap();
            thread::sleep(Duration::from_millis(400));
            let released = Instant::now();
            drop(lock);
            released
        })
    };
    held_rx.recv().unwrap();
    let second = acquire_with(&names, "second", None).unwrap();
    let got = Instant::now();
    let released = holder.join().unwrap();
    assert!(got >= released, "the second took the lock before the first let go");
    assert!(second.waited() >= Duration::from_millis(300), "waited only {:?}", second.waited());
    assert!(second.summary().starts_with("gpu lock: waited 0."), "{}", second.summary());
}

#[test]
fn a_second_process_waits_for_the_first() {
    let names = names("processes");
    let mut child = spawn_child(&names, "hold 800");
    let t0 = Instant::now();
    let lock = acquire_with(&names, "parent", Some(Duration::from_secs(30))).unwrap();
    assert!(t0.elapsed() >= Duration::from_millis(500), "took the child's lock after {:?}", t0.elapsed());
    assert!(!lock.took_over_abandoned());
    drop(lock);
    assert!(child.wait().unwrap().success());
}

#[test]
fn a_killed_holder_does_not_block_the_next() {
    let names = names("killed");
    let mut child = spawn_child(&names, "hold forever");
    // It is held: a short wait gives up, naming the holder.
    let err = acquire_with(&names, "parent", Some(Duration::from_millis(300))).unwrap_err();
    assert!(err.contains("gave up") && err.contains(&format!("PID {}", child.id())), "{err}");
    // Killed while another waits on it: the waiter gets it at once and
    // knows its holder died (the mutex is abandoned).
    let waiter = {
        let names = names.clone();
        thread::spawn(move || {
            let lock = acquire_with(&names, "waiter", Some(Duration::from_secs(20))).unwrap();
            (Instant::now(), lock.took_over_abandoned())
        })
    };
    thread::sleep(Duration::from_millis(300));
    let killed = Instant::now();
    child.kill().unwrap();
    child.wait().unwrap();
    let (got, abandoned) = waiter.join().unwrap();
    assert!(got.duration_since(killed) < Duration::from_secs(1), "{:?}", got.duration_since(killed));
    assert!(abandoned, "the waiter did not see its holder die");
    // Killed with nobody waiting: the mutex goes with its last handle,
    // and the next run makes a fresh one.
    let mut child = spawn_child(&names, "hold forever");
    child.kill().unwrap();
    child.wait().unwrap();
    let t0 = Instant::now();
    let lock = acquire_with(&names, "parent", Some(Duration::from_secs(5))).unwrap();
    assert!(t0.elapsed() < Duration::from_secs(1), "{:?}", t0.elapsed());
    drop(lock);
}

#[test]
fn taking_it_again_on_the_same_thread_nests() {
    let names = names("nested");
    let outer = acquire_with(&names, "bench", None).unwrap();
    let inner = acquire_with(&names, "preview", Some(Duration::ZERO)).unwrap();
    drop(inner);
    // Still held by the outer guard: another thread cannot take it.
    let other = names.clone();
    let refused = thread::spawn(move || acquire_with(&other, "other", Some(Duration::from_millis(200))).is_err()).join().unwrap();
    assert!(refused, "the inner guard let the lock go");
    drop(outer);
    let other = names.clone();
    assert!(thread::spawn(move || acquire_with(&other, "other", Some(Duration::from_secs(5))).is_ok()).join().unwrap());
}

#[test]
fn a_holder_sees_drive_running_beside_it() {
    let names = names("live");
    assert!(!drive_live_with(&names));
    // `drive` already running when the run starts (a child process).
    let mut drive = spawn_child(&names, "live");
    assert!(drive_live_with(&names));
    let lock = acquire_with(&names, "preview", None).unwrap();
    assert!(lock.drive_seen() && lock.summary().contains("timings unreliable"), "{}", lock.summary());
    drop(lock);
    drive.kill().unwrap();
    drive.wait().unwrap();
    assert!(!drive_live_with(&names), "the mark outlived its process");

    // `drive` starting while the run holds the lock (a thread).
    let lock = acquire_with(&names, "preview", None).unwrap();
    assert!(!lock.drive_seen());
    let (stop_tx, stop_rx) = mpsc::channel::<()>();
    let (up_tx, up_rx) = mpsc::channel();
    let names2 = names.clone();
    let drive = thread::spawn(move || {
        let live = DriveLive::hold_with(&names2);
        assert!(live.is_marked());
        up_tx.send(()).unwrap();
        stop_rx.recv().unwrap();
    });
    up_rx.recv().unwrap();
    let t0 = Instant::now();
    while !lock.drive_seen() && t0.elapsed() < Duration::from_secs(3) {
        thread::sleep(Duration::from_millis(20));
    }
    assert!(lock.drive_seen(), "the watcher never saw drive");
    stop_tx.send(()).unwrap();
    drive.join().unwrap();
    assert!(!drive_live_with(&names));
    // Once seen, the run stays marked.
    assert!(lock.summary().contains("timings unreliable"));
}
