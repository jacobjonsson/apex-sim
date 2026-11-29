#![cfg(windows)]

use std::io::{BufRead, BufReader, Write};
use std::process::{Child, Command, Stdio};
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};

use apex_platform::gpu_lock::{DriveLive, GpuLock, Names, acquire_with, drive_live_with};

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

#[test]
fn child() {
    let Ok(what) = std::env::var(CHILD_ENV) else { return };
    let names = names_from_env();
    let ready = || println!("ready");
    match what.split_whitespace().collect::<Vec<_>>().as_slice() {
        ["hold", "until-told"] => {
            let lock = acquire_with(&names, "test child", None).unwrap();
            ready();
            let mut line = String::new();
            std::io::stdin().read_line(&mut line).unwrap();
            drop(lock);
        }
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

fn spawn_child(names: &Names, what: &str) -> Child {
    let base = names.gpu.strip_suffix("-gpu").unwrap();
    let mut child = Command::new(std::env::current_exe().unwrap())
        .args(["child", "--exact", "--nocapture", "--test-threads=1"])
        .env(CHILD_ENV, what)
        .env(NAME_ENV, base)
        .stdin(Stdio::piped())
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

const HOLD_AFTER_ASKED: Duration = Duration::from_millis(400);
const ASK_TO_WAIT_SLACK: Duration = Duration::from_millis(250);

fn sleep_until(deadline: Instant) {
    thread::sleep(deadline.saturating_duration_since(Instant::now()));
}

fn assert_waited_for_the_release(lock: &GpuLock, asked: Instant, released: Instant, got: Instant) {
    let waited = lock.waited();
    assert!(got >= released, "took the lock before its holder let go");
    assert!(waited <= got.duration_since(asked), "waited {waited:?}, longer than the {:?} from asking to getting it", got.duration_since(asked));
    let hold_left = released.saturating_duration_since(asked);
    assert!(waited + ASK_TO_WAIT_SLACK >= hold_left, "waited {waited:?} for a holder that let go {hold_left:?} after it asked");
    assert_eq!(lock.summary(), format!("gpu lock: waited {:.1} s for the GPU", waited.as_secs_f64()));
}

#[test]
fn a_second_thread_waits_for_the_first() {
    let names = names("threads");
    let (held_tx, held_rx) = mpsc::channel();
    let (asked_tx, asked_rx) = mpsc::channel::<Instant>();
    let holder = {
        let names = names.clone();
        thread::spawn(move || {
            let lock = acquire_with(&names, "first", None).unwrap();
            held_tx.send(()).unwrap();
            sleep_until(asked_rx.recv().unwrap() + HOLD_AFTER_ASKED);
            let released = Instant::now();
            drop(lock);
            released
        })
    };
    held_rx.recv().unwrap();
    let asked = Instant::now();
    asked_tx.send(asked).unwrap();
    let second = acquire_with(&names, "second", None).unwrap();
    let got = Instant::now();
    let released = holder.join().unwrap();
    assert_waited_for_the_release(&second, asked, released, got);
}

#[test]
fn a_second_process_waits_for_the_first() {
    let names = names("processes");
    let mut child = spawn_child(&names, "hold until-told");
    let mut stdin = child.stdin.take().unwrap();
    let asked = Instant::now();
    let teller = thread::spawn(move || {
        sleep_until(asked + HOLD_AFTER_ASKED);
        let told = Instant::now();
        writeln!(stdin, "release").unwrap();
        told
    });
    let lock = acquire_with(&names, "parent", Some(Duration::from_secs(30))).unwrap();
    let got = Instant::now();
    let told = teller.join().unwrap();
    assert_waited_for_the_release(&lock, asked, told, got);
    assert!(!lock.took_over_abandoned());
    drop(lock);
    assert!(child.wait().unwrap().success());
}

#[test]
fn a_killed_holder_does_not_block_the_next() {
    let names = names("killed");
    let mut child = spawn_child(&names, "hold forever");
    let err = acquire_with(&names, "parent", Some(Duration::from_millis(300))).unwrap_err();
    assert!(err.contains("gave up") && err.contains(&format!("PID {}", child.id())), "{err}");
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
    let mut drive = spawn_child(&names, "live");
    assert!(drive_live_with(&names));
    let lock = acquire_with(&names, "preview", None).unwrap();
    assert!(lock.drive_seen() && lock.summary().contains("timings unreliable"), "{}", lock.summary());
    drop(lock);
    drive.kill().unwrap();
    drive.wait().unwrap();
    assert!(!drive_live_with(&names), "the mark outlived its process");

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
    assert!(lock.summary().contains("timings unreliable"));
}
