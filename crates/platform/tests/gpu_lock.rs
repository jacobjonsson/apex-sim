#![cfg(windows)]

use std::io::{BufRead, BufReader, Write};
use std::process::{Child, Command, Stdio};
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};

use apex_platform::gpu_lock::{DriveLive, GpuLock, Names, acquire_with, drive_live_with};

const CHILD_ENV: &str = "APEX_GPU_LOCK_TEST_CHILD";
const NAME_ENV: &str = "APEX_GPU_LOCK_TEST_NAME";
const HANG_GUARD: Duration = Duration::from_secs(30);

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
        ["take"] => {
            let lock = acquire_with(&names, "test waiter", Some(HANG_GUARD)).unwrap();
            println!("took abandoned={}", lock.took_over_abandoned());
        }
        ["live"] => {
            let _live = DriveLive::hold_with(&names);
            ready();
            thread::sleep(Duration::from_secs(600));
        }
        other => panic!("unknown child task {other:?}"),
    }
}

fn forward_lines(from: impl std::io::Read + Send + 'static, to: mpsc::Sender<String>) {
    thread::spawn(move || {
        for line in BufReader::new(from).lines().map_while(Result::ok) {
            let _ = to.send(line);
        }
    });
}

fn spawn(names: &Names, what: &str) -> (Child, mpsc::Receiver<String>) {
    let base = names.gpu.strip_suffix("-gpu").unwrap();
    let mut child = Command::new(std::env::current_exe().unwrap())
        .args(["child", "--exact", "--nocapture", "--test-threads=1"])
        .env(CHILD_ENV, what)
        .env(NAME_ENV, base)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let (tx, rx) = mpsc::channel();
    forward_lines(child.stdout.take().unwrap(), tx.clone());
    forward_lines(child.stderr.take().unwrap(), tx);
    (child, rx)
}

fn next_line_where(lines: &mpsc::Receiver<String>, what: &str, matches: impl Fn(&str) -> bool) -> String {
    let deadline = Instant::now() + HANG_GUARD;
    loop {
        match lines.recv_timeout(deadline.saturating_duration_since(Instant::now())) {
            Ok(line) if matches(&line) => return line,
            Ok(_) => {}
            Err(e) => panic!("the child never {what} ({e})"),
        }
    }
}

fn spawn_child(names: &Names, what: &str) -> Child {
    let (child, lines) = spawn(names, what);
    next_line_where(&lines, "got ready", |l| l.trim_end().ends_with("ready"));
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
    let lock = acquire_with(&names, "parent", Some(HANG_GUARD)).unwrap();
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
    let mut holder = spawn_child(&names, "hold forever");
    let err = acquire_with(&names, "parent", Some(Duration::from_millis(300))).unwrap_err();
    assert!(err.contains("gave up") && err.contains(&format!("PID {}", holder.id())), "{err}");
    let (mut waiter, lines) = spawn(&names, "take");
    next_line_where(&lines, "queued behind the holder", |l| l.starts_with("waiting for the GPU"));
    holder.kill().unwrap();
    holder.wait().unwrap();
    let took = next_line_where(&lines, "took the lock", |l| l.contains("took abandoned="));
    assert!(took.contains("took abandoned=true"), "the waiter did not see its holder die: {took}");
    assert!(waiter.wait().unwrap().success());

    let mut holder = spawn_child(&names, "hold forever");
    holder.kill().unwrap();
    holder.wait().unwrap();
    let lock = acquire_with(&names, "parent", Some(HANG_GUARD)).unwrap();
    assert!(!lock.took_over_abandoned(), "a holder that died with nobody waiting left its mutex behind");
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
    while !lock.drive_seen() && t0.elapsed() < HANG_GUARD {
        thread::sleep(Duration::from_millis(20));
    }
    assert!(lock.drive_seen(), "the watcher never saw drive");
    stop_tx.send(()).unwrap();
    drive.join().unwrap();
    assert!(!drive_live_with(&names));
    assert!(lock.summary().contains("timings unreliable"));
}
