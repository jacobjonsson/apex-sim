//! Force-feedback spike. Proves we can drive a direct-drive wheelbase from
//! Rust at 1 kHz and measures how well the loop holds its timing.
//!
//!   ffb-spike list                         list game controllers
//!   ffb-spike axes   <dev> [--seconds N]   live axis readout (wheel, pedals)
//!   ffb-spike spring <dev> [options]       closed-loop centering spring
//!   ffb-spike sine   <dev> [options]       open-loop sine torque
//!   ffb-spike thread [options]             spring via the FFB thread, 360 Hz physics
//!
//! Options: --max F (fraction of base torque, default 0.10, capped at 0.50)
//!          --seconds N (default 15)   --rate HZ (default 1000)
//!          --hz F (sine frequency, default 1.0)   --invert (flip force sign)
//!          --stall-at S (thread: simulate a 1 s physics hang at S seconds)
//!
//! SAFETY FIRST: direct-drive bases are strong. Hold the wheel, start with the
//! default --max, and keep hands clear of the spokes. Ctrl+C stops at once and
//! the force is zeroed on every exit path.

#[cfg(not(windows))]
fn main() {
    eprintln!("ffb-spike needs Windows (DirectInput).");
}

#[cfg(windows)]
fn main() -> std::process::ExitCode {
    match app::run(std::env::args().skip(1).collect()) {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("ffb-spike: {e}");
            std::process::ExitCode::FAILURE
        }
    }
}

#[cfg(windows)]
mod app {
    use apex_core::clock::FixedStep;
    use apex_core::telemetry::{Channel, Recorder};
    use apex_platform::console;
    use apex_platform::dinput::{AXIS_NAMES, Access, DeviceInfo, DirectInput};
    use apex_platform::ffb::{FfbConfig, ForceFeedback};
    use apex_platform::timing::{PreciseSleeper, set_current_thread_time_critical};
    use std::error::Error;
    use std::fs::{self, File};
    use std::io::{BufWriter, Write};
    use std::time::{Duration, Instant};

    type AnyResult<T> = Result<T, Box<dyn Error>>;

    const MAX_ALLOWED: f64 = 0.5;
    /// Spring and damping both saturate; past this |position| we assume the
    /// spring is pushing the wrong way and cut out.
    /// Fraction of full lock (e.g. 0.3 of 900 deg = 135 deg each way).
    const WATCHDOG_POSITION: f64 = 0.3;

    #[derive(Debug, Clone, Copy, PartialEq)]
    enum Mode {
        Spring,
        Sine { hz: f64 },
    }

    #[derive(Debug)]
    struct Options {
        max: f64,
        seconds: f64,
        rate_hz: u32,
        sine_hz: f64,
        invert: bool,
        stall_at: Option<f64>,
    }

    pub fn run(args: Vec<String>) -> AnyResult<()> {
        let (cmd, rest) = args.split_first().map(|(c, r)| (c.as_str(), r)).unwrap_or(("list", &[]));
        let di = DirectInput::new()?;
        match cmd {
            "list" => list(&di),
            "axes" => {
                let (dev, opts) = parse(&di, rest)?;
                axes(&di, &dev, opts.seconds)
            }
            "spring" => {
                let (dev, opts) = parse(&di, rest)?;
                ffb(&di, &dev, Mode::Spring, &opts)
            }
            "sine" => {
                let (dev, opts) = parse(&di, rest)?;
                let mode = Mode::Sine { hz: opts.sine_hz };
                ffb(&di, &dev, mode, &opts)
            }
            "thread" => threaded(&parse_options(rest)?),
            other => Err(format!("unknown command {other:?} (list | axes | spring | sine | thread)").into()),
        }
    }

    fn parse(di: &DirectInput, args: &[String]) -> AnyResult<(DeviceInfo, Options)> {
        let index: usize = args
            .first()
            .ok_or("missing device number (see `ffb-spike list`)")?
            .parse()
            .map_err(|_| "device number must be an integer")?;
        let devices = di.devices()?;
        let dev = devices.get(index).cloned().ok_or(format!("no device {index}"))?;
        Ok((dev, parse_options(&args[1..])?))
    }

    fn parse_options(args: &[String]) -> AnyResult<Options> {
        let mut o =
            Options { max: 0.10, seconds: 15.0, rate_hz: 1000, sine_hz: 1.0, invert: false, stall_at: None };
        let mut it = args.iter();
        while let Some(flag) = it.next() {
            let mut value = || -> AnyResult<f64> {
                let v = it.next().ok_or(format!("{flag} needs a value"))?;
                Ok(v.parse().map_err(|_| format!("{flag}: not a number: {v}"))?)
            };
            match flag.as_str() {
                "--max" => o.max = value()?,
                "--seconds" => o.seconds = value()?,
                "--rate" => o.rate_hz = value()? as u32,
                "--hz" => o.sine_hz = value()?,
                "--invert" => o.invert = true,
                "--stall-at" => o.stall_at = Some(value()?),
                f => return Err(format!("unknown option {f}").into()),
            }
        }
        if !(0.0..=MAX_ALLOWED).contains(&o.max) {
            return Err(format!("--max must be within 0..={MAX_ALLOWED} for this spike").into());
        }
        if !(100..=4000).contains(&o.rate_hz) {
            return Err("--rate must be within 100..=4000 Hz".into());
        }
        Ok(o)
    }

    fn list(di: &DirectInput) -> AnyResult<()> {
        let devices = di.devices()?;
        if devices.is_empty() {
            println!("no game controllers found");
        }
        for (i, d) in devices.iter().enumerate() {
            let caps = di.open(d, Access::Shared).map(|dev| dev.capabilities());
            print!("[{i}] {}", d.product_name);
            if d.instance_name != d.product_name {
                print!("  ({})", d.instance_name);
            }
            match caps {
                Ok(c) => {
                    print!("\n    {} axes, {} buttons", c.axes, c.buttons);
                    if c.force_feedback {
                        print!(
                            ", FORCE FEEDBACK (sample period {} us, min resolution {} us)",
                            c.ff_sample_period_us, c.ff_min_time_resolution_us
                        );
                    }
                    println!();
                }
                Err(e) => println!("\n    (could not open: {e})"),
            }
        }
        Ok(())
    }

    fn axes(di: &DirectInput, info: &DeviceInfo, seconds: f64) -> AnyResult<()> {
        console::install_ctrl_c_handler()?;
        let mut dev = di.open(info, Access::Shared)?;
        println!("{}: move the controls (Ctrl+C to stop)", info.product_name);
        let header: Vec<String> = AXIS_NAMES.iter().map(|n| format!("{n:>8}")).collect();
        println!("{}  buttons", header.join(""));
        // Print a line only when something changes, so the output reads as a
        // log of what you did and works in any terminal width.
        let end = Instant::now() + Duration::from_secs_f64(seconds);
        let mut last: Option<apex_platform::dinput::InputState> = None;
        while Instant::now() < end && !console::stop_requested() {
            let s = dev.poll()?;
            let changed = last.is_none_or(|l| {
                l.buttons != s.buttons || l.axes.iter().zip(&s.axes).any(|(a, b)| (a - b).abs() > 0.02)
            });
            if changed {
                let vals: Vec<String> = s.axes.iter().map(|v| format!("{v:>8.3}")).collect();
                let pressed: Vec<String> =
                    s.buttons.iter().enumerate().filter(|(_, b)| **b).map(|(i, _)| i.to_string()).collect();
                println!("{}  {}", vals.join(""), pressed.join(","));
                std::io::stdout().flush()?;
                last = Some(s);
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        Ok(())
    }

    fn ffb(di: &DirectInput, info: &DeviceInfo, mode: Mode, o: &Options) -> AnyResult<()> {
        console::install_ctrl_c_handler()?;
        let mut dev = di.open(info, Access::ExclusiveForceFeedback)?;
        let caps = dev.capabilities();
        println!(
            "{} | mode {mode:?} | max {:.0}% | {} Hz for {} s{}",
            info.product_name,
            o.max * 100.0,
            o.rate_hz,
            o.seconds,
            if o.invert { " | inverted" } else { "" }
        );
        println!(
            "device FFB sample period {} us, min resolution {} us",
            caps.ff_sample_period_us, caps.ff_min_time_resolution_us
        );
        println!("HOLD THE WHEEL. Force ramps in over 1 s. Ctrl+C stops.\n");

        if let Err(e) = set_current_thread_time_critical() {
            eprintln!("warning: could not raise thread priority: {e}");
        }
        let sleeper = PreciseSleeper::new()?;
        dev.start_constant_force()?;

        let sign = if o.invert { -1.0 } else { 1.0 };
        let period = Duration::from_secs_f64(1.0 / f64::from(o.rate_hz));
        let dt = period.as_secs_f64();
        let ticks = (o.seconds * f64::from(o.rate_hz)).round() as usize;

        let mut rec = Recorder::with_capacity(
            vec![
                Channel::new("time", "s"),
                Channel::new("period", "us"),
                Channel::new("poll", "us"),
                Channel::new("set_force", "us"),
                Channel::new("position", "-"),
                Channel::new("velocity", "1/s"),
                Channel::new("force", "-"),
            ],
            ticks,
        );

        let start = Instant::now();
        let mut deadline = start;
        let mut last_wake = start;
        let mut prev_pos: Option<f64> = None;
        let mut vel = 0.0;
        let mut stop_reason = "completed";

        for tick in 0..ticks {
            if console::stop_requested() {
                stop_reason = "Ctrl+C";
                break;
            }
            deadline += period;
            sleeper.sleep_until(deadline);
            let wake = Instant::now();
            let t = (wake - start).as_secs_f64();

            let s = dev.poll()?;
            let polled = Instant::now();

            let pos = s.axes[0];
            let raw_vel = prev_pos.map_or(0.0, |p| (pos - p) / dt);
            prev_pos = Some(pos);
            vel += (raw_vel - vel) * 0.05; // ~20 ms low-pass on the noisy derivative

            let ramp = (t / 1.0).min(1.0);
            let force = sign
                * ramp
                * o.max
                * match mode {
                    // Full force at 10% of lock, plus light damping.
                    Mode::Spring => spring(pos, vel),
                    Mode::Sine { hz } => (std::f64::consts::TAU * hz * t).sin(),
                };

            if mode == Mode::Spring && pos.abs() > WATCHDOG_POSITION {
                dev.set_force(0.0)?;
                stop_reason = "watchdog: wheel near full lock (spring sign wrong? try --invert)";
                break;
            }
            dev.set_force(force)?;
            let set = Instant::now();

            if tick > 0 {
                rec.record(&[
                    t,
                    us(wake - last_wake),
                    us(polled - wake),
                    us(set - polled),
                    pos,
                    vel,
                    force,
                ]);
            }
            last_wake = wake;
        }
        dev.set_force(0.0)?;
        drop(dev); // stops and unloads the effect

        println!("stopped: {stop_reason}\n");
        report(&rec, o.rate_hz);
        fs::create_dir_all("out/ffb-spike")?;
        let name = match mode {
            Mode::Spring => "spring",
            Mode::Sine { .. } => "sine",
        };
        let path = format!("out/ffb-spike/{name}.csv");
        rec.write_csv(BufWriter::new(File::create(&path)?))?;
        println!("\ntelemetry written to {path}");
        Ok(())
    }

    /// Centering spring (full force at 10% of lock) with light damping, -1..=1.
    fn spring(pos: f64, vel: f64) -> f64 {
        (-(10.0 * pos).clamp(-1.0, 1.0) - (0.3 * vel).clamp(-0.5, 0.5)).clamp(-1.0, 1.0)
    }

    /// The production shape: physics on this thread at its own rate, the
    /// wheelbase on the FFB thread at ~1 kHz, connected only by atomics.
    fn threaded(o: &Options) -> AnyResult<()> {
        const PHYSICS_HZ: u32 = 360; // deliberately not 1 kHz: the rates are decoupled
        console::install_ctrl_c_handler()?;
        let ffb = ForceFeedback::start(FfbConfig { max_output: o.max, ..Default::default() })?;
        println!(
            "{} | FFB thread | physics {PHYSICS_HZ} Hz | max {:.0}% | {} s{}",
            ffb.device_name(),
            o.max * 100.0,
            o.seconds,
            if o.invert { " | inverted" } else { "" }
        );
        if let Some(s) = o.stall_at {
            println!("physics will hang at {s} s for 1 s: the wheel should go limp, then recover");
        }
        println!("HOLD THE WHEEL. Force ramps in over 0.5 s. Ctrl+C stops.\n");
        println!("     t  writes/s  write max  late  stale  errors  position");

        let sign = if o.invert { -1.0 } else { 1.0 };
        let mut clock = FixedStep::from_rate_hz(PHYSICS_HZ, 8);
        let dt = clock.dt();
        let sleeper = PreciseSleeper::new()?;
        let start = Instant::now();
        let mut last = start;
        let mut next_report = 1.0;
        let mut last_writes = 0;
        let mut prev_pos: Option<f64> = None;
        let mut vel = 0.0;
        let mut stall_announced = false;
        let mut stop_reason = "completed";

        loop {
            let now = Instant::now();
            let t = (now - start).as_secs_f64();
            if t >= o.seconds {
                break;
            }
            if console::stop_requested() {
                stop_reason = "Ctrl+C";
                break;
            }
            if !ffb.is_running() {
                stop_reason = "FFB thread exited";
                break;
            }

            let plan = clock.advance(now - last);
            last = now;
            let stalled = o.stall_at.is_some_and(|s| t >= s && t < s + 1.0);
            if stalled && !stall_announced {
                println!("  -- physics hang: no torque updates for 1 s --");
                stall_announced = true;
            }
            if !stalled {
                for _ in 0..plan.steps {
                    let pos = ffb.wheel_position();
                    let raw_vel = prev_pos.map_or(0.0, |p| (pos - p) / dt);
                    prev_pos = Some(pos);
                    vel += (raw_vel - vel) * 0.15; // ~18 ms low-pass at 360 Hz
                    ffb.set_torque(sign * spring(pos, vel));
                }
            }

            let pos = ffb.wheel_position();
            if pos.abs() > WATCHDOG_POSITION {
                stop_reason = "watchdog: wheel near full lock (spring sign wrong? try --invert)";
                break;
            }

            if t >= next_report {
                let s = ffb.stats();
                println!(
                    "{t:6.1}  {:8}  {:6.0} us  {:4}  {:5}  {:6}  {pos:8.3}",
                    s.writes - last_writes,
                    us(s.write_time_max),
                    s.late_ticks,
                    s.stale_ticks,
                    s.errors
                );
                last_writes = s.writes;
                next_report += 1.0;
            }
            sleeper.sleep_until(now + Duration::from_millis(1));
        }

        let s = ffb.stats();
        let result = ffb.stop();
        println!("\nstopped: {stop_reason}");
        println!(
            "FFB thread: {} ticks, {} writes (mean {:.0} us, max {:.0} us), {} late, {} stale, {} errors",
            s.ticks,
            s.writes,
            if s.writes > 0 { us(s.write_time_total) / s.writes as f64 } else { 0.0 },
            us(s.write_time_max),
            s.late_ticks,
            s.stale_ticks,
            s.errors
        );
        result?;
        Ok(())
    }

    fn us(d: Duration) -> f64 {
        d.as_secs_f64() * 1e6
    }

    fn report(rec: &Recorder, rate_hz: u32) {
        if rec.rows() == 0 {
            println!("no samples recorded");
            return;
        }
        let target = 1e6 / f64::from(rate_hz);
        println!("timing over {} ticks (target period {target:.0} us):", rec.rows());
        println!("  {:<10} {:>8} {:>8} {:>8} {:>8} {:>8}", "", "mean", "p50", "p99", "p99.9", "max");
        for name in ["period", "poll", "set_force"] {
            let idx = rec.channel_index(name).expect("channel exists");
            let mut v: Vec<f64> = rec.column(idx).collect();
            v.sort_by(f64::total_cmp);
            let mean = v.iter().sum::<f64>() / v.len() as f64;
            let pct = |p: f64| v[((v.len() - 1) as f64 * p).round() as usize];
            println!(
                "  {name:<10} {mean:>8.1} {:>8.1} {:>8.1} {:>8.1} {:>8.1}",
                pct(0.5),
                pct(0.99),
                pct(0.999),
                v[v.len() - 1]
            );
        }
        let period_idx = rec.channel_index("period").expect("channel exists");
        let late = rec.column(period_idx).filter(|&p| p > 1.5 * target).count();
        println!("  periods > 1.5x target: {late}");
    }
}
