//! Live telemetry plot: strip charts of the channels a running sim streams
//! (`drive`, `drive preview`; see `apex_core::telemetry::stream`).
//!
//!   telemetry-plot [CHANNEL ...] [options]
//!
//! With no channels: speed, steering_wheel, steering_torque, ffb_output,
//! lat_accel, rpm. `--list` prints the stream's channels. Channels come from
//! any lane of the stream: `drive` and `drive preview` also send the FFB
//! thread's own output every tick (`ffb_final`, after the soft lock and
//! column feel, and its parts `ffb_physics`, `ffb_soft_lock`, `ffb_column`;
//! see `apex_platform::ffb::tap_channels`), e.g.
//! `telemetry-plot ffb_output ffb_final ffb_soft_lock ffb_column`. The aero
//! (APE-212): `telemetry-plot ride_height_front ride_height_rear
//! downforce_front downforce_rear aero_balance drag`.
//!
//! Options: --port P        UDP port to listen on (default 47474)
//!          --window S      seconds of history shown (default 10)
//!          --size WxH      window size (default 1280x900)
//!          --seconds S     quit after S seconds
//!          --shot FILE     save a PNG of the last frame on quit
//!          --headless S    no window: listen S seconds, print what came
//!          --list          print the stream's channels and quit
//!
//! Keys: Space pauses the display (data keeps arriving), Esc quits.
//!
//! The plotter can start before or after the sim: the sim resends its
//! channel list every second, and a restarted sim starts a fresh plot.

mod plot;
mod store;

use apex_core::telemetry::stream::{self, Receiver};
use std::error::Error;
use std::path::PathBuf;
use std::time::{Duration, Instant};
use store::Streams;

type AnyResult<T> = Result<T, Box<dyn Error + Send + Sync>>;

const DEFAULT_CHANNELS: [&str; 6] = ["speed", "steering_wheel", "steering_torque", "ffb_output", "lat_accel", "rpm"];

#[derive(Debug, Clone)]
struct Args {
    channels: Vec<String>,
    port: u16,
    window: f64,
    size: (u32, u32),
    seconds: Option<f64>,
    shot: Option<PathBuf>,
    headless: Option<f64>,
    list: bool,
}

fn parse(args: &[String]) -> AnyResult<Args> {
    let mut a = Args {
        channels: Vec::new(),
        port: stream::DEFAULT_PORT,
        window: 10.0,
        size: (1280, 900),
        seconds: None,
        shot: None,
        headless: None,
        list: false,
    };
    let mut it = args.iter();
    while let Some(arg) = it.next() {
        let mut value = |what: &str| it.next().ok_or_else(|| format!("{arg} needs {what}"));
        match arg.as_str() {
            "--port" => a.port = value("a port")?.parse()?,
            "--window" => a.window = value("seconds")?.parse()?,
            "--seconds" => a.seconds = Some(value("seconds")?.parse()?),
            "--headless" => a.headless = Some(value("seconds")?.parse()?),
            "--shot" => a.shot = Some(PathBuf::from(value("a file")?)),
            "--size" => {
                let v = value("WxH")?;
                let (w, h) = v.split_once('x').ok_or("--size needs WxH, e.g. 1920x1080")?;
                a.size = (w.parse()?, h.parse()?);
            }
            "--list" => a.list = true,
            other if !other.starts_with("--") => a.channels.push(other.to_string()),
            other => return Err(format!("unknown argument {other:?} (see source header for usage)").into()),
        }
    }
    if a.window.is_nan() || a.window <= 0.0 {
        return Err("--window must be positive".into());
    }
    if a.channels.is_empty() {
        a.channels = DEFAULT_CHANNELS.iter().map(|s| s.to_string()).collect();
    }
    Ok(a)
}

/// (lane, channel) of the wanted channels in the current stream; unknown
/// names are reported once per stream (once lane 0 is known: other lanes
/// may still be on their way).
fn select(streams: &Streams, wanted: &[String], warned: &mut Option<u32>) -> Vec<(usize, usize)> {
    let (found, missing): (Vec<_>, Vec<_>) = wanted.iter().map(|n| (n, streams.find(n))).partition(|(_, i)| i.is_some());
    let session = streams.primary().session();
    if !missing.is_empty() && *warned != session && session.is_some() {
        *warned = session;
        let names: Vec<&str> = missing.iter().map(|(n, _)| n.as_str()).collect();
        eprintln!("not in this stream: {} (--list shows what is)", names.join(", "));
    }
    found.into_iter().filter_map(|(_, i)| i).collect()
}

fn print_channels(streams: &Streams) {
    for (lane, store) in streams.lanes().iter().enumerate().filter(|(_, s)| s.session().is_some()) {
        println!("lane {lane}: {} channels at {:.0} Hz:", store.channels().len(), store.rate_hz());
        for c in store.channels() {
            println!("  {} [{}]", c.name, c.unit);
        }
    }
}

/// Interval between consecutive rows of a time channel [ms]: p50, p99, max
/// and how many intervals (rows dropped in between are skipped).
fn intervals_ms(store: &store::Store, channel: usize) -> Option<(f64, f64, f64, usize)> {
    let samples: Vec<(u64, f64)> = store.samples(channel).collect();
    let mut d: Vec<f64> = samples.windows(2).filter(|w| w[1].0 == w[0].0 + 1).map(|w| (w[1].1 - w[0].1) * 1e3).collect();
    if d.is_empty() {
        return None;
    }
    d.sort_by(f64::total_cmp);
    let q = |p: f64| d[((d.len() - 1) as f64 * p).round() as usize];
    Some((q(0.5), q(0.99), q(1.0), d.len()))
}

/// Listen without a window and report: a device-free check of the stream.
fn headless(args: &Args, seconds: f64) -> AnyResult<()> {
    let mut rx = Receiver::bind(args.port)?;
    let mut streams = Streams::new(seconds.max(args.window));
    println!("listening on {} for {seconds} s", rx.local_addr()?);
    let start = Instant::now();
    // Arrival times of the first and the latest row.
    let mut arrivals: Option<(Instant, Instant)> = None;
    while start.elapsed().as_secs_f64() < seconds {
        for m in rx.wait(Duration::from_millis(50)) {
            let before = streams.primary().received;
            streams.ingest(m);
            if streams.primary().received > before {
                let now = Instant::now();
                arrivals = Some((arrivals.map_or(now, |a| a.0), now));
            }
        }
        // Wait a little for the other lanes' schemas (sent together).
        if args.list && streams.primary().session().is_some() && start.elapsed().as_secs_f64() > 1.5 {
            print_channels(&streams);
            return Ok(());
        }
    }
    let store = streams.primary();
    let Some(session) = store.session() else {
        println!("nothing received (is a sim running with streaming on?)");
        return Ok(());
    };
    let span = arrivals.map_or(0.0, |(first, last)| (last - first).as_secs_f64());
    let total = store.received + store.lost;
    println!(
        "stream {session:08x}: {} channels at {:.0} Hz; {} rows in {:.1} s ({:.0} rows/s), {} lost ({:.3} %), {} before the schema",
        store.channels().len(),
        store.rate_hz(),
        store.received,
        span,
        store.received as f64 / span.max(1e-9),
        store.lost,
        if total > 0 { 100.0 * store.lost as f64 / total as f64 } else { 0.0 },
        store.unidentified,
    );
    for (lane, st) in streams.lanes().iter().enumerate().skip(1).filter(|(_, s)| s.session().is_some()) {
        let total = st.received + st.lost;
        println!(
            "  lane {lane}: {} channels at {:.0} Hz; {} rows, {} lost ({:.3} %), {} before the schema",
            st.channels().len(),
            st.rate_hz(),
            st.received,
            st.lost,
            if total > 0 { 100.0 * st.lost as f64 / total as f64 } else { 0.0 },
            st.unidentified,
        );
        if let Some((p50, p99, max, n)) = st.channel_index("ffb_time").and_then(|c| intervals_ms(st, c)) {
            println!("  lane {lane}: FFB tick interval p50 {p50:.3} ms, p99 {p99:.3} ms, max {max:.3} ms ({n} intervals)");
        }
    }
    let mut warned = None;
    for (lane, i) in select(&streams, &args.channels, &mut warned) {
        let store = streams.lane(lane).expect("selected lanes exist");
        let c = &store.channels()[i];
        let (lo, hi) = store.range(i).unwrap_or((f64::NAN, f64::NAN));
        println!(
            "  {:<16} [{}] min {}, max {}, last {}",
            c.name,
            c.unit,
            plot::format_value(lo),
            plot::format_value(hi),
            store.latest(i).map_or("-".into(), plot::format_value)
        );
    }
    Ok(())
}

#[cfg(not(windows))]
fn windowed(_: &Args) -> AnyResult<()> {
    Err("the plot window needs Windows (Direct3D 12); use --headless".into())
}

#[cfg(windows)]
fn windowed(args: &Args) -> AnyResult<()> {
    use apex_core::math::{Quat, Vec3};
    use apex_platform::window::{Window, keys};
    use apex_render::{Camera, Overlay, RenderOptions, Renderer, Scene, encode_png};

    let mut rx = Receiver::bind(args.port)?;
    let listening = rx.local_addr()?.to_string();
    let mut window = Window::new("apex-sim telemetry", args.size.0, args.size.1)?;
    let (w, h) = window.client_size();
    let mut renderer = Renderer::new(window.hwnd(), w, h, &RenderOptions { msaa_samples: 1, shadows: false, ambient_occlusion: false, auto_exposure: false, ..RenderOptions::default() })?;
    let mut store = Streams::new(args.window);
    // While paused the display shows this copy; the live store keeps up.
    let mut frozen: Option<Streams> = None;
    let mut overlay = Overlay::new();
    let mut warned = None;
    let start = Instant::now();
    // The overlay covers the window; the 3D pass draws nothing visible.
    let camera = Camera { position: Vec3::new(0.0, 0.0, 1.0), orientation: Quat::IDENTITY, vertical_fov: 1.0 };
    println!("listening on {listening}; Space pauses, Esc quits");
    'frames: loop {
        if !window.pump() || args.seconds.is_some_and(|s| start.elapsed().as_secs_f64() >= s) {
            break;
        }
        for key in window.take_keys() {
            match key {
                keys::ESCAPE => break 'frames,
                keys::SPACE => frozen = if frozen.is_some() { None } else { Some(store.clone()) },
                keys::F11 => window.toggle_fullscreen()?,
                _ => {}
            }
        }
        if let Some((w, h)) = window.take_resize() {
            renderer.resize(w, h)?;
        }
        renderer.wait_for_frame();
        let had_session = store.session();
        for m in rx.poll() {
            store.ingest(m);
        }
        if args.list && store.session().is_some() && had_session != store.session() {
            print_channels(&store);
        }
        let shown = frozen.as_ref().unwrap_or(&store);
        let selected = select(shown, &args.channels, &mut warned);
        let (w, h) = renderer.size();
        overlay.clear();
        plot::draw(
            &mut overlay,
            shown,
            &selected,
            plot::Status { listening: &listening, paused: frozen.is_some() },
            w as f32,
            h as f32,
        );
        renderer.render(&Scene { camera, boxes: &[], meshes: &[], paved_ground: true, screens: &[], overlay: &overlay, shadow_focus: None, effects: Default::default() })?;
    }
    if let Some(path) = &args.shot {
        // One more frame, read back.
        renderer.request_screenshot();
        renderer.render(&Scene { camera, boxes: &[], meshes: &[], paved_ground: true, screens: &[], overlay: &overlay, shadow_focus: None, effects: Default::default() })?;
        let mut tries = 0;
        let img = loop {
            if let Some(img) = renderer.take_screenshot()? {
                break img;
            }
            tries += 1;
            if tries > 10 {
                return Err("screenshot did not arrive".into());
            }
            renderer.render(&Scene { camera, boxes: &[], meshes: &[], paved_ground: true, screens: &[], overlay: &overlay, shadow_focus: None, effects: Default::default() })?;
        };
        std::fs::write(path, encode_png(img.width, img.height, &img.rgba))?;
        println!("screenshot: {} ({}x{})", path.display(), img.width, img.height);
    }
    let primary = store.primary();
    println!(
        "{} rows received, {} lost{}",
        primary.received,
        primary.lost,
        primary.session().map_or(String::new(), |s| format!(" (stream {s:08x}, {} channels)", primary.channels().len()))
    );
    for (lane, st) in store.lanes().iter().enumerate().skip(1).filter(|(_, s)| s.session().is_some()) {
        println!("lane {lane}: {} rows received, {} lost ({} channels)", st.received, st.lost, st.channels().len());
    }
    Ok(())
}

fn main() -> std::process::ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let result = parse(&args).and_then(|a| match a.headless {
        Some(s) => headless(&a, s),
        None if a.list => headless(&a, 3600.0),
        None => windowed(&a),
    });
    match result {
        Ok(()) => std::process::ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("telemetry-plot: {e}");
            std::process::ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(s: &str) -> AnyResult<Args> {
        parse(&s.split_whitespace().map(String::from).collect::<Vec<_>>())
    }

    #[test]
    fn parses_channels_and_options() {
        let a = args("rpm speed --port 5000 --window 4 --size 800x600").unwrap();
        assert_eq!(a.channels, ["rpm", "speed"]);
        assert_eq!((a.port, a.window, a.size), (5000, 4.0, (800, 600)));
        assert_eq!(args("").unwrap().channels.len(), DEFAULT_CHANNELS.len());
        assert!(args("--window 0").is_err());
        assert!(args("--bogus").is_err());
        assert!(args("--port").is_err());
    }
}
