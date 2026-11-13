//! Live telemetry plot: strip charts of the channels a running sim streams
//! (`drive`, `drive preview`; see `apex_core::telemetry::stream`).
//!
//!   telemetry-plot [CHANNEL ...] [options]
//!
//! With no channels: speed, steering_wheel, steering_torque, ffb_output,
//! lat_accel, rpm. `--list` prints the stream's channels.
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
use store::Store;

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

/// Indices of the wanted channels in the current stream; unknown names are
/// reported once per stream.
fn select(store: &Store, wanted: &[String], warned: &mut Option<u32>) -> Vec<usize> {
    let (found, missing): (Vec<_>, Vec<_>) = wanted.iter().map(|n| (n, store.channel_index(n))).partition(|(_, i)| i.is_some());
    if !missing.is_empty() && *warned != store.session() && store.session().is_some() {
        *warned = store.session();
        let names: Vec<&str> = missing.iter().map(|(n, _)| n.as_str()).collect();
        eprintln!("not in this stream: {} (--list shows what is)", names.join(", "));
    }
    found.into_iter().filter_map(|(_, i)| i).collect()
}

fn print_channels(store: &Store) {
    println!("{} channels at {:.0} Hz:", store.channels().len(), store.rate_hz());
    for c in store.channels() {
        println!("  {} [{}]", c.name, c.unit);
    }
}

/// Listen without a window and report: a device-free check of the stream.
fn headless(args: &Args, seconds: f64) -> AnyResult<()> {
    let mut rx = Receiver::bind(args.port)?;
    let mut store = Store::new(seconds.max(args.window));
    println!("listening on {} for {seconds} s", rx.local_addr()?);
    let start = Instant::now();
    // Arrival times of the first and the latest row.
    let mut arrivals: Option<(Instant, Instant)> = None;
    while start.elapsed().as_secs_f64() < seconds {
        for m in rx.wait(Duration::from_millis(50)) {
            let before = store.received;
            store.ingest(m);
            if store.received > before {
                let now = Instant::now();
                arrivals = Some((arrivals.map_or(now, |a| a.0), now));
            }
        }
        if args.list && store.session().is_some() {
            print_channels(&store);
            return Ok(());
        }
    }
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
    let mut warned = None;
    for i in select(&store, &args.channels, &mut warned) {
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
    let mut renderer = Renderer::new(window.hwnd(), w, h, &RenderOptions { msaa_samples: 1 })?;
    let mut store = Store::new(args.window);
    // While paused the display shows this copy; the live store keeps up.
    let mut frozen: Option<Store> = None;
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
        renderer.render(&Scene { camera, boxes: &[], paved_ground: true, screens: &[], overlay: &overlay })?;
    }
    if let Some(path) = &args.shot {
        // One more frame, read back.
        renderer.request_screenshot();
        renderer.render(&Scene { camera, boxes: &[], paved_ground: true, screens: &[], overlay: &overlay })?;
        let mut tries = 0;
        let img = loop {
            if let Some(img) = renderer.take_screenshot()? {
                break img;
            }
            tries += 1;
            if tries > 10 {
                return Err("screenshot did not arrive".into());
            }
            renderer.render(&Scene { camera, boxes: &[], paved_ground: true, screens: &[], overlay: &overlay })?;
        };
        std::fs::write(path, encode_png(img.width, img.height, &img.rgba))?;
        println!("screenshot: {} ({}x{})", path.display(), img.width, img.height);
    }
    println!(
        "{} rows received, {} lost{}",
        store.received,
        store.lost,
        store.session().map_or(String::new(), |s| format!(" (stream {s:08x}, {} channels)", store.channels().len()))
    );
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
