//! `drive preview --video FILE` and `--frames DIR` (APE-352): the
//! preview's frames at a fixed simulated rate (`--fps`, in lockstep with
//! physics), piped raw into ffmpeg for an MP4 or written as numbered
//! PNGs, so the video plays at real speed however slowly it was drawn.
//! `--clip FROM,TO` keeps only that stretch of simulated time: a lap at
//! 60 fps is thousands of frames (8 MB each at 1920x1080 as PNG).

use apex_render::{Screenshot, encode_png};
use std::env;
use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::mpsc::{Receiver, SyncSender, sync_channel};
use std::thread::{self, JoinHandle};
use std::time::Instant;
use super::AnyResult;

/// Frames per simulated second without `--fps`.
pub(crate) const DEFAULT_FPS: u32 = 60;
/// Names ffmpeg when `--ffmpeg` does not.
pub(crate) const FFMPEG_ENV: &str = "APEX_FFMPEG";
/// x264's constant rate factor: visually lossless, about 1 MB per
/// second of a lap at 1920x1080.
const CRF: &str = "18";
/// Frames waiting for the writer (8 MB each at 1920x1080).
const QUEUE: usize = 8;

/// What to record, from the command line.
#[derive(Debug, Clone, Default, PartialEq)]
pub(crate) struct Record {
    /// `--video FILE`: an H.264 MP4 made by ffmpeg.
    pub(crate) video: Option<PathBuf>,
    /// `--frames DIR`: the frames as `frame_000000.png` ...
    pub(crate) frames: Option<PathBuf>,
    /// `--fps N`: frames per simulated second (None: [`DEFAULT_FPS`]).
    pub(crate) fps: Option<u32>,
    /// `--clip FROM,TO`: only the frames from FROM to TO seconds of
    /// simulated time into the run; the run ends at TO.
    pub(crate) clip: Option<(f64, f64)>,
    /// `--ffmpeg PATH`: ffmpeg's executable.
    pub(crate) ffmpeg: Option<PathBuf>,
}

impl Record {
    /// Whether anything is recorded.
    pub(crate) fn on(&self) -> bool {
        self.video.is_some() || self.frames.is_some()
    }

    pub(crate) fn fps(&self) -> u32 {
        self.fps.unwrap_or(DEFAULT_FPS)
    }

    /// Whether the frame at `t` [s of simulated time] is recorded.
    pub(crate) fn wants(&self, t: f64) -> bool {
        self.clip.is_none_or(|(from, to)| t >= from - 1e-9 && t <= to + 1e-9)
    }

    /// Whether the clip is over by `t`.
    pub(crate) fn past(&self, t: f64) -> bool {
        self.clip.is_some_and(|(_, to)| t > to + 1e-9)
    }
}

/// ffmpeg's executable: `given` (`--ffmpeg`), else `APEX_FFMPEG`, else
/// `ffmpeg.exe` on the PATH, else where `winget install Gyan.FFmpeg`
/// puts it (a shell opened before the install has not got it on its
/// PATH yet).
pub(crate) fn find_ffmpeg(given: Option<&Path>) -> AnyResult<PathBuf> {
    let named = given.map(Path::to_path_buf).or_else(|| env::var_os(FFMPEG_ENV).map(PathBuf::from));
    if let Some(p) = named {
        return if p.is_file() { Ok(p) } else { Err(format!("ffmpeg: no file {}", p.display()).into()) };
    }
    let on_path = env::var_os("PATH").into_iter().flat_map(|p| env::split_paths(&p).collect::<Vec<_>>()).map(|d| d.join("ffmpeg.exe"));
    let winget = env::var_os("LOCALAPPDATA").map(|d| Path::new(&d).join("Microsoft").join("WinGet")).map_or_else(Vec::new, |w| winget_ffmpeg(&w));
    on_path
        .chain(winget)
        .find(|p| p.is_file())
        .ok_or_else(|| format!("--video needs ffmpeg: not on the PATH (winget install Gyan.FFmpeg); give --ffmpeg PATH or set {FFMPEG_ENV}").into())
}

/// ffmpeg.exe in winget's folder `winget`: its links, or a Gyan.FFmpeg
/// package's `*/bin`.
fn winget_ffmpeg(winget: &Path) -> Vec<PathBuf> {
    let mut found = vec![winget.join("Links").join("ffmpeg.exe")];
    let dirs = |d: &Path| fs::read_dir(d).into_iter().flatten().flatten().map(|e| e.path()).collect::<Vec<_>>();
    for package in dirs(&winget.join("Packages")).into_iter().filter(|p| p.file_name().is_some_and(|n| n.to_string_lossy().starts_with("Gyan.FFmpeg"))) {
        found.extend(dirs(&package).into_iter().map(|build| build.join("bin").join("ffmpeg.exe")));
    }
    found
}

/// The recording under way: frames go to a writer thread (ffmpeg's
/// stdin, PNG files) while the next is drawn.
pub(crate) struct Recorder {
    record: Record,
    ffmpeg: Option<PathBuf>,
    tx: Option<SyncSender<Screenshot>>,
    writer: Option<JoinHandle<AnyResult<()>>>,
    /// The first frame's simulated time and size, and the last's time.
    first: Option<(f64, (u32, u32))>,
    last: f64,
    frames: u64,
    started: Option<Instant>,
}

impl Recorder {
    /// None when nothing is to be recorded. Finds ffmpeg and makes the
    /// folders now, so a slip fails before the run, not after it.
    pub(crate) fn new(record: &Record) -> AnyResult<Option<Self>> {
        if !record.on() {
            return Ok(None);
        }
        let ffmpeg = record.video.as_ref().map(|_| find_ffmpeg(record.ffmpeg.as_deref())).transpose()?;
        if let Some(dir) = &record.frames {
            fs::create_dir_all(dir)?;
        }
        if let Some(dir) = record.video.as_deref().and_then(Path::parent).filter(|d| !d.as_os_str().is_empty()) {
            fs::create_dir_all(dir)?;
        }
        let clip = record.clip.map_or("the whole run".to_string(), |(a, b)| format!("{a:.2} .. {b:.2} s of simulated time"));
        println!(
            "recording: {} fps of simulated time, {clip}{}{}",
            record.fps(),
            match (&record.video, &ffmpeg) {
                (Some(v), Some(f)) => format!(", video {} (ffmpeg {})", v.display(), f.display()),
                _ => String::new(),
            },
            record.frames.as_ref().map_or(String::new(), |d| format!(", PNG frames in {}", d.display()))
        );
        Ok(Some(Self { record: record.clone(), ffmpeg, tx: None, writer: None, first: None, last: 0.0, frames: 0, started: None }))
    }

    pub(crate) fn fps(&self) -> u32 {
        self.record.fps()
    }

    /// Whether the frame at `t` [s of simulated time] is recorded.
    pub(crate) fn wants(&self, t: f64) -> bool {
        self.record.wants(t)
    }

    /// Whether the clip is over by `t`: the run can stop.
    pub(crate) fn past(&self, t: f64) -> bool {
        self.record.past(t)
    }

    /// Frame `img`, drawn at `t` [s of simulated time].
    pub(crate) fn push(&mut self, t: f64, img: Screenshot) -> AnyResult<()> {
        let size = (img.width, img.height);
        match self.first {
            None => {
                let (tx, rx) = sync_channel(QUEUE);
                let (video, frames, fps) = (self.record.video.clone().zip(self.ffmpeg.clone()), self.record.frames.clone(), self.fps());
                self.writer = Some(thread::Builder::new().name("recording".into()).spawn(move || write_frames(&rx, size, fps, video, frames))?);
                self.tx = Some(tx);
                self.first = Some((t, size));
                self.started = Some(Instant::now());
            }
            Some((_, was)) if was != size => {
                return Err(format!("recording: the frame went from {}x{} to {}x{} (the window was resized)", was.0, was.1, size.0, size.1).into());
            }
            Some(_) => {}
        }
        self.frames += 1;
        self.last = t;
        if self.tx.as_ref().is_some_and(|tx| tx.send(img).is_err()) {
            // The writer stopped: its error says why.
            self.tx = None;
            return match self.writer.take().map(JoinHandle::join) {
                Some(Ok(Err(e))) => Err(e),
                _ => Err("recording: the writer stopped".into()),
            };
        }
        Ok(())
    }

    /// Close the video (waits for ffmpeg) and say what was recorded.
    pub(crate) fn finish(mut self) -> AnyResult<()> {
        drop(self.tx.take());
        if let Some(w) = self.writer.take() {
            w.join().map_err(|_| "recording thread panicked")??;
        }
        let wall = self.started.map_or(0.0, |s| s.elapsed().as_secs_f64());
        let Some((from, (w, h))) = self.first else {
            println!("recording: no frames (the clip is past the run's end?)");
            return Ok(());
        };
        println!(
            "recording: {} frames {w}x{h}, {from:.3} .. {:.3} s simulated, {:.2} s of video at {} fps; {:.1} s of wall time, {:.1} frames per second",
            self.frames,
            self.last,
            self.frames as f64 / f64::from(self.fps()),
            self.fps(),
            wall,
            self.frames as f64 / wall.max(1e-9)
        );
        if let Some(v) = &self.record.video {
            let mb = fs::metadata(v).map_or(0.0, |m| m.len() as f64 / 1e6);
            println!("recording: video {} ({mb:.1} MB)", v.display());
        }
        if let Some(d) = &self.record.frames {
            println!("recording: frames in {} (frame_000000.png ...)", d.display());
        }
        Ok(())
    }
}

/// The writer thread: each frame into ffmpeg (`video`: its executable
/// and the MP4) and as a PNG into `frames`.
fn write_frames(rx: &Receiver<Screenshot>, (w, h): (u32, u32), fps: u32, video: Option<(PathBuf, PathBuf)>, frames: Option<PathBuf>) -> AnyResult<()> {
    let mut ffmpeg = match &video {
        Some((out, exe)) => Some(
            Command::new(exe)
                .args(["-hide_banner", "-loglevel", "error", "-nostats", "-y"])
                .args(["-f", "rawvideo", "-pix_fmt", "rgba", "-s", &format!("{w}x{h}"), "-framerate", &fps.to_string(), "-i", "-"])
                // x264 wants even sizes; BT.709 as players assume for HD.
                .args(["-vf", "crop=trunc(iw/2)*2:trunc(ih/2)*2,scale=out_color_matrix=bt709:out_range=tv"])
                .args(["-c:v", "libx264", "-preset", "medium", "-crf", CRF, "-pix_fmt", "yuv420p"])
                .args(["-colorspace", "bt709", "-color_primaries", "bt709", "-color_trc", "bt709", "-color_range", "tv", "-movflags", "+faststart"])
                .arg(out)
                .stdin(Stdio::piped())
                .stdout(Stdio::null())
                .spawn()
                .map_err(|e| format!("starting ffmpeg ({}): {e}", exe.display()))?,
        ),
        None => None,
    };
    let mut stdin = ffmpeg.as_mut().and_then(|c| c.stdin.take());
    for (n, img) in rx.iter().enumerate() {
        if let Some(dir) = &frames {
            fs::write(dir.join(format!("frame_{n:06}.png")), encode_png(img.width, img.height, &img.rgba))?;
        }
        if let Some(s) = &mut stdin {
            s.write_all(&img.rgba).map_err(|e| format!("ffmpeg stopped taking frames: {e}"))?;
        }
    }
    // Closing its input ends the video.
    drop(stdin);
    if let Some(mut c) = ffmpeg {
        let status = c.wait()?;
        if !status.success() {
            return Err(format!("ffmpeg failed ({status})").into());
        }
    }
    Ok(())
}
