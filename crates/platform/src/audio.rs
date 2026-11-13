//! Audio output: a WASAPI shared-mode stream on its own thread.
//!
//! The caller hands over a render callback; the audio thread asks it for
//! interleaved stereo `f32` samples whenever the device's buffer has room
//! (event driven, ~10 ms periods). The stream format is always 48 kHz-ish
//! stereo float as requested: Windows converts to the device's mix format.
//!
//! The callback runs on the audio thread at "Pro Audio" MMCSS priority. It
//! must not block: read shared state with `try_lock` or atomics and keep the
//! last value when it is busy.

use std::fmt;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc;
use std::thread::{self, JoinHandle};

use windows::Win32::Foundation::{CloseHandle, HANDLE, WAIT_OBJECT_0};
use windows::Win32::Media::Audio::{
    AUDCLNT_SHAREMODE_SHARED, AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM, AUDCLNT_STREAMFLAGS_EVENTCALLBACK,
    AUDCLNT_STREAMFLAGS_SRC_DEFAULT_QUALITY, IAudioClient, IAudioRenderClient, IMMDeviceEnumerator, MMDeviceEnumerator,
    WAVEFORMATEX, eConsole, eRender,
};
use windows::Win32::System::Com::{CLSCTX_ALL, COINIT_MULTITHREADED, CoCreateInstance, CoInitializeEx, CoUninitialize};
use windows::Win32::System::Threading::{AvSetMmThreadCharacteristicsW, CreateEventW, WaitForSingleObject};
use windows::core::{PCWSTR, w};

/// `WAVE_FORMAT_IEEE_FLOAT`.
const WAVE_FORMAT_IEEE_FLOAT: u16 = 3;
/// Requested device buffer [100 ns units]: 20 ms.
const BUFFER_DURATION: i64 = 200_000;
const CHANNELS: u16 = 2;

#[derive(Debug, Clone)]
pub struct AudioError(pub String);

impl fmt::Display for AudioError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "audio: {}", self.0)
    }
}

impl std::error::Error for AudioError {}

impl From<windows::core::Error> for AudioError {
    fn from(e: windows::core::Error) -> Self {
        Self(e.to_string())
    }
}

/// Counters from the audio thread.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct AudioStats {
    /// Callback invocations.
    pub blocks: u64,
    /// Sample frames rendered.
    pub frames: u64,
    /// Wake-ups that found the device buffer already empty (likely clicks).
    pub underruns: u64,
}

#[derive(Debug, Default)]
struct Counters {
    blocks: AtomicU64,
    frames: AtomicU64,
    underruns: AtomicU64,
}

/// A running output stream; stops and joins its thread when dropped.
#[derive(Debug)]
pub struct AudioOutput {
    stop: Arc<AtomicBool>,
    counters: Arc<Counters>,
    thread: Option<JoinHandle<()>>,
    sample_rate: u32,
    buffer_frames: u32,
}

impl AudioOutput {
    /// Open the default output device and start calling `render` with
    /// interleaved stereo buffers at `sample_rate`.
    pub fn start(sample_rate: u32, render: impl FnMut(&mut [f32]) + Send + 'static) -> Result<Self, AudioError> {
        let stop = Arc::new(AtomicBool::new(false));
        let counters = Arc::new(Counters::default());
        let (tx, rx) = mpsc::channel();
        let thread = {
            let (stop, counters) = (Arc::clone(&stop), Arc::clone(&counters));
            thread::Builder::new()
                .name("audio".into())
                .spawn(move || run(sample_rate, render, &stop, &counters, &tx))
                .map_err(|e| AudioError(e.to_string()))?
        };
        match rx.recv() {
            Ok(Ok(buffer_frames)) => Ok(Self { stop, counters, thread: Some(thread), sample_rate, buffer_frames }),
            Ok(Err(e)) => {
                let _ = thread.join();
                Err(e)
            }
            Err(_) => {
                let _ = thread.join();
                Err(AudioError("audio thread exited during start-up".into()))
            }
        }
    }

    pub fn sample_rate(&self) -> u32 {
        self.sample_rate
    }

    /// Device buffer size [frames].
    pub fn buffer_frames(&self) -> u32 {
        self.buffer_frames
    }

    pub fn stats(&self) -> AudioStats {
        AudioStats {
            blocks: self.counters.blocks.load(Ordering::Relaxed),
            frames: self.counters.frames.load(Ordering::Relaxed),
            underruns: self.counters.underruns.load(Ordering::Relaxed),
        }
    }
}

impl Drop for AudioOutput {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

/// Owns the event handle and COM for the thread's lifetime.
struct ThreadResources {
    event: HANDLE,
    com: bool,
}

impl Drop for ThreadResources {
    fn drop(&mut self) {
        // SAFETY: the handle (if any) was created by this thread and is
        // closed once; CoUninitialize pairs with a successful CoInitializeEx
        // on this same thread.
        unsafe {
            if !self.event.is_invalid() {
                let _ = CloseHandle(self.event);
            }
            if self.com {
                CoUninitialize();
            }
        }
    }
}

fn run(
    sample_rate: u32,
    mut render: impl FnMut(&mut [f32]),
    stop: &AtomicBool,
    counters: &Counters,
    started: &mpsc::Sender<Result<u32, AudioError>>,
) {
    let mut res = ThreadResources { event: HANDLE::default(), com: false };
    let setup = (|| -> Result<(IAudioClient, IAudioRenderClient, u32), AudioError> {
        // SAFETY: COM is initialised for this thread only and released in
        // ThreadResources::drop. Every interface call below goes through the
        // `windows` crate's checked wrappers on interfaces it returned.
        unsafe {
            CoInitializeEx(None, COINIT_MULTITHREADED).ok()?;
            res.com = true;
            let enumerator: IMMDeviceEnumerator = CoCreateInstance(&MMDeviceEnumerator, None, CLSCTX_ALL)?;
            let device = enumerator.GetDefaultAudioEndpoint(eRender, eConsole)?;
            let client: IAudioClient = device.Activate(CLSCTX_ALL, None)?;
            let block_align = CHANNELS * 4;
            let format = WAVEFORMATEX {
                wFormatTag: WAVE_FORMAT_IEEE_FLOAT,
                nChannels: CHANNELS,
                nSamplesPerSec: sample_rate,
                nAvgBytesPerSec: sample_rate * u32::from(block_align),
                nBlockAlign: block_align,
                wBitsPerSample: 32,
                cbSize: 0,
            };
            let flags = AUDCLNT_STREAMFLAGS_EVENTCALLBACK | AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM | AUDCLNT_STREAMFLAGS_SRC_DEFAULT_QUALITY;
            client.Initialize(AUDCLNT_SHAREMODE_SHARED, flags, BUFFER_DURATION, 0, &format, None)?;
            res.event = CreateEventW(None, false, false, PCWSTR::null())?;
            client.SetEventHandle(res.event)?;
            let buffer_frames = client.GetBufferSize()?;
            let render_client: IAudioRenderClient = client.GetService()?;
            // Pro-audio scheduling; best effort.
            let mut task = 0u32;
            let _ = AvSetMmThreadCharacteristicsW(w!("Pro Audio"), &mut task);
            Ok((client, render_client, buffer_frames))
        }
    })();
    let (client, render_client, buffer_frames) = match setup {
        Ok(v) => v,
        Err(e) => {
            let _ = started.send(Err(e));
            return;
        }
    };

    let mut fill = |avail: u32| -> Result<(), AudioError> {
        if avail == 0 {
            return Ok(());
        }
        // SAFETY: GetBuffer returns a writable buffer of `avail` frames of
        // the format we initialised (2 x f32, 4-byte aligned), valid until
        // ReleaseBuffer; the slice does not outlive this block.
        unsafe {
            let ptr = render_client.GetBuffer(avail)?;
            let samples = std::slice::from_raw_parts_mut(ptr.cast::<f32>(), avail as usize * usize::from(CHANNELS));
            render(samples);
            render_client.ReleaseBuffer(avail, 0)?;
        }
        counters.blocks.fetch_add(1, Ordering::Relaxed);
        counters.frames.fetch_add(u64::from(avail), Ordering::Relaxed);
        Ok(())
    };

    // Prime the whole buffer, then start.
    // SAFETY: `client` is the initialised IAudioClient from above.
    let primed = fill(buffer_frames).and_then(|()| unsafe { client.Start() }.map_err(AudioError::from));
    if let Err(e) = primed {
        let _ = started.send(Err(e));
        return;
    }
    let _ = started.send(Ok(buffer_frames));

    while !stop.load(Ordering::Relaxed) {
        // SAFETY: valid event handle owned by `res`.
        let woke = unsafe { WaitForSingleObject(res.event, 100) };
        if woke != WAIT_OBJECT_0 {
            continue;
        }
        // SAFETY: initialised client.
        let padding = match unsafe { client.GetCurrentPadding() } {
            Ok(p) => p,
            Err(e) => {
                eprintln!("audio: {e}; stopping sound");
                break;
            }
        };
        if padding == 0 {
            counters.underruns.fetch_add(1, Ordering::Relaxed);
        }
        if let Err(e) = fill(buffer_frames.saturating_sub(padding)) {
            eprintln!("{e}; stopping sound");
            break;
        }
    }
    // SAFETY: initialised client; stopping twice or after an error is harmless.
    unsafe {
        let _ = client.Stop();
    }
}
