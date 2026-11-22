# The preview records at a fixed simulated frame rate into ffmpeg, with even sizes and BT.709

- Status: accepted
- Code: `tools/drive/src/app/video.rs` (`Recorder`, `find_ffmpeg`, `winget_ffmpeg`, `write_frames`, `CRF`)
- Issues: APE-352

## Context

`drive preview --video FILE` and `--frames DIR` record the preview's frames. Drawing a frame can take longer than its share of real time, and the video must still play at real speed.

## Decision

- Frames are taken at a fixed simulated rate (`--fps`, 60 by default) in lockstep with physics (see `shared-repeatable-lockstep.md`), piped raw into ffmpeg for an H.264 MP4 or written as numbered PNGs, on a writer thread while the next frame is drawn. `--clip FROM,TO` keeps only that stretch of simulated time: a lap at 60 fps is thousands of frames (8 MB each at 1920x1080 as PNG).
- ffmpeg's filters crop to even sizes (x264 needs them) and convert to BT.709 limited range, as players assume for HD, tagged as such. CRF 18: visually lossless, about 1 MB per second of a lap at 1920x1080.
- ffmpeg is found in this order: `--ffmpeg`, `APEX_FFMPEG`, `ffmpeg.exe` on the PATH, then where `winget install Gyan.FFmpeg` puts it (`%LOCALAPPDATA%\Microsoft\WinGet\Links`, or a `Gyan.FFmpeg*` package's `*/bin`): a shell opened before the install has not got it on its PATH yet.
- ffmpeg is found and the folders made before the run, so a slip fails before it, not after.

## Consequences

A window with an odd width or height loses a pixel column or row in the video.
