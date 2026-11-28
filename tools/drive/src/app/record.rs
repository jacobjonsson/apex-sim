use std::path::PathBuf;

pub(crate) const DEFAULT_FPS: u32 = 60;

#[derive(Debug, Clone, Default, PartialEq)]
pub(crate) struct Record {
    pub(crate) video: Option<PathBuf>,
    pub(crate) frames: Option<PathBuf>,
    pub(crate) fps: Option<u32>,
    pub(crate) clip: Option<(f64, f64)>,
    pub(crate) ffmpeg: Option<PathBuf>,
}

impl Record {
    pub(crate) fn on(&self) -> bool {
        self.video.is_some() || self.frames.is_some()
    }

    pub(crate) fn fps(&self) -> u32 {
        self.fps.unwrap_or(DEFAULT_FPS)
    }

    pub(crate) fn wants(&self, t: f64) -> bool {
        self.clip.is_none_or(|(from, to)| t >= from - 1e-9 && t <= to + 1e-9)
    }

    pub(crate) fn past(&self, t: f64) -> bool {
        self.clip.is_some_and(|(_, to)| t > to + 1e-9)
    }
}
