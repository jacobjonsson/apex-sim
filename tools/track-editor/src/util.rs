//! Small helpers: ISO 8601 times from `SystemTime` (no date crate), file
//! modification times as milliseconds, and writes that never leave a
//! half-written file for a watcher to read.

use std::path::Path;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

/// `2026-11-18T21:04:05Z`: a time in UTC to the second.
pub fn iso_utc(t: SystemTime) -> String {
    let secs = t.duration_since(UNIX_EPOCH).unwrap_or(Duration::ZERO).as_secs();
    let (days, rem) = (secs / 86_400, secs % 86_400);
    let (y, m, d) = civil_from_days(days as i64);
    format!("{y:04}-{m:02}-{d:02}T{:02}:{:02}:{:02}Z", rem / 3600, rem % 3600 / 60, rem % 60)
}

/// Now, as [`iso_utc`].
pub fn now_iso() -> String {
    iso_utc(SystemTime::now())
}

/// The proleptic Gregorian date of a day count from 1970-01-01 (Howard
/// Hinnant's `civil_from_days`).
fn civil_from_days(z: i64) -> (i64, u32, u32) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (if m <= 2 { y + 1 } else { y }, m, d)
}

/// A file's modification time in milliseconds since 1970, None when it is
/// not there.
pub fn mtime_ms(path: &Path) -> Option<u64> {
    let m = std::fs::metadata(path).ok()?.modified().ok()?;
    Some(m.duration_since(UNIX_EPOCH).ok()?.as_millis() as u64)
}

/// One line to stdout (`outln!`). When stdout is a closed pipe (`track-editor
/// kerbs zandvoort | head`), the process ends quietly with success instead
/// of `println!`'s panic; another write error ends it with a message.
pub fn out_line(args: std::fmt::Arguments) {
    use std::io::Write as _;
    let mut out = std::io::stdout().lock();
    let r = out.write_fmt(args).and_then(|()| out.write_all(b"\n")).and_then(|()| out.flush());
    if let Err(e) = r {
        quit_on(&e);
    }
}

/// End the process for a write error on stdout: quietly (0) for a closed
/// pipe, else with the error (1).
fn quit_on(e: &std::io::Error) -> ! {
    if e.kind() == std::io::ErrorKind::BrokenPipe {
        std::process::exit(0);
    }
    eprintln!("track-editor: stdout: {e}");
    std::process::exit(1);
}

/// Write a file whole: to a temporary name beside it, then renamed over
/// it, so a reader sees the old text or the new, never half. Creates the
/// folder.
pub fn write_atomic(path: &Path, bytes: &[u8]) -> Result<(), String> {
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    let tmp = path.with_extension(format!("tmp{}", std::process::id()));
    std::fs::write(&tmp, bytes).map_err(|e| format!("{}: {e}", tmp.display()))?;
    std::fs::rename(&tmp, path).map_err(|e| {
        let _ = std::fs::remove_file(&tmp);
        format!("{}: {e}", path.display())
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn iso_times_in_utc() {
        assert_eq!(iso_utc(UNIX_EPOCH), "1970-01-01T00:00:00Z");
        // 2026-11-18 21:04:05 UTC.
        assert_eq!(iso_utc(UNIX_EPOCH + Duration::from_secs(1_795_035_845)), "2026-11-18T21:04:05Z");
        // A leap day and the turn of a century.
        assert_eq!(iso_utc(UNIX_EPOCH + Duration::from_secs(951_782_400)), "2000-02-29T00:00:00Z");
        assert_eq!(iso_utc(UNIX_EPOCH + Duration::from_secs(4_107_542_399)), "2100-02-28T23:59:59Z");
    }

    #[test]
    fn atomic_writes_replace_the_file() {
        let dir = std::env::temp_dir().join(format!("track-editor-util-{}", std::process::id()));
        let p = dir.join("a").join("f.txt");
        write_atomic(&p, b"one").unwrap();
        write_atomic(&p, b"two").unwrap();
        assert_eq!(std::fs::read(&p).unwrap(), b"two");
        assert!(mtime_ms(&p).is_some() && mtime_ms(&dir.join("none")).is_none());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
