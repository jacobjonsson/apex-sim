//! `cargo xtask dxc`: the pinned DirectX Shader Compiler that
//! apex-render's build.rs compiles the shaders with (APE-404).
//!
//! The pin is crates/render/dxc.toml (release, archive, URL, size,
//! SHA-256, licence). `cargo xtask dxc` says where the compiler is
//! looked for and whether it is there; `fetch --dry-run` lists the
//! download without fetching; `fetch` asks, downloads it with curl,
//! checks size and SHA-256, and unpacks it with the system's `tar` into
//! `%LOCALAPPDATA%\apex-sim\dxc\<version>` (shared by every checkout and
//! worktree; `APEX_DXC_DIR` overrides the directory, as in build.rs).
//! Downloading needs the user's OK in chat first (CLAUDE.md); `--yes`
//! skips the question once it is given.

use serde::Deserialize;
use std::io::{BufRead, Write};
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode};

const PIN: &str = "crates/render/dxc.toml";

const USAGE: &str = "usage: cargo xtask dxc [fetch [--dry-run] [--force] [--yes]]

  (no task)   the pinned DXC release and whether it is installed
  fetch       download the pinned release (asks first), check its size and
              SHA-256, unpack it into the shared directory
    --dry-run list the download (file, URL, size, SHA-256, licence); fetch nothing
    --force   download again even if it is installed
    --yes     do not ask (only after the download was OKed)

The pin: crates/render/dxc.toml. Installed into
%LOCALAPPDATA%\\apex-sim\\dxc\\<version> unless APEX_DXC_DIR names the
directory (holding bin\\x64\\dxc.exe), as apex-render's build.rs looks.";

/// crates/render/dxc.toml.
#[derive(Debug, Deserialize)]
struct Pin {
    version: String,
    file: String,
    url: String,
    bytes: u64,
    sha256: String,
    page: String,
    licence: String,
    files: Vec<String>,
}

#[derive(Debug, Default)]
struct Options {
    fetch: bool,
    dry_run: bool,
    force: bool,
    yes: bool,
}

pub fn main(args: &[String]) -> ExitCode {
    let mut o = Options::default();
    for (i, a) in args.iter().enumerate() {
        match a.as_str() {
            "fetch" if i == 0 => o.fetch = true,
            "--dry-run" if o.fetch => o.dry_run = true,
            "--force" if o.fetch => o.force = true,
            "--yes" | "-y" if o.fetch => o.yes = true,
            "--help" | "-h" => {
                println!("{USAGE}");
                return ExitCode::SUCCESS;
            }
            other => {
                eprintln!("xtask dxc: unknown argument {other}\n\n{USAGE}");
                return ExitCode::from(2);
            }
        }
    }
    let result = read_pin().and_then(|pin| if o.fetch { fetch(&pin, &o) } else { status(&pin) });
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("xtask dxc: {e}");
            ExitCode::FAILURE
        }
    }
}

fn read_pin() -> Result<Pin, String> {
    let text = std::fs::read_to_string(PIN).map_err(|e| format!("{PIN}: {e} (run from the repository's root)"))?;
    toml::from_str(&text).map_err(|e| format!("{PIN}: {e}"))
}

/// Where the pinned release goes: `APEX_DXC_DIR`, else
/// `%LOCALAPPDATA%\apex-sim\dxc\<version>`. The same rule as build.rs.
fn install_dir(version: &str) -> Result<PathBuf, String> {
    if let Some(d) = std::env::var_os("APEX_DXC_DIR").filter(|d| !d.is_empty()) {
        return Ok(PathBuf::from(d));
    }
    let local = std::env::var_os("LOCALAPPDATA").filter(|d| !d.is_empty()).ok_or("LOCALAPPDATA is not set; set APEX_DXC_DIR")?;
    Ok(Path::new(&local).join("apex-sim").join("dxc").join(version))
}

fn installed(pin: &Pin, dir: &Path) -> bool {
    pin.files.iter().all(|f| dir.join(f).is_file())
}

fn describe(pin: &Pin, dir: &Path) {
    println!("DXC {} (DirectX Shader Compiler, Microsoft)", pin.version);
    println!("  page:     {}", pin.page);
    println!("  file:     {} ({})", pin.file, human_size(pin.bytes));
    println!("  url:      {}", pin.url);
    println!("  sha256:   {}", pin.sha256);
    println!("  licence:  {}", pin.licence);
    println!("  uses:     {}", pin.files.join(", "));
    println!("  to:       {}", slash(dir));
}

fn status(pin: &Pin) -> Result<(), String> {
    let dir = install_dir(&pin.version)?;
    describe(pin, &dir);
    if installed(pin, &dir) {
        println!("Installed.");
    } else {
        println!("Not installed: `cargo xtask dxc fetch --dry-run` lists the download, `cargo xtask dxc fetch` fetches it.");
    }
    Ok(())
}

fn fetch(pin: &Pin, o: &Options) -> Result<(), String> {
    let dir = install_dir(&pin.version)?;
    describe(pin, &dir);
    if installed(pin, &dir) && !o.force {
        println!("Installed already; --force to fetch it again.");
        return Ok(());
    }
    if o.dry_run {
        println!("Dry run: would download 1 file, {}. Nothing downloaded.", human_size(pin.bytes));
        return Ok(());
    }
    if !o.yes {
        print!("Download {} ({})? [y/N] ", pin.file, human_size(pin.bytes));
        std::io::stdout().flush().map_err(|e| e.to_string())?;
        let mut answer = String::new();
        std::io::stdin().lock().read_line(&mut answer).map_err(|e| e.to_string())?;
        if !matches!(answer.trim().to_ascii_lowercase().as_str(), "y" | "yes") {
            println!("Not downloading.");
            return Ok(());
        }
    }
    let parent = dir.parent().ok_or("no parent directory")?;
    std::fs::create_dir_all(parent).map_err(|e| format!("{}: {e}", parent.display()))?;
    let archive = parent.join(format!("{}.part", pin.file));
    println!("fetching {} ...", pin.url);
    let checked = curl(&pin.url, &archive).and_then(|bytes| verify(pin, &bytes));
    if let Err(e) = checked {
        let _ = std::fs::remove_file(&archive);
        return Err(e);
    }
    // Unpacked beside the target, then renamed into place: a half
    // unpacked compiler is never found by the build.
    let unpacking = parent.join(format!("{}.unpacking", pin.version));
    let _ = std::fs::remove_dir_all(&unpacking);
    std::fs::create_dir_all(&unpacking).map_err(|e| format!("{}: {e}", unpacking.display()))?;
    let out = Command::new("tar").arg("-xf").arg(&archive).arg("-C").arg(&unpacking).output().map_err(|e| format!("could not run tar: {e}"))?;
    let _ = std::fs::remove_file(&archive);
    if !out.status.success() {
        let _ = std::fs::remove_dir_all(&unpacking);
        return Err(format!("tar: {}", String::from_utf8_lossy(&out.stderr).trim()));
    }
    if let Some(missing) = pin.files.iter().find(|f| !unpacking.join(f).is_file()) {
        let _ = std::fs::remove_dir_all(&unpacking);
        return Err(format!("{} has no {missing}", pin.file));
    }
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::rename(&unpacking, &dir).map_err(|e| format!("{} -> {}: {e}", unpacking.display(), dir.display()))?;
    println!("ok: {} in {}", pin.files.join(", "), slash(&dir));
    Ok(())
}

/// Downloads `url` to `part`: its bytes.
fn curl(url: &str, part: &Path) -> Result<Vec<u8>, String> {
    let out = Command::new("curl")
        .args(["--silent", "--show-error", "--location", "--fail", "--connect-timeout", "30", "--max-time", "900", "--output"])
        .arg(part)
        .arg(url)
        .output()
        .map_err(|e| format!("could not run curl: {e}"))?;
    if !out.status.success() {
        return Err(format!("curl: {}", String::from_utf8_lossy(&out.stderr).trim()));
    }
    std::fs::read(part).map_err(|e| format!("{}: {e}", part.display()))
}

/// The download against the pin: size and SHA-256.
fn verify(pin: &Pin, bytes: &[u8]) -> Result<(), String> {
    if bytes.len() as u64 != pin.bytes {
        return Err(format!("{}: {} bytes, the pin says {}", pin.file, bytes.len(), pin.bytes));
    }
    let sha = apex_evidence::sha256::of_bytes(bytes);
    if !sha.eq_ignore_ascii_case(&pin.sha256) {
        return Err(format!("{}: SHA-256 {sha} is not the pin's {}", pin.file, pin.sha256));
    }
    Ok(())
}

fn human_size(bytes: u64) -> String {
    format!("{:.1} MB", bytes as f64 / 1e6)
}

fn slash(p: &Path) -> String {
    p.display().to_string().replace('\\', "/")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_pin_reads_and_names_the_files_the_build_runs() {
        let pin: Pin = toml::from_str(include_str!("../../../crates/render/dxc.toml")).expect("the pin parses");
        assert!(pin.url.ends_with(&pin.file) && pin.url.contains(&pin.version), "{}", pin.url);
        assert_eq!(pin.sha256.len(), 64);
        assert!(pin.sha256.bytes().all(|b| b.is_ascii_hexdigit()));
        for f in ["bin/x64/dxc.exe", "bin/x64/dxcompiler.dll", "bin/x64/dxil.dll"] {
            assert!(pin.files.iter().any(|x| x == f), "{f}");
        }
    }
}
