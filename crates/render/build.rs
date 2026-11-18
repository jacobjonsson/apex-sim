//! Compiles the renderer's shaders to DXIL when the crate is built
//! (APE-404), with the DirectX Shader Compiler pinned in `dxc.toml`.
//!
//! Every entry point of `src/shaders.hlsl` ([`ENTRY_POINTS`]) is compiled
//! to shader model 6.0, once for each MSAA sample count the renderer may
//! pick (`MSAA_SAMPLES` = 1, 2, 4, 8), by `dxc.exe` run as a process, a
//! thread per job. `dxil.dll` beside it validates and signs each one, so
//! the runtime takes the bytecode as it is: nothing is compiled or
//! converted when the program starts. DXC's output is deterministic, so
//! an entry point that does not read `MSAA_SAMPLES` comes out the same at
//! every count and is kept once. The blobs go into one file in `OUT_DIR`
//! (each at a 4-byte boundary) and `src/dxil.rs` embeds it with a table
//! of where each entry point's bytecode lies, by sample count.
//!
//! Release builds (no debug assertions) optimise (`-O3`) and strip the
//! debug and reflection data; debug builds keep debug info in the
//! bytecode (`-Zi -Od -Qembed_debug`) for PIX and the debug layer.
//! Warnings fail the build (`-WX`). The language is HLSL 2021 (`-HV
//! 2021`, APE-407): `&&`, `||` and `?:` take scalars and short-circuit;
//! on vectors, `and()`, `or()` and `select()`.
//!
//! The compiler is looked for in `APEX_DXC_DIR`, else
//! `%LOCALAPPDATA%\apex-sim\dxc\<version>` (`cargo xtask dxc fetch` puts
//! it there). `APEX_DXC_FLAGS` adds flags to try (`-Gis`: strict IEEE
//! rounding), to see how far a change of the compiler's rounding moves
//! the pictures. The build reruns when the shaders, the pin, the
//! compiler's files, `APEX_DXC_DIR` or `APEX_DXC_FLAGS` change, and only
//! then.
//!
//! Off Windows nothing is compiled (the renderer is Windows only).

use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};

/// Every entry point the renderer uses (`vs_*` vertex, `ps_*` pixel).
const ENTRY_POINTS: [&str; 38] = [
    "vs_main",
    "vs_colored",
    "vs_shadow",
    "vs_decal",
    "vs_fullscreen",
    "vs_particle",
    "vs_rain",
    "vs_overlay",
    "vs_leaves",
    "vs_leaves_shadow",
    "ps_leaves",
    "ps_leaves_shadow",
    "vs_visor_drop",
    "ps_crown",
    "vs_haze",
    "ps_haze",
    "ps_lit_plain",
    "ps_lit_car",
    "ps_lit_scenery",
    "ps_lit_track",
    "ps_lit_terrain",
    "ps_lit_grass",
    "ps_ground",
    "ps_fence",
    "ps_decal",
    "ps_sky",
    "ps_spokes",
    "ps_particle",
    "ps_rain",
    "ps_ao",
    "ps_ao_depth",
    "ps_ao_depth_mip",
    "ps_ssr",
    "ps_ssr_streak",
    "ps_luminance",
    "ps_composite",
    "ps_overlay",
    "ps_visor_drop",
];

/// The MSAA sample counts compiled for (`supported_samples` in d3d12.rs
/// picks one of these).
const SAMPLE_COUNTS: [u32; 4] = [1, 2, 4, 8];

const SHADER_MODEL: &str = "6_0";
const SOURCE: &str = "src/shaders.hlsl";
const PIN: &str = "dxc.toml";
/// HLSL 2021 (it was 2018, FXC's rules, until APE-407).
const LANGUAGE: [&str; 2] = ["-HV", "2021"];

fn main() {
    println!("cargo::rerun-if-changed={SOURCE}");
    println!("cargo::rerun-if-changed={PIN}");
    println!("cargo::rerun-if-env-changed=APEX_DXC_DIR");
    println!("cargo::rerun-if-env-changed=APEX_DXC_FLAGS");
    println!("cargo::rerun-if-env-changed=LOCALAPPDATA");
    let out = PathBuf::from(std::env::var_os("OUT_DIR").expect("cargo sets OUT_DIR"));
    if std::env::var_os("CARGO_CFG_WINDOWS").is_none() {
        write(&out.join("shaders.dxil"), &[]);
        write(&out.join("dxil.rs"), generated("none", &[], &[]).as_bytes());
        return;
    }
    let version = pinned_version();
    let dxc_dir = dxc_dir(&version);
    let bin = dxc_dir.join("bin").join("x64");
    let dxc = bin.join("dxc.exe");
    for file in ["dxc.exe", "dxcompiler.dll", "dxil.dll"] {
        let path = bin.join(file);
        if !path.is_file() {
            panic!(
                "\n\napex-render compiles its shaders with DXC {version} (crates/render/dxc.toml), and {} is not there.\n\
                 `cargo xtask dxc fetch --dry-run` lists the download (file, URL, size, SHA-256, licence);\n\
                 `cargo xtask dxc fetch` downloads it into {}.\n\
                 Or set APEX_DXC_DIR to a directory holding bin\\x64\\dxc.exe, dxcompiler.dll and dxil.dll.\n",
                path.display(),
                dxc_dir.display()
            );
        }
        println!("cargo::rerun-if-changed={}", path.display());
    }

    let debug = std::env::var_os("CARGO_CFG_DEBUG_ASSERTIONS").is_some();
    let mut flags: Vec<&str> = LANGUAGE.to_vec();
    flags.push("-WX");
    if debug {
        flags.extend(["-Zi", "-Od", "-Qembed_debug"]);
    } else {
        flags.extend(["-O3", "-Qstrip_debug", "-Qstrip_reflect"]);
    }
    // Extra flags to try (`APEX_DXC_FLAGS="-Gis"`: strict IEEE): how
    // much the pictures move with the compiler's rounding (APE-405).
    let extra = std::env::var("APEX_DXC_FLAGS").unwrap_or_default();
    flags.extend(extra.split_whitespace());
    let source = std::fs::canonicalize(SOURCE).expect("src/shaders.hlsl");

    let jobs: Vec<(usize, usize)> = (0..ENTRY_POINTS.len()).flat_map(|e| (0..SAMPLE_COUNTS.len()).map(move |s| (e, s))).collect();
    let results: Mutex<Vec<Option<Compiled>>> = Mutex::new(vec![None; jobs.len()]);
    let next = AtomicUsize::new(0);
    let threads = std::thread::available_parallelism().map_or(4, |n| n.get()).min(jobs.len());
    std::thread::scope(|scope| {
        for _ in 0..threads {
            scope.spawn(|| {
                loop {
                    let i = next.fetch_add(1, Ordering::Relaxed);
                    let Some(&(e, s)) = jobs.get(i) else { break };
                    let target = out.join(format!("{}.{}.dxil", ENTRY_POINTS[e], SAMPLE_COUNTS[s]));
                    let r = compile(&dxc, &source, ENTRY_POINTS[e], SAMPLE_COUNTS[s], &flags, &target);
                    results.lock().unwrap_or_else(|p| p.into_inner())[i] = Some(r);
                }
            });
        }
    });
    let results = results.into_inner().unwrap_or_else(|p| p.into_inner());

    // One file of every distinct blob, each at a 4-byte boundary; each
    // entry point's (offset, length) per sample count.
    let mut blob_file: Vec<u8> = Vec::new();
    let mut spans: Vec<[(u32, u32); 4]> = vec![[(0, 0); 4]; ENTRY_POINTS.len()];
    let mut seen: Vec<(Vec<u8>, (u32, u32))> = Vec::new();
    let mut failures = String::new();
    for (&(e, s), r) in jobs.iter().zip(results) {
        let code = match r.expect("every job ran") {
            Ok(code) => code,
            Err(msg) => {
                let _ = writeln!(failures, "{} (MSAA_SAMPLES={}):\n{msg}", ENTRY_POINTS[e], SAMPLE_COUNTS[s]);
                continue;
            }
        };
        let span = match seen.iter().find(|(c, _)| *c == code) {
            Some((_, span)) => *span,
            None => {
                let span = (blob_file.len() as u32, code.len() as u32);
                blob_file.extend_from_slice(&code);
                blob_file.resize(blob_file.len().next_multiple_of(4), 0);
                seen.push((code, span));
                span
            }
        };
        spans[e][s] = span;
    }
    if !failures.is_empty() {
        panic!("\n\nDXC {version} could not compile {SOURCE}:\n\n{failures}");
    }
    let compiler = format!("dxc {version} sm{SHADER_MODEL} {}", flags.join(" "));
    write(&out.join("shaders.dxil"), &blob_file);
    write(&out.join("dxil.rs"), generated(&compiler, &spans, &blob_file).as_bytes());
}

/// The `version` line of `dxc.toml`.
fn pinned_version() -> String {
    let text = std::fs::read_to_string(PIN).expect("crates/render/dxc.toml");
    text.lines()
        .find_map(|l| l.trim().strip_prefix("version")?.trim_start().strip_prefix('=')?.trim().strip_prefix('"')?.strip_suffix('"').map(String::from))
        .expect("dxc.toml has a version = \"...\" line")
}

/// `APEX_DXC_DIR`, else `%LOCALAPPDATA%\apex-sim\dxc\<version>` (as
/// `cargo xtask dxc` installs it).
fn dxc_dir(version: &str) -> PathBuf {
    if let Some(d) = std::env::var_os("APEX_DXC_DIR").filter(|d| !d.is_empty()) {
        return PathBuf::from(d);
    }
    let local = std::env::var_os("LOCALAPPDATA").filter(|d| !d.is_empty()).expect("LOCALAPPDATA is not set: set APEX_DXC_DIR to DXC's directory");
    Path::new(&local).join("apex-sim").join("dxc").join(version)
}

/// One job's result: its signed DXIL, or DXC's message.
type Compiled = Result<Vec<u8>, String>;

/// One entry point at one sample count: its signed DXIL, or DXC's
/// message.
fn compile(dxc: &Path, source: &Path, entry: &str, samples: u32, flags: &[&str], target: &Path) -> Compiled {
    let profile = format!("{}_{SHADER_MODEL}", &entry[..2]);
    let out = Command::new(dxc)
        .arg("-nologo")
        .args(["-T", &profile, "-E", entry])
        .arg(format!("-DMSAA_SAMPLES={samples}"))
        .args(flags)
        .arg("-Fo")
        .arg(target)
        .arg(source)
        .output()
        .map_err(|e| format!("could not run {}: {e}", dxc.display()))?;
    if !out.status.success() {
        return Err(format!("{}{}", String::from_utf8_lossy(&out.stderr), String::from_utf8_lossy(&out.stdout)));
    }
    let code = std::fs::read(target).map_err(|e| format!("{}: {e}", target.display()))?;
    // A DXIL container: "DXBC", then the validator's 16-byte digest, all
    // zero when nothing signed it (dxil.dll missing or refused it), which
    // the runtime would refuse.
    if code.len() < 32 || &code[..4] != b"DXBC" {
        return Err(format!("{} is not a DXIL container", target.display()));
    }
    if code[4..20].iter().all(|&b| b == 0) {
        return Err(format!("{} is not signed: is dxil.dll beside dxc.exe?", target.display()));
    }
    Ok(code)
}

/// `dxil.rs` for `src/dxil.rs` to include: the compiler's description,
/// the blob file's size and each entry point's spans.
fn generated(compiler: &str, spans: &[[(u32, u32); 4]], blobs: &[u8]) -> String {
    let mut s = String::new();
    let _ = writeln!(s, "// Generated by crates/render/build.rs (APE-404). Do not edit.");
    let _ = writeln!(s, "pub(crate) const COMPILER: &str = {compiler:?};");
    let _ = writeln!(s, "pub(crate) const SAMPLE_COUNTS: [u32; {}] = {SAMPLE_COUNTS:?};", SAMPLE_COUNTS.len());
    let _ = writeln!(s, "const BLOB_BYTES: usize = {};", blobs.len());
    let _ = writeln!(s, "static BLOBS: Aligned<BLOB_BYTES> = Aligned(*include_bytes!(concat!(env!(\"OUT_DIR\"), \"/shaders.dxil\")));");
    let _ = writeln!(s, "pub(crate) const ENTRY_POINTS: [(&str, [Span; {}]); {}] = [", SAMPLE_COUNTS.len(), spans.len());
    for (name, spans) in ENTRY_POINTS.iter().zip(spans) {
        let list: Vec<String> = spans.iter().map(|(at, len)| format!("Span {{ at: {at}, len: {len} }}")).collect();
        let _ = writeln!(s, "    ({name:?}, [{}]),", list.join(", "));
    }
    let _ = writeln!(s, "];");
    s
}

/// Writes `bytes` to `path` unless it already holds them (so an
/// unchanged result leaves its timestamp alone).
fn write(path: &Path, bytes: &[u8]) {
    if std::fs::read(path).is_ok_and(|old| old == bytes) {
        return;
    }
    std::fs::write(path, bytes).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
}
