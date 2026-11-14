//! Photo-scanned texture sets (CC0) for the track's surfaces and the
//! ground: the manifest, loading them for the renderer, stand-ins, and
//! fetching them (after asking).
//!
//! `data/textures/manifest.toml` lists each set: which layer it replaces
//! (`apex_render::texture::Layer`: asphalt, concrete, grass, soil; or
//! gravel, kept for gravel traps, which no surface uses yet), where it
//! comes from (source, page, author, licence), the ground it covers, and
//! its files: map (albedo, normal, roughness, ao, height), name, download
//! URL, size, the MD5 the source publishes and the SHA-256 once fetched.
//! A file may come out of an archive (`from`) that the set downloads as a
//! whole (ambientCG's zips).
//!
//! The files live in `data/raw/textures/<set>/<name>` (git-ignored, like
//! the other downloaded data: ~37 MB of JPEGs and 16-bit PNG normal
//! maps, too much for git),
//! fetched on demand by `drive textures fetch`, which lists every file
//! with its URL and size and asks first (`--dry-run` only lists). Each
//! download is checked (size, MD5 and SHA-256 where known) before it
//! replaces anything; archives are unpacked with the system `tar`.
//!
//! Loading ([`surface_textures`]): every set whose files are all there is
//! decoded (PNG or JPEG by their first bytes, `apex_render::decode_png`,
//! `decode_jpeg`) and handed to
//! `SurfaceTextures::with_sets`; a set that is missing or does not decode
//! is left out, its layer procedural, and said so. With no files at all
//! the renderer keeps the procedural textures exactly: a fresh checkout
//! looks as before.
//!
//! `drive textures standin [DIR]` writes stand-ins for the sets, made from
//! the procedural layers, as PNG or JPEG files (by the names' extension,
//! JPEG at quality 90) under the same names (default
//! `out/textures/standin`), so the whole path can be tried without
//! downloads: `drive preview --textures out/textures/standin`.

use apex_render::texture::{Layer, NormalY, ScannedSet, StandIn, SurfaceTextures, scanned_size, stand_in};
use serde::Deserialize;
use std::io::{BufRead, Write as _};
use std::path::Path;
use std::sync::OnceLock;

pub const MANIFEST: &str = "data/textures/manifest.toml";
/// Where fetched sets go and are loaded from by default.
pub const DEFAULT_ROOT: &str = "data/raw/textures";
pub const STANDIN_ROOT: &str = "out/textures/standin";
/// Deliberately generic: says what kind of client this is, nothing more.
const USER_AGENT: &str = "apex-textures/0.1";
/// Side of the stand-in images (as the 1K sets the manifest picks).
const STANDIN_SIZE: usize = 1024;
/// The stand-ins' JPEG quality (libjpeg's scale).
const STANDIN_JPEG_QUALITY: u8 = 90;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Manifest {
    #[serde(rename = "set")]
    pub sets: Vec<Set>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Set {
    /// Also the set's folder.
    pub name: String,
    /// asphalt, concrete, grass, soil, or gravel (not used yet).
    pub layer: String,
    pub title: String,
    pub source: String,
    /// The set's page at the source.
    pub page: String,
    pub author: String,
    pub licence: String,
    /// The ground the scan covers, as the source gives it [m].
    pub size_m: f64,
    /// The ground one tile covers here [m]: the scan's size rounded to a
    /// divisor of 200 m.
    pub tile_m: f64,
    /// Albedo variation broader than this is taken out [m]
    /// (`ScannedSet::flatten`).
    #[serde(default = "default_flatten")]
    pub flatten_m: f64,
    /// The normal map's convention: "opengl" or "directx".
    pub normal: String,
    #[serde(default, rename = "archive")]
    pub archives: Vec<Download>,
    #[serde(rename = "file")]
    pub files: Vec<File>,
}

fn default_flatten() -> f64 {
    0.5
}

/// Something to download.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Download {
    pub name: String,
    pub url: String,
    /// Size [bytes], as the source lists it.
    pub bytes: u64,
    #[serde(default)]
    pub md5: Option<String>,
    #[serde(default)]
    pub sha256: Option<String>,
}

/// One map of a set.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct File {
    /// albedo, normal, roughness, ao or height.
    pub map: String,
    pub name: String,
    /// Downloaded on its own; or
    #[serde(default)]
    pub url: Option<String>,
    #[serde(default)]
    pub bytes: Option<u64>,
    #[serde(default)]
    pub md5: Option<String>,
    #[serde(default)]
    pub sha256: Option<String>,
    /// taken out of this archive of the set.
    #[serde(default)]
    pub from: Option<String>,
}

const MAPS: [&str; 5] = ["albedo", "normal", "roughness", "ao", "height"];

impl Manifest {
    pub fn load(path: &Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let m: Manifest = toml::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
        m.check().map_err(|e| format!("{}: {e}", path.display()))?;
        Ok(m)
    }

    fn check(&self) -> Result<(), String> {
        for (k, s) in self.sets.iter().enumerate() {
            let n = &s.name;
            if self.sets[..k].iter().any(|o| o.name == *n) {
                return Err(format!("set {n} listed twice"));
            }
            if s.render_layer().is_none() && s.layer != "gravel" {
                return Err(format!("{n}: layer {:?}: expected asphalt, concrete, grass, soil or gravel", s.layer));
            }
            if s.render_layer().is_some() && self.sets[..k].iter().any(|o| o.layer == s.layer) {
                return Err(format!("{n}: a second set for the {} layer", s.layer));
            }
            let per_200 = 200.0 / s.tile_m;
            if !(s.tile_m > 0.0 && (per_200 - per_200.round()).abs() < 1e-6) {
                return Err(format!("{n}: tile_m {} does not divide 200 m", s.tile_m));
            }
            s.normal_y()?;
            if !s.files.iter().any(|f| f.map == "albedo") {
                return Err(format!("{n}: no albedo file"));
            }
            for (j, f) in s.files.iter().enumerate() {
                if !MAPS.contains(&f.map.as_str()) {
                    return Err(format!("{n}: map {:?}: expected one of {MAPS:?}", f.map));
                }
                if s.files[..j].iter().any(|o| o.map == f.map) {
                    return Err(format!("{n}: two {} files", f.map));
                }
                match (&f.url, &f.from) {
                    (Some(_), None) if f.bytes.is_some() => {}
                    (None, Some(a)) if s.archives.iter().any(|x| x.name == *a) => {}
                    _ => return Err(format!("{n} {}: give a url and bytes, or `from` one of the set's archives", f.map)),
                }
            }
        }
        Ok(())
    }
}

impl Set {
    /// The renderer's layer, or None for gravel.
    pub fn render_layer(&self) -> Option<Layer> {
        Layer::parse(&self.layer)
    }

    fn normal_y(&self) -> Result<NormalY, String> {
        match self.normal.as_str() {
            "opengl" => Ok(NormalY::OpenGl),
            "directx" => Ok(NormalY::DirectX),
            other => Err(format!("{}: normal {other:?}: expected \"opengl\" or \"directx\"", self.name)),
        }
    }

    fn file(&self, map: &str) -> Option<&File> {
        self.files.iter().find(|f| f.map == map)
    }

    /// Every download of the set: its archives, then its own files.
    pub fn downloads(&self) -> Vec<Download> {
        let own = self.files.iter().filter_map(|f| {
            Some(Download { name: f.name.clone(), url: f.url.clone()?, bytes: f.bytes?, md5: f.md5.clone(), sha256: f.sha256.clone() })
        });
        self.archives.iter().cloned().chain(own).collect()
    }

    /// Whether every map of the set is on disk under `root`.
    pub fn present(&self, root: &Path) -> bool {
        self.files.iter().all(|f| root.join(&self.name).join(&f.name).is_file())
    }

    /// The set decoded from its files under `root`.
    fn read(&self, root: &Path, layer: Layer) -> Result<ScannedSet, String> {
        let dir = root.join(&self.name);
        let image = |map: &str| -> Result<Option<apex_render::Image>, String> {
            let Some(f) = self.file(map) else { return Ok(None) };
            let path = dir.join(&f.name);
            let bytes = std::fs::read(&path).map_err(|e| format!("{}: {e}", path.display()))?;
            decode_image(&bytes).map(Some).map_err(|e| format!("{}: {e}", path.display()))
        };
        Ok(ScannedSet {
            layer,
            tile: self.tile_m,
            albedo: image("albedo")?.ok_or("no albedo")?,
            normal: image("normal")?,
            normal_y: self.normal_y()?,
            roughness: image("roughness")?,
            ao: image("ao")?,
            height: image("height")?,
            flatten: self.flatten_m,
        })
    }
}

/// The textures from the sets under `root`, with a line per layer saying
/// where it comes from; None (and the procedural textures stay) when no
/// set is there to load.
pub fn load(manifest: &Manifest, root: &Path) -> (Option<SurfaceTextures>, Vec<String>) {
    let mut sets = Vec::new();
    let mut notes = Vec::new();
    for layer in Layer::ALL {
        let Some(set) = manifest.sets.iter().find(|s| s.render_layer() == Some(layer)) else {
            notes.push(format!("{}: procedural (no set in the manifest)", layer.name()));
            continue;
        };
        if !set.present(root) {
            notes.push(format!("{}: procedural ({} is not in {})", layer.name(), set.name, root.display()));
            continue;
        }
        match set.read(root, layer) {
            Ok(s) => {
                notes.push(format!(
                    "{}: {} ({}, {}, {} x {} over {} m)",
                    layer.name(),
                    set.name,
                    set.source,
                    set.licence,
                    s.albedo.width,
                    s.albedo.height,
                    set.tile_m
                ));
                sets.push(s);
            }
            Err(e) => notes.push(format!("{}: procedural ({} did not load: {e})", layer.name(), set.name)),
        }
    }
    if sets.is_empty() {
        return (None, notes);
    }
    match SurfaceTextures::with_sets(scanned_size(&sets), &sets) {
        Ok(t) => (Some(t), notes),
        Err(e) => (None, vec![format!("all procedural: {e}")]),
    }
}

/// The surface textures for a run: from `root` (default
/// [`DEFAULT_ROOT`]), loaded once per process and kept (bench makes a
/// renderer per preset). None: keep the procedural ones; also when the
/// manifest cannot be read (said so: driving goes on).
pub fn surface_textures(root: Option<&Path>) -> Option<&'static SurfaceTextures> {
    static LOADED: OnceLock<Option<SurfaceTextures>> = OnceLock::new();
    LOADED
        .get_or_init(|| {
            let root = root.unwrap_or(Path::new(DEFAULT_ROOT));
            let started = std::time::Instant::now();
            let manifest = match Manifest::load(Path::new(MANIFEST)) {
                Ok(m) => m,
                Err(e) => {
                    println!("textures: procedural ({e})");
                    return None;
                }
            };
            let (textures, notes) = load(&manifest, root);
            println!(
                "textures: {}{}",
                notes.join("; "),
                match &textures {
                    Some(t) => format!(
                        " (from {}, {} texels a side, built in {:.0} ms)",
                        root.display(),
                        t.albedo.size,
                        started.elapsed().as_secs_f64() * 1e3
                    ),
                    None => String::new(),
                }
            );
            textures
        })
        .as_ref()
}

/// `drive textures [standin [DIR] | fetch [--dry-run] [--force] [SET...]]`.
pub fn command(args: &[String]) -> Result<(), String> {
    let manifest = Manifest::load(Path::new(MANIFEST))?;
    let root = Path::new(DEFAULT_ROOT);
    match args.first().map(String::as_str) {
        None => {
            list(&manifest, root);
            Ok(())
        }
        Some("standin") => write_standins(&manifest, Path::new(args.get(1).map_or(STANDIN_ROOT, String::as_str))),
        Some("fetch") => {
            let mut opts = FetchOptions::default();
            for a in &args[1..] {
                match a.as_str() {
                    "--dry-run" => opts.dry_run = true,
                    "--force" => opts.force = true,
                    s if !s.starts_with("--") => opts.only.push(s.to_string()),
                    s => return Err(format!("textures fetch: unknown option {s}")),
                }
            }
            fetch(&manifest, root, &opts)
        }
        Some(other) => Err(format!("textures {other}: expected nothing, `standin [DIR]` or `fetch [--dry-run] [--force] [SET...]`")),
    }
}

fn list(manifest: &Manifest, root: &Path) {
    println!("{} texture sets in {MANIFEST} (files in {}):\n", manifest.sets.len(), root.display());
    for s in &manifest.sets {
        let state = if s.present(root) { "fetched" } else { "not fetched (`drive textures fetch`)" };
        let used = if s.render_layer().is_some() { s.layer.clone() } else { format!("{} (no such surface yet)", s.layer) };
        println!("  {:<22} {}: {}", s.name, used, state);
        println!("  {:<22} {} by {}, {} ({}), {} m scan as {} m tiles", "", s.title, s.author, s.source, s.licence, s.size_m, s.tile_m);
        println!("  {:<22} {}", "", s.page);
    }
}

fn write_standins(manifest: &Manifest, dir: &Path) -> Result<(), String> {
    for s in &manifest.sets {
        let Some(layer) = s.render_layer() else {
            println!("{}: skipped (no {} surface to show it)", s.name, s.layer);
            continue;
        };
        let images = stand_in(layer, s.tile_m, STANDIN_SIZE, s.normal_y()?);
        let out = dir.join(&s.name);
        std::fs::create_dir_all(&out).map_err(|e| format!("{}: {e}", out.display()))?;
        for f in &s.files {
            let path = out.join(&f.name);
            std::fs::write(&path, standin_file(&images, &f.map, &f.name)).map_err(|e| format!("{}: {e}", path.display()))?;
        }
        println!("{}: {} stand-in maps ({} x {}) in {}", s.name, s.files.len(), STANDIN_SIZE, STANDIN_SIZE, out.display());
    }
    println!("try them: drive preview --textures {}", dir.display().to_string().replace('\\', "/"));
    Ok(())
}

/// A stand-in map as its file `name` would hold it: JPEG for .jpg, else
/// PNG.
fn standin_file(s: &StandIn, map: &str, name: &str) -> Vec<u8> {
    let rgba = match map {
        "albedo" => &s.albedo,
        "normal" => &s.normal,
        "roughness" => &s.roughness,
        "ao" => &s.ao,
        _ => &s.height,
    };
    let lower = name.to_ascii_lowercase();
    if lower.ends_with(".jpg") || lower.ends_with(".jpeg") {
        apex_render::encode_jpeg(s.size as u32, s.size as u32, rgba, STANDIN_JPEG_QUALITY)
    } else {
        apex_render::encode_png(s.size as u32, s.size as u32, rgba)
    }
}

/// A PNG or JPEG file, told apart by its first bytes.
fn decode_image(bytes: &[u8]) -> Result<apex_render::Image, String> {
    if bytes.starts_with(&[0xFF, 0xD8]) { apex_render::decode_jpeg(bytes) } else { apex_render::decode_png(bytes) }
}

#[derive(Debug, Clone, Default)]
pub struct FetchOptions {
    pub dry_run: bool,
    pub force: bool,
    /// Only these sets (default: all).
    pub only: Vec<String>,
}

pub fn human_size(bytes: u64) -> String {
    match bytes {
        b if b >= 1_000_000 => format!("{:.1} MB", b as f64 / 1e6),
        b => format!("{:.0} KB", (b as f64 / 1e3).max(1.0)),
    }
}

/// Lists the downloads, asks, fetches and checks them.
fn fetch(manifest: &Manifest, root: &Path, opts: &FetchOptions) -> Result<(), String> {
    for name in &opts.only {
        if !manifest.sets.iter().any(|s| s.name == *name) {
            return Err(format!("no set {name} in {MANIFEST}"));
        }
    }
    let sets: Vec<&Set> = manifest.sets.iter().filter(|s| opts.only.is_empty() || opts.only.contains(&s.name)).collect();
    let mut todo: Vec<(&Set, Download)> = Vec::new();
    for s in &sets {
        let keep = s.present(root) && !opts.force;
        println!("{} ({}, for the {} layer{}): {} by {}, {}", s.name, s.title, s.layer, if s.render_layer().is_none() { ", not used yet" } else { "" }, s.source, s.author, s.licence);
        println!("  page:   {}", s.page);
        for d in s.downloads() {
            println!("  {:<34} {:>8}  {}", d.name, human_size(d.bytes), d.url);
            if !keep {
                todo.push((s, d));
            }
        }
        println!("  to:     {}/{}/  ({})", root.display().to_string().replace('\\', "/"), s.name, if keep { "keep: already there; --force to fetch again" } else { "download" });
    }
    let total: u64 = todo.iter().map(|(_, d)| d.bytes).sum();
    let mut licences: Vec<&str> = sets.iter().map(|s| s.licence.as_str()).collect();
    licences.sort_unstable();
    licences.dedup();
    println!("Licences: {} (CC0: a public domain dedication, no attribution required; credited in the manifest).", licences.join(", "));
    if todo.is_empty() {
        println!("Nothing to download.");
        return Ok(());
    }
    if opts.dry_run {
        println!("Dry run: would download {} file(s), {} in all. Nothing downloaded.", todo.len(), human_size(total));
        return Ok(());
    }
    print!("Download {} file(s), {} in all? [y/N] ", todo.len(), human_size(total));
    std::io::stdout().flush().map_err(|e| e.to_string())?;
    let mut answer = String::new();
    std::io::stdin().lock().read_line(&mut answer).map_err(|e| e.to_string())?;
    if !matches!(answer.trim().to_ascii_lowercase().as_str(), "y" | "yes") {
        println!("Not downloading.");
        return Ok(());
    }
    for (s, d) in todo {
        let dir = root.join(&s.name);
        std::fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        let target = dir.join(&d.name);
        let part = dir.join(format!("{}.part", d.name));
        println!("fetching {} ...", target.display());
        let got = curl(&d.url, &part).and_then(|bytes| verify(&d, &bytes));
        let sha = match got {
            Ok(sha) => sha,
            Err(e) => {
                let _ = std::fs::remove_file(&part);
                return Err(format!("{}: {e}", d.name));
            }
        };
        std::fs::rename(&part, &target).map_err(|e| format!("{}: {e}", target.display()))?;
        println!("  ok ({}); sha256 = \"{sha}\"", human_size(d.bytes));
        if s.archives.iter().any(|a| a.name == d.name) {
            unpack(s, &target, &dir)?;
        }
    }
    println!("Fetched. Record the sha256 lines above in {MANIFEST} so later fetches are checked against them.");
    Ok(())
}

/// Downloads `url` to `part`: its bytes.
fn curl(url: &str, part: &Path) -> Result<Vec<u8>, String> {
    let out = std::process::Command::new("curl")
        .args(["--silent", "--show-error", "--location", "--fail", "--connect-timeout", "30", "--max-time", "900", "--user-agent", USER_AGENT, "--output"])
        .arg(part)
        .arg(url)
        .output()
        .map_err(|e| format!("could not run curl: {e}"))?;
    if !out.status.success() {
        return Err(format!("curl: {}", String::from_utf8_lossy(&out.stderr).trim()));
    }
    std::fs::read(part).map_err(|e| format!("{}: {e}", part.display()))
}

/// Checks a download against the manifest: size, MD5 and SHA-256 where
/// known. Its SHA-256.
fn verify(d: &Download, bytes: &[u8]) -> Result<String, String> {
    if bytes.len() as u64 != d.bytes {
        return Err(format!("{} bytes, the manifest says {}", bytes.len(), d.bytes));
    }
    if let Some(want) = d.md5.as_deref().filter(|s| !s.is_empty())
        && hex(&md5(bytes)) != want.to_ascii_lowercase()
    {
        return Err(format!("MD5 {} is not the published {want}", hex(&md5(bytes))));
    }
    let sha = hex(&sha256(bytes));
    if let Some(want) = d.sha256.as_deref().filter(|s| !s.is_empty())
        && sha != want.to_ascii_lowercase()
    {
        return Err(format!("SHA-256 {sha} is not the manifest's {want}"));
    }
    Ok(sha)
}

/// Unpacks the set's files out of archive `zip` (system `tar`) into `dir`,
/// then removes the archive.
fn unpack(s: &Set, zip: &Path, dir: &Path) -> Result<(), String> {
    let tmp = dir.join("unpack");
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(&tmp).map_err(|e| format!("{}: {e}", tmp.display()))?;
    let out = std::process::Command::new("tar").arg("-xf").arg(zip).arg("-C").arg(&tmp).output().map_err(|e| format!("could not run tar: {e}"))?;
    let result = if out.status.success() {
        let archive = zip.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
        let mut missing = Vec::new();
        for f in s.files.iter().filter(|f| f.from.as_deref() == Some(archive.as_str())) {
            if std::fs::rename(tmp.join(&f.name), dir.join(&f.name)).is_err() {
                missing.push(f.name.clone());
            }
        }
        if missing.is_empty() {
            Ok(())
        } else {
            let found: Vec<String> = std::fs::read_dir(&tmp).map(|r| r.filter_map(|e| e.ok().map(|e| e.file_name().to_string_lossy().into_owned())).collect()).unwrap_or_default();
            Err(format!("{}: missing {missing:?}; it holds {found:?} (fix the names in {MANIFEST})", zip.display()))
        }
    } else {
        Err(format!("tar: {}", String::from_utf8_lossy(&out.stderr).trim()))
    };
    let _ = std::fs::remove_dir_all(&tmp);
    if result.is_ok() {
        let _ = std::fs::remove_file(zip);
    }
    result
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

/// MD5 (RFC 1321): what the sources publish for their files.
pub fn md5(data: &[u8]) -> [u8; 16] {
    const S: [u32; 64] = [
        7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 5, 9, 14, 20, 5, 9, 14, 20, 5, 9, 14, 20, 5, 9, 14, 20, 4, 11, 16, 23, 4, 11, 16,
        23, 4, 11, 16, 23, 4, 11, 16, 23, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21,
    ];
    let k: [u32; 64] = std::array::from_fn(|i| ((i as f64 + 1.0).sin().abs() * 4_294_967_296.0) as u32);
    let mut h: [u32; 4] = [0x6745_2301, 0xefcd_ab89, 0x98ba_dcfe, 0x1032_5476];
    for block in padded(data, false).chunks_exact(64) {
        let m: [u32; 16] = std::array::from_fn(|i| u32::from_le_bytes(block[4 * i..4 * i + 4].try_into().expect("4 bytes")));
        let [mut a, mut b, mut c, mut d] = h;
        for i in 0..64 {
            let (f, g) = match i / 16 {
                0 => ((b & c) | (!b & d), i),
                1 => ((d & b) | (!d & c), (5 * i + 1) % 16),
                2 => (b ^ c ^ d, (3 * i + 5) % 16),
                _ => (c ^ (b | !d), (7 * i) % 16),
            };
            let t = d;
            d = c;
            c = b;
            b = b.wrapping_add(a.wrapping_add(f).wrapping_add(k[i]).wrapping_add(m[g]).rotate_left(S[i]));
            a = t;
        }
        for (x, y) in h.iter_mut().zip([a, b, c, d]) {
            *x = x.wrapping_add(y);
        }
    }
    let mut out = [0u8; 16];
    for (i, w) in h.iter().enumerate() {
        out[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
    }
    out
}

/// SHA-256 (FIPS 180-4).
pub fn sha256(data: &[u8]) -> [u8; 32] {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
        0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
        0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
        0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
        0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
        0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
    ];
    let mut h: [u32; 8] = [0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19];
    for block in padded(data, true).chunks_exact(64) {
        let mut w = [0u32; 64];
        for i in 0..16 {
            w[i] = u32::from_be_bytes(block[4 * i..4 * i + 4].try_into().expect("4 bytes"));
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16].wrapping_add(s0).wrapping_add(w[i - 7]).wrapping_add(s1);
        }
        let mut v = h;
        for i in 0..64 {
            let s1 = v[4].rotate_right(6) ^ v[4].rotate_right(11) ^ v[4].rotate_right(25);
            let ch = (v[4] & v[5]) ^ (!v[4] & v[6]);
            let t1 = v[7].wrapping_add(s1).wrapping_add(ch).wrapping_add(K[i]).wrapping_add(w[i]);
            let s0 = v[0].rotate_right(2) ^ v[0].rotate_right(13) ^ v[0].rotate_right(22);
            let maj = (v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]);
            let t2 = s0.wrapping_add(maj);
            v = [t1.wrapping_add(t2), v[0], v[1], v[2], v[3].wrapping_add(t1), v[4], v[5], v[6]];
        }
        for (x, y) in h.iter_mut().zip(v) {
            *x = x.wrapping_add(y);
        }
    }
    let mut out = [0u8; 32];
    for (i, word) in h.iter().enumerate() {
        out[4 * i..4 * i + 4].copy_from_slice(&word.to_be_bytes());
    }
    out
}

/// The message padded to whole 64-byte blocks: a 1 bit, zeros, its length
/// in bits (big-endian for SHA-256, little-endian for MD5).
fn padded(data: &[u8], big_endian: bool) -> Vec<u8> {
    let mut m = data.to_vec();
    m.push(0x80);
    while m.len() % 64 != 56 {
        m.push(0);
    }
    let bits = (data.len() as u64).wrapping_mul(8);
    m.extend_from_slice(&if big_endian { bits.to_be_bytes() } else { bits.to_le_bytes() });
    m
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hashes_match_reference_values() {
        assert_eq!(hex(&md5(b"")), "d41d8cd98f00b204e9800998ecf8427e");
        assert_eq!(hex(&md5(b"The quick brown fox jumps over the lazy dog")), "9e107d9d372bb6826bd81d3542a419d6");
        assert_eq!(hex(&sha256(b"abc")), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
        let long = b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
        assert_eq!(hex(&sha256(long)), "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
        assert_eq!(hex(&md5(&[b'a'; 1000])), "cabe45dcc9ae5b66ba86600cca6b8ba8");
    }

    /// The checked-in manifest: every set valid, one per layer at most,
    /// all CC0, the layers' tiles dividing 200 m, every file with a source.
    #[test]
    fn the_manifest_is_valid() {
        let m = Manifest::load(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../..").join(MANIFEST)).unwrap();
        for layer in Layer::ALL {
            assert!(m.sets.iter().any(|s| s.render_layer() == Some(layer)), "no set for {}", layer.name());
        }
        for s in &m.sets {
            assert!(s.licence.starts_with("CC0"), "{}: {}", s.name, s.licence);
            assert!((s.tile_m / s.size_m - 1.0).abs() < 0.2, "{}: {} m scan stretched to {} m", s.name, s.size_m, s.tile_m);
            assert!(s.downloads().iter().all(|d| d.url.starts_with("https://") && d.bytes > 0));
            assert!(s.file("normal").is_some() && s.file("roughness").is_some(), "{}", s.name);
            // JPEG but for the normal maps, which stay PNG where a set's
            // files come one by one (APE-120).
            for f in &s.files {
                let jpeg = f.name.ends_with(".jpg");
                assert!(jpeg != (f.map == "normal" && f.from.is_none()), "{} {}: {}", s.name, f.map, f.name);
            }
        }
        // What `fetch` downloads in all: 36.7 MB (73.6 MB as PNG).
        let total: u64 = m.sets.iter().flat_map(Set::downloads).map(|d| d.bytes).sum();
        assert_eq!(total, 36_660_777);
    }

    #[test]
    fn manifest_errors_are_caught() {
        let base = r#"
            [[set]]
            name = "a"
            layer = "asphalt"
            title = "A"
            source = "S"
            page = "https://example.org/a"
            author = "X"
            licence = "CC0 1.0"
            size_m = 2.0
            tile_m = 2.0
            normal = "opengl"
            [[set.file]]
            map = "albedo"
            name = "a.png"
            url = "https://example.org/a.png"
            bytes = 10
        "#;
        let parse = |t: &str| toml::from_str::<Manifest>(t).map_err(|e| e.to_string()).and_then(|m| m.check().map(|_| m));
        let m = parse(base).unwrap();
        assert_eq!(m.sets[0].flatten_m, 0.5);
        assert_eq!(m.sets[0].downloads().len(), 1);
        assert!(parse(&base.replace("tile_m = 2.0", "tile_m = 1.4")).unwrap_err().contains("divide 200"));
        assert!(parse(&base.replace("\"asphalt\"", "\"lava\"")).unwrap_err().contains("expected asphalt"));
        assert!(parse(&base.replace("\"opengl\"", "\"up\"")).unwrap_err().contains("opengl"));
        assert!(parse(&base.replace("bytes = 10", "")).unwrap_err().contains("give a url and bytes"));
        assert!(parse(&base.replace("map = \"albedo\"", "map = \"normal\"")).unwrap_err().contains("no albedo"));
    }

    #[test]
    fn downloads_are_checked_before_use() {
        let d = Download { name: "x".into(), url: "https://example.org/x".into(), bytes: 3, md5: Some(hex(&md5(b"abc"))), sha256: None };
        assert_eq!(verify(&d, b"abc").unwrap(), hex(&sha256(b"abc")));
        assert!(verify(&d, b"abcd").unwrap_err().contains("bytes"));
        assert!(verify(&d, b"abd").unwrap_err().contains("MD5"));
        let d = Download { md5: None, sha256: Some("00".repeat(32)), ..d };
        assert!(verify(&d, b"abc").unwrap_err().contains("SHA-256"));
    }

    /// Stand-ins written under the manifest's names (JPEG and PNG) load
    /// back through the real path, one set per layer; with no files
    /// there, nothing loads (the procedural textures stay).
    #[test]
    fn stand_ins_load_through_the_manifest() {
        let m = Manifest::load(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../..").join(MANIFEST)).unwrap();
        let dir = std::env::temp_dir().join(format!("apex-textures-test-{}", std::process::id()));
        let (none, notes) = load(&m, &dir);
        assert!(none.is_none() && notes.iter().all(|n| n.contains("procedural")), "{notes:?}");
        // Small stand-ins, written as `standin` does (at 64 texels).
        let mut small = m.clone();
        small.sets.retain(|s| s.render_layer().is_some());
        for s in &small.sets {
            let images = stand_in(s.render_layer().unwrap(), s.tile_m, 64, s.normal_y().unwrap());
            std::fs::create_dir_all(dir.join(&s.name)).unwrap();
            for f in &s.files {
                std::fs::write(dir.join(&s.name).join(&f.name), standin_file(&images, &f.map, &f.name)).unwrap();
            }
        }
        let (textures, notes) = load(&small, &dir);
        let _ = std::fs::remove_dir_all(&dir);
        let t = textures.expect("stand-ins load");
        assert!(notes.iter().all(|n| !n.contains("procedural")), "{notes:?}");
        assert_eq!(t.albedo.size, 512, "at least the procedural size");
        // The lawn at 512 over 1.25 m is read at the procedural grass's density.
        assert!((t.ground_gradient_scale() - 1.6).abs() < 1e-6, "{}", t.ground_gradient_scale());
        for (k, layer) in Layer::ALL.iter().enumerate() {
            let set = small.sets.iter().find(|s| s.render_layer() == Some(*layer)).unwrap();
            assert_eq!(t.tiles[k], set.tile_m);
        }
    }
}
