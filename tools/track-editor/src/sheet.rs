//! `track-editor sheet`: the whole lap (or a stretch of it) as crops every
//! N metres, so an agent can review a track in a few pictures instead of
//! one `render` a corner.
//!
//! Each crop is north up (as `render` draws it), centred on the
//! centreline at a lap distance and titled with that distance and the
//! corner's name (when the lap's ways are named), and written to
//! `out/track-editor/<id>/sheet/<s>.png`. The crops are laid 3 x 3 on
//! contact sheets (`sheet_<k>.png`, at most 2000 px) at their own size,
//! so a pixel on a sheet is a pixel of its crop: `index.txt` lists, for
//! every crop, its sheet and where on it, and the line that turns a pixel
//! (on the crop, or on the sheet) into a grid point E, N for an edit.

use crate::api::Server;
use crate::draw::{Canvas, Rgba};
use crate::geometry::{Built, Name};
use crate::notes::Notes;
use crate::render::{self, MAX_PX, Overlay, Scene};
use crate::tiles::{Layer, Sources, View};
use crate::workspace::Build;
use apex_track_import::edits::Edits;
use std::fmt::Write as _;
use std::path::Path;

pub const USAGE: &str = "usage: track-editor sheet TRACK [--every 100] [--size 90] [--px 656]
      [--layers photo,...] [--overlays track,kerbs,...] [--from S --to S]
      [--build current|preview] [--compare]
  a crop every --every metres along the lap, centred on the centreline, north up,
  in out/track-editor/<id>/sheet/<s>.png; contact sheets of 3 x 3 crops
  (sheet_<k>.png, at most 2000 px) and index.txt (s, corner, files, and the
  pixel -> grid E, N line of every crop, on its own and on its sheet)";

/// Crops a sheet across and down.
const COLS: usize = 3;
const ROWS: usize = 3;
/// Pixels between crops and round a sheet.
const GAP: usize = 8;
/// The largest crop side that still lays 3 across a sheet at its own size.
pub const MAX_CROP: usize = (MAX_PX - (COLS + 1) * GAP) / COLS;

const SHEET_BACKGROUND: Rgba = [16, 16, 18, 255];

/// The overlays a crop has unless `--overlays` says otherwise (no grid: at
/// a crop's scale its lines hide the kerbs).
const DEFAULT_OVERLAYS: [Overlay; 6] = [Overlay::Track, Overlay::Kerbs, Overlay::Runoff, Overlay::Barriers, Overlay::Edits, Overlay::Notes];

/// What `sheet` was asked for.
#[derive(Debug, Clone, PartialEq)]
struct Opts {
    track: String,
    every: f64,
    size: f64,
    px: usize,
    layers: Option<Vec<Layer>>,
    overlays: Vec<Overlay>,
    from: Option<f64>,
    to: Option<f64>,
    build: Build,
    compare: bool,
}

fn parse(args: &[String]) -> Result<Opts, String> {
    let mut o = Opts {
        track: String::new(),
        every: 100.0,
        size: 90.0,
        px: MAX_CROP,
        layers: None,
        overlays: DEFAULT_OVERLAYS.to_vec(),
        from: None,
        to: None,
        build: Build::Current,
        compare: false,
    };
    let mut it = args.iter();
    let num = |k: &str, v: Option<&String>| -> Result<f64, String> {
        let v = v.ok_or(format!("{k} needs a value"))?;
        v.parse::<f64>().map_err(|_| format!("{k} {v:?}: a number"))
    };
    let names = |v: Option<&String>, k: &str| v.cloned().ok_or(format!("{k} needs a value"));
    while let Some(a) = it.next() {
        match a.as_str() {
            "--every" => o.every = num(a, it.next())?,
            "--size" => o.size = num(a, it.next())?,
            "--px" => o.px = num(a, it.next())? as usize,
            "--from" => o.from = Some(num(a, it.next())?),
            "--to" => o.to = Some(num(a, it.next())?),
            "--build" => o.build = Build::parse(Some(names(it.next(), a)?.as_str()))?,
            "--compare" => o.compare = true,
            "--layers" => o.layers = Some(names(it.next(), a)?.split(',').filter(|x| !x.is_empty()).map(|x| Layer::parse(x.trim())).collect::<Result<_, _>>()?),
            "--overlays" => {
                let v = names(it.next(), a)?;
                o.overlays = if v == "none" { Vec::new() } else { v.split(',').filter(|x| !x.is_empty()).map(|x| Overlay::parse(x.trim())).collect::<Result<_, _>>()? };
            }
            x if x.starts_with("--") => return Err(format!("{x}: not an option here\n{USAGE}")),
            x if o.track.is_empty() => o.track = x.to_string(),
            x => return Err(format!("{x:?}: unexpected\n{USAGE}")),
        }
    }
    if o.track.is_empty() {
        return Err(format!("sheet needs a track\n{USAGE}"));
    }
    if !(1.0..=10_000.0).contains(&o.every) {
        return Err("--every: 1 .. 10000 m".into());
    }
    if !(5.0..=2_000.0).contains(&o.size) {
        return Err("--size: 5 .. 2000 m".into());
    }
    if !(64..=MAX_CROP).contains(&o.px) {
        return Err(format!("--px: 64 .. {MAX_CROP} (3 crops across a sheet of at most {MAX_PX} px, at their own size)"));
    }
    Ok(o)
}

/// The lap distances to crop at: the round ones, multiples of `every`,
/// from the first at or after `from` (default 0) to `to` (default: a whole
/// lap on from `from`, round to it; when given, `to` is included and may
/// be below `from`, the stretch then running across the start line, where
/// the multiples start again at 0), each in 0 .. `length`.
fn distances(length: f64, every: f64, from: Option<f64>, to: Option<f64>) -> Vec<f64> {
    let a = from.unwrap_or(0.0).rem_euclid(length);
    // Multiples of `every` in [lo, hi] (hi itself only if `closed`), below the lap's end.
    let multiples = |lo: f64, hi: f64, closed: bool| {
        let first = (lo / every - 1e-9).ceil().max(0.0) as usize;
        (first..)
            .map(|k| k as f64 * every)
            .take_while(move |&s| s < length - 1e-6 && (s < hi - 1e-6 || (closed && s <= hi + 1e-6)))
            .collect::<Vec<f64>>()
    };
    match to.map(|t| t.rem_euclid(length)) {
        Some(t) if t >= a => multiples(a, t, true),
        Some(t) => [multiples(a, length, false), multiples(0.0, t, true)].concat(),
        None => [multiples(a, length, false), multiples(0.0, a, false)].concat(),
    }
}

/// A crop's file: its lap distance, zero-padded to the lap's digits so the
/// files sort by s (a tenth of a metre where `every` is not whole).
fn crop_name(s: f64, length: f64) -> String {
    let digits = format!("{:.0}", length.floor()).len();
    if (s - s.round()).abs() < 1e-6 { format!("{:0digits$.0}.png", s) } else { format!("{:0w$.1}.png", s, w = digits + 2) }
}

/// The named stretch of the lap holding `s`.
fn corner(names: &[Name], s: f64, length: f64) -> Option<&str> {
    names.iter().find(|n| (s - n.from).rem_euclid(length) <= (n.to - n.from).rem_euclid(length)).map(|n| n.name.as_str())
}

/// Where crop number `i` sits: its sheet, and its top-left pixel on it.
fn slot(i: usize, px: usize) -> (usize, [usize; 2]) {
    let k = i % (COLS * ROWS);
    let (col, row) = (k % COLS, k / COLS);
    (i / (COLS * ROWS), [GAP + col * (px + GAP), GAP + row * (px + GAP)])
}

/// A sheet's size for `n` crops of `px` (the last sheet may be shorter).
fn sheet_size(n: usize, px: usize) -> [usize; 2] {
    let cols = n.clamp(1, COLS);
    let rows = n.div_ceil(COLS).clamp(1, ROWS);
    [GAP + cols * (px + GAP), GAP + rows * (px + GAP)]
}

/// The grid point E, N of the centre of pixel (col, row) of a view (north up,
/// from its top-left corner).
fn grid_of_pixel(v: &View, col: f64, row: f64) -> [f64; 2] {
    [v.origin[0] + v.x0 + (col + 0.5) * v.res, v.origin[1] + v.y1 - (row + 0.5) * v.res]
}

/// The line turning a crop's pixels into grid points, on the crop and on
/// its sheet (`at`: the crop's top-left pixel there).
fn mapping(v: &View, at: [usize; 2]) -> String {
    let (e0, n0) = (v.origin[0] + v.x0, v.origin[1] + v.y1);
    format!(
        "{res:.4} m a pixel; crop pixel (u, v): E = {e0:.2} + (u + 0.5) * {res:.4}, N = {n0:.2} - (v + 0.5) * {res:.4}; sheet pixel (U, V): u = U - {ox}, v = V - {oy}",
        res = v.res,
        ox = at[0],
        oy = at[1]
    )
}

/// The tightest bend within `half` metres of station `i`: its radius [m]
/// and which way (None: nothing tighter than 1000 m).
fn tightest(b: &Built, i: usize, half: f64) -> Option<(f64, &'static str)> {
    let st = b.track.stations();
    let (s, len) = (st[i].s, b.track.length());
    let near = |q: &&apex_track::Station| {
        let d = (q.s - s).rem_euclid(len);
        d <= half || len - d <= half
    };
    let k = st.iter().filter(near).map(|q| q.curvature).max_by(|a, b| a.abs().total_cmp(&b.abs()))?;
    (k.abs() > 1e-3).then(|| (1.0 / k.abs(), if k > 0.0 { "left" } else { "right" }))
}

/// Metres of kerb on each side (left, right) within `half` metres of
/// station `i`.
fn kerb_metres(b: &Built, i: usize, half: f64) -> [f64; 2] {
    let st = b.track.stations();
    let len = b.track.length();
    let kinds = b.track.kerb_kinds();
    let step = len / st.len() as f64;
    let s = st[i].s;
    let mut m = [0.0; 2];
    for (j, q) in st.iter().enumerate() {
        let d = (q.s - s).rem_euclid(len);
        if d <= half || len - d <= half {
            // kerb_kinds: [right, left].
            m[0] += if kinds[j][1].is_some() { step } else { 0.0 };
            m[1] += if kinds[j][0].is_some() { step } else { 0.0 };
        }
    }
    m
}

pub fn run(server: Server, args: &[String]) -> Result<(), String> {
    if args.iter().any(|a| a == "--help") {
        println!("{USAGE}");
        return Ok(());
    }
    let o = parse(args)?;
    let e = server.entry(&o.track).map_err(|_| format!("no track {:?} (track-editor serve lists them at /api/tracks)", o.track))?;
    let build = if o.compare { Build::Preview } else { o.build };
    let main = Built::load(&server.ws, &e.info, build)?;
    let current = if o.compare { Some(Built::load(&server.ws, &e.info, Build::Current)?) } else { None };
    let layers = o.layers.clone().unwrap_or_else(|| vec![if e.photo.is_some() { Layer::Photo } else { Layer::Heightmap }]);
    let origin = main.origin();
    let mut sources = Sources::default();
    for &l in &layers {
        match server.sources(&e, l, main.build, origin) {
            Ok(s) => {
                sources.photo = sources.photo.or(s.photo);
                sources.band = sources.band.or(s.band);
                sources.dtm = sources.dtm.or(s.dtm);
                sources.dsm = sources.dsm.or(s.dsm);
                sources.heightmap = sources.heightmap.or(s.heightmap);
            }
            Err(err) => eprintln!("layer {}: {err}", l.name()),
        }
    }
    let edits = server.ws.edits_path(&e.info).and_then(|p| Edits::load(&p).ok());
    let notes = server.ws.notes_path(&e.info).and_then(|p| Notes::load(&p).ok());

    let dir = server.ws.editor_dir(&e.info.id).join("sheet");
    clear(&dir)?;
    let len = main.track.length();
    let ss = distances(len, o.every, o.from, o.to);
    let mut index = String::new();
    let _ = writeln!(
        index,
        "{} {} build{}: {} crops of {:.0} m ({} px) every {:.0} m, north up, centred on the centreline; {} sheets of {COLS} x {ROWS}",
        e.info.id,
        main.build.name(),
        if o.compare { " (the current build's edges dashed)" } else { "" },
        ss.len(),
        o.size,
        o.px,
        o.every,
        ss.len().div_ceil(COLS * ROWS)
    );
    let _ = writeln!(index, "grid: the recipe's source grid (E, N [m]); a sheet's pixel is its crop's pixel, the crop at (ox, oy) on it");
    let _ = writeln!(
        index,
        "pixels: every mapping below is for the PNG at its native size (a crop {px} x {px} px, a sheet as written). A viewer that shows a picture W px wide at W' px scales it: native u = (u' + 0.5) * W / W' - 0.5 (v likewise with the heights)\n",
        px = o.px
    );
    let mut sheet: Option<(usize, Canvas)> = None;
    let mut sheets = Vec::new();
    let finish = |sheet: Option<(usize, Canvas)>, sheets: &mut Vec<String>| -> Result<(), String> {
        if let Some((k, c)) = sheet {
            let name = format!("sheet_{k}.png");
            write_png(&dir.join(&name), &c)?;
            sheets.push(name);
        }
        Ok(())
    };
    for (i, &s) in ss.iter().enumerate() {
        let qi = main.station_at(s);
        let q = &main.track.stations()[qi];
        let c = crate::geometry::place_at(main.track.stations(), len, s, 0.0);
        let view = View { origin, x0: c.x - 0.5 * o.size, y1: c.y + 0.5 * o.size, res: o.size / o.px as f64, w: o.px, h: o.px };
        let name = corner(&main.names, s, len);
        let title = format!("S {s:.0}{} {:.0} M", name.map_or(String::new(), |n| format!(" {n}")), o.size).to_uppercase();
        let scene = Scene { view, layers: &layers, sources: &sources, overlays: &o.overlays, main: &main, compare: current.as_ref(), edits: edits.as_ref(), notes: notes.as_ref(), title };
        let crop = render::render(&scene);
        let file = crop_name(s, len);
        write_png(&dir.join(&file), &crop)?;

        let (k, at) = slot(i, o.px);
        if sheet.as_ref().is_none_or(|(sk, _)| *sk != k) {
            finish(sheet.take(), &mut sheets)?;
            let left = ss.len() - k * COLS * ROWS;
            let [w, h] = sheet_size(left.min(COLS * ROWS), o.px);
            sheet = Some((k, Canvas::new(w, h, SHEET_BACKGROUND)));
        }
        if let Some((_, c)) = sheet.as_mut() {
            blit(c, &crop, at);
        }
        let centre = grid_of_pixel(&view, 0.5 * o.px as f64 - 0.5, 0.5 * o.px as f64 - 0.5);
        let bend = tightest(&main, qi, 0.5 * o.size).map_or("straight".to_string(), |(r, d)| format!("tightest R {r:.0} m {d}"));
        let km = kerb_metres(&main, qi, 0.5 * o.size);
        let _ = writeln!(
            index,
            "s {s:>6.0}  {:<20} {file}  sheet_{k}.png at ({}, {})  centre E {:.2} N {:.2}  width {:.1} m  {bend}  kerbs within: left {:.0} m, right {:.0} m\n    {}",
            name.unwrap_or("-"),
            at[0],
            at[1],
            centre[0],
            centre[1],
            2.0 * q.half_width,
            km[0],
            km[1],
            mapping(&view, at)
        );
    }
    finish(sheet.take(), &mut sheets)?;
    let index_path = dir.join("index.txt");
    std::fs::write(&index_path, &index).map_err(|err| format!("{}: {err}", index_path.display()))?;
    println!("{} crops in {}", ss.len(), dir.display());
    for s in &sheets {
        println!("{}", dir.join(s).display());
    }
    println!("{}", index_path.display());
    Ok(())
}

/// Remove the last run's crops, sheets and index (so a shorter run leaves
/// none of an older one's), and make the folder.
fn clear(dir: &Path) -> Result<(), String> {
    if let Ok(rd) = std::fs::read_dir(dir) {
        for f in rd.flatten() {
            let n = f.file_name().to_string_lossy().into_owned();
            if n.ends_with(".png") || n == "index.txt" {
                let _ = std::fs::remove_file(f.path());
            }
        }
    }
    std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))
}

fn write_png(path: &Path, c: &Canvas) -> Result<(), String> {
    std::fs::write(path, crate::tiles::png_rgba(c.w, c.h, &c.rgba)).map_err(|e| format!("{}: {e}", path.display()))
}

/// Copy a crop onto a sheet with its top-left pixel at `at`.
fn blit(sheet: &mut Canvas, crop: &Canvas, at: [usize; 2]) {
    for row in 0..crop.h.min(sheet.h.saturating_sub(at[1])) {
        let w = crop.w.min(sheet.w.saturating_sub(at[0]));
        let src = &crop.rgba[row * crop.w * 4..(row * crop.w + w) * 4];
        let d = ((at[1] + row) * sheet.w + at[0]) * 4;
        sheet.rgba[d..d + w * 4].copy_from_slice(src);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(s: &str) -> Vec<String> {
        s.split_whitespace().map(String::from).collect()
    }

    #[test]
    fn distances_along_the_lap() {
        assert_eq!(distances(450.0, 100.0, None, None), vec![0.0, 100.0, 200.0, 300.0, 400.0]);
        // The end of the lap is the start again: not cropped twice.
        assert_eq!(distances(400.0, 100.0, None, None), vec![0.0, 100.0, 200.0, 300.0]);
        // A stretch includes its end.
        assert_eq!(distances(4446.0, 50.0, Some(1000.0), Some(1100.0)), vec![1000.0, 1050.0, 1100.0]);
        // Across the start line.
        assert_eq!(distances(1000.0, 100.0, Some(800.0), Some(100.0)), vec![800.0, 900.0, 0.0, 100.0]);
        // Round distances, whatever --from: the first multiple at or after it.
        assert_eq!(distances(4446.0, 100.0, Some(1013.0), Some(1400.0)), vec![1100.0, 1200.0, 1300.0, 1400.0]);
        assert_eq!(distances(4446.0, 50.0, Some(1013.0), Some(1099.0)), vec![1050.0]);
        // Across the line the multiples start again at 0; never the lap's end.
        assert_eq!(distances(4446.0, 100.0, Some(4350.0), Some(150.0)), vec![4400.0, 0.0, 100.0]);
        // A whole lap from --from, round to it.
        assert_eq!(distances(450.0, 100.0, Some(230.0), None), vec![300.0, 400.0, 0.0, 100.0, 200.0]);
    }

    /// Crop files are named by s, zero-padded to the lap's digits, so they
    /// sort along the lap.
    #[test]
    fn crops_named_by_s() {
        assert_eq!(crop_name(0.0, 4446.0), "0000.png");
        assert_eq!(crop_name(1300.0, 4446.0), "1300.png");
        assert_eq!(crop_name(50.0, 812.0), "050.png");
        assert_eq!(crop_name(12.5, 4446.0), "0012.5.png");
        let mut names: Vec<String> = [900.0, 1000.0, 50.0, 4400.0].iter().map(|&s| crop_name(s, 4446.0)).collect();
        names.sort();
        assert_eq!(names, ["0050.png", "0900.png", "1000.png", "4400.png"]);
    }

    #[test]
    fn crops_three_by_three_on_sheets() {
        let px = MAX_CROP;
        assert_eq!(slot(0, px), (0, [GAP, GAP]));
        assert_eq!(slot(1, px), (0, [2 * GAP + px, GAP]));
        assert_eq!(slot(5, px), (0, [3 * GAP + 2 * px, 2 * GAP + px]));
        assert_eq!(slot(9, px), (1, [GAP, GAP]));
        let [w, h] = sheet_size(9, px);
        assert!(w <= MAX_PX && h <= MAX_PX && w == h);
        assert_eq!(sheet_size(2, px), [GAP + 2 * (px + GAP), GAP + px + GAP]);
        // The last crop of a full sheet ends inside it.
        let (_, at) = slot(8, px);
        assert_eq!([at[0] + px + GAP, at[1] + px + GAP], [w, h]);
    }

    #[test]
    fn pixels_to_grid_points() {
        // A 90 m crop of 600 px (0.15 m a pixel) round frame point (10, 20),
        // the frame's origin at E 512478.3, N 5190073.4.
        let v = View { origin: [512_478.3, 5_190_073.4], x0: 10.0 - 45.0, y1: 20.0 + 45.0, res: 0.15, w: 600, h: 600 };
        // The pixel left of and above the centre, its centre 0.075 m off.
        let c = grid_of_pixel(&v, 299.0, 299.0);
        assert!((c[0] - (512_478.3 + 10.0 - 0.075)).abs() < 1e-6 && (c[1] - (5_190_073.4 + 20.0 + 0.075)).abs() < 1e-6);
        // The top-left pixel's centre.
        let tl = grid_of_pixel(&v, 0.0, 0.0);
        assert!((tl[0] - (512_478.3 - 35.0 + 0.075)).abs() < 1e-6 && (tl[1] - (5_190_073.4 + 65.0 - 0.075)).abs() < 1e-6);
        // Agrees with the frame's own pixel maths (View::px) both ways.
        let p = v.px(17.3, 4.1);
        let g = grid_of_pixel(&v, p[0] - 0.5, p[1] - 0.5);
        assert!((g[0] - (512_478.3 + 17.3)).abs() < 1e-6 && (g[1] - (5_190_073.4 + 4.1)).abs() < 1e-6);
        // The printed line says the same: E0 = origin + x0, N0 = origin + y1,
        // and a sheet pixel minus the crop's corner.
        let line = mapping(&v, [664, 8]);
        assert!(line.contains("E = 512443.30 + (u + 0.5) * 0.1500"), "{line}");
        assert!(line.contains("N = 5190138.40 - (v + 0.5) * 0.1500"), "{line}");
        assert!(line.contains("u = U - 664, v = V - 8"), "{line}");
    }

    #[test]
    fn corner_names_wrap_the_start() {
        let names = vec![Name { name: "Tarzan".into(), from: 300.0, to: 420.0 }, Name { name: "Arie Luyendyk".into(), from: 4200.0, to: 50.0 }];
        assert_eq!(corner(&names, 350.0, 4260.0), Some("Tarzan"));
        assert_eq!(corner(&names, 10.0, 4260.0), Some("Arie Luyendyk"));
        assert_eq!(corner(&names, 1000.0, 4260.0), None);
    }

    #[test]
    fn options() {
        let o = parse(&args("magny_cours --every 50 --from 1000 --to 1400 --compare --layers photo,height")).unwrap();
        assert_eq!((o.track.as_str(), o.every, o.from, o.to, o.compare), ("magny_cours", 50.0, Some(1000.0), Some(1400.0), true));
        assert_eq!(o.layers, Some(vec![Layer::Photo, Layer::Height]));
        assert_eq!(o.overlays, DEFAULT_OVERLAYS.to_vec());
        assert!(parse(&args("magny_cours --px 900")).is_err());
        assert!(parse(&args("magny_cours --grid 1,2")).is_err());
        assert!(parse(&args("--every 50")).is_err());
    }

    #[test]
    fn crops_copied_onto_a_sheet() {
        let mut sheet = Canvas::new(10, 10, [0, 0, 0, 255]);
        let crop = Canvas::new(3, 2, [9, 8, 7, 255]);
        blit(&mut sheet, &crop, [8, 9]);
        let px = |x: usize, y: usize| sheet.rgba[(y * 10 + x) * 4];
        assert_eq!((px(8, 9), px(9, 9), px(7, 9), px(8, 8)), (9, 9, 0, 0));
    }
}
