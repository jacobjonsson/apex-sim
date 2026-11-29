mod encode;
mod fixtures;
mod font;
mod image;
mod score;

use std::path::{Path, PathBuf};
use std::process::ExitCode;

use image::{DiffStats, Img, Rect, RectSpec, grid};

const DEFAULT_MAX_SIDE: usize = 2000;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() || args.iter().any(|a| a == "--help" || a == "-h") {
        println!("{}", usage());
        return ExitCode::SUCCESS;
    }
    match run(&args) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("shots: {e}");
            ExitCode::FAILURE
        }
    }
}

const USAGE: &str = "\
Screenshot tool for checking graphics work without Python: each command
writes one PNG (small enough to read in one step) and prints its path
and any numbers.

  shots crop IN OUT --rect R [--zoom Z]
      a detail of IN, enlarged with crisp (nearest-neighbour) pixels
  shots side OUT IN1 IN2 [...] [--labels a,b,...] [--rect R] [--zoom Z] [--cols N]
      images side by side (or a grid of N columns), each labelled (by
      default with its file name); with --rect all cropped to the same
      detail first: before / after of one spot
  shots diff A B OUT [--rect R] [--threshold T] [--side]
      a heat map of where B differs from A (over A, dimmed), the change's
      bounding box outlined; prints the mean and largest difference, the
      share of pixels changed by more than T (default 8 of 255) and the
      bounding box (also as a fractional --rect, to crop it next).
      --side: A | B | heat map side by side
  shots sheet DIR OUT [--cols N] [--width W]
      every PNG in DIR (by name), shrunk into a labelled contact sheet,
      N columns (default 4), each thumbnail W px wide (default: what fits)
  shots fixtures BASE NOW OUT [--noise DIR] [--threshold T]
      two `drive fixtures` runs (their output directories) compared image
      by image, buffer by buffer: identical (SHA-256), within the noise
      (a second run of the base, --noise BASE/twice: changed pixels and
      mean difference at most twice its, past small floors) or changed;
      for each image that moved, base | now | heat map and a mask of the
      changed pixels (past T, default 2 of 255) under OUT/<scene>/, its
      mean, max, share changed, PSNR and SSIM, and per scene the suspected
      render pass (the earliest buffer that changed: depth, object,
      normals, albedo, material, shadow, occlusion, beauty). OUT/report.md
      and report.json; exits 1 when any image changed

R is x,y,w,h in pixels, or fractions of the image's size when any value
has a decimal point (`--rect 0.4,0.3,0.2,0.2`) or every value is 0 or 1
(`--rect 0,0,1,1` is the whole image); a px suffix forces pixels
(`--rect 0,0,1,1px`). Output's longest side is
held to 2,000 px, what an agent sees unshrunk (`--max N` changes it,
`--max 0` lifts it); a zoom that would pass it is reduced, and the zoom
used is printed.";

fn usage() -> String {
    let (commands, notes) = USAGE.split_once("

R is").unwrap_or((USAGE, ""));
    format!("{commands}
{}

R is{notes}", score::USAGE)
}

#[derive(Debug, Default)]
struct Args {
    paths: Vec<PathBuf>,
    rect: Option<RectSpec>,
    zoom: Option<f64>,
    cols: Option<usize>,
    labels: Option<Vec<String>>,
    threshold: Option<u8>,
    width: Option<usize>,
    max_side: Option<usize>,
    side: bool,
    noise: Option<PathBuf>,
}

fn parse(args: &[String]) -> Result<Args, String> {
    let mut out = Args::default();
    let mut it = args.iter();
    while let Some(a) = it.next() {
        let mut value = |what: &str| it.next().cloned().ok_or_else(|| format!("{a} needs {what}"));
        let number = |v: String| v.parse::<f64>().map_err(|_| format!("{a} wants a number, got {v:?}"));
        let count = |v: String| v.parse::<usize>().map_err(|_| format!("{a} wants a whole number, got {v:?}"));
        match a.as_str() {
            "--rect" => out.rect = Some(RectSpec::parse(&value("x,y,w,h")?)?),
            "--zoom" => {
                let z = number(value("a factor")?)?;
                if !(z > 0.0 && z <= 64.0) {
                    return Err(format!("--zoom wants a factor above 0 and up to 64, got {z}"));
                }
                out.zoom = Some(z);
            }
            "--cols" => out.cols = Some(count(value("a column count")?)?.max(1)),
            "--labels" => out.labels = Some(value("labels a,b,...")?.split(',').map(str::to_string).collect()),
            "--threshold" => {
                let t = count(value("a level 0-254")?)?;
                out.threshold = Some(u8::try_from(t).ok().filter(|&t| t < 255).ok_or("--threshold is 0 to 254")?);
            }
            "--width" => out.width = Some(count(value("a width in pixels")?)?.max(1)),
            "--max" => out.max_side = Some(count(value("a size in pixels")?)?),
            "--side" => out.side = true,
            "--noise" => out.noise = Some(PathBuf::from(value("a directory")?)),
            s if s.starts_with("--") => return Err(format!("unknown option {s} (see --help)")),
            _ => out.paths.push(PathBuf::from(a)),
        }
    }
    Ok(out)
}

fn run(args: &[String]) -> Result<(), String> {
    let (cmd, rest) = args.split_first().ok_or("no command")?;
    if cmd == "score" {
        let code = score::cli(rest)?;
        if code != 0 {
            std::process::exit(i32::from(code));
        }
        return Ok(());
    }
    let a = parse(rest)?;
    let max_side = a.max_side.unwrap_or(DEFAULT_MAX_SIDE);
    let paths = |n: usize, what: &str| -> Result<(), String> {
        if a.paths.len() == n { Ok(()) } else { Err(format!("{cmd} wants {what} (see --help)")) }
    };
    match cmd.as_str() {
        "crop" => {
            paths(2, "IN OUT --rect x,y,w,h")?;
            let spec = a.rect.ok_or("crop needs --rect x,y,w,h")?;
            crop(&a.paths[0], &a.paths[1], spec, a.zoom.unwrap_or(1.0), max_side)
        }
        "side" => {
            if a.paths.len() < 2 {
                return Err("side wants OUT IN1 [IN2 ...]".into());
            }
            side(&a.paths[0], &a.paths[1..], &a, max_side)
        }
        "diff" => {
            paths(3, "A B OUT")?;
            diff(&a.paths[0], &a.paths[1], &a.paths[2], &a, max_side)
        }
        "sheet" => {
            paths(2, "DIR OUT")?;
            sheet(&a.paths[0], &a.paths[1], &a, max_side)
        }
        "fixtures" => {
            paths(3, "BASE NOW OUT")?;
            let threshold = a.threshold.unwrap_or(fixtures::DEFAULT_THRESHOLD);
            let report = fixtures::compare(&a.paths[0], &a.paths[1], &a.paths[2], a.noise.as_deref(), threshold)?;
            fixtures::print(&report, &a.paths[2]);
            match report.changed() {
                0 => Ok(()),
                n => Err(format!("{n} image(s) changed beyond the noise (see {})", a.paths[2].join("report.md").display())),
            }
        }
        other => Err(format!("unknown command {other:?}: crop, side, diff, sheet, fixtures or score (see --help)")),
    }
}

fn zoom_note(asked: f64, used: f64) -> String {
    if used + 1e-9 < asked { format!("zoom {used:.2} (asked {asked}, held to the size cap; --max to change)") } else { format!("zoom {used:.2}") }
}

fn wrote(out: &Path, img: &Img, note: &str) {
    println!("wrote {} ({}x{}){}", out.display(), img.width, img.height, if note.is_empty() { String::new() } else { format!(", {note}") });
}

fn crop(input: &Path, out: &Path, spec: RectSpec, zoom: f64, max_side: usize) -> Result<(), String> {
    let img = Img::load(input)?;
    let r = spec.resolve(img.width, img.height)?;
    let c = img.crop(r);
    let mut factor = zoom;
    if max_side > 0 {
        factor = factor.min(max_side as f64 / c.width.max(c.height) as f64);
    }
    let z = c.scale(factor);
    z.save(out)?;
    println!("crop {r} (x,y,w,h) of {} ({}x{})", input.display(), img.width, img.height);
    wrote(out, &z, &zoom_note(zoom, factor));
    Ok(())
}

fn label_for(path: &Path) -> String {
    path.file_name().map_or_else(|| path.display().to_string(), |n| n.to_string_lossy().into_owned())
}

fn load_cropped(path: &Path, rect: Option<RectSpec>) -> Result<Img, String> {
    let img = Img::load(path)?;
    Ok(match rect {
        Some(spec) => {
            let r = spec.resolve(img.width, img.height)?;
            println!("  {}: {}x{}, crop {r}", path.display(), img.width, img.height);
            img.crop(r)
        }
        None => img,
    })
}

fn side(out: &Path, inputs: &[PathBuf], a: &Args, max_side: usize) -> Result<(), String> {
    let mut tiles = Vec::new();
    for (i, p) in inputs.iter().enumerate() {
        let label = a.labels.as_ref().and_then(|l| l.get(i)).cloned().unwrap_or_else(|| label_for(p));
        tiles.push((load_cropped(p, a.rect)?, label));
    }
    let zoom = a.zoom.unwrap_or(1.0);
    let (img, used) = grid(&tiles, a.cols.unwrap_or(tiles.len()), zoom, max_side);
    img.save(out)?;
    wrote(out, &img, &zoom_note(zoom, used));
    Ok(())
}

fn diff(pa: &Path, pb: &Path, out: &Path, a: &Args, max_side: usize) -> Result<(), String> {
    let threshold = a.threshold.unwrap_or(8);
    let (ia, ib) = (Img::load(pa)?, Img::load(pb)?);
    let (full_w, full_h) = (ia.width, ia.height);
    let (ia, ib, offset) = match a.rect {
        Some(spec) => {
            if (ia.width, ia.height) != (ib.width, ib.height) {
                return Err(format!("the images differ in size: {}x{} and {}x{}", ia.width, ia.height, ib.width, ib.height));
            }
            let r = spec.resolve(ia.width, ia.height)?;
            println!("comparing crop {r} (x,y,w,h)");
            (ia.crop(r), ib.crop(r), (r.x, r.y))
        }
        None => (ia, ib, (0, 0)),
    };
    let (d, s) = image::diff(&ia, &ib, threshold)?;
    let heat = image::heat_map(&ia, &d, threshold, s.p99, s.bbox);
    let share = 100.0 * s.changed as f64 / s.total.max(1) as f64;
    let heat_label = format!("diff >{threshold}: {share:.2}% changed, mean {:.2}, max {}", s.mean, s.max);
    let tiles = if a.side {
        vec![(ia, format!("A {}", label_for(pa))), (ib, format!("B {}", label_for(pb))), (heat, heat_label)]
    } else {
        vec![(heat, heat_label)]
    };
    let cols = a.cols.unwrap_or(tiles.len());
    let (img, used) = grid(&tiles, cols, a.zoom.unwrap_or(1.0), max_side);
    img.save(out)?;
    report(&s, threshold, offset, (full_w, full_h));
    wrote(out, &img, &if used < 1.0 { format!("tiles at {used:.2}x") } else { String::new() });
    Ok(())
}

fn report(s: &DiffStats, threshold: u8, (ox, oy): (usize, usize), (w, h): (usize, usize)) {
    println!("mean abs difference {:.3} (of 255, all channels), max {}", s.mean, s.max);
    println!(
        "changed (> {threshold}): {} of {} px = {:.3} %",
        s.changed,
        s.total,
        100.0 * s.changed as f64 / s.total.max(1) as f64
    );
    match s.bbox {
        Some(b) => {
            let r = Rect { x: b.x + ox, y: b.y + oy, ..b };
            let f = |v: usize, side: usize| v as f64 / side as f64;
            println!(
                "change bbox {r} (x,y,w,h) = --rect {:.3},{:.3},{:.3},{:.3}; heat scale: white at {} and above",
                f(r.x, w),
                f(r.y, h),
                f(r.w, w),
                f(r.h, h),
                s.p99
            );
        }
        None => println!("no change above the threshold"),
    }
}

fn sheet(dir: &Path, out: &Path, a: &Args, max_side: usize) -> Result<(), String> {
    let mut files: Vec<PathBuf> = std::fs::read_dir(dir)
        .map_err(|e| format!("{}: {e}", dir.display()))?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().is_some_and(|x| x.eq_ignore_ascii_case("png")))
        .filter(|p| !same_file(p, out))
        .collect();
    files.sort();
    if files.is_empty() {
        return Err(format!("no PNG files in {}", dir.display()));
    }
    let mut tiles = Vec::new();
    for p in &files {
        match Img::load(p) {
            Ok(img) => {
                println!("  {:>3}  {} ({}x{})", tiles.len() + 1, label_for(p), img.width, img.height);
                tiles.push((img, label_for(p)));
            }
            Err(e) => eprintln!("  skipped {e}"),
        }
    }
    if tiles.is_empty() {
        return Err(format!("no readable PNG files in {}", dir.display()));
    }
    let widest = tiles.iter().map(|t| t.0.width).max().unwrap_or(1);
    let zoom = a.width.map_or(1.0, |w| w as f64 / widest as f64);
    let cols = a.cols.unwrap_or(4);
    let (img, used) = grid(&tiles, cols, zoom, max_side);
    img.save(out)?;
    let thumb = (widest as f64 * used).round();
    wrote(out, &img, &format!("{} images, {} columns, thumbnails {thumb} px wide", tiles.len(), cols.min(tiles.len())));
    Ok(())
}

fn same_file(a: &Path, b: &Path) -> bool {
    match (a.canonicalize(), b.canonicalize()) {
        (Ok(x), Ok(y)) => x == y,
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn strings(s: &[&str]) -> Vec<String> {
        s.iter().map(|s| s.to_string()).collect()
    }

    #[test]
    fn options_parse() {
        let a = parse(&strings(&["out.png", "a.png", "b.png", "--rect", "1,2,3,4", "--zoom", "3", "--labels", "x,y"])).unwrap();
        assert_eq!(a.paths.len(), 3);
        assert_eq!(a.rect, Some(RectSpec::Pixels([1, 2, 3, 4])));
        assert_eq!(a.zoom, Some(3.0));
        assert_eq!(a.labels, Some(vec!["x".to_string(), "y".to_string()]));
        assert!(parse(&strings(&["--zoom"])).is_err());
        assert!(parse(&strings(&["--bogus"])).is_err());
        assert!(parse(&strings(&["--threshold", "300"])).is_err());
    }

    #[test]
    fn usage_lists_every_command() {
        assert!(usage().starts_with("Screenshot tool"));
        assert!(usage().contains("shots sheet DIR OUT"));
        assert!(usage().contains("shots score judge OUT") && usage().contains("

R is x,y,w,h"));
    }

    #[test]
    fn commands_write_pngs_end_to_end() {
        let dir = std::env::temp_dir().join(format!("apex-shots-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let a = Img::new(64, 48, [30, 60, 90]);
        let mut b = a.clone();
        b.fill(Rect { x: 8, y: 8, w: 4, h: 4 }, [250, 0, 0]);
        let (pa, pb) = (dir.join("a.png"), dir.join("b.png"));
        a.save(&pa).unwrap();
        b.save(&pb).unwrap();
        let s = |v: &[&Path]| v.iter().map(|p| p.display().to_string()).collect::<Vec<_>>();
        let out = dir.join("out");
        let mut cmd = s(&[Path::new("crop"), &pb, &out.join("crop.png")]);
        cmd.extend(strings(&["--rect", "8,8,4,4", "--zoom", "4"]));
        run(&cmd).unwrap();
        let c = Img::load(&out.join("crop.png")).unwrap();
        assert_eq!((c.width, c.height), (16, 16));
        assert!(c.px.iter().all(|&p| p == [250, 0, 0]));
        run(&s(&[Path::new("side"), &out.join("side.png"), &pa, &pb])).unwrap();
        let mut cmd = s(&[Path::new("diff"), &pa, &pb, &out.join("diff.png")]);
        cmd.push("--side".into());
        run(&cmd).unwrap();
        run(&s(&[Path::new("sheet"), &dir, &out.join("sheet.png")])).unwrap();
        for f in ["side.png", "diff.png", "sheet.png"] {
            assert!(Img::load(&out.join(f)).is_ok(), "{f}");
        }
        std::fs::remove_dir_all(&dir).ok();
    }
}
