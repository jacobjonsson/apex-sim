//! `drive bench`: the preview on triple screens with a full field, once
//! per quality preset.

use crate::quality::{Check, Quality};
use crate::sound;
use apex_render::SCENE_GROUPS;
use std::fs;
use std::path::Path;
use super::display::DisplayArgs;
use super::AnyResult;
use super::preview::preview;
use super::render_loop::{RenderReport, STRETCH};
use super::summary::Context;
use super::venue::{Robot, Venue};

pub(crate) const BENCH_PATH: &str = "out/drive/bench.csv";
/// The bench's window (three 1920x1080 screens side by side) and field.
pub(crate) const BENCH_SIZE: (u32, u32) = (5760, 1080);
const BENCH_FIELD: usize = 24;

/// Where the bench writes the scene pass by group.
pub(crate) const BENCH_SCENE_PATH: &str = "out/drive/bench_scene.csv";

/// A sky the bench runs every preset under: its name, date and local
/// time.
pub(crate) struct BenchSky {
    pub(crate) name: &'static str,
    date: &'static str,
    time: &'static str,
}

/// The bench's skies (APE-141): the default June afternoon; January's
/// low sun (13.6 deg up at Brands Hatch: long shadows through every
/// cascade, bare trees), which the June bench never saw; a summer
/// evening's (about 9 deg up, from the west-north-west). The first
/// [`BENCH_DEFAULT_SKIES`] run unless `--skies` names others; `--date`,
/// `--time` or `--sun` run that sky alone.
pub(crate) const BENCH_SKIES: [BenchSky; 3] = [
    BenchSky { name: "june", date: "06-20", time: "14:00" },
    BenchSky { name: "january", date: "01-15", time: "14:00" },
    BenchSky { name: "evening", date: "06-20", time: "20:00" },
];
const BENCH_DEFAULT_SKIES: usize = 2;

/// The skies `--skies` names (a comma list or `all`), the default ones
/// without it, or none (the command line's own sky) when it set the
/// date, time or sun.
fn bench_skies(display: &DisplayArgs) -> AnyResult<Vec<&'static BenchSky>> {
    let by_hand = display.date.is_some() || display.time.is_some() || display.sun.is_some();
    match display.skies.as_deref() {
        None if by_hand => Ok(Vec::new()),
        Some(_) if by_hand => Err("bench: --skies or --date/--time/--sun, not both".into()),
        None => Ok(BENCH_SKIES[..BENCH_DEFAULT_SKIES].iter().collect()),
        Some("all") => Ok(BENCH_SKIES.iter().collect()),
        Some(list) => list
            .split(',')
            .map(|n| {
                BENCH_SKIES.iter().find(|s| s.name == n.trim()).ok_or_else(|| {
                    let names: Vec<&str> = BENCH_SKIES.iter().map(|s| s.name).collect();
                    format!("bench: no sky {n:?} (--skies takes {} or all)", names.join(", ")).into()
                })
            })
            .collect(),
    }
}

/// `bench --lap`: a run is the robot's slowest lap in the library and
/// this long for the standing start and the first stretch [s].
const LAP_START: f64 = 10.0;
/// Where `bench --lap` writes its stretches.
const BENCH_LAP_PATH: &str = "out/drive/bench_lap.csv";

/// How long `bench --lap` runs on `venue`'s track [s]: a whole lap.
fn lap_seconds(venue: &Venue) -> AnyResult<f64> {
    let id = venue.track_id.as_deref().ok_or("bench --lap needs a track from the library (its robot_lap)")?;
    let lib = apex_track::TrackLibrary::load(Path::new("data"))?;
    let [_, slowest] = lib.get(id).and_then(|e| e.robot_lap).ok_or_else(|| format!("bench --lap: {id} has no robot_lap in the library"))?;
    Ok(slowest + LAP_START)
}

/// `bench --lap`'s stretches: each run's slowest, the high preset's
/// side by side per sky, and all of them in [`BENCH_LAP_PATH`].
fn print_lap_stretches(runs: &[(&str, Quality, RenderReport, Vec<Check>)]) -> AnyResult<()> {
    println!("\nwhole lap in {STRETCH:.0} s stretches (GPU ms per frame, mean over the stretch):");
    println!("  slowest stretch per run:");
    let mut csv = String::from("sky,quality,t_start_s,t_end_s,s_start_m,s_end_m,frames,gpu_frame_ms,shadows_ms,shadow_car_ms,shadow_track_ms,shadow_circuit_ms,scene_ms\n");
    for (sky, quality, r, _) in runs {
        for x in &r.stretches {
            csv += &format!(
                "{sky},{},{:.2},{:.2},{:.0},{:.0},{},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4}\n",
                quality.name(),
                x.t[0],
                x.t[1],
                x.s[0],
                x.s[1],
                x.frames,
                x.frame_ms,
                x.shadow_ms,
                x.cascade_ms[0],
                x.cascade_ms[1],
                x.cascade_ms[2],
                x.scene_ms
            );
        }
        let mean = r.gpu.map_or(0.0, |g| g.frame_ms);
        if let Some(w) = r.stretches.iter().max_by(|a, b| a.frame_ms.total_cmp(&b.frame_ms)) {
            println!(
                "    {sky:<8} {:<7} {:>4.0}-{:<4.0} s  {:>5.0}-{:<5.0} m  frame {:.3} (run {mean:.3})  shadows {:.3} (car {:.3} track {:.3} circuit {:.3})  scene {:.3}",
                quality.name(),
                w.t[0],
                w.t[1],
                w.s[0],
                w.s[1],
                w.frame_ms,
                w.shadow_ms,
                w.cascade_ms[0],
                w.cascade_ms[1],
                w.cascade_ms[2],
                w.scene_ms
            );
        }
    }
    let high: Vec<&(&str, Quality, RenderReport, Vec<Check>)> = runs.iter().filter(|r| r.1 == Quality::High).collect();
    if let Some(first) = high.first() {
        print!("  high, by stretch (frame / shadows / scene):\n    t [s]     s [m]     ");
        for (sky, ..) in &high {
            print!("  {sky:<20}");
        }
        println!();
        for (k, x) in first.2.stretches.iter().enumerate() {
            print!("    {:>3.0}-{:<4.0}  {:>5.0}-{:<5.0}", x.t[0], x.t[1], x.s[0], x.s[1]);
            for (_, _, r, _) in &high {
                match r.stretches.get(k) {
                    Some(y) => print!("  {:.3} {:.3} {:.3}  ", y.frame_ms, y.shadow_ms, y.scene_ms),
                    None => print!("  {:<20}", "-"),
                }
            }
            println!();
        }
    }
    fs::write(BENCH_LAP_PATH, csv)?;
    println!("bench stretches: {BENCH_LAP_PATH}");
    Ok(())
}

/// The preview on triple screens with a full field, once per quality
/// preset, low to high, under each of the bench's skies, and a table of
/// what each measured.
pub(crate) fn bench(venue: &Venue, seconds: f64, display: &DisplayArgs, record: &Path, robot: Robot, summary: Option<&Context>) -> AnyResult<()> {
    if venue.track.is_none() {
        return Err("drive bench needs a track (the field drives on it)".into());
    }
    let seconds = if display.lap { lap_seconds(venue)? } else { seconds };
    // Held over every preset (the previews nest in it, `gpu_lock`).
    let gpu = apex_platform::gpu_lock::acquire("drive bench")?;
    // (the sky's name, its display args): the command line's own sky
    // alone when it set one.
    let skies: Vec<(&str, DisplayArgs)> = match bench_skies(display)? {
        v if v.is_empty() => vec![("custom", display.clone())],
        v => v.iter().map(|s| (s.name, DisplayArgs { date: Some(s.date.into()), time: Some(s.time.into()), ..display.clone() })).collect(),
    };
    let mut runs = Vec::new();
    for (sky, sky_args) in &skies {
        for quality in Quality::ALL {
            let args = DisplayArgs {
                quality: Some(quality),
                triple: true,
                size: Some(display.size.unwrap_or(BENCH_SIZE)),
                field: Some(display.field.unwrap_or(BENCH_FIELD)),
                shots: None,
                sound: sound::SoundArgs { enabled: false, ..display.sound },
                ..sky_args.clone()
            };
            println!("\n=== bench: {} quality, {sky} sky ===", quality.name());
            let (report, checks) = match preview(venue, seconds, &args, None, record, robot) {
                Ok(run) => run,
                Err(e) => {
                    if let Some(s) = summary {
                        s.bench(venue, &runs, &Err(e.to_string().into()))?;
                    }
                    return Err(e);
                }
            };
            runs.push((*sky, quality, report, checks));
        }
    }
    let (w, h) = runs[0].2.size;
    println!(
        "\nbench: {}, triple screens {w}x{h}, {} cars, {seconds:.0} s per preset and sky (GPU ms per frame, mean unless marked; shadows split by cascade):",
        venue.track_id.as_deref().unwrap_or("track"),
        runs[0].2.field
    );
    println!("  sky      sun   quality  fps   frame  p99    max    shadows car   track circuit mirrors scene  effects depth  AO     SSR    post   draws  M tris  cpu p99  budget");
    let mut csv = String::from(
        "sky,sun_elevation_deg,quality,width,height,cars,fps,gpu_frame_ms,gpu_p50_ms,gpu_p99_ms,gpu_max_ms,shadows_ms,shadow_car_ms,shadow_track_ms,shadow_circuit_ms,mirrors_ms,scene_ms,effects_ms,depth_ms,ao_ms,ssr_ms,post_ms,draws,shadow_draws,triangles,cpu_p50_ms,cpu_p99_ms,cars_full,cars_mid,cars_far,budget\n",
    );
    let mut failed = Vec::new();
    for (sky, quality, r, checks) in &runs {
        let verdict = if checks.is_empty() {
            "n/a"
        } else if checks.iter().all(Check::pass) {
            "PASS"
        } else {
            failed.push(format!("{} ({sky})", quality.name()));
            "FAIL"
        };
        let g = r.gpu.unwrap_or_default();
        let c = g.cascade_ms;
        let d = r.draws;
        println!(
            "  {:<8} {:>4.1}  {:<7} {:>4.0}  {:.3}  {:.3}  {:.3}  {:.3}   {:.3} {:.3} {:.3}   {:.3}   {:.3}  {:.3}   {:.3}  {:.3}  {:.3}  {:.3}  {:>5.0}  {:>6.2}  {:.2}     {verdict}",
            sky,
            r.sun_elevation_deg,
            quality.name(),
            r.fps,
            g.frame_ms,
            g.frame_p99_ms,
            g.frame_max_ms,
            g.shadow_ms,
            c[0],
            c[1],
            c[2],
            g.mirror_ms,
            g.scene_ms,
            g.effects_ms,
            g.depth_ms,
            g.ao_ms,
            g.ssr_ms,
            g.post_ms,
            d.draws,
            d.triangles / 1e6,
            r.cpu_ms.1
        );
        csv += &format!(
            "{sky},{:.1},{},{},{},{},{:.1},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.0},{:.0},{:.0},{:.3},{:.3},{:.2},{:.2},{:.2},{verdict}\n",
            r.sun_elevation_deg,
            quality.name(),
            r.size.0,
            r.size.1,
            r.field,
            r.fps,
            g.frame_ms,
            g.frame_p50_ms,
            g.frame_p99_ms,
            g.frame_max_ms,
            g.shadow_ms,
            c[0],
            c[1],
            c[2],
            g.mirror_ms,
            g.scene_ms,
            g.effects_ms,
            g.depth_ms,
            g.ao_ms,
            g.ssr_ms,
            g.post_ms,
            d.draws,
            d.shadow_draws,
            d.triangles,
            r.cpu_ms.0,
            r.cpu_ms.1,
            r.field_lods[0],
            r.field_lods[1],
            r.field_lods[2]
        );
    }
    fs::create_dir_all("out/drive")?;
    fs::write(BENCH_PATH, csv)?;
    println!("bench table: {BENCH_PATH}");
    println!("{}", gpu.summary());
    if display.lap {
        print_lap_stretches(&runs)?;
    }
    if runs.iter().any(|r| r.2.scene_profile.is_some()) {
        let counted = runs.iter().any(|r| r.2.scene_profile.is_some_and(|p| p.group_pixels_m.iter().any(|&m| m > 0.0)));
        println!("\nscene pass by group (GPU ms per frame, all views{}):", if counted { "; M pixels shaded" } else { "" });
        print!("  sky      quality ");
        for name in SCENE_GROUPS {
            print!(" {name:>9}");
        }
        println!();
        let mut csv = String::from("sky,quality,group,ms,pixels_m\n");
        for (sky, quality, r, _) in &runs {
            let Some(p) = r.scene_profile else { continue };
            print!("  {sky:<8} {:<7} ", quality.name());
            for (k, name) in SCENE_GROUPS.iter().enumerate() {
                print!(" {:>9.3}", p.group_ms[k]);
                csv += &format!("{sky},{},{name},{:.4},{:.3}\n", quality.name(), p.group_ms[k], p.group_pixels_m[k]);
            }
            if counted {
                print!("\n  {:<16} ", "");
                for m in p.group_pixels_m {
                    print!(" {:>8.2}M", m);
                }
            }
            println!();
        }
        fs::write(BENCH_SCENE_PATH, csv)?;
        println!("scene by group: {BENCH_SCENE_PATH}");
    }
    let verdict = if failed.is_empty() { Ok(()) } else { Err(format!("GPU over budget at {} quality", failed.join(", ")).into()) };
    if let Some(s) = summary {
        s.bench(venue, &runs, &verdict)?;
    }
    verdict
}
