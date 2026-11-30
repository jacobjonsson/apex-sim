use crate::autopilot::Plan;
use crate::hud;
use crate::laps::{self, wheel_contacts};
use crate::replay::{TapeWriter, Taped};
use apex_track::{LapTimer, Material};
use apex_vehicle::car::{FL, FR, RL, RR};
use apex_tire::thermal::ZERO_CELSIUS;
use apex_vehicle::{Car, CarOutput, TireModel, GRAVITY};
use std::path::Path;
use std::time::Instant;
use super::AnyResult;
use super::shared::PHYSICS_HZ;
use super::steer_stats::{SteeringLap, SteeringWatch};
use apex_platform::ffb_policy;
use super::step_meter::StepMeter;
use super::summary::{LapSession, ThermalLap};
use super::targets::{BAND_PACE_SHARE, CarTargets};
use super::venue::{Pace, Robot, Venue, format_lap, marshal_robot, save_replay, surface_text};

#[derive(Default)]
struct FloorWatch {
    lowest: Option<[f64; 4]>,
    touchdowns: usize,
    steps_touching: usize,
    steps: usize,
    peak: f64,
    touching: bool,
}

impl FloorWatch {
    fn add(&mut self, out: &CarOutput) {
        let a = &out.aero;
        let [hf, hr] = a.attitude.ride_height;
        let [lf, lr] = a.axle_line_height;
        if [hf, hr] != [0.0; 2] {
            let l = self.lowest.get_or_insert([hf, hr, lf, lr]);
            *l = [l[0].min(hf), l[1].min(hr), l[2].min(lf), l[3].min(lr)];
        }
        self.steps += 1;
        let touching = a.plank_skids > 0;
        if touching {
            self.steps_touching += 1;
            self.peak = self.peak.max(a.plank_force);
            if !self.touching {
                self.touchdowns += 1;
            }
        }
        self.touching = touching;
    }

    fn text(&self) -> Option<String> {
        let l = self.lowest?;
        Some(format!(
            "lowest ride height {:.1} mm front, {:.1} mm rear (against the axle line {:.1} / {:.1}); plank on the ground {} times, {:.2} % of the time, peak {:.0} N",
            l[0] * 1e3,
            l[1] * 1e3,
            l[2] * 1e3,
            l[3] * 1e3,
            self.touchdowns,
            100.0 * self.steps_touching as f64 / self.steps.max(1) as f64,
            self.peak
        ))
    }
}

fn lap_band_text(venue: &Venue, robot: Robot, timer: &LapTimer, pace_g: f64) -> Option<String> {
    let id = venue.track_id.as_deref()?;
    let targets = match CarTargets::for_car(Path::new("data"), &venue.car_file) {
        Ok(t) => t?,
        Err(e) => return Some(format!("lap band: {e}")),
    };
    let band = targets.lap_band(id)?;
    let judged = robot.pace == Some(Pace::Grip(BAND_PACE_SHARE)) && !robot.centreline;
    let pace = if judged { format!("at the car's full grip, {pace_g:.2} g: the pace the band is judged at") } else { format!("at {pace_g:.2} g; the band is judged at --pace grip:{BAND_PACE_SHARE}") };
    let best = timer.laps.iter().filter(|l| l.valid()).map(|l| l.time).min_by(f64::total_cmp);
    let lap = best.map_or("no valid lap".into(), |b| format!("best lap {}, {}", format_lap(b), band.verdict(b)));
    Some(format!("lap band at {id}: {} (driver pace; {}); {lap} (robot {pace})", band.text(), band.source))
}

fn plank_wear_text(car: &Car, start: &[f64], per: &str) -> Option<String> {
    let plank = car.definition().params.plank.as_ref()?;
    plank.wear_depth_per_n_m()?;
    let now = car.plank_wear();
    let worn: Vec<String> = now.iter().zip(start.iter().chain(std::iter::repeat(&0.0))).map(|(n, s)| format!("{:.2}", (n - s) * 1e6)).collect();
    let deepest = now.iter().copied().fold(0.0, f64::max);
    let most = now.iter().zip(start.iter().chain(std::iter::repeat(&0.0))).map(|(n, s)| n - s).fold(0.0, f64::max);
    let limit = match plank.wear_limit_mm.map(|l| l * 1e-3) {
        Some(l) if deepest > l => format!(" of {:.1} mm allowed: OVER THE LIMIT", l * 1e3),
        Some(l) if most > 0.0 => format!(" of {:.1} mm allowed, reached in {:.0} more {per} at this rate", l * 1e3, (l - deepest) / most),
        Some(l) => format!(" of {:.1} mm allowed", l * 1e3),
        None => String::new(),
    };
    Some(format!("skids worn {} um (front to back), deepest {:.2} um all told{limit}", worn.join(" / "), deepest * 1e6))
}

pub(crate) fn headless_laps(venue: &Venue, laps: usize, robot: Robot, record: &Path, log: &mut Vec<LapSession>) -> AnyResult<()> {
    let track = venue.track.as_ref().ok_or("drive lap needs a track")?;
    let mut car = venue.new_car();
    let mut tape = TapeWriter::new(&venue.replay_header("robot (drive lap)"));
    let planning = Instant::now();
    let mut pilot = robot.pilot(venue);
    let planning = planning.elapsed().as_secs_f64();
    let pace_g = pilot.plan().map(|p| p.grip.lateral / GRAVITY);
    let mut barriers = venue.barriers();
    let mut marshal = crate::marshal::Marshal::default();
    let mut worst_line: f64 = 0.0;
    let mut tires = TireLapStats::new(&car);
    let mut steering = SteeringWatch::new(1.0 / f64::from(PHYSICS_HZ), ffb_policy::RAMP_IN.as_secs_f64());
    let mut steering_laps: Vec<SteeringLap> = Vec::new();
    let mut thermal_laps: Vec<ThermalLap> = Vec::new();
    let mut timer = LapTimer::new();
    let dt = 1.0 / f64::from(PHYSICS_HZ);
    let mut out = CarOutput::default();
    let mut worst_offset: f64 = 0.0;
    let (mut lap_margin, mut margin) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    let mut outermost = f64::NEG_INFINITY;
    let mut hint = None;
    let mut floor = FloorWatch::default();
    let wall = Instant::now();
    let mut t = 0.0;
    let a = venue.tires.ambient;
    println!(
        "robot driving {laps} timed laps of {} ({:.0} m), cornering at {:.2} g; air {:.0} degC, road {:.0} degC, tires {}{}{}",
        track.name(),
        track.length(),
        pilot.corner_accel / GRAVITY,
        a.air - ZERO_CELSIUS,
        a.road - ZERO_CELSIUS,
        if venue.tires.warm { "warm" } else { "at ambient" },
        if venue.tires.thermal_grip { "" } else { " (grip not affected)" },
        if venue.tires.model == TireModel::Brush { ", brush model" } else { "" },
    );
    println!("  {}", surface_text(track));
    match pilot.plan() {
        Some(plan) => {
            let refined = plan.refinement.map_or(String::new(), |r| {
                format!(", refined towards minimum time ({} of {} bumps kept round {} corners; minimum curvature alone {})", r.kept, r.tried, r.corners, format_lap(r.before))
            });
            let kerbs = plan.kerbs.map_or(String::new(), |onto| format!(" (on the kerbs: the wheels up to {onto:.2} m past it there)"));
            println!(
                "  racing line: minimum curvature with the line {:.2} m inside the track edge{kerbs}{refined}, {:.0} m long; speed profile predicts {} (the centreline: {}; planned in {:.0} ms)",
                plan.inset,
                plan.line.length,
                format_lap(plan.predicted_lap()),
                format_lap(Plan::centreline(track, &venue.def, plan.grip.lateral / GRAVITY).predicted_lap()),
                planning * 1e3
            )
        }
        None => println!("  centreline robot (pure pursuit, top speed {:.0} km/h)", pilot.max_speed * 3.6),
    }
    println!("  fuel: {}", venue.fuel_text());
    println!("  brakes: {}", venue.brakes_text());
    if venue.tires.cold_engine {
        println!("  engine: cold, off, at {:.0} degC; per lap the oil and coolant temperature as it ends", a.air - ZERO_CELSIUS);
    }
    let (mut engine_ran, mut engine_warm) = (None, None);
    println!("  per lap: mean tire surface / carcass temperature [degC], mean hot pressure [kPa], mean / lowest thermal grip; front | rear");
    println!("           mean heat a tire takes (slip into the surface + into the carcass + rolling) and loses (air from the surface + from the carcass + road + rim)");
    if car.brake_temperatures().is_some() {
        println!(
            "           mean brake disc temperature (coolest..hottest) [degC], lowest pad friction on the brakes against the window's; front | rear; brakes {}",
            if venue.tires.warm_brakes { "warm" } else { "at ambient" }
        );
    }
    let mut lap_fuel = car.fuel();
    let limit = 600.0 * laps as f64;
    let mut meter = StepMeter::on_this_thread();
    while timer.laps.len() < laps {
        meter.begin();
        crate::walls::before_step(&mut barriers, &mut car);
        marshal_robot(&mut marshal, venue, &mut car, &mut tape, &mut pilot, dt);
        let controls = pilot.controls(track, &mut Taped { car: &mut car, tape: &mut tape }, &out, dt);
        tape.step(&controls);
        out = car.step(&controls, dt);
        meter.end();
        t += dt;
        if engine_ran.is_none() && !out.drivetrain.stalled && venue.tires.cold_engine {
            engine_ran = Some(t);
            println!("  engine running after {t:.2} s, {:.0} degC", car.engine_temperature() - ZERO_CELSIUS);
        }
        if engine_warm.is_none() && venue.tires.cold_engine && car.engine_temperature() >= venue.def.params.engine.oil.warm {
            engine_warm = Some(t);
            println!("  engine warm (thermostat) after {t:.0} s, lap {}", timer.laps.len() + 1);
        }
        let loc = track.locate(car.state.position, hint);
        hint = Some(loc.index);
        worst_offset = worst_offset.max(loc.offset.abs());
        if !timer.laps.is_empty() {
            worst_line = worst_line.max(pilot.line_error(track, loc).abs());
        }
        tires.add(&car, &out);
        floor.add(&out);
        let on_kerb = [FL, FR].iter().any(|&i| track.material_at(out.corners[i].contact) == Material::Kerb);
        steering.add(out.steering_torque, on_kerb, loc.s);
        let ev = timer.update(track, car.state.position, Some(&wheel_contacts(&car, &out)), t);
        if timer.in_progress().is_some() {
            lap_margin = lap_margin.max(timer.limits().margin());
            outermost = timer.limits().beyond.iter().copied().fold(outermost, f64::max);
        }
        if let Some(i) = ev.invalidated {
            println!("  track limits at s = {:.0} m: lap {} invalid", i.s, timer.laps.len() + 1);
        }
        if let Some(lap) = ev.lap {
            let (text, thermal) = tires.take(&car);
            println!("  lap {}: {}  {text}", timer.laps.len(), format_lap(lap.time));
            thermal_laps.push(thermal);
            let steer = steering.take();
            println!("         {}", steer.text());
            println!("         ffb: {}", steer.ffb_text(&venue.def.params.steering));
            steering_laps.push(steer);
            println!(
                "         sectors {}  {}, most-inside tire {:.2} m inside the edge",
                laps::sectors_text(&lap.sectors),
                laps::validity_text(&lap),
                -lap_margin
            );
            if let (Some(before), Some(now), Some(tank)) = (lap_fuel, car.fuel(), venue.def.params.fuel) {
                let used = before - now;
                println!(
                    "         fuel {:.3} kg ({:.3} l, {:.1} l/100 km), {:.2} l left",
                    used,
                    used / tank.density_kg_per_l,
                    used / tank.density_kg_per_l / track.length() * 1e5,
                    now / tank.density_kg_per_l
                );
                lap_fuel = Some(now);
            }
            if venue.tires.cold_engine {
                println!("         engine {:.1} degC", car.engine_temperature() - ZERO_CELSIUS);
            }
            margin = margin.max(lap_margin);
            lap_margin = f64::NEG_INFINITY;
        }
        if t > limit {
            log.push(LapSession::of(&timer, &steering_laps, &thermal_laps, t, wall, worst_offset, worst_line, outermost).with_cost(&meter).with_pace(pace_g));
            return Err("robot stopped making progress".into());
        }
    }
    println!(
        "{:.0} s simulated in {:.2} s ({:.0}x real time); furthest from the centreline {:.1} m, from the robot's line {:.2} m (after lap 1)",
        t,
        wall.elapsed().as_secs_f64(),
        t / wall.elapsed().as_secs_f64(),
        worst_offset,
        worst_line
    );
    meter.print();
    log.push(LapSession::of(&timer, &steering_laps, &thermal_laps, t, wall, worst_offset, worst_line, outermost).with_cost(&meter).with_pace(pace_g));
    let valid = timer.laps.iter().filter(|l| l.valid()).count();
    let best = timer.best_sectors().map(|b| b.map_or("--.---".into(), |t| hud::sector_text(Some(t))));
    println!(
        "{valid}/{} laps valid; best sectors {} / {} / {}, ideal lap {}; closest to the track limits: {:.2} m inside; outermost tire {:.2} m {} the edge",
        timer.laps.len(),
        best[0],
        best[1],
        best[2],
        hud::lap_text(timer.ideal()),
        -margin,
        outermost.abs(),
        if outermost > 0.0 { "past" } else { "inside" }
    );
    if let Some(text) = lap_band_text(venue, robot, &timer, pilot.corner_accel / GRAVITY) {
        println!("{text}");
    }
    if let Some(text) = floor.text() {
        println!("{text}");
    }
    if let Some(text) = plank_wear_text(&car, &[], "runs") {
        println!("plank over the run: {text}; {:.2} mm^3 lost", car.plank_lost() * 1e9);
    }
    if marshal.rescues > 0 {
        println!("the marshal put the robot back on the track {} times", marshal.rescues);
    }
    save_replay(tape, &car, record);
    Ok(())
}

#[derive(Debug, Default)]
struct TireLapStats {
    steps: f64,
    sums: [[f64; 4]; 2],
    heat: [[f64; 7]; 2],
    lowest: [f64; 2],
    brakes: Option<BrakeLapStats>,
    plank_at_start: Vec<f64>,
    pads_at_start: Option<[f64; 4]>,
}

#[derive(Debug, Clone, PartialEq)]
struct LapWear {
    plank: Vec<f64>,
    pads: Option<[f64; 4]>,
}

#[derive(Debug, Clone, Copy)]
struct BrakeLapStats {
    disc_sum: [f64; 2],
    hottest: [f64; 2],
    coolest: [f64; 2],
    friction: [f64; 2],
    pad_hottest: [f64; 2],
    caliper_hottest: [f64; 2],
    travel: [f64; 2],
    energy: [f64; 2],
}

impl TireLapStats {
    fn new(car: &Car) -> Self {
        Self { lowest: [f64::INFINITY; 2], plank_at_start: car.plank_wear().to_vec(), pads_at_start: car.pad_thickness(), ..Self::default() }
    }

    fn wear(&self, car: &Car) -> LapWear {
        LapWear {
            plank: car.plank_wear().iter().zip(&self.plank_at_start).map(|(now, start)| now - start).collect(),
            pads: self.pads_at_start.zip(car.pad_thickness()).map(|(start, now)| [0, 1, 2, 3].map(|i| start[i] - now[i])),
        }
    }

    fn add(&mut self, car: &Car, out: &CarOutput) {
        self.steps += 1.0;
        for i in [FL, FR, RL, RR] {
            let axle = usize::from(i >= RL);
            let w = car.wheel(i);
            let s = &mut self.sums[axle];
            s[0] += 0.5 * w.thermal().surface;
            s[1] += 0.5 * w.thermal().carcass;
            s[2] += 0.5 * w.pressure();
            s[3] += 0.5 * out.corners[i].wheel.thermal_grip;
            let h = &out.corners[i].wheel.heat;
            let flows = [h.slip_to_surface, h.slip_to_carcass, h.rolling, h.surface_to_air, h.carcass_to_air, h.to_road, h.to_rim];
            for (sum, f) in self.heat[axle].iter_mut().zip(flows) {
                *sum += 0.5 * f;
            }
            self.lowest[axle] = self.lowest[axle].min(out.corners[i].wheel.thermal_grip);
        }
        if let Some(temps) = car.brake_temperatures() {
            let b = self.brakes.get_or_insert(BrakeLapStats {
                disc_sum: [0.0; 2],
                hottest: [f64::NEG_INFINITY; 2],
                coolest: [f64::INFINITY; 2],
                friction: [f64::INFINITY; 2],
                pad_hottest: [f64::NEG_INFINITY; 2],
                caliper_hottest: [f64::NEG_INFINITY; 2],
                travel: [0.0; 2],
                energy: [0.0; 2],
            });
            for i in [FL, FR, RL, RR] {
                let axle = usize::from(i >= RL);
                let (t, c) = (temps[i], &out.corners[i].brake);
                b.disc_sum[axle] += 0.5 * t.disc;
                b.hottest[axle] = b.hottest[axle].max(t.disc);
                b.coolest[axle] = b.coolest[axle].min(t.disc);
                b.pad_hottest[axle] = b.pad_hottest[axle].max(t.pad);
                b.caliper_hottest[axle] = b.caliper_hottest[axle].max(t.caliper);
                b.travel[axle] = b.travel[axle].max(c.pedal_travel);
                b.energy[axle] += 0.5 * c.power / f64::from(PHYSICS_HZ);
                if c.capacity > 0.0 {
                    b.friction[axle] = b.friction[axle].min(c.friction);
                }
            }
        }
    }

    fn take(&mut self, car: &Car) -> (String, ThermalLap) {
        let n = self.steps.max(1.0);
        let c = |k: f64| k - ZERO_CELSIUS;
        let thermal = ThermalLap {
            tire_surface_c: [0, 1].map(|a| c(self.sums[a][0] / n)),
            tire_carcass_c: [0, 1].map(|a| c(self.sums[a][1] / n)),
            tire_pressure_kpa: [0, 1].map(|a| self.sums[a][2] / n / 1e3),
            thermal_grip: [0, 1].map(|a| self.sums[a][3] / n),
            lowest_thermal_grip: self.lowest,
            disc_mean_c: self.brakes.map(|b| [0, 1].map(|a| c(b.disc_sum[a] / n))),
            disc_hottest_c: self.brakes.map(|b| [0, 1].map(|a| c(b.hottest[a]))),
        };
        let axle = |a: usize| {
            let s = self.sums[a];
            format!(
                "{:.0}/{:.0} degC {:.0} kPa grip {:.3}/{:.3}",
                s[0] / n - ZERO_CELSIUS,
                s[1] / n - ZERO_CELSIUS,
                s[2] / n / 1e3,
                s[3] / n,
                self.lowest[a]
            )
        };
        let mut line = format!("{} | {}", axle(0), axle(1));
        let heat = |a: usize| {
            let h = self.heat[a].map(|x| x / n);
            format!("in {:.0} + {:.0} + {:.0} W, out {:.0} + {:.0} + {:.0} + {:.0} W", h[0], h[1], h[2], h[3], h[4], h[5], h[6])
        };
        line += &format!("
         tire heat {} | {}", heat(0), heat(1));
        if let Some(b) = &self.brakes {
            let axle = |a: usize| {
                let friction = if b.friction[a].is_finite() { format!("{:.3}", b.friction[a]) } else { "-".into() };
                format!(
                    "{:.0} degC ({:.0}..{:.0}) friction {friction}",
                    b.disc_sum[a] / n - ZERO_CELSIUS,
                    b.coolest[a] - ZERO_CELSIUS,
                    b.hottest[a] - ZERO_CELSIUS
                )
            };
            line += &format!("\n         brake discs {} | {}", axle(0), axle(1));
            let worn = self.wear(car).pads;
            let wear = |a: usize| match (worn, car.pad_thickness()) {
                (Some(w), Some(e)) => {
                    let k = 2 * a;
                    format!(", pads -{:.1} um ({:.2} mm left)", w[k].max(w[k + 1]) * 1e6, e[k].min(e[k + 1]) * 1e3)
                }
                _ => String::new(),
            };
            let axle = |a: usize| {
                format!(
                    "{:.0} kJ, pads to {:.0} degC, calipers to {:.0} degC, pedal travel to {:.0} %{}",
                    b.energy[a] / 1e3,
                    b.pad_hottest[a] - ZERO_CELSIUS,
                    b.caliper_hottest[a] - ZERO_CELSIUS,
                    b.travel[a] * 100.0,
                    wear(a)
                )
            };
            line += &format!("\n         brakes {} | {}", axle(0), axle(1));
        }
        if let Some(text) = plank_wear_text(car, &self.plank_at_start, "laps") {
            line += &format!("\n         plank {text}");
        }
        *self = Self::new(car);
        (line, thermal)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_vehicle::aero::PlankParams;
    use apex_vehicle::{CarDefinition, Controls};

    fn ff1600_with_a_low_plank() -> Car {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let mut def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").unwrap();
        def.params.plank = Some(PlankParams {
            skids: vec![[0.0, 0.0, 0.004]],
            stiffness: 2e5,
            damping: 2e3,
            friction: 0.4,
            wear_mm3_per_n_m: Some(0.05),
            skid_area_mm2: Some(2000.0),
            wear_limit_mm: None,
        });
        let mut car = Car::new(def);
        car.set_speed(30.0);
        car
    }

    #[test]
    fn the_wear_of_each_lap_adds_up_to_the_runs() {
        let mut car = ff1600_with_a_low_plank();
        let (plank_before, pads_before) = (car.plank_wear().to_vec(), car.pad_thickness().unwrap());
        let mut stats = TireLapStats::new(&car);
        let mut laps = Vec::new();
        let dt = 1.0 / f64::from(PHYSICS_HZ);
        for k in 0..6000 {
            let braking = k % 1500 < 600;
            let controls = Controls { brake: if braking { 1.0 } else { 0.0 }, throttle: if braking { 0.0 } else { 1.0 }, ..Default::default() };
            let out = car.step(&controls, dt);
            stats.add(&car, &out);
            if k % 1000 == 999 {
                laps.push(stats.wear(&car));
                stats.take(&car);
            }
        }
        let plank: Vec<f64> = (0..plank_before.len()).map(|i| laps.iter().map(|l| l.plank[i]).sum()).collect();
        let pads = [0, 1, 2, 3].map(|i| laps.iter().map(|l| l.pads.unwrap()[i]).sum::<f64>());
        let total_plank: Vec<f64> = car.plank_wear().iter().zip(&plank_before).map(|(n, s)| n - s).collect();
        let total_pads = [0, 1, 2, 3].map(|i| pads_before[i] - car.pad_thickness().unwrap()[i]);
        println!("plank per lap summed {plank:?}, over the run {total_plank:?}; pads {pads:?}, {total_pads:?}");
        assert!(total_plank.iter().all(|&w| w > 0.0), "the test plank should wear: {total_plank:?}");
        assert!(total_pads.iter().all(|&w| w > 0.0), "the pads should wear: {total_pads:?}");
        for (lap, run) in plank.iter().zip(&total_plank).chain(pads.iter().zip(&total_pads)) {
            assert!((lap - run).abs() <= 1e-12 * run, "laps add up to {lap:e}, the run wore {run:e}");
        }
    }
}
