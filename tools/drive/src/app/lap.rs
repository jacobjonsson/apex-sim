//! `drive lap`: headless robot laps and their per-lap report.

use apex_core::math::Vec3;
use crate::autopilot::Plan;
use crate::race;
use crate::hud;
use crate::laps::{self, wheel_contacts};
use crate::replay::{TapeWriter, Taped};
use crate::field::board::FocusContact;
use crate::field::{self, Field};
use apex_track::{LapTimer, Material};
use apex_vehicle::car::{FL, FR, RL, RR};
use apex_tire::thermal::ZERO_CELSIUS;
use apex_vehicle::{Car, CarOutput, TireModel, GRAVITY};
use std::path::Path;
use std::time::Instant;
use super::AnyResult;
use super::racing::{QUALIFYING_GRACE, finish_session, format_lap, marshal_focus, print_contact, race_step, touch_after, touch_before, traffic};
use super::shared::PHYSICS_HZ;
use super::steer_stats::{SteeringLap, SteeringWatch};
use apex_platform::ffb::FfbConfig;
use super::summary::{LapSession, ThermalLap};
use super::venue::{Robot, Venue, save_replay, surface_text};

/// The robot drives `laps` timed laps headless, as fast as the CPU
/// allows: a check that the track and car work together.
/// The floor over a run (cars with an aero map or a plank, APE-211):
/// lowest ride heights, measured over the ground and against the axle
/// line; plank contact (touchdowns, time on it, peak force).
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

/// What the plank's skids wore since `start` (each skid's wear then
/// [m]), front to back [um], and the deepest against the car file's
/// limit, with how many more of `per` (laps, runs) reach it at this
/// rate (APE-236); None for a car whose plank does not wear.
fn plank_wear_text(car: &Car, start: &[f64], per: &str) -> Option<String> {
    let plank = car.definition().params.plank.as_ref()?;
    plank.wear_depth_per_n_m()?;
    let now = car.plank_wear();
    let worn: Vec<String> = now.iter().zip(start.iter().chain(std::iter::repeat(&0.0))).map(|(n, s)| format!("{:.2}", (n - s) * 1e6)).collect();
    let deepest = now.iter().copied().fold(0.0, f64::max);
    let most = now.iter().zip(start.iter().chain(std::iter::repeat(&0.0))).map(|(n, s)| n - s).fold(0.0, f64::max);
    let limit = match plank.wear_limit_mm.map(|l| l * 1e-3) {
        Some(l) if deepest > l => format!(" of {:.1} mm allowed: OVER THE LIMIT", l * 1e3),
        // How long the plank lasts at this rate (a lap's, or the run's).
        Some(l) if most > 0.0 => format!(" of {:.1} mm allowed, reached in {:.0} more {per} at this rate", l * 1e3, (l - deepest) / most),
        Some(l) => format!(" of {:.1} mm allowed", l * 1e3),
        None => String::new(),
    };
    Some(format!("skids worn {} um (front to back), deepest {:.2} um all told{limit}", worn.join(" / "), deepest * 1e6))
}

pub(crate) fn headless_laps(venue: &Venue, laps: usize, robot: Robot, record: &Path, log: &mut Vec<LapSession>) -> AnyResult<Option<race::Director>> {
    let track = venue.track.as_ref().ok_or("drive lap needs a track")?;
    let mut car = venue.new_car();
    let mut tape = TapeWriter::new(&venue.replay_header("robot (drive lap)"));
    let planning = Instant::now();
    let mut pilot = robot.pilot(venue);
    let planning = planning.elapsed().as_secs_f64();
    // The other robots (`--field`), from the grid behind this one,
    // touching it and each other.
    let mut field = venue.new_field(&pilot);
    let mut contact = venue.track.as_ref().map(|t| field::touching(&car, &mut field, &venue.def, t, venue.walls()));
    let mut race = field::RaceWatch::default();
    let mut marshal = field::marshal::Marshal::default();
    // Largest distance from the line the robot follows once the first
    // lap is done (lap 1 includes joining the line from the grid) [m].
    let mut worst_line: f64 = 0.0;
    let mut tires = TireLapStats::default();
    // The rim torque per lap (APE-371).
    let mut steering = SteeringWatch::new(1.0 / f64::from(PHYSICS_HZ), FfbConfig::default().ramp_in.as_secs_f64());
    let mut steering_laps: Vec<SteeringLap> = Vec::new();
    let mut thermal_laps: Vec<ThermalLap> = Vec::new();
    let mut timer = LapTimer::new();
    let dt = 1.0 / f64::from(PHYSICS_HZ);
    let mut out = CarOutput::default();
    let mut worst_offset: f64 = 0.0;
    // Closest the car came to all four tires off (most-inside tire's
    // distance past the edge; negative = inside), per lap and overall.
    let (mut lap_margin, mut margin) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    // Furthest any one tire went past the edge (inside of its tread;
    // negative = every tire stayed on the track) [m].
    let mut outermost = f64::NEG_INFINITY;
    let mut hint = None;
    let mut floor = FloorWatch::default();
    let wall = Instant::now();
    let mut t = 0.0;
    let a = venue.tires.ambient;
    println!(
        "robot driving {} of {} ({:.0} m), cornering at {:.2} g; air {:.0} degC, road {:.0} degC, tires {}{}{}",
        match venue.race {
            Some(r) if r.is_qualifying() => format!("{:.0} minutes of qualifying as #{}", f64::from(r.qualifying) / 60.0, venue.number()),
        Some(r) => format!("a {}-lap race from slot {} as #{}", r.laps, venue.grid_slot.map_or(1, |k| k + 1), venue.number()),
            None => format!("{laps} timed laps"),
        },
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
            println!(
                "  racing line: minimum curvature with the line {:.2} m inside the track edge{refined}, {:.0} m long; speed profile predicts {} (the centreline: {}; planned in {:.0} ms)",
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
    // When the engine first ran, and its oil reached the thermostat [s].
    let (mut engine_ran, mut engine_warm) = (None, None);
    println!("  per lap: mean tire surface / carcass temperature [degC], mean hot pressure [kPa], mean / lowest thermal grip; front | rear");
    println!("           mean heat a tire takes (slip into the surface + into the carcass + rolling) and loses (air from the surface + from the carcass + road + rim)");
    if car.brake_temperatures().is_some() {
        println!(
            "           mean brake disc temperature (coolest..hottest) [degC], lowest pad friction on the brakes against the window's; front | rear; brakes {}",
            if venue.tires.warm_brakes { "warm" } else { "at ambient" }
        );
    }
    // Fuel aboard as the lap began [kg] (APE-189).
    let mut lap_fuel = car.fuel();
    // A race (`--race`) runs to the flag and everyone home (or a
    // minute after the flag), whatever `laps` says.
    let racing = venue.race;
    let qualifying = racing.is_some_and(|r| r.is_qualifying());
    let running = |timer: &LapTimer, contact: &Option<FocusContact>| match contact.as_ref().and_then(|c| c.race.as_ref()) {
        Some(r) => !r.done(if r.is_qualifying() { QUALIFYING_GRACE } else { 60.0 }),
        None => timer.laps.len() < laps,
    };
    let limit = match racing {
        Some(r) if r.is_qualifying() => f64::from(r.qualifying) + 600.0,
        Some(r) => 600.0 * f64::from(r.laps + 1),
        None => 600.0 * laps as f64,
    };
    while running(&timer, &contact) {
        touch_before(&mut contact, &mut car);
        race_step(&mut contact, Some(&mut pilot));
        marshal_focus(&mut marshal, venue, &mut car, &contact, &mut tape, &mut pilot, dt);
        let controls = pilot.controls_in_traffic(track, &mut Taped { car: &mut car, tape: &mut tape }, &out, traffic(&contact), 0, dt);
        tape.step(&controls);
        out = car.step(&controls, dt);
        touch_after(&mut contact, &car, dt);
        t += dt;
        if engine_ran.is_none() && !out.drivetrain.stalled && venue.tires.cold_engine {
            engine_ran = Some(t);
            println!("  engine running after {t:.2} s, {:.0} degC", car.engine_temperature() - ZERO_CELSIUS);
        }
        if engine_warm.is_none() && venue.tires.cold_engine && car.engine_temperature() >= venue.def.params.engine.oil.warm {
            engine_warm = Some(t);
            println!("  engine warm (thermostat) after {t:.0} s, lap {}", timer.laps.len() + 1);
        }
        let loc = track.locate(car.position, hint);
        hint = Some(loc.index);
        worst_offset = worst_offset.max(loc.offset.abs());
        if !timer.laps.is_empty() {
            worst_line = worst_line.max(pilot.line_error(track, loc).abs());
        }
        tires.add(&car, &out);
        floor.add(&out);
        let on_kerb = [FL, FR].iter().any(|&i| track.material_at(out.corners[i].contact) == Material::Kerb);
        steering.add(out.steering_torque, on_kerb);
        let ev = timer.update(track, car.position, Some(&wheel_contacts(&car, &out)), t);
        if timer.in_progress().is_some() {
            lap_margin = lap_margin.max(timer.limits().margin());
            outermost = timer.limits().beyond.iter().copied().fold(outermost, f64::max);
        }
        if let Some(i) = ev.invalidated {
            println!("  track limits at s = {:.0} m: lap {} invalid", i.s, timer.laps.len() + 1);
        }
        field.step(track, dt);
        if !field.is_empty() {
            race.update(track, t, &car, contact.as_ref().is_some_and(|c| !c.contacts.is_empty()), &field);
        }
        if let Some(lap) = ev.lap {
            let (text, thermal) = tires.take(&car);
            println!("  lap {}: {}  {text}", timer.laps.len(), format_lap(lap.time));
            thermal_laps.push(thermal);
            let steer = steering.take();
            println!("         {}", steer.text());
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
            log.push(LapSession::of(qualifying, &timer, &steering_laps, &thermal_laps, t, wall, worst_offset, worst_line, outermost));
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
    log.push(LapSession::of(qualifying, &timer, &steering_laps, &thermal_laps, t, wall, worst_offset, worst_line, outermost));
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
    if let Some(text) = floor.text() {
        println!("{text}");
    }
    if let Some(text) = plank_wear_text(&car, &[], "runs") {
        println!("plank over the run: {text}; {:.2} mm^3 lost", car.plank_lost() * 1e9);
    }
    if !field.is_empty() {
        print_field_laps(&field);
        println!("{}", race.summary(&field));
    }
    finish_session(&contact)?;
    print_contact(&contact);
    save_replay(tape, &car, (!field.is_empty()).then(|| field.digest()), record);
    Ok(contact.and_then(|c| c.race))
}

/// `drive lap --field N`: each robot's laps, best and valid count, and
/// what the field cost the physics thread.
fn print_field_laps(field: &Field) {
    println!("field (car number = grid slot):");
    for r in &field.rivals {
        let valid = r.timer.laps.iter().filter(|l| l.valid()).count();
        let laps: Vec<String> = r.timer.laps.iter().map(|l| format_lap(l.time)).collect();
        let contact = if r.touched > 0 { format!("; {:.2} s in contact, deepest {:.0} mm, hardest {:.1} kN", r.touched as f64 * 1e-3, r.deepest * 1e3, r.hardest / 1e3) } else { String::new() };
        let upright = if r.car.orientation.rotate(Vec3::Z).z > 0.5 { "" } else { ", UPSIDE DOWN" };
        let rescued = if r.marshal.rescues > 0 { format!(", put back on the track {} times", r.marshal.rescues) } else { String::new() };
        println!("  #{:<2} slot {:>2}: {}/{} laps valid, best {}  [{}]{contact}{rescued}{upright}", r.number, r.slot + 1, valid, r.timer.laps.len(), hud::lap_text(r.timer.best()), laps.join(", "));
    }
    if let Some(t) = field.timing() {
        println!("  physics: {t}");
    }
}

/// Tire temperatures, pressures and thermal grip averaged over a lap
/// (per axle) for `drive lap`.
#[derive(Debug, Default)]
struct TireLapStats {
    steps: f64,
    /// Per axle: surface, carcass, gas pressure, grip sums; lowest grip.
    sums: [[f64; 4]; 2],
    /// Per axle, a tire's mean heat flows summed over the steps [W]
    /// (APE-383): slip into the surface, slip into the carcass, rolling;
    /// to the air from the surface, from the carcass, to the road, to the
    /// rim.
    heat: [[f64; 7]; 2],
    lowest: [f64; 2],
    /// Per axle (APE-188): disc temperature sum, hottest and coolest
    /// disc [K], lowest pad friction relative to the window's; None for
    /// constant-friction brakes.
    brakes: Option<BrakeLapStats>,
    /// Each plank skid's wear at the lap's start [m] (APE-236; empty
    /// without a plank).
    plank_at_start: Vec<f64>,
}

#[derive(Debug, Clone, Copy)]
struct BrakeLapStats {
    disc_sum: [f64; 2],
    hottest: [f64; 2],
    coolest: [f64; 2],
    friction: [f64; 2],
    /// Per axle (APE-222): hottest pad and caliper [K], longest pedal
    /// travel [share of the stroke], the most worn pad's friction
    /// material at the lap's start [m] and the energy through each
    /// of the axle's brakes [J].
    pad_hottest: [f64; 2],
    caliper_hottest: [f64; 2],
    travel: [f64; 2],
    pads_at_start: Option<[f64; 4]>,
    energy: [f64; 2],
}

impl TireLapStats {
    fn add(&mut self, car: &Car, out: &CarOutput) {
        if self.steps == 0.0 {
            self.lowest = [f64::INFINITY; 2];
            // Before this step's wear: near enough.
            self.plank_at_start = car.plank_wear().to_vec();
        }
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
                // Before this step's wear: near enough.
                pads_at_start: car.pad_thickness(),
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
                // Only where the brake is in use.
                if c.capacity > 0.0 {
                    b.friction[axle] = b.friction[axle].min(c.friction);
                }
            }
        }
    }

    /// The lap's summary, for the console and `--summary`; starts the
    /// next lap. `car` as the lap ends.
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
            let wear = |a: usize| match (b.pads_at_start, car.pad_thickness()) {
                (Some(s), Some(e)) => {
                    let k = 2 * a;
                    let worn = (s[k] - e[k]).max(s[k + 1] - e[k + 1]);
                    format!(", pads -{:.1} um ({:.2} mm left)", worn * 1e6, e[k].min(e[k + 1]) * 1e3)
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
        *self = Self::default();
        (line, thermal)
    }
}
