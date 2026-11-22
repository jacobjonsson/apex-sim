//! The track and car a session runs in (`Venue`), the robot driver's
//! settings, a practice session run again on F5, and the track library
//! list.

use crate::autopilot::{Autopilot, Plan};
use crate::replay::{self, TapeWriter};
use crate::pads;
use apex_track::{Material, Track, TrackLibrary};
use apex_tire::Ambient;
use apex_tire::thermal::ZERO_CELSIUS;
use apex_vehicle::car::{FL, FR, RL, RR};
use apex_vehicle::{Car, CarDefinition, DriverAids, PedalSensor, TireModel, GRAVITY};
use std::path::Path;
use std::sync::Arc;
use super::{AnyResult, FuelArg};
use super::shared::PHYSICS_HZ;

/// A practice session in `venue`: `run(venue)` runs it and hands back
/// how it ended; restarted (F5), it runs again from the start, the
/// carried pads (APE-238) read again as the session before left them.
pub(crate) fn practice(venue: &Venue, mut run: impl FnMut(&Venue) -> AnyResult<Ended>) -> AnyResult<()> {
    let mut venue = venue.clone();
    loop {
        if !run(&venue)?.restart {
            return Ok(());
        }
        venue = venue.resolve_pads()?;
    }
}

/// `--pads new|carried|MM` (APE-238), or the front end's Pads.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum PadsArg {
    New,
    /// What the last `drive` session with the car ended with
    /// (`pads::PADS_PATH`).
    Carried,
    /// All four at this thickness [mm].
    Millimetres(f64),
}

/// Which robot drives `drive preview` / `drive lap`.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct Robot {
    /// The old centreline robot instead of the racing line.
    pub(crate) centreline: bool,
    /// Planned lateral (and racing-line braking) acceleration; None: the
    /// car's reference pace.
    pub(crate) pace: Option<Pace>,
    /// `--kerbs M` (APE-377): the racing line runs onto the kerbs, the
    /// wheels up to this far past the asphalt's edge [m].
    pub(crate) kerbs: Option<f64>,
}

/// `--pace G` or `--pace grip[:SHARE]`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Pace {
    /// This lateral acceleration [g].
    G(f64),
    /// This share of the car's own grip (APE-438): its ramp-steer limit
    /// ([`Autopilot::grip_of`]), so a car with more grip is driven
    /// faster.
    Grip(f64),
}

impl std::str::FromStr for Pace {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, String> {
        let positive = |v: &str, what: &str| v.parse::<f64>().ok().filter(|x| *x > 0.0 && x.is_finite()).ok_or_else(|| format!("--pace {s:?}: expected {what}"));
        match s.strip_prefix("grip") {
            Some("") => Ok(Self::Grip(Autopilot::GRIP_SHARE)),
            Some(rest) => rest.strip_prefix(':').map_or_else(
                || Err(format!("--pace {s:?}: expected G or grip[:SHARE]")),
                |share| positive(share, "a positive share of the car's grip after grip:, e.g. grip:0.85").map(Self::Grip),
            ),
            None => positive(s, "a positive lateral g, or grip[:SHARE]").map(Self::G),
        }
    }
}

impl Robot {
    /// The racing-line pace in the car of `def` [g].
    pub(crate) fn pace_for(self, def: &CarDefinition) -> f64 {
        match self.pace {
            Some(Pace::G(g)) => g,
            Some(Pace::Grip(share)) => share * Autopilot::grip_of(def),
            None => Autopilot::reference_pace(def),
        }
    }

    pub(crate) fn pilot(self, venue: &Venue) -> Autopilot {
        let pace = self.pace_for(&venue.def);
        if let Some(Pace::Grip(share)) = self.pace {
            println!("robot pace from the car's grip: {share} x {:.4} g (ramp steer at 72 km/h) = {pace:.4} g", pace / share);
        }
        match (&venue.track, self.centreline) {
            (Some(track), false) => Autopilot::racing(track, &venue.def, pace, self.kerbs),
            _ => {
                let mut pilot = Autopilot::new();
                if self.pace.is_some() {
                    pilot.corner_accel = pace * GRAVITY;
                    pilot.max_speed = 60.0;
                }
                pilot
            }
        }
    }
}

/// The car and where it drives.
#[derive(Debug, Clone)]
pub(crate) struct Venue {
    pub(crate) def: CarDefinition,
    pub(crate) track: Option<Arc<Track>>,
    pub(crate) tires: TireStart,
    /// A stalled engine cranks by itself once the clutch is free.
    pub(crate) auto_start: bool,
    /// Where the car and track came from (relative to data/) and the
    /// `--wet` override: what a replay needs to rebuild the venue.
    pub(crate) car_file: String,
    pub(crate) track_file: Option<String>,
    /// The track's library id (None: the proving ground, or a file the
    /// library does not list).
    pub(crate) track_id: Option<String>,
    pub(crate) wet: Option<f64>,
    /// Barrier hits bend the car (`--damage`, APE-31).
    pub(crate) damage: bool,
    /// The track's barriers as walls (APE-29), built on first use.
    pub(crate) walls: Arc<std::sync::OnceLock<Option<Arc<apex_vehicle::contact::WallMap>>>>,
    /// `--fuel` (APE-189); None: none.
    pub(crate) fuel_arg: Option<FuelArg>,
    /// The car's fuel at the start [kg] ([`Self::refuel`]); None: none
    /// carried, the car as its `[mass]` weighs it.
    pub(crate) fuel: Option<f64>,
    /// The reference robot's fuel per lap [kg] and predicted lap [s]
    /// here, planned on first use (None off a track or without a tank).
    pub(crate) fuel_plan: Arc<std::sync::OnceLock<Option<(f64, f64)>>>,
    /// `--pads` (APE-238); resolved into [`Self::pads`] before each
    /// session ([`Self::resolve_pads`]).
    pub(crate) pads_arg: Option<PadsArg>,
    /// The driver's pads at the start [m]; None: new. The robot always
    /// starts on new pads.
    pub(crate) pads: Option<[f64; 4]>,
    /// What the driver's brake pedal measures (the config's
    /// `brake_long_pedal`); the robot's is force.
    pub(crate) brake_pedal: PedalSensor,
    /// The driver's aids switched on (the config's `abs`,
    /// `traction_control` and `stability_control`, APE-264); the robot
    /// drives with every aid its car has.
    pub(crate) aids: DriverAids,
    /// Water in the car's brake fluid [%] (`--fluid-age`), set into
    /// `def`; None: the car file's.
    pub(crate) fluid_water: Option<f64>,
    /// Practice starts the driver in the pit lane ([`Self::pit_box`]):
    /// `drive` and the front end; the robot modes start at the track's
    /// start position.
    pub(crate) pit_start: bool,
}

/// Weather and the tires' (and brakes') state at the start of a
/// session.
#[derive(Debug, Clone, Copy)]
pub(crate) struct TireStart {
    pub(crate) ambient: Ambient,
    /// Start the tires at the optimum (as after an out-lap) instead of
    /// at ambient.
    pub(crate) warm: bool,
    /// Start the brakes in their pads' window (as after an out-lap)
    /// instead of at ambient (APE-222; `--warm-tires` warmed both before).
    pub(crate) warm_brakes: bool,
    /// The driver's engine starts off, its oil and coolant at the
    /// air's temperature (APE-259; `--cold-engine`), instead of warm
    /// and idling. The robot's engine starts warm.
    pub(crate) cold_engine: bool,
    /// Temperature and pressure change the grip.
    pub(crate) thermal_grip: bool,
    /// Force model (`--tire-model`).
    pub(crate) model: TireModel,
}

impl Default for TireStart {
    fn default() -> Self {
        Self { ambient: Ambient::default(), warm: false, warm_brakes: false, cold_engine: false, thermal_grip: true, model: TireModel::MagicFormula }
    }
}

impl Venue {
    /// The car `car_file` on the track `track` names (Some(None): the
    /// library's default track; None: the proving ground), both
    /// relative to `data`, as the command line asks for them.
    pub(crate) fn open(data: &Path, car_file: &str, track: Option<Option<&str>>, tires: TireStart, auto_start: bool, wet: Option<f64>) -> AnyResult<Self> {
        let def = CarDefinition::load(data, car_file)?;
        Car::new(def.clone()).set_tire_model(tires.model).map_err(|e| format!("--tire-model {}: {e} ({car_file})", tires.model))?;
        let (selection, mut track) = match track {
            None => (None, None),
            Some(arg) => {
                let (sel, track) = Track::open(data, arg)?;
                (Some(sel), Some(track))
            }
        };
        if let (Some(t), Some(w)) = (track.as_mut(), wet) {
            t.set_wetness(w);
        }
        let track = track.map(Arc::new);
        let (track_file, track_id) = selection.map_or((None, None), |s| (Some(s.file), s.id));
        Ok(Self { def, track, tires, auto_start, car_file: car_file.to_string(), track_file, track_id, wet, damage: false, walls: Arc::default(), fuel_arg: None, fuel: None, fuel_plan: Arc::default(), pads_arg: None, pads: None, brake_pedal: PedalSensor::Force, aids: DriverAids::default(), fluid_water: None, pit_start: false })
    }

    /// The reference robot's fuel per lap [kg] and its predicted lap
    /// [s] on this track (`Plan::fuel_per_lap`), planned once; None
    /// off a track or for a car without a tank.
    pub(crate) fn fuel_estimate(&self) -> Option<(f64, f64)> {
        *self.fuel_plan.get_or_init(|| {
            let plan = Plan::reference(self.track.as_ref()?, &self.def);
            Some((plan.fuel_per_lap(&self.def)?, plan.predicted_lap()))
        })
    }

    /// The car's fuel for this session (APE-189): `--fuel` (litres, a
    /// share or a full tank); else none (the car as `[mass]` weighs it).
    pub(crate) fn refuel(mut self) -> AnyResult<Self> {
        let tank = self.def.params.fuel;
        self.fuel = match (self.fuel_arg, tank) {
            (None, None) => None,
            (Some(_), None) => return Err(format!("--fuel: {} has no [fuel] tank", self.car_file).into()),
            (Some(FuelArg::Full), Some(t)) => Some(t.capacity()),
            (Some(FuelArg::Share(x)), Some(t)) => Some(x.clamp(0.0, 1.0) * t.capacity()),
            (Some(FuelArg::Litres(l)), Some(t)) if l <= t.capacity_l => Some(l * t.density_kg_per_l),
            (Some(FuelArg::Litres(l)), Some(t)) => return Err(format!("--fuel {l}: the tank of {} holds {} l", self.car_file, t.capacity_l).into()),
            (None, Some(_)) => None,
        };
        Ok(self)
    }

    /// The brakes as set up (APE-238): the car's fluid `fluid_age`
    /// months old, and the driver's pads.
    pub(crate) fn with_brakes(self, pads: Option<PadsArg>, fluid_age: Option<f64>) -> AnyResult<Self> {
        let water = fluid_age.map(apex_vehicle::brakes::FluidParams::water_after_months);
        Self { pads_arg: pads, ..self.with_fluid_water(water) }.resolve_pads()
    }

    /// The car's brake fluid with `water` [%] in it (None: the car
    /// file's).
    fn with_fluid_water(mut self, water: Option<f64>) -> Self {
        let Some(w) = water else { return self };
        match &mut self.def.params.brakes.fluid {
            Some(f) => {
                f.water_percent = w;
                self.fluid_water = Some(w);
            }
            None => eprintln!("warning: {} models no brake fluid ([brakes.fluid]): its age changes nothing", self.car_file),
        }
        self
    }

    /// The driver's pads for the next session from `--pads`: the
    /// carried ones read again (a session before may have worn them).
    pub(crate) fn resolve_pads(mut self) -> AnyResult<Self> {
        let b = &self.def.params.brakes;
        let new = b.front.as_ref().and_then(|f| f.pad.thickness()).zip(b.rear.as_ref().and_then(|r| r.pad.thickness()));
        self.pads = match (self.pads_arg, new) {
            (None | Some(PadsArg::New), _) => None,
            (Some(_), None) => {
                eprintln!("warning: {} models no pad wear: --pads changes nothing", self.car_file);
                None
            }
            (Some(PadsArg::Millimetres(mm)), Some((f, r))) => {
                if mm * 1e-3 > f.max(r) + 1e-9 {
                    return Err(format!("--pads {mm}: new pads on {} are {:.1} mm front, {:.1} mm rear", self.car_file, f * 1e3, r * 1e3).into());
                }
                Some([f, f, r, r].map(|new| (mm * 1e-3).min(new)))
            }
            (Some(PadsArg::Carried), Some((f, r))) => match pads::load(Path::new(pads::PADS_PATH), &self.car_file)? {
                Some(p) => Some(std::array::from_fn(|i| p[i].min(if i < RL { f } else { r }))),
                None => {
                    println!("pads:   none kept for {} in {}: new pads", self.car_file, pads::PADS_PATH);
                    None
                }
            },
        };
        Ok(self)
    }

    /// The brakes at the start, for the console.
    pub(crate) fn brakes_text(&self) -> String {
        let pads = match self.pads {
            Some(p) => format!("pads {:.2} / {:.2} / {:.2} / {:.2} mm", p[FL] * 1e3, p[FR] * 1e3, p[RL] * 1e3, p[RR] * 1e3),
            None => "new pads".into(),
        };
        let fluid = match (self.def.params.brakes.fluid, self.fluid_water) {
            (Some(f), Some(w)) => format!("; fluid {w:.1} % water, boils at {:.0} degC", f.boiling_point() - ZERO_CELSIUS),
            (Some(f), None) => format!("; fluid boils at {:.0} degC", f.boiling_point() - ZERO_CELSIUS),
            (None, _) => String::new(),
        };
        let pedal = match self.brake_pedal {
            PedalSensor::Force => String::new(),
            PedalSensor::Travel { reserve } => format!("; brake pedal read as travel, its stop {:.0} % past full", reserve * 100.0),
        };
        // The driver aids the car has (APE-264), and whether each is on.
        let p = &self.def.params;
        let fitted = [("ABS", p.brakes.abs.is_some(), self.aids.abs), ("TC", p.traction_control.is_some(), self.aids.tc), ("ESC", p.stability_control.is_some(), self.aids.esc)];
        let aids: Vec<String> = fitted.iter().filter(|a| a.1).map(|(name, _, on)| format!("{name} {}", if *on { "on" } else { "off" })).collect();
        let aids = if aids.is_empty() { String::new() } else { format!("; aids {}", aids.join(", ")) };
        format!("{pads}{fluid}{pedal}{aids}")
    }

    /// The fuel at the start, for the console.
    pub(crate) fn fuel_text(&self) -> String {
        match (self.fuel, self.def.params.fuel) {
            (Some(kg), Some(t)) => {
                let per_lap = self.fuel_estimate().map_or(String::new(), |(f, _)| format!("; the robot's estimate {:.2} l a lap", f / t.density_kg_per_l));
                format!("{:.1} l ({kg:.1} kg) of {} l, burned{per_lap}", kg / t.density_kg_per_l, t.capacity_l)
            }
            (_, Some(t)) => format!("none carried: the car as weighed (tank of {} l empty, --fuel L to carry some)", t.capacity_l),
            (_, None) => "none: the car file has no tank".into(),
        }
    }

    /// The track's barriers as walls (None on the proving ground, or if
    /// its scenery would not build), built once.
    pub(crate) fn walls(&self) -> Option<Arc<apex_vehicle::contact::WallMap>> {
        self.walls
            .get_or_init(|| {
                let (track, file) = (self.track.as_ref()?, self.track_file.as_deref()?);
                match crate::walls::of_track(Path::new("data"), file, track) {
                    Ok(w) => Some(Arc::new(w)),
                    Err(e) => {
                        eprintln!("warning: no barriers to hit ({e})");
                        None
                    }
                }
            })
            .clone()
    }

    /// The barriers' contact on the car, on a track (None on the proving
    /// ground).
    pub(crate) fn barriers(&self) -> Option<crate::walls::Barriers> {
        self.track.as_ref().map(|_| crate::walls::Barriers::new(&self.def, self.walls(), apex_vehicle::contact::ContactParams::default()))
    }

    /// The driver's fresh car: [`Self::driver_car`], its engine off and
    /// at the air's temperature with `--cold-engine` (APE-259).
    pub(crate) fn new_car(&self) -> Car {
        let mut car = self.driver_car();
        if self.tires.cold_engine {
            car.set_engine_temperature(self.tires.ambient.air);
            car.stop_engine();
        }
        car
    }

    /// Where the driver starts a practice session with
    /// [`Self::pit_start`]: the track's pit box (`Track::pit_start`);
    /// None: at the track's start position, or without a pit lane.
    pub(crate) fn pit_box(&self) -> Option<(f64, f64, f64)> {
        self.pit_start.then(|| self.track.as_ref()?.pit_start()).flatten()
    }

    /// A fresh car ([`Self::car_at`]) with the pads the driver starts on and
    /// their brake pedal (APE-238), in the pit box in practice.
    pub(crate) fn driver_car(&self) -> Car {
        let mut car = self.car_at(self.pit_box());
        car.set_pad_thickness(self.pads);
        car.set_brake_pedal(self.brake_pedal);
        car.set_aids(self.aids);
        car
    }

    /// A fresh car at `pose` (x, y, yaw) on the track (None: the track's
    /// start position; the proving ground's origin off a track), tires
    /// and brakes at ambient (or warm, `--warm-tires`, `--warm-brakes`),
    /// new pads.
    fn car_at(&self, pose: Option<(f64, f64, f64)>) -> Car {
        let mut car = Car::new(self.def.clone());
        if let Some(track) = &self.track {
            car.set_surface(track.clone());
            let (x, y, yaw) = pose.unwrap_or_else(|| track.start_position());
            car.place(x, y, yaw);
        }
        car.set_ambient(self.tires.ambient);
        car.set_thermal_grip(self.tires.thermal_grip);
        car.set_tire_model(self.tires.model).expect("checked when the venue opened");
        car.set_auto_start(self.auto_start);
        car.set_damage(self.damage);
        car.set_fuel(self.fuel).expect("refuel checked the tank");
        if !self.tires.warm {
            car.set_tire_temperatures(self.tires.ambient.air);
        }
        if !self.tires.warm_brakes {
            car.set_brake_temperatures(self.tires.ambient.air);
        }
        car
    }

    /// Back to the start (the track's start position, or the pit box),
    /// the engine idling; the tires, brakes and engine
    /// keep their temperatures, the pads and the plank their wear.
    pub(crate) fn reset_car(&self, old: &Car) -> Car {
        let mut car = self.driver_car();
        car.set_engine_temperature(old.engine_temperature());
        car.set_tire_states(old.tire_temperatures());
        car.set_brake_states(old.brake_temperatures());
        car.set_pad_thickness(old.pad_thickness());
        car.set_plank_wear(old.plank_wear());
        car
    }

    /// Where a car that left the track goes back on it (APE-31): the
    /// centreline where it is, facing along the lap. None off a track.
    pub(crate) fn recovery_pose(&self, car: &Car) -> Option<(f64, f64, f64)> {
        let track = self.track.as_ref()?;
        let here = track.locate(car.state.position, None).s;
        Some(crate::marshal::rejoin(track, here))
    }

    /// A replay header for a session in this venue, driven by `source`.
    pub(crate) fn replay_header(&self, source: &str) -> replay::Header {
        replay::Header {
            dt: 1.0 / f64::from(PHYSICS_HZ),
            car: self.car_file.clone(),
            track: self.track_file.clone(),
            track_id: self.track_id.clone(),
            track_digest: self.track.as_ref().map(|t| t.data_digest()),
            wetness: self.wet,
            air: self.tires.ambient.air,
            road: self.tires.ambient.road,
            warm_tires: self.tires.warm,
            warm_brakes: self.tires.warm_brakes,
            cold_engine: self.tires.cold_engine,
            thermal_grip: self.tires.thermal_grip,
            auto_start: self.auto_start,
            damage: self.damage,
            brush_tires: self.tires.model == TireModel::Brush,
            source: source.into(),
            start_digest: self.new_car().state_digest(),
            fuel: self.fuel,
            pads: self.pads,
            fluid_water: self.fluid_water,
            brake_pedal: self.brake_pedal,
            aids: self.aids,
            pit_start: self.pit_box().is_some(),
        }
    }

    /// The venue a replay was recorded in, its files read from `data`.
    pub(crate) fn from_replay(h: &replay::Header, data: &Path) -> AnyResult<Self> {
        let def = CarDefinition::load(data, &h.car)?;
        if h.fuel.is_some() && def.params.fuel.is_none() {
            return Err(format!("the recording carried fuel, but {} has no [fuel] tank now", h.car).into());
        }
        if h.fluid_water.is_some() && def.params.brakes.fluid.is_none() {
            return Err(format!("the recording set the brake fluid's water, but {} has no [brakes.fluid] now", h.car).into());
        }
        let mut track = h.track.as_deref().map(|f| Track::load(data, f)).transpose()?;
        if let (Some(t), Some(w)) = (track.as_mut(), h.wetness) {
            t.set_wetness(w);
        }
        Ok(Self {
            def,
            track: track.map(Arc::new),
            tires: TireStart { ambient: Ambient { air: h.air, road: h.road }, warm: h.warm_tires, warm_brakes: h.warm_brakes, cold_engine: h.cold_engine, thermal_grip: h.thermal_grip, model: if h.brush_tires { TireModel::Brush } else { TireModel::MagicFormula } },
            auto_start: h.auto_start,
            car_file: h.car.clone(),
            track_file: h.track.clone(),
            track_id: h.track_id.clone(),
            wet: h.wetness,
            damage: h.damage,
            walls: Arc::default(),
            fuel_arg: None,
            fuel: h.fuel,
            fuel_plan: Arc::default(),
            pads_arg: None,
            pads: h.pads,
            brake_pedal: h.brake_pedal,
            aids: h.aids,
            fluid_water: None,
            pit_start: h.pit_start,
        }
        .with_fluid_water(h.fluid_water))
    }
}

/// Finish a recording and say where it went.
pub(crate) fn save_replay(tape: TapeWriter, car: &Car, path: &Path) {
    let steps = tape.steps();
    match tape.save(car, path) {
        Ok(bytes) => println!(
            "replay: {} ({steps} steps, {:.2} MB, {:.1} bytes per step; `drive replay {}`)",
            path.display(),
            bytes as f64 / 1e6,
            bytes as f64 / steps.max(1) as f64,
            path.display()
        ),
        Err(e) => eprintln!("warning: replay not saved to {}: {e}", path.display()),
    }
}

/// `drive tracks`: the track library, one track per line. Reads
/// data/tracks/library.toml only: no devices, no force feedback.
pub(crate) fn list_tracks(data: &Path) -> AnyResult<()> {
    let lib = TrackLibrary::load(data)?;
    println!("{} tracks in data/{} (--track ID; the first is the default):\n", lib.tracks.len(), TrackLibrary::FILE);
    for t in &lib.tracks {
        println!("  {:<20} {} ({}), {:.2} km, {}", t.id, t.name, t.layout, t.length_m / 1e3, t.country);
        println!("  {:<20} credits: {}", "", t.credits);
        println!("  {:<20} licence: {}", "", t.licence);
    }
    Ok(())
}

/// Why the track loaded for a replay is not the recorded one (a changed
/// track file or heightmap: the data digests differ), or None. Replays
/// from before the digest was recorded are not checked.
pub(crate) fn track_mismatch(h: &replay::Header, venue: &Venue) -> Option<String> {
    let track = venue.track.as_ref()?;
    match h.track_digest {
        Some(d) if d != track.data_digest() => Some(format!(
            "track data changed since the recording (digest {d:016x}, now {:016x}): it will not replay exactly",
            track.data_digest()
        )),
        _ => None,
    }
}

// ---------------------------------------------------------------- calibrate

/// Surface conditions and grip by material, e.g. "surface: dry; grip
/// asphalt 1.00, painted lines 0.90, kerbs 0.85, grass 0.55, gravel
/// 0.45".
pub(crate) fn surface_text(track: &Track) -> String {
    let c = track.conditions();
    let grip = |m: Material| track.properties(m).grip;
    format!(
        "surface: {}; grip asphalt {:.2}, painted lines {:.2}, kerbs {:.2}, grass {:.2}, gravel {:.2}",
        if c.wetness > 0.0 { format!("wetness {:.2}", c.wetness) } else { "dry".into() },
        grip(Material::Asphalt),
        grip(Material::Line),
        grip(Material::Kerb),
        grip(Material::Grass),
        grip(Material::Gravel)
    )
}

/// How a session ended: whether a restart was asked for (F5).
pub(crate) struct Ended {
    pub(crate) restart: bool,
}

/// A lap time as m:ss.sss.
pub(crate) fn format_lap(t: f64) -> String {
    format!("{}:{:06.3}", (t / 60.0).floor(), t % 60.0)
}

/// R or the wheel's reset button (APE-31): back on the track where the
/// car is, at rest, tires and damage kept; on the proving ground, back to
/// the start. Recorded for the replay.
pub(crate) fn recover(venue: &Venue, car: &mut Car, tape: &mut TapeWriter) {
    match venue.recovery_pose(car) {
        Some((x, y, yaw)) => {
            tape.command(replay::Command::Recover(x, y, yaw));
            car.place(x, y, yaw);
            let s = venue.track.as_ref().map_or(0.0, |t| t.locate(car.state.position, None).s);
            println!("-- back on the track at s = {s:.0} m --");
        }
        None => {
            tape.command(replay::Command::Reset);
            *car = venue.reset_car(car);
            println!("-- reset --");
        }
    }
}

/// The robot stuck, beached or spun round (APE-36): back on the track
/// by its marshal; recorded for the replay. Only on a track.
pub(crate) fn marshal_robot(m: &mut crate::marshal::Marshal, venue: &Venue, car: &mut Car, tape: &mut TapeWriter, pilot: &mut Autopilot, dt: f64) {
    let _phase = apex_core::phase::enter(apex_core::phase::Phase::Marshal);
    let Some(track) = &venue.track else { return };
    let (here, _) = crate::autopilot::OnTrack::of(track, car, None);
    if let Some((x, y, yaw)) = m.step(track, car, &here, pilot.self_help(), dt) {
        tape.command(replay::Command::Recover(x, y, yaw));
        car.place(x, y, yaw);
        pilot.reset();
    }
}
