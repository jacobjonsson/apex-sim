//! Replays: every input that reaches the car, recorded per fixed physics
//! step, and played back into a fresh car to the same bits.
//!
//! The physics is deterministic (`docs/CONVENTIONS.md`, Time): the same
//! car, track, weather and per-step inputs give the same state, bit for bit,
//! in the same build. So a replay stores no state, only the session's setup
//! (header) and what the car was told, in order: the controls of each step
//! and the discrete commands between steps (reset, shifts, starter, H
//! lever). Wall-clock pacing, device polling, FFB and telemetry never reach
//! the car and are not recorded. The file ends with the step count and the
//! car's final [`Car::state_digest`], so playback can prove it ended where
//! the recording did.
//!
//! A session with other cars on the track (`--field`, APE-27) records
//! them by their setup only: how many, and the robots' settings. They are
//! deterministic (each follows the same plan from its grid slot, and none
//! depends on the recorded car yet), so playback drives them again
//! alongside, and an op before the end holds a digest of all of them, so
//! playback proves the whole field ended where it did.
//!
//! # File format (version 11, little-endian)
//!
//! ```text
//! magic        8 bytes  "APEXRPLY"
//! version      u16      5 (1 to 4 are read too: 1 has no track id or
//!                       digest, 1 and 2 no grid slot, 1 to 3 no field;
//!                       bit 3 of the flags and the recover op are new in
//!                       5, the race in 6, qualifying and the grid in 7,
//!                       the fuel in 8, bit 5 of the flags in 9, the
//!                       brakes in 10, bit 6 of the flags in 11)
//! dt           f64      physics step [s]
//! car          str      car file, relative to data/   (str = u16 length + UTF-8)
//! track        str      track file, relative to data/; empty = proving ground
//! track id     str      track library id; empty = none (v2 only)
//! track digest u8 + u64 1 and Track::data_digest, or 0 and 0 (v2 only)
//! wetness      u8 + f64 1 and the --wet override, or 0 and 0.0 (track's own)
//! air, road    f64 f64  ambient temperatures [K]
//! flags        u8       bit 0 warm tires, 1 thermal grip, 2 auto-start,
//!                       3 damage (v5), 4 brush tire model (APE-167;
//!                       0 in older files: Magic Formula), 5 warm brakes
//!                       (v9, APE-222; before it bit 0 warmed both),
//!                       6 cold engine (v11, APE-259: the driver's
//!                       engine at the air's temperature and off; before
//!                       it warm and idling)
//! source       str      who drove ("driver", "robot", ...), informational
//! start digest u64      Car::state_digest of the car as set up, before step 1
//! grid slot    u8 + u32 1 and the car's slot on a multi-car grid
//!                       (Track::grid_slot), or 0 and 0: the track's start
//!                       position (v3 on)
//! field        u32      cars on the track, this one included (v4)
//! robots       u8 + f64 bit 0 centreline robots, bit 1 a pace given, and
//!                       the pace [g] (or 0) (v4)
//! race         u32 u64  laps (0: no race) and the seed of the lights'
//!                       hold (race::RaceSetup) (v6)
//! qualifying   u32      its length [s] (0: none) (v7)
//! grid         u16 + n x u32   the car numbers slot by slot (0: car k+1
//!                       in slot k) (v7)
//! fuel         u8 + f64 1 and every car's fuel at the start [kg]
//!                       (`Car::set_fuel`), or 0 and 0: none carried, the
//!                       cars as their `[mass]` weighs them (v8, APE-189)
//! brakes       u8 + 6 x f64   bit 0 the driver's pads given, 1 the fluid's
//!                       water given, 2 the brake pedal read as travel,
//!                       3 4 5 the driver's ABS, traction control, ESC
//!                       switched off (v12, APE-264; before it all on);
//!                       the pads [m] FL FR RL RR (`Car::set_pad_thickness`;
//!                       0 without), every car's fluid water [%]
//!                       (`[brakes.fluid] water_percent`; 0 without) and
//!                       the pedal's reserve (`PedalSensor::Travel`; 0
//!                       without) (v10, APE-238; before it new pads, the
//!                       car file's fluid, a force pedal)
//! body         ops until the end op (or the end of the file, if cut short)
//! ```
//!
//! Ops, each starting with a tag byte:
//!
//! ```text
//! 0x80 | m     one physics step; m says what changed since the previous step
//!              bit 0 steering, 1 throttle, 2 brake, 3 clutch value,
//!              bit 4 clutch pedal present (Controls::clutch is Some).
//!              Each changed value follows, in that order, as the XOR of its
//!              f64 bits with the previous step's: a length n (1..=8) and
//!              the n low bytes (the XOR's zero high bytes are dropped).
//!              Before the first step every value is 0.0 and the clutch absent.
//! 0x01         reset (back to the grid, tires keep their temperatures)
//! 0x02 0x03    shift up, shift down (sequential)
//! 0x04 0x05    starter released, held
//! 0x06         H lever: none (sequential shifting)
//! 0x07 i32     H lever position (-1 R, 0 N, 1.. gears)
//! 0x08 u64     the other cars' combined state digest at the end (v4, with
//!              a field; just before the end op)
//! 0x09 3 x f64 back on the track (v5): placed at x, y [m] heading yaw
//!              [rad], at rest, tires and damage kept
//! 0x7F         end: u64 steps, u64 final Car::state_digest
//! ```
//!
//! Starter and lever are written only when they change (they are setters,
//! called every frame); a reset forgets the last values, so the first call on
//! the new car is always written. Changed values are XOR-coded against the
//! previous step, so nearby values cost fewer bytes and unchanged ones none:
//! measured 12.0 bytes per step for `drive lap 2` (the robot modulates
//! steering, throttle and brake every step; 144 s, 1.72 MB, 12 kB/s), 8.9
//! for the track preview, 2.2 on the proving ground (constant pedals). Raw
//! f64 controls would be 33.
//!
//! Exactness needs the same build and the same data: the header names the
//! car and track files (and the track's library id), the start digest
//! catches a changed car or tire file, and the track digest a changed track
//! file or heightmap. The file is written when the session ends.

use apex_vehicle::{Car, Controls, DriverAids, PedalSensor};
use std::path::Path;

pub const MAGIC: &[u8; 8] = b"APEXRPLY";
pub const VERSION: u16 = 13;
/// The oldest version this build reads.
const OLDEST_VERSION: u16 = 1;

const TAG_STEP: u8 = 0x80;
const TAG_RESET: u8 = 0x01;
const TAG_SHIFT_UP: u8 = 0x02;
const TAG_SHIFT_DOWN: u8 = 0x03;
const TAG_STARTER_OFF: u8 = 0x04;
const TAG_STARTER_ON: u8 = 0x05;
const TAG_LEVER_NONE: u8 = 0x06;
const TAG_LEVER: u8 = 0x07;
const TAG_FIELD: u8 = 0x08;
const TAG_RECOVER: u8 = 0x09;
const TAG_END: u8 = 0x7F;

const STEER: u8 = 1;
const THROTTLE: u8 = 1 << 1;
const BRAKE: u8 = 1 << 2;
const CLUTCH: u8 = 1 << 3;
const CLUTCH_PRESENT: u8 = 1 << 4;

/// The session's setup: everything besides the inputs that decides how the
/// car moves.
#[derive(Debug, Clone, PartialEq)]
pub struct Header {
    pub dt: f64,
    pub car: String,
    /// None: the proving ground.
    pub track: Option<String>,
    /// The track's library id; None for the proving ground, a file the
    /// library does not list, or a version 1 file.
    pub track_id: Option<String>,
    /// `Track::data_digest` of the track as recorded; None for the proving
    /// ground or a version 1 file.
    pub track_digest: Option<u64>,
    /// `--wet` override; None keeps the track file's.
    pub wetness: Option<f64>,
    /// Air and road temperature [K].
    pub air: f64,
    pub road: f64,
    pub warm_tires: bool,
    /// The brakes started in their window (APE-222; files before version
    /// 9: as `warm_tires`, which warmed both).
    pub warm_brakes: bool,
    /// The driver's engine started cold, at the air's temperature, and
    /// off (APE-259; files before version 11: warm and idling).
    pub cold_engine: bool,
    pub thermal_grip: bool,
    pub auto_start: bool,
    /// Hits bend the cars (APE-31).
    pub damage: bool,
    /// The tires ran on the brush model (`--tire-model brush`).
    pub brush_tires: bool,
    /// Who drove: informational.
    pub source: String,
    /// The car's state digest before the first step: playback with changed
    /// car or tire data (or a different start) shows up here.
    pub start_digest: u64,
    /// The car's slot on a multi-car grid (`Track::grid_slot`); None: the
    /// track's start position (one car, and every file before version 3).
    pub grid_slot: Option<u32>,
    /// Cars on the track, this one included (1 before version 4).
    pub field: u32,
    /// The other cars' robots: on the centreline, and their pace [g].
    pub robots_centreline: bool,
    pub robots_pace: Option<f64>,
    /// A race (APE-37) or qualifying (APE-39): its laps and the seed of
    /// its start, or its length.
    pub race: Option<crate::race::RaceSetup>,
    /// The grid by car number, slot by slot (APE-39; None: car k + 1 in
    /// slot k).
    pub grid: Option<Vec<u32>>,
    /// Every car's fuel at the start [kg] (APE-189); None: none carried
    /// (and every file before version 8).
    pub fuel: Option<f64>,
    /// The driver's brake pads at the start [m] (APE-238); None: new (and
    /// every file before version 10).
    pub pads: Option<[f64; 4]>,
    /// Every car's brake fluid water [%] set over the car file's; None:
    /// the car file's.
    pub fluid_water: Option<f64>,
    /// What the driver's brake pedal measured (force before version 10).
    pub brake_pedal: PedalSensor,
    /// The driver's aids switched on (APE-264; all before version 12).
    pub aids: DriverAids,
    /// The driver started a practice session in the pit box (before
    /// version 13: on the grid).
    pub pit_start: bool,
}

/// Something the car was told between steps.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Command {
    Reset,
    /// Back on the track at (x, y) heading yaw.
    Recover(f64, f64, f64),
    ShiftUp,
    ShiftDown,
    Starter(bool),
    Lever(Option<i32>),
}

/// The end marker: how many steps were recorded and where the car was.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct End {
    pub steps: u64,
    pub digest: u64,
}

/// What can tell the car what to do besides the per-step controls. The
/// robot drives through this, so a recording wrapper sees what it does.
pub trait CarInputs {
    fn car(&self) -> &Car;
    fn shift_up(&mut self);
    fn shift_down(&mut self);
    fn set_starter(&mut self, held: bool);
    fn set_lever(&mut self, lever: Option<i32>);
}

impl CarInputs for Car {
    fn car(&self) -> &Car {
        self
    }
    fn shift_up(&mut self) {
        Car::shift_up(self);
    }
    fn shift_down(&mut self) {
        Car::shift_down(self);
    }
    fn set_starter(&mut self, held: bool) {
        Car::set_starter(self, held);
    }
    fn set_lever(&mut self, lever: Option<i32>) {
        Car::set_lever(self, lever);
    }
}

/// A car whose commands are also written to a tape.
pub struct Taped<'a> {
    pub car: &'a mut Car,
    pub tape: &'a mut TapeWriter,
}

impl CarInputs for Taped<'_> {
    fn car(&self) -> &Car {
        self.car
    }
    fn shift_up(&mut self) {
        self.tape.command(Command::ShiftUp);
        self.car.shift_up();
    }
    fn shift_down(&mut self) {
        self.tape.command(Command::ShiftDown);
        self.car.shift_down();
    }
    fn set_starter(&mut self, held: bool) {
        self.tape.command(Command::Starter(held));
        self.car.set_starter(held);
    }
    fn set_lever(&mut self, lever: Option<i32>) {
        self.tape.command(Command::Lever(lever));
        self.car.set_lever(lever);
    }
}

/// New storage is taken in blocks this big, so a long session never copies
/// what it already recorded (no reallocation stall on the physics thread).
const BLOCK: usize = 1 << 20;

/// Records a session. Call [`Self::command`] (or drive through [`Taped`])
/// for every command as it is given, and [`Self::step`] with each step's
/// controls just before `Car::step`.
#[derive(Debug)]
pub struct TapeWriter {
    blocks: Vec<Vec<u8>>,
    prev: [u64; 4],
    starter: Option<bool>,
    lever: Option<Option<i32>>,
    steps: u64,
}

impl TapeWriter {
    pub fn new(header: &Header) -> Self {
        let mut w = Self { blocks: vec![Vec::with_capacity(BLOCK)], prev: [0; 4], starter: None, lever: None, steps: 0 };
        let mut h = Vec::new();
        h.extend_from_slice(MAGIC);
        h.extend_from_slice(&VERSION.to_le_bytes());
        h.extend_from_slice(&header.dt.to_le_bytes());
        put_str(&mut h, &header.car);
        put_str(&mut h, header.track.as_deref().unwrap_or(""));
        put_str(&mut h, header.track_id.as_deref().unwrap_or(""));
        h.push(u8::from(header.track_digest.is_some()));
        h.extend_from_slice(&header.track_digest.unwrap_or(0).to_le_bytes());
        h.push(u8::from(header.wetness.is_some()));
        h.extend_from_slice(&header.wetness.unwrap_or(0.0).to_le_bytes());
        h.extend_from_slice(&header.air.to_le_bytes());
        h.extend_from_slice(&header.road.to_le_bytes());
        h.push(u8::from(header.warm_tires) | u8::from(header.thermal_grip) << 1 | u8::from(header.auto_start) << 2 | u8::from(header.damage) << 3 | u8::from(header.brush_tires) << 4 | u8::from(header.warm_brakes) << 5 | u8::from(header.cold_engine) << 6);
        put_str(&mut h, &header.source);
        h.extend_from_slice(&header.start_digest.to_le_bytes());
        h.push(u8::from(header.grid_slot.is_some()));
        h.extend_from_slice(&header.grid_slot.unwrap_or(0).to_le_bytes());
        h.extend_from_slice(&header.field.to_le_bytes());
        h.push(u8::from(header.robots_centreline) | u8::from(header.robots_pace.is_some()) << 1);
        h.extend_from_slice(&header.robots_pace.unwrap_or(0.0).to_le_bytes());
        h.extend_from_slice(&header.race.map_or(0, |r| r.laps).to_le_bytes());
        h.extend_from_slice(&header.race.map_or(0, |r| r.seed).to_le_bytes());
        h.extend_from_slice(&header.race.map_or(0, |r| r.qualifying).to_le_bytes());
        let grid = header.grid.as_deref().unwrap_or(&[]);
        h.extend_from_slice(&(grid.len() as u16).to_le_bytes());
        for n in grid {
            h.extend_from_slice(&n.to_le_bytes());
        }
        h.push(u8::from(header.fuel.is_some()));
        h.extend_from_slice(&header.fuel.unwrap_or(0.0).to_le_bytes());
        let reserve = match header.brake_pedal {
            PedalSensor::Force => None,
            PedalSensor::Travel { reserve } => Some(reserve),
        };
        let off = header.aids;
        h.push(
            u8::from(header.pads.is_some())
                | u8::from(header.fluid_water.is_some()) << 1
                | u8::from(reserve.is_some()) << 2
                | u8::from(!off.abs) << 3
                | u8::from(!off.tc) << 4
                | u8::from(!off.esc) << 5
                | u8::from(header.pit_start) << 6,
        );
        for p in header.pads.unwrap_or([0.0; 4]) {
            h.extend_from_slice(&p.to_le_bytes());
        }
        h.extend_from_slice(&header.fluid_water.unwrap_or(0.0).to_le_bytes());
        h.extend_from_slice(&reserve.unwrap_or(0.0).to_le_bytes());
        w.put(&h);
        w
    }

    /// Steps recorded so far.
    pub fn steps(&self) -> u64 {
        self.steps
    }

    fn put(&mut self, bytes: &[u8]) {
        let last = self.blocks.last_mut().expect("at least one block");
        if last.len() + bytes.len() > last.capacity() {
            self.blocks.push(Vec::with_capacity(BLOCK.max(bytes.len())));
        }
        self.blocks.last_mut().expect("at least one block").extend_from_slice(bytes);
    }

    /// The controls of the step about to be taken.
    pub fn step(&mut self, c: &Controls) {
        let mut op = [0u8; 1 + 4 * 9];
        let mut n = 1;
        let mut mask = 0;
        let values = [c.steering_wheel_angle, c.throttle, c.brake, c.clutch.unwrap_or(0.0)];
        for (k, v) in values.into_iter().enumerate() {
            if k == 3 && c.clutch.is_none() {
                break;
            }
            let x = v.to_bits() ^ self.prev[k];
            if x != 0 {
                mask |= 1 << k;
                let len = 8 - (x.leading_zeros() / 8) as usize;
                op[n] = len as u8;
                op[n + 1..n + 1 + len].copy_from_slice(&x.to_le_bytes()[..len]);
                n += 1 + len;
                self.prev[k] = v.to_bits();
            }
        }
        if c.clutch.is_some() {
            mask |= CLUTCH_PRESENT;
        }
        op[0] = TAG_STEP | mask;
        self.put(&op[..n]);
        self.steps += 1;
    }

    /// A command given to the car (before the next step). Starter and lever
    /// are written only when they change.
    pub fn command(&mut self, cmd: Command) {
        match cmd {
            Command::Reset => {
                self.starter = None;
                self.lever = None;
                self.put(&[TAG_RESET]);
            }
            Command::Recover(x, y, yaw) => {
                // A fresh drivetrain, as after a reset: the setters write
                // again.
                self.starter = None;
                self.lever = None;
                let mut op = [0u8; 25];
                op[0] = TAG_RECOVER;
                for (k, v) in [x, y, yaw].into_iter().enumerate() {
                    op[1 + 8 * k..9 + 8 * k].copy_from_slice(&v.to_le_bytes());
                }
                self.put(&op);
            }
            Command::ShiftUp => self.put(&[TAG_SHIFT_UP]),
            Command::ShiftDown => self.put(&[TAG_SHIFT_DOWN]),
            Command::Starter(on) => {
                if self.starter != Some(on) {
                    self.starter = Some(on);
                    self.put(&[if on { TAG_STARTER_ON } else { TAG_STARTER_OFF }]);
                }
            }
            Command::Lever(lever) => {
                if self.lever != Some(lever) {
                    self.lever = Some(lever);
                    match lever {
                        None => self.put(&[TAG_LEVER_NONE]),
                        Some(g) => {
                            let mut op = [TAG_LEVER, 0, 0, 0, 0];
                            op[1..].copy_from_slice(&g.to_le_bytes());
                            self.put(&op);
                        }
                    }
                }
            }
        }
    }

    /// The other cars' combined state digest, at the end (call once, just
    /// before [`Self::finish`]).
    pub fn field_end(&mut self, digest: u64) {
        let mut op = [0u8; 9];
        op[0] = TAG_FIELD;
        op[1..].copy_from_slice(&digest.to_le_bytes());
        self.put(&op);
    }

    /// The finished file, ended with `car`'s state (the car the inputs drove).
    pub fn finish(mut self, car: &Car) -> Vec<u8> {
        let mut end = [0u8; 17];
        end[0] = TAG_END;
        end[1..9].copy_from_slice(&self.steps.to_le_bytes());
        end[9..].copy_from_slice(&car.state_digest().to_le_bytes());
        self.put(&end);
        self.blocks.concat()
    }

    /// Finish and write to `path` (creating its directory). Returns the size.
    pub fn save(self, car: &Car, path: &Path) -> std::io::Result<usize> {
        if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir)?;
        }
        let bytes = self.finish(car);
        std::fs::write(path, &bytes)?;
        Ok(bytes.len())
    }
}

fn put_str(out: &mut Vec<u8>, s: &str) {
    let b = &s.as_bytes()[..s.len().min(usize::from(u16::MAX))];
    out.extend_from_slice(&(b.len() as u16).to_le_bytes());
    out.extend_from_slice(b);
}

/// A parsed replay file.
#[derive(Debug, Clone)]
pub struct Tape {
    pub header: Header,
    bytes: Vec<u8>,
    /// Where the ops start.
    body: usize,
    /// Steps in the body (counted while checking it).
    steps: u64,
    /// None if the file was cut short (the session did not finish writing).
    pub end: Option<End>,
    /// The other cars' digest at the end, if there were any.
    pub field_digest: Option<u64>,
}

/// Why an op could not be read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Bad {
    /// The bytes ran out mid-op: a file cut short.
    Short,
    /// Not a valid op: a corrupt file.
    Invalid,
}

/// Reads the bytes in order.
struct Cursor<'a> {
    b: &'a [u8],
    pos: usize,
}

impl Cursor<'_> {
    fn take(&mut self, n: usize) -> Result<&[u8], Bad> {
        let s = self.b.get(self.pos..self.pos + n).ok_or(Bad::Short)?;
        self.pos += n;
        Ok(s)
    }
    fn u8(&mut self) -> Result<u8, Bad> {
        self.take(1).map(|s| s[0])
    }
    fn u16(&mut self) -> Result<u16, Bad> {
        self.take(2).map(|s| u16::from_le_bytes([s[0], s[1]]))
    }
    fn u32(&mut self) -> Result<u32, Bad> {
        self.take(4).map(|s| u32::from_le_bytes(s.try_into().expect("4 bytes")))
    }
    fn u64(&mut self) -> Result<u64, Bad> {
        self.take(8).map(|s| u64::from_le_bytes(s.try_into().expect("8 bytes")))
    }
    fn f64(&mut self) -> Result<f64, Bad> {
        self.u64().map(f64::from_bits)
    }
    fn str(&mut self) -> Result<String, Bad> {
        let n = usize::from(self.u16()?);
        self.take(n).map(|s| String::from_utf8_lossy(s).into_owned())
    }
}

/// One decoded op.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Op {
    Step(Controls),
    Command(Command),
    Field(u64),
    End(End),
}

/// Decoder state carried from step to step (the XOR references).
#[derive(Debug, Clone, Copy, Default)]
struct Decoder {
    prev: [u64; 4],
}

impl Decoder {
    /// The next op. On failure the cursor and the decoder are left where the
    /// bad op started.
    fn next(&mut self, c: &mut Cursor) -> Result<Op, Bad> {
        let start = c.pos;
        let op = self.decode(c);
        if op.is_err() {
            c.pos = start;
        }
        op
    }

    fn decode(&mut self, c: &mut Cursor) -> Result<Op, Bad> {
        let tag = c.u8()?;
        Ok(match tag {
            t if t & TAG_STEP != 0 => {
                let mask = t & !TAG_STEP;
                if mask & !(STEER | THROTTLE | BRAKE | CLUTCH | CLUTCH_PRESENT) != 0 {
                    return Err(Bad::Invalid);
                }
                let mut prev = self.prev;
                for (k, p) in prev.iter_mut().enumerate() {
                    if mask & (1 << k) != 0 {
                        let n = usize::from(c.u8()?);
                        if !(1..=8).contains(&n) {
                            return Err(Bad::Invalid);
                        }
                        let mut x = [0u8; 8];
                        x[..n].copy_from_slice(c.take(n)?);
                        *p ^= u64::from_le_bytes(x);
                    }
                }
                self.prev = prev;
                let [s, t, b, cl] = prev.map(f64::from_bits);
                let clutch = (mask & CLUTCH_PRESENT != 0).then_some(cl);
                Op::Step(Controls { steering_wheel_angle: s, throttle: t, brake: b, clutch })
            }
            TAG_RESET => Op::Command(Command::Reset),
            TAG_SHIFT_UP => Op::Command(Command::ShiftUp),
            TAG_SHIFT_DOWN => Op::Command(Command::ShiftDown),
            TAG_STARTER_OFF => Op::Command(Command::Starter(false)),
            TAG_STARTER_ON => Op::Command(Command::Starter(true)),
            TAG_LEVER_NONE => Op::Command(Command::Lever(None)),
            TAG_LEVER => {
                let s = c.take(4)?;
                Op::Command(Command::Lever(Some(i32::from_le_bytes(s.try_into().expect("4 bytes")))))
            }
            TAG_FIELD => Op::Field(c.u64()?),
            TAG_RECOVER => Op::Command(Command::Recover(c.f64()?, c.f64()?, c.f64()?)),
            TAG_END => Op::End(End { steps: c.u64()?, digest: c.u64()? }),
            _ => return Err(Bad::Invalid),
        })
    }
}

impl Tape {
    pub fn read(path: &Path) -> Result<Self, String> {
        let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
        Self::parse(bytes).map_err(|e| format!("{}: {e}", path.display()))
    }

    /// Parse and check a whole file. A file cut off mid-op plays up to the
    /// last whole op (`end` is None); anything malformed is an error.
    pub fn parse(bytes: Vec<u8>) -> Result<Self, String> {
        let mut c = Cursor { b: &bytes, pos: 0 };
        if c.take(MAGIC.len()) != Ok(MAGIC.as_slice()) {
            return Err("not an apex-sim replay (bad magic)".into());
        }
        let version = c.u16().map_err(|_| "header cut short".to_string())?;
        if !(OLDEST_VERSION..=VERSION).contains(&version) {
            return Err(format!("replay format version {version}; this build reads {OLDEST_VERSION} to {VERSION}"));
        }
        let header = Self::header(&mut c, version).map_err(|_| "header cut short".to_string())?;
        if !(header.dt > 0.0 && header.dt.is_finite()) {
            return Err(format!("bad step length {}", header.dt));
        }
        let body = c.pos;
        let mut d = Decoder::default();
        let mut steps = 0u64;
        let mut field_digest = None;
        let end = loop {
            if c.pos == bytes.len() {
                break None;
            }
            match d.next(&mut c) {
                Ok(Op::Step(_)) => steps += 1,
                Ok(Op::Command(_)) => {}
                Ok(Op::Field(f)) => field_digest = Some(f),
                Ok(Op::End(e)) => break Some(e),
                Err(Bad::Short) => break None,
                Err(Bad::Invalid) => return Err(format!("bad op 0x{:02x} at byte {}", bytes[c.pos], c.pos)),
            }
        };
        if let Some(e) = end {
            if e.steps != steps {
                return Err(format!("end says {} steps, body has {steps}", e.steps));
            }
            if c.pos != bytes.len() {
                return Err(format!("{} bytes after the end", bytes.len() - c.pos));
            }
        }
        Ok(Self { header, bytes, body, steps, end, field_digest })
    }

    /// The header after the magic and version.
    fn header(c: &mut Cursor, version: u16) -> Result<Header, Bad> {
        let dt = c.f64()?;
        let car = c.str()?;
        let track = c.str()?;
        let (track_id, track_digest) = match version {
            1 => (None, None),
            _ => {
                let id = c.str()?;
                let flag = c.u8()?;
                let digest = c.u64()?;
                ((!id.is_empty()).then_some(id), (flag != 0).then_some(digest))
            }
        };
        let wet_flag = c.u8()?;
        let wet = c.f64()?;
        let air = c.f64()?;
        let road = c.f64()?;
        let flags = c.u8()?;
        let source = c.str()?;
        let start_digest = c.u64()?;
        let grid_slot = match version {
            1 | 2 => None,
            _ => {
                let flag = c.u8()?;
                let slot = c.u32()?;
                (flag != 0).then_some(slot)
            }
        };
        let (field, robots_centreline, robots_pace) = match version {
            1..=3 => (1, false, None),
            _ => {
                let field = c.u32()?;
                let flags = c.u8()?;
                let pace = c.f64()?;
                (field.max(1), flags & 1 != 0, (flags & 2 != 0).then_some(pace))
            }
        };
        let race = match version {
            1..=5 => None,
            _ => {
                let laps = c.u32()?;
                let seed = c.u64()?;
                let qualifying = if version >= 7 { c.u32()? } else { 0 };
                (laps > 0 || qualifying > 0).then_some(crate::race::RaceSetup { laps, seed, qualifying })
            }
        };
        let grid = match version {
            1..=6 => None,
            _ => {
                let n = c.u16()?;
                let grid = (0..n).map(|_| c.u32()).collect::<Result<Vec<_>, _>>()?;
                (n > 0).then_some(grid)
            }
        };
        let fuel = match version {
            1..=7 => None,
            _ => {
                let flag = c.u8()?;
                let kg = c.f64()?;
                (flag != 0).then_some(kg)
            }
        };
        let (pads, fluid_water, brake_pedal, aids, pit_start) = match version {
            1..=9 => (None, None, PedalSensor::Force, DriverAids::default(), false),
            _ => {
                let flags = c.u8()?;
                let pads = [c.f64()?, c.f64()?, c.f64()?, c.f64()?];
                let water = c.f64()?;
                let reserve = c.f64()?;
                let pedal = if flags & 4 != 0 { PedalSensor::Travel { reserve } } else { PedalSensor::Force };
                let on = |bit: u8| version < 12 || flags & bit == 0;
                let aids = DriverAids { abs: on(8), tc: on(16), esc: on(32) };
                ((flags & 1 != 0).then_some(pads), (flags & 2 != 0).then_some(water), pedal, aids, version >= 13 && flags & 64 != 0)
            }
        };
        Ok(Header {
            dt,
            car,
            track: (!track.is_empty()).then_some(track),
            track_id,
            track_digest,
            wetness: (wet_flag != 0).then_some(wet),
            air,
            road,
            warm_tires: flags & 1 != 0,
            warm_brakes: if version >= 9 { flags & 32 != 0 } else { flags & 1 != 0 },
            cold_engine: version >= 11 && flags & 64 != 0,
            thermal_grip: flags & 2 != 0,
            auto_start: flags & 4 != 0,
            damage: flags & 8 != 0,
            brush_tires: flags & 16 != 0,
            source,
            start_digest,
            grid_slot,
            field,
            robots_centreline,
            robots_pace,
            race,
            grid,
            fuel,
            pads,
            fluid_water,
            brake_pedal,
            aids,
            pit_start,
        })
    }

    /// Steps recorded.
    pub fn steps(&self) -> u64 {
        self.steps
    }

    /// The file's size [bytes].
    pub fn size_bytes(&self) -> usize {
        self.bytes.len()
    }

    /// Plays the tape from the start.
    pub fn player(&self) -> Player<'_> {
        Player { cursor: Cursor { b: &self.bytes, pos: self.body }, decoder: Decoder::default(), steps: 0, resets: 0, done: false }
    }
}

/// Plays a tape into a car.
pub struct Player<'a> {
    cursor: Cursor<'a>,
    decoder: Decoder,
    steps: u64,
    resets: u64,
    done: bool,
}

impl Player<'_> {
    /// Gives `car` the commands recorded before the next step and returns
    /// that step's controls, for `car.step(&controls, dt)`. None once the
    /// tape is over (commands after the last step have been given).
    /// `reset` builds the car a reset puts on the grid from the old one.
    pub fn next_step(&mut self, car: &mut Car, reset: impl Fn(&Car) -> Car) -> Option<Controls> {
        if self.done {
            return None;
        }
        while let Ok(op) = self.decoder.next(&mut self.cursor) {
            match op {
                Op::Step(c) => {
                    self.steps += 1;
                    return Some(c);
                }
                Op::Command(cmd) => match cmd {
                    Command::Reset => {
                        *car = reset(car);
                        self.resets += 1;
                    }
                    Command::Recover(x, y, yaw) => {
                        car.place(x, y, yaw);
                        self.resets += 1;
                    }
                    Command::ShiftUp => car.shift_up(),
                    Command::ShiftDown => car.shift_down(),
                    Command::Starter(on) => car.set_starter(on),
                    Command::Lever(l) => car.set_lever(l),
                },
                Op::Field(_) => {}
                Op::End(_) => break,
            }
        }
        self.done = true;
        None
    }

    /// Steps played so far.
    pub fn steps(&self) -> u64 {
        self.steps
    }

    /// Resets played so far.
    pub fn resets(&self) -> u64 {
        self.resets
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::autopilot::Autopilot;
    use apex_track::{LapTimer, Track};
    use apex_vehicle::{CarDefinition, CarOutput};
    use std::sync::Arc;

    fn header() -> Header {
        Header {
            dt: 1e-3,
            car: "cars/ff1600_placeholder.toml".into(),
            track: Some("tracks/apex_park.toml".into()),
            track_id: Some("apex_park".into()),
            track_digest: Some(0x0123_4567_89ab_cdef),
            wetness: None,
            air: 293.15,
            road: 298.15,
            warm_tires: true,
            warm_brakes: false,
            cold_engine: true,
            thermal_grip: true,
            auto_start: true,
            damage: true,
            brush_tires: true,
            source: "robot".into(),
            start_digest: 0,
            grid_slot: Some(5),
            field: 12,
            robots_centreline: false,
            robots_pace: Some(1.05),
            race: Some(crate::race::RaceSetup::race(5, 0xFEED)),
            grid: Some(vec![3, 1, 2, 12, 5, 6, 7, 8, 9, 10, 11, 4]),
            fuel: Some(12.5),
            pads: Some([11.5e-3, 11.4e-3, 11.9e-3, 11.8e-3]),
            fluid_water: Some(1.5),
            brake_pedal: PedalSensor::Travel { reserve: 0.3 },
            aids: DriverAids { abs: true, tc: false, esc: false },
            pit_start: true,
        }
    }

    fn setup() -> (Arc<Track>, impl Fn() -> Car) {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Arc::new(Track::load(&data, "tracks/apex_park.toml").expect("track"));
        let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car");
        let t = track.clone();
        let new_car = move || {
            let mut car = Car::new(def.clone());
            car.set_surface(t.clone());
            let (x, y, yaw) = t.start_position();
            car.place(x, y, yaw);
            car
        };
        (track, new_car)
    }

    /// Everything the car holds that evolves, rendered exactly (f64 Debug
    /// round-trips): a stricter check than the digest.
    fn state(car: &Car) -> String {
        format!(
            "{:?} {:?} {:?} {:?} {:?} {:?} {:?}",
            car.position,
            car.orientation,
            car.velocity,
            car.angular_velocity,
            car.tire_temperatures(),
            (0..4).map(|i| format!("{:?}", car.wheel(i))).collect::<Vec<_>>(),
            car.drivetrain()
        )
    }

    /// The robot drives a lap (plus a reset and a few seconds more on the
    /// new car) while recording; playing the file into a fresh car ends in
    /// the same state, bit for bit.
    #[test]
    fn replay_of_a_robot_lap_ends_bit_identical() {
        let (track, new_car) = setup();
        let reset = |old: &Car| {
            let mut c = new_car();
            c.set_tire_states(old.tire_temperatures());
            c.set_brake_states(old.brake_temperatures());
            c.set_pad_thickness(old.pad_thickness());
            c.set_plank_wear(old.plank_wear());
            c
        };
        let mut car = new_car();
        let mut tape = TapeWriter::new(&Header { start_digest: car.state_digest(), ..header() });
        let mut pilot = Autopilot::new();
        let mut timer = LapTimer::new();
        let mut out = CarOutput::default();
        let dt = 1e-3;
        let mut t = 0.0;
        let mut after_reset = None;
        while after_reset.is_none_or(|n| n > 0) && t < 200.0 {
            if timer.laps.len() == 1 && after_reset.is_none() {
                // Back to the grid, as R does in drive.
                tape.command(Command::Reset);
                car = reset(&car);
                pilot.reset();
                after_reset = Some(3000);
            }
            let c = pilot.controls(&track, &mut Taped { car: &mut car, tape: &mut tape }, &out, dt);
            tape.step(&c);
            out = car.step(&c, dt);
            t += dt;
            timer.update(&track, car.position, None, t);
            after_reset = after_reset.map(|n| n - 1);
        }
        let lap = timer.laps[0].time;
        let steps = tape.steps();
        let bytes = tape.finish(&car);
        println!("lap {lap:.3} s, {steps} steps, {} bytes ({:.2} per step)", bytes.len(), bytes.len() as f64 / steps as f64);
        assert!(bytes.len() < 12 * steps as usize, "{} bytes for {steps} steps", bytes.len());

        let played = Tape::parse(bytes).expect("parses");
        assert_eq!(played.steps(), steps);
        assert_eq!(played.end, Some(End { steps, digest: car.state_digest() }));
        let mut replayed = new_car();
        assert_eq!(replayed.state_digest(), played.header.start_digest);
        let mut player = played.player();
        let mut n = 0;
        while let Some(c) = player.next_step(&mut replayed, reset) {
            replayed.step(&c, played.header.dt);
            n += 1;
        }
        assert_eq!(n, steps);
        assert_eq!(replayed.state_digest(), car.state_digest());
        assert_eq!(state(&replayed), state(&car));
        assert_eq!(replayed.position.x.to_bits(), car.position.x.to_bits());
        // A different track position than the grid: it really drove.
        assert!((car.position - new_car().position).length() > 10.0);
    }

    /// A 1e-12 rad nudge to one step's steering ends somewhere else: the
    /// digest check has teeth. (One ulp of 0.3 rad at the wheel can vanish
    /// in the division by the steering ratio, so it is not a fair probe.)
    #[test]
    fn a_tiny_steering_nudge_changes_the_end_state() {
        let (_, new_car) = setup();
        let run = |nudge: bool| {
            let mut car = new_car();
            car.set_speed(20.0);
            for k in 0..3000 {
                let mut c = Controls { steering_wheel_angle: 0.3, throttle: 0.6, brake: 0.0, clutch: None };
                if nudge && k == 1000 {
                    c.steering_wheel_angle += 1e-12;
                }
                car.step(&c, 1e-3);
            }
            car.state_digest()
        };
        assert_eq!(run(false), run(false));
        assert_ne!(run(false), run(true));
    }

    /// Every op round-trips exactly, odd values included; starter and lever
    /// repeats are dropped, and a reset makes the next ones count again.
    #[test]
    fn ops_round_trip() {
        let steps = [
            Controls { steering_wheel_angle: 0.0, throttle: 0.0, brake: 0.0, clutch: None },
            Controls { steering_wheel_angle: -0.0, throttle: 1.0, brake: 0.25, clutch: Some(0.0) },
            Controls { steering_wheel_angle: 1e-300, throttle: 1.0, brake: f64::INFINITY, clutch: Some(-0.0) },
            Controls { steering_wheel_angle: 0.1 + 0.2, throttle: 0.5, brake: 0.5, clutch: Some(0.75) },
            Controls { steering_wheel_angle: 0.1 + 0.2, throttle: 0.5, brake: 0.5, clutch: None },
            Controls { steering_wheel_angle: -7.5, throttle: 0.0, brake: 0.0, clutch: Some(0.75) },
        ];
        let script: Vec<Option<Command>> = vec![
            Some(Command::Starter(false)),
            Some(Command::Lever(Some(1))),
            None,
            Some(Command::Starter(false)), // repeat: dropped
            Some(Command::Lever(Some(1))), // repeat: dropped
            Some(Command::ShiftUp),
            None,
            Some(Command::Reset),
            Some(Command::Starter(false)), // after a reset: kept
            Some(Command::Lever(Some(-1))),
            None,
            Some(Command::Lever(None)),
            Some(Command::ShiftDown),
            Some(Command::Starter(true)),
            None,
            None,
            None,
            Some(Command::ShiftUp), // after the last step
        ];
        let proving = Header { wetness: Some(0.4), track: None, track_id: None, track_digest: None, warm_tires: false, start_digest: 77, ..header() };
        let mut w = TapeWriter::new(&proving);
        let mut expected = Vec::new();
        let mut k = 0;
        let mut seen = (None, None);
        for s in &script {
            match s {
                Some(cmd) => {
                    let keep = match cmd {
                        Command::Starter(b) => seen.0.replace(*b) != Some(*b),
                        Command::Lever(l) => seen.1.replace(*l) != Some(*l),
                        Command::Reset => {
                            seen = (None, None);
                            true
                        }
                        _ => true,
                    };
                    if keep {
                        expected.push(Op::Command(*cmd));
                    }
                    w.command(*cmd);
                }
                None => {
                    expected.push(Op::Step(steps[k]));
                    w.step(&steps[k]);
                    k += 1;
                }
            }
        }
        let bytes = w.finish(&Car::new(setup_def()));
        let tape = Tape::parse(bytes.clone()).unwrap();
        assert_eq!(tape.header, proving);
        assert_eq!(tape.steps(), steps.len() as u64);
        let mut c = Cursor { b: &bytes, pos: tape.body };
        let mut d = Decoder::default();
        let mut got = Vec::new();
        while let Ok(op) = d.next(&mut c) {
            if let Op::End(_) = op {
                break;
            }
            got.push(op);
        }
        // Bitwise: -0.0 != 0.0 and NaN-free, so compare the bits.
        let bits = |ops: &[Op]| -> Vec<String> {
            ops.iter()
                .map(|op| match op {
                    Op::Step(c) => format!(
                        "{:x} {:x} {:x} {:?}",
                        c.steering_wheel_angle.to_bits(),
                        c.throttle.to_bits(),
                        c.brake.to_bits(),
                        c.clutch.map(f64::to_bits)
                    ),
                    other => format!("{other:?}"),
                })
                .collect()
        };
        assert_eq!(bits(&got), bits(&expected));
    }

    /// The header round-trips the track id and digest, the grid slot and
    /// the field, and the field's digest its op; a version 3 file (no
    /// field), version 2 (no grid slot either) and version 1 (no id, no
    /// digest either) still read, without them.
    #[test]
    fn track_id_and_digest_round_trip_and_version_1_still_reads() {
        let h = header();
        let header_len = TapeWriter::new(&h).blocks[0].len();
        let mut w = TapeWriter::new(&h);
        w.step(&Controls { throttle: 0.5, ..Default::default() });
        w.field_end(0xFEED);
        let v4 = w.finish(&Car::new(setup_def()));
        let tape = Tape::parse(v4.clone()).unwrap();
        assert_eq!(tape.header, h);
        assert_eq!((tape.header.track_id.as_deref(), tape.header.track_digest), (Some("apex_park"), Some(0x0123_4567_89ab_cdef)));
        assert_eq!(tape.header.grid_slot, Some(5));
        assert_eq!((tape.header.field, tape.header.robots_pace, tape.field_digest), (12, Some(1.05), Some(0xFEED)));

        assert_eq!(tape.header.race, Some(crate::race::RaceSetup::race(5, 0xFEED)));

        assert_eq!(tape.header.grid.as_ref().map(Vec::len), Some(12));
        assert_eq!(tape.header.fuel, Some(12.5));
        assert_eq!((tape.header.pads, tape.header.fluid_water, tape.header.brake_pedal), (h.pads, Some(1.5), PedalSensor::Travel { reserve: 0.3 }));

        assert_eq!(tape.header.aids, DriverAids { abs: true, tc: false, esc: false });
        assert!(tape.header.pit_start);

        // Version 12: the same bytes, but the brakes' bit 6 means
        // nothing: the driver started on the grid.
        let mut v12 = v4.clone();
        v12[8] = 12;
        let h = Header { pit_start: false, ..h };
        assert_eq!(Tape::parse(v12).expect("version 12 reads").header, h);

        // Version 11: the same bytes, but the brakes' bits 3-5 mean
        // nothing: every aid on (APE-264).
        let mut v11 = v4.clone();
        v11[8] = 11;
        let h = Header { aids: DriverAids::default(), ..h };
        assert_eq!(Tape::parse(v11).expect("version 11 reads").header, h);

        // Version 10: the same bytes, but bit 6 of the flags means
        // nothing: the engine starts warm (APE-259).
        let mut v10 = v4.clone();
        v10[8] = 10;
        let h = Header { cold_engine: false, ..h };
        assert_eq!(Tape::parse(v10).expect("version 10 reads").header, h);

        // Version 9: without the brakes (APE-238; u8 and six f64 close
        // the header): new pads, the car file's fluid, a force pedal.
        let brakes = 1 + 6 * 8;
        let mut v9 = v4[..header_len - brakes].to_vec();
        v9.extend_from_slice(&v4[header_len..]);
        v9[8] = 9;
        let h = Header { pads: None, fluid_water: None, brake_pedal: PedalSensor::Force, ..h };
        assert_eq!(Tape::parse(v9.clone()).expect("version 9 reads").header, h);
        let (v4, header_len) = (v9, header_len - brakes);

        // Warm brakes apart from warm tires (APE-222, version 9) round-trip;
        // in version 8 the same bytes start the brakes as the tires.
        let apart = Header { warm_tires: false, warm_brakes: true, ..h.clone() };
        assert_eq!(Tape::parse(TapeWriter::new(&apart).finish(&Car::new(setup_def()))).unwrap().header, apart);
        let mut v8 = v4.clone();
        v8[8] = 8;
        let h = Header { warm_brakes: true, ..h };
        assert_eq!(Tape::parse(v8).expect("version 8 reads").header, h);

        // Version 7: without the fuel (u8 and f64 close the header).
        let mut v7 = v4[..header_len - 9].to_vec();
        v7.extend_from_slice(&v4[header_len..]);
        v7[8] = 7;
        let h = Header { fuel: None, ..h };
        assert_eq!(Tape::parse(v7.clone()).expect("version 7 reads").header, h);
        let (v4, header_len) = (v7, header_len - 9);

        // Version 6: without qualifying and the grid (u32, u16 and the
        // numbers close the header).
        let tail = 4 + 2 + 4 * 12;
        let mut v6 = v4[..header_len - tail].to_vec();
        v6.extend_from_slice(&v4[header_len..]);
        v6[8] = 6;
        assert_eq!(Tape::parse(v6.clone()).expect("version 6 reads").header, Header { grid: None, ..h.clone() });
        let (v4, header_len) = (v6, header_len - tail);

        // Version 5: without the race (u32 laps and u64 seed close the
        // header).
        let mut v5 = v4[..header_len - 12].to_vec();
        v5.extend_from_slice(&v4[header_len..]);
        v5[8] = 5;
        assert_eq!(Tape::parse(v5.clone()).expect("version 5 reads").header, Header { race: None, grid: None, ..h.clone() });
        let (v4, header_len) = (v5, header_len - 12);

        // Version 3: without the field (u32, flags and pace close the
        // header) and its op.
        let mut v3 = v4[..header_len - 13].to_vec();
        v3.extend_from_slice(&v4[header_len..]);
        v3[8] = 3;
        let three = Tape::parse(v3.clone()).expect("version 3 reads");
        assert_eq!(three.header, Header { field: 1, robots_pace: None, race: None, grid: None, ..h.clone() });
        let header_len = header_len - 13;

        // Version 2: the same file without the grid slot (its flag and u32
        // close the header).
        let mut v2 = v3[..header_len - 5].to_vec();
        v2.extend_from_slice(&v3[header_len..]);
        v2[8] = 2;
        let two = Tape::parse(v2.clone()).expect("version 2 reads");
        assert_eq!(two.header, Header { grid_slot: None, field: 1, robots_pace: None, race: None, grid: None, ..h.clone() });
        assert_eq!((two.steps(), two.end), (tape.steps(), tape.end));

        // Version 1: the same file without the id and digest fields.
        let at = 8 + 2 + 8 + (2 + h.car.len()) + (2 + h.track.as_ref().unwrap().len());
        let mut v1 = v2[..at].to_vec();
        v1.extend_from_slice(&v2[at + 2 + "apex_park".len() + 1 + 8..]);
        v1[8] = 1;
        let old = Tape::parse(v1).expect("version 1 reads");
        assert_eq!(old.header, Header { track_id: None, track_digest: None, grid_slot: None, field: 1, robots_pace: None, race: None, grid: None, ..h });
        assert_eq!((old.steps(), old.end), (tape.steps(), tape.end));
    }

    fn setup_def() -> CarDefinition {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        CarDefinition::load(&data, "cars/ff1600_placeholder.toml").unwrap()
    }

    /// A file cut off mid-op plays up to the last whole op; garbage, other
    /// versions and lying end markers are errors.
    #[test]
    fn cut_and_corrupt_files() {
        let mut w = TapeWriter::new(&header());
        for k in 0..100 {
            w.step(&Controls { steering_wheel_angle: f64::from(k) * 0.01, throttle: 0.5, ..Default::default() });
        }
        let full = w.finish(&Car::new(setup_def()));
        let ok = Tape::parse(full.clone()).unwrap();
        assert_eq!((ok.steps(), ok.end.map(|e| e.steps)), (100, Some(100)));
        // Cut at every length past the header: never an error, never more
        // steps than were recorded, no end marker.
        for cut in ok.body..full.len() - 1 {
            let t = Tape::parse(full[..cut].to_vec()).unwrap_or_else(|e| panic!("cut at {cut}: {e}"));
            assert!(t.end.is_none() && t.steps() <= 100);
            let mut car = Car::new(setup_def());
            let mut p = t.player();
            while p.next_step(&mut car, |c| c.clone()).is_some() {}
            assert_eq!(p.steps(), t.steps());
        }
        assert!(Tape::parse(full[..ok.body - 1].to_vec()).is_err(), "header cut short");
        let mut bad = full.clone();
        bad[0] = b'X';
        assert!(Tape::parse(bad).is_err());
        let mut v14 = full.clone();
        v14[8] = 14;
        assert!(Tape::parse(v14).unwrap_err().contains("version 14"));
        let mut junk = full.clone();
        junk.push(0);
        assert!(Tape::parse(junk).is_err(), "bytes after the end");
        let mut lie = full.clone();
        let n = lie.len();
        lie[n - 16] = 99; // end's step count
        assert!(Tape::parse(lie).is_err());
        let mut garbage = full[..ok.body].to_vec();
        garbage.extend_from_slice(&[0x55; 64]);
        assert!(Tape::parse(garbage).is_err());
    }
}
