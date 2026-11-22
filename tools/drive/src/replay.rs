use apex_vehicle::{Car, Controls, DriverAids, PedalSensor};
use std::path::Path;

pub const MAGIC: &[u8; 8] = b"APEXRPLY";
pub const VERSION: u16 = 14;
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

#[derive(Debug, Clone, PartialEq)]
pub struct Header {
    pub dt: f64,
    pub car: String,
    pub track: Option<String>,
    pub track_id: Option<String>,
    pub track_digest: Option<u64>,
    pub wetness: Option<f64>,
    pub air: f64,
    pub road: f64,
    pub warm_tires: bool,
    pub warm_brakes: bool,
    pub cold_engine: bool,
    pub thermal_grip: bool,
    pub auto_start: bool,
    pub damage: bool,
    pub brush_tires: bool,
    pub source: String,
    pub start_digest: u64,
    pub fuel: Option<f64>,
    pub pads: Option<[f64; 4]>,
    pub fluid_water: Option<f64>,
    pub brake_pedal: PedalSensor,
    pub aids: DriverAids,
    pub pit_start: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Command {
    Reset,
    Recover(f64, f64, f64),
    ShiftUp,
    ShiftDown,
    Starter(bool),
    Lever(Option<i32>),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct End {
    pub steps: u64,
    pub digest: u64,
}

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

const BLOCK: usize = 1 << 20;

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

    pub fn command(&mut self, cmd: Command) {
        match cmd {
            Command::Reset => {
                self.starter = None;
                self.lever = None;
                self.put(&[TAG_RESET]);
            }
            Command::Recover(x, y, yaw) => {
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


    pub fn finish(mut self, car: &Car) -> Vec<u8> {
        let mut end = [0u8; 17];
        end[0] = TAG_END;
        end[1..9].copy_from_slice(&self.steps.to_le_bytes());
        end[9..].copy_from_slice(&car.state_digest().to_le_bytes());
        self.put(&end);
        self.blocks.concat()
    }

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

#[derive(Debug, Clone)]
pub struct Tape {
    pub header: Header,
    bytes: Vec<u8>,
    body: usize,
    steps: u64,
    pub end: Option<End>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Bad {
    Short,
    Invalid,
}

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

#[derive(Debug, Clone, Copy, PartialEq)]
enum Op {
    Step(Controls),
    Command(Command),
    Field(u64),
    End(End),
}

#[derive(Debug, Clone, Copy, Default)]
struct Decoder {
    prev: [u64; 4],
}

impl Decoder {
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

    pub fn parse(bytes: Vec<u8>) -> Result<Self, String> {
        let mut c = Cursor { b: &bytes, pos: 0 };
        if c.take(MAGIC.len()) != Ok(MAGIC.as_slice()) {
            return Err("not an apex-sim replay (bad magic)".into());
        }
        let version = c.u16().map_err(|_| "header cut short".to_string())?;
        if !(OLDEST_VERSION..=VERSION).contains(&version) {
            return Err(format!("replay format version {version}; this build reads {OLDEST_VERSION} to {VERSION}"));
        }
        let header = Self::header(&mut c, version)?;
        if !(header.dt > 0.0 && header.dt.is_finite()) {
            return Err(format!("bad step length {}", header.dt));
        }
        let body = c.pos;
        let mut d = Decoder::default();
        let mut steps = 0u64;
        let end = loop {
            if c.pos == bytes.len() {
                break None;
            }
            match d.next(&mut c) {
                Ok(Op::Step(_)) => steps += 1,
                Ok(Op::Command(_)) => {}
                Ok(Op::Field(_)) => {}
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
        Ok(Self { header, bytes, body, steps, end })
    }

    fn header(c: &mut Cursor, version: u16) -> Result<Header, String> {
        Self::header_fields(c, version).map_err(|_| "header cut short".to_string())?
    }

    fn header_fields(c: &mut Cursor, version: u16) -> Result<Result<Header, String>, Bad> {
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
        let mut multi = Vec::new();
        if (3..=13).contains(&version) {
            let flag = c.u8()?;
            c.u32()?;
            if flag != 0 {
                multi.push("a grid slot");
            }
        }
        if (4..=13).contains(&version) {
            if c.u32()? > 1 {
                multi.push("robot cars");
            }
            c.u8()?;
            c.f64()?;
        }
        if (6..=13).contains(&version) {
            let laps = c.u32()?;
            c.u64()?;
            if laps > 0 {
                multi.push("a race");
            }
            if version >= 7 && c.u32()? > 0 {
                multi.push("qualifying");
            }
        }
        if (7..=13).contains(&version) && c.u16()? > 0 {
            multi.push("a grid order");
        }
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
        if !multi.is_empty() {
            return Ok(Err(format!("recorded with {} (a replay from before APE-386): the sim is practice only now and plays one car", multi.join(", "))));
        }
        Ok(Ok(Header {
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
            fuel,
            pads,
            fluid_water,
            brake_pedal,
            aids,
            pit_start,
        }))
    }

    pub fn steps(&self) -> u64 {
        self.steps
    }

    pub fn size_bytes(&self) -> usize {
        self.bytes.len()
    }

    pub fn player(&self) -> Player<'_> {
        Player { cursor: Cursor { b: &self.bytes, pos: self.body }, decoder: Decoder::default(), steps: 0, resets: 0, done: false }
    }
}

pub struct Player<'a> {
    cursor: Cursor<'a>,
    decoder: Decoder,
    steps: u64,
    resets: u64,
    done: bool,
}

impl Player<'_> {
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

    pub fn steps(&self) -> u64 {
        self.steps
    }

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
            track: Some("tracks/zandvoort.toml".into()),
            track_id: Some("zandvoort".into()),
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
        let track = Arc::new(Track::load(&data, "tracks/zandvoort.toml").expect("track"));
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

    fn state(car: &Car) -> String {
        format!(
            "{:?} {:?} {:?} {:?} {:?} {:?} {:?}",
            car.state.position,
            car.state.orientation,
            car.state.velocity,
            car.state.angular_velocity,
            car.tire_temperatures(),
            (0..4).map(|i| format!("{:?}", car.wheel(i))).collect::<Vec<_>>(),
            car.drivetrain()
        )
    }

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
                tape.command(Command::Reset);
                car = reset(&car);
                pilot.reset();
                after_reset = Some(3000);
            }
            let c = pilot.controls(&track, &mut Taped { car: &mut car, tape: &mut tape }, &out, dt);
            tape.step(&c);
            out = car.step(&c, dt);
            t += dt;
            timer.update(&track, car.state.position, None, t);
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
        assert_eq!(replayed.state.position.x.to_bits(), car.state.position.x.to_bits());
        assert!((car.state.position - new_car().state.position).length() > 10.0);
    }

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
            Some(Command::Starter(false)),
            Some(Command::Lever(Some(1))),
            Some(Command::ShiftUp),
            None,
            Some(Command::Reset),
            Some(Command::Starter(false)),
            Some(Command::Lever(Some(-1))),
            None,
            Some(Command::Lever(None)),
            Some(Command::ShiftDown),
            Some(Command::Starter(true)),
            None,
            None,
            None,
            Some(Command::ShiftUp),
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

    #[test]
    fn track_id_and_digest_round_trip_and_version_1_still_reads() {
        let h = header();
        let header_len = TapeWriter::new(&h).blocks[0].len();
        let mut w = TapeWriter::new(&h);
        w.step(&Controls { throttle: 0.5, ..Default::default() });
        let v14 = w.finish(&Car::new(setup_def()));
        let tape = Tape::parse(v14.clone()).unwrap();
        assert_eq!(tape.header, h);
        assert_eq!((tape.header.track_id.as_deref(), tape.header.track_digest), (Some("zandvoort"), Some(0x0123_4567_89ab_cdef)));
        assert_eq!(tape.header.fuel, Some(12.5));
        assert_eq!((tape.header.pads, tape.header.fluid_water, tape.header.brake_pedal), (h.pads, Some(1.5), PedalSensor::Travel { reserve: 0.3 }));
        assert_eq!(tape.header.aids, DriverAids { abs: true, tc: false, esc: false });
        assert!(tape.header.pit_start);

        let digest_end = 8 + 2 + 8 + (2 + h.car.len()) + (2 + h.track.as_ref().unwrap().len()) + (2 + "zandvoort".len() + 1 + 8) + (1 + 8) + 8 + 8 + 1 + (2 + h.source.len()) + 8;
        let legacy = |slot: u8, field: u32, laps: u32, qualifying: u32, grid: &[u32]| {
            let mut b = vec![slot];
            b.extend_from_slice(&0u32.to_le_bytes());
            b.extend_from_slice(&field.to_le_bytes());
            b.push(0);
            b.extend_from_slice(&0f64.to_le_bytes());
            b.extend_from_slice(&laps.to_le_bytes());
            b.extend_from_slice(&7u64.to_le_bytes());
            b.extend_from_slice(&qualifying.to_le_bytes());
            b.extend_from_slice(&(grid.len() as u16).to_le_bytes());
            for n in grid {
                b.extend_from_slice(&n.to_le_bytes());
            }
            b
        };
        let with = |extra: Vec<u8>| {
            let mut v = v14[..digest_end].to_vec();
            v.extend(extra);
            v.extend_from_slice(&v14[digest_end..]);
            v[8] = 13;
            v
        };
        let v13 = with(legacy(0, 1, 0, 0, &[]));
        assert_eq!(Tape::parse(v13.clone()).expect("version 13 reads").header, h);
        for (bytes, why) in [(with(legacy(1, 12, 0, 0, &[])), "robot cars"), (with(legacy(0, 1, 5, 0, &[])), "a race"), (with(legacy(0, 1, 0, 600, &[])), "qualifying"), (with(legacy(0, 1, 0, 0, &[2, 1])), "a grid order")] {
            let e = Tape::parse(bytes).expect_err("refused");
            assert!(e.contains(why) && e.contains("practice only"), "{e}");
        }
        let (v4, header_len) = (v13, header_len + 36);

        let mut v12 = v4.clone();
        v12[8] = 12;
        let h = Header { pit_start: false, ..h };
        assert_eq!(Tape::parse(v12).expect("version 12 reads").header, h);

        let mut v11 = v4.clone();
        v11[8] = 11;
        let h = Header { aids: DriverAids::default(), ..h };
        assert_eq!(Tape::parse(v11).expect("version 11 reads").header, h);

        let mut v10 = v4.clone();
        v10[8] = 10;
        let h = Header { cold_engine: false, ..h };
        assert_eq!(Tape::parse(v10).expect("version 10 reads").header, h);

        let brakes = 1 + 6 * 8;
        let mut v9 = v4[..header_len - brakes].to_vec();
        v9.extend_from_slice(&v4[header_len..]);
        v9[8] = 9;
        let h = Header { pads: None, fluid_water: None, brake_pedal: PedalSensor::Force, ..h };
        assert_eq!(Tape::parse(v9.clone()).expect("version 9 reads").header, h);
        let (v4, header_len) = (v9, header_len - brakes);

        let apart = Header { warm_tires: false, warm_brakes: true, ..h.clone() };
        assert_eq!(Tape::parse(TapeWriter::new(&apart).finish(&Car::new(setup_def()))).unwrap().header, apart);
        let mut v8 = v4.clone();
        v8[8] = 8;
        let h = Header { warm_brakes: true, ..h };
        assert_eq!(Tape::parse(v8).expect("version 8 reads").header, h);

        let mut v7 = v4[..header_len - 9].to_vec();
        v7.extend_from_slice(&v4[header_len..]);
        v7[8] = 7;
        let h = Header { fuel: None, ..h };
        assert_eq!(Tape::parse(v7.clone()).expect("version 7 reads").header, h);
        let (v4, header_len) = (v7, header_len - 9);

        let tail = 4 + 2;
        let mut v6 = v4[..header_len - tail].to_vec();
        v6.extend_from_slice(&v4[header_len..]);
        v6[8] = 6;
        assert_eq!(Tape::parse(v6.clone()).expect("version 6 reads").header, h);
        let (v4, header_len) = (v6, header_len - tail);

        let mut v5 = v4[..header_len - 12].to_vec();
        v5.extend_from_slice(&v4[header_len..]);
        v5[8] = 5;
        assert_eq!(Tape::parse(v5.clone()).expect("version 5 reads").header, h);
        let (v4, header_len) = (v5, header_len - 12);

        let mut v3 = v4[..header_len - 13].to_vec();
        v3.extend_from_slice(&v4[header_len..]);
        v3[8] = 3;
        assert_eq!(Tape::parse(v3.clone()).expect("version 3 reads").header, h);
        let header_len = header_len - 13;

        let mut v2 = v3[..header_len - 5].to_vec();
        v2.extend_from_slice(&v3[header_len..]);
        v2[8] = 2;
        let two = Tape::parse(v2.clone()).expect("version 2 reads");
        assert_eq!(two.header, h);
        assert_eq!((two.steps(), two.end), (tape.steps(), tape.end));

        let at = 8 + 2 + 8 + (2 + h.car.len()) + (2 + h.track.as_ref().unwrap().len());
        let mut v1 = v2[..at].to_vec();
        v1.extend_from_slice(&v2[at + 2 + "zandvoort".len() + 1 + 8..]);
        v1[8] = 1;
        let old = Tape::parse(v1).expect("version 1 reads");
        assert_eq!(old.header, Header { track_id: None, track_digest: None, ..h });
        assert_eq!((old.steps(), old.end), (tape.steps(), tape.end));
    }

    fn setup_def() -> CarDefinition {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        CarDefinition::load(&data, "cars/ff1600_placeholder.toml").unwrap()
    }

    #[test]
    fn cut_and_corrupt_files() {
        let mut w = TapeWriter::new(&header());
        for k in 0..100 {
            w.step(&Controls { steering_wheel_angle: f64::from(k) * 0.01, throttle: 0.5, ..Default::default() });
        }
        let full = w.finish(&Car::new(setup_def()));
        let ok = Tape::parse(full.clone()).unwrap();
        assert_eq!((ok.steps(), ok.end.map(|e| e.steps)), (100, Some(100)));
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
        let mut v15 = full.clone();
        v15[8] = 15;
        assert!(Tape::parse(v15).unwrap_err().contains("version 15"));
        let mut junk = full.clone();
        junk.push(0);
        assert!(Tape::parse(junk).is_err(), "bytes after the end");
        let mut lie = full.clone();
        let n = lie.len();
        lie[n - 16] = 99;
        assert!(Tape::parse(lie).is_err());
        let mut garbage = full[..ok.body].to_vec();
        garbage.extend_from_slice(&[0x55; 64]);
        assert!(Tape::parse(garbage).is_err());
    }
}
