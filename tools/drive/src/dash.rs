//! Dash telemetry for the wheel's screen and rev lights (APE-103).
//!
//! Wheel software only drives its dash for games it knows. SimPro Manager
//! (Simagic) and SimHub both know Assetto Corsa: they look for a process
//! named `acs.exe` and then read AC's shared memory, three named pages
//! (`Local\acpmf_physics`, `Local\acpmf_graphics`, `Local\acpmf_static`)
//! laid out as AC's `SPageFilePhysics`, `SPageFileGraphic` and
//! `SPageFileStatic` (shared memory v1.7, `#pragma pack(4)`). So while
//! `drive` runs, [`Publisher`] fills those pages and keeps a stand-in
//! `acs.exe` running: `out/dash/acs.exe`, a hard link (or copy) of this
//! binary started as `drive dash-beacon`, which does nothing and exits when
//! its stdin closes, i.e. when `drive` exits or dies.
//!
//! Past AC's fields the physics page goes on with ACC's (its shared
//! memory 1.8 extension, same page and packing), and the brakes fill two
//! of them (APE-238): `brakePressure` (each corner's share of full line
//! pressure, which falls when the pedal is on the floor) and `padLife`
//! (friction material left [mm], as ACC gives it). There is no field for a
//! caliper's temperature or the fluid boiling: the HUD shows those.
//!
//! Only the fields below are filled; the rest stay zero. AC conventions:
//! gear 0 = R, 1 = N, 2 = 1st; temperatures in degC, pressures in psi,
//! times in ms, wide strings UTF-16 with a terminating null. Wheel order
//! FL, FR, RL, RR (ours too).

use apex_track::SECTORS;

/// Size of each shared page [bytes]. Larger than any version of the
/// structs (ACC's are the largest, under 2 KB): readers map their own
/// struct size, which must fit.
pub const PAGE_BYTES: usize = 4096;

/// Shared-memory names, as AC creates them.
pub const PHYSICS_NAME: &str = "Local\\acpmf_physics";
pub const GRAPHICS_NAME: &str = "Local\\acpmf_graphics";
pub const STATIC_NAME: &str = "Local\\acpmf_static";

/// Name the beacon process must have for dash software to read the pages.
pub const BEACON_EXE: &str = "acs.exe";

/// AC_STATUS: no session (the dash goes back to idle).
pub const STATUS_OFF: i32 = 0;
/// AC_STATUS: driving.
pub const STATUS_LIVE: i32 = 2;

/// What the dash shows, refreshed while driving.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Frame {
    pub speed_kmh: f64,
    pub rpm: f64,
    /// Ours: -1 reverse, 0 neutral, 1.. forward.
    pub gear: i32,
    /// Pedals 0..=1.
    pub throttle: f64,
    pub brake: f64,
    /// Vertical tire loads [N].
    pub wheel_load: [f64; 4],
    /// Suspension travel from ride height, positive in bump [m].
    pub suspension_travel: [f64; 4],
    /// Tire carcass (core) and tread surface temperatures [degC].
    pub tyre_core_c: [f64; 4],
    pub tyre_surface_c: [f64; 4],
    /// Gauge inflation pressures [Pa].
    pub tyre_pressure_pa: [f64; 4],
    /// Brake disc temperatures [degC] (0 without brake temperatures).
    pub brake_disc_c: [f64; 4],
    /// Fuel left [l] (0 when none is carried).
    pub fuel_l: f64,
    /// Each corner's line pressure as a share of full pedal's with a
    /// sound circuit [-] (APE-238): the pedal itself until the fluid boils
    /// and the pedal goes to the floor.
    pub brake_pressure: [f64; 4],
    /// Friction material left on each corner's pads [mm] (0 without pad
    /// wear).
    pub pad_life_mm: [f64; 4],
    pub laps: LapFrame,
}

/// Lap timing for the dash.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LapFrame {
    pub completed: usize,
    /// Time into the lap in progress [s] (None: not on a timed lap yet).
    pub current: Option<f64>,
    pub last: Option<f64>,
    /// Best valid lap [s].
    pub best: Option<f64>,
    /// Sector of the lap in progress, 0-based.
    pub sector: usize,
    /// The last completed sector's time [s].
    pub last_sector: Option<f64>,
    /// Distance driven this session [m].
    pub distance: f64,
}

/// What does not change during a session.
#[derive(Debug, Clone, PartialEq)]
pub struct Session {
    /// Car and track ids (file stems / library ids).
    pub car: String,
    pub track: String,
    pub rev_limit_rpm: f64,
    /// Lap length [m], 0 without a track.
    pub track_length: f64,
    /// The tank [l], 0 without one.
    pub max_fuel_l: f64,
}

/// Writes fields in `#pragma pack(4)` order: 4-byte fields aligned to 4.
struct Page<'a> {
    buf: &'a mut [u8],
    at: usize,
}

impl<'a> Page<'a> {
    fn new(buf: &'a mut [u8]) -> Self {
        buf.fill(0);
        Self { buf, at: 0 }
    }

    fn align4(&mut self) {
        self.at = self.at.next_multiple_of(4);
    }

    fn bytes(&mut self, b: [u8; 4]) {
        self.align4();
        self.buf[self.at..self.at + 4].copy_from_slice(&b);
        self.at += 4;
    }

    fn int(&mut self, v: i32) {
        self.bytes(v.to_le_bytes());
    }

    fn float(&mut self, v: f64) {
        self.bytes((v as f32).to_le_bytes());
    }

    fn floats(&mut self, v: &[f64]) {
        for &x in v {
            self.float(x);
        }
    }

    /// `n` zero bytes (fields we leave empty), after aligning.
    fn skip4(&mut self, count: usize) {
        self.align4();
        self.at += 4 * count;
    }

    /// `wchar_t[n]`: UTF-16, cut to leave room for the null.
    fn wstr(&mut self, s: &str, n: usize) {
        for (k, u) in s.encode_utf16().take(n - 1).enumerate() {
            let i = self.at + 2 * k;
            self.buf[i..i + 2].copy_from_slice(&u.to_le_bytes());
        }
        self.at += 2 * n;
    }
}

fn ms(t: Option<f64>) -> i32 {
    t.map_or(0, |t| (t * 1000.0).round().clamp(0.0, i32::MAX as f64) as i32)
}

/// AC's lap-time text, "1:23:456"; "-:--:---" for none.
fn time_text(t: Option<f64>) -> String {
    match t {
        None => "-:--:---".into(),
        Some(t) => {
            let ms = ms(Some(t));
            format!("{}:{:02}:{:03}", ms / 60_000, ms / 1000 % 60, ms % 1000)
        }
    }
}

const PSI: f64 = 6894.757;

/// `SPageFilePhysics`, up to the tyre temperatures.
pub fn encode_physics(buf: &mut [u8], packet: i32, f: &Frame) {
    let mut p = Page::new(buf);
    p.int(packet);
    p.float(f.throttle); // gas
    p.float(f.brake);
    p.float(f.fuel_l); // fuel [l]
    p.int(f.gear + 1);
    p.int(f.rpm.round() as i32); // rpms
    p.float(0.0); // steerAngle
    p.float(f.speed_kmh);
    p.skip4(3 + 3); // velocity, accG
    p.skip4(4); // wheelSlip
    p.floats(&f.wheel_load);
    p.floats(&f.tyre_pressure_pa.map(|pa| pa / PSI)); // wheelsPressure
    p.skip4(4 + 4 + 4); // wheelAngularSpeed, tyreWear, tyreDirtyLevel
    p.floats(&f.tyre_core_c); // tyreCoreTemperature
    p.skip4(4); // camberRAD
    p.floats(&f.suspension_travel);
    // drs, tc, heading, pitch, roll, cgHeight, carDamage[5],
    // numberOfTyresOut, pitLimiterOn, abs, kersCharge, kersInput,
    // autoShifterOn, rideHeight[2], turboBoost, ballast, airDensity,
    // airTemp, roadTemp, localAngularVel[3], finalFF, performanceMeter,
    // engineBrake, ersRecoveryLevel, ersPowerLevel, ersHeatCharging,
    // ersIsCharging, kersCurrentKJ, drsAvailable, drsEnabled
    p.skip4(6 + 5 + 6 + 2 + 5 + 3 + 2 + 5 + 1 + 2);
    p.floats(&f.brake_disc_c); // brakeTemp
    p.skip4(1); // clutch
    // tyreTempI, tyreTempM, tyreTempO: the tread surface for all three.
    for _ in 0..3 {
        p.floats(&f.tyre_surface_c);
    }
    // isAIControlled, tyreContactPoint/Normal/Heading[4][3], brakeBias,
    // localVelocity[3]; then ACC's: P2PActivations, P2PStatus,
    // currentMaxRpm, mz[4], fx[4], fy[4], slipRatio[4], slipAngle[4],
    // tcinAction, absInAction, suspensionDamage[4], tyreTemp[4], waterTemp.
    p.skip4(1 + 36 + 1 + 3 + 3 + 20 + 2 + 4 + 4 + 1);
    p.floats(&f.brake_pressure); // brakePressure
    p.skip4(2); // frontBrakeCompound, rearBrakeCompound
    p.floats(&f.pad_life_mm); // padLife
}

/// `SPageFileGraphic`, up to the car's position on the lap.
pub fn encode_graphics(buf: &mut [u8], packet: i32, status: i32, f: &LapFrame) {
    let mut p = Page::new(buf);
    p.int(packet);
    p.int(status);
    p.int(0); // session: practice
    p.wstr(&time_text(f.current), 15);
    p.wstr(&time_text(f.last), 15);
    p.wstr(&time_text(f.best), 15);
    p.wstr(&time_text(f.last_sector), 15); // split
    p.int(f.completed as i32);
    p.int(1); // position
    p.int(ms(f.current));
    p.int(ms(f.last));
    p.int(ms(f.best));
    p.float(0.0); // sessionTimeLeft
    p.float(f.distance); // distanceTraveled
    p.int(0); // isInPit
    p.int(f.sector as i32); // currentSectorIndex
    p.int(ms(f.last_sector)); // lastSectorTime
    p.int(0); // numberOfLaps: open session
}

/// `SPageFileStatic`, up to the track configuration.
pub fn encode_static(buf: &mut [u8], s: &Session) {
    let mut p = Page::new(buf);
    p.wstr("1.7", 15); // smVersion
    p.wstr("apex-sim", 15); // acVersion
    p.int(1); // numberOfSessions
    p.int(1); // numCars
    p.wstr(&s.car, 33);
    p.wstr(&s.track, 33);
    p.wstr("", 33); // playerName
    p.wstr("", 33); // playerSurname
    p.wstr("", 33); // playerNick
    p.int(SECTORS as i32);
    p.float(0.0); // maxTorque
    p.float(0.0); // maxPower
    p.int(s.rev_limit_rpm.round() as i32); // maxRpm
    p.float(s.max_fuel_l); // maxFuel
    // suspensionMaxTravel[4], tyreRadius[4], maxTurboBoost,
    // deprecated_1, deprecated_2, penaltiesEnabled, aidFuelRate,
    // aidTireRate, aidMechanicalDamage, aidAllowTyreBlankets, aidStability,
    // aidAutoClutch, aidAutoBlip, hasDRS, hasERS, hasKERS, kersMaxJ,
    // engineBrakeSettingsCount, ersPowerControllerCount
    p.skip4(4 + 4 + 3 + 1 + 7 + 3 + 1 + 2);
    p.float(s.track_length); // trackSPlineLength
}

#[cfg(windows)]
pub use publisher::Publisher;

#[cfg(windows)]
mod publisher {
    use super::*;
    use apex_platform::shared_memory::SharedMemory;
    use std::io::{self, Read};
    use std::os::windows::process::CommandExt;
    use std::path::Path;
    use std::process::{Child, Command, Stdio};

    /// Where the beacon's hard link goes.
    const BEACON_DIR: &str = "out/dash";
    /// Process creation flag: no console, so Ctrl+C in drive's console
    /// does not reach it.
    const CREATE_NO_WINDOW: u32 = 0x0800_0000;

    /// Publishes the dash pages and runs the beacon while it lives.
    pub struct Publisher {
        /// Written once; held so the page stays open.
        _statics: SharedMemory,
        physics: SharedMemory,
        graphics: SharedMemory,
        buf: Box<[u8; PAGE_BYTES]>,
        packet: i32,
        beacon: Option<Child>,
    }

    impl Publisher {
        /// Creates the pages, writes the session page and starts the beacon.
        /// Returns a note for the console alongside.
        pub fn start(session: &Session) -> Result<(Self, String), String> {
            let open = |name: &str| SharedMemory::create(name, PAGE_BYTES).map_err(|e| format!("{name}: {e}"));
            let mut statics = open(STATIC_NAME)?;
            let physics = open(PHYSICS_NAME)?;
            let graphics = open(GRAPHICS_NAME)?;
            let mut buf = Box::new([0u8; PAGE_BYTES]);
            encode_static(&mut buf[..], session);
            statics.write(&buf[..]);
            let mut note = String::new();
            if physics.existed() {
                note.push_str(" (another program had the AC pages open: is Assetto Corsa running?)");
            }
            let beacon = match spawn_beacon() {
                Ok(child) => Some(child),
                Err(e) => {
                    note.push_str(&format!(" (no {BEACON_EXE} beacon: {e}; SimPro will not see it)"));
                    None
                }
            };
            let p = Self { _statics: statics, physics, graphics, buf, packet: 0, beacon };
            Ok((p, note))
        }

        /// Writes the physics and graphics pages.
        pub fn publish(&mut self, frame: &Frame) {
            self.packet = self.packet.wrapping_add(1);
            encode_physics(&mut self.buf[..], self.packet, frame);
            self.physics.write(&self.buf[..]);
            encode_graphics(&mut self.buf[..], self.packet, STATUS_LIVE, &frame.laps);
            self.graphics.write(&self.buf[..]);
        }
    }

    impl Drop for Publisher {
        fn drop(&mut self) {
            // Session over: dashes go back to idle even if a reader keeps
            // the pages open.
            self.packet = self.packet.wrapping_add(1);
            encode_graphics(&mut self.buf[..], self.packet, STATUS_OFF, &LapFrame::default());
            self.graphics.write(&self.buf[..]);
            if let Some(mut child) = self.beacon.take() {
                drop(child.stdin.take());
                let _ = child.kill();
                let _ = child.wait();
            }
        }
    }

    /// Starts `out/dash/acs.exe dash-beacon`, a link to this binary.
    fn spawn_beacon() -> io::Result<Child> {
        let exe = std::env::current_exe()?;
        std::fs::create_dir_all(BEACON_DIR)?;
        let link = std::path::absolute(Path::new(BEACON_DIR).join(BEACON_EXE))?;
        // A fresh link each run follows rebuilds. If the old one is still
        // running (removal fails), it is still a drive binary: use it.
        if (std::fs::remove_file(&link).is_ok() || !link.exists()) && std::fs::hard_link(&exe, &link).is_err() {
            std::fs::copy(&exe, &link)?;
        }
        Command::new(&link)
            .arg("dash-beacon")
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .creation_flags(CREATE_NO_WINDOW)
            .spawn()
    }

    /// `drive dash-beacon`: wait for stdin to close (drive exited), then
    /// return. Touches no devices.
    pub fn beacon() {
        let _ = io::stdin().read_to_end(&mut Vec::new());
    }
}

#[cfg(windows)]
pub use publisher::beacon;

#[cfg(test)]
mod tests {
    use super::*;

    fn i32_at(b: &[u8], at: usize) -> i32 {
        i32::from_le_bytes(b[at..at + 4].try_into().unwrap())
    }

    fn f32_at(b: &[u8], at: usize) -> f32 {
        f32::from_le_bytes(b[at..at + 4].try_into().unwrap())
    }

    fn wstr_at(b: &[u8], at: usize, n: usize) -> String {
        let units: Vec<u16> = (0..n).map(|k| u16::from_le_bytes([b[at + 2 * k], b[at + 2 * k + 1]])).take_while(|&u| u != 0).collect();
        String::from_utf16(&units).unwrap()
    }

    /// Offsets from AC's shared-memory header (v1.7, pack(4)), as readers
    /// such as SimHub use them.
    #[test]
    fn physics_fields_land_at_acs_offsets() {
        let mut b = [0u8; PAGE_BYTES];
        let f = Frame {
            speed_kmh: 123.5,
            rpm: 6543.4,
            gear: 3,
            throttle: 0.75,
            brake: 0.25,
            wheel_load: [1000.0, 1100.0, 1200.0, 1300.0],
            suspension_travel: [0.01, 0.02, 0.03, 0.04],
            tyre_core_c: [70.0, 71.0, 72.0, 73.0],
            tyre_surface_c: [80.0, 81.0, 82.0, 83.0],
            tyre_pressure_pa: [20.0 * PSI; 4],
            brake_disc_c: [300.0, 310.0, 250.0, 260.0],
            fuel_l: 18.5,
            brake_pressure: [0.5, 0.5, 0.25, 0.25],
            pad_life_mm: [11.9, 11.8, 6.0, 5.5],
            laps: LapFrame::default(),
        };
        encode_physics(&mut b, 42, &f);
        assert_eq!(i32_at(&b, 0), 42);
        assert_eq!(f32_at(&b, 4), 0.75); // gas
        assert_eq!(f32_at(&b, 8), 0.25); // brake
        assert_eq!(f32_at(&b, 12), 18.5); // fuel [l]
        assert_eq!(i32_at(&b, 16), 4); // gear: 3rd
        assert_eq!(i32_at(&b, 20), 6543); // rpms
        assert_eq!(f32_at(&b, 28), 123.5); // speedKmh
        assert_eq!(f32_at(&b, 72), 1000.0); // wheelLoad[0]
        assert!((f32_at(&b, 88) - 20.0).abs() < 1e-4); // wheelsPressure[0] [psi]
        assert_eq!(f32_at(&b, 152), 70.0); // tyreCoreTemperature[0]
        assert_eq!(f32_at(&b, 196), 0.04); // suspensionTravel[3]
        assert_eq!(f32_at(&b, 348), 300.0); // brakeTemp[0]
        assert_eq!(f32_at(&b, 360), 260.0); // brakeTemp[3]
        assert_eq!(f32_at(&b, 364), 0.0); // clutch: not written
        assert_eq!(f32_at(&b, 368), 80.0); // tyreTempI[0]
        assert_eq!(f32_at(&b, 384 + 12), 83.0); // tyreTempM[3]
        assert_eq!(f32_at(&b, 400), 80.0); // tyreTempO[0]
        assert_eq!(i32_at(&b, 416), 0); // isAIControlled: not written
        // ACC's extension (shared memory 1.8): the brakes (APE-238).
        assert_eq!(f32_at(&b, 716), 0.5); // brakePressure[0]
        assert_eq!(f32_at(&b, 728), 0.25); // brakePressure[3]
        assert_eq!(i32_at(&b, 732), 0); // frontBrakeCompound: not written
        assert_eq!(f32_at(&b, 740), 11.9); // padLife[0]
        assert_eq!(f32_at(&b, 752), 5.5); // padLife[3]
        assert_eq!(f32_at(&b, 756), 0.0); // discLife[0]: not written
    }

    #[test]
    fn gears_use_acs_numbering() {
        let mut b = [0u8; PAGE_BYTES];
        for (ours, ac) in [(-1, 0), (0, 1), (1, 2)] {
            encode_physics(&mut b, 1, &Frame { gear: ours, ..Default::default() });
            assert_eq!(i32_at(&b, 16), ac);
        }
    }

    #[test]
    fn graphics_fields_land_at_acs_offsets() {
        let mut b = [0u8; PAGE_BYTES];
        let laps = LapFrame { completed: 3, current: Some(12.3456), last: Some(83.456), best: Some(82.001), sector: 1, last_sector: Some(30.5), distance: 5000.0 };
        encode_graphics(&mut b, 7, STATUS_LIVE, &laps);
        assert_eq!(i32_at(&b, 0), 7);
        assert_eq!(i32_at(&b, 4), STATUS_LIVE);
        assert_eq!(wstr_at(&b, 12, 15), "0:12:346"); // currentTime
        assert_eq!(wstr_at(&b, 42, 15), "1:23:456"); // lastTime
        assert_eq!(wstr_at(&b, 72, 15), "1:22:001"); // bestTime
        assert_eq!(i32_at(&b, 132), 3); // completedLaps
        assert_eq!(i32_at(&b, 136), 1); // position
        assert_eq!(i32_at(&b, 140), 12346); // iCurrentTime
        assert_eq!(i32_at(&b, 144), 83456); // iLastTime
        assert_eq!(i32_at(&b, 148), 82001); // iBestTime
        assert_eq!(f32_at(&b, 156), 5000.0); // distanceTraveled
        assert_eq!(i32_at(&b, 164), 1); // currentSectorIndex
        assert_eq!(i32_at(&b, 168), 30500); // lastSectorTime
        assert_eq!(i32_at(&b, 172), 0); // numberOfLaps
    }

    #[test]
    fn no_lap_yet_reads_as_dashes_and_zero() {
        let mut b = [0u8; PAGE_BYTES];
        encode_graphics(&mut b, 1, STATUS_LIVE, &LapFrame::default());
        assert_eq!(wstr_at(&b, 72, 15), "-:--:---");
        assert_eq!(i32_at(&b, 148), 0);
    }

    #[test]
    fn static_fields_land_at_acs_offsets() {
        let mut b = [0u8; PAGE_BYTES];
        let s = Session { car: "ff1600_placeholder".into(), track: "brands_hatch_indy".into(), rev_limit_rpm: 6800.0, track_length: 1944.0, max_fuel_l: 25.0 };
        encode_static(&mut b, &s);
        assert_eq!(wstr_at(&b, 0, 15), "1.7");
        assert_eq!(i32_at(&b, 60), 1); // numberOfSessions
        assert_eq!(wstr_at(&b, 68, 33), "ff1600_placeholder"); // carModel
        assert_eq!(wstr_at(&b, 134, 33), "brands_hatch_indy"); // track
        assert_eq!(i32_at(&b, 400), 3); // sectorCount
        assert_eq!(i32_at(&b, 412), 6800); // maxRpm
        assert_eq!(f32_at(&b, 416), 25.0); // maxFuel
        assert_eq!(f32_at(&b, 520), 1944.0); // trackSPlineLength
    }

    #[test]
    fn long_names_are_cut_and_terminated() {
        let mut b = [0u8; PAGE_BYTES];
        let s = Session { car: "x".repeat(40), track: "t".into(), rev_limit_rpm: 1.0, track_length: 0.0, max_fuel_l: 0.0 };
        encode_static(&mut b, &s);
        assert_eq!(wstr_at(&b, 68, 33), "x".repeat(32));
        assert_eq!(wstr_at(&b, 134, 33), "t");
    }
}
