use apex_track::SECTORS;

pub const PAGE_BYTES: usize = 4096;

pub const PHYSICS_NAME: &str = "Local\\acpmf_physics";
pub const GRAPHICS_NAME: &str = "Local\\acpmf_graphics";
pub const STATIC_NAME: &str = "Local\\acpmf_static";

pub const BEACON_EXE: &str = "acs.exe";

pub const STATUS_OFF: i32 = 0;
pub const STATUS_LIVE: i32 = 2;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Frame {
    pub speed_kmh: f64,
    pub rpm: f64,
    pub gear: i32,
    pub throttle: f64,
    pub brake: f64,
    pub wheel_load: [f64; 4],
    pub suspension_travel: [f64; 4],
    pub tyre_core_c: [f64; 4],
    pub tyre_surface_c: [f64; 4],
    pub tyre_pressure_pa: [f64; 4],
    pub brake_disc_c: [f64; 4],
    pub fuel_l: f64,
    pub brake_pressure: [f64; 4],
    pub pad_life_mm: [f64; 4],
    pub laps: LapFrame,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LapFrame {
    pub completed: usize,
    pub current: Option<f64>,
    pub last: Option<f64>,
    pub best: Option<f64>,
    pub sector: usize,
    pub last_sector: Option<f64>,
    pub distance: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Session {
    pub car: String,
    pub track: String,
    pub rev_limit_rpm: f64,
    pub track_length: f64,
    pub max_fuel_l: f64,
}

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

    fn skip4(&mut self, count: usize) {
        self.align4();
        self.at += 4 * count;
    }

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

pub fn encode_physics(buf: &mut [u8], packet: i32, f: &Frame) {
    let mut p = Page::new(buf);
    p.int(packet);
    p.float(f.throttle);
    p.float(f.brake);
    p.float(f.fuel_l);
    p.int(f.gear + 1);
    p.int(f.rpm.round() as i32);
    p.float(0.0);
    p.float(f.speed_kmh);
    p.skip4(3 + 3);
    p.skip4(4);
    p.floats(&f.wheel_load);
    p.floats(&f.tyre_pressure_pa.map(|pa| pa / PSI));
    p.skip4(4 + 4 + 4);
    p.floats(&f.tyre_core_c);
    p.skip4(4);
    p.floats(&f.suspension_travel);
    p.skip4(6 + 5 + 6 + 2 + 5 + 3 + 2 + 5 + 1 + 2);
    p.floats(&f.brake_disc_c);
    p.skip4(1);
    for _ in 0..3 {
        p.floats(&f.tyre_surface_c);
    }
    p.skip4(1 + 36 + 1 + 3 + 3 + 20 + 2 + 4 + 4 + 1);
    p.floats(&f.brake_pressure);
    p.skip4(2);
    p.floats(&f.pad_life_mm);
}

pub fn encode_graphics(buf: &mut [u8], packet: i32, status: i32, f: &LapFrame) {
    let mut p = Page::new(buf);
    p.int(packet);
    p.int(status);
    p.int(0);
    p.wstr(&time_text(f.current), 15);
    p.wstr(&time_text(f.last), 15);
    p.wstr(&time_text(f.best), 15);
    p.wstr(&time_text(f.last_sector), 15);
    p.int(f.completed as i32);
    p.int(1);
    p.int(ms(f.current));
    p.int(ms(f.last));
    p.int(ms(f.best));
    p.float(0.0);
    p.float(f.distance);
    p.int(0);
    p.int(f.sector as i32);
    p.int(ms(f.last_sector));
    p.int(0);
}

pub fn encode_static(buf: &mut [u8], s: &Session) {
    let mut p = Page::new(buf);
    p.wstr("1.7", 15);
    p.wstr("apex-sim", 15);
    p.int(1);
    p.int(1);
    p.wstr(&s.car, 33);
    p.wstr(&s.track, 33);
    p.wstr("", 33);
    p.wstr("", 33);
    p.wstr("", 33);
    p.int(SECTORS as i32);
    p.float(0.0);
    p.float(0.0);
    p.int(s.rev_limit_rpm.round() as i32);
    p.float(s.max_fuel_l);
    p.skip4(4 + 4 + 3 + 1 + 7 + 3 + 1 + 2);
    p.float(s.track_length);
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

    const BEACON_DIR: &str = "out/dash";
    const CREATE_NO_WINDOW: u32 = 0x0800_0000;

    pub struct Publisher {
        _statics: SharedMemory,
        physics: SharedMemory,
        graphics: SharedMemory,
        buf: Box<[u8; PAGE_BYTES]>,
        packet: i32,
        beacon: Option<Child>,
    }

    impl Publisher {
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

    fn spawn_beacon() -> io::Result<Child> {
        let exe = std::env::current_exe()?;
        std::fs::create_dir_all(BEACON_DIR)?;
        let link = std::path::absolute(Path::new(BEACON_DIR).join(BEACON_EXE))?;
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
        assert_eq!(f32_at(&b, 4), 0.75);
        assert_eq!(f32_at(&b, 8), 0.25);
        assert_eq!(f32_at(&b, 12), 18.5);
        assert_eq!(i32_at(&b, 16), 4);
        assert_eq!(i32_at(&b, 20), 6543);
        assert_eq!(f32_at(&b, 28), 123.5);
        assert_eq!(f32_at(&b, 72), 1000.0);
        assert!((f32_at(&b, 88) - 20.0).abs() < 1e-4);
        assert_eq!(f32_at(&b, 152), 70.0);
        assert_eq!(f32_at(&b, 196), 0.04);
        assert_eq!(f32_at(&b, 348), 300.0);
        assert_eq!(f32_at(&b, 360), 260.0);
        assert_eq!(f32_at(&b, 364), 0.0);
        assert_eq!(f32_at(&b, 368), 80.0);
        assert_eq!(f32_at(&b, 384 + 12), 83.0);
        assert_eq!(f32_at(&b, 400), 80.0);
        assert_eq!(i32_at(&b, 416), 0);
        assert_eq!(f32_at(&b, 716), 0.5);
        assert_eq!(f32_at(&b, 728), 0.25);
        assert_eq!(i32_at(&b, 732), 0);
        assert_eq!(f32_at(&b, 740), 11.9);
        assert_eq!(f32_at(&b, 752), 5.5);
        assert_eq!(f32_at(&b, 756), 0.0);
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
        assert_eq!(wstr_at(&b, 12, 15), "0:12:346");
        assert_eq!(wstr_at(&b, 42, 15), "1:23:456");
        assert_eq!(wstr_at(&b, 72, 15), "1:22:001");
        assert_eq!(i32_at(&b, 132), 3);
        assert_eq!(i32_at(&b, 136), 1);
        assert_eq!(i32_at(&b, 140), 12346);
        assert_eq!(i32_at(&b, 144), 83456);
        assert_eq!(i32_at(&b, 148), 82001);
        assert_eq!(f32_at(&b, 156), 5000.0);
        assert_eq!(i32_at(&b, 164), 1);
        assert_eq!(i32_at(&b, 168), 30500);
        assert_eq!(i32_at(&b, 172), 0);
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
        let s = Session { car: "ff1600_placeholder".into(), track: "zandvoort".into(), rev_limit_rpm: 6800.0, track_length: 4257.0, max_fuel_l: 25.0 };
        encode_static(&mut b, &s);
        assert_eq!(wstr_at(&b, 0, 15), "1.7");
        assert_eq!(i32_at(&b, 60), 1);
        assert_eq!(wstr_at(&b, 68, 33), "ff1600_placeholder");
        assert_eq!(wstr_at(&b, 134, 33), "zandvoort");
        assert_eq!(i32_at(&b, 400), 3);
        assert_eq!(i32_at(&b, 412), 6800);
        assert_eq!(f32_at(&b, 416), 25.0);
        assert_eq!(f32_at(&b, 520), 4257.0);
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
