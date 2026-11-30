use serde::Deserialize;
use std::path::{Path, PathBuf};

pub(crate) const DEFAULT_FILE: &str = "data/visual/fixtures.toml";
pub(crate) const DEFAULT_OUT: &str = "out/fixtures";

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct File {
    scene: Vec<Scene>,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Scene {
    pub(crate) name: String,
    pub(crate) about: String,
    #[serde(default = "default_track")]
    pub(crate) track: String,
    #[serde(default = "default_car")]
    pub(crate) car: String,
    pub(crate) at: Spot,
    pub(crate) camera: Camera,
    #[serde(default)]
    pub(crate) clock: Clock,
    #[serde(default)]
    pub(crate) weather: Weather,
    #[serde(default)]
    pub(crate) settings: Settings,
    #[serde(default = "default_size")]
    pub(crate) size: [u32; 2],
    #[serde(default = "default_settle")]
    pub(crate) settle: f64,
    #[serde(default = "default_buffers")]
    pub(crate) buffers: Vec<String>,
    #[serde(default)]
    pub(crate) sequence: Option<Sequence>,
    #[serde(default)]
    pub(crate) wear: Option<f64>,
}

pub(crate) const MAX_SEQUENCE_FRAMES: usize = 24;

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Sequence {
    pub(crate) frames: usize,
    pub(crate) dt: f64,
    #[serde(default)]
    pub(crate) speed: f64,
    #[serde(default)]
    pub(crate) turn_deg_s: f64,
    #[serde(default)]
    pub(crate) roll: Option<Roll>,
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Roll {
    pub(crate) speed: f64,
    #[serde(default)]
    pub(crate) steer_deg: f64,
    #[serde(default = "default_run_up")]
    pub(crate) run_up: f64,
}

impl Roll {
    fn check(&self) -> Result<(), &'static str> {
        if !(self.speed > 0.0 && self.speed <= 80.0) {
            return Err("a roll's speed over 0 and at most 80 m/s");
        }
        if !(self.steer_deg.is_finite() && self.steer_deg.abs() <= 180.0) {
            return Err("a roll's steer_deg within 180 deg");
        }
        if !(0.0..=10.0).contains(&self.run_up) {
            return Err("a roll's run_up 0 .. 10 s");
        }
        Ok(())
    }
}

impl Sequence {
    pub(crate) fn frame_name(k: usize) -> String {
        format!("frame_{k:02}")
    }

    fn check(&self, camera: &Camera) -> Result<(), &'static str> {
        if !(2..=MAX_SEQUENCE_FRAMES).contains(&self.frames) {
            return Err("a sequence of 2 .. 24 frames");
        }
        if !(self.dt > 0.0 && self.dt <= 0.5) {
            return Err("a sequence's dt over 0 and at most 0.5 s");
        }
        if !self.speed.is_finite() || self.speed.abs() > 100.0 || !self.turn_deg_s.is_finite() || self.turn_deg_s.abs() > 360.0 {
            return Err("a sequence's speed within 100 m/s and turn_deg_s within 360 deg/s");
        }
        if self.speed != 0.0 && !matches!(camera, Camera::Track { .. }) {
            return Err("a sequence's speed moves a track camera along the lap: only with kind = \"track\"");
        }
        if self.turn_deg_s != 0.0 && !matches!(camera, Camera::Orbit { .. }) {
            return Err("a sequence's turn_deg_s turns an orbit camera round the car: only with kind = \"orbit\"");
        }
        self.roll.as_ref().map_or(Ok(()), Roll::check)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Spot {
    pub(crate) s: f64,
    #[serde(default)]
    pub(crate) offset: f64,
    #[serde(default)]
    pub(crate) steer_deg: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(tag = "kind", rename_all = "lowercase", deny_unknown_fields)]
pub(crate) enum Camera {
    Orbit {
        bearing_deg: f64,
        distance: f64,
        height: f64,
        #[serde(default)]
        target: [f64; 3],
    },
    Cockpit,
    Track {
        s: f64,
        offset: f64,
        height: f64,
        look_s: f64,
        #[serde(default)]
        look_offset: f64,
        #[serde(default = "default_look_height")]
        look_height: f64,
        #[serde(default = "default_fov")]
        fov_deg: f64,
    },
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Clock {
    pub(crate) date: String,
    pub(crate) time: String,
}

impl Default for Clock {
    fn default() -> Self {
        Clock { date: "06-21".into(), time: "14:00".into() }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Weather {
    #[serde(default)]
    pub(crate) clouds: f64,
    #[serde(default = "default_visibility")]
    pub(crate) visibility_km: f64,
    #[serde(default)]
    pub(crate) rain: f64,
    #[serde(default)]
    pub(crate) wetness: f64,
}

impl Default for Weather {
    fn default() -> Self {
        Weather { clouds: 0.0, visibility_km: default_visibility(), rain: 0.0, wetness: 0.0 }
    }
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Settings {
    #[serde(default = "default_quality")]
    pub(crate) quality: String,
    #[serde(default = "default_textures")]
    pub(crate) textures: String,
    #[serde(default)]
    pub(crate) auto_exposure: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Settings { quality: default_quality(), textures: default_textures(), auto_exposure: false }
    }
}

fn default_track() -> String {
    "zandvoort".into()
}

fn default_car() -> String {
    "cars/ff1600_placeholder.toml".into()
}

fn default_size() -> [u32; 2] {
    [1600, 900]
}

fn default_settle() -> f64 {
    1.0
}

fn default_buffers() -> Vec<String> {
    apex_render::Diagnostic::ALL.iter().map(|d| d.name().to_string()).collect()
}

fn default_run_up() -> f64 {
    2.0
}

fn default_look_height() -> f64 {
    0.5
}

fn default_fov() -> f64 {
    40.0
}

fn default_visibility() -> f64 {
    40.0
}

fn default_quality() -> String {
    "high".into()
}

fn default_textures() -> String {
    "none".into()
}

impl Scene {
    pub(crate) fn diagnostics(&self) -> Result<Vec<apex_render::Diagnostic>, String> {
        let known = || apex_render::Diagnostic::ALL.iter().map(|d| d.name()).collect::<Vec<_>>().join(", ");
        let mut out: Vec<apex_render::Diagnostic> = Vec::new();
        for b in &self.buffers {
            let d = apex_render::Diagnostic::parse(b).ok_or_else(|| match apex_render::Diagnostic::UNAVAILABLE.iter().find(|u| u.0 == b) {
                Some((_, why)) => format!("fixture {:?}: buffer {b:?} is not available: {why}", self.name),
                None => format!("fixture {:?}: no buffer {b:?} (known: {})", self.name, known()),
            })?;
            if out.contains(&d) {
                return Err(format!("fixture {:?}: buffer {b:?} twice", self.name));
            }
            out.push(d);
        }
        if out.first() != Some(&apex_render::Diagnostic::Beauty) {
            return Err(format!("fixture {:?}: buffers start with \"beauty\"", self.name));
        }
        Ok(out)
    }

    fn check(&self) -> Result<(), String> {
        let bad = |what: &str| Err(format!("fixture {:?}: {what}", self.name));
        if self.name.is_empty() || !self.name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_') {
            return bad("a name of letters, digits and _");
        }
        if !(0.2..=30.0).contains(&self.settle) {
            return bad("settle 0.2 .. 30 s");
        }
        if self.size[0] < 64 || self.size[1] < 64 || self.size[0] > 7680 || self.size[1] > 4320 {
            return bad("size 64 .. 7680 x 4320");
        }
        crate::quality::Quality::parse(&self.settings.quality).map_err(|e| format!("fixture {:?}: {e}", self.name))?;
        self.diagnostics()?;
        let w = &self.weather;
        if !(0.0..=1.0).contains(&w.clouds) || !(0.0..=1.0).contains(&w.rain) || !(0.0..=1.0).contains(&w.wetness) || w.visibility_km.is_nan() || w.visibility_km <= 0.0 {
            return bad("clouds, rain and wetness 0 .. 1, visibility over 0 km");
        }
        if let Camera::Orbit { distance, .. } = self.camera
            && (distance.is_nan() || distance <= 0.0)
        {
            return bad("an orbit camera's distance over 0 m");
        }
        if let Camera::Track { fov_deg, .. } = self.camera
            && !(1.0..=120.0).contains(&fov_deg)
        {
            return bad("fov_deg 1 .. 120");
        }
        if let Some(q) = &self.sequence {
            q.check(&self.camera).or_else(bad)?;
        }
        Ok(())
    }
}

pub(crate) fn parse(text: &str, shown: &str) -> Result<Vec<Scene>, String> {
    let file: File = toml::from_str(text).map_err(|e| format!("{shown}: {e}"))?;
    for (k, s) in file.scene.iter().enumerate() {
        s.check()?;
        if file.scene[..k].iter().any(|o| o.name == s.name) {
            return Err(format!("{shown}: two fixtures named {:?}", s.name));
        }
    }
    Ok(file.scene)
}

pub(crate) fn load(path: &Path) -> Result<Vec<Scene>, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    parse(&text, &apex_evidence::slash(path))
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) enum Action {
    List(PathBuf),
    Run(Batch),
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Batch {
    pub(crate) scenes: Vec<Scene>,
    pub(crate) out: PathBuf,
    pub(crate) twice: bool,
    pub(crate) model: Option<String>,
}

pub(crate) fn parse_args(args: &[String]) -> Result<Action, String> {
    let mut names: Option<&str> = None;
    let mut file = PathBuf::from(DEFAULT_FILE);
    let mut out = PathBuf::from(DEFAULT_OUT);
    let mut twice = false;
    let mut model = None;
    let mut it = args.iter();
    while let Some(a) = it.next() {
        let mut value = |what: &str| it.next().filter(|v| !v.starts_with("--")).cloned().ok_or(format!("{a} needs {what}"));
        match a.as_str() {
            "--file" => file = PathBuf::from(value("a fixtures file (.toml)")?),
            "--out" => out = PathBuf::from(value("a directory")?),
            "--twice" => twice = true,
            "--model" => model = Some(value("a .glb file or none")?),
            other if other.starts_with('-') => return Err(format!("unknown option {other:?} for drive fixtures")),
            other if names.is_none() => names = Some(other),
            other => return Err(format!("unexpected argument {other:?}: give fixtures as one list, NAME,NAME")),
        }
    }
    if names == Some("list") {
        return Ok(Action::List(file));
    }
    let all = load(&file)?;
    let scenes = match names {
        None => return Err("drive fixtures needs `list`, a fixture's name (or several, NAME,NAME) or `all`".into()),
        Some("all") => all,
        Some(list) => list
            .split(',')
            .map(|n| all.iter().find(|s| s.name == n.trim()).cloned().ok_or(format!("no fixture {:?} in {} (drive fixtures list)", n.trim(), file.display())))
            .collect::<Result<Vec<_>, _>>()?,
    };
    Ok(Action::Run(Batch { scenes, out, twice, model }))
}

pub(crate) fn list_text(scenes: &[Scene]) -> String {
    let mut t = String::new();
    for s in scenes {
        let camera = match s.camera {
            Camera::Orbit { .. } => "orbit".to_string(),
            Camera::Cockpit => "cockpit".to_string(),
            Camera::Track { s, .. } => format!("track camera at s {s:.0}"),
        };
        let sequence = s.sequence.map_or(String::new(), |q| {
            let rolling = q.roll.map_or(String::new(), |r| format!(", the car rolling at {:.0} m/s", r.speed));
            format!(", {} frames {:.0} ms apart{rolling}", q.frames, q.dt * 1e3)
        });
        t.push_str(&format!(
            "{:<22} {} at s {:.0}, {camera}{sequence}, {} {}, {} quality, {}x{}: {}\n",
            s.name, s.track, s.at.s, s.clock.date, s.clock.time, s.settings.quality, s.size[0], s.size[1], s.about
        ));
    }
    t
}

#[cfg(test)]
mod tests {
    use super::*;

    fn data_file() -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../..").join(DEFAULT_FILE)
    }

    #[test]
    fn the_bundled_fixtures_load_and_cover_the_car_and_the_track() {
        let scenes = load(&data_file()).unwrap();
        assert!(scenes.len() >= 5, "{scenes:?}");
        assert!(scenes.iter().any(|s| matches!(s.camera, Camera::Orbit { .. })), "a close look at the FF1600");
        assert!(scenes.iter().any(|s| matches!(s.camera, Camera::Cockpit)));
        assert!(scenes.iter().any(|s| matches!(s.camera, Camera::Track { .. })), "a view of Zandvoort");
        assert!(scenes.iter().any(|s| s.weather.rain > 0.0 || s.weather.wetness > 0.0), "a wet scene");
        assert!(scenes.iter().all(|s| s.track == "zandvoort" && s.settings.textures == "none"));
        assert!(scenes.iter().any(|s| s.sequence.is_some_and(|q| q.speed != 0.0)), "a moving sequence for the temporal category");
        let rolling: Vec<&Scene> = scenes.iter().filter(|s| s.sequence.is_some_and(|q| q.roll.is_some())).collect();
        assert!(rolling.iter().any(|s| s.weather.wetness > 0.0), "the car rolling in the wet, throwing spray");
        assert!(rolling.iter().any(|s| s.weather.wetness == 0.0), "the car rolling on a dry track");
    }

    #[test]
    fn a_sequence_moves_only_the_camera_it_can() {
        let scene = |camera: &str, sequence: &str| format!("[[scene]]\nname = \"q\"\nabout = \"x\"\nat = {{ s = 10 }}\ncamera = {camera}\nsequence = {sequence}\n");
        let track = "{ kind = \"track\", s = 20, offset = 5, height = 2, look_s = 30 }";
        let orbit = "{ kind = \"orbit\", bearing_deg = 30, distance = 4, height = 1 }";
        let s = &parse(&scene(track, "{ frames = 6, dt = 0.032, speed = 10 }"), "t").unwrap()[0];
        assert_eq!(s.sequence, Some(Sequence { frames: 6, dt: 0.032, speed: 10.0, turn_deg_s: 0.0, roll: None }));
        assert!(parse(&scene(orbit, "{ frames = 6, dt = 0.032, turn_deg_s = 20 }"), "t").is_ok());
        assert!(parse(&scene(orbit, "{ frames = 6, dt = 0.032, speed = 10 }"), "t").unwrap_err().contains("track camera"));
        assert!(parse(&scene(track, "{ frames = 6, dt = 0.032, turn_deg_s = 5 }"), "t").unwrap_err().contains("orbit camera"));
        assert!(parse(&scene(track, "{ frames = 1, dt = 0.032 }"), "t").is_err());
        assert!(parse(&scene(track, "{ frames = 6, dt = 0 }"), "t").is_err());
        assert!(parse(&scene(track, "{ frames = 6, dt = 0.03, blur = 1 }"), "t").is_err());
        assert_eq!(Sequence::frame_name(3), "frame_03");
    }

    #[test]
    fn a_sequence_can_roll_the_car() {
        let scene = |sequence: &str| format!("[[scene]]
name = \"q\"
about = \"x\"
at = {{ s = 10 }}
camera = {{ kind = \"orbit\", bearing_deg = 160, distance = 6, height = 1 }}
sequence = {sequence}
");
        let s = &parse(&scene("{ frames = 6, dt = 0.032, roll = { speed = 25 } }"), "t").unwrap()[0];
        assert_eq!(s.sequence.and_then(|q| q.roll), Some(Roll { speed: 25.0, steer_deg: 0.0, run_up: 2.0 }));
        assert!(parse(&scene("{ frames = 6, dt = 0.032, roll = { speed = 25, steer_deg = -12, run_up = 0.5 } }"), "t").is_ok());
        for bad in ["{ speed = 0 }", "{ speed = 90 }", "{ speed = 20, steer_deg = 200 }", "{ speed = 20, run_up = -1 }", "{ speed = 20, throttle = 1 }"] {
            assert!(parse(&scene(&format!("{{ frames = 6, dt = 0.032, roll = {bad} }}")), "t").is_err(), "{bad}");
        }
        assert!(list_text(std::slice::from_ref(s)).contains("the car rolling at 25 m/s"));
    }

    #[test]
    fn a_fixture_takes_defaults_and_rejects_nonsense() {
        let one = r#"
            [[scene]]
            name = "a"
            about = "x"
            at = { s = 10 }
            camera = { kind = "cockpit" }
        "#;
        let s = &parse(one, "t").unwrap()[0];
        assert_eq!((s.size, s.settle, s.clock.time.as_str(), s.settings.quality.as_str()), ([1600, 900], 1.0, "14:00", "high"));
        assert!(parse(&one.replace("cockpit", "drone"), "t").is_err());
        assert!(parse(&one.replace("name = \"a\"", "name = \"a b\""), "t").is_err());
        assert!(parse(&format!("{one}\n{one}"), "t").unwrap_err().contains("two fixtures"));
        assert!(parse(&one.replace("about = \"x\"", "about = \"x\"\nsize = [10, 10]"), "t").is_err());
        assert!(parse(&one.replace("about = \"x\"", "about = \"x\"\nsettings = { quality = \"ultra\" }"), "t").is_err());
        assert!(parse(&one.replace("about = \"x\"", "about = \"x\"\nwobble = 1"), "t").is_err());
        assert_eq!(s.diagnostics().unwrap(), apex_render::Diagnostic::ALL.to_vec());
        let with = |b: &str| parse(&one.replace("about = \"x\"", &format!("about = \"x\"\nbuffers = {b}")), "t");
        assert_eq!(with("[\"beauty\", \"depth\"]").unwrap()[0].diagnostics().unwrap().len(), 2);
        assert!(with("[\"beauty\", \"motion\"]").unwrap_err().contains("not available"));
        assert!(with("[\"depth\"]").unwrap_err().contains("start with"));
        assert!(with("[\"beauty\", \"depth\", \"depth\"]").unwrap_err().contains("twice"));
    }

    #[test]
    fn the_command_line_picks_fixtures() {
        let args = |a: &[&str]| a.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        let file = data_file().display().to_string();
        let Action::Run(b) = parse_args(&args(&["all", "--file", &file, "--out", "x", "--twice"])).unwrap() else { panic!() };
        assert!(b.twice && b.out == Path::new("x") && b.scenes.len() >= 5 && b.model.is_none());
        let Action::Run(m) = parse_args(&args(&["all", "--file", &file, "--model", "raw/models/f4.glb"])).unwrap() else { panic!() };
        assert_eq!(m.model.as_deref(), Some("raw/models/f4.glb"));
        let first = b.scenes[0].name.clone();
        let Action::Run(one) = parse_args(&args(&[&first, "--file", &file])).unwrap() else { panic!() };
        assert_eq!(one.scenes.len(), 1);
        assert!(parse_args(&args(&["nope", "--file", &file])).is_err());
        assert!(matches!(parse_args(&args(&["list"])).unwrap(), Action::List(_)));
        assert!(parse_args(&args(&[])).is_err());
    }
}
