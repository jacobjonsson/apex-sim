//! The settings screen's values, read from and written to
//! config/controls.toml (the file `drive calibrate` writes; its schema is
//! `ControlsConfig` in app/config.rs).
//!
//! Writing edits the file's text in place: only the lines of the values
//! that changed are rewritten (a trailing comment kept), a missing key is
//! added to its table and a missing table appended, so the rest of the
//! file (comments, order, keys this screen does not know) is untouched.
//! Every edit is read back before it is kept.

use super::calibrate::{Axis, Pedal};
use super::input::MenuButtons;
use crate::quality::Quality;
use toml::{Table, Value};

/// What the settings screen changes.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Settings {
    /// `[display] quality`.
    pub quality: Quality,
    /// `[display] hud`.
    pub hud: bool,
    /// `[display] auto_exposure`.
    pub auto_exposure: bool,
    /// `[display.triple_screen] enabled`.
    pub triple_screen: bool,
    /// `ffb_gain`: car steering torque to rim torque.
    pub ffb_gain: f64,
    /// `ffb_max_output`: share of the base's peak torque a full command
    /// reaches.
    pub ffb_max_output: f64,
    /// `wheel_rotation_deg`: lock to lock, as set in the wheelbase's own
    /// software.
    pub wheel_rotation_deg: f64,
    /// `brake_long_pedal`: the brake pedal's reading taken as travel
    /// (APE-238).
    pub brake_long_pedal: bool,
    /// `brake_pedal_reserve`: how far past a sound full pedal its stop
    /// goes, with `brake_long_pedal`.
    pub brake_pedal_reserve: f64,
    /// `abs`, `traction_control`, `stability_control`: the driver aids of
    /// a car that has them (APE-264).
    pub abs: bool,
    pub traction_control: bool,
    pub stability_control: bool,
    /// `[audio] volume`, 0..1.
    pub volume: f64,
}

impl Default for Settings {
    /// What `drive` uses when the config leaves them out (the wheel's own
    /// values have no default: `drive calibrate` writes them).
    fn default() -> Self {
        Self {
            quality: Quality::default(),
            hud: true,
            auto_exposure: true,
            triple_screen: false,
            ffb_gain: 0.5,
            ffb_max_output: 0.8,
            wheel_rotation_deg: 900.0,
            brake_long_pedal: false,
            brake_pedal_reserve: apex_vehicle::brakes::DEFAULT_PEDAL_RESERVE,
            abs: true,
            traction_control: true,
            stability_control: true,
            volume: DEFAULT_VOLUME,
        }
    }
}

/// Master volume without `[audio] volume` or `--volume`.
pub const DEFAULT_VOLUME: f64 = 0.7;

/// The rows of the settings screen that change something, in order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Field {
    Quality,
    Hud,
    AutoExposure,
    TripleScreen,
    FfbGain,
    FfbMaxOutput,
    WheelRotation,
    LongPedal,
    PedalReserve,
    Abs,
    TractionControl,
    StabilityControl,
    Volume,
}

impl Field {
    pub const ALL: [Field; 13] = [
        Field::Quality,
        Field::Hud,
        Field::AutoExposure,
        Field::TripleScreen,
        Field::FfbGain,
        Field::FfbMaxOutput,
        Field::WheelRotation,
        Field::LongPedal,
        Field::PedalReserve,
        Field::Abs,
        Field::TractionControl,
        Field::StabilityControl,
        Field::Volume,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Field::Quality => "Quality preset",
            Field::Hud => "HUD",
            Field::AutoExposure => "Auto exposure",
            Field::TripleScreen => "Triple screens",
            Field::FfbGain => "Force feedback gain",
            Field::FfbMaxOutput => "Maximum force",
            Field::WheelRotation => "Wheel rotation",
            Field::LongPedal => "Long brake pedal",
            Field::PedalReserve => "Pedal travel past full",
            Field::Abs => "ABS",
            Field::TractionControl => "Traction control",
            Field::StabilityControl => "Stability control",
            Field::Volume => "Volume",
        }
    }

    /// The section it is listed under.
    pub fn section(self) -> &'static str {
        match self {
            Field::Quality | Field::Hud | Field::AutoExposure | Field::TripleScreen => "GRAPHICS",
            Field::FfbGain | Field::FfbMaxOutput | Field::WheelRotation => "FORCE FEEDBACK",
            Field::LongPedal | Field::PedalReserve => "BRAKE PEDAL",
            Field::Abs | Field::TractionControl | Field::StabilityControl => "DRIVER AIDS",
            Field::Volume => "AUDIO",
        }
    }

    /// What it does, for the help panel.
    pub fn help(self) -> &'static str {
        match self {
            Field::Quality => {
                "The renderer's costlier settings together: MSAA, shadow map size, ambient occlusion, texture filtering and how far out the scenery and the other cars keep their detail. High is the full look; medium and low are for a GPU that cannot hold the rig's refresh rate with it. Choosing a preset here clears the config's own MSAA, shadow and AO overrides."
            }
            Field::Hud => "Speed, gear, revs, inputs, force-feedback level and lap times over the view.",
            Field::AutoExposure => "The exposure follows the light (a low sun, cloud shadows, the trees) over a few seconds, like an eye. Off: the fixed midday exposure.",
            Field::TripleScreen => {
                "One view across three monitors, each drawn from where your eye is, the bezels skipped. The geometry comes from [display.triple_screen] in config/controls.toml. Turn the graphics driver's own bezel correction off."
            }
            Field::FfbGain => {
                "The car's steering torque to the rim: the force command is torque x gain / the base's peak torque. Raise it for a heavier wheel; the HUD's FFB bar turns red when the command clips."
            }
            Field::FfbMaxOutput => {
                "The share of the base's peak torque a full command reaches, and the cap on the total with the soft lock. Raising it makes the wheel stronger but does not move the clip point."
            }
            Field::WheelRotation => {
                "Lock to lock. Set it to the rotation in the wheelbase's own software (SimPro Manager): the steering and the soft lock are worked out from it."
            }
            Field::LongPedal => {
                "When the brake fluid boils, the pedal goes long. A load-cell pedal reads your push, so by default the brakes keep their pressure until the pedal would be on the floor. As travel: the pedal's reading is taken as how far it went, so the vapour takes up the top of it and the brakes bite later and less. Off for a pedal that reads travel already."
            }
            Field::PedalReserve => {
                "With the long pedal as travel: how far past a sound circuit's full pedal your pedal's stop goes. At 25 % a sound circuit is at full pressure at 80 % of the pedal, and the rest is what is left to push through a little vapour."
            }
            Field::Abs => {
                "Anti-lock brakes, on a car that has them (the road cars). At full pedal the hydraulic unit lets the pressure off a wheel about to lock and builds it back, several times a second: you can stand on the brake and still steer. Off: full pedal locks the wheels, as in a car without."
            }
            Field::TractionControl => {
                "On a car that has it: when a driven wheel spins, the engine's torque is cut (and below 40 km/h a wheel spinning past its partner is braked). Full throttle from rest then gets away without wheelspin. Off: the throttle is yours alone."
            }
            Field::StabilityControl => {
                "ESC, on a car that has it: when the car yaws more than the steering asks (a slide) the outside front wheel is braked, less (ploughing on) the inside rear; braking on a road with one side slippery it takes pressure off the side that would turn the car. Off: no help in a slide."
            }
            Field::Volume => "The car's sound: engine, gearbox, tyres, kerbs and wind.",
        }
    }

    /// Bool fields toggle; the others step.
    pub fn is_toggle(self) -> bool {
        matches!(self, Field::Hud | Field::AutoExposure | Field::TripleScreen | Field::LongPedal | Field::Abs | Field::TractionControl | Field::StabilityControl)
    }
}

/// `v` stepped by `steps` of `step`, kept in `lo..=hi` and on the step
/// grid (no 0.30000000000000004).
fn stepped(v: f64, steps: i32, step: f64, lo: f64, hi: f64) -> f64 {
    let n = (v / step).round() + f64::from(steps);
    // Rounded to a millionth: 12 x 0.05 is 0.6, not 0.6000000000000001.
    ((n * step * 1e6).round() / 1e6).clamp(lo, hi)
}

impl Settings {
    /// Step `field` by `dir` (+1 right, -1 left); toggles flip either way.
    pub fn change(&mut self, field: Field, dir: i32) {
        match field {
            Field::Quality => {
                let i = Quality::ALL.iter().position(|q| *q == self.quality).unwrap_or(2) as i32;
                self.quality = Quality::ALL[(i + dir).clamp(0, 2) as usize];
            }
            Field::Hud => self.hud = !self.hud,
            Field::AutoExposure => self.auto_exposure = !self.auto_exposure,
            Field::TripleScreen => self.triple_screen = !self.triple_screen,
            Field::FfbGain => self.ffb_gain = stepped(self.ffb_gain, dir, 0.05, 0.05, 3.0),
            Field::FfbMaxOutput => self.ffb_max_output = stepped(self.ffb_max_output, dir, 0.05, 0.1, 1.0),
            Field::WheelRotation => self.wheel_rotation_deg = stepped(self.wheel_rotation_deg, dir, 30.0, 180.0, 2520.0),
            Field::LongPedal => self.brake_long_pedal = !self.brake_long_pedal,
            Field::PedalReserve => self.brake_pedal_reserve = stepped(self.brake_pedal_reserve, dir, 0.05, 0.0, 1.0),
            Field::Abs => self.abs = !self.abs,
            Field::TractionControl => self.traction_control = !self.traction_control,
            Field::StabilityControl => self.stability_control = !self.stability_control,
            Field::Volume => self.volume = stepped(self.volume, dir, 0.05, 0.0, 1.0),
        }
    }

    /// `field`'s value as the screen shows it.
    pub fn value_text(&self, field: Field) -> String {
        let on = |b: bool| if b { "On" } else { "Off" }.to_string();
        match field {
            Field::Quality => match self.quality {
                Quality::Low => "Low",
                Quality::Medium => "Medium",
                Quality::High => "High",
            }
            .into(),
            Field::Hud => on(self.hud),
            Field::AutoExposure => on(self.auto_exposure),
            Field::TripleScreen => on(self.triple_screen),
            Field::FfbGain => format!("{:.2}", self.ffb_gain),
            Field::FfbMaxOutput => format!("{:.0} %", self.ffb_max_output * 100.0),
            Field::WheelRotation => format!("{:.0}\u{b0}", self.wheel_rotation_deg),
            Field::LongPedal => if self.brake_long_pedal { "As travel" } else { "Off" }.into(),
            Field::PedalReserve => format!("{:.0} %", self.brake_pedal_reserve * 100.0),
            Field::Abs => on(self.abs),
            Field::TractionControl => on(self.traction_control),
            Field::StabilityControl => on(self.stability_control),
            Field::Volume => format!("{:.0} %", self.volume * 100.0),
        }
    }

    /// The settings in a config's text; what it leaves out at its default.
    pub fn from_toml(text: &str) -> Result<Self, String> {
        let t: Table = toml::from_str(text).map_err(|e| e.to_string())?;
        let d = Self::default();
        let quality = match get(&t, "display", "quality").and_then(Value::as_str) {
            Some(q) => Quality::parse(q)?,
            None => d.quality,
        };
        let flag = |table, key, default| get(&t, table, key).and_then(Value::as_bool).unwrap_or(default);
        let number = |table, key, default| get(&t, table, key).and_then(as_f64).unwrap_or(default);
        Ok(Self {
            quality,
            hud: flag("display", "hud", d.hud),
            auto_exposure: flag("display", "auto_exposure", d.auto_exposure),
            triple_screen: flag("display.triple_screen", "enabled", d.triple_screen),
            ffb_gain: number("", "ffb_gain", d.ffb_gain),
            ffb_max_output: number("", "ffb_max_output", d.ffb_max_output),
            wheel_rotation_deg: number("", "wheel_rotation_deg", d.wheel_rotation_deg),
            brake_long_pedal: flag("", "brake_long_pedal", d.brake_long_pedal),
            brake_pedal_reserve: number("", "brake_pedal_reserve", d.brake_pedal_reserve),
            abs: flag("", "abs", d.abs),
            traction_control: flag("", "traction_control", d.traction_control),
            stability_control: flag("", "stability_control", d.stability_control),
            volume: number("audio", "volume", d.volume),
        })
    }

    /// The config `text` with the values that differ from `before` set to
    /// this one's. A new quality preset also drops `[display]`'s own MSAA,
    /// shadow and AO overrides (as `--quality` does), so the preset is what
    /// is drawn. Checked by reading the result back.
    pub fn write_into(&self, before: &Settings, text: &str) -> Result<String, String> {
        let mut out = text.to_string();
        let mut set = |table: &str, key: &str, value: String| out = set_value(&out, table, key, &value);
        if self.quality != before.quality {
            set("display", "quality", format!("\"{}\"", self.quality.name()));
        }
        if self.hud != before.hud {
            set("display", "hud", self.hud.to_string());
        }
        if self.auto_exposure != before.auto_exposure {
            set("display", "auto_exposure", self.auto_exposure.to_string());
        }
        if self.triple_screen != before.triple_screen {
            set("display.triple_screen", "enabled", self.triple_screen.to_string());
        }
        if self.ffb_gain != before.ffb_gain {
            set("", "ffb_gain", float(self.ffb_gain));
        }
        if self.ffb_max_output != before.ffb_max_output {
            set("", "ffb_max_output", float(self.ffb_max_output));
        }
        if self.wheel_rotation_deg != before.wheel_rotation_deg {
            set("", "wheel_rotation_deg", float(self.wheel_rotation_deg));
        }
        if self.brake_long_pedal != before.brake_long_pedal {
            set("", "brake_long_pedal", self.brake_long_pedal.to_string());
        }
        if self.brake_pedal_reserve != before.brake_pedal_reserve {
            set("", "brake_pedal_reserve", float(self.brake_pedal_reserve));
        }
        for (now, was, key) in [
            (self.abs, before.abs, "abs"),
            (self.traction_control, before.traction_control, "traction_control"),
            (self.stability_control, before.stability_control, "stability_control"),
        ] {
            if now != was {
                set("", key, now.to_string());
            }
        }
        if self.volume != before.volume {
            set("audio", "volume", float(self.volume));
        }
        if self.quality != before.quality {
            for key in ["msaa_samples", "shadows", "ambient_occlusion"] {
                out = remove_key(&out, "display", key);
            }
        }
        let back = Settings::from_toml(&out).map_err(|e| format!("the edited config does not read back: {e}"))?;
        if back != *self {
            return Err(format!("the edited config reads back as {back:?}, not {self:?}"));
        }
        Ok(out)
    }
}

/// The controls the config names, for the settings and controls screens
/// (the calibrations on the controls screen set them, as `drive
/// calibrate*` does).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ControlsInfo {
    pub wheel: Option<String>,
    pub pedals: Option<String>,
    pub base_max_torque_nm: Option<f64>,
    pub clutch: bool,
    pub shifter: bool,
    /// Upshift, downshift, reset, starter.
    pub buttons: [Option<i64>; 4],
    /// The config as read (empty if it does not read).
    table: Table,
}

impl ControlsInfo {
    pub fn from_toml(text: &str) -> Self {
        let Ok(t) = toml::from_str::<Table>(text) else {
            return Self::default();
        };
        let string = |key| get(&t, "", key).and_then(Value::as_str).map(str::to_string);
        let button = |key| get(&t, "buttons", key).and_then(Value::as_integer);
        Self {
            wheel: string("wheel_device"),
            pedals: string("pedal_device"),
            base_max_torque_nm: get(&t, "", "base_max_torque_nm").and_then(as_f64),
            clutch: t.contains_key("clutch"),
            shifter: t.contains_key("shifter"),
            buttons: [button("upshift"), button("downshift"), button("reset"), button("starter")],
            table: t,
        }
    }

    /// The button `key` in `table` maps (0-based), if any.
    pub fn button(&self, table: &str, key: &str) -> Option<u32> {
        get(&self.table, table, key).and_then(Value::as_integer).and_then(|b| u32::try_from(b).ok())
    }

    /// A pedal's axis and travel, if the config has it.
    pub fn pedal(&self, pedal: Pedal) -> Option<Axis> {
        let number = |key| get(&self.table, pedal.table(), key).and_then(as_f64);
        let axis = get(&self.table, pedal.table(), "axis").and_then(Value::as_integer).and_then(|a| usize::try_from(a).ok())?;
        Some(Axis { axis, released: number("released")?, pressed: number("pressed")? })
    }

    /// The wheel buttons for the menus (`[menu_buttons]`), the shift
    /// paddles stepping values where left and right are not set.
    pub fn menu_buttons(&self) -> MenuButtons {
        let set = self.table.get("menu_buttons").cloned().and_then(|v| v.try_into::<MenuButtons>().ok()).unwrap_or_default();
        set.or_paddles(self.button("buttons", "upshift"), self.button("buttons", "downshift"))
    }

    /// The H-pattern shifter's device and its gear slots, if there is one.
    pub fn shifter_slots(&self) -> Option<(String, usize, bool)> {
        let device = get(&self.table, "shifter", "device").and_then(Value::as_str)?;
        let gears = get(&self.table, "shifter", "gears").and_then(Value::as_array).map_or(0, Vec::len);
        Some((device.to_string(), gears, get(&self.table, "shifter", "reverse").is_some()))
    }
}

fn as_f64(v: &Value) -> Option<f64> {
    v.as_float().or_else(|| v.as_integer().map(|i| i as f64))
}

/// `key` in the table at dotted path `table` ("" = the root).
fn get<'a>(t: &'a Table, table: &str, key: &str) -> Option<&'a Value> {
    let mut at = t;
    for part in table.split('.').filter(|p| !p.is_empty()) {
        at = at.get(part)?.as_table()?;
    }
    at.get(key)
}

/// A float as TOML writes it: always with a decimal point, no float noise.
fn float(v: f64) -> String {
    let s = format!("{:.4}", v);
    let s = s.trim_end_matches('0');
    if s.ends_with('.') { format!("{s}0") } else { s.to_string() }
}

/// The table a line opens (`[a.b]` -> "a.b"), or None. Array tables
/// (`[[x]]`) count as a table no key of ours lives in.
fn header(line: &str) -> Option<String> {
    let t = line.trim();
    if t.starts_with("[[") {
        return Some(format!("[[{}", t.trim_start_matches('[')));
    }
    let inner = t.strip_prefix('[')?;
    let end = inner.find(']')?;
    Some(inner[..end].split('.').map(|p| p.trim().trim_matches('"')).collect::<Vec<_>>().join("."))
}

/// Where a line's `#` comment starts (outside strings), if it has one.
fn comment_at(line: &str) -> Option<usize> {
    let mut quote: Option<char> = None;
    let mut escaped = false;
    for (i, c) in line.char_indices() {
        match quote {
            Some(q) => {
                if escaped {
                    escaped = false;
                } else if c == '\\' && q == '"' {
                    escaped = true;
                } else if c == q {
                    quote = None;
                }
            }
            None if c == '"' || c == '\'' => quote = Some(c),
            None if c == '#' => return Some(i),
            None => {}
        }
    }
    None
}

/// The key a `key = value` line sets (bare or quoted), or None.
fn line_key(line: &str) -> Option<String> {
    let t = line.trim_start();
    if t.starts_with('#') || t.starts_with('[') {
        return None;
    }
    let eq = t.find('=')?;
    let key = t[..eq].trim().trim_matches('"');
    (!key.is_empty()).then(|| key.to_string())
}

/// Brackets opened minus closed outside strings and comments: a value
/// that runs over several lines (a long array) until it is back to 0.
fn bracket_depth(line: &str) -> i32 {
    let code = &line[..comment_at(line).unwrap_or(line.len())];
    let mut quote: Option<char> = None;
    let mut depth = 0;
    for c in code.chars() {
        match quote {
            Some(q) if c == q => quote = None,
            Some(_) => {}
            None if c == '"' || c == '\'' => quote = Some(c),
            None if c == '[' || c == '{' => depth += 1,
            None if c == ']' || c == '}' => depth -= 1,
            None => {}
        }
    }
    depth
}

/// One parsed line: which table it is in, and the key it sets.
struct Line<'a> {
    text: &'a str,
    table: String,
    key: Option<String>,
}

fn lines(text: &str) -> Vec<Line<'_>> {
    let mut table = String::new();
    let mut depth = 0;
    let mut out = Vec::new();
    for raw in text.split('\n') {
        let line = raw.strip_suffix('\r').unwrap_or(raw);
        let mut key = None;
        if depth == 0 {
            if let Some(h) = header(line) {
                table = h;
            } else {
                key = line_key(line);
            }
        }
        // A value spilling onto the next lines (only after `key =`).
        depth = (depth + if depth > 0 || key.is_some() { bracket_depth(line) } else { 0 }).max(0);
        out.push(Line { text: line, table: table.clone(), key });
    }
    out
}

fn join(lines: &[String], text: &str) -> String {
    lines.join(if text.contains("\r\n") { "\r\n" } else { "\n" })
}

/// `text` with `key` in `table` ("" = the root, "a.b" for `[a.b]`) set to
/// the TOML `value`: its line rewritten (keeping the indent and any
/// trailing comment), or added after the table's last key, or the table
/// appended. Everything else stays as it was.
pub fn set_value(text: &str, table: &str, key: &str, value: &str) -> String {
    let parsed = lines(text);
    let mut out: Vec<String> = parsed.iter().map(|l| l.text.to_string()).collect();
    if let Some(i) = parsed.iter().position(|l| l.table == table && l.key.as_deref() == Some(key)) {
        // A key line always has its `=`; the indent and key stay as they
        // were, written `key = value`.
        let line = parsed[i].text;
        let eq = line.find('=').unwrap_or(line.len());
        let comment = comment_at(line).filter(|&c| c > eq).map(|c| {
            let gap = line[..c].len() - line[..c].trim_end().len();
            format!("{}{}", " ".repeat(gap.max(1)), &line[c..])
        });
        out[i] = format!("{} = {value}{}", line[..eq].trim_end(), comment.unwrap_or_default());
        return join(&out, text);
    }
    let new_line = format!("{key} = {value}");
    // The table's last key line (multi-line values end where the next
    // line starts a key, a header or a blank).
    let content = |l: &Line| header(l.text).is_none() && !l.text.trim().is_empty() && !l.text.trim_start().starts_with('#');
    let last_in_table = parsed.iter().rposition(|l| l.table == table && content(l));
    let header_line = parsed.iter().position(|l| header(l.text).as_deref() == Some(table));
    match (last_in_table, header_line) {
        (Some(last), _) => out.insert(last + 1, new_line),
        (None, Some(h)) => out.insert(h + 1, new_line),
        (None, None) if table.is_empty() => {
            // No root keys yet: before the first table (after the file's
            // leading comments).
            let first = parsed.iter().position(|l| header(l.text).is_some()).unwrap_or(out.len());
            out.insert(first, new_line);
            if first < parsed.len() {
                out.insert(first + 1, String::new());
            }
        }
        (None, None) => {
            while out.last().is_some_and(|l| l.trim().is_empty()) {
                out.pop();
            }
            if !out.is_empty() {
                out.push(String::new());
            }
            out.push(format!("[{table}]"));
            out.push(new_line);
            out.push(String::new());
        }
    }
    join(&out, text)
}

/// `text` without the line that sets `key` in `table` (if any), and the
/// lines its value runs on to.
pub fn remove_key(text: &str, table: &str, key: &str) -> String {
    let parsed = lines(text);
    let Some(i) = parsed.iter().position(|l| l.table == table && l.key.as_deref() == Some(key)) else {
        return text.to_string();
    };
    let mut depth = bracket_depth(parsed[i].text);
    let mut end = i + 1;
    while depth > 0 && end < parsed.len() {
        depth += bracket_depth(parsed[end].text);
        end += 1;
    }
    let out: Vec<String> = parsed.iter().enumerate().filter(|(j, _)| *j < i || *j >= end).map(|(_, l)| l.text.to_string()).collect();
    join(&out, text)
}

/// `text` without the table `table` (its header and keys, and a blank line
/// after them); comments after its last key stay, as they may be the next
/// table's. Unchanged if it has no such table.
pub fn remove_table(text: &str, table: &str) -> String {
    let parsed = lines(text);
    let Some(h) = parsed.iter().position(|l| header(l.text).as_deref() == Some(table)) else {
        return text.to_string();
    };
    let content = |l: &Line| !l.text.trim().is_empty() && !l.text.trim_start().starts_with('#');
    let last = parsed.iter().rposition(|l| l.table == table && content(l)).unwrap_or(h).max(h);
    // The blank after it, unless that is the file's final newline.
    let end = if last + 2 < parsed.len() && parsed[last + 1].text.trim().is_empty() { last + 2 } else { last + 1 };
    // The last table: the blank before it goes instead.
    let at_end = parsed[end..].iter().all(|l| l.text.trim().is_empty());
    let h = if at_end && h > 0 && parsed[h - 1].text.trim().is_empty() { h - 1 } else { h };
    let out: Vec<String> = parsed.iter().enumerate().filter(|(j, _)| *j < h || *j >= end).map(|(_, l)| l.text.to_string()).collect();
    join(&out, text)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A config as `drive calibrate` writes it, then edited by hand.
    const CONFIG: &str = "# Written by `drive calibrate`.\n\
# Edit wheel_rotation_deg to match SimPro Manager.\n\
\n\
wheel_device = \"SIMAGIC\"\n\
pedal_device = \"PurrPRO FORMULA PEDALS\"\n\
wheel_rotation_deg = 900.0\n\
base_max_torque_nm = 12.0\n\
ffb_gain = 0.5 # felt right on 2026-11-02\n\
ffb_max_output = 0.8\n\
vertical_fov_deg = 50.0\n\
\n\
[throttle]\n\
axis = 2\n\
released = -1.0\n\
pressed = 1.0\n\
\n\
[buttons]\n\
upshift = 12\n\
downshift = 13\n\
reset = 19\n\
\n\
[display]\n\
msaa_samples = 4\n\
hud = true\n\
\n\
[display.triple_screen]\n\
enabled = false\n\
screen_width_mm = 598.0\n";

    #[test]
    fn settings_read_from_a_config_and_default_what_it_leaves_out() {
        let s = Settings::from_toml(CONFIG).unwrap();
        assert_eq!(s, Settings { ffb_gain: 0.5, ffb_max_output: 0.8, wheel_rotation_deg: 900.0, ..Settings::default() });
        let s = Settings::from_toml("ffb_gain = 1\n[display]\nquality = \"low\"\nhud = false\n[audio]\nvolume = 0.25\n").unwrap();
        assert_eq!((s.ffb_gain, s.quality, s.hud, s.volume), (1.0, Quality::Low, false, 0.25));
        assert!(Settings::from_toml("[display]\nquality = \"ultra\"\n").is_err());
        let info = ControlsInfo::from_toml(CONFIG);
        assert_eq!(info.wheel.as_deref(), Some("SIMAGIC"));
        assert_eq!(info.buttons, [Some(12), Some(13), Some(19), None]);
        assert!(!info.clutch && !info.shifter);
    }

    #[test]
    fn unchanged_settings_leave_the_file_byte_for_byte() {
        let s = Settings::from_toml(CONFIG).unwrap();
        assert_eq!(s.write_into(&s, CONFIG).unwrap(), CONFIG);
    }

    #[test]
    fn changes_round_trip_and_keep_comments_and_other_keys() {
        let before = Settings::from_toml(CONFIG).unwrap();
        let mut s = before;
        s.change(Field::FfbGain, 3);
        s.change(Field::Hud, 1);
        s.change(Field::TripleScreen, 1);
        s.change(Field::Quality, -1);
        s.change(Field::Volume, -2);
        s.change(Field::WheelRotation, 4);
        let text = s.write_into(&before, CONFIG).unwrap();
        assert_eq!(Settings::from_toml(&text).unwrap(), s);
        // Edited in place, the comment kept.
        assert!(text.contains("ffb_gain = 0.65 # felt right on 2026-11-02\n"), "{text}");
        assert!(text.contains("wheel_rotation_deg = 1020.0\n"));
        assert!(text.contains("[display]\nhud = false\n"), "{text}");
        assert!(text.contains("[display.triple_screen]\nenabled = true\nscreen_width_mm = 598.0\n"));
        // A preset replaces the config's own MSAA.
        assert!(text.contains("quality = \"medium\"") && !text.contains("msaa_samples"));
        // New table at the end.
        assert!(text.ends_with("[audio]\nvolume = 0.6\n"), "{text}");
        // Everything else as it was: the header comments, the buttons...
        for line in CONFIG.lines().filter(|l| !["ffb_gain", "wheel_rotation_deg", "hud", "enabled", "msaa_samples"].iter().any(|k| l.starts_with(k))) {
            assert!(text.lines().any(|t| t == line), "lost {line:?}");
        }
        // ...and a second edit is still in place, not appended.
        let mut again = s;
        again.change(Field::Volume, 1);
        let text2 = again.write_into(&s, &text).unwrap();
        assert_eq!(text2.matches("volume").count(), 1);
        assert_eq!(Settings::from_toml(&text2).unwrap().volume, 0.65);
    }

    #[test]
    fn edits_cope_with_crlf_missing_tables_and_odd_spacing() {
        let crlf = CONFIG.replace('\n', "\r\n");
        let before = Settings::from_toml(&crlf).unwrap();
        let mut s = before;
        s.change(Field::AutoExposure, 1);
        let text = s.write_into(&before, &crlf).unwrap();
        assert!(text.contains("[display]\r\nmsaa_samples = 4\r\nhud = true\r\nauto_exposure = false\r\n"), "{text:?}");
        assert!(!text.replace("\r\n", "").contains('\n'));
        // An empty file gets its root keys and tables.
        let t = set_value("", "", "ffb_gain", "0.7");
        let t = set_value(&t, "display.triple_screen", "enabled", "true");
        let back: Table = toml::from_str(&t).unwrap();
        assert_eq!(back["ffb_gain"].as_float(), Some(0.7));
        assert_eq!(back["display"]["triple_screen"]["enabled"].as_bool(), Some(true));
        // Root keys go before the first table.
        let t = set_value("# c\n[display]\nhud = true\n", "", "ffb_gain", "0.7");
        assert_eq!(t, "# c\nffb_gain = 0.7\n\n[display]\nhud = true\n");
        // `key=value` and a `#` inside a string.
        let t = set_value("name=\"a # b\"\nffb_gain=0.5\n", "", "ffb_gain", "0.6");
        assert_eq!(t, "name=\"a # b\"\nffb_gain = 0.6\n");
        let t = set_value("name = \"a # b\" # note\n", "", "name", "\"c\"");
        assert_eq!(t, "name = \"c\" # note\n");
        // A key of the same name in another table is left alone, and a
        // multi-line array does not hide the table's keys.
        let t = set_value("[a]\nhud = 1\n[display]\nlist = [\n  1,\n  2,\n]\nhud = true\n", "display", "hud", "false");
        assert_eq!(t, "[a]\nhud = 1\n[display]\nlist = [\n  1,\n  2,\n]\nhud = false\n");
        assert_eq!(remove_key("[display]\nmsaa_samples = 4\nhud = true\n", "display", "msaa_samples"), "[display]\nhud = true\n");
    }

    #[test]
    fn tables_are_removed_whole_and_nothing_else() {
        let t = "a = 1\n\n[clutch]\naxis = 3\nreleased = 1.0\n\n# The buttons.\n[buttons]\nreset = 2\n\n[clutch.extra]\nx = 1\n";
        assert_eq!(remove_table(t, "clutch"), "a = 1\n\n# The buttons.\n[buttons]\nreset = 2\n\n[clutch.extra]\nx = 1\n");
        // The last table, and its blank before.
        assert_eq!(remove_table("a = 1\n\n[shifter]\ngears = [\n  1,\n  2,\n]\n", "shifter"), "a = 1\n");
        assert_eq!(remove_table("[shifter]\ngears = [1]\n", "shifter"), "");
        assert_eq!(remove_table(t, "nothing"), t);
        // A key whose value runs over lines goes whole.
        assert_eq!(remove_key("[shifter]\ngears = [\n  1,\n  2,\n]\nreverse = 6\n", "shifter", "gears"), "[shifter]\nreverse = 6\n");
        let crlf = t.replace('\n', "\r\n");
        assert_eq!(remove_table(&crlf, "buttons"), "a = 1\r\n\r\n[clutch]\r\naxis = 3\r\nreleased = 1.0\r\n\r\n# The buttons.\r\n[clutch.extra]\r\nx = 1\r\n");
        let info = ControlsInfo::from_toml(CONFIG);
        assert_eq!(info.button("buttons", "reset"), Some(19));
        assert_eq!(info.pedal(Pedal::Throttle), Some(Axis { axis: 2, released: -1.0, pressed: 1.0 }));
        assert_eq!(info.pedal(Pedal::Clutch), None);
        let mb = info.menu_buttons();
        assert_eq!((mb.left, mb.right, mb.select), (Some(13), Some(12), None), "the paddles step values");
        let info = ControlsInfo::from_toml("[menu_buttons]\nleft = 4\nselect = 1\n[shifter]\ndevice = \"H\"\ngears = [1, 2, 3, 4]\n");
        assert_eq!((info.menu_buttons().left, info.menu_buttons().select), (Some(4), Some(1)));
        assert_eq!(info.shifter_slots(), Some(("H".to_string(), 4, false)));
    }

    #[test]
    fn values_step_on_their_grid_and_stay_in_range() {
        let mut s = Settings::default();
        for _ in 0..3 {
            s.change(Field::FfbGain, 1);
        }
        assert_eq!(s.ffb_gain, 0.65);
        for _ in 0..100 {
            s.change(Field::FfbGain, -1);
            s.change(Field::Volume, 1);
            s.change(Field::Quality, 1);
        }
        assert_eq!((s.ffb_gain, s.volume, s.quality), (0.05, 1.0, Quality::High));
        s.change(Field::Quality, -1);
        assert_eq!(s.value_text(Field::Quality), "Medium");
        assert_eq!(s.value_text(Field::Volume), "100 %");
        assert_eq!(s.value_text(Field::WheelRotation), "900\u{b0}");
        assert_eq!(float(0.65), "0.65");
        assert_eq!(float(900.0), "900.0");
    }
}
