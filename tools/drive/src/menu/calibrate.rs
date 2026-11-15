//! Calibrating the controls from the front end (APE-200): which device is
//! the wheel, the pedals' axes and their travel, the wheel's buttons, an
//! H-pattern shifter's slots and the menus' buttons. Each is a few steps
//! that ask for a move and watch every connected device for it, then a
//! review of what was found before it is saved.
//!
//! It sees only numbers: `DeviceSample`s (a poll of each device: its
//! product name, axes, buttons and hat), the time, and the menu's inputs.
//! So the tests drive it with made-up devices and `drive menu-preview
//! --shots` with scripted ones; the front end feeds it the real devices,
//! read shared (never force feedback). What it found goes into
//! config/controls.toml in place (`write_into`), as the settings do: the
//! rest of the file is left as it was.
//!
//! Buttons are taken on a press (released to pressed), so a button held
//! when a step starts (the one that chose it) does not count until it is
//! pressed again. While a step waits for a button the menu does not read
//! the wheel's buttons itself (`listens_to_buttons`): any of them may be
//! the one asked for.

use super::input::Input;
use super::settings::{ControlsInfo, remove_key, remove_table, set_value};
use toml::Value;

/// Axes a device reports (DirectInput's eight).
pub const AXIS_COUNT: usize = 8;
pub const AXIS_NAMES: [&str; AXIS_COUNT] = ["X", "Y", "Z", "Rx", "Ry", "Rz", "Slider 0", "Slider 1"];

/// One poll of an input device.
#[derive(Debug, Clone, PartialEq)]
pub struct DeviceSample {
    /// Its product name.
    pub name: String,
    /// -1..=1; an axis the device lacks reads 0.
    pub axes: [f64; AXIS_COUNT],
    /// Bit i set: button i (0-based) held.
    pub buttons: u128,
    /// The first hat (DirectInput: hundredths of a degree, None centred).
    pub pov: Option<u32>,
}

impl DeviceSample {
    pub fn new(name: &str) -> Self {
        Self { name: name.into(), axes: [0.0; AXIS_COUNT], buttons: 0, pov: None }
    }
}

/// The device a config names (part of its product name), as driving finds
/// it: the first that matches.
pub fn find<'a>(devices: &'a [DeviceSample], name: &str) -> Option<&'a DeviceSample> {
    if name.is_empty() {
        return None;
    }
    devices.iter().find(|d| d.name.contains(name))
}

/// What can be calibrated: the Controls screen's rows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Wheel,
    Pedals,
    Buttons,
    Shifter,
    MenuButtons,
}

impl Kind {
    pub const ALL: [Kind; 5] = [Kind::Wheel, Kind::Pedals, Kind::Buttons, Kind::Shifter, Kind::MenuButtons];

    pub fn label(self) -> &'static str {
        match self {
            Kind::Wheel => "Wheel",
            Kind::Pedals => "Pedals",
            Kind::Buttons => "Wheel buttons",
            Kind::Shifter => "H-pattern shifter",
            Kind::MenuButtons => "Menu buttons",
        }
    }

    /// What it does, for the help panel.
    pub fn help(self) -> &'static str {
        match self {
            Kind::Wheel => {
                "Finds the wheelbase: turn the wheel, and the device whose steering turns is the one the steering is read from and force feedback goes to. Then check the angle shown against the rim; if they differ, set Wheel rotation in Settings to the rotation in the wheelbase's own software."
            }
            Kind::Pedals => {
                "Finds the pedals and how far each travels: feet off first, then each pedal pressed all the way. Press the brake as hard as you would at the limit: that is full braking. The clutch is optional; without one it is automatic."
            }
            Kind::Buttons => {
                "The shift paddles, and the buttons for reset (back on the track), the starter and pause, on the wheel. Press each when asked; Enter, or waiting, keeps the one set now."
            }
            Kind::Shifter => {
                "An H-pattern shifter's slots, on whichever device has them: put the lever in each gear when asked, then reverse. Skip 1st gear to go back to sequential shifting on the paddles."
            }
            Kind::MenuButtons => {
                "Wheel buttons for these menus. The D-pad works without them, and the shift paddles change values when left and right are not set. Enter, or waiting, keeps the one set now."
            }
        }
    }

    /// The buttons it asks for, in order (none: it calibrates axes or gear
    /// slots).
    pub fn slots(self) -> &'static [Slot] {
        match self {
            Kind::Buttons => &WHEEL_BUTTONS,
            Kind::MenuButtons => &MENU_BUTTONS,
            _ => &[],
        }
    }

    /// It reads the wheel's buttons, so needs the wheel found first.
    pub fn needs_wheel(self) -> bool {
        matches!(self, Kind::Buttons | Kind::MenuButtons)
    }
}

/// A button the config maps: where it goes, and how it is asked for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Slot {
    pub table: &'static str,
    pub key: &'static str,
    pub label: &'static str,
    /// "the UPSHIFT paddle": what to press.
    pub ask: &'static str,
}

const fn slot(table: &'static str, key: &'static str, label: &'static str, ask: &'static str) -> Slot {
    Slot { table, key, label, ask }
}

pub const WHEEL_BUTTONS: [Slot; 5] = [
    slot("buttons", "upshift", "Upshift", "the upshift paddle"),
    slot("buttons", "downshift", "Downshift", "the downshift paddle"),
    slot("buttons", "reset", "Reset", "the button for reset (back on the track)"),
    slot("buttons", "starter", "Starter", "the starter button (optional: S on the keyboard always works)"),
    slot("buttons", "pause", "Pause", "the pause button (optional: P on the keyboard always works)"),
];

pub const MENU_BUTTONS: [Slot; 8] = [
    slot("menu_buttons", "up", "Up", "the button for up"),
    slot("menu_buttons", "down", "Down", "the button for down"),
    slot("menu_buttons", "left", "Left", "the button for left (the downshift paddle without one)"),
    slot("menu_buttons", "right", "Right", "the button for right (the upshift paddle without one)"),
    slot("menu_buttons", "select", "Select", "the button for select"),
    slot("menu_buttons", "back", "Back", "the button for back"),
    slot("menu_buttons", "page_up", "Page up", "the button for page up in long lists (optional)"),
    slot("menu_buttons", "page_down", "Page down", "the button for page down in long lists (optional)"),
];

/// The pedals, in the order they are asked for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pedal {
    Throttle,
    Brake,
    Clutch,
}

impl Pedal {
    pub const ALL: [Pedal; 3] = [Pedal::Throttle, Pedal::Brake, Pedal::Clutch];

    pub fn label(self) -> &'static str {
        match self {
            Pedal::Throttle => "Throttle",
            Pedal::Brake => "Brake",
            Pedal::Clutch => "Clutch",
        }
    }

    /// Its table in the config.
    pub fn table(self) -> &'static str {
        match self {
            Pedal::Throttle => "throttle",
            Pedal::Brake => "brake",
            Pedal::Clutch => "clutch",
        }
    }
}

/// A pedal's axis and its travel, as `[throttle]` and the others hold it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Axis {
    pub axis: usize,
    pub released: f64,
    pub pressed: f64,
}

impl Axis {
    /// 0 released .. 1 pressed, as driving reads it.
    pub fn read(&self, axes: &[f64; AXIS_COUNT]) -> f64 {
        let span = self.pressed - self.released;
        match axes.get(self.axis) {
            Some(&v) if span.abs() >= 1e-6 => ((v - self.released) / span).clamp(0.0, 1.0),
            _ => 0.0,
        }
    }
}

/// Where a calibration is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    /// Feet off the pedals: their released values.
    Rest,
    /// Turn the wheel: the device whose steering moves.
    Steer,
    Pedal(Pedal),
    /// The kind's slot `k` (`Kind::slots`).
    Button(usize),
    /// The lever in gear n (1..), or reverse (0).
    Gear(u32),
    /// What was found, to save or drop.
    Review,
}

/// A pedal must move this far (of the axis's -1..=1) to be taken...
const PEDAL_TRAVEL: f64 = 0.3;
/// ...and the wheel this far (a quarter turn of 900 deg is 0.2).
const STEER_TRAVEL: f64 = 0.1;
/// A step waiting for a button skips after this long [s] (keeping what is
/// set), so it can be got through on the wheel alone.
pub const BUTTON_WAIT: f64 = 15.0;
/// Feet-off values: each poll moves them this share towards the reading.
const REST_SMOOTHING: f64 = 0.2;

/// What a calibration found.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Found {
    /// The wheel's product name.
    pub wheel: Option<String>,
    /// The pedals' product name, and each pedal's axis (by `Pedal::ALL`).
    pub pedal_device: Option<String>,
    pub pedals: [Option<Axis>; 3],
    /// For each of the kind's slots: the button pressed (None: kept).
    pub buttons: Vec<Option<u32>>,
    /// The shifter's product name, each forward gear's button (1st
    /// first), reverse's.
    pub shifter: Option<String>,
    pub gears: Vec<u32>,
    pub reverse: Option<u32>,
}

/// One device as a step watches it.
#[derive(Debug, Clone)]
struct Watch {
    name: String,
    /// Buttons at the last poll.
    prev: u128,
    /// Feet-off values (from `Step::Rest`).
    rest: [f64; AXIS_COUNT],
    /// What a move is measured from in this step: `rest` for a pedal, the
    /// values at the step's start for the wheel.
    from: [f64; AXIS_COUNT],
    /// Each axis's value furthest from `from` in this step.
    reach: [f64; AXIS_COUNT],
    /// The last poll's values.
    now: [f64; AXIS_COUNT],
}

/// What an input does to a calibration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reply {
    Stay,
    /// Leave it, nothing saved.
    Cancel,
    /// Save what was found (`write_into`).
    Save,
}

/// A calibration in progress.
#[derive(Debug, Clone)]
pub struct Calibration {
    pub kind: Kind,
    pub step: Step,
    /// The wheel the config names: the button steps listen to it alone,
    /// and its steering is left out of the pedals.
    wheel: String,
    /// Most forward gears of any car: the shifter asks for each.
    max_gears: u32,
    watch: Vec<Watch>,
    /// The latest poll of every device.
    pub devices: Vec<DeviceSample>,
    /// When this step started, and the last poll's time [s].
    step_at: Option<f64>,
    now: f64,
    pub found: Found,
    /// What just happened ("Upshift: button 12"), or why not.
    pub note: Option<String>,
}

impl Calibration {
    /// A calibration of `kind`, the config's wheel named `wheel` (part of
    /// its product name; empty: none), for cars with up to `max_gears`.
    pub fn new(kind: Kind, wheel: &str, max_gears: u32) -> Self {
        let step = match kind {
            Kind::Wheel => Step::Steer,
            Kind::Pedals => Step::Rest,
            Kind::Buttons | Kind::MenuButtons => Step::Button(0),
            Kind::Shifter => Step::Gear(1),
        };
        Self {
            kind,
            step,
            wheel: wheel.to_string(),
            max_gears: max_gears.max(1),
            watch: Vec::new(),
            devices: Vec::new(),
            step_at: None,
            now: 0.0,
            found: Found { buttons: vec![None; kind.slots().len()], ..Found::default() },
            note: None,
        }
    }

    /// The steps it goes through, in order.
    pub fn steps(&self) -> Vec<Step> {
        let mut s = match self.kind {
            Kind::Wheel => vec![Step::Steer],
            Kind::Pedals => vec![Step::Rest, Step::Pedal(Pedal::Throttle), Step::Pedal(Pedal::Brake), Step::Pedal(Pedal::Clutch)],
            Kind::Buttons | Kind::MenuButtons => (0..self.kind.slots().len()).map(Step::Button).collect(),
            Kind::Shifter => (1..=self.max_gears).map(Step::Gear).chain([Step::Gear(0)]).collect(),
        };
        s.push(Step::Review);
        s
    }

    /// This step's number (from 1) and how many there are.
    pub fn progress(&self) -> (usize, usize) {
        let steps = self.steps();
        (steps.iter().position(|s| *s == self.step).map_or(steps.len(), |i| i + 1), steps.len())
    }

    /// The step waits for a button: the menu must not take the wheel's
    /// buttons as its own meanwhile.
    pub fn listens_to_buttons(&self) -> bool {
        matches!(self.step, Step::Button(_) | Step::Gear(_))
    }

    /// Seconds before a step waiting for a button skips (None: it does
    /// not).
    pub fn wait_left(&self) -> Option<f64> {
        self.listens_to_buttons().then(|| (BUTTON_WAIT - self.step_at.map_or(0.0, |at| self.now - at)).max(0.0))
    }

    /// The step's title and what to do.
    pub fn prompt(&self) -> (String, String) {
        let (title, body): (String, String) = match self.step {
            Step::Rest => ("Feet off".into(), "Take your feet off all the pedals, then press Select.".into()),
            Step::Steer => ("Turn the wheel".into(), "Turn the wheel a quarter turn either way: the device whose steering turns is taken as the wheel.".into()),
            Step::Pedal(Pedal::Throttle) => ("Throttle".into(), "Press the throttle all the way down and let it go, then press Select.".into()),
            Step::Pedal(Pedal::Brake) => ("Brake".into(), "Press the brake as hard as you would at the limit and let it go, then press Select: that is full braking.".into()),
            Step::Pedal(Pedal::Clutch) => (
                "Clutch".into(),
                "Press the clutch all the way down and let it go, then press Select. Without a clutch pedal, press Select without touching one: the clutch is then automatic.".into(),
            ),
            Step::Button(k) => {
                let s = self.kind.slots()[k];
                (s.label.into(), format!("Press {} on the wheel. Enter, or waiting, keeps the one set now.", s.ask))
            }
            Step::Gear(0) => ("Reverse".into(), "Put the lever in reverse. Enter, or waiting: no reverse slot.".into()),
            Step::Gear(1) => ("1st gear".into(), "Put the lever in 1st gear. Enter, or waiting: no shifter, back to sequential shifting.".into()),
            Step::Gear(g) => (format!("Gear {g}"), format!("Put the lever in gear {g}. Enter, or waiting: the car's gears end at {}.", g - 1)),
            Step::Review => ("Check and save".into(), "Select saves to config/controls.toml; Back leaves it as it was.".into()),
        };
        (title, body)
    }

    fn enter(&mut self, step: Step) {
        self.step = step;
        self.step_at = Some(self.now);
        for w in &mut self.watch {
            w.from = if matches!(step, Step::Pedal(_)) { w.rest } else { w.now };
            w.reach = w.from;
        }
    }

    /// One poll of every device at `time` [s].
    pub fn update(&mut self, devices: &[DeviceSample], time: f64) {
        self.now = time;
        self.step_at.get_or_insert(time);
        let mut pressed: Option<(String, u32)> = None;
        for d in devices {
            let w = match self.watch.iter().position(|w| w.name == d.name) {
                Some(i) => &mut self.watch[i],
                None => {
                    self.watch.push(Watch { name: d.name.clone(), prev: d.buttons, rest: d.axes, from: d.axes, reach: d.axes, now: d.axes });
                    self.watch.last_mut().expect("just pushed")
                }
            };
            match self.step {
                Step::Rest => {
                    for (r, v) in w.rest.iter_mut().zip(d.axes) {
                        *r += REST_SMOOTHING * (v - *r);
                    }
                }
                Step::Steer | Step::Pedal(_) => {
                    for a in 0..AXIS_COUNT {
                        if (d.axes[a] - w.from[a]).abs() > (w.reach[a] - w.from[a]).abs() {
                            w.reach[a] = d.axes[a];
                        }
                    }
                }
                Step::Button(_) | Step::Gear(_) => {
                    let new = d.buttons & !w.prev;
                    if new != 0 && pressed.is_none() {
                        pressed = Some((d.name.clone(), new.trailing_zeros()));
                    }
                }
                Step::Review => {}
            }
            w.prev = d.buttons;
            w.now = d.axes;
        }
        self.devices = devices.to_vec();
        match self.step {
            Step::Steer => {
                if let Some(name) = self.steer_candidate() {
                    self.note = Some(format!("Wheel: {name}"));
                    self.found.wheel = Some(name);
                    self.enter(Step::Review);
                }
            }
            Step::Button(k) => {
                let wheel = find(devices, &self.wheel).map(|d| d.name.clone());
                match (pressed, wheel) {
                    (Some((dev, b)), Some(w)) if dev == w => self.take_button(k, b),
                    (_, None) => self.note = Some(format!("No wheel matching \"{}\" is connected", self.wheel)),
                    _ => {}
                }
            }
            Step::Gear(g) => {
                if let Some((dev, b)) = pressed
                    && self.found.shifter.as_ref().is_none_or(|s| *s == dev)
                {
                    self.take_gear(g, dev, b);
                }
            }
            _ => {}
        }
        if self.wait_left() == Some(0.0) {
            self.skip();
        }
    }

    /// The device whose steering moved furthest this step, if far enough.
    fn steer_candidate(&self) -> Option<String> {
        self.watch
            .iter()
            .map(|w| (w, (w.reach[0] - w.from[0]).abs()))
            .filter(|(_, t)| *t >= STEER_TRAVEL)
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(w, _)| w.name.clone())
    }

    /// The axis that has moved furthest from its feet-off value this step
    /// (on the pedals' device once one pedal is found; not one taken
    /// already, nor the wheel's steering), if far enough: its device and
    /// travel.
    pub fn pedal_candidate(&self) -> Option<(String, Axis)> {
        let wheel = find(&self.devices, &self.wheel).map(|d| d.name.as_str());
        let mut best: Option<(&Watch, Axis, f64)> = None;
        for w in &self.watch {
            if self.found.pedal_device.as_ref().is_some_and(|p| *p != w.name) {
                continue;
            }
            for a in 0..AXIS_COUNT {
                let taken = self.found.pedal_device.as_ref() == Some(&w.name) && self.found.pedals.iter().flatten().any(|p| p.axis == a);
                if taken || (a == 0 && Some(w.name.as_str()) == wheel) {
                    continue;
                }
                let travel = (w.reach[a] - w.rest[a]).abs();
                if travel >= PEDAL_TRAVEL && best.as_ref().is_none_or(|b| travel > b.2) {
                    best = Some((w, Axis { axis: a, released: w.rest[a], pressed: w.reach[a] }, travel));
                }
            }
        }
        best.map(|(w, axis, _)| (w.name.clone(), axis))
    }

    /// Where the pedal being found is now, 0..1 of what it has reached
    /// this step (for its bar).
    pub fn pedal_live(&self) -> Option<(String, Axis, f64)> {
        let (name, axis) = self.pedal_candidate()?;
        let w = self.watch.iter().find(|w| w.name == name)?;
        Some((name, axis, axis.read(&w.now)))
    }

    /// The wheel's steering now (-1..=1 of its rotation), on the device
    /// found or the config's.
    pub fn steering(&self) -> Option<(String, f64)> {
        let name = self.found.wheel.clone().or_else(|| find(&self.devices, &self.wheel).map(|d| d.name.clone()))?;
        self.devices.iter().find(|d| d.name == name).map(|d| (name, d.axes[0]))
    }

    /// The pedals found so far, each 0..1 now.
    pub fn pedals_live(&self) -> Vec<(Pedal, f64)> {
        let Some(d) = self.found.pedal_device.as_ref().and_then(|p| self.devices.iter().find(|d| d.name == *p)) else {
            return Vec::new();
        };
        Pedal::ALL.into_iter().zip(self.found.pedals).filter_map(|(p, a)| a.map(|a| (p, a.read(&d.axes)))).collect()
    }

    fn take_button(&mut self, k: usize, b: u32) {
        let slots = self.kind.slots();
        if let Some(other) = (0..k).find(|&j| self.found.buttons[j] == Some(b)) {
            self.note = Some(format!("Button {b} is {} already: press another", slots[other].label.to_lowercase()));
            return;
        }
        self.found.buttons[k] = Some(b);
        self.note = Some(format!("{}: button {b}", slots[k].label));
        self.enter(if k + 1 < slots.len() { Step::Button(k + 1) } else { Step::Review });
    }

    fn take_gear(&mut self, g: u32, dev: String, b: u32) {
        if let Some(i) = self.found.gears.iter().position(|&x| x == b) {
            self.note = Some(format!("Button {b} is gear {} already", i + 1));
            return;
        }
        self.found.shifter = Some(dev);
        if g == 0 {
            self.found.reverse = Some(b);
            self.note = Some(format!("Reverse: button {b}"));
            self.enter(Step::Review);
        } else {
            self.found.gears.push(b);
            self.note = Some(format!("Gear {g}: button {b}"));
            self.enter(if g < self.max_gears { Step::Gear(g + 1) } else { Step::Gear(0) });
        }
    }

    /// Enter or waiting on a step that waits for a button.
    fn skip(&mut self) {
        match self.step {
            Step::Button(k) => {
                self.note = Some(format!("{}: kept", self.kind.slots()[k].label));
                self.enter(if k + 1 < self.kind.slots().len() { Step::Button(k + 1) } else { Step::Review });
            }
            Step::Gear(1) => {
                self.note = Some("No shifter: sequential shifting".into());
                self.enter(Step::Review);
            }
            Step::Gear(0) => {
                self.note = Some("No reverse slot".into());
                self.enter(Step::Review);
            }
            Step::Gear(g) => {
                self.note = Some(format!("{} forward gears", g - 1));
                self.enter(Step::Gear(0));
            }
            _ => {}
        }
    }

    pub fn input(&mut self, input: Input) -> Reply {
        match (self.step, input) {
            (_, Input::Back) => return Reply::Cancel,
            (Step::Review, Input::Select) => return Reply::Save,
            (Step::Rest, Input::Select) => {
                self.note = None;
                self.enter(Step::Pedal(Pedal::Throttle));
            }
            (Step::Steer, Input::Select) => self.note = Some("The wheel has not turned yet".into()),
            (Step::Pedal(p), Input::Select) => match self.pedal_candidate() {
                Some((dev, axis)) => {
                    self.found.pedal_device = Some(dev);
                    self.found.pedals[p as usize] = Some(axis);
                    self.note = Some(format!("{}: axis {}, {:.3} released, {:.3} pressed", p.label(), AXIS_NAMES[axis.axis], axis.released, axis.pressed));
                    self.enter(match p {
                        Pedal::Throttle => Step::Pedal(Pedal::Brake),
                        Pedal::Brake => Step::Pedal(Pedal::Clutch),
                        Pedal::Clutch => Step::Review,
                    });
                }
                None if p == Pedal::Clutch => {
                    self.note = Some("No clutch pedal: automatic".into());
                    self.enter(Step::Review);
                }
                None => self.note = Some(format!("No pedal has moved far enough yet: press the {} all the way", p.label().to_lowercase())),
            },
            (Step::Button(_) | Step::Gear(_), Input::Select) => self.skip(),
            _ => {}
        }
        Reply::Stay
    }

    /// What it will save, as (label, value) lines; `now` is the config as
    /// it stands (for what is kept).
    pub fn summary(&self, now: &ControlsInfo) -> Vec<(String, String)> {
        let f = &self.found;
        let button = |b: Option<u32>| b.map_or("none".to_string(), |b| format!("button {b}"));
        match self.kind {
            Kind::Wheel => vec![("Wheel".into(), f.wheel.clone().unwrap_or_else(|| "not found".into()))],
            Kind::Pedals => {
                let mut out = vec![("Device".into(), f.pedal_device.clone().unwrap_or_else(|| "not found".into()))];
                for (p, a) in Pedal::ALL.into_iter().zip(f.pedals) {
                    let v = match a {
                        Some(a) => format!("axis {} ({:.3} to {:.3})", AXIS_NAMES[a.axis], a.released, a.pressed),
                        None if p == Pedal::Clutch => "none: automatic".into(),
                        None => "not found".into(),
                    };
                    out.push((p.label().into(), v));
                }
                out
            }
            Kind::Buttons | Kind::MenuButtons => self
                .kind
                .slots()
                .iter()
                .zip(&f.buttons)
                .enumerate()
                .map(|(k, (s, b))| {
                    let asked = match self.step {
                        Step::Button(j) => k < j,
                        _ => true,
                    };
                    let set = button(now.button(s.table, s.key));
                    let v = match b {
                        Some(b) => format!("button {b}"),
                        None if asked => format!("{set} (kept)"),
                        None => format!("{set} now"),
                    };
                    (s.label.into(), v)
                })
                .collect(),
            Kind::Shifter if f.gears.is_empty() => vec![("Shifter".into(), "none: sequential shifting on the paddles".into())],
            Kind::Shifter => {
                let mut out = vec![("Device".into(), f.shifter.clone().unwrap_or_default())];
                out.extend(f.gears.iter().enumerate().map(|(i, b)| (format!("Gear {}", i + 1), format!("button {b}"))));
                out.push(("Reverse".into(), button(f.reverse)));
                out
            }
        }
    }

    /// Can be saved: the pedals need a throttle and a brake, the wheel a
    /// device.
    pub fn complete(&self) -> bool {
        match self.kind {
            Kind::Wheel => self.found.wheel.is_some(),
            Kind::Pedals => self.found.pedals[0].is_some() && self.found.pedals[1].is_some(),
            _ => true,
        }
    }

    /// The config `text` with what was found written in (`text` None:
    /// there is no config yet, so a new one with the defaults). Only the
    /// keys calibrated change; a pedal, shifter or reverse not found is
    /// removed, a button skipped is left as it was.
    pub fn write_into(&self, text: Option<&str>) -> Result<String, String> {
        if !self.complete() {
            return Err("nothing to save: the calibration did not finish".into());
        }
        let mut out = text.unwrap_or(NEW_CONFIG).to_string();
        let f = &self.found;
        let string = |s: &str| Value::String(s.to_string()).to_string();
        match self.kind {
            Kind::Wheel => out = set_value(&out, "", "wheel_device", &string(f.wheel.as_deref().unwrap_or_default())),
            Kind::Pedals => {
                out = set_value(&out, "", "pedal_device", &string(f.pedal_device.as_deref().unwrap_or_default()));
                for (p, a) in Pedal::ALL.into_iter().zip(f.pedals) {
                    // In its table, where it is (an inline table goes);
                    // a clutch not found goes.
                    out = remove_key(&out, "", p.table());
                    match a {
                        Some(a) => {
                            out = set_value(&out, p.table(), "axis", &a.axis.to_string());
                            out = set_value(&out, p.table(), "released", &float(a.released));
                            out = set_value(&out, p.table(), "pressed", &float(a.pressed));
                        }
                        None => out = remove_table(&out, p.table()),
                    }
                }
            }
            Kind::Buttons | Kind::MenuButtons => {
                for (s, b) in self.kind.slots().iter().zip(&f.buttons) {
                    if let Some(b) = b {
                        out = set_value(&out, s.table, s.key, &b.to_string());
                    }
                }
            }
            Kind::Shifter => {
                out = remove_key(&out, "", "shifter");
                match (&f.shifter, f.gears.is_empty()) {
                    (Some(dev), false) => {
                        // A gears array over several lines goes first:
                        // `set_value` rewrites one line.
                        out = remove_key(&out, "shifter", "gears");
                        out = set_value(&out, "shifter", "device", &string(dev));
                        let gears: Vec<String> = f.gears.iter().map(u32::to_string).collect();
                        out = set_value(&out, "shifter", "gears", &format!("[{}]", gears.join(", ")));
                        out = match f.reverse {
                            Some(r) => set_value(&out, "shifter", "reverse", &r.to_string()),
                            None => remove_key(&out, "shifter", "reverse"),
                        };
                    }
                    _ => out = remove_table(&out, "shifter"),
                }
            }
        }
        self.check(&out)?;
        Ok(out)
    }

    /// The written text reads back as what was found.
    fn check(&self, text: &str) -> Result<(), String> {
        let info = ControlsInfo::from_toml(text);
        let f = &self.found;
        let ok = match self.kind {
            Kind::Wheel => info.wheel == f.wheel,
            Kind::Pedals => info.pedals == f.pedal_device && Pedal::ALL.into_iter().zip(f.pedals).all(|(p, a)| info.pedal(p).map(|x| x.axis) == a.map(|x| x.axis)),
            Kind::Buttons | Kind::MenuButtons => self.kind.slots().iter().zip(&f.buttons).all(|(s, b)| b.is_none_or(|b| info.button(s.table, s.key) == Some(b))),
            Kind::Shifter => info.shifter == (!f.gears.is_empty()),
        };
        if ok { Ok(()) } else { Err("the edited config does not read back as calibrated".into()) }
    }
}

/// An axis value as the config keeps it: to 1e-5 (the device's step is
/// 1/32767), always with a decimal point.
fn float(v: f64) -> String {
    Value::Float((v * 1e5).round() / 1e5 + 0.0).to_string()
}

/// The config a calibration starts when there is none: what `drive
/// calibrate` writes, the pedals not set yet.
pub const NEW_CONFIG: &str = "# Written by the front end's Controls screen (or `drive calibrate`).\n\
# Set base_max_torque_nm to your base's peak torque, and wheel_rotation_deg\n\
# to the rotation set in the wheelbase's own software. ffb_max_output scales\n\
# the rack force (a full command reaches that share of the base's peak) and\n\
# caps the total.\n\
\n\
wheel_device = \"SIMAGIC\"\n\
pedal_device = \"\"\n\
wheel_rotation_deg = 900.0\n\
base_max_torque_nm = 12.0\n\
ffb_gain = 0.5\n\
ffb_max_output = 0.8\n\
\n\
[throttle]\n\
axis = 0\n\
released = 0.0\n\
pressed = 0.0\n\
\n\
[brake]\n\
axis = 0\n\
released = 0.0\n\
pressed = 0.0\n";

#[cfg(test)]
mod tests {
    use super::*;

    /// A rig: a wheelbase (steering on X, paddles 12 and 13), pedals
    /// (throttle on Z, brake on Rz, clutch on Ry, released at -1) and a
    /// shifter.
    struct Rig {
        wheel: DeviceSample,
        pedals: DeviceSample,
        shifter: DeviceSample,
        t: f64,
    }

    impl Rig {
        fn new() -> Self {
            let mut pedals = DeviceSample::new("PurrPRO FORMULA PEDALS");
            pedals.axes = [0.0, 0.0, -1.0, 0.0, -1.0, -1.0, 0.0, 0.0];
            Self { wheel: DeviceSample::new("SIMAGIC Alpha EVO"), pedals, shifter: DeviceSample::new("SHIFTER H"), t: 0.0 }
        }

        /// `seconds` of polls at 100 Hz.
        fn run(&mut self, c: &mut Calibration, seconds: f64) {
            let end = self.t + seconds;
            while self.t < end - 1e-9 {
                c.update(&[self.wheel.clone(), self.pedals.clone(), self.shifter.clone()], self.t);
                self.t += 0.01;
            }
        }

        /// A pedal pressed to `to` and let go.
        fn press(&mut self, c: &mut Calibration, axis: usize, to: f64) {
            let rest = self.pedals.axes[axis];
            for k in 1..=10 {
                self.pedals.axes[axis] = rest + (to - rest) * f64::from(k) / 10.0;
                self.run(c, 0.02);
            }
            self.pedals.axes[axis] = rest;
            self.run(c, 0.1);
        }

        /// A button on `dev` pressed and let go.
        fn tap(&mut self, c: &mut Calibration, dev: fn(&mut Rig) -> &mut DeviceSample, b: u32) {
            dev(self).buttons |= 1 << b;
            self.run(c, 0.1);
            dev(self).buttons &= !(1 << b);
            self.run(c, 0.1);
        }
    }

    const CONFIG: &str = "# Hand-edited.\n\
wheel_device = \"SIMAGIC\"\n\
pedal_device = \"old pedals\"\n\
wheel_rotation_deg = 900.0\n\
base_max_torque_nm = 12.0\n\
ffb_gain = 0.5 # mine\n\
ffb_max_output = 0.8\n\
\n\
[throttle]\n\
axis = 1\n\
released = 1.0\n\
pressed = -1.0\n\
\n\
[brake]\n\
axis = 2\n\
released = 1.0\n\
pressed = -1.0\n\
\n\
[clutch]\n\
axis = 3\n\
released = 1.0\n\
pressed = -1.0\n\
\n\
[buttons]\n\
upshift = 12\n\
downshift = 13\n\
reset = 19\n\
\n\
[display]\n\
hud = true\n";

    #[test]
    fn pedals_are_found_by_how_far_they_travel() {
        let mut rig = Rig::new();
        let mut c = Calibration::new(Kind::Pedals, "SIMAGIC", 4);
        assert_eq!((c.step, c.progress()), (Step::Rest, (1, 5)));
        rig.run(&mut c, 0.5);
        c.input(Input::Select);
        assert_eq!(c.step, Step::Pedal(Pedal::Throttle));
        // Nothing pressed yet: Select asks again.
        c.input(Input::Select);
        assert_eq!(c.step, Step::Pedal(Pedal::Throttle));
        assert!(c.note.as_deref().unwrap().starts_with("No pedal"));
        // The throttle, with the brake brushed and the wheel turned a lot
        // meanwhile: the throttle travelled furthest.
        rig.pedals.axes[5] = -0.85;
        rig.wheel.axes[0] = 0.6;
        rig.press(&mut c, 2, 1.0);
        rig.pedals.axes[5] = -1.0;
        assert_eq!(c.pedal_candidate().map(|p| p.1.axis), Some(2));
        c.input(Input::Select);
        // The brake to 70 % of its axis (a load cell's limit): that is full.
        rig.press(&mut c, 5, 0.4);
        c.input(Input::Select);
        assert_eq!(c.step, Step::Pedal(Pedal::Clutch));
        // No clutch: Select with nothing moved.
        c.input(Input::Select);
        assert_eq!(c.step, Step::Review);
        let f = &c.found;
        assert_eq!(f.pedal_device.as_deref(), Some("PurrPRO FORMULA PEDALS"));
        assert_eq!(f.pedals[0], Some(Axis { axis: 2, released: -1.0, pressed: 1.0 }));
        let brake = f.pedals[1].unwrap();
        assert_eq!(brake.axis, 5);
        assert!((brake.pressed - 0.4).abs() < 1e-9);
        assert_eq!(f.pedals[2], None);
        // Half the brake's travel reads half.
        assert!((brake.read(&[0.0, 0.0, 0.0, 0.0, 0.0, -0.3, 0.0, 0.0]) - 0.5).abs() < 1e-9);

        // Written in: the device and pedals, the old clutch gone, the rest
        // (the comment on the gain, the buttons) as it was.
        let text = c.write_into(Some(CONFIG)).unwrap();
        assert!(text.contains("pedal_device = \"PurrPRO FORMULA PEDALS\"\n"), "{text}");
        assert!(text.contains("[throttle]\naxis = 2\nreleased = -1.0\npressed = 1.0\n"), "{text}");
        assert!(text.contains("[brake]\naxis = 5\nreleased = -1.0\npressed = 0.4\n"), "{text}");
        assert!(!text.contains("clutch"), "{text}");
        assert!(text.contains("ffb_gain = 0.5 # mine\n") && text.contains("[buttons]\nupshift = 12\n"));
        let info = ControlsInfo::from_toml(&text);
        assert_eq!(info.pedal(Pedal::Throttle), f.pedals[0]);
        assert!(!info.clutch);
    }

    #[test]
    fn a_clutch_is_found_on_the_pedals_device_only_and_not_twice() {
        let mut rig = Rig::new();
        let mut c = Calibration::new(Kind::Pedals, "SIMAGIC", 4);
        rig.run(&mut c, 0.3);
        c.input(Input::Select);
        rig.press(&mut c, 2, 1.0);
        c.input(Input::Select);
        rig.press(&mut c, 5, 1.0);
        c.input(Input::Select);
        // The throttle again, and a stray axis on the shifter: neither is
        // the clutch.
        rig.shifter.axes[1] = 0.9;
        rig.press(&mut c, 2, 1.0);
        assert_eq!(c.pedal_candidate(), None);
        rig.press(&mut c, 4, 1.0);
        c.input(Input::Select);
        assert_eq!(c.found.pedals[2].map(|a| a.axis), Some(4));
        let text = c.write_into(None).unwrap();
        assert!(text.contains("[clutch]\naxis = 4\n"));
        assert!(ControlsInfo::from_toml(&text).clutch);
    }

    #[test]
    fn the_wheel_is_the_device_whose_steering_turns() {
        let mut rig = Rig::new();
        let mut c = Calibration::new(Kind::Wheel, "", 4);
        // Off-centre to start with, then a quarter turn back.
        rig.wheel.axes[0] = 0.05;
        rig.run(&mut c, 0.2);
        c.input(Input::Select);
        assert_eq!(c.step, Step::Steer, "not turned yet");
        rig.pedals.axes[0] = 0.05;
        rig.wheel.axes[0] = -0.1;
        rig.run(&mut c, 0.1);
        assert_eq!(c.step, Step::Review);
        assert_eq!(c.found.wheel.as_deref(), Some("SIMAGIC Alpha EVO"));
        assert_eq!(c.steering().map(|s| s.1), Some(-0.1));
        let text = c.write_into(Some(CONFIG)).unwrap();
        assert!(text.contains("wheel_device = \"SIMAGIC Alpha EVO\"\n"));
        assert_eq!(c.input(Input::Select), Reply::Save);
    }

    #[test]
    fn buttons_are_taken_on_a_press_on_the_wheel_and_skipped_ones_kept() {
        let mut rig = Rig::new();
        // The select button that chose the calibration is still held.
        rig.wheel.buttons = 1 << 3;
        let mut c = Calibration::new(Kind::Buttons, "SIMAGIC", 4);
        assert!(c.listens_to_buttons());
        rig.run(&mut c, 0.3);
        assert_eq!(c.step, Step::Button(0), "a held button is not a press");
        rig.wheel.buttons = 0;
        // A press on another device is not the wheel's.
        rig.tap(&mut c, |r| &mut r.shifter, 2);
        assert_eq!(c.step, Step::Button(0));
        rig.tap(&mut c, |r| &mut r.wheel, 40);
        assert_eq!(c.step, Step::Button(1));
        // The same button again is refused.
        rig.tap(&mut c, |r| &mut r.wheel, 40);
        assert_eq!(c.step, Step::Button(1));
        assert!(c.note.as_deref().unwrap().contains("already"));
        rig.tap(&mut c, |r| &mut r.wheel, 41);
        // Reset: Enter keeps button 19. The starter: waiting keeps none.
        c.input(Input::Select);
        assert_eq!(c.step, Step::Button(3));
        let now = ControlsInfo::from_toml(CONFIG);
        assert_eq!(c.summary(&now)[2].1, "button 19 (kept)");
        assert_eq!(c.summary(&now)[3].1, "none now", "not asked yet");
        rig.run(&mut c, BUTTON_WAIT - 1.0);
        assert!(c.wait_left().unwrap() > 0.5 && c.step == Step::Button(3));
        rig.run(&mut c, 1.5);
        assert_eq!(c.step, Step::Button(4));
        rig.tap(&mut c, |r| &mut r.wheel, 7);
        assert_eq!((c.step, c.listens_to_buttons()), (Step::Review, false));
        assert_eq!(c.found.buttons, [Some(40), Some(41), None, None, Some(7)]);
        let summary = c.summary(&now);
        assert_eq!(summary[2], ("Reset".to_string(), "button 19 (kept)".to_string()));
        assert_eq!(summary[3].1, "none (kept)");
        let text = c.write_into(Some(CONFIG)).unwrap();
        assert!(text.contains("[buttons]\nupshift = 40\ndownshift = 41\nreset = 19\npause = 7\n"), "{text}");
        let info = ControlsInfo::from_toml(&text);
        assert_eq!((info.button("buttons", "pause"), info.button("buttons", "starter")), (Some(7), None));
    }

    #[test]
    fn menu_buttons_need_the_wheel_connected() {
        let mut rig = Rig::new();
        let mut c = Calibration::new(Kind::MenuButtons, "Fanatec", 4);
        rig.tap(&mut c, |r| &mut r.wheel, 1);
        assert_eq!(c.step, Step::Button(0));
        assert!(c.note.as_deref().unwrap().contains("Fanatec"));
        let mut c = Calibration::new(Kind::MenuButtons, "SIMAGIC", 4);
        rig.run(&mut c, 0.1);
        for b in [1, 2, 3, 4, 5, 6] {
            rig.tap(&mut c, |r| &mut r.wheel, b);
        }
        // No page keys: waited out.
        rig.run(&mut c, 2.0 * BUTTON_WAIT + 0.5);
        assert_eq!(c.step, Step::Review);
        let text = c.write_into(Some(CONFIG)).unwrap();
        let info = ControlsInfo::from_toml(&text);
        let mb = info.menu_buttons();
        assert_eq!((mb.up, mb.back, mb.page_up), (Some(1), Some(6), None));
    }

    #[test]
    fn the_shifter_takes_one_device_and_ends_at_the_gears_it_has() {
        let mut rig = Rig::new();
        let mut c = Calibration::new(Kind::Shifter, "SIMAGIC", 6);
        assert_eq!(c.steps().len(), 8);
        rig.run(&mut c, 0.1);
        // 1st on the shifter picks it; a wheel button then does not count.
        rig.tap(&mut c, |r| &mut r.shifter, 0);
        rig.tap(&mut c, |r| &mut r.wheel, 12);
        assert_eq!(c.step, Step::Gear(2));
        for b in 1..4 {
            rig.tap(&mut c, |r| &mut r.shifter, b);
        }
        // Four gears: Enter on 5th goes to reverse.
        c.input(Input::Select);
        assert_eq!(c.step, Step::Gear(0));
        rig.tap(&mut c, |r| &mut r.shifter, 6);
        assert_eq!(c.step, Step::Review);
        let text = c.write_into(Some(CONFIG)).unwrap();
        assert!(text.contains("[shifter]\ndevice = \"SHIFTER H\"\ngears = [0, 1, 2, 3]\nreverse = 6\n"), "{text}");
        assert!(ControlsInfo::from_toml(&text).shifter);
        // Again, with 1st skipped: the shifter goes.
        let mut again = Calibration::new(Kind::Shifter, "SIMAGIC", 6);
        again.input(Input::Select);
        assert_eq!(again.step, Step::Review);
        let back = again.write_into(Some(&text)).unwrap();
        assert!(!back.contains("shifter") && back.contains("[display]\nhud = true\n"), "{back}");
    }

    #[test]
    fn back_cancels_and_an_unfinished_calibration_does_not_save() {
        let mut c = Calibration::new(Kind::Pedals, "", 4);
        assert_eq!(c.input(Input::Back), Reply::Cancel);
        assert!(c.write_into(Some(CONFIG)).is_err());
        let c = Calibration::new(Kind::Wheel, "", 4);
        assert!(!c.complete());
        // A new config from nothing reads back with the defaults.
        let info = ControlsInfo::from_toml(NEW_CONFIG);
        assert_eq!((info.wheel.as_deref(), info.base_max_torque_nm), (Some("SIMAGIC"), Some(12.0)));
        assert_eq!(float(-1.0), "-1.0");
        assert_eq!(float(0.123_456_7), "0.12346");
        assert_eq!(float(-0.0), "0.0");
    }
}
