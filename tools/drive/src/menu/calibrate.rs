use super::input::Input;
use super::settings::{ControlsInfo, remove_key, remove_table, set_value};
use toml::Value;

pub const AXIS_COUNT: usize = 8;
pub const AXIS_NAMES: [&str; AXIS_COUNT] = ["X", "Y", "Z", "Rx", "Ry", "Rz", "Slider 0", "Slider 1"];

#[derive(Debug, Clone, PartialEq)]
pub struct DeviceSample {
    pub name: String,
    pub axes: [f64; AXIS_COUNT],
    pub buttons: u128,
    pub pov: Option<u32>,
}

impl DeviceSample {
    pub fn new(name: &str) -> Self {
        Self { name: name.into(), axes: [0.0; AXIS_COUNT], buttons: 0, pov: None }
    }
}

pub fn find<'a>(devices: &'a [DeviceSample], name: &str) -> Option<&'a DeviceSample> {
    if name.is_empty() {
        return None;
    }
    devices.iter().find(|d| d.name.contains(name))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Wheel,
    Pedals,
    Clutch,
    Buttons,
    Shifter,
    MenuButtons,
}

impl Kind {
    pub const ALL: [Kind; 6] = [Kind::Wheel, Kind::Pedals, Kind::Clutch, Kind::Buttons, Kind::Shifter, Kind::MenuButtons];

    pub fn label(self) -> &'static str {
        match self {
            Kind::Wheel => "Wheel",
            Kind::Pedals => "Pedals",
            Kind::Clutch => "Clutch",
            Kind::Buttons => "Wheel buttons",
            Kind::Shifter => "H-pattern shifter",
            Kind::MenuButtons => "Menu buttons",
        }
    }

    pub fn help(self) -> &'static str {
        match self {
            Kind::Wheel => {
                "Finds the wheelbase: turn the wheel, and the device whose steering turns is the one the steering is read from and force feedback goes to. Then check the angle shown against the rim; if they differ, set Wheel rotation in Settings to the rotation in the wheelbase's own software."
            }
            Kind::Pedals => {
                "Finds the pedal set and how far the throttle and brake travel: feet off first, then each pressed all the way. Press the brake as hard as you would at the limit: that is full braking. The clutch has its own calibration below and is left as it is."
            }
            Kind::Clutch => {
                "How you work the clutch: a foot pedal on the pedal set, one or two analog paddles on the wheel, or none (automatic). With two paddles the second is the bite paddle, held at the bite point set in Settings. A foot clutch needs the pedals calibrated first."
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

    pub fn slots(self) -> &'static [Slot] {
        match self {
            Kind::Buttons => &WHEEL_BUTTONS,
            Kind::MenuButtons => &MENU_BUTTONS,
            _ => &[],
        }
    }

    pub fn needs_wheel(self) -> bool {
        matches!(self, Kind::Buttons | Kind::MenuButtons)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Slot {
    pub table: &'static str,
    pub key: &'static str,
    pub label: &'static str,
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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pedal {
    Throttle,
    Brake,
    Clutch,
    ClutchPaddle,
    BitePaddle,
}

impl Pedal {
    pub const ALL: [Pedal; 5] = [Pedal::Throttle, Pedal::Brake, Pedal::Clutch, Pedal::ClutchPaddle, Pedal::BitePaddle];

    pub fn label(self) -> &'static str {
        match self {
            Pedal::Throttle => "Throttle",
            Pedal::Brake => "Brake",
            Pedal::Clutch => "Clutch",
            Pedal::ClutchPaddle => "Clutch paddle",
            Pedal::BitePaddle => "Bite paddle",
        }
    }

    pub fn table(self) -> &'static str {
        match self {
            Pedal::Throttle => "throttle",
            Pedal::Brake => "brake",
            Pedal::Clutch => "clutch",
            Pedal::ClutchPaddle => "clutch_paddle",
            Pedal::BitePaddle => "clutch_bite",
        }
    }

    pub fn on_the_wheel(self) -> bool {
        matches!(self, Pedal::ClutchPaddle | Pedal::BitePaddle)
    }

    pub fn optional(self) -> bool {
        self == Pedal::BitePaddle
    }

    fn next(self) -> Option<Pedal> {
        match self {
            Pedal::Throttle => Some(Pedal::Brake),
            Pedal::ClutchPaddle => Some(Pedal::BitePaddle),
            Pedal::Brake | Pedal::Clutch | Pedal::BitePaddle => None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClutchChoice {
    Pedal,
    Paddles,
    Automatic,
}

impl ClutchChoice {
    pub const ALL: [ClutchChoice; 3] = [ClutchChoice::Pedal, ClutchChoice::Paddles, ClutchChoice::Automatic];

    pub fn label(self) -> &'static str {
        match self {
            ClutchChoice::Pedal => "Foot pedal",
            ClutchChoice::Paddles => "Paddles on the wheel",
            ClutchChoice::Automatic => "None: automatic",
        }
    }

    pub fn pedals(self) -> &'static [Pedal] {
        match self {
            ClutchChoice::Pedal => &[Pedal::Clutch],
            ClutchChoice::Paddles => &[Pedal::ClutchPaddle, Pedal::BitePaddle],
            ClutchChoice::Automatic => &[],
        }
    }

    fn of(info: &ControlsInfo) -> ClutchChoice {
        match (info.clutch, info.clutch_paddles) {
            (true, _) => ClutchChoice::Pedal,
            (false, 0) => ClutchChoice::Automatic,
            (false, _) => ClutchChoice::Paddles,
        }
    }
}

const CLUTCH_PEDALS: [Pedal; 3] = [Pedal::Clutch, Pedal::ClutchPaddle, Pedal::BitePaddle];
const FOOT_PEDALS: [Pedal; 2] = [Pedal::Throttle, Pedal::Brake];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Axis {
    pub axis: usize,
    pub released: f64,
    pub pressed: f64,
}

impl Axis {
    pub fn read(&self, axes: &[f64; AXIS_COUNT]) -> f64 {
        let span = self.pressed - self.released;
        match axes.get(self.axis) {
            Some(&v) if span.abs() >= 1e-6 => ((v - self.released) / span).clamp(0.0, 1.0),
            _ => 0.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    Choose,
    Rest,
    Steer,
    Pedal(Pedal),
    Button(usize),
    Gear(u32),
    Review,
}

const PEDAL_TRAVEL: f64 = 0.3;
const STEER_TRAVEL: f64 = 0.1;
pub const BUTTON_WAIT: f64 = 15.0;
const REST_SMOOTHING: f64 = 0.2;

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Found {
    pub wheel: Option<String>,
    pub pedal_device: Option<String>,
    pub pedals: [Option<Axis>; 5],
    pub buttons: Vec<Option<u32>>,
    pub shifter: Option<String>,
    pub gears: Vec<u32>,
    pub reverse: Option<u32>,
}

#[derive(Debug, Clone)]
struct Watch {
    name: String,
    prev: u128,
    rest: [f64; AXIS_COUNT],
    from: [f64; AXIS_COUNT],
    reach: [f64; AXIS_COUNT],
    now: [f64; AXIS_COUNT],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reply {
    Stay,
    Cancel,
    Save,
}

#[derive(Debug, Clone)]
pub struct Calibration {
    pub kind: Kind,
    pub step: Step,
    wheel: String,
    max_gears: u32,
    watch: Vec<Watch>,
    pub devices: Vec<DeviceSample>,
    step_at: Option<f64>,
    now: f64,
    pub found: Found,
    pub note: Option<String>,
    pub choice: ClutchChoice,
    pub chosen: Option<ClutchChoice>,
}

impl Calibration {
    pub fn new(kind: Kind, wheel: &str, max_gears: u32) -> Self {
        let step = match kind {
            Kind::Wheel => Step::Steer,
            Kind::Pedals => Step::Rest,
            Kind::Clutch => Step::Choose,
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
            choice: ClutchChoice::Pedal,
            chosen: None,
        }
    }

    pub fn seeded(mut self, now: &ControlsInfo) -> Self {
        if self.kind == Kind::Clutch {
            self.found.pedal_device = now.pedals.clone().filter(|p| !p.is_empty());
            for p in FOOT_PEDALS {
                self.found.pedals[p as usize] = now.pedal(p);
            }
            self.choice = ClutchChoice::of(now);
        }
        self
    }

    pub fn pedals(&self) -> &'static [Pedal] {
        match self.kind {
            Kind::Pedals => &FOOT_PEDALS,
            Kind::Clutch => self.chosen.unwrap_or(self.choice).pedals(),
            _ => &[],
        }
    }

    pub fn steps(&self) -> Vec<Step> {
        let rest = |pedals: &[Pedal]| if pedals.is_empty() { Vec::new() } else { std::iter::once(Step::Rest).chain(pedals.iter().map(|&p| Step::Pedal(p))).collect() };
        let mut s = match self.kind {
            Kind::Wheel => vec![Step::Steer],
            Kind::Pedals => rest(self.pedals()),
            Kind::Clutch => std::iter::once(Step::Choose).chain(rest(self.pedals())).collect(),
            Kind::Buttons | Kind::MenuButtons => (0..self.kind.slots().len()).map(Step::Button).collect(),
            Kind::Shifter => (1..=self.max_gears).map(Step::Gear).chain([Step::Gear(0)]).collect(),
        };
        s.push(Step::Review);
        s
    }

    pub fn progress(&self) -> (usize, usize) {
        let steps = self.steps();
        (steps.iter().position(|s| *s == self.step).map_or(steps.len(), |i| i + 1), steps.len())
    }

    pub fn listens_to_buttons(&self) -> bool {
        matches!(self.step, Step::Button(_) | Step::Gear(_))
    }

    pub fn wait_left(&self) -> Option<f64> {
        self.listens_to_buttons().then(|| (BUTTON_WAIT - self.step_at.map_or(0.0, |at| self.now - at)).max(0.0))
    }

    pub fn prompt(&self) -> (String, String) {
        let (title, body): (String, String) = match self.step {
            Step::Choose => ("How do you clutch?".into(), "Choose a foot pedal on the pedal set, analog paddles on the wheel, or none for an automatic clutch, then press Select.".into()),
            Step::Rest if self.chosen == Some(ClutchChoice::Paddles) => ("Hands off".into(), "Let go of the clutch paddles on the wheel, then press Select.".into()),
            Step::Rest => ("Feet off".into(), "Take your feet off all the pedals, then press Select.".into()),
            Step::Steer => ("Turn the wheel".into(), "Turn the wheel a quarter turn either way: the device whose steering turns is taken as the wheel.".into()),
            Step::Pedal(Pedal::Throttle) => ("Throttle".into(), "Press the throttle all the way down and let it go, then press Select.".into()),
            Step::Pedal(Pedal::Brake) => ("Brake".into(), "Press the brake as hard as you would at the limit and let it go, then press Select: that is full braking.".into()),
            Step::Pedal(Pedal::Clutch) => (
                "Clutch".into(),
                "Press the clutch pedal all the way down and let it go, then press Select.".into(),
            ),
            Step::Pedal(Pedal::ClutchPaddle) => (
                "Clutch paddle".into(),
                "Pull the clutch paddle on the wheel all the way and let it go, then press Select: with two paddles, the one that drops the clutch fully.".into(),
            ),
            Step::Pedal(Pedal::BitePaddle) => (
                "Bite paddle".into(),
                "Pull the other clutch paddle all the way and let it go, then press Select: pulled fully, it holds the clutch at the bite point set in Settings. With one paddle, press Select without touching it.".into(),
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
                Step::Choose | Step::Review => {}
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

    fn steer_candidate(&self) -> Option<String> {
        self.watch
            .iter()
            .map(|w| (w, (w.reach[0] - w.from[0]).abs()))
            .filter(|(_, t)| *t >= STEER_TRAVEL)
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(w, _)| w.name.clone())
    }

    fn taken(&self, device: &str, axis: usize) -> bool {
        Pedal::ALL.into_iter().zip(self.found.pedals).any(|(p, a)| a.is_some_and(|a| a.axis == axis) && self.device_of(p).is_some_and(|d| device.contains(d)))
    }

    fn device_of(&self, p: Pedal) -> Option<&str> {
        if p.on_the_wheel() { find(&self.devices, &self.wheel).map(|d| d.name.as_str()) } else { self.found.pedal_device.as_deref() }
    }

    pub fn pedal_candidate(&self) -> Option<(String, Axis)> {
        let wheel = find(&self.devices, &self.wheel).map(|d| d.name.as_str());
        let paddle = matches!(self.step, Step::Pedal(p) if p.on_the_wheel());
        let mut best: Option<(&Watch, Axis, f64)> = None;
        for w in &self.watch {
            let allowed = if paddle { Some(w.name.as_str()) == wheel } else { self.found.pedal_device.as_ref().is_none_or(|p| w.name.contains(p.as_str())) };
            if !allowed {
                continue;
            }
            for a in 0..AXIS_COUNT {
                if self.taken(&w.name, a) || (a == 0 && Some(w.name.as_str()) == wheel) {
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

    pub fn pedal_live(&self) -> Option<(String, Axis, f64)> {
        let (name, axis) = self.pedal_candidate()?;
        let w = self.watch.iter().find(|w| w.name == name)?;
        Some((name, axis, axis.read(&w.now)))
    }

    pub fn steering(&self) -> Option<(String, f64)> {
        let name = self.found.wheel.clone().or_else(|| find(&self.devices, &self.wheel).map(|d| d.name.clone()))?;
        self.devices.iter().find(|d| d.name == name).map(|d| (name, d.axes[0]))
    }

    pub fn pedals_live(&self) -> Vec<(Pedal, f64)> {
        Pedal::ALL
            .into_iter()
            .zip(self.found.pedals)
            .filter(|(p, _)| self.pedals().contains(p))
            .filter_map(|(p, a)| {
                let d = find(&self.devices, self.device_of(p)?)?;
                a.map(|a| (p, a.read(&d.axes)))
            })
            .collect()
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

    fn choose(&mut self, choice: ClutchChoice) {
        let blocked = match choice {
            ClutchChoice::Pedal if self.found.pedal_device.is_none() => Some("Calibrate the pedals first: a foot clutch is read from the pedal set".to_string()),
            ClutchChoice::Paddles if find(&self.devices, &self.wheel).is_none() => Some(format!("No wheel matching \"{}\" is connected: calibrate the wheel first", self.wheel)),
            _ => None,
        };
        if let Some(why) = blocked {
            self.note = Some(why);
            return;
        }
        for p in CLUTCH_PEDALS {
            self.found.pedals[p as usize] = None;
        }
        self.chosen = Some(choice);
        self.note = Some(format!("Clutch: {}", choice.label().to_lowercase()));
        self.enter(if choice == ClutchChoice::Automatic { Step::Review } else { Step::Rest });
    }

    pub fn input(&mut self, input: Input) -> Reply {
        match (self.step, input) {
            (_, Input::Back) => return Reply::Cancel,
            (Step::Review, Input::Select) => return Reply::Save,
            (Step::Choose, Input::Up | Input::Down) => {
                let i = ClutchChoice::ALL.iter().position(|c| *c == self.choice).unwrap_or(0);
                let n = ClutchChoice::ALL.len();
                self.choice = ClutchChoice::ALL[if input == Input::Up { (i + n - 1) % n } else { (i + 1) % n }];
                self.note = None;
            }
            (Step::Choose, Input::Select) => self.choose(self.choice),
            (Step::Rest, Input::Select) => {
                self.note = None;
                if let Some(&first) = self.pedals().first() {
                    self.enter(Step::Pedal(first));
                }
            }
            (Step::Steer, Input::Select) => self.note = Some("The wheel has not turned yet".into()),
            (Step::Pedal(p), Input::Select) => match self.pedal_candidate() {
                Some((dev, axis)) => {
                    if !p.on_the_wheel() {
                        self.found.pedal_device = Some(dev);
                    }
                    self.found.pedals[p as usize] = Some(axis);
                    self.note = Some(format!("{}: axis {}, {:.3} released, {:.3} pressed", p.label(), AXIS_NAMES[axis.axis], axis.released, axis.pressed));
                    self.enter(p.next().map_or(Step::Review, Step::Pedal));
                }
                None if p.optional() => {
                    self.note = Some("One clutch paddle".into());
                    self.enter(Step::Review);
                }
                None if p.on_the_wheel() => self.note = Some(format!("No paddle has moved far enough yet: pull the {} all the way", p.label().to_lowercase())),
                None => self.note = Some(format!("No pedal has moved far enough yet: press the {} all the way", p.label().to_lowercase())),
            },
            (Step::Button(_) | Step::Gear(_), Input::Select) => self.skip(),
            _ => {}
        }
        Reply::Stay
    }

    pub fn summary(&self, now: &ControlsInfo) -> Vec<(String, String)> {
        let f = &self.found;
        let button = |b: Option<u32>| b.map_or("none".to_string(), |b| format!("button {b}"));
        match self.kind {
            Kind::Wheel => vec![("Wheel".into(), f.wheel.clone().unwrap_or_else(|| "not found".into()))],
            Kind::Pedals | Kind::Clutch => {
                let choice = self.chosen.unwrap_or(self.choice);
                let device = match (self.kind, choice) {
                    (Kind::Clutch, ClutchChoice::Automatic) => None,
                    (Kind::Clutch, ClutchChoice::Paddles) => Some(find(&self.devices, &self.wheel).map_or_else(|| "not connected".into(), |d| d.name.clone())),
                    _ => Some(f.pedal_device.as_deref().map_or_else(|| "not found".into(), |p| find(&self.devices, p).map_or(p, |d| d.name.as_str()).to_string())),
                };
                let mut out = Vec::new();
                if self.kind == Kind::Clutch {
                    out.push(("Clutch".into(), choice.label().into()));
                }
                out.extend(device.map(|d| ("Device".into(), d)));
                for &p in self.pedals() {
                    let v = match f.pedals[p as usize] {
                        Some(a) => format!("axis {} ({:.3} to {:.3})", AXIS_NAMES[a.axis], a.released, a.pressed),
                        None if p.optional() => "none".into(),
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

    pub fn complete(&self) -> bool {
        match self.kind {
            Kind::Wheel => self.found.wheel.is_some(),
            Kind::Pedals => self.found.pedals[0].is_some() && self.found.pedals[1].is_some(),
            Kind::Clutch => self.chosen.is_some_and(|c| c.pedals().first().is_none_or(|&p| self.found.pedals[p as usize].is_some())),
            _ => true,
        }
    }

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
                out = write_axes(out, &FOOT_PEDALS, &f.pedals);
            }
            Kind::Clutch => out = write_axes(out, &CLUTCH_PEDALS, &f.pedals),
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

    fn check(&self, text: &str) -> Result<(), String> {
        let info = ControlsInfo::from_toml(text);
        let f = &self.found;
        let ok = match self.kind {
            Kind::Wheel => info.wheel == f.wheel,
            Kind::Pedals => info.pedals == f.pedal_device && FOOT_PEDALS.into_iter().all(|p| info.pedal(p).map(|x| x.axis) == f.pedals[p as usize].map(|x| x.axis)),
            Kind::Clutch => CLUTCH_PEDALS.into_iter().all(|p| info.pedal(p).map(|x| x.axis) == f.pedals[p as usize].map(|x| x.axis)),
            Kind::Buttons | Kind::MenuButtons => self.kind.slots().iter().zip(&f.buttons).all(|(s, b)| b.is_none_or(|b| info.button(s.table, s.key) == Some(b))),
            Kind::Shifter => info.shifter == (!f.gears.is_empty()),
        };
        if ok { Ok(()) } else { Err("the edited config does not read back as calibrated".into()) }
    }
}

fn write_axes(mut out: String, pedals: &[Pedal], found: &[Option<Axis>; 5]) -> String {
    for &p in pedals {
        out = remove_key(&out, "", p.table());
        match found[p as usize] {
            Some(a) => {
                out = set_value(&out, p.table(), "axis", &a.axis.to_string());
                out = set_value(&out, p.table(), "released", &float(a.released));
                out = set_value(&out, p.table(), "pressed", &float(a.pressed));
            }
            None => out = remove_table(&out, p.table()),
        }
    }
    out
}

fn float(v: f64) -> String {
    Value::Float((v * 1e5).round() / 1e5 + 0.0).to_string()
}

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

        fn run(&mut self, c: &mut Calibration, seconds: f64) {
            let end = self.t + seconds;
            while self.t < end - 1e-9 {
                c.update(&[self.wheel.clone(), self.pedals.clone(), self.shifter.clone()], self.t);
                self.t += 0.01;
            }
        }

        fn press(&mut self, c: &mut Calibration, axis: usize, to: f64) {
            let rest = self.pedals.axes[axis];
            for k in 1..=10 {
                self.pedals.axes[axis] = rest + (to - rest) * f64::from(k) / 10.0;
                self.run(c, 0.02);
            }
            self.pedals.axes[axis] = rest;
            self.run(c, 0.1);
        }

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
        assert_eq!((c.step, c.progress()), (Step::Rest, (1, 4)));
        rig.run(&mut c, 0.5);
        c.input(Input::Select);
        assert_eq!(c.step, Step::Pedal(Pedal::Throttle));
        c.input(Input::Select);
        assert_eq!(c.step, Step::Pedal(Pedal::Throttle));
        assert!(c.note.as_deref().unwrap().starts_with("No pedal"));
        rig.pedals.axes[5] = -0.85;
        rig.wheel.axes[0] = 0.6;
        rig.press(&mut c, 2, 1.0);
        rig.pedals.axes[5] = -1.0;
        assert_eq!(c.pedal_candidate().map(|p| p.1.axis), Some(2));
        c.input(Input::Select);
        rig.press(&mut c, 5, 0.4);
        c.input(Input::Select);
        assert_eq!(c.step, Step::Review, "the clutch is not asked here");
        let f = &c.found;
        assert_eq!(f.pedal_device.as_deref(), Some("PurrPRO FORMULA PEDALS"));
        assert_eq!(f.pedals[0], Some(Axis { axis: 2, released: -1.0, pressed: 1.0 }));
        let brake = f.pedals[1].unwrap();
        assert_eq!(brake.axis, 5);
        assert!((brake.pressed - 0.4).abs() < 1e-9);
        assert_eq!(f.pedals[2..], [None, None, None]);
        assert!((brake.read(&[0.0, 0.0, 0.0, 0.0, 0.0, -0.3, 0.0, 0.0]) - 0.5).abs() < 1e-9);

        let text = c.write_into(Some(CONFIG)).unwrap();
        assert!(text.contains("pedal_device = \"PurrPRO FORMULA PEDALS\"\n"), "{text}");
        assert!(text.contains("[throttle]\naxis = 2\nreleased = -1.0\npressed = 1.0\n"), "{text}");
        assert!(text.contains("[brake]\naxis = 5\nreleased = -1.0\npressed = 0.4\n"), "{text}");
        assert!(text.contains("[clutch]\naxis = 3\nreleased = 1.0\npressed = -1.0\n"), "the clutch is left as it was: {text}");
        assert!(text.contains("ffb_gain = 0.5 # mine\n") && text.contains("[buttons]\nupshift = 12\n"));
        let info = ControlsInfo::from_toml(&text);
        assert_eq!(info.pedal(Pedal::Throttle), f.pedals[0]);
        assert!(info.clutch);
        assert_eq!(c.pedals_live().iter().map(|l| l.0).collect::<Vec<_>>(), [Pedal::Throttle, Pedal::Brake]);
    }

    const PEDALS_SET: &str = "pedal_device = \"PurrPRO\"\n\
\n\
[throttle]\n\
axis = 2\n\
released = -1.0\n\
pressed = 1.0\n\
\n\
[brake]\n\
axis = 5\n\
released = -1.0\n\
pressed = 1.0\n\
\n\
[clutch_paddle]\n\
axis = 3\n\
released = 0.0\n\
pressed = 1.0\n";

    fn clutch(rig: &mut Rig, config: &str) -> Calibration {
        let mut c = Calibration::new(Kind::Clutch, "SIMAGIC", 4).seeded(&ControlsInfo::from_toml(config));
        rig.run(&mut c, 0.1);
        c
    }

    #[test]
    fn the_clutch_starts_with_a_choice_set_to_the_one_in_use() {
        let mut rig = Rig::new();
        let mut c = clutch(&mut rig, PEDALS_SET);
        assert_eq!((c.step, c.choice, c.progress()), (Step::Choose, ClutchChoice::Paddles, (1, 5)));
        c.input(Input::Up);
        assert_eq!((c.choice, c.progress()), (ClutchChoice::Pedal, (1, 4)));
        c.input(Input::Up);
        assert_eq!((c.choice, c.progress()), (ClutchChoice::Automatic, (1, 2)));
        assert!(!c.complete());
        c.input(Input::Select);
        assert_eq!((c.step, c.chosen), (Step::Review, Some(ClutchChoice::Automatic)));
        assert_eq!(c.summary(&ControlsInfo::default()), [("Clutch".to_string(), "None: automatic".to_string())]);
        let text = c.write_into(Some(PEDALS_SET)).unwrap();
        assert!(!text.contains("clutch") && text.contains("[brake]\naxis = 5\n"), "{text}");
        assert_eq!(ControlsInfo::from_toml(&text).clutch_text(), "automatic");
        assert_eq!(c.input(Input::Select), Reply::Save);
    }

    #[test]
    fn a_foot_clutch_needs_the_pedals_and_is_found_on_their_device_on_a_free_axis() {
        let mut rig = Rig::new();
        let mut c = clutch(&mut rig, "wheel_device = \"SIMAGIC\"\n");
        assert_eq!(c.choice, ClutchChoice::Automatic);
        c.input(Input::Down);
        c.input(Input::Select);
        assert_eq!(c.step, Step::Choose);
        assert!(c.note.as_deref().unwrap().contains("pedals first"));

        let mut c = clutch(&mut rig, PEDALS_SET);
        c.input(Input::Up);
        c.input(Input::Select);
        assert_eq!(c.step, Step::Rest);
        rig.run(&mut c, 0.3);
        c.input(Input::Select);
        assert_eq!(c.step, Step::Pedal(Pedal::Clutch));
        rig.press(&mut c, 2, 1.0);
        assert_eq!(c.pedal_candidate(), None, "the throttle's axis is taken");
        rig.shifter.axes[1] = 0.9;
        rig.run(&mut c, 0.1);
        assert_eq!(c.pedal_candidate(), None, "only the pedal set");
        c.input(Input::Select);
        assert_eq!(c.step, Step::Pedal(Pedal::Clutch), "a foot clutch is not skipped");
        rig.press(&mut c, 4, 1.0);
        c.input(Input::Select);
        assert_eq!(c.step, Step::Review);
        assert_eq!(c.found.pedals[2], Some(Axis { axis: 4, released: -1.0, pressed: 1.0 }));
        assert_eq!(c.pedals_live().iter().map(|l| l.0).collect::<Vec<_>>(), [Pedal::Clutch]);
        let summary = c.summary(&ControlsInfo::default());
        assert_eq!(summary[..2], [("Clutch".to_string(), "Foot pedal".to_string()), ("Device".to_string(), "PurrPRO FORMULA PEDALS".to_string())]);
        let text = c.write_into(Some(PEDALS_SET)).unwrap();
        assert!(text.contains("[clutch]\naxis = 4\nreleased = -1.0\npressed = 1.0\n"), "{text}");
        assert!(!text.contains("clutch_paddle"), "the paddle goes: {text}");
        assert!(text.contains("pedal_device = \"PurrPRO\"\n") && text.contains("[throttle]\naxis = 2\n"));
        assert_eq!(ControlsInfo::from_toml(&text).clutch_text(), "pedal");
    }

    fn pull(rig: &mut Rig, c: &mut Calibration, axis: usize, to: f64) {
        let rest = rig.wheel.axes[axis];
        for k in 1..=10 {
            rig.wheel.axes[axis] = rest + (to - rest) * f64::from(k) / 10.0;
            rig.run(c, 0.02);
        }
        rig.wheel.axes[axis] = rest;
        rig.run(c, 0.1);
    }

    #[test]
    fn clutch_paddles_are_found_on_the_rim_master_then_bite() {
        let mut rig = Rig::new();
        rig.wheel.axes[3] = -1.0;
        rig.wheel.axes[4] = -1.0;
        let mut c = clutch(&mut rig, CONFIG);
        assert_eq!(c.choice, ClutchChoice::Pedal);
        c.input(Input::Down);
        c.input(Input::Select);
        assert_eq!((c.step, c.prompt().0.as_str()), (Step::Rest, "Hands off"));
        rig.run(&mut c, 0.3);
        c.input(Input::Select);
        assert_eq!(c.step, Step::Pedal(Pedal::ClutchPaddle));
        c.input(Input::Select);
        assert_eq!(c.step, Step::Pedal(Pedal::ClutchPaddle), "a chosen paddle is not skipped");
        rig.press(&mut c, 4, 1.0);
        assert_eq!(c.pedal_candidate(), None, "a pedal is not a paddle");
        rig.wheel.axes[0] = 0.5;
        rig.run(&mut c, 0.1);
        assert_eq!(c.pedal_candidate(), None, "nor is the steering");
        rig.wheel.axes[0] = 0.0;
        pull(&mut rig, &mut c, 3, 1.0);
        assert_eq!(c.pedal_candidate().map(|(d, a)| (d, a.axis)), Some(("SIMAGIC Alpha EVO".to_string(), 3)));
        c.input(Input::Select);
        assert_eq!(c.step, Step::Pedal(Pedal::BitePaddle));
        pull(&mut rig, &mut c, 3, 1.0);
        assert_eq!(c.pedal_candidate(), None, "the master paddle is taken");
        pull(&mut rig, &mut c, 4, 1.0);
        c.input(Input::Select);
        assert_eq!(c.step, Step::Review);
        let f = c.found.clone();
        assert_eq!(f.pedals[3], Some(Axis { axis: 3, released: -1.0, pressed: 1.0 }));
        assert_eq!(f.pedals[4], Some(Axis { axis: 4, released: -1.0, pressed: 1.0 }));
        rig.wheel.axes[4] = 0.0;
        rig.run(&mut c, 0.05);
        let live = c.pedals_live();
        assert_eq!(live.iter().map(|l| l.0).collect::<Vec<_>>(), [Pedal::ClutchPaddle, Pedal::BitePaddle]);
        assert!((live[1].1 - 0.5).abs() < 1e-9, "the bite paddle read off the rim: {live:?}");
        let summary = c.summary(&ControlsInfo::default());
        assert_eq!(summary[..2], [("Clutch".to_string(), "Paddles on the wheel".to_string()), ("Device".to_string(), "SIMAGIC Alpha EVO".to_string())]);
        assert_eq!(summary[2].0, "Clutch paddle");

        let text = c.write_into(Some(CONFIG)).unwrap();
        assert!(!text.contains("[clutch]\n"), "the old clutch pedal goes: {text}");
        assert!(text.contains("pedal_device = \"old pedals\"\n") && text.contains("[throttle]\naxis = 1\n"), "the pedals stay: {text}");
        assert!(text.contains("[clutch_paddle]\naxis = 3\nreleased = -1.0\npressed = 1.0\n"), "{text}");
        assert!(text.contains("[clutch_bite]\naxis = 4\nreleased = -1.0\npressed = 1.0\n"), "{text}");
        let info = ControlsInfo::from_toml(&text);
        assert_eq!((info.clutch_text(), info.clutch_paddles), ("two paddles", 2));
        assert_eq!(info.pedal(Pedal::BitePaddle), f.pedals[4]);

        let mut one = clutch(&mut rig, &text);
        assert_eq!(one.choice, ClutchChoice::Paddles);
        one.input(Input::Select);
        rig.run(&mut one, 0.3);
        one.input(Input::Select);
        pull(&mut rig, &mut one, 4, 1.0);
        one.input(Input::Select);
        one.input(Input::Select);
        assert_eq!((one.step, one.note.as_deref()), (Step::Review, Some("One clutch paddle")));
        let back = one.write_into(Some(&text)).unwrap();
        assert!(back.contains("[clutch_paddle]\naxis = 4\n") && !back.contains("clutch_bite"), "{back}");
    }

    #[test]
    fn paddles_need_the_wheel_connected() {
        let mut rig = Rig::new();
        let mut c = Calibration::new(Kind::Clutch, "Fanatec", 4).seeded(&ControlsInfo::from_toml(PEDALS_SET));
        rig.run(&mut c, 0.1);
        c.input(Input::Select);
        assert_eq!(c.step, Step::Choose);
        assert!(c.note.as_deref().unwrap().contains("Fanatec"));
    }

    #[test]
    fn the_wheel_is_the_device_whose_steering_turns() {
        let mut rig = Rig::new();
        let mut c = Calibration::new(Kind::Wheel, "", 4);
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
        rig.wheel.buttons = 1 << 3;
        let mut c = Calibration::new(Kind::Buttons, "SIMAGIC", 4);
        assert!(c.listens_to_buttons());
        rig.run(&mut c, 0.3);
        assert_eq!(c.step, Step::Button(0), "a held button is not a press");
        rig.wheel.buttons = 0;
        rig.tap(&mut c, |r| &mut r.shifter, 2);
        assert_eq!(c.step, Step::Button(0));
        rig.tap(&mut c, |r| &mut r.wheel, 40);
        assert_eq!(c.step, Step::Button(1));
        rig.tap(&mut c, |r| &mut r.wheel, 40);
        assert_eq!(c.step, Step::Button(1));
        assert!(c.note.as_deref().unwrap().contains("already"));
        rig.tap(&mut c, |r| &mut r.wheel, 41);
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
        rig.tap(&mut c, |r| &mut r.shifter, 0);
        rig.tap(&mut c, |r| &mut r.wheel, 12);
        assert_eq!(c.step, Step::Gear(2));
        for b in 1..4 {
            rig.tap(&mut c, |r| &mut r.shifter, b);
        }
        c.input(Input::Select);
        assert_eq!(c.step, Step::Gear(0));
        rig.tap(&mut c, |r| &mut r.shifter, 6);
        assert_eq!(c.step, Step::Review);
        let text = c.write_into(Some(CONFIG)).unwrap();
        assert!(text.contains("[shifter]\ndevice = \"SHIFTER H\"\ngears = [0, 1, 2, 3]\nreverse = 6\n"), "{text}");
        assert!(ControlsInfo::from_toml(&text).shifter);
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
        let info = ControlsInfo::from_toml(NEW_CONFIG);
        assert_eq!((info.wheel.as_deref(), info.base_max_torque_nm), (Some("SIMAGIC"), Some(12.0)));
        assert_eq!(float(-1.0), "-1.0");
        assert_eq!(float(0.123_456_7), "0.12346");
        assert_eq!(float(-0.0), "0.0");
    }
}
