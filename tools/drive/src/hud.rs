//! On-screen HUD: speed, gear, rpm, driver inputs, force-feedback level and
//! clipping, lap and sector times, lap validity; in a race (APE-38) the
//! position, lap, gaps ahead and behind, a standings tower and markers for
//! a car alongside; the brakes (APE-238: calipers, pads, pedal travel and
//! a boiling warning); a road car's driver aids (APE-264: ABS, traction
//! control and ESC lamps, over the brakes). Laid out in pixels on the
//! centre screen (laps top left, the race top right, the standings under
//! the laps, car and inputs bottom right, the brakes and the aids over
//! them; `Layout`),
//! scaled with its height (designed at 1080 px). Drawn like the front end
//! (`menu::draw`): the vector font (`apex_render::font`), dark glass panels
//! with soft corners, the menus' greys and accent.

use crate::menu::draw::{ACCENT, INK, PANEL, PANEL_EDGE, RULE, SOFT};
use crate::autopilot::Flag;
use crate::race::{Gap, Phase, RaceView, RESULT_ROWS, TOWER_ROWS, WARNINGS};
use crate::scene::shift_light_rpm;
use apex_render::Overlay;
use apex_render::font::{self, TextStyle};
use apex_vehicle::DriverAids;

/// What the HUD shows, filled by the physics thread.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct HudData {
    pub speed_kmh: f64,
    /// 0 = neutral, negative = reverse.
    pub gear: i32,
    pub rpm: f64,
    pub rev_limit: f64,
    pub stalled: bool,
    /// The starter motor is cranking.
    pub cranking: bool,
    pub grinding: bool,
    /// H-pattern: the dogs bounced out and the lever is still in that
    /// slot, the box in neutral (APE-230).
    pub knocked_out: bool,
    /// Pedals, 0 released .. 1 pressed. No clutch = automatic clutch.
    pub throttle: f64,
    pub brake: f64,
    pub clutch: Option<f64>,
    /// Steering wheel angle, + = left (ISO) [deg], and the car's lock [deg].
    pub steering_deg: f64,
    pub steering_lock_deg: f64,
    /// None when no force feedback runs (preview without a config).
    pub ffb: Option<FfbMeter>,
    pub lap: LapInfo,
    /// In a race (APE-37): where it stands, the lights.
    pub race: Option<crate::race::RaceView>,
    /// The session is paused (APE-42).
    pub paused: bool,
    /// Fuel left [l] (APE-189); None when the car carries none.
    pub fuel_l: Option<f64>,
    /// The brakes (APE-238); None for constant-friction brakes.
    pub brakes: Option<BrakeHud>,
    /// The driver aids (APE-264); None for a car without them.
    pub aids: Option<AidsHud>,
}

/// A road car's driver aids as the HUD shows them (APE-264): a lamp for
/// each the car has, grey while it waits, amber while it acts (as a dash's
/// ESC lamp flashes), and marked OFF when the driver has switched it off.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct AidsHud {
    pub fitted: DriverAids,
    pub on: DriverAids,
    /// What acts this step: ABS on any wheel, traction control, ESC.
    pub acting: DriverAids,
}

impl AidsHud {
    /// Each lamp the car has, left to right: its name, whether it is on and
    /// whether it acts.
    pub fn lamps(&self) -> Vec<(&'static str, bool, bool)> {
        let (f, on, a) = (self.fitted, self.on, self.acting);
        [("ABS", f.abs, on.abs, a.abs), ("TC", f.tc, on.tc, a.tc), ("ESC", f.esc, on.esc, a.esc)]
            .into_iter()
            .filter(|l| l.1)
            .map(|(name, _, on, acting)| (name, on, on && acting))
            .collect()
    }
}

/// The brakes as the HUD shows them (APE-238), front then rear: what a
/// driver would want before the pedal goes long.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BrakeHud {
    /// The hotter caliper of the axle [degC].
    pub caliper_c: [f64; 2],
    /// The fluid's boiling point [degC]; None without the fluid modelled.
    pub boiling_c: Option<f64>,
    /// Vapour in the axle's calipers [cm^3].
    pub vapour_cm3: [f64; 2],
    /// The pedal's travel, share of the master cylinder's stroke: the
    /// longer axle's (1: on the floor).
    pub pedal_travel: f64,
    /// Friction material on the axle's thinner pad, and on a new one
    /// [mm]; None without pad wear.
    pub pad_mm: Option<[f64; 2]>,
    pub pad_new_mm: [f64; 2],
}

/// How far under the boiling point a caliper shows amber [K].
pub const CALIPER_WARNING_K: f64 = 25.0;
/// Vapour that counts as boiling [cm^3]: well under what lengthens the
/// pedal noticeably.
pub const BOILING_CM3: f64 = 0.05;
/// Pads at or under this share of new show amber, and red at
/// [`PAD_GONE_MM`].
pub const PAD_LOW: f64 = 0.25;
pub const PAD_GONE_MM: f64 = 1.0;

impl BrakeHud {
    /// The warning to show, most urgent first: the pedal on the floor,
    /// the fluid boiling, a caliper near boiling, pads nearly gone.
    pub fn warning(&self) -> Option<(&'static str, [f32; 4])> {
        let pads = self.pad_mm.unwrap_or([f64::INFINITY; 2]);
        if self.pedal_travel >= 0.999 {
            Some(("PEDAL ON THE FLOOR", RED))
        } else if self.vapour_cm3.iter().any(|&v| v >= BOILING_CM3) {
            Some(("FLUID BOILING", RED))
        } else if self.caliper_hot().iter().any(|&h| h) {
            Some(("CALIPERS HOT", AMBER))
        } else if pads.iter().any(|&p| p <= PAD_GONE_MM) {
            Some(("PADS WORN THROUGH", RED))
        } else if pads.iter().zip(self.pad_new_mm).any(|(&p, n)| p <= PAD_LOW * n) {
            Some(("PADS LOW", AMBER))
        } else {
            None
        }
    }

    /// Each axle's caliper within [`CALIPER_WARNING_K`] of boiling.
    fn caliper_hot(&self) -> [bool; 2] {
        self.caliper_c.map(|c| self.boiling_c.is_some_and(|b| c >= b - CALIPER_WARNING_K))
    }
}

/// Force-feedback command against the FFB thread's full scale (a command
/// of 1, which the thread scales to `max_output`).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FfbMeter {
    /// |rack torque command| as a fraction of the FFB thread's full scale:
    /// the policy sends `target.clamp(-1, 1) * max_output`, so the output
    /// reaches the cap at 1 and above 1 is clipped.
    pub level: f64,
    /// Clipped now or within the last `ClipMeter::HOLD` seconds.
    pub clipping: bool,
    /// Share of the recent time spent clipped (10 s average), 0..1.
    pub clip_share: f64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LapInfo {
    /// The lap being driven (1 = first timed lap); 0 before the first line
    /// crossing.
    pub number: usize,
    pub current: Option<f64>,
    pub last: Option<f64>,
    pub best: Option<f64>,
    /// The lap in progress is invalid (track limits).
    pub invalid: bool,
    pub sectors: [SectorInfo; 3],
}

/// One sector time on the lap panel.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SectorInfo {
    pub time: Option<f64>,
    /// From the lap in progress (else the last lap's, shown dimmed).
    pub this_lap: bool,
    /// Personal best (valid laps only).
    pub best: bool,
}

/// Tracks force-feedback clipping for the HUD: a short clip is held on
/// screen long enough to see, and the share of time clipped is averaged.
#[derive(Debug, Clone, Default)]
pub struct ClipMeter {
    since_clip: Option<f64>,
    share: f64,
}

impl ClipMeter {
    /// How long a clip stays on screen [s].
    pub const HOLD: f64 = 0.5;
    /// Averaging time of the clipped share [s].
    pub const AVERAGE: f64 = 10.0;

    pub fn new() -> Self {
        Self::default()
    }

    /// Feed one physics step: the device command as sent to
    /// `ForceFeedback::set_torque` (signed). The FFB thread scales it by
    /// `max_output` after clamping it to -1..=1, so it clips above 1 whatever
    /// the cap is.
    pub fn update(&mut self, command: f64, dt: f64) -> FfbMeter {
        let level = if command.is_finite() { command.abs() } else { 0.0 };
        let clipped = level > 1.0;
        self.since_clip = if clipped { Some(0.0) } else { self.since_clip.map(|t| t + dt) };
        let a = (dt / Self::AVERAGE).min(1.0);
        self.share += a * (f64::from(u8::from(clipped)) - self.share);
        FfbMeter { level, clipping: self.since_clip.is_some_and(|t| t <= Self::HOLD), clip_share: self.share }
    }
}

/// Lap time as m:ss.mmm, or dashes when there is none.
pub fn lap_text(t: Option<f64>) -> String {
    match t {
        Some(t) => {
            let ms = (t * 1000.0).round() as u64;
            format!("{}:{:02}.{:03}", ms / 60_000, ms / 1000 % 60, ms % 1000)
        }
        None => "-:--.---".to_string(),
    }
}

/// Sector time as ss.mmm (m:ss.mmm from a minute), or dashes.
pub fn sector_text(t: Option<f64>) -> String {
    match t {
        Some(t) if t < 59.9995 => format!("{t:.3}"),
        Some(_) => lap_text(t),
        None => "--.---".to_string(),
    }
}

fn gear_text(gear: i32) -> String {
    match gear {
        0 => "N".into(),
        g if g < 0 => "R".into(),
        g => g.to_string(),
    }
}

/// Personal best (sector), the rev bar below the shift lights, throttle.
pub const GREEN: [f32; 4] = [0.05, 0.65, 0.08, 1.0];
/// The rev bar from the fourth shift light.
pub const YELLOW: [f32; 4] = [0.9, 0.6, 0.0, 1.0];
/// Invalid lap, stall, the rev bar at the limiter, brake, clipping.
pub const RED: [f32; 4] = [0.85, 0.03, 0.02, 1.0];
const BLUE: [f32; 4] = [0.08, 0.25, 0.9, 1.0];
/// The force-feedback meter: kept apart from the red it turns when
/// clipping.
const AMBER: [f32; 4] = [0.8, 0.45, 0.03, 1.0];
/// The empty part of a bar: darker than the panel, so a coloured fill
/// stands out and an empty bar reads as empty; a faint edge shows its
/// extent.
const TRACK: [f32; 4] = [0.0, 0.0, 0.0, 0.6];
const TRACK_EDGE: [f32; 4] = [1.0, 1.0, 1.0, 0.16];

/// A bar's empty track, corner radius `r`.
fn track(o: &mut Overlay, [x, y, w, h]: Rect, r: f32) {
    o.round_rect(x, y, w, h, r, TRACK);
    o.round_rect_outline(x, y, w, h, r, 1.0, TRACK_EDGE);
}

/// A box in window pixels: x, y, width, height.
pub type Rect = [f32; 4];

/// Where the HUD's parts go on its screen [px]: laps top left, the car
/// and the inputs bottom right. Worked out on a 1080 px tall screen and
/// scaled with the height (`k`), so it is the same on one screen and on
/// the centre of three.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Layout {
    /// Pixels per reference pixel.
    pub k: f32,
    /// The lap panel (lap, time, last, best, then the sectors).
    pub lap: Rect,
    /// The car panel.
    pub car: Rect,
    /// The rev bar's track.
    pub rev: Rect,
    /// The steering bar's track.
    pub steering: Rect,
    /// The pedal bars' tracks (clutch, brake, throttle) and the force
    /// feedback meter's.
    pub bars: [Rect; 4],
    /// Where the gear and the speed are drawn (the box their capitals fill).
    pub gear: Rect,
    pub speed: Rect,
    /// In a race: its panel (position, lap, gaps), the standings tower at
    /// its tallest, and the markers for a car alongside, left and right.
    pub race: Rect,
    pub tower: Rect,
    pub alongside: [Rect; 2],
    /// The results screen (APE-39), centred, at its tallest.
    pub results: Rect,
    /// Flags and penalties (APE-40): a banner top centre.
    pub banner: Rect,
    /// The brakes' panel (APE-238), over the car panel, and its pedal
    /// travel bar.
    pub brakes: Rect,
    pub pedal_travel: Rect,
    /// The aids' lamps (APE-264): over the brakes' panel, or over the car
    /// panel for a car without one.
    pub aids: Rect,
    pub aids_alone: Rect,
}

/// The results screen: its title and its rows, and its width
/// [reference px].
const RESULTS_HEAD: f32 = 74.0;
const RESULTS_ROW: f32 = 24.0;
const RESULTS_WIDTH: f32 = 720.0;

/// The standings tower: its title and its rows [reference px].
const TOWER_HEAD: f32 = 46.0;
const TOWER_ROW: f32 = 26.0;

impl Layout {
    /// The HUD on the screen region starting at pixel column `x0`, `width`
    /// x `height` pixels.
    pub fn new(x0: f32, width: f32, height: f32) -> Self {
        let k = (height / 1080.0).max(0.4);
        let at = |o: [f32; 2], r: Rect| -> Rect { [o[0] + r[0] * k, o[1] + r[1] * k, r[2] * k, r[3] * k] };
        let lap = [x0 + 30.0 * k, 30.0 * k, 340.0 * k, 240.0 * k];
        let [cw, ch] = [520.0 * k, 200.0 * k];
        let car = [x0 + width - cw - 30.0 * k, height - ch - 30.0 * k, cw, ch];
        let brakes = [car[0], car[1] - (BRAKES_HEIGHT + 16.0) * k, cw, BRAKES_HEIGHT * k];
        let above = |r: Rect| [r[0], r[1] - (AIDS_HEIGHT + 16.0) * k, r[2], AIDS_HEIGHT * k];
        let o = [car[0], car[1]];
        let bar = |x: f32, w: f32| at(o, [x, 62.0, w, 104.0]);
        Self {
            k,
            lap,
            car,
            rev: at(o, [20.0, 18.0, 480.0, 12.0]),
            steering: at(o, [130.0, 174.0, 170.0, 8.0]),
            bars: [bar(330.0, 26.0), bar(370.0, 26.0), bar(410.0, 26.0), bar(460.0, 40.0)],
            gear: at(o, [24.0, 76.0, 84.0, GEAR_SIZE]),
            speed: at(o, [130.0, 76.0, 170.0, SPEED_SIZE]),
            race: [x0 + width - 390.0 * k, 30.0 * k, 360.0 * k, 206.0 * k],
            tower: [lap[0], lap[1] + lap[3] + 20.0 * k, lap[2], (TOWER_HEAD + TOWER_ROWS as f32 * TOWER_ROW + 12.0) * k],
            alongside: [-1.0, 1.0].map(|side: f32| [x0 + 0.5 * width + side * 330.0 * k - 6.0 * k, 0.5 * height - 90.0 * k, 12.0 * k, 180.0 * k]),
            banner: [x0 + 0.5 * width - 320.0 * k, 30.0 * k, 640.0 * k, 44.0 * k],
            pedal_travel: [brakes[0] + 20.0 * k, brakes[1] + 94.0 * k, brakes[2] - 40.0 * k, 6.0 * k],
            aids: above(brakes),
            aids_alone: above(car),
            brakes,
            results: {
                let h = (RESULTS_HEAD + RESULT_ROWS as f32 * RESULTS_ROW + 16.0) * k;
                [x0 + 0.5 * width - 0.5 * RESULTS_WIDTH * k, 0.5 * height - 0.5 * h, RESULTS_WIDTH * k, h]
            },
        }
    }
}

/// The brakes' panel's height [reference px] (as wide as the car panel),
/// each axle's block's width, and where in it the caliper's and the
/// pad's columns end.
const BRAKES_HEIGHT: f32 = 114.0;
const BRAKE_BLOCK: f32 = 255.0;
const BRAKE_CALIPER: f32 = 172.0;
const BRAKE_PAD: f32 = 245.0;

/// The aids' panel's height [reference px] (as wide as the car panel).
const AIDS_HEIGHT: f32 = 40.0;

/// Capital heights of the gear and the speed [reference px].
const GEAR_SIZE: f32 = 84.0;
const SPEED_SIZE: f32 = 52.0;

/// Text styles at scale `k`: small spaced capitals for labels (the
/// menus' kicker), and numbers.
fn label(k: f32) -> TextStyle {
    TextStyle::new(11.5 * k).weight(0.13).spaced(0.32)
}

fn number(size: f32, k: f32) -> TextStyle {
    TextStyle::new(size * k).weight(0.12)
}

/// A bar filled `v` (0..1) of its track from the bottom up.
fn vbar(o: &mut Overlay, [x, y, w, h]: Rect, v: f64, color: [f32; 4]) {
    let r = 0.25 * w;
    track(o, [x, y, w, h], r);
    let f = v.clamp(0.0, 1.0) as f32 * h;
    o.round_rect(x, y + h - f, w, f, r, color);
}

/// A panel as the menus draw them: dark glass, soft corners, a faint edge.
fn panel(o: &mut Overlay, [x, y, w, h]: Rect, k: f32) {
    o.round_rect(x, y, w, h, 14.0 * k, PANEL);
    o.round_rect_outline(x, y, w, h, 14.0 * k, k.max(1.0), PANEL_EDGE);
}

/// Draw the HUD into the screen region starting at pixel column `x0`,
/// `width` x `height` pixels (the centre screen on a triple setup), in the
/// front end's vector font and panels.
pub fn build(o: &mut Overlay, d: &HudData, x0: f32, width: f32, height: f32) {
    let l = Layout::new(x0, width, height);
    let k = l.k;
    lap_panel(o, d, &l);
    if d.paused {
        let [x, y, w, h] = l.banner;
        let y = y + h + 16.0 * k;
        o.round_rect(x, y, w, h, 10.0 * k, PANEL);
        o.round_rect_outline(x, y, w, h, 10.0 * k, k.max(1.0), PANEL_EDGE);
        font::draw_text_centred(o, x + 0.5 * w, y + 0.5 * h - 0.5 * BANNER_SIZE * k, TextStyle::new(BANNER_SIZE * k).weight(0.15).spaced(0.2), "PAUSED: P TO GO ON, F5 TO RESTART", INK);
    }
    if let Some(r) = &d.race {
        race_panel(o, r, &l);
        tower(o, r, &l);
        banner(o, r, &l);
        // Finished: the results; else whoever is alongside.
        if r.standing.finished {
            results(o, r, &l);
        } else {
            for (on, at) in r.alongside.iter().zip(l.alongside) {
                if *on {
                    o.round_rect(at[0], at[1], at[2], at[3], 0.5 * at[2], AMBER);
                }
            }
        }
    }

    if let Some(b) = &d.brakes {
        brake_panel(o, b, &l);
    }
    if let Some(a) = &d.aids {
        aids_panel(o, a, if d.brakes.is_some() { l.aids } else { l.aids_alone }, k);
    }

    // The car panel, bottom right (clear of the car's own dash and nose).
    panel(o, l.car, k);
    let [x, y, w, _] = l.car;

    // Rev bar across the top: green, yellow near the shift point, red at
    // the limiter (the same bands as the dash lights).
    let [bx, by, bw, bh] = l.rev;
    track(o, l.rev, 0.5 * bh);
    let limit = d.rev_limit.max(1.0);
    let fill = (d.rpm / limit).clamp(0.0, 1.0) as f32;
    let rev_color = if d.rpm >= shift_light_rpm(limit, 7) {
        RED
    } else if d.rpm >= shift_light_rpm(limit, 4) {
        YELLOW
    } else {
        GREEN
    };
    o.round_rect(bx, by, bw * fill, bh, 0.5 * bh, rev_color);
    let rpm_style = number(15.0, k);
    let tw = font::draw_text(o, bx, y + 38.0 * k, rpm_style, &format!("{:.0}", d.rpm), INK);
    font::draw_text(o, bx + tw + 8.0 * k, y + 38.0 * k + (15.0 - 11.5) * k, label(k), "RPM", SOFT);
    // Fuel left, mid-row: red once dry.
    if let Some(litres) = d.fuel_l {
        let fx = x + 190.0 * k;
        let fw = font::draw_text(o, fx, y + 38.0 * k, rpm_style, &format!("{litres:.1}"), if litres > 0.0 { INK } else { RED });
        font::draw_text(o, fx + fw + 8.0 * k, y + 38.0 * k + (15.0 - 11.5) * k, label(k), "L FUEL", SOFT);
    }

    // Gear (large) and speed.
    let gear_color = if d.stalled || d.grinding || d.knocked_out { RED } else { INK };
    let [gx, gy, gw, _] = l.gear;
    font::draw_text_centred(o, gx + 0.5 * gw, gy, TextStyle::new(GEAR_SIZE * k).weight(0.16), &gear_text(d.gear), gear_color);
    let [sx, sy, sw, sh] = l.speed;
    let speed = format!("{:.0}", d.speed_kmh.abs());
    font::draw_text_right(o, sx + sw, sy, TextStyle::new(SPEED_SIZE * k).weight(0.13), &speed, INK);
    font::draw_text_right(o, sx + sw, sy + sh + 14.0 * k, label(k), "KM/H", SOFT);
    let status = if d.cranking {
        Some(("CRANK", YELLOW))
    } else if d.stalled || d.grinding {
        Some((if d.stalled { "STALL" } else { "GRIND" }, RED))
    } else if d.knocked_out {
        // The dogs bounced out: back through neutral to try again.
        Some(("OUT", RED))
    } else {
        None
    };
    if let Some((text, color)) = status {
        font::draw_text_centred(o, gx + 0.5 * gw, y + 176.0 * k, label(k), text, color);
    }

    // Steering: a bar from the centre towards the side the wheel is turned,
    // full at the car's lock, and the centre marked in the accent.
    let [tx, ty, tw, th] = l.steering;
    track(o, l.steering, 0.5 * th);
    let lock = d.steering_lock_deg.max(1.0);
    let s = (d.steering_deg / lock).clamp(-1.0, 1.0) as f32 * 0.5 * tw;
    let centre = tx + 0.5 * tw;
    // + is left: the bar grows to the left of centre.
    let (from, len) = if s > 0.0 { (centre - s, s) } else { (centre, -s) };
    o.round_rect(from, ty, len, th, 0.5 * th, INK);
    o.round_rect(centre - 1.5 * k, ty - 4.0 * k, 3.0 * k, th + 8.0 * k, 1.5 * k, ACCENT);

    // Pedal bars: clutch (A: automatic), brake, throttle, then force
    // feedback, each labelled under it.
    let label_y = y + 176.0 * k;
    let bar = |o: &mut Overlay, r: Rect, v: f64, color: [f32; 4], text: &str, text_color: [f32; 4]| {
        vbar(o, r, v, color);
        font::draw_text_centred(o, r[0] + 0.5 * r[2], label_y, label(k), text, text_color);
    };
    let (clutch, c) = match d.clutch {
        Some(c) => (c, "C"),
        None => (0.0, "A"),
    };
    bar(o, l.bars[0], clutch, BLUE, c, SOFT);
    bar(o, l.bars[1], d.brake, RED, "B", SOFT);
    bar(o, l.bars[2], d.throttle, GREEN, "T", SOFT);
    match d.ffb {
        Some(f) => {
            let (color, text) = if f.clipping { (RED, RED) } else { (AMBER, SOFT) };
            bar(o, l.bars[3], f.level, color, "FFB", text);
            if f.clip_share >= 0.0005 || f.clipping {
                let text = format!("CLIP {:.1}%", f.clip_share * 100.0);
                font::draw_text_right(o, x + w - 20.0 * k, y + 38.0 * k + 3.5 * k, label(k), &text, if f.clipping { RED } else { SOFT });
            }
        }
        None => bar(o, l.bars[3], 0.0, AMBER, "FFB", SOFT),
    }
}

/// The brakes (APE-238), over the car panel: the most urgent warning
/// (else BRAKES) and the pedal's travel; each axle's hotter caliper [degC]
/// (amber near the fluid's boiling point, red boiling) and thinner pad
/// [mm] (amber low, red worn through); the travel as a bar (amber with
/// vapour, red on the floor). Grey otherwise: nothing to look at until
/// something is wrong.
fn brake_panel(o: &mut Overlay, b: &BrakeHud, l: &Layout) {
    let k = l.k;
    panel(o, l.brakes, k);
    let [x, y, w, _] = l.brakes;
    let at = |dx: f32| x + dx * k;
    match b.warning() {
        Some((text, color)) => font::draw_text(o, at(20.0), y + 16.0 * k, label(k), text, color),
        None => font::draw_text(o, at(20.0), y + 16.0 * k, label(k), "BRAKES", SOFT),
    };
    font::draw_text_right(o, x + w - 20.0 * k, y + 16.0 * k, label(k), &format!("TRAVEL {:.0} %", b.pedal_travel * 100.0), SOFT);
    let value = number(17.0, k);
    let hot = b.caliper_hot();
    for (axle, name) in ["FRONT", "REAR"].into_iter().enumerate() {
        let dx = BRAKE_BLOCK * axle as f32;
        font::draw_text_right(o, at(BRAKE_CALIPER + dx), y + 42.0 * k, label(k), "CAL", SOFT);
        font::draw_text_right(o, at(BRAKE_PAD + dx), y + 42.0 * k, label(k), "PAD", SOFT);
        // The axle's name on the values' baseline.
        font::draw_text(o, at(20.0 + dx), y + (62.0 + 17.0 - 11.5) * k, label(k), name, SOFT);
        let cal_color = if b.vapour_cm3[axle] >= BOILING_CM3 {
            RED
        } else if hot[axle] {
            AMBER
        } else {
            INK
        };
        font::draw_text_right(o, at(BRAKE_CALIPER + dx), y + 62.0 * k, value, &format!("{:.0}", b.caliper_c[axle]), cal_color);
        let (pad, pad_color) = match b.pad_mm {
            Some(p) if p[axle] <= PAD_GONE_MM => (format!("{:.1}", p[axle]), RED),
            Some(p) if p[axle] <= PAD_LOW * b.pad_new_mm[axle] => (format!("{:.1}", p[axle]), AMBER),
            Some(p) => (format!("{:.1}", p[axle]), INK),
            None => ("-".into(), SOFT),
        };
        font::draw_text_right(o, at(BRAKE_PAD + dx), y + 62.0 * k, value, &pad, pad_color);
    }
    let [tx, ty, tw, th] = l.pedal_travel;
    track(o, l.pedal_travel, 0.5 * th);
    let fill = b.pedal_travel.clamp(0.0, 1.0) as f32 * tw;
    let color = if b.pedal_travel >= 0.999 {
        RED
    } else if b.vapour_cm3.iter().any(|&v| v >= BOILING_CM3) {
        AMBER
    } else {
        SOFT
    };
    o.round_rect(tx, ty, fill, th, 0.5 * th, color);
}

/// The aids' lamps (APE-264): AIDS on the left, then each lamp from the
/// right, grey waiting, amber acting, "OFF" when switched off.
fn aids_panel(o: &mut Overlay, a: &AidsHud, r: Rect, k: f32) {
    panel(o, r, k);
    let [x, y, w, h] = r;
    let baseline = y + 0.5 * h - 0.5 * 11.5 * k;
    font::draw_text(o, x + 20.0 * k, baseline, label(k), "AIDS", SOFT);
    let mut right = x + w - 20.0 * k;
    for (name, on, acting) in a.lamps().into_iter().rev() {
        let text = if on { name.to_string() } else { format!("{name} OFF") };
        let color = if acting { AMBER } else { SOFT };
        font::draw_text_right(o, right, baseline, label(k), &text, color);
        right -= font::text_width(&text, label(k)) + 26.0 * k;
    }
}

/// Lap, its time, the last and best laps, then the sectors: this lap's so
/// far (green when a personal best), the last lap's dimmed until replaced.
fn lap_panel(o: &mut Overlay, d: &HudData, l: &Layout) {
    let k = l.k;
    panel(o, l.lap, k);
    let [x, y, w, _] = l.lap;
    let (left, right) = (x + 22.0 * k, x + w - 22.0 * k);
    let lap = if d.lap.number == 0 { "LAP -".to_string() } else { format!("LAP {}", d.lap.number) };
    font::draw_text(o, left, y + 22.0 * k, label(k).weight(0.15), &lap, ACCENT);
    if d.lap.invalid {
        font::draw_text_right(o, right, y + 22.0 * k, label(k).weight(0.15), "INVALID", RED);
    }
    let value = number(24.0, k);
    for (i, (name, t)) in [("TIME", d.lap.current), ("LAST", d.lap.last), ("BEST", d.lap.best)].into_iter().enumerate() {
        let ry = y + (50.0 + 38.0 * i as f32) * k;
        font::draw_text(o, left, ry + 6.5 * k, label(k), name, SOFT);
        let color = if i == 0 && d.lap.invalid { RED } else { INK };
        font::draw_text_right(o, right, ry, value, &lap_text(t), color);
    }
    o.rect(left, y + 172.0 * k, right - left, k.max(1.0), RULE);
    let col = (right - left) / 3.0;
    for (i, s) in d.lap.sectors.iter().enumerate() {
        let sx = left + i as f32 * col;
        font::draw_text(o, sx, y + 188.0 * k, label(k), &format!("S{}", i + 1), SOFT);
        let color = match (s.this_lap, s.best) {
            (true, true) => GREEN,
            (true, false) => INK,
            (false, _) => SOFT,
        };
        font::draw_text(o, sx, y + 208.0 * k, number(SECTOR_SIZE, k), &sector_text(s.time), color);
    }
}

/// Capital height of the sector times [reference px].
const SECTOR_SIZE: f32 = 16.0;

/// The race, top right: where it is (the lights, racing, the last lap,
/// the flag), the position of the field, the lap of the race, the cars
/// ahead and behind and the time to them.
fn race_panel(o: &mut Overlay, r: &RaceView, l: &Layout) {
    let k = l.k;
    panel(o, l.race, k);
    let [x, y, w, _] = l.race;
    let (left, right) = (x + 22.0 * k, x + w - 22.0 * k);
    let st = &r.standing;
    let (title, color) = match r.phase {
        // A jump start is said for the first seconds of the race (the
        // results keep it).
        _ if r.jumped && r.time < r.go + JUMP_SHOWN => ("JUMP START", RED),
        Phase::Grid => ("GRID", ACCENT),
        Phase::Lights => ("LIGHTS", RED),
        _ if st.finished => ("FINISHED", GREEN),
        Phase::Racing if r.qualifying => ("QUALIFYING", ACCENT),
        _ if r.qualifying => ("LAST LAP", YELLOW),
        Phase::Chequered | Phase::Over => ("CHEQUERED FLAG", INK),
        Phase::Racing if st.lap == st.laps => ("FINAL LAP", YELLOW),
        Phase::Racing => ("RACE", ACCENT),
    };
    font::draw_text(o, left, y + 22.0 * k, label(k).weight(0.15), title, color);
    let big = number(POSITION_SIZE, k);
    let tw = font::draw_text(o, left, y + 48.0 * k, big, &format!("P{}", st.position), INK);
    font::draw_text(o, left + tw + 6.0 * k, y + (48.0 + POSITION_SIZE - 18.0) * k, number(18.0, k), &format!("/{}", st.cars), SOFT);
    let (name, value) = match r.remaining {
        Some(left) => ("TIME LEFT", format!("{}:{:02}", (left / 60.0).floor(), (left % 60.0).floor())),
        None => ("LAP", format!("{}/{}", st.lap.max(1), st.laps)),
    };
    font::draw_text(o, left, y + 112.0 * k, label(k), name, SOFT);
    font::draw_text_right(o, right, y + 108.0 * k, number(GAP_SIZE, k), &value, INK);
    o.rect(left, y + 138.0 * k, right - left, k.max(1.0), RULE);
    for (i, (name, other)) in [("AHEAD", st.ahead), ("BEHIND", st.behind)].into_iter().enumerate() {
        let ry = y + (152.0 + 26.0 * i as f32) * k;
        let Some((number_of, gap)) = other else { continue };
        font::draw_text(o, left, ry + 4.0 * k, label(k), &format!("{name} #{number_of}"), SOFT);
        let text = match gap {
            Gap::Time(t) if i == 0 => format!("-{t:.3}"),
            g => g.text(),
        };
        font::draw_text_right(o, right, ry, number(GAP_SIZE, k), &text, INK);
    }
}

/// The results screen, once you have finished: the classification (up to
/// [`RESULT_ROWS`] cars, you last if you would fall off), laps, the race
/// time or best lap, the gap to the winner or pole, the best lap; your
/// row lit.
fn results(o: &mut Overlay, r: &RaceView, l: &Layout) {
    let k = l.k;
    let n = r.results_len.min(RESULT_ROWS);
    let [x, _, w, full] = l.results;
    let h = (RESULTS_HEAD + n as f32 * RESULTS_ROW + 16.0) * k;
    let y = l.results[1] + 0.5 * (full - h);
    panel(o, [x, y, w, h], k);
    let (left, right) = (x + 22.0 * k, x + w - 22.0 * k);
    let title = if r.qualifying { "QUALIFYING RESULTS" } else { "RACE RESULTS" };
    font::draw_text(o, left, y + 22.0 * k, label(k).weight(0.15), title, ACCENT);
    // Columns: their right edges (the car number's left), from the left.
    let col = |c: f32| left + c * k;
    let heads: [(&str, f32); 5] = [("CAR", 56.0), ("LAPS", 190.0), (if r.qualifying { "BEST" } else { "TIME" }, 350.0), ("GAP", 500.0), (if r.qualifying { "FASTEST" } else { "BEST" }, 676.0)];
    for (i, (name, at)) in heads.into_iter().enumerate() {
        if i == 0 {
            font::draw_text(o, col(at), y + 50.0 * k, label(k), name, SOFT);
        } else {
            font::draw_text_right(o, col(at), y + 50.0 * k, label(k), name, SOFT);
        }
    }
    let style = number(GAP_SIZE, k);
    let time = |t: Option<f64>| t.map_or("--".to_string(), |t| lap_text(Some(t)));
    for (i, row) in r.results[..n].iter().enumerate() {
        let ry = y + (RESULTS_HEAD + i as f32 * RESULTS_ROW) * k;
        if row.me {
            o.round_rect(x + 10.0 * k, ry - 4.0 * k, w - 20.0 * k, (GAP_SIZE + 8.0) * k, 6.0 * k, ME);
        }
        let color = if row.me { INK } else { SOFT };
        font::draw_text_right(o, col(40.0), ry, style, &row.position.to_string(), color);
        font::draw_text(o, col(56.0), ry, style, &format!("#{}", row.number), INK);
        font::draw_text_right(o, col(190.0), ry, style, &row.laps.to_string(), color);
        let t = if row.finished || r.qualifying { time(row.time) } else { "RUNNING".into() };
        font::draw_text_right(o, col(350.0), ry, style, &t, INK);
        let gap = match row.gap {
            Gap::Leader => String::new(),
            g => g.text(),
        };
        font::draw_text_right(o, col(500.0), ry, style, &gap, color);
        let best = if row.jumped { "JUMP".to_string() } else { time(row.best) };
        font::draw_text_right(o, right, ry, style, &best, if row.jumped { RED } else { color });
    }
}

/// A penalty or a track-limits strike is shown this long [s].
const NOTICE: f64 = 5.0;

/// What the banner says now, its fill and its ink: a penalty just given,
/// a track-limits strike, else the flag shown to the car.
pub fn banner_text(r: &RaceView) -> Option<(String, [f32; 4], [f32; 4])> {
    const DARK: [f32; 4] = [0.02, 0.02, 0.02, 1.0];
    const WHITE: [f32; 4] = [1.0, 1.0, 1.0, 1.0];
    if r.time - r.last_penalty < NOTICE {
        return Some((format!("TIME PENALTY: +{:.0} S IN ALL", r.penalty), RED, WHITE));
    }
    if r.time - r.last_strike < NOTICE {
        return Some(if r.strikes >= WARNINGS {
            ("BLACK AND WHITE FLAG: TRACK LIMITS".into(), DARK, WHITE)
        } else {
            (format!("TRACK LIMITS: WARNING {} OF {}", r.strikes, WARNINGS - 1), DARK, WHITE)
        });
    }
    match r.flag {
        Flag::Yellow => Some(("YELLOW FLAG: NO OVERTAKING".into(), YELLOW, DARK)),
        Flag::Blue => Some(("BLUE FLAG: LET THE FASTER CAR BY".into(), BLUE, WHITE)),
        Flag::None => None,
    }
}

/// The banner, top centre, when there is something to say.
fn banner(o: &mut Overlay, r: &RaceView, l: &Layout) {
    let Some((text, fill, ink)) = banner_text(r) else { return };
    let k = l.k;
    let [x, y, w, h] = l.banner;
    o.round_rect(x, y, w, h, 10.0 * k, fill);
    o.round_rect_outline(x, y, w, h, 10.0 * k, k.max(1.0), PANEL_EDGE);
    font::draw_text_centred(o, x + 0.5 * w, y + 0.5 * h - 0.5 * BANNER_SIZE * k, TextStyle::new(BANNER_SIZE * k).weight(0.15).spaced(0.2), &text, ink);
}

/// The banner's capital height [reference px].
const BANNER_SIZE: f32 = 15.0;

/// "JUMP START" is shown this long after the lights went out [s].
const JUMP_SHOWN: f64 = 20.0;

/// Capital heights of the position and of the gaps [reference px].
const POSITION_SIZE: f32 = 44.0;
const GAP_SIZE: f32 = 16.0;

/// The standings under the laps: position, car number and the gap to the
/// leader, your row lit.
fn tower(o: &mut Overlay, r: &RaceView, l: &Layout) {
    let k = l.k;
    let n = r.tower_len.min(TOWER_ROWS);
    let [x, y, w, _] = l.tower;
    let h = (TOWER_HEAD + n as f32 * TOWER_ROW + 12.0) * k;
    panel(o, [x, y, w, h], k);
    let (left, right) = (x + 22.0 * k, x + w - 22.0 * k);
    font::draw_text(o, left, y + 22.0 * k, label(k).weight(0.15), "STANDINGS", ACCENT);
    let style = number(GAP_SIZE, k);
    for (i, row) in r.tower[..n].iter().enumerate() {
        let ry = y + (TOWER_HEAD + i as f32 * TOWER_ROW) * k;
        if row.me {
            o.round_rect(x + 10.0 * k, ry - 5.0 * k, w - 20.0 * k, (GAP_SIZE + 10.0) * k, 6.0 * k, ME);
        }
        // A break where rows are skipped (the top three, then yours).
        if i > 0 && row.position != r.tower[i - 1].position + 1 {
            o.rect(left, ry - 7.0 * k, right - left, k.max(1.0), RULE);
        }
        let color = if row.me { INK } else { SOFT };
        font::draw_text_right(o, left + 30.0 * k, ry, style, &row.position.to_string(), color);
        font::draw_text(o, left + 44.0 * k, ry, style, &format!("#{}", row.number), INK);
        let gap = if row.position == 1 { "LEADER".to_string() } else { row.gap.text() };
        font::draw_text_right(o, right, ry, style, &gap, if row.finished { GREEN } else { color });
    }
}

/// Your row in the tower: the accent, faint.
const ME: [f32; 4] = [ACCENT[0], ACCENT[1], ACCENT[2], 0.28];

#[cfg(test)]
mod tests {
    use super::*;
    use apex_render::{OverlayQuad, ShapeKind};

    fn sample() -> HudData {
        HudData {
            speed_kmh: 143.4,
            gear: 3,
            rpm: 6100.0,
            rev_limit: 6800.0,
            throttle: 0.8,
            brake: 0.0,
            clutch: Some(0.0),
            steering_deg: 30.0,
            steering_lock_deg: 270.0,
            ffb: Some(FfbMeter { level: 0.6, clipping: false, clip_share: 0.0 }),
            lap: LapInfo {
                number: 2,
                current: Some(12.5),
                last: Some(70.333),
                best: Some(70.333),
                invalid: false,
                sectors: [
                    SectorInfo { time: Some(24.1), this_lap: true, best: false },
                    SectorInfo { time: Some(23.2), this_lap: false, best: false },
                    SectorInfo { time: Some(23.033), this_lap: false, best: false },
                ],
            },
            fuel_l: Some(18.4),
            brakes: Some(BrakeHud { caliper_c: [182.0, 121.0], boiling_c: Some(312.0), vapour_cm3: [0.0; 2], pedal_travel: 0.31, pad_mm: Some([11.6, 11.8]), pad_new_mm: [12.0; 2] }),
            aids: Some(AidsHud { fitted: DriverAids::default(), on: DriverAids { abs: true, tc: false, esc: true }, acting: DriverAids { abs: true, tc: false, esc: false } }),
            ..Default::default()
        }
    }

    /// The HUD on one 1920 x 1080 screen.
    fn drawn(d: &HudData) -> (Overlay, Layout) {
        let mut o = Overlay::new();
        build(&mut o, d, 0.0, 1920.0, 1080.0);
        (o, Layout::new(0.0, 1920.0, 1080.0))
    }

    /// A gear knocked out (APE-230): the gear and a status under it in
    /// red, as a stall or a grind.
    #[test]
    fn knocked_out_shows_in_red() {
        let red = |d: &HudData| drawn(d).0.quads().iter().filter(|q| q.colors[0] == RED).count();
        let ok = HudData { gear: 0, ..sample() };
        let out = HudData { knocked_out: true, ..ok };
        assert!(red(&out) > red(&ok), "{} vs {}", red(&out), red(&ok));
    }

    fn centre(q: &OverlayQuad) -> [f32; 2] {
        let c = q.corners;
        [0.25 * (c[0][0] + c[1][0] + c[2][0] + c[3][0]), 0.25 * (c[0][1] + c[1][1] + c[2][1] + c[3][1])]
    }

    fn within(p: [f32; 2], [x, y, w, h]: Rect) -> bool {
        p[0] >= x && p[0] <= x + w && p[1] >= y && p[1] <= y + h
    }

    /// Quads of `color` centred in `r`.
    fn quads_in(o: &Overlay, color: [f32; 4], r: Rect) -> Vec<OverlayQuad> {
        o.quads().iter().filter(|q| q.colors[0] == color && within(centre(q), r)).copied().collect()
    }

    /// A rounded box's height [px].
    fn box_height(q: &OverlayQuad) -> f32 {
        assert_eq!(q.kind, ShapeKind::RoundBox);
        2.0 * q.params[1]
    }

    fn disjoint(a: Rect, b: Rect) -> bool {
        a[0] + a[2] <= b[0] || b[0] + b[2] <= a[0] || a[1] + a[3] <= b[1] || b[1] + b[3] <= a[1]
    }

    #[test]
    fn lap_times_format_as_minutes_seconds_millis() {
        assert_eq!(lap_text(Some(70.333)), "1:10.333");
        assert_eq!(lap_text(Some(59.9996)), "1:00.000"); // rounds across the minute
        assert_eq!(lap_text(Some(5.0)), "0:05.000");
        assert_eq!(lap_text(None), "-:--.---");
        assert_eq!(sector_text(Some(23.4567)), "23.457");
        assert_eq!(sector_text(Some(61.5)), "1:01.500");
        assert_eq!(sector_text(None), "--.---");
        assert_eq!(gear_text(-1), "R");
        assert_eq!(gear_text(0), "N");
        assert_eq!(gear_text(4), "4");
    }

    /// On the centre of three 1920 x 1080 screens, one 1600 x 900 screen
    /// and a small window: everything inside its screen and in one of the
    /// two panels, the same layout scaled, and few primitives.
    #[test]
    fn hud_stays_inside_its_screen_and_its_panels() {
        let mut d = sample();
        d.lap.invalid = true;
        d.ffb = Some(FfbMeter { level: 1.3, clipping: true, clip_share: 0.02 });
        d.stalled = true;
        for (x0, w, h) in [(1920.0, 1920.0, 1080.0), (0.0, 1600.0, 900.0), (0.0, 800.0, 450.0)] {
            let mut o = Overlay::new();
            build(&mut o, &d, x0, w, h);
            let l = Layout::new(x0, w, h);
            assert!(disjoint(l.lap, l.car) && disjoint(l.brakes, l.car) && disjoint(l.brakes, l.lap));
            assert!(disjoint(l.aids, l.brakes) && disjoint(l.aids, l.lap) && disjoint(l.aids_alone, l.car) && disjoint(l.aids_alone, l.lap));
            assert!(l.brakes[0] >= x0, "the brakes' panel on its screen");
            assert!(o.primitives() < 1000, "{} primitives", o.primitives());
            for q in o.quads() {
                for c in q.corners {
                    assert!(c[0] >= x0 - 1.5 && c[0] <= x0 + w + 1.5 && c[1] >= -1.5 && c[1] <= h + 1.5, "{q:?} outside {x0} {w} {h}");
                }
                let p = centre(q);
                assert!(within(p, l.lap) || within(p, l.car) || within(p, l.brakes) || within(p, l.aids), "{p:?} in no panel");
            }
            for r in o.rects() {
                assert!(within([r.x, r.y], l.lap) && within([r.x + r.w, r.y + r.h], l.lap), "{r:?}");
            }
            // The same layout at every size, scaled with the height.
            let one = Layout::new(0.0, 1920.0, 1080.0);
            let s = h / 1080.0;
            assert!((l.car[2] - one.car[2] * s).abs() < 1e-3 && (l.lap[0] - x0 - one.lap[0] * s).abs() < 1e-3);
            assert!((x0 + w - (l.car[0] + l.car[2]) - 30.0 * s).abs() < 1e-3, "car panel 30 px from the right");
        }
    }

    fn race_view() -> RaceView {
        use crate::race::{Standing, TowerRow};
        let mut tower = [TowerRow::default(); TOWER_ROWS];
        for (i, row) in tower.iter_mut().enumerate() {
            let position = if i < 3 { i + 1 } else { i + 40 };
            *row = TowerRow { position: position as u16, number: 10 + i as u32, gap: if i == 0 { Gap::Leader } else { Gap::Time(88.888) }, me: i == 7, finished: false };
        }
        tower[11].gap = Gap::Laps(88);
        RaceView {
            phase: Phase::Racing,
            standing: Standing { position: 48, cars: 60, lap: 188, laps: 200, ahead: Some((58, Gap::Time(88.888))), behind: Some((60, Gap::Laps(88))), finished: false, chequered: false },
            jumped: true,
            tower,
            tower_len: TOWER_ROWS,
            alongside: [true, true],
            ..RaceView::default()
        }
    }

    /// In a race (APE-38): the race panel, the tower and the markers for
    /// a car alongside are drawn, inside the screen, each part in its
    /// place and clear of the others; the widest text fits.
    #[test]
    fn race_parts_stay_in_their_places() {
        let mut d = sample();
        d.race = Some(race_view());
        for (x0, w, h) in [(1920.0, 1920.0, 1080.0), (0.0, 1600.0, 900.0), (0.0, 800.0, 450.0)] {
            let mut o = Overlay::new();
            build(&mut o, &d, x0, w, h);
            let l = Layout::new(x0, w, h);
            let parts = [l.lap, l.car, l.race, l.tower, l.alongside[0], l.alongside[1], l.banner, l.brakes, l.aids];
            for (i, a) in parts.iter().enumerate() {
                assert!(a[0] >= x0 && a[0] + a[2] <= x0 + w && a[1] >= 0.0 && a[1] + a[3] <= h, "{i} {a:?} off the screen {w}x{h}");
                for b in &parts[i + 1..] {
                    assert!(disjoint(*a, *b), "{a:?} {b:?}");
                }
            }
            for q in o.quads() {
                let p = centre(q);
                assert!(parts.iter().any(|r| within(p, *r)), "{p:?} in no part");
            }
            assert!(quads_in(&o, AMBER, l.alongside[0]).len() == 1 && quads_in(&o, AMBER, l.alongside[1]).len() == 1);
        }
        // Finished: the results screen instead of the markers, inside the
        // screen and clear of the panels round it; its widest row fits.
        let mut r = race_view();
        r.standing.finished = true;
        r.results_len = RESULT_ROWS;
        for (i, row) in r.results.iter_mut().enumerate() {
            *row = crate::race::ResultRow { position: i as u16 + 50, number: 60, laps: 200, time: Some(5999.0), gap: Gap::Laps(88), best: Some(599.0), me: i == 19, jumped: false, finished: true, penalty: 0.0 };
        }
        d.race = Some(r);
        for (x0, w, h) in [(1920.0, 1920.0, 1080.0), (0.0, 1600.0, 900.0), (0.0, 800.0, 450.0)] {
            let mut o = Overlay::new();
            build(&mut o, &d, x0, w, h);
            let l = Layout::new(x0, w, h);
            let parts = [l.lap, l.car, l.race, l.tower, l.results, l.banner, l.brakes, l.aids];
            for (i, a) in parts.iter().enumerate() {
                assert!(a[0] >= x0 && a[0] + a[2] <= x0 + w && a[1] >= 0.0 && a[1] + a[3] <= h, "{i} {a:?} off the screen {w}x{h}");
                for b in &parts[i + 1..] {
                    assert!(disjoint(*a, *b), "{a:?} {b:?}");
                }
            }
            assert!(quads_in(&o, AMBER, l.alongside[0]).is_empty());
            for q in o.quads() {
                assert!(parts.iter().any(|r| within(centre(q), *r)), "{:?} in no part", centre(q));
            }
        }
        let k = Layout::new(0.0, 1920.0, 1080.0).k;
        let style = number(GAP_SIZE, k);
        assert!(font::text_width("#60", style) + font::text_width("200", style) + 12.0 * k < (190.0 - 56.0) * k);
        for (text, from, to) in [("99:59.000", 190.0, 350.0), ("+88 LAPS", 350.0, 500.0), ("9:59.000", 500.0, 676.0)] {
            assert!(font::text_width(text, style) + 12.0 * k < (to - from) * k, "{text} in {from}..{to}");
        }
        assert!(font::text_width("QUALIFYING RESULTS", label(k).weight(0.15)) < 676.0 * k);
        // The banner's longest message fits.
        let style = TextStyle::new(BANNER_SIZE * k).weight(0.15).spaced(0.2);
        for t in ["BLACK AND WHITE FLAG: TRACK LIMITS", "BLUE FLAG: LET THE FASTER CAR BY", "TIME PENALTY: +88 S IN ALL"] {
            assert!(font::text_width(t, style) + 24.0 * k < Layout::new(0.0, 1920.0, 1080.0).banner[2], "{t}");
        }
    }

    /// The banner (APE-40): a penalty just given first, then a strike,
    /// then the flag; nothing when all is clear.
    #[test]
    fn the_banner_says_the_newest_thing() {
        let mut r = race_view();
        r.time = 100.0;
        r.last_strike = f64::NEG_INFINITY;
        r.last_penalty = f64::NEG_INFINITY;
        r.flag = Flag::None;
        assert!(banner_text(&r).is_none());
        r.flag = Flag::Yellow;
        assert!(banner_text(&r).unwrap().0.starts_with("YELLOW"));
        r.strikes = 2;
        r.last_strike = 98.0;
        assert_eq!(banner_text(&r).unwrap().0, "TRACK LIMITS: WARNING 2 OF 2");
        r.strikes = 3;
        assert!(banner_text(&r).unwrap().0.starts_with("BLACK AND WHITE"));
        r.penalty = 10.0;
        r.last_penalty = 99.0;
        assert_eq!(banner_text(&r).unwrap().0, "TIME PENALTY: +10 S IN ALL");
        r.time = 110.0;
        assert!(banner_text(&r).unwrap().0.starts_with("YELLOW"));
        let l = Layout::new(0.0, 1920.0, 1080.0);
        let k = l.k;
        let inner = l.race[2] - 44.0 * k;
        let head = font::text_width("P60", number(POSITION_SIZE, k)) + 6.0 * k + font::text_width("/60", number(18.0, k));
        assert!(head < inner, "the position fits: {head} in {inner}");
        assert!(font::text_width("LAP", label(k)) + 16.0 * k + font::text_width("200/200", number(GAP_SIZE, k)) < inner);
        assert!(font::text_width("CHEQUERED FLAG", label(k).weight(0.15)) < inner);
        assert!(font::text_width("BEHIND #60", label(k)) + 16.0 * k + font::text_width("+88 LAPS", number(GAP_SIZE, k)) < inner);
        let row = 44.0 * k + font::text_width("#60", number(GAP_SIZE, k)) + 16.0 * k + font::text_width("+888.888", number(GAP_SIZE, k));
        assert!(row < l.tower[2] - 44.0 * k, "tower row fits");
        assert!(l.tower[1] + l.tower[3] < l.car[1], "the tower above the car panel");
    }

    /// The text fits its place at its widest: lap times past ten minutes,
    /// sector times, the gear, three-figure speeds, the rpm against the clip
    /// share; and the car panel's parts do not overlap.
    #[test]
    fn text_fits_its_place() {
        let l = Layout::new(0.0, 1920.0, 1080.0);
        let k = l.k;
        let inner = l.lap[2] - 44.0;
        assert!(font::text_width("TIME", label(k)) + 16.0 + font::text_width("88:88.888", number(24.0, k)) < inner);
        assert!(font::text_width("88.888", number(SECTOR_SIZE, k)) + 8.0 < inner / 3.0);
        assert!(font::text_width("LAP 88", label(k)) + 16.0 + font::text_width("INVALID", label(k)) < inner);
        for g in ["8", "N", "R"] {
            assert!(font::text_width(g, TextStyle::new(GEAR_SIZE).weight(0.16)) <= l.gear[2], "{g}");
        }
        assert!(font::text_width("388", TextStyle::new(SPEED_SIZE).weight(0.13)) <= l.speed[2]);
        let rpm = font::text_width("18000", number(15.0, k)) + 8.0 + font::text_width("RPM", label(k));
        let clip = font::text_width("CLIP 100.0%", label(k));
        assert!(rpm + clip + 24.0 < l.rev[2], "rpm and clip share apart");
        let parts = [l.gear, l.speed, l.steering, l.bars[0], l.bars[1], l.bars[2], l.bars[3]];
        for (i, a) in parts.iter().enumerate() {
            assert!(within([a[0], a[1]], l.car) && within([a[0] + a[2], a[1] + a[3]], l.car), "{i}");
            for b in &parts[i + 1..] {
                assert!(disjoint(*a, *b), "{a:?} {b:?}");
            }
        }
        // The pedal labels under the bars, clear of the panel's edge.
        assert!(l.bars[0][1] + l.bars[0][3] + 6.0 < l.car[1] + 176.0 * k);
        assert!(l.car[1] + (176.0 + 11.5) * k < l.car[1] + l.car[3] - 6.0);
    }

    /// The aids' lamps (APE-264): one per aid the car has, amber while it
    /// acts, over the brakes (or over the car panel without them); a car
    /// without aids has no panel; every lamp switched off fits.
    #[test]
    fn aid_lamps_light_while_acting() {
        let l = Layout::new(0.0, 1920.0, 1080.0);
        let d = sample();
        let a = d.aids.unwrap();
        assert_eq!(a.lamps(), vec![("ABS", true, true), ("TC", false, false), ("ESC", true, false)]);
        let amber = |d: &HudData, r: Rect| quads_in(&drawn(d).0, AMBER, r).len();
        let idle = HudData { aids: Some(AidsHud { acting: DriverAids::OFF, ..a }), ..d };
        assert!(amber(&d, l.aids) > 0 && amber(&idle, l.aids) == 0);
        let alone = HudData { brakes: None, ..d };
        assert!(amber(&alone, l.aids_alone) > 0 && amber(&alone, l.aids) == 0);
        let none = HudData { aids: None, ..d };
        assert_eq!(drawn(&none).0.quads().iter().filter(|q| within(centre(q), l.aids)).count(), 0);
        let only_esc = AidsHud { fitted: DriverAids { abs: false, tc: false, esc: true }, ..a };
        assert_eq!(only_esc.lamps(), vec![("ESC", true, false)]);
        let k = l.k;
        let all_off = font::text_width("AIDS", label(k)) + ["ABS OFF", "TC OFF", "ESC OFF"].iter().map(|t| font::text_width(t, label(k)) + 26.0 * k).sum::<f32>() + 40.0 * k;
        assert!(all_off < l.aids[2], "{all_off} {}", l.aids[2]);
    }

    #[test]
    fn bars_follow_the_inputs() {
        let fill = |d: &HudData, i: usize, color: [f32; 4]| -> f32 {
            let (o, l) = drawn(d);
            quads_in(&o, color, l.bars[i]).iter().map(box_height).sum()
        };
        let l = Layout::new(0.0, 1920.0, 1080.0);
        let full = l.bars[2][3];
        let mut d = sample();
        d.throttle = 0.5;
        assert!((fill(&d, 2, GREEN) - 0.5 * full).abs() < 1e-3, "half the bar");
        d.throttle = 1.0;
        assert!((fill(&d, 2, GREEN) - full).abs() < 1e-3);
        d.brake = 0.25;
        assert!((fill(&d, 1, RED) - 0.25 * full).abs() < 1e-3);
        d.clutch = Some(0.75);
        assert!((fill(&d, 0, BLUE) - 0.75 * full).abs() < 1e-3);
        // The fill sits at the bottom of its track.
        let (o, l) = drawn(&d);
        let q = quads_in(&o, RED, l.bars[1])[0];
        assert!((centre(&q)[1] + 0.5 * box_height(&q) - (l.bars[1][1] + l.bars[1][3])).abs() < 1e-3);
        // Steering: turned left (+), the bar grows left of the centre.
        let steer = |deg: f64| {
            let (o, l) = drawn(&HudData { steering_deg: deg, ..sample() });
            let q = quads_in(&o, INK, l.steering)[0];
            (centre(&q)[0] - (l.steering[0] + 0.5 * l.steering[2]), 2.0 * q.params[0])
        };
        let (dx, w) = steer(135.0);
        assert!(dx < 0.0 && (w - 0.25 * l.steering[2]).abs() < 1e-3, "{dx} {w}");
        let (dx, w) = steer(-1000.0);
        assert!(dx > 0.0 && (w - 0.5 * l.steering[2]).abs() < 1e-3, "full lock at most: {dx} {w}");
    }

    #[test]
    fn rev_bar_changes_colour_with_the_dash_lights() {
        let colour = |rpm: f64| {
            let (o, l) = drawn(&HudData { rpm, ..sample() });
            let fill: Vec<_> = o.quads().iter().filter(|q| q.colors[0] != TRACK && q.colors[0] != TRACK_EDGE && within(centre(q), l.rev)).collect();
            assert_eq!(fill.len(), 1);
            (fill[0].colors[0], 2.0 * fill[0].params[0] / l.rev[2])
        };
        let limit = sample().rev_limit;
        for (i, below, at) in [(4, GREEN, YELLOW), (7, YELLOW, RED)] {
            let rpm = shift_light_rpm(limit, i);
            assert_eq!(colour(rpm - 1.0).0, below, "light {i}");
            assert_eq!(colour(rpm).0, at, "light {i}");
        }
        assert!((colour(0.5 * limit).1 - 0.5).abs() < 1e-4, "filled to the rpm");
    }

    #[test]
    fn clipping_turns_the_ffb_meter_red_and_shows_the_share() {
        let red = |d: &HudData| {
            let (o, l) = drawn(d);
            (quads_in(&o, RED, l.bars[3]).len(), quads_in(&o, RED, l.car).len())
        };
        let mut d = sample();
        assert_eq!(red(&d), (0, 0));
        d.ffb = Some(FfbMeter { level: 1.3, clipping: true, clip_share: 0.02 });
        let (bar, panel) = red(&d);
        assert_eq!(bar, 1, "the meter, full");
        // The bar, its "FFB" label and "CLIP 2.0%" all red.
        let text = |s: &str| {
            let mut o = Overlay::new();
            font::draw_text(&mut o, 0.0, 0.0, label(1.0), s, RED);
            o.quads().len()
        };
        assert!(panel >= 1 + text("FFB") + text("CLIP 2.0%"), "{panel}");
        // Not clipping now, but earlier: the share stays, grey.
        d.ffb = Some(FfbMeter { level: 0.5, clipping: false, clip_share: 0.02 });
        assert_eq!(red(&d), (0, 0));
        let (o, l) = drawn(&d);
        assert!(quads_in(&o, SOFT, [l.car[0] + 0.5 * l.car[2], l.car[1], 0.5 * l.car[2], 62.0]).len() >= text("CLIP 2.0%"));
    }

    /// An invalid lap shows INVALID and its time in red; a personal-best
    /// sector is green, the last lap's sectors grey.
    #[test]
    fn lap_panel_shows_validity_and_sectors() {
        let count = |d: &HudData, color: [f32; 4]| {
            let (o, l) = drawn(d);
            quads_in(&o, color, l.lap).len()
        };
        let mut d = sample();
        assert_eq!(count(&d, RED), 0);
        assert_eq!(count(&d, GREEN), 0);
        let soft = count(&d, SOFT);
        d.lap.invalid = true;
        let mut o = Overlay::new();
        let words = font::draw_text(&mut o, 0.0, 0.0, label(1.0), "INVALID", RED);
        assert!(words > 0.0);
        let invalid = o.quads().len();
        assert!(count(&d, RED) > invalid, "INVALID and the time: {}", count(&d, RED));
        d.lap.invalid = false;
        d.lap.sectors[0].best = true;
        assert!(count(&d, GREEN) > 10);
        d.lap.sectors[1].this_lap = true;
        assert!(count(&d, SOFT) < soft, "this lap's sector 2 is no longer grey");
    }

    /// GPU check: the HUD rendered over the sky and ground, the pedal bars
    /// read on screen: at 60 % throttle the T bar is green up to 60 % of
    /// its height and dark above, the B bar red to half, an empty bar dark.
    /// Needs a Direct3D 12 device and a desktop; without them it passes.
    #[test]
    fn pedal_bars_show_their_fill_on_the_gpu() {
        let _gpu = apex_platform::gpu_lock::for_test();
        use apex_core::math::{Quat, Vec3};
        use apex_platform::window::Window;
        use apex_render::{Camera, RenderOptions, Renderer, Scene};
        let (w, h) = (960u32, 540u32);
        let mut window = match Window::new("apex HUD test", w, h) {
            Ok(w) => w,
            Err(e) => return eprintln!("skipped: no window ({e})"),
        };
        let mut renderer = match Renderer::new(window.hwnd(), w, h, &RenderOptions { msaa_samples: 1, auto_exposure: false, ..RenderOptions::default() }) {
            Ok(r) => r,
            Err(e) => return eprintln!("skipped: no Direct3D 12 device ({e})"),
        };
        window.pump();
        let d = HudData { throttle: 0.6, brake: 0.5, clutch: Some(0.0), ..sample() };
        let mut overlay = Overlay::new();
        build(&mut overlay, &d, 0.0, w as f32, h as f32);
        let l = Layout::new(0.0, w as f32, h as f32);
        let scene = Scene {
            camera: Camera { position: Vec3::new(0.0, 0.0, 1.5), orientation: Quat::IDENTITY, vertical_fov: 0.9 },
            boxes: &[],
            meshes: &[],
            paved_ground: true,
            screens: &[],
            overlay: &overlay,
            shadow_focus: None,
            effects: Default::default(),
        };
        renderer.request_screenshot();
        renderer.render(&scene).unwrap();
        let shot = loop {
            if let Some(s) = renderer.take_screenshot().unwrap() {
                break s;
            }
            renderer.render(&scene).unwrap();
        };
        // The pixel at `up` (0 bottom .. 1 top) of bar `i`'s centre line.
        let at = |i: usize, up: f32| {
            let [x, y, bw, bh] = l.bars[i];
            let (px, py) = ((x + 0.5 * bw) as u32, (y + bh * (1.0 - up)) as u32);
            let k = ((py * shot.width + px) * 4) as usize;
            [shot.rgba[k], shot.rgba[k + 1], shot.rgba[k + 2]]
        };
        let green = |p: [u8; 3]| p[1] > 150 && p[1] > p[0] + 60 && p[1] > p[2] + 60;
        let red = |p: [u8; 3]| p[0] > 150 && p[0] > p[1] + 80 && p[0] > p[2] + 80;
        let dark = |p: [u8; 3]| p.iter().all(|&c| c < 60);
        eprintln!("T {:?} / {:?}, B {:?} / {:?}, C {:?}", at(2, 0.3), at(2, 0.85), at(1, 0.25), at(1, 0.75), at(0, 0.5));
        assert!(green(at(2, 0.1)) && green(at(2, 0.3)) && green(at(2, 0.55)), "throttle fill {:?}", at(2, 0.3));
        assert!(dark(at(2, 0.7)) && dark(at(2, 0.9)), "above the throttle: {:?}", at(2, 0.85));
        assert!(red(at(1, 0.25)) && dark(at(1, 0.75)), "brake {:?} / {:?}", at(1, 0.25), at(1, 0.75));
        assert!(dark(at(0, 0.5)), "clutch released: {:?}", at(0, 0.5));
    }

    /// The brakes' row: each label clear of the value after it, the
    /// widest values in their places, inside the panel (APE-238).
    #[test]
    fn brake_labels_and_values_do_not_overlap() {
        let k = 1.0;
        let w = |t: &str, s: TextStyle| font::text_width(t, s);
        let (lab, val) = (label(k), number(17.0, k));
        // Values: the axle's name clear of the caliper's, the caliper's of
        // the pad's; headings likewise; the rear block inside the panel.
        assert!(20.0 + w("FRONT", lab) + 8.0 < BRAKE_CALIPER - w("888", val));
        assert!(BRAKE_CALIPER + 8.0 < BRAKE_PAD - w("88.8", val));
        assert!(BRAKE_CALIPER + 8.0 < BRAKE_PAD - w("PAD", lab));
        const { assert!(BRAKE_PAD + 8.0 < BRAKE_BLOCK + 20.0 && BRAKE_BLOCK + BRAKE_PAD <= 520.0 - 20.0) };
        assert!(20.0 + w("PEDAL ON THE FLOOR", lab) + 12.0 < 500.0 - w("TRAVEL 100 %", lab));
    }

    #[test]
    fn brakes_warn_most_urgent_first_and_stay_grey_when_well() {
        let ok = sample().brakes.unwrap();
        assert_eq!(ok.warning(), None);
        // Red and amber shapes in the brakes' panel.
        let colours = |b: BrakeHud| {
            let (o, l) = drawn(&HudData { brakes: Some(b), ..sample() });
            (quads_in(&o, RED, l.brakes).len(), quads_in(&o, AMBER, l.brakes).len())
        };
        assert_eq!(colours(ok), (0, 0), "nothing coloured while all is well");
        let hot = BrakeHud { caliper_c: [295.0, 121.0], ..ok };
        assert_eq!(hot.warning(), Some(("CALIPERS HOT", AMBER)));
        let boiling = BrakeHud { caliper_c: [318.0, 121.0], vapour_cm3: [0.9, 0.0], pedal_travel: 0.58, ..ok };
        assert_eq!(boiling.warning(), Some(("FLUID BOILING", RED)));
        let (h, b) = (colours(hot), colours(boiling));
        assert!(h.0 == 0 && h.1 > 0 && b.0 > 0 && b.1 > 0, "hot {h:?}, boiling {b:?}");
        let floor = BrakeHud { pedal_travel: 1.0, ..boiling };
        assert_eq!(floor.warning(), Some(("PEDAL ON THE FLOOR", RED)));
        assert_eq!(BrakeHud { pad_mm: Some([2.9, 11.8]), ..ok }.warning(), Some(("PADS LOW", AMBER)));
        assert_eq!(BrakeHud { pad_mm: Some([0.4, 11.8]), ..ok }.warning(), Some(("PADS WORN THROUGH", RED)));
        assert_eq!(BrakeHud { boiling_c: None, caliper_c: [600.0; 2], pad_mm: None, ..ok }.warning(), None, "no fluid, no wear: nothing to warn of");
        // No brakes modelled: no panel (nor aids, which would stand there).
        let (o, l) = drawn(&HudData { brakes: None, aids: None, ..sample() });
        assert!(o.quads().iter().all(|q| !within(centre(q), l.brakes)));
    }

    #[test]
    fn clip_meter_holds_short_clips_and_averages_the_share() {
        let dt = 0.001;
        let mut m = ClipMeter::new();
        // 0.9 of full scale is not clipped, whatever max_output is: the FFB
        // thread scales by the cap after clamping to -1..=1.
        let f = m.update(0.9, dt);
        assert!(!f.clipping && (f.level - 0.9).abs() < 1e-12);
        // One clipped step, then 0.4 s under full scale: still shown...
        let f = m.update(-1.125, dt);
        assert!(f.clipping && (f.level - 1.125).abs() < 1e-12);
        for _ in 0..400 {
            m.update(0.1, dt);
        }
        assert!(m.update(0.1, dt).clipping);
        // ...but not after the hold.
        for _ in 0..100 {
            m.update(0.1, dt);
        }
        assert!(!m.update(0.1, dt).clipping);
        // Clipping continuously for 10 s: the share reaches 1 - 1/e.
        let mut m = ClipMeter::new();
        let mut f = FfbMeter::default();
        for _ in 0..10_000 {
            f = m.update(1.2, dt);
        }
        assert!((f.clip_share - (1.0 - (-1.0f64).exp())).abs() < 1e-3, "{}", f.clip_share);
    }
}
