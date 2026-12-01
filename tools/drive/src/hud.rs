use crate::menu::draw::{ACCENT, INK, PANEL, PANEL_EDGE, RULE, SOFT};
use crate::scene::shift_light_rpm;
use apex_render::Overlay;
use apex_render::font::{self, TextStyle};
use apex_vehicle::DriverAids;
use std::fmt::Write;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct HudData {
    pub speed_kmh: f64,
    pub gear: i32,
    pub rpm: f64,
    pub rev_limit: f64,
    pub stalled: bool,
    pub cranking: bool,
    pub grinding: bool,
    pub knocked_out: bool,
    pub throttle: f64,
    pub brake: f64,
    pub clutch: Option<f64>,
    pub steering_deg: f64,
    pub steering_lock_deg: f64,
    pub ffb: Option<FfbMeter>,
    pub lap: LapInfo,
    pub paused: bool,
    pub fuel_l: Option<f64>,
    pub clutch_heat: Option<ClutchHud>,
    pub brakes: Option<BrakeHud>,
    pub aids: Option<AidsHud>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ClutchHud {
    pub temperature_c: f64,
    pub fade: f64,
}

pub const CLUTCH_FADED: f64 = 0.85;

impl ClutchHud {
    pub fn color(&self) -> [f32; 4] {
        if self.fade < CLUTCH_FADED {
            RED
        } else if self.fade < 0.999 {
            AMBER
        } else {
            INK
        }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct AidsHud {
    pub fitted: DriverAids,
    pub on: DriverAids,
    pub acting: DriverAids,
}

impl AidsHud {
    pub fn lamps(&self) -> impl DoubleEndedIterator<Item = (&'static str, bool, bool)> {
        let (f, on, a) = (self.fitted, self.on, self.acting);
        [("ABS", f.abs, on.abs, a.abs), ("TC", f.tc, on.tc, a.tc), ("ESC", f.esc, on.esc, a.esc)]
            .into_iter()
            .filter(|l| l.1)
            .map(|(name, _, on, acting)| (name, on, on && acting))
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BrakeHud {
    pub caliper_c: [f64; 2],
    pub boiling_c: Option<f64>,
    pub vapour_cm3: [f64; 2],
    pub pedal_travel: f64,
    pub pad_mm: Option<[f64; 2]>,
    pub pad_new_mm: [f64; 2],
}

pub const CALIPER_WARNING_K: f64 = 25.0;
pub const BOILING_CM3: f64 = 0.05;
pub const PAD_LOW: f64 = 0.25;
pub const PAD_GONE_MM: f64 = 1.0;

impl BrakeHud {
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

    fn caliper_hot(&self) -> [bool; 2] {
        self.caliper_c.map(|c| self.boiling_c.is_some_and(|b| c >= b - CALIPER_WARNING_K))
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FfbMeter {
    pub level: f64,
    pub clipping: bool,
    pub clip_share: f64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct LapInfo {
    pub number: usize,
    pub current: Option<f64>,
    pub last: Option<f64>,
    pub best: Option<f64>,
    pub invalid: bool,
    pub sectors: [SectorInfo; 3],
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SectorInfo {
    pub time: Option<f64>,
    pub this_lap: bool,
    pub best: bool,
}

#[derive(Debug, Clone, Default)]
pub struct ClipMeter {
    since_clip: Option<f64>,
    share: f64,
}

impl ClipMeter {
    pub const HOLD: f64 = 0.5;
    pub const AVERAGE: f64 = 10.0;

    pub fn new() -> Self {
        Self::default()
    }

    pub fn update(&mut self, command: f64, dt: f64) -> FfbMeter {
        let level = if command.is_finite() { command.abs() } else { 0.0 };
        let clipped = level > 1.0;
        self.since_clip = if clipped { Some(0.0) } else { self.since_clip.map(|t| t + dt) };
        let a = (dt / Self::AVERAGE).min(1.0);
        self.share += a * (f64::from(u8::from(clipped)) - self.share);
        FfbMeter { level, clipping: self.since_clip.is_some_and(|t| t <= Self::HOLD), clip_share: self.share }
    }
}

pub fn lap_text(t: Option<f64>) -> String {
    let mut s = String::new();
    write_lap_text(&mut s, t);
    s
}

fn write_lap_text(out: &mut String, t: Option<f64>) {
    let _ = match t {
        Some(t) => {
            let ms = (t * 1000.0).round() as u64;
            write!(out, "{}:{:02}.{:03}", ms / 60_000, ms / 1000 % 60, ms % 1000)
        }
        None => out.write_str("-:--.---"),
    };
}

pub fn sector_text(t: Option<f64>) -> String {
    let mut s = String::new();
    write_sector_text(&mut s, t);
    s
}

fn write_sector_text(out: &mut String, t: Option<f64>) {
    let _ = match t {
        Some(t) if t < 59.9995 => write!(out, "{t:.3}"),
        Some(_) => {
            write_lap_text(out, t);
            Ok(())
        }
        None => out.write_str("--.---"),
    };
}

fn write_gear_text(out: &mut String, gear: i32) {
    let _ = match gear {
        0 => out.write_str("N"),
        g if g < 0 => out.write_str("R"),
        g => write!(out, "{g}"),
    };
}

#[cfg(test)]
fn gear_text(gear: i32) -> String {
    let mut s = String::new();
    write_gear_text(&mut s, gear);
    s
}

fn text(out: &mut String, fill: impl FnOnce(&mut String)) -> &str {
    out.clear();
    fill(out);
    out
}

fn text_of<'a>(out: &'a mut String, args: std::fmt::Arguments) -> &'a str {
    text(out, |s| {
        let _ = s.write_fmt(args);
    })
}

pub const GREEN: [f32; 4] = [0.05, 0.65, 0.08, 1.0];
pub const YELLOW: [f32; 4] = [0.9, 0.6, 0.0, 1.0];
pub const RED: [f32; 4] = [0.85, 0.03, 0.02, 1.0];
const BLUE: [f32; 4] = [0.08, 0.25, 0.9, 1.0];
const AMBER: [f32; 4] = [0.8, 0.45, 0.03, 1.0];
const TRACK: [f32; 4] = [0.0, 0.0, 0.0, 0.6];
const TRACK_EDGE: [f32; 4] = [1.0, 1.0, 1.0, 0.16];

fn track(o: &mut Overlay, [x, y, w, h]: Rect, r: f32) {
    o.round_rect(x, y, w, h, r, TRACK);
    o.round_rect_outline(x, y, w, h, r, 1.0, TRACK_EDGE);
}

pub type Rect = [f32; 4];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Layout {
    pub k: f32,
    pub lap: Rect,
    pub car: Rect,
    pub rev: Rect,
    pub steering: Rect,
    pub bars: [Rect; 4],
    pub gear: Rect,
    pub speed: Rect,
    pub banner: Rect,
    pub brakes: Rect,
    pub pedal_travel: Rect,
    pub aids: Rect,
    pub aids_alone: Rect,
}


impl Layout {
    pub fn new(x0: f32, width: f32, height: f32) -> Self {
        let k = (height / 1080.0).max(0.4);
        let at = |o: [f32; 2], r: Rect| -> Rect { [o[0] + r[0] * k, o[1] + r[1] * k, r[2] * k, r[3] * k] };
        let lap = [x0 + 30.0 * k, 30.0 * k, 340.0 * k, 240.0 * k];
        let [cw, ch] = [520.0 * k, CAR_HEIGHT * k];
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
            banner: [x0 + 0.5 * width - 320.0 * k, 30.0 * k, 640.0 * k, 44.0 * k],
            pedal_travel: [brakes[0] + 20.0 * k, brakes[1] + 94.0 * k, brakes[2] - 40.0 * k, 6.0 * k],
            aids: above(brakes),
            aids_alone: above(car),
            brakes,
        }
    }
}

const BRAKES_HEIGHT: f32 = 114.0;
const BRAKE_BLOCK: f32 = 255.0;
const BRAKE_CALIPER: f32 = 172.0;
const BRAKE_PAD: f32 = 245.0;

const AIDS_HEIGHT: f32 = 40.0;

const CAR_HEIGHT: f32 = 226.0;
const DRIVELINE_ROW: f32 = 202.0;

const GEAR_SIZE: f32 = 84.0;
const SPEED_SIZE: f32 = 52.0;

fn label(k: f32) -> TextStyle {
    TextStyle::new(11.5 * k).weight(0.13).spaced(0.32)
}

fn number(size: f32, k: f32) -> TextStyle {
    TextStyle::new(size * k).weight(0.12)
}

fn vbar(o: &mut Overlay, [x, y, w, h]: Rect, v: f64, color: [f32; 4]) {
    let r = 0.25 * w;
    track(o, [x, y, w, h], r);
    let f = v.clamp(0.0, 1.0) as f32 * h;
    o.round_rect(x, y + h - f, w, f, r, color);
}

fn panel(o: &mut Overlay, [x, y, w, h]: Rect, k: f32) {
    o.round_rect(x, y, w, h, 14.0 * k, PANEL);
    o.round_rect_outline(x, y, w, h, 14.0 * k, k.max(1.0), PANEL_EDGE);
}

pub fn build(o: &mut Overlay, t: &mut String, d: &HudData, x0: f32, width: f32, height: f32) {
    let l = Layout::new(x0, width, height);
    let k = l.k;
    lap_panel(o, t, d, &l);
    if d.paused {
        let [x, y, w, h] = l.banner;
        let y = y + h + 16.0 * k;
        o.round_rect(x, y, w, h, 10.0 * k, PANEL);
        o.round_rect_outline(x, y, w, h, 10.0 * k, k.max(1.0), PANEL_EDGE);
        font::draw_text_centred(o, x + 0.5 * w, y + 0.5 * h - 0.5 * BANNER_SIZE * k, TextStyle::new(BANNER_SIZE * k).weight(0.15).spaced(0.2), "PAUSED: P TO GO ON, F5 TO RESTART", INK);
    }
    if let Some(b) = &d.brakes {
        brake_panel(o, t, b, &l);
    }
    if let Some(a) = &d.aids {
        aids_panel(o, t, a, if d.brakes.is_some() { l.aids } else { l.aids_alone }, k);
    }

    panel(o, l.car, k);
    let [x, y, w, _] = l.car;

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
    let tw = font::draw_text(o, bx, y + 38.0 * k, rpm_style, text_of(t, format_args!("{:.0}", d.rpm)), INK);
    font::draw_text(o, bx + tw + 8.0 * k, y + 38.0 * k + (15.0 - 11.5) * k, label(k), "RPM", SOFT);
    if let Some(litres) = d.fuel_l {
        let fx = x + 190.0 * k;
        let fw = font::draw_text(o, fx, y + 38.0 * k, rpm_style, text_of(t, format_args!("{litres:.1}")), if litres > 0.0 { INK } else { RED });
        font::draw_text(o, fx + fw + 8.0 * k, y + 38.0 * k + (15.0 - 11.5) * k, label(k), "L FUEL", SOFT);
    }
    if let Some(c) = d.clutch_heat {
        let row = y + DRIVELINE_ROW * k;
        let lw = font::draw_text(o, x + 20.0 * k, row, label(k), "CLUTCH", SOFT);
        font::draw_text(o, x + 20.0 * k + lw + 10.0 * k, row - 3.5 * k, rpm_style, text_of(t, format_args!("{:.0}", c.temperature_c)), c.color());
    }

    let gear_color = if d.stalled || d.grinding || d.knocked_out { RED } else { INK };
    let [gx, gy, gw, _] = l.gear;
    font::draw_text_centred(o, gx + 0.5 * gw, gy, TextStyle::new(GEAR_SIZE * k).weight(0.16), text(t, |s| write_gear_text(s, d.gear)), gear_color);
    let [sx, sy, sw, sh] = l.speed;
    let speed = text_of(t, format_args!("{:.0}", d.speed_kmh.abs()));
    font::draw_text_right(o, sx + sw, sy, TextStyle::new(SPEED_SIZE * k).weight(0.13), speed, INK);
    font::draw_text_right(o, sx + sw, sy + sh + 14.0 * k, label(k), "KM/H", SOFT);
    let status = if d.cranking {
        Some(("CRANK", YELLOW))
    } else if d.stalled || d.grinding {
        Some((if d.stalled { "STALL" } else { "GRIND" }, RED))
    } else if d.knocked_out {
        Some(("OUT", RED))
    } else {
        None
    };
    if let Some((text, color)) = status {
        font::draw_text_centred(o, gx + 0.5 * gw, y + 176.0 * k, label(k), text, color);
    }

    let [tx, ty, tw, th] = l.steering;
    track(o, l.steering, 0.5 * th);
    let lock = d.steering_lock_deg.max(1.0);
    let s = (d.steering_deg / lock).clamp(-1.0, 1.0) as f32 * 0.5 * tw;
    let centre = tx + 0.5 * tw;
    let (from, len) = if s > 0.0 { (centre - s, s) } else { (centre, -s) };
    o.round_rect(from, ty, len, th, 0.5 * th, INK);
    o.round_rect(centre - 1.5 * k, ty - 4.0 * k, 3.0 * k, th + 8.0 * k, 1.5 * k, ACCENT);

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
                let text = text_of(t, format_args!("CLIP {:.1}%", f.clip_share * 100.0));
                font::draw_text_right(o, x + w - 20.0 * k, y + 38.0 * k + 3.5 * k, label(k), text, if f.clipping { RED } else { SOFT });
            }
        }
        None => bar(o, l.bars[3], 0.0, AMBER, "FFB", SOFT),
    }
}

fn brake_panel(o: &mut Overlay, t: &mut String, b: &BrakeHud, l: &Layout) {
    let k = l.k;
    panel(o, l.brakes, k);
    let [x, y, w, _] = l.brakes;
    let at = |dx: f32| x + dx * k;
    match b.warning() {
        Some((text, color)) => font::draw_text(o, at(20.0), y + 16.0 * k, label(k), text, color),
        None => font::draw_text(o, at(20.0), y + 16.0 * k, label(k), "BRAKES", SOFT),
    };
    font::draw_text_right(o, x + w - 20.0 * k, y + 16.0 * k, label(k), text_of(t, format_args!("TRAVEL {:.0} %", b.pedal_travel * 100.0)), SOFT);
    let value = number(17.0, k);
    let hot = b.caliper_hot();
    for (axle, name) in ["FRONT", "REAR"].into_iter().enumerate() {
        let dx = BRAKE_BLOCK * axle as f32;
        font::draw_text_right(o, at(BRAKE_CALIPER + dx), y + 42.0 * k, label(k), "CAL", SOFT);
        font::draw_text_right(o, at(BRAKE_PAD + dx), y + 42.0 * k, label(k), "PAD", SOFT);
        font::draw_text(o, at(20.0 + dx), y + (62.0 + 17.0 - 11.5) * k, label(k), name, SOFT);
        let cal_color = if b.vapour_cm3[axle] >= BOILING_CM3 {
            RED
        } else if hot[axle] {
            AMBER
        } else {
            INK
        };
        font::draw_text_right(o, at(BRAKE_CALIPER + dx), y + 62.0 * k, value, text_of(t, format_args!("{:.0}", b.caliper_c[axle])), cal_color);
        let (pad, pad_color) = match b.pad_mm {
            Some(p) if p[axle] <= PAD_GONE_MM => (text_of(t, format_args!("{:.1}", p[axle])), RED),
            Some(p) if p[axle] <= PAD_LOW * b.pad_new_mm[axle] => (text_of(t, format_args!("{:.1}", p[axle])), AMBER),
            Some(p) => (text_of(t, format_args!("{:.1}", p[axle])), INK),
            None => ("-", SOFT),
        };
        font::draw_text_right(o, at(BRAKE_PAD + dx), y + 62.0 * k, value, pad, pad_color);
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

fn aids_panel(o: &mut Overlay, t: &mut String, a: &AidsHud, r: Rect, k: f32) {
    panel(o, r, k);
    let [x, y, w, h] = r;
    let baseline = y + 0.5 * h - 0.5 * 11.5 * k;
    font::draw_text(o, x + 20.0 * k, baseline, label(k), "AIDS", SOFT);
    let mut right = x + w - 20.0 * k;
    for (name, on, acting) in a.lamps().rev() {
        let text = if on { name } else { text_of(t, format_args!("{name} OFF")) };
        let color = if acting { AMBER } else { SOFT };
        font::draw_text_right(o, right, baseline, label(k), text, color);
        right -= font::text_width(text, label(k)) + 26.0 * k;
    }
}

fn lap_panel(o: &mut Overlay, t: &mut String, d: &HudData, l: &Layout) {
    let k = l.k;
    panel(o, l.lap, k);
    let [x, y, w, _] = l.lap;
    let (left, right) = (x + 22.0 * k, x + w - 22.0 * k);
    let lap = if d.lap.number == 0 { "LAP -" } else { text_of(t, format_args!("LAP {}", d.lap.number)) };
    font::draw_text(o, left, y + 22.0 * k, label(k).weight(0.15), lap, ACCENT);
    if d.lap.invalid {
        font::draw_text_right(o, right, y + 22.0 * k, label(k).weight(0.15), "INVALID", RED);
    }
    let value = number(24.0, k);
    for (i, (name, time)) in [("TIME", d.lap.current), ("LAST", d.lap.last), ("BEST", d.lap.best)].into_iter().enumerate() {
        let ry = y + (50.0 + 38.0 * i as f32) * k;
        font::draw_text(o, left, ry + 6.5 * k, label(k), name, SOFT);
        let color = if i == 0 && d.lap.invalid { RED } else { INK };
        font::draw_text_right(o, right, ry, value, text(t, |s| write_lap_text(s, time)), color);
    }
    o.rect(left, y + 172.0 * k, right - left, k.max(1.0), RULE);
    let col = (right - left) / 3.0;
    for (i, s) in d.lap.sectors.iter().enumerate() {
        let sx = left + i as f32 * col;
        font::draw_text(o, sx, y + 188.0 * k, label(k), text_of(t, format_args!("S{}", i + 1)), SOFT);
        let color = match (s.this_lap, s.best) {
            (true, true) => GREEN,
            (true, false) => INK,
            (false, _) => SOFT,
        };
        font::draw_text(o, sx, y + 208.0 * k, number(SECTOR_SIZE, k), text(t, |out| write_sector_text(out, s.time)), color);
    }
}

const SECTOR_SIZE: f32 = 16.0;

const BANNER_SIZE: f32 = 15.0;

#[cfg(test)]
mod tests {
    use super::*;
    use apex_core::fmath::PortableMath;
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
            clutch_heat: Some(ClutchHud { temperature_c: 84.0, fade: 1.0 }),
            brakes: Some(BrakeHud { caliper_c: [182.0, 121.0], boiling_c: Some(312.0), vapour_cm3: [0.0; 2], pedal_travel: 0.31, pad_mm: Some([11.6, 11.8]), pad_new_mm: [12.0; 2] }),
            aids: Some(AidsHud { fitted: DriverAids::default(), on: DriverAids { abs: true, tc: false, esc: true }, acting: DriverAids { abs: true, tc: false, esc: false } }),
            ..Default::default()
        }
    }

    fn drawn(d: &HudData) -> (Overlay, Layout) {
        let mut o = Overlay::new();
        build(&mut o, &mut String::new(), d, 0.0, 1920.0, 1080.0);
        (o, Layout::new(0.0, 1920.0, 1080.0))
    }

    #[test]
    fn a_reused_text_buffer_draws_the_same() {
        let mut d = sample();
        d.ffb = Some(FfbMeter { level: 1.3, clipping: true, clip_share: 0.02 });
        let (fresh, _) = drawn(&d);
        let mut o = Overlay::new();
        let mut t = String::from("left over from the last frame");
        for _ in 0..2 {
            o.clear();
            build(&mut o, &mut t, &d, 0.0, 1920.0, 1080.0);
            assert_eq!(o.quads(), fresh.quads());
            assert_eq!(o.rects(), fresh.rects());
        }
    }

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

    fn quads_in(o: &Overlay, color: [f32; 4], r: Rect) -> Vec<OverlayQuad> {
        o.quads().iter().filter(|q| q.colors[0] == color && within(centre(q), r)).copied().collect()
    }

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
        assert_eq!(lap_text(Some(59.9996)), "1:00.000");
        assert_eq!(lap_text(Some(5.0)), "0:05.000");
        assert_eq!(lap_text(None), "-:--.---");
        assert_eq!(sector_text(Some(23.4567)), "23.457");
        assert_eq!(sector_text(Some(61.5)), "1:01.500");
        assert_eq!(sector_text(None), "--.---");
        assert_eq!(gear_text(-1), "R");
        assert_eq!(gear_text(0), "N");
        assert_eq!(gear_text(4), "4");
    }

    #[test]
    fn hud_stays_inside_its_screen_and_its_panels() {
        let mut d = sample();
        d.lap.invalid = true;
        d.ffb = Some(FfbMeter { level: 1.3, clipping: true, clip_share: 0.02 });
        d.stalled = true;
        for (x0, w, h) in [(1920.0, 1920.0, 1080.0), (0.0, 1600.0, 900.0), (0.0, 800.0, 450.0)] {
            let mut o = Overlay::new();
            build(&mut o, &mut String::new(), &d, x0, w, h);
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
            let one = Layout::new(0.0, 1920.0, 1080.0);
            let s = h / 1080.0;
            assert!((l.car[2] - one.car[2] * s).abs() < 1e-3 && (l.lap[0] - x0 - one.lap[0] * s).abs() < 1e-3);
            assert!((x0 + w - (l.car[0] + l.car[2]) - 30.0 * s).abs() < 1e-3, "car panel 30 px from the right");
        }
    }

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
        assert!(l.car[1] + (176.0 + 11.5 + 8.0) * k < l.car[1] + DRIVELINE_ROW * k - 3.5 * k, "the driveline row under the bar labels");
        assert!(l.car[1] + (DRIVELINE_ROW + 11.5 + 6.0) * k < l.car[1] + l.car[3], "the driveline row inside the panel");
        let parts = [l.gear, l.speed, l.steering, l.bars[0], l.bars[1], l.bars[2], l.bars[3]];
        for (i, a) in parts.iter().enumerate() {
            assert!(within([a[0], a[1]], l.car) && within([a[0] + a[2], a[1] + a[3]], l.car), "{i}");
            for b in &parts[i + 1..] {
                assert!(disjoint(*a, *b), "{a:?} {b:?}");
            }
        }
        assert!(l.bars[0][1] + l.bars[0][3] + 6.0 < l.car[1] + 176.0 * k);
        assert!(l.car[1] + (176.0 + 11.5) * k < l.car[1] + l.car[3] - 6.0);
    }

    #[test]
    fn clutch_temperature_shows_when_modelled_and_warns_as_it_fades() {
        let l = Layout::new(0.0, 1920.0, 1080.0);
        let top = [l.car[0], l.car[1] + (DRIVELINE_ROW - 8.0) * l.k, 300.0 * l.k, 30.0 * l.k];
        let count = |c: Option<ClutchHud>, color| quads_in(&drawn(&HudData { clutch_heat: c, ..sample() }).0, color, top).len();
        assert_eq!(count(None, INK), 0);
        let cool = ClutchHud { temperature_c: 84.0, fade: 1.0 };
        assert!(count(Some(cool), INK) > 0 && count(Some(cool), AMBER) == 0);
        assert!(count(Some(ClutchHud { temperature_c: 290.0, fade: 0.93 }), AMBER) > 0);
        assert!(count(Some(ClutchHud { temperature_c: 380.0, fade: 0.7 }), RED) > 0);
    }

    #[test]
    fn aid_lamps_light_while_acting() {
        let l = Layout::new(0.0, 1920.0, 1080.0);
        let d = sample();
        let a = d.aids.unwrap();
        assert_eq!(a.lamps().collect::<Vec<_>>(), vec![("ABS", true, true), ("TC", false, false), ("ESC", true, false)]);
        let amber = |d: &HudData, r: Rect| quads_in(&drawn(d).0, AMBER, r).len();
        let idle = HudData { aids: Some(AidsHud { acting: DriverAids::OFF, ..a }), ..d };
        assert!(amber(&d, l.aids) > 0 && amber(&idle, l.aids) == 0);
        let alone = HudData { brakes: None, ..d };
        assert!(amber(&alone, l.aids_alone) > 0 && amber(&alone, l.aids) == 0);
        let none = HudData { aids: None, ..d };
        assert_eq!(drawn(&none).0.quads().iter().filter(|q| within(centre(q), l.aids)).count(), 0);
        let only_esc = AidsHud { fitted: DriverAids { abs: false, tc: false, esc: true }, ..a };
        assert_eq!(only_esc.lamps().collect::<Vec<_>>(), vec![("ESC", true, false)]);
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
        let (o, l) = drawn(&d);
        let q = quads_in(&o, RED, l.bars[1])[0];
        assert!((centre(&q)[1] + 0.5 * box_height(&q) - (l.bars[1][1] + l.bars[1][3])).abs() < 1e-3);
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
        let text = |s: &str| {
            let mut o = Overlay::new();
            font::draw_text(&mut o, 0.0, 0.0, label(1.0), s, RED);
            o.quads().len()
        };
        assert!(panel >= 1 + text("FFB") + text("CLIP 2.0%"), "{panel}");
        d.ffb = Some(FfbMeter { level: 0.5, clipping: false, clip_share: 0.02 });
        assert_eq!(red(&d), (0, 0));
        let (o, l) = drawn(&d);
        assert!(quads_in(&o, SOFT, [l.car[0] + 0.5 * l.car[2], l.car[1], 0.5 * l.car[2], 62.0]).len() >= text("CLIP 2.0%"));
    }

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

    #[cfg(windows)]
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
        build(&mut overlay, &mut String::new(), &d, 0.0, w as f32, h as f32);
        let l = Layout::new(0.0, w as f32, h as f32);
        let scene = Scene {
            camera: Camera { position: Vec3::new(0.0, 0.0, 1.5), orientation: Quat::IDENTITY, vertical_fov: 0.9 },
            boxes: &[],
            meshes: &[],
            skins: &[],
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

    #[test]
    fn brake_labels_and_values_do_not_overlap() {
        let k = 1.0;
        let w = |t: &str, s: TextStyle| font::text_width(t, s);
        let (lab, val) = (label(k), number(17.0, k));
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
        let (o, l) = drawn(&HudData { brakes: None, aids: None, ..sample() });
        assert!(o.quads().iter().all(|q| !within(centre(q), l.brakes)));
    }

    #[test]
    fn clip_meter_holds_short_clips_and_averages_the_share() {
        let dt = 0.001;
        let mut m = ClipMeter::new();
        let f = m.update(0.9, dt);
        assert!(!f.clipping && (f.level - 0.9).abs() < 1e-12);
        let f = m.update(-1.125, dt);
        assert!(f.clipping && (f.level - 1.125).abs() < 1e-12);
        for _ in 0..400 {
            m.update(0.1, dt);
        }
        assert!(m.update(0.1, dt).clipping);
        for _ in 0..100 {
            m.update(0.1, dt);
        }
        assert!(!m.update(0.1, dt).clipping);
        let mut m = ClipMeter::new();
        let mut f = FfbMeter::default();
        for _ in 0..10_000 {
            f = m.update(1.2, dt);
        }
        assert!((f.clip_share - (1.0 - (-1.0f64).pexp())).abs() < 1e-3, "{}", f.clip_share);
    }
}
