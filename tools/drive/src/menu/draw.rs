//! The front end's look: each screen drawn into the overlay over the 3D
//! backdrop, in the vector font.
//!
//! Laid out on a 1920 x 1080 grid scaled to the screen it is on (the
//! centre one on triple screens; the side screens are only darkened).
//! One style throughout: dark glass panels with soft corners, white text
//! in two weights and a grey for what is secondary, and one accent (signal
//! orange) for what is highlighted; a bar at the left of the highlighted
//! row, `‹ ›` round a value that can be changed, and hints for the keys at
//! the bottom.

use super::calibrate::{self, AXIS_NAMES, Kind, Pedal, Step};
use super::settings::Field;
use super::{CAR_ROWS_SHOWN, CarInfo, MainItem, Menu, Screen, TRACK_ROWS_SHOWN, TrackInfo, TrackOption};
use apex_render::Overlay;
use apex_render::font::{self, TextStyle};

/// Linear RGB, straight alpha.
type Color = [f32; 4];

pub const INK: Color = [0.86, 0.87, 0.88, 1.0];
pub const SOFT: Color = [0.40, 0.42, 0.45, 1.0];
const FAINT: Color = [0.13, 0.135, 0.145, 1.0];
pub const ACCENT: Color = [1.0, 0.17, 0.014, 1.0];
pub const PANEL: Color = [0.006, 0.007, 0.009, 0.80];
pub const PANEL_EDGE: Color = [1.0, 1.0, 1.0, 0.07];
const HILITE: Color = [1.0, 1.0, 1.0, 0.08];
pub const RULE: Color = [1.0, 1.0, 1.0, 0.10];

/// Where the front end is drawn: the window's width, and the screen the
/// menus are on (the centre one of three).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Region {
    pub window_width: f32,
    pub x0: f32,
    pub width: f32,
    pub height: f32,
}

/// What the frame shows besides the menu.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Extras {
    /// A message at the bottom (settings saved, or why not), and its
    /// opacity (fading out).
    pub toast: Option<(String, f32)>,
    /// The backdrop is being built: say so.
    pub loading: Option<String>,
}

/// Reference-grid drawing: positions and sizes on 1920 x 1080, scaled.
struct Ui<'a> {
    o: &'a mut Overlay,
    k: f32,
    ox: f32,
    oy: f32,
}

impl Ui<'_> {
    fn x(&self, x: f32) -> f32 {
        self.ox + x * self.k
    }
    fn y(&self, y: f32) -> f32 {
        self.oy + y * self.k
    }
    fn style(&self, size: f32, weight: f32) -> TextStyle {
        TextStyle::new(size * self.k).weight(weight)
    }
    fn text(&mut self, x: f32, y: f32, style: TextStyle, s: &str, c: Color) -> f32 {
        let (px, py) = (self.x(x), self.y(y));
        font::draw_text(self.o, px, py, style, s, c) / self.k
    }
    fn text_right(&mut self, right: f32, y: f32, style: TextStyle, s: &str, c: Color) -> f32 {
        let (px, py) = (self.x(right), self.y(y));
        font::draw_text_right(self.o, px, py, style, s, c) / self.k
    }
    fn width(&self, style: TextStyle, s: &str) -> f32 {
        font::text_width(s, style) / self.k
    }
    fn rect(&mut self, x: f32, y: f32, w: f32, h: f32, c: Color) {
        let (px, py) = (self.x(x), self.y(y));
        self.o.rect(px, py, w * self.k, h * self.k, c);
    }
    fn round(&mut self, x: f32, y: f32, w: f32, h: f32, r: f32, c: Color) {
        let (px, py) = (self.x(x), self.y(y));
        self.o.round_rect(px, py, w * self.k, h * self.k, r * self.k, c);
    }
    fn panel(&mut self, x: f32, y: f32, w: f32, h: f32) {
        self.round(x, y, w, h, 14.0, PANEL);
        let (px, py) = (self.x(x), self.y(y));
        self.o.round_rect_outline(px, py, w * self.k, h * self.k, 14.0 * self.k, 1.0, PANEL_EDGE);
    }
    fn kicker(&mut self, x: f32, y: f32, s: &str, c: Color) {
        let style = self.style(11.5, 0.13).spaced(0.32);
        self.text(x, y, style, s, c);
    }
    /// A highlighted row: a soft band and the accent bar at its left.
    fn highlight(&mut self, x: f32, y: f32, w: f32, h: f32) {
        self.round(x, y, w, h, 8.0, HILITE);
        self.round(x, y + 10.0, 4.0, h - 20.0, 2.0, ACCENT);
    }
    /// `‹ value ›` right-aligned at `right`, the chevrons in the accent.
    fn chooser(&mut self, right: f32, y: f32, style: TextStyle, value: &str, active: bool) {
        if active {
            let w = self.text_right(right, y, style, "\u{203a}", ACCENT);
            let gap = 14.0;
            let vw = self.text_right(right - w - gap, y, style, value, INK);
            self.text_right(right - w - 2.0 * gap - vw, y, style, "\u{2039}", ACCENT);
        } else {
            self.text_right(right, y, style, value, SOFT);
        }
    }
}

/// Draw `menu` into `o` over the backdrop.
pub fn build(o: &mut Overlay, menu: &Menu, region: Region, extras: &Extras) {
    let k = (region.width / 1920.0).min(region.height / 1080.0);
    // Centred if the screen is not 16:9.
    let ox = region.x0 + 0.5 * (region.width - 1920.0 * k);
    let oy = 0.5 * (region.height - 1080.0 * k);
    shade(o, menu.screen, region);
    let mut ui = Ui { o, k, ox, oy };
    match menu.screen {
        Screen::Main => main_menu(&mut ui, menu),
        Screen::Track => track_screen(&mut ui, menu),
        Screen::Car => car_screen(&mut ui, menu),
        Screen::Settings => settings_screen(&mut ui, menu),
        Screen::Controls => controls_screen(&mut ui, menu),
        Screen::Calibrate => calibrate_screen(&mut ui, menu),
    }
    footer(&mut ui, menu);
    if let Some((text, alpha)) = &extras.toast {
        toast(&mut ui, text, *alpha);
    }
    // Top right, clear of the panels and the hints: the old backdrop stays
    // up meanwhile.
    if let Some(text) = &extras.loading {
        let style = ui.style(12.0, 0.13).spaced(0.25);
        let w = ui.width(style, text);
        ui.round(1800.0 - w - 60.0, 84.0, w + 60.0, 36.0, 18.0, PANEL);
        let (cx, cy) = (ui.x(1800.0 - w - 38.0), ui.y(102.0));
        ui.o.disc(cx, cy, 4.0 * ui.k, ACCENT);
        ui.text(1800.0 - w - 18.0, 96.0, style, text, INK);
    }
}

/// Darken the backdrop where the text goes: from the left on the menu's
/// screen, the side screens evenly, and a band at the bottom for the hints.
fn shade(o: &mut Overlay, screen: Screen, r: Region) {
    let (left, right) = match screen {
        Screen::Main => (0.88, 0.08),
        Screen::Car => (0.80, 0.10),
        Screen::Track | Screen::Settings | Screen::Controls | Screen::Calibrate => (0.86, 0.55),
    };
    let black = |a: f32| [0.0, 0.0, 0.0, a];
    if r.x0 > 0.0 {
        o.rect(0.0, 0.0, r.x0, r.height, black(0.55));
    }
    let end = r.x0 + r.width;
    if end < r.window_width {
        o.rect(end, 0.0, r.window_width - end, r.height, black(0.55));
    }
    // Dark evenly behind the menu's column, then fading to the right.
    let (plateau, mid) = (r.x0 + 0.30 * r.width, r.x0 + 0.62 * r.width);
    o.rect(r.x0, 0.0, plateau - r.x0, r.height, black(left));
    o.gradient(plateau, 0.0, mid - plateau, r.height, [black(left), black(right), black(right), black(left)]);
    o.rect(mid, 0.0, end - mid, r.height, black(right));
    let band = 0.22 * r.height;
    o.gradient(r.x0, r.height - band, r.width, band, [black(0.0), black(0.0), black(0.6), black(0.6)]);
}

fn header(ui: &mut Ui, kicker: &str, title: &str) {
    ui.kicker(120.0, 84.0, kicker, ACCENT);
    let style = ui.style(40.0, 0.14);
    ui.text(120.0, 108.0, style, title, INK);
}

fn laps_text(laps: u32) -> String {
    match laps {
        0 => "Practice".into(),
        1 => "1 lap".into(),
        n => format!("{n} laps"),
    }
}

/// The session in a line: "Qualifying 10 min, 5 laps, 11 opponents at
/// 95 %".
fn session_text(m: &Menu) -> String {
    let mut s = String::new();
    if m.qualifying > 0 {
        s.push_str(&format!("Qualifying {} min, ", m.qualifying));
    }
    s.push_str(&laps_text(m.laps));
    match m.opponents {
        0 => s.push_str(", alone"),
        n => s.push_str(&format!(", {n} opponent{} at {} %", if n == 1 { "" } else { "s" }, m.ai_level)),
    }
    s
}

fn main_menu(ui: &mut Ui, m: &Menu) {
    // The name: APEX in bold, SIM light in the accent.
    let logo = ui.style(46.0, 0.16).spaced(0.10);
    let w = ui.text(120.0, 96.0, logo, "APEX", INK);
    ui.text(120.0 + w + 18.0, 96.0, ui.style(46.0, 0.07).spaced(0.10), "SIM", ACCENT);
    ui.round(120.0, 168.0, 56.0, 4.0, 2.0, ACCENT);
    ui.kicker(196.0, 164.0, "PHYSICS-FIRST RACING", SOFT);

    let track = &m.tracks[m.track];
    let car = &m.cars[m.car];
    let item = ui.style(34.0, 0.12);
    let sub = ui.style(14.0, 0.11);
    let mut y = 330.0;
    for (i, it) in MainItem::ALL.into_iter().enumerate() {
        let selected = i == m.main_row;
        let h = if selected { 98.0 } else { 70.0 };
        let detail = match it {
            MainItem::Drive => format!("{} \u{b7} {} \u{b7} {}", track.title(), car.name, session_text(m)),
            MainItem::Track => format!("{} \u{b7} {:.2} km", track.title(), track.length_m / 1e3),
            MainItem::Car => car.name.clone(),
            MainItem::Settings => "Graphics, force feedback, audio".into(),
            MainItem::Controls => "Calibrate the wheel, pedals, buttons and shifter".into(),
            MainItem::Quit => "Back to the desktop".into(),
        };
        if selected {
            let w = (ui.width(sub, &detail) + 64.0).max(560.0);
            ui.highlight(92.0, y - 18.0, w, h);
        }
        ui.text(124.0, y, item, it.label(), if selected { INK } else { SOFT });
        if selected {
            ui.text(124.0, y + 50.0, sub, &detail, SOFT);
        }
        y += h + 8.0;
    }

    // The next session, bottom right.
    let (x, y, w, h) = (1160.0, 676.0, 640.0, 280.0);
    ui.panel(x, y, w, h);
    ui.kicker(x + 30.0, y + 28.0, "NEXT SESSION", ACCENT);
    let name = ui.style(24.0, 0.14);
    ui.text(x + 30.0, y + 58.0, name, &track.name, INK);
    let body = ui.style(14.0, 0.11);
    ui.text(x + 30.0, y + 94.0, body, &format!("{} \u{b7} {:.2} km", track.layout, track.length_m / 1e3), SOFT);
    ui.rect(x + 30.0, y + 124.0, 330.0, 1.0, RULE);
    ui.kicker(x + 30.0, y + 142.0, "CAR", SOFT);
    let value = ui.style(16.0, 0.12);
    ui.text(x + 30.0, y + 162.0, value, &car.name, INK);
    ui.kicker(x + 30.0, y + 198.0, "SESSION", SOFT);
    let laps = if m.qualifying > 0 { format!("Q {} min + {}", m.qualifying, laps_text(m.laps)) } else { laps_text(m.laps) };
    ui.text(x + 30.0, y + 218.0, value, &laps, INK);
    let field = if m.opponents == 0 { "Alone".to_string() } else { format!("{} cars \u{b7} AI {} %", m.opponents + 1, m.ai_level) };
    ui.text(x + 30.0, y + 244.0, ui.style(13.0, 0.11), &field, SOFT);
    track_map(ui, track, [x + 400.0, y + 40.0, 200.0, 200.0], 0.55);
}

/// The track's layout fitted into `[x, y, w, h]`: a dark casing, the road,
/// the start/finish line in the accent and an arrow for the direction.
fn track_map(ui: &mut Ui, t: &TrackInfo, [x, y, w, h]: [f32; 4], weight: f32) {
    // Room round the road for its casing and the start's arrow.
    let inset = 34.0 * weight + 10.0;
    let (x, y, w, h) = (x + inset, y + inset, (w - 2.0 * inset).max(1.0), (h - 2.0 * inset).max(1.0));
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in &t.map {
        for i in 0..2 {
            lo[i] = lo[i].min(p[i]);
            hi[i] = hi[i].max(p[i]);
        }
    }
    let span = [(hi[0] - lo[0]).max(1.0), (hi[1] - lo[1]).max(1.0)];
    let scale = (f64::from(w) / span[0]).min(f64::from(h) / span[1]) as f32;
    let (cx, cy) = (x + 0.5 * w, y + 0.5 * h);
    let mid = [0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1])];
    // North up: y flips.
    let pts: Vec<[f32; 2]> = t.map.iter().map(|p| [ui.x(cx + (p[0] - mid[0]) as f32 * scale), ui.y(cy - (p[1] - mid[1]) as f32 * scale)]).collect();
    let k = ui.k;
    ui.o.polyline(&pts, true, (14.0 * weight + 4.0) * k, [0.0, 0.0, 0.0, 0.55]);
    ui.o.polyline(&pts, true, (7.0 * weight + 1.5) * k, [0.70, 0.71, 0.72, 1.0]);
    // Start/finish: a bar across the road, and an arrow beside it along
    // the direction of travel.
    if let [p0, p1, ..] = pts[..] {
        let (dx, dy) = (p1[0] - p0[0], p1[1] - p0[1]);
        let len = dx.hypot(dy).max(1e-3);
        let (ux, uy) = (dx / len, dy / len);
        let (nx, ny) = (-uy, ux);
        let half = (16.0 * weight + 5.0) * k;
        ui.o.line(p0[0] - nx * half, p0[1] - ny * half, p0[0] + nx * half, p0[1] + ny * half, (4.0 * weight + 2.0) * k, ACCENT);
        let off = half + 12.0 * k * weight + 6.0 * k;
        let (ax, ay) = (p0[0] + nx * off, p0[1] + ny * off);
        let (l, wing) = (22.0 * k * weight + 8.0 * k, 7.0 * k * weight + 3.0 * k);
        let tip = [ax + ux * l, ay + uy * l];
        let stroke = (2.5 * weight + 1.0) * k;
        ui.o.line(ax, ay, tip[0], tip[1], stroke, ACCENT);
        for s in [-1.0, 1.0] {
            ui.o.line(tip[0], tip[1], tip[0] - ux * wing + s * nx * wing, tip[1] - uy * wing + s * ny * wing, stroke, ACCENT);
        }
    }
}

/// Up to `max` lines of `text` wrapped to `width`, the last cut short with
/// an ellipsis if there was more.
fn wrapped(ui: &Ui, style: TextStyle, text: &str, width: f32, max: usize) -> Vec<String> {
    let mut lines = font::wrap(text, style, width * ui.k);
    if lines.len() > max {
        lines.truncate(max);
        let last = lines.last_mut().expect("max > 0");
        while !last.is_empty() && font::text_width(&format!("{last}..."), style) > width * ui.k {
            last.pop();
        }
        last.push_str("...");
    }
    lines
}

fn track_screen(ui: &mut Ui, m: &Menu) {
    header(ui, "SELECT", "Track");
    let (lx, ly, lw, lh) = (96.0, 200.0, 600.0, 768.0);
    ui.panel(lx, ly, lw, lh);
    let name = ui.style(20.0, 0.13);
    let small = ui.style(13.0, 0.11);
    let mut y = ly + 20.0;
    scrollbar(ui, [lx + lw - 8.0, y + 6.0, 64.0 + 76.0 * (TRACK_ROWS_SHOWN - 1) as f32], m.track_scroll, TRACK_ROWS_SHOWN, m.tracks.len());
    for (i, t) in m.tracks.iter().enumerate().skip(m.track_scroll).take(TRACK_ROWS_SHOWN) {
        let (cursor, chosen) = (m.track_row == i, m.track == i);
        if cursor {
            ui.highlight(lx + 12.0, y, lw - 24.0, 72.0);
        } else if chosen {
            ui.round(lx + 12.0, y + 10.0, 4.0, 52.0, 2.0, [ACCENT[0], ACCENT[1], ACCENT[2], 0.45]);
        }
        ui.text(lx + 40.0, y + 16.0, name, &t.name, if cursor || chosen { INK } else { SOFT });
        ui.text(lx + 40.0, y + 46.0, small, &t.layout, SOFT);
        ui.text_right(lx + lw - 36.0, y + 22.0, ui.style(16.0, 0.12), &format!("{:.2} km", t.length_m / 1e3), if cursor { INK } else { SOFT });
        y += 76.0;
    }
    y += 18.0;
    ui.rect(lx + 28.0, y, lw - 56.0, 1.0, RULE);
    ui.kicker(lx + 40.0, y + 22.0, "SESSION", ACCENT);
    y += 50.0;
    let label = ui.style(18.0, 0.12);
    for (j, opt) in TrackOption::ALL.into_iter().enumerate() {
        let row = m.tracks.len() + j;
        let cursor = m.track_row == row;
        if cursor {
            ui.highlight(lx + 12.0, y, lw - 24.0, 38.0);
        }
        let (c, value) = match opt {
            TrackOption::Laps => (INK, laps_text(m.laps)),
            TrackOption::Qualifying if m.qualifying == 0 => (INK, "None".to_string()),
            TrackOption::Qualifying => (INK, format!("{} min", m.qualifying)),
            TrackOption::Opponents if m.opponents == 0 => (INK, "None".to_string()),
            TrackOption::Opponents => (INK, m.opponents.to_string()),
            TrackOption::AiLevel if m.opponents == 0 => (FAINT, format!("{} %", m.ai_level)),
            TrackOption::AiLevel => (INK, format!("{} %", m.ai_level)),
            TrackOption::Fuel if m.fuel == 0 => (INK, "Auto".to_string()),
            TrackOption::Fuel => (INK, format!("{} % of the tank", m.fuel)),
            TrackOption::Pads => (INK, if m.pads_carried { "Carried over" } else { "New" }.to_string()),
            TrackOption::Fluid => (INK, super::fluid_text(m.fluid_months)),
        };
        ui.text(lx + 40.0, y + 12.0, label, opt.label(), c);
        if opt.enabled() {
            ui.chooser(lx + lw - 36.0, y + 12.0, label, &value, cursor);
        } else {
            ui.text_right(lx + lw - 36.0, y + 12.0, label, &value, FAINT);
        }
        y += 40.0;
    }

    // The highlighted track: name, numbers, map, credits.
    let t = &m.tracks[m.track];
    let (x, y, w, h) = (736.0, 200.0, 1088.0, 768.0);
    ui.panel(x, y, w, h);
    let title = ui.style(34.0, 0.14);
    ui.text(x + 40.0, y + 38.0, title, &t.name, INK);
    ui.text(x + 40.0, y + 86.0, ui.style(18.0, 0.11), &t.layout, SOFT);
    let stats = [
        ("LENGTH", format!("{:.2} km", t.length_m / 1e3)),
        ("ELEVATION CHANGE", format!("{:.0} m", t.elevation[1] - t.elevation[0])),
        ("SESSION", if m.qualifying > 0 { format!("Q + {}", laps_text(m.laps)) } else { laps_text(m.laps) }),
        ("COUNTRY", t.country_name().to_string()),
    ];
    let big = ui.style(22.0, 0.13);
    for ((label, value), dx) in stats.iter().zip([0.0, 230.0, 500.0, 720.0]) {
        let sx = x + 40.0 + dx;
        ui.kicker(sx, y + 132.0, label, SOFT);
        ui.text(sx, y + 154.0, big, value, INK);
    }
    track_map(ui, t, [x + 40.0, y + 200.0, w - 80.0, 392.0], 1.0);
    // Where the data comes from, under the map: the credits run longer.
    let fine = ui.style(12.0, 0.11);
    let cols = [(x + 40.0, 0.58 * (w - 120.0)), (x + 80.0 + 0.58 * (w - 120.0), 0.42 * (w - 120.0))];
    for ((label, text), (cx, col)) in [("CREDITS", &t.credits), ("LICENCE", &t.licence)].into_iter().zip(cols) {
        ui.kicker(cx, y + 616.0, label, SOFT);
        for (j, line) in wrapped(ui, fine, text, col, 6).iter().enumerate() {
            ui.text(cx, y + 640.0 + j as f32 * 19.0, fine, line, SOFT);
        }
    }
}

fn car_screen(ui: &mut Ui, m: &Menu) {
    header(ui, "SELECT", "Car");
    let (lx, ly, lw, lh) = (96.0, 200.0, 600.0, 768.0);
    ui.panel(lx, ly, lw, lh);
    let name = ui.style(20.0, 0.13);
    let small = ui.style(13.0, 0.11);
    let mut y = ly + 20.0;
    scrollbar(ui, [lx + lw - 8.0, y + 6.0, 64.0 + 76.0 * (CAR_ROWS_SHOWN - 1) as f32], m.car_scroll, CAR_ROWS_SHOWN, m.cars.len());
    for (i, c) in m.cars.iter().enumerate().skip(m.car_scroll).take(CAR_ROWS_SHOWN) {
        let cursor = m.car_row == i;
        if cursor {
            ui.highlight(lx + 12.0, y, lw - 24.0, 72.0);
        }
        ui.text(lx + 40.0, y + 16.0, name, &c.name, if cursor { INK } else { SOFT });
        ui.text(lx + 40.0, y + 46.0, small, &c.file, SOFT);
        y += 76.0;
    }
    let car = &m.cars[m.car];
    let top = ly + 70.0 + 76.0 * m.cars.len().min(CAR_ROWS_SHOWN) as f32;
    ui.rect(lx + 28.0, top - 30.0, lw - 56.0, 1.0, RULE);
    engine_chart(ui, car, [lx + 40.0, top, lw - 80.0, ly + lh - 40.0 - top]);

    // The spec sheet, bottom right, leaving the car in view above it.
    let (x, y, w, h) = (1064.0, 496.0, 760.0, 472.0);
    ui.panel(x, y, w, h);
    ui.kicker(x + 36.0, y + 30.0, "SPECIFICATION", ACCENT);
    ui.text(x + 36.0, y + 58.0, ui.style(28.0, 0.14), &car.name, INK);
    let value = ui.style(15.0, 0.115);
    let note = ui.style(12.0, 0.11);
    for (i, (label, v)) in car.specs.iter().enumerate() {
        let (col, row) = (i % 2, i / 2);
        let sx = x + 36.0 + col as f32 * 360.0;
        let sy = y + 118.0 + row as f32 * 66.0;
        ui.kicker(sx, sy, &label.to_uppercase(), SOFT);
        // The value, then a muted note under it if it has one (the aero
        // values at design ride height, APE-212).
        let (v, n) = v.split_once('\n').map_or((v.as_str(), None), |(v, n)| (v, Some(n)));
        for line in wrapped(ui, value, v, 340.0, 1) {
            ui.text(sx, sy + 22.0, value, &line, INK);
        }
        if let Some(n) = n {
            for line in wrapped(ui, note, n, 340.0, 1) {
                ui.text(sx, sy + 47.0, note, &line, SOFT);
            }
        }
    }
}

/// Where a list that scrolls is, beside it at `[x, y, height]`: a thin
/// track and a thumb over the rows in view (`first`, `shown` of `len`).
/// Nothing when it all fits.
fn scrollbar(ui: &mut Ui, [x, y, h]: [f32; 3], first: usize, shown: usize, len: usize) {
    if len <= shown {
        return;
    }
    ui.round(x, y, 3.0, h, 1.5, RULE);
    let (top, size) = (first as f32 / len as f32, shown as f32 / len as f32);
    ui.round(x, y + top * h, 3.0, size * h, 1.5, SOFT);
}

/// Torque (white) and power (accent) against engine speed, up to the
/// limiter.
fn engine_chart(ui: &mut Ui, car: &CarInfo, [x, y, w, h]: [f32; 4]) {
    ui.kicker(x, y, "ENGINE", ACCENT);
    let small = ui.style(12.0, 0.11);
    ui.text_right(x + w, y, small, "rpm x 1000", SOFT);
    let curve: Vec<[f64; 2]> = car.torque_curve.iter().copied().filter(|p| p[0] <= car.rev_limit_rpm + 1.0).collect();
    if curve.len() < 2 {
        return;
    }
    let (cy, ch) = (y + 64.0, h - 100.0);
    let rpm_max = car.rev_limit_rpm.max(1.0);
    let torque_max = curve.iter().map(|p| p[1]).fold(1.0, f64::max) * 1.15;
    let power = |p: &[f64; 2]| p[1] * p[0] * std::f64::consts::TAU / 60.0 / 1e3;
    let power_max = curve.iter().map(power).fold(1.0, f64::max) * 1.15;
    for i in 0..=4 {
        let gy = cy + ch * i as f32 / 4.0;
        ui.rect(x, gy, w, 1.0, [1.0, 1.0, 1.0, 0.05]);
    }
    let to_px = |ui: &Ui, rpm: f64, v: f64, max: f64| [ui.x(x + w * (rpm / rpm_max) as f32), ui.y(cy + ch * (1.0 - (v / max) as f32))];
    let torque: Vec<[f32; 2]> = curve.iter().map(|p| to_px(ui, p[0], p[1], torque_max)).collect();
    let pw: Vec<[f32; 2]> = curve.iter().map(|p| to_px(ui, p[0], power(p), power_max)).collect();
    let k = ui.k;
    ui.o.polyline(&torque, false, 2.5 * k, INK);
    ui.o.polyline(&pw, false, 2.5 * k, ACCENT);
    let peak_t = curve.iter().map(|p| p[1]).fold(0.0, f64::max);
    let peak_p = curve.iter().map(power).fold(0.0, f64::max);
    ui.text(x, y + 26.0, small, &format!("Torque, peak {peak_t:.0} N m"), INK);
    ui.text_right(x + w, y + 26.0, small, &format!("Power, peak {peak_p:.0} kW"), ACCENT);
    for rpm in (0..=(rpm_max as u32)).step_by(2000) {
        let px = x + w * (f64::from(rpm) / rpm_max) as f32;
        let label = format!("{}", rpm / 1000);
        let lw = ui.width(small, &label);
        ui.text(px - 0.5 * lw, cy + ch + 14.0, small, &label, SOFT);
    }
}

fn settings_screen(ui: &mut Ui, m: &Menu) {
    header(ui, "OPTIONS", "Settings");
    let (lx, ly, lw, lh) = (96.0, 200.0, 880.0, 768.0);
    ui.panel(lx, ly, lw, lh);
    let label = ui.style(18.0, 0.12);
    // Each row's top and its section's heading above it (if it starts one),
    // from the top of the list.
    let mut rows = Vec::with_capacity(Field::ALL.len());
    let mut y = 0.0;
    let mut section = "";
    for (i, f) in Field::ALL.into_iter().enumerate() {
        let mut heading = None;
        if f.section() != section {
            section = f.section();
            if i > 0 {
                y += 14.0;
            }
            heading = Some(y);
            y += 34.0;
        }
        rows.push((f, y, heading));
        y += 50.0;
    }
    // More rows than the panel holds: scrolled so the highlighted one (and
    // the heading of the first in view) shows.
    let (top, view) = (ly + 26.0, lh - 26.0 - 80.0);
    let cursor_bottom = rows.get(m.settings_row).map_or(0.0, |r| r.1 + 46.0);
    let mut scroll = (cursor_bottom - view).max(0.0);
    if let Some(&(_, _, Some(h))) = rows.iter().find(|r| r.1 >= scroll && r.1 - 34.0 <= scroll) {
        scroll = scroll.min(h);
    }
    let shows = |y: f32, h: f32| y >= scroll - 0.5 && y + h <= scroll + view + 0.5;
    for (i, &(f, y, heading)) in rows.iter().enumerate() {
        if !shows(y, 46.0) {
            continue;
        }
        // A heading only over its first row.
        if let Some(h) = heading.filter(|&h| shows(h, 30.0)) {
            ui.kicker(lx + 40.0, top + h - scroll + 6.0, f.section(), ACCENT);
        }
        let y = top + y - scroll;
        let cursor = m.settings_row == i;
        if cursor {
            ui.highlight(lx + 12.0, y, lw - 24.0, 46.0);
        }
        ui.text(lx + 40.0, y + 14.0, label, f.label(), if cursor { INK } else { SOFT });
        ui.chooser(lx + lw - 36.0, y + 14.0, label, &m.settings.value_text(f), cursor);
        if m.settings.value_text(f) != m.saved.value_text(f) {
            // Changed since it was saved: a dot by the label.
            let lwid = ui.width(label, f.label());
            let (px, py) = (ui.x(lx + 40.0 + lwid + 14.0), ui.y(y + 23.0));
            ui.o.disc(px, py, 3.5 * ui.k, ACCENT);
        }
    }
    // Where the settings go.
    let note = if m.has_config {
        "Saved to config/controls.toml when you leave this screen"
    } else {
        "No config/controls.toml yet (calibrating on the Controls screen makes it): changes last until you quit"
    };
    let fine = ui.style(12.5, 0.11);
    for (j, line) in wrapped(ui, fine, note, lw - 80.0, 2).iter().enumerate() {
        ui.text(lx + 40.0, ly + lh - 54.0 + j as f32 * 20.0, fine, line, SOFT);
    }

    // What the highlighted setting does, and the controls the config names.
    let f = Field::ALL[m.settings_row];
    let (x, y, w, h) = (1016.0, 200.0, 808.0, 768.0);
    ui.panel(x, y, w, h);
    ui.kicker(x + 40.0, y + 34.0, f.section(), ACCENT);
    ui.text(x + 40.0, y + 62.0, ui.style(30.0, 0.14), f.label(), INK);
    ui.text(x + 40.0, y + 112.0, ui.style(22.0, 0.12), &m.settings.value_text(f), ACCENT);
    let body = ui.style(15.0, 0.11);
    for (j, line) in wrapped(ui, body, f.help(), w - 80.0, 7).iter().enumerate() {
        ui.text(x + 40.0, y + 168.0 + j as f32 * 26.0, body, line, INK);
    }
    let cy = y + 400.0;
    ui.rect(x + 40.0, cy, w - 80.0, 1.0, RULE);
    ui.kicker(x + 40.0, cy + 24.0, "CONTROLS", ACCENT);
    let c = &m.controls;
    let button = |b: Option<i64>| b.map_or("not set".to_string(), |b| format!("button {b}"));
    let rows = [
        ("Wheel", c.wheel.clone().unwrap_or_else(|| "not calibrated".into())),
        ("Pedals", c.pedals.clone().unwrap_or_else(|| "not calibrated".into())),
        ("Base peak torque", c.base_max_torque_nm.map_or("-".into(), |t| format!("{t:.0} N m"))),
        ("Clutch / shifter", format!("{} / {}", if c.clutch { "pedal" } else { "automatic" }, if c.shifter { "H-pattern" } else { "sequential" })),
        ("Shift up / down", format!("{} / {}", button(c.buttons[0]), button(c.buttons[1]))),
        ("Reset / starter", format!("{} / {}", button(c.buttons[2]), button(c.buttons[3]))),
    ];
    let small = ui.style(14.0, 0.11);
    for (j, (l, v)) in rows.iter().enumerate() {
        let ry = cy + 60.0 + j as f32 * 34.0;
        ui.text(x + 40.0, ry, small, l, SOFT);
        ui.text(x + 300.0, ry, small, v, INK);
    }
    for (j, line) in wrapped(ui, fine, "Calibrated on the Controls screen (or with drive calibrate, calibrate-buttons, calibrate-shifter and calibrate-menu).", w - 80.0, 2).iter().enumerate() {
        ui.text(x + 40.0, y + h - 54.0 + j as f32 * 20.0, fine, line, SOFT);
    }
}

/// A calibration's state as the config has it now, in a few words.
fn control_status(m: &Menu, kind: Kind) -> String {
    let c = &m.controls;
    let device = |name: &Option<String>, none: &str| match name.as_deref() {
        Some("") => none.to_string(),
        Some(n) if calibrate::find(&m.devices, n).is_some() => n.to_string(),
        Some(n) => format!("{n} (not connected)"),
        None => none.to_string(),
    };
    let set = |kind: Kind| kind.slots().iter().filter(|s| c.button(s.table, s.key).is_some()).count();
    match kind {
        Kind::Wheel => device(&c.wheel, "Not set"),
        Kind::Pedals => {
            let d = device(&c.pedals, "Not calibrated");
            if c.pedals.as_deref().is_some_and(|p| !p.is_empty()) { format!("{d}{}", if c.clutch { ", clutch" } else { "" }) } else { d }
        }
        Kind::Buttons => format!("{} of {} set", set(kind), kind.slots().len()),
        Kind::Shifter => match c.shifter_slots() {
            Some((_, gears, reverse)) => format!("{gears} gears{}", if reverse { " and reverse" } else { "" }),
            None => "None: sequential".into(),
        },
        Kind::MenuButtons => match set(kind) {
            0 => "None: D-pad and paddles".into(),
            n => format!("{n} of {} set", kind.slots().len()),
        },
    }
}

/// A labelled level, 0..1 filled from the left, its value at the right.
fn level(ui: &mut Ui, [x, y, w]: [f32; 3], label: &str, v: f64, value: &str) {
    let small = ui.style(14.0, 0.11);
    ui.text(x, y, small, label, SOFT);
    ui.text_right(x + w, y, small, value, INK);
    ui.round(x, y + 26.0, w, 8.0, 4.0, RULE);
    let f = v.clamp(0.0, 1.0) as f32;
    if f > 0.0 {
        ui.round(x, y + 26.0, (w * f).max(8.0), 8.0, 4.0, INK);
    }
}

/// The steering (`axis` -1..=1 of `rotation_deg` lock to lock): a bar
/// from the centre, and the angle.
fn steering(ui: &mut Ui, [x, y, w]: [f32; 3], name: &str, axis: f64, rotation_deg: f64) {
    let deg = axis * 0.5 * rotation_deg;
    let angle = if deg.abs() < 0.5 { "0\u{b0}".to_string() } else { format!("{:.0}\u{b0} {}", deg.abs(), if deg > 0.0 { "right" } else { "left" }) };
    let small = ui.style(14.0, 0.11);
    ui.text(x, y, small, &format!("Steering on {name}"), SOFT);
    ui.text_right(x + w, y, small, &angle, INK);
    ui.round(x, y + 26.0, w, 8.0, 4.0, RULE);
    let mid = x + 0.5 * w;
    let to = mid + 0.5 * w * axis.clamp(-1.0, 1.0) as f32;
    ui.round(mid.min(to), y + 26.0, (to - mid).abs().max(4.0), 8.0, 4.0, INK);
    ui.rect(mid - 1.0, y + 20.0, 2.0, 20.0, ACCENT);
}

/// The wheel's steering and the pedals as the config reads them now.
fn live_controls(ui: &mut Ui, m: &Menu, [x, y, w]: [f32; 3]) {
    let c = &m.controls;
    let mut ry = y;
    if let Some(d) = c.wheel.as_deref().and_then(|n| calibrate::find(&m.devices, n)) {
        steering(ui, [x, ry, w], &d.name, d.axes[0], m.settings.wheel_rotation_deg);
        ry += 58.0;
    }
    if let Some(d) = c.pedals.as_deref().and_then(|n| calibrate::find(&m.devices, n)) {
        for p in Pedal::ALL {
            if let Some(a) = c.pedal(p) {
                let v = a.read(&d.axes);
                level(ui, [x, ry, w], p.label(), v, &format!("{:.0} %", v * 100.0));
                ry += 58.0;
            }
        }
    }
    if ry == y {
        let style = ui.style(14.0, 0.11);
        for (j, line) in wrapped(ui, style, "Nothing to show: the wheel and pedals the config names are not connected, or not calibrated yet.", w, 2).iter().enumerate() {
            ui.text(x, ry + j as f32 * 22.0, style, line, SOFT);
        }
    }
}

fn controls_screen(ui: &mut Ui, m: &Menu) {
    header(ui, "OPTIONS", "Controls");
    let (lx, ly, lw, lh) = (96.0, 200.0, 880.0, 768.0);
    ui.panel(lx, ly, lw, lh);
    let label = ui.style(18.0, 0.12);
    ui.kicker(lx + 40.0, ly + 32.0, "CALIBRATE", ACCENT);
    let mut y = ly + 60.0;
    for (i, kind) in Kind::ALL.into_iter().enumerate() {
        let cursor = m.controls_row == i;
        if cursor {
            ui.highlight(lx + 12.0, y, lw - 24.0, 56.0);
        }
        ui.text(lx + 40.0, y + 19.0, label, kind.label(), if cursor { INK } else { SOFT });
        let status = control_status(m, kind);
        let small = ui.style(15.0, 0.11);
        let line = wrapped(ui, small, &status, lw - 360.0, 1).into_iter().next().unwrap_or_default();
        ui.text_right(lx + lw - 36.0, y + 21.0, small, &line, if cursor { INK } else { SOFT });
        y += 60.0;
    }
    // The devices it can read.
    y += 30.0;
    ui.rect(lx + 28.0, y, lw - 56.0, 1.0, RULE);
    ui.kicker(lx + 40.0, y + 24.0, "CONNECTED", ACCENT);
    let small = ui.style(14.0, 0.11);
    if m.devices.is_empty() {
        ui.text(lx + 40.0, y + 60.0, small, "No input devices", SOFT);
    }
    for (j, d) in m.devices.iter().take(6).enumerate() {
        ui.text(lx + 40.0, y + 60.0 + j as f32 * 30.0, small, &d.name, INK);
    }
    // Above where the toast comes up.
    let fine = ui.style(12.5, 0.11);
    let note = "Read only: no force feedback runs while you calibrate. Saved to config/controls.toml.";
    for (j, line) in wrapped(ui, fine, note, lw - 80.0, 2).iter().enumerate() {
        ui.text(lx + 40.0, ly + lh - 124.0 + j as f32 * 20.0, fine, line, SOFT);
    }

    // What the highlighted calibration does, and the controls live.
    let kind = Kind::ALL[m.controls_row];
    let (x, y, w, h) = (1016.0, 200.0, 808.0, 768.0);
    ui.panel(x, y, w, h);
    ui.kicker(x + 40.0, y + 34.0, "CALIBRATE", ACCENT);
    ui.text(x + 40.0, y + 62.0, ui.style(30.0, 0.14), kind.label(), INK);
    let body = ui.style(15.0, 0.11);
    for (j, line) in wrapped(ui, body, kind.help(), w - 80.0, 8).iter().enumerate() {
        ui.text(x + 40.0, y + 122.0 + j as f32 * 26.0, body, line, INK);
    }
    let cy = y + 400.0;
    ui.rect(x + 40.0, cy, w - 80.0, 1.0, RULE);
    ui.kicker(x + 40.0, cy + 24.0, "LIVE", ACCENT);
    live_controls(ui, m, [x + 40.0, cy + 60.0, w - 80.0]);
}

fn calibrate_screen(ui: &mut Ui, m: &Menu) {
    let Some(c) = &m.calibration else { return };
    let (i, n) = c.progress();
    header(ui, &format!("CALIBRATE \u{b7} STEP {i} OF {n}"), c.kind.label());
    let (lx, ly, lw, lh) = (96.0, 200.0, 880.0, 768.0);
    ui.panel(lx, ly, lw, lh);
    // The steps as segments: done, this one, to come.
    let gap = 6.0;
    let seg = (lw - 80.0 - gap * (n - 1) as f32) / n as f32;
    for k in 0..n {
        let col = match (k + 1).cmp(&i) {
            std::cmp::Ordering::Less => SOFT,
            std::cmp::Ordering::Equal => ACCENT,
            std::cmp::Ordering::Greater => RULE,
        };
        ui.round(lx + 40.0 + k as f32 * (seg + gap), ly + 34.0, seg, 4.0, 2.0, col);
    }
    let (title, body) = c.prompt();
    ui.text(lx + 40.0, ly + 72.0, ui.style(30.0, 0.14), &title, INK);
    let style = ui.style(17.0, 0.11);
    let lines = wrapped(ui, style, &body, lw - 80.0, 5);
    for (j, line) in lines.iter().enumerate() {
        ui.text(lx + 40.0, ly + 132.0 + j as f32 * 30.0, style, line, INK);
    }
    let mut y = ly + 150.0 + lines.len() as f32 * 30.0;
    let small = ui.style(15.0, 0.11);
    if let Some(left) = c.wait_left() {
        ui.text(lx + 40.0, y, small, &format!("Skips in {:.0} s", left.ceil()), SOFT);
        y += 36.0;
    }
    if let Some(note) = &c.note {
        let (px, py) = (ui.x(lx + 46.0), ui.y(y + 9.0));
        ui.o.disc(px, py, 4.0 * ui.k, ACCENT);
        let line = wrapped(ui, small, note, lw - 110.0, 1).into_iter().next().unwrap_or_default();
        ui.text(lx + 64.0, y, small, &line, INK);
    }
    // The move being watched for.
    let wy = ly + 470.0;
    ui.rect(lx + 28.0, wy, lw - 56.0, 1.0, RULE);
    ui.kicker(lx + 40.0, wy + 24.0, "WATCHING", ACCENT);
    let row = [lx + 40.0, wy + 60.0, lw - 80.0];
    match c.step {
        Step::Pedal(_) => match c.pedal_live() {
            Some((dev, axis, v)) => level(ui, row, &format!("Axis {} on {dev}", AXIS_NAMES[axis.axis]), v, &format!("{:.0} %", v * 100.0)),
            None => {
                ui.text(row[0], row[1], small, "No pedal has moved far enough yet", SOFT);
            }
        },
        Step::Steer => {
            ui.text(row[0], row[1], small, "No wheel has turned yet", SOFT);
        }
        Step::Rest => {
            ui.text(row[0], row[1], small, &format!("{} device(s)", c.devices.len()), SOFT);
        }
        Step::Button(_) | Step::Gear(_) | Step::Review => {
            let held: Vec<String> = c
                .devices
                .iter()
                .filter(|d| d.buttons != 0)
                .map(|d| format!("{}: {}", d.name, (0..128).filter(|b| d.buttons >> b & 1 == 1).map(|b: u32| b.to_string()).collect::<Vec<_>>().join(", ")))
                .collect();
            if held.is_empty() {
                ui.text(row[0], row[1], small, "No buttons held", SOFT);
            }
            for (j, h) in held.iter().take(4).enumerate() {
                let line = wrapped(ui, small, &format!("Held on {h}"), row[2], 1).into_iter().next().unwrap_or_default();
                ui.text(row[0], row[1] + j as f32 * 30.0, small, &line, INK);
            }
        }
    }

    // What was found, and the result live.
    let (x, y, w, h) = (1016.0, 200.0, 808.0, 768.0);
    ui.panel(x, y, w, h);
    ui.kicker(x + 40.0, y + 34.0, if c.step == Step::Review { "TO BE SAVED" } else { "FOUND SO FAR" }, ACCENT);
    let rows = c.summary(&m.controls);
    for (j, (l, v)) in rows.iter().take(10).enumerate() {
        let ry = y + 74.0 + j as f32 * 32.0;
        ui.text(x + 40.0, ry, small, l, SOFT);
        let line = wrapped(ui, small, v, w - 300.0, 1).into_iter().next().unwrap_or_default();
        ui.text(x + 260.0, ry, small, &line, INK);
    }
    let cy = y + 440.0;
    ui.rect(x + 40.0, cy, w - 80.0, 1.0, RULE);
    ui.kicker(x + 40.0, cy + 24.0, "LIVE", ACCENT);
    let row = [x + 40.0, cy + 60.0, w - 80.0];
    match c.kind {
        Kind::Wheel => {
            if let Some((name, axis)) = c.steering() {
                steering(ui, row, &name, axis, m.settings.wheel_rotation_deg);
                let fine = ui.style(13.0, 0.11);
                let check = "Turn the rim to a quarter turn: this should read 90\u{b0}. If not, set Wheel rotation in Settings to the wheelbase software's.";
                for (j, line) in wrapped(ui, fine, check, w - 80.0, 3).iter().enumerate() {
                    ui.text(row[0], row[1] + 70.0 + j as f32 * 21.0, fine, line, SOFT);
                }
            }
        }
        Kind::Pedals => {
            for (j, (p, v)) in c.pedals_live().into_iter().enumerate() {
                level(ui, [row[0], row[1] + j as f32 * 58.0, row[2]], p.label(), v, &format!("{:.0} %", v * 100.0));
            }
        }
        _ => live_controls(ui, m, row),
    }
}

/// Key hints along the bottom: a key cap and what it does (the page keys
/// where a list is longer than it shows).
fn footer(ui: &mut Ui, m: &Menu) {
    let mut hints: Vec<(&str, &str)> = match m.screen {
        Screen::Main => vec![("\u{2191}\u{2193}", "Select"), ("Enter", "Choose"), ("Esc", "Quit")],
        Screen::Track => vec![("\u{2191}\u{2193}", "Select"), ("\u{2190}\u{2192}", "Change"), ("Enter", "Done"), ("Esc", "Back")],
        Screen::Car => vec![("\u{2191}\u{2193}", "Select"), ("Enter", "Done"), ("Esc", "Back")],
        Screen::Settings => vec![("\u{2191}\u{2193}", "Select"), ("\u{2190}\u{2192}", "Change"), ("Esc", "Save and back")],
        Screen::Controls => vec![("\u{2191}\u{2193}", "Select"), ("Enter", "Calibrate"), ("Esc", "Back")],
        Screen::Calibrate => match m.calibration.as_ref().map(|c| c.step) {
            Some(Step::Review) => vec![("Enter", "Save"), ("Esc", "Discard")],
            Some(Step::Button(_) | Step::Gear(_)) => vec![("Enter", "Skip"), ("Esc", "Cancel")],
            Some(Step::Steer) | None => vec![("Esc", "Cancel")],
            Some(Step::Rest | Step::Pedal(_)) => vec![("Enter", "Next"), ("Esc", "Cancel")],
        },
    };
    let long = match m.screen {
        Screen::Track => m.tracks.len() > TRACK_ROWS_SHOWN,
        Screen::Car => m.cars.len() > CAR_ROWS_SHOWN,
        _ => false,
    };
    if long {
        hints.insert(1, ("PgUp PgDn", "Page"));
    }
    let key = ui.style(12.0, 0.13);
    let label = ui.style(13.0, 0.11);
    let mut x = 120.0;
    let y = 1018.0;
    for (k, l) in hints {
        let kw = ui.width(key, k).max(12.0);
        let (px, py) = (ui.x(x), ui.y(y - 9.0));
        ui.o.round_rect_outline(px, py, (kw + 20.0) * ui.k, 30.0 * ui.k, 6.0 * ui.k, 1.5 * ui.k, SOFT);
        ui.text(x + 10.0 + 0.5 * (kw - ui.width(key, k)), y, key, k, INK);
        let lw = ui.text(x + kw + 32.0, y, label, l, SOFT);
        x += kw + 32.0 + lw + 40.0;
    }
    let wheel = if m.wheel_buttons_taken() { "Wheel buttons: being calibrated" } else { "Wheel: D-pad and the menu buttons (Controls)" };
    ui.text_right(1800.0, y, label, wheel, SOFT);
}

fn toast(ui: &mut Ui, text: &str, alpha: f32) {
    let style = ui.style(15.0, 0.12);
    // Under the menu's column, clear of the panels on the right.
    let w = ui.width(style, text) + 76.0;
    let (x, y) = (96.0, 920.0);
    ui.round(x, y, w, 52.0, 26.0, [0.01, 0.011, 0.013, 0.92 * alpha]);
    let mut c = ACCENT;
    c[3] = alpha;
    ui.text(x + 26.0, y + 18.0, style, "\u{2713}", c);
    let mut t = INK;
    t[3] = alpha;
    ui.text(x + 54.0, y + 18.0, style, text, t);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::menu::input::Input;

    fn menu() -> Menu {
        let data = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let tracks = crate::menu::TrackInfo::library(&data).unwrap();
        let cars = crate::menu::CarInfo::all(&data).unwrap();
        Menu::new(tracks, cars, Some("wheel_device = \"SIMAGIC\"\nffb_gain = 0.5\n"), Some("brands_hatch_gp")).unwrap()
    }

    /// Every screen at 1600 x 900, 1920 x 1080 and the centre of three:
    /// inside its screen, and well under the renderer's per-frame limit.
    #[test]
    fn every_screen_fits_its_screen_and_the_overlay_budget() {
        let mut m = menu();
        // A rig to calibrate: a wheel, and pedals with long names.
        let wheel = calibrate::DeviceSample::new("SIMAGIC Alpha EVO direct drive wheelbase");
        let mut pedals = calibrate::DeviceSample::new("PurrPRO FORMULA PEDALS with a very long product name");
        pedals.axes[2] = -1.0;
        m.poll(vec![wheel.clone(), pedals.clone()], 0.0);
        let walk: [&[Input]; 9] = [
            &[],
            &[Input::Down, Input::Select],
            &[Input::Back, Input::Down, Input::Select],
            &[Input::Back, Input::Down, Input::Select],
            &[Input::Back, Input::Down, Input::Select],
            // The pedals: feet off, the throttle (pressed below), review.
            &[Input::Down, Input::Select],
            &[Input::Select],
            &[Input::Select, Input::Select, Input::Select],
            // The wheel's buttons, waiting for one.
            &[Input::Back, Input::Down, Input::Select],
        ];
        let screens = [Screen::Main, Screen::Track, Screen::Car, Screen::Settings, Screen::Controls, Screen::Calibrate, Screen::Calibrate, Screen::Calibrate, Screen::Calibrate];
        let extras = Extras { toast: Some(("Settings saved to config/controls.toml".into(), 1.0)), loading: Some("LOADING TRACK".into()) };
        for (i, inputs) in walk.into_iter().enumerate() {
            for &input in inputs {
                m.input(input);
                // The throttle and brake pressed between the steps.
                pedals.axes[2] = if m.calibration.as_ref().is_some_and(|c| c.step == Step::Pedal(Pedal::Throttle)) { 0.8 } else { -1.0 };
                pedals.axes[5] = if m.calibration.as_ref().is_some_and(|c| c.step == Step::Pedal(Pedal::Brake)) { 0.8 } else { 0.0 };
                m.poll(vec![wheel.clone(), pedals.clone()], 0.1 * i as f64);
            }
            assert_eq!(m.screen, screens[i]);
            if i == 7 {
                assert_eq!(m.calibration.as_ref().map(|c| c.step), Some(Step::Review));
            }
            for region in [
                Region { window_width: 1600.0, x0: 0.0, width: 1600.0, height: 900.0 },
                Region { window_width: 1920.0, x0: 0.0, width: 1920.0, height: 1080.0 },
                Region { window_width: 5760.0, x0: 1920.0, width: 1920.0, height: 1080.0 },
            ] {
                let mut o = Overlay::new();
                build(&mut o, &m, region, &extras);
                assert!(o.primitives() < 12_000, "{:?}: {} primitives", m.screen, o.primitives());
                // Everything but the shading stays on the menu's screen.
                let (lo, hi) = (region.x0 - 1.5, region.x0 + region.width + 1.5);
                for q in o.quads().iter().filter(|q| q.kind != apex_render::ShapeKind::Solid) {
                    for c in q.corners {
                        assert!(c[0] >= lo && c[0] <= hi && c[1] >= -1.5 && c[1] <= region.height + 1.5, "{:?}: {c:?} off {region:?}", m.screen);
                    }
                }
            }
        }
    }

    /// The text on the track screen fits its panels (the longest names and
    /// the stat values), checked by width.
    #[test]
    fn names_and_values_fit_their_columns() {
        let m = menu();
        let name = TextStyle::new(20.0).weight(0.13);
        let len = TextStyle::new(16.0).weight(0.12);
        for t in &m.tracks {
            assert!(font::text_width(&t.name, name) + font::text_width("9.99 km", len) < 600.0 - 76.0 - 20.0, "{}", t.name);
        }
        let label = TextStyle::new(18.0).weight(0.12);
        for f in Field::ALL {
            assert!(font::text_width(f.label(), label) + font::text_width("\u{2039} Medium \u{203a}", label) < 880.0 - 76.0, "{f:?}");
        }
    }

    /// With 20 tracks and 10 cars the lists scroll: only the rows in view
    /// are drawn, inside their panel, the highlighted one among them, with
    /// a scrollbar; the session options and the engine chart keep their
    /// places.
    #[test]
    fn long_lists_draw_only_the_rows_in_view() {
        let region = Region { window_width: 1920.0, x0: 0.0, width: 1920.0, height: 1080.0 };
        // The list panel: x 96..696, y 200..968; rows from 220.
        // (Below the title, above the key hints along the bottom.)
        let in_list = |q: &apex_render::OverlayQuad| q.corners.iter().all(|c| c[0] > 97.0 && c[0] < 695.0 && c[1] > 180.0 && c[1] < 1000.0);
        let draw = |m: &Menu| {
            let mut o = Overlay::new();
            build(&mut o, m, region, &Extras::default());
            o
        };
        let mut m = crate::menu::tests::long_menu();
        m.input(Input::Down);
        m.input(Input::Select);
        let short = Menu::new(m.tracks[..TRACK_ROWS_SHOWN].to_vec(), m.cars[..4].to_vec(), None, None).unwrap();
        let mut short = short;
        short.input(Input::Down);
        short.input(Input::Select);
        // The same rows drawn for 5 of 20 as for 5 of 5, but a scrollbar.
        let (long, few) = (draw(&m), draw(&short));
        let count = |o: &Overlay| o.quads().iter().filter(|q| in_list(q)).count();
        assert_eq!(count(&long), count(&few) + 2, "the scrollbar's track and thumb");
        for _ in 0..15 {
            m.input(Input::Down);
        }
        assert_eq!((m.track, m.track_scroll), (15, 16 + 1 - TRACK_ROWS_SHOWN));
        let o = draw(&m);
        for q in o.quads().iter().filter(|q| in_list(q)) {
            for c in q.corners {
                assert!(c[1] >= 199.0 && c[1] <= 969.0, "{c:?} outside the list's panel");
            }
        }
        // The highlight's band sits on the highlighted track's row: the
        // last but one shown.
        let band = o.quads().iter().find(|q| q.colors[0] == HILITE).expect("a highlight");
        let top = band.corners[0][1] + 1.0;
        assert!((top - (220.0 + 76.0 * (TRACK_ROWS_SHOWN - 2) as f32)).abs() < 1e-3, "{top}");
        // The car screen: 10 cars, 4 in view, the chart where it was.
        let mut m = crate::menu::tests::long_menu();
        for i in [Input::Down, Input::Down, Input::Select, Input::Down, Input::Down, Input::Down, Input::Down, Input::Down] {
            m.input(i);
        }
        assert_eq!((m.car, m.car_scroll), (5, 3));
        let o = draw(&m);
        let band = o.quads().iter().find(|q| q.colors[0] == HILITE).expect("a highlight");
        assert!((band.corners[0][1] + 1.0 - (220.0 + 76.0 * 2.0)).abs() < 1e-3);
        assert!(o.quads().iter().filter(|q| in_list(q)).all(|q| q.corners.iter().all(|c| c[1] >= 199.0 && c[1] <= 969.0)));
    }
}
