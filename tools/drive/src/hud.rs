//! On-screen HUD: speed, gear, rpm, driver inputs, force-feedback level and
//! clipping, lap and sector times, lap validity. Laid out in pixels on the centre screen (laps top
//! left, car and inputs bottom right), scaled with its height (designed at
//! 1080 px).

use crate::scene::shift_light_rpm;
use apex_render::Overlay;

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

pub const WHITE: [f32; 4] = [0.85, 0.85, 0.85, 1.0];
const DIM: [f32; 4] = [0.5, 0.5, 0.5, 1.0];
const PANEL: [f32; 4] = [0.0, 0.0, 0.0, 0.7];
const TRACK: [f32; 4] = [0.08, 0.08, 0.08, 0.9];
pub const GREEN: [f32; 4] = [0.05, 0.65, 0.08, 1.0];
pub const YELLOW: [f32; 4] = [0.9, 0.6, 0.0, 1.0];
pub const RED: [f32; 4] = [0.85, 0.03, 0.02, 1.0];
const BLUE: [f32; 4] = [0.08, 0.25, 0.9, 1.0];
const AMBER: [f32; 4] = [0.8, 0.45, 0.03, 1.0];

/// Draw the HUD into the screen region starting at pixel column `x0`,
/// `width` x `height` pixels (the centre screen on a triple setup).
pub fn build(o: &mut Overlay, d: &HudData, x0: f32, width: f32, height: f32) {
    let k = (height / 1080.0).max(0.4);

    // Lap panel, top left.
    let (lx, ly) = (x0 + 30.0 * k, 30.0 * k);
    let lw = 340.0 * k;
    o.rect(lx, ly, lw, 168.0 * k, PANEL);
    let px = 4.0 * k;
    let row = |i: f32| ly + 16.0 * k + i * 38.0 * k;
    let lap = if d.lap.number == 0 { "LAP -".to_string() } else { format!("LAP {}", d.lap.number) };
    o.text(lx + 16.0 * k, row(0.0), px, &lap, WHITE);
    if d.lap.invalid {
        let tw = Overlay::text_width("INVALID", 3.0 * k);
        o.text(lx + lw - 16.0 * k - tw, row(0.0) + 4.0 * k, 3.0 * k, "INVALID", RED);
    }
    for (i, (label, t)) in [("TIME", d.lap.current), ("LAST", d.lap.last), ("BEST", d.lap.best)].into_iter().enumerate() {
        let y = row(i as f32 + 1.0);
        o.text(lx + 16.0 * k, y, px, label, DIM);
        o.text(lx + 130.0 * k, y, px, &lap_text(t), if i == 0 && d.lap.invalid { RED } else { WHITE });
    }
    // Sectors under it: this lap's so far (green when a personal best),
    // the last lap's dimmed until replaced.
    let (sy, sw) = (ly + 176.0 * k, lw / 3.0);
    o.rect(lx, sy, lw, 50.0 * k, PANEL);
    for (i, s) in d.lap.sectors.iter().enumerate() {
        let x = lx + i as f32 * sw + 12.0 * k;
        o.text(x, sy + 8.0 * k, 2.0 * k, &format!("S{}", i + 1), DIM);
        let color = match (s.this_lap, s.best) {
            (true, true) => GREEN,
            (true, false) => WHITE,
            (false, _) => DIM,
        };
        // 2.5 px per font pixel: six characters fit the column.
        o.text(x, sy + 24.0 * k, 2.5 * k, &sector_text(s.time), color);
    }

    // Main panel, bottom right (clear of the car's own dash and nose).
    let (pw, ph) = (520.0 * k, 200.0 * k);
    let (x, y) = (x0 + width - pw - 30.0 * k, height - ph - 30.0 * k);
    o.rect(x, y, pw, ph, PANEL);

    // Rev bar across the top: green, yellow near the shift point, red at
    // the limiter (the same bands as the dash lights).
    let (bx, bw) = (x + 16.0 * k, pw - 32.0 * k);
    o.rect(bx, y + 14.0 * k, bw, 16.0 * k, TRACK);
    let limit = d.rev_limit.max(1.0);
    let fill = (d.rpm / limit).clamp(0.0, 1.0) as f32;
    let rev_color = if d.rpm >= shift_light_rpm(limit, 7) {
        RED
    } else if d.rpm >= shift_light_rpm(limit, 4) {
        YELLOW
    } else {
        GREEN
    };
    o.rect(bx, y + 14.0 * k, bw * fill, 16.0 * k, rev_color);
    o.text(bx, y + 38.0 * k, 3.0 * k, &format!("{:.0} RPM", d.rpm), WHITE);

    // Gear (large) and speed.
    let gear_color = if d.stalled || d.grinding { RED } else { WHITE };
    o.text(x + 24.0 * k, y + 64.0 * k, 14.0 * k, &gear_text(d.gear), gear_color);
    let speed = format!("{:3.0}", d.speed_kmh.abs());
    o.text(x + 120.0 * k, y + 64.0 * k, 8.0 * k, &speed, WHITE);
    o.text(x + 120.0 * k, y + 130.0 * k, 3.0 * k, "KM/H", DIM);
    if d.cranking {
        o.text(x + 24.0 * k, y + 174.0 * k, 3.0 * k, "CRANK", YELLOW);
    } else if d.stalled || d.grinding {
        o.text(x + 24.0 * k, y + 174.0 * k, 3.0 * k, if d.stalled { "STALL" } else { "GRIND" }, RED);
    }

    // Steering: a bar from the centre towards the side the wheel is turned,
    // full at the car's lock.
    let (sx, sw, sy, sh) = (x + 120.0 * k, 170.0 * k, y + 172.0 * k, 10.0 * k);
    o.rect(sx, sy, sw, sh, TRACK);
    let lock = d.steering_lock_deg.max(1.0);
    let s = (d.steering_deg / lock).clamp(-1.0, 1.0) as f32 * 0.5 * sw;
    let centre = sx + 0.5 * sw;
    // + is left: the bar grows to the left of centre.
    if s > 0.0 {
        o.rect(centre - s, sy, s, sh, WHITE);
    } else {
        o.rect(centre, sy, -s, sh, WHITE);
    }
    o.rect(centre - 1.0 * k, sy - 4.0 * k, 2.0 * k, sh + 8.0 * k, AMBER);

    // Pedal bars: clutch, brake, throttle, then force feedback.
    let (top, bar_h) = (y + 56.0 * k, 110.0 * k);
    let vbar = |o: &mut Overlay, bx: f32, w: f32, v: f64, color: [f32; 4], label: &str, label_color: [f32; 4]| {
        o.rect(bx, top, w, bar_h, TRACK);
        let f = v.clamp(0.0, 1.0) as f32 * bar_h;
        o.rect(bx, top + bar_h - f, w, f, color);
        let lw = Overlay::text_width(label, 3.0 * k);
        o.text(bx + 0.5 * (w - lw), y + 174.0 * k, 3.0 * k, label, label_color);
    };
    match d.clutch {
        Some(c) => vbar(o, x + 330.0 * k, 26.0 * k, c, BLUE, "C", DIM),
        None => vbar(o, x + 330.0 * k, 26.0 * k, 0.0, BLUE, "A", DIM),
    }
    vbar(o, x + 370.0 * k, 26.0 * k, d.brake, RED, "B", DIM);
    vbar(o, x + 410.0 * k, 26.0 * k, d.throttle, GREEN, "T", DIM);
    match d.ffb {
        Some(f) => {
            let (color, label) = if f.clipping { (RED, RED) } else { (AMBER, DIM) };
            vbar(o, x + 462.0 * k, 34.0 * k, f.level, color, "FFB", label);
            if f.clip_share >= 0.0005 || f.clipping {
                let text = format!("CLIP {:.1}%", f.clip_share * 100.0);
                let tw = Overlay::text_width(&text, 3.0 * k);
                o.text(x + pw - 16.0 * k - tw, y + 38.0 * k, 3.0 * k, &text, if f.clipping { RED } else { DIM });
            }
        }
        None => vbar(o, x + 462.0 * k, 34.0 * k, 0.0, AMBER, "FFB", DIM),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
            ..Default::default()
        }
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

    #[test]
    fn hud_stays_inside_its_screen() {
        // Centre screen of a 3 x 1920 x 1080 window, and a small window.
        for (x0, w, h) in [(1920.0, 1920.0, 1080.0), (0.0, 800.0, 450.0)] {
            let mut o = Overlay::new();
            build(&mut o, &sample(), x0, w, h);
            assert!(o.rects().len() > 100);
            for r in o.rects() {
                assert!(r.x >= x0 && r.x + r.w <= x0 + w && r.y >= 0.0 && r.y + r.h <= h, "{r:?} outside {x0} {w} {h}");
            }
        }
    }

    #[test]
    fn bars_follow_the_inputs() {
        let filled = |d: &HudData, color: [f32; 4]| -> f32 {
            let mut o = Overlay::new();
            build(&mut o, d, 0.0, 1920.0, 1080.0);
            o.rects().iter().filter(|r| r.color == color && r.w < 40.0 && r.h > 20.0).map(|r| r.h).sum()
        };
        let mut d = sample();
        d.throttle = 0.5;
        assert!((filled(&d, GREEN) - 55.0).abs() < 1e-3, "half of the 110 px bar");
        d.throttle = 1.0;
        assert!((filled(&d, GREEN) - 110.0).abs() < 1e-3);
        d.brake = 0.25;
        assert!((filled(&d, RED) - 27.5).abs() < 1e-3);
    }

    #[test]
    fn rev_bar_changes_colour_with_the_dash_lights() {
        let colour = |rpm: f64| {
            let mut o = Overlay::new();
            let d = HudData { rpm, ..sample() };
            build(&mut o, &d, 0.0, 1920.0, 1080.0);
            // The rev bar's fill: 16 px tall, after its dark track.
            o.rects().iter().filter(|r| r.h == 16.0).nth(1).map(|r| r.color)
        };
        let limit = sample().rev_limit;
        for (i, below, at) in [(4, GREEN, YELLOW), (7, YELLOW, RED)] {
            let rpm = shift_light_rpm(limit, i);
            assert_eq!(colour(rpm - 1.0), Some(below), "light {i}");
            assert_eq!(colour(rpm), Some(at), "light {i}");
        }
    }

    #[test]
    fn clipping_turns_the_ffb_meter_red_and_shows_the_share() {
        let red_rects = |d: &HudData| {
            let mut o = Overlay::new();
            build(&mut o, d, 0.0, 1920.0, 1080.0);
            o.rects().iter().filter(|r| r.color == RED).count()
        };
        let mut d = sample();
        assert_eq!(red_rects(&d), 0);
        d.ffb = Some(FfbMeter { level: 1.3, clipping: true, clip_share: 0.02 });
        // Bar, "FFB" label and "CLIP 2.0%" text all red.
        assert!(red_rects(&d) > 20, "{}", red_rects(&d));
    }

    /// An invalid lap shows INVALID and its time in red; a personal-best
    /// sector is green, the last lap's sectors dim.
    #[test]
    fn lap_panel_shows_validity_and_sectors() {
        let colours = |d: &HudData, color: [f32; 4]| {
            let mut o = Overlay::new();
            build(&mut o, d, 0.0, 1920.0, 1080.0);
            // Lap panel text only (top left, small rects).
            o.rects().iter().filter(|r| r.color == color && r.y < 260.0 && r.x < 400.0 && r.w < 10.0).count()
        };
        // A sector time fits its third of the 340 px panel.
        assert!(12.0 + Overlay::text_width("88.888", 2.5) < 340.0 / 3.0);
        let mut d = sample();
        assert_eq!(colours(&d, RED), 0);
        assert_eq!(colours(&d, GREEN), 0);
        let dim = colours(&d, DIM);
        d.lap.invalid = true;
        assert!(colours(&d, RED) > 40, "INVALID and the time: {}", colours(&d, RED));
        d.lap.invalid = false;
        d.lap.sectors[0].best = true;
        assert!(colours(&d, GREEN) > 10);
        d.lap.sectors[1].this_lap = true;
        assert!(colours(&d, DIM) < dim, "this lap's sector 2 is no longer dimmed");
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
