use apex_core::fmath::PortableMath;
use std::fmt::Write as _;

const WIDTH: f64 = 720.0;
const HEIGHT: f64 = 420.0;
const LEFT: f64 = 70.0;
const RIGHT: f64 = 160.0;
const TOP: f64 = 40.0;
const BOTTOM: f64 = 52.0;
const COLOURS: [&str; 6] = ["#1f5f9e", "#b5482b", "#2f7d4a", "#6d4f9c", "#8a6d1f", "#4a4a4a"];
const BAND_FILL: &str = "#7a8a99";

pub struct Series {
    pub name: String,
    pub points: Vec<(f64, f64)>,
    pub markers: bool,
}

pub struct Band {
    pub label: String,
    pub low: f64,
    pub high: f64,
}

pub struct Chart {
    pub title: String,
    pub x_label: String,
    pub y_label: String,
    pub log_x: bool,
    pub series: Vec<Series>,
    pub y_bands: Vec<Band>,
    pub x_bands: Vec<Band>,
}

impl Series {
    pub fn line(name: impl Into<String>, points: Vec<(f64, f64)>) -> Self {
        Self { name: name.into(), points, markers: false }
    }

    pub fn dots(name: impl Into<String>, points: Vec<(f64, f64)>) -> Self {
        Self { name: name.into(), points, markers: true }
    }
}

impl Band {
    pub fn new(label: impl Into<String>, low: f64, high: f64) -> Self {
        Self { label: label.into(), low, high }
    }
}

impl Chart {
    pub fn new(title: impl Into<String>, x_label: impl Into<String>, y_label: impl Into<String>) -> Self {
        Self { title: title.into(), x_label: x_label.into(), y_label: y_label.into(), log_x: false, series: Vec::new(), y_bands: Vec::new(), x_bands: Vec::new() }
    }

    pub fn log_x(mut self) -> Self {
        self.log_x = true;
        self
    }

    pub fn with(mut self, s: Series) -> Self {
        self.series.push(s);
        self
    }

    pub fn y_band(mut self, b: Band) -> Self {
        self.y_bands.push(b);
        self
    }

    pub fn x_band(mut self, b: Band) -> Self {
        self.x_bands.push(b);
        self
    }

    fn fx(&self, x: f64) -> f64 {
        if self.log_x { x.plog10() } else { x }
    }

    pub fn svg(&self) -> String {
        let finite = |v: &f64| v.is_finite();
        let xs = self.series.iter().flat_map(|s| s.points.iter().map(|p| self.fx(p.0))).chain(self.x_bands.iter().flat_map(|b| [self.fx(b.low), self.fx(b.high)])).filter(finite);
        let ys = self.series.iter().flat_map(|s| s.points.iter().map(|p| p.1)).chain(self.y_bands.iter().flat_map(|b| [b.low, b.high])).filter(finite);
        let (x0, x1) = padded(extent(xs), 0.0);
        let (y0, y1) = padded(extent(ys), 0.05);
        let (pw, ph) = (WIDTH - LEFT - RIGHT, HEIGHT - TOP - BOTTOM);
        let px = |x: f64| LEFT + (self.fx(x) - x0) / (x1 - x0) * pw;
        let py = |y: f64| TOP + (1.0 - (y - y0) / (y1 - y0)) * ph;

        let mut s = String::new();
        let _ = writeln!(s, r##"<svg xmlns="http://www.w3.org/2000/svg" width="{WIDTH}" height="{HEIGHT}" viewBox="0 0 {WIDTH} {HEIGHT}" font-family="IBM Plex Sans, Segoe UI, sans-serif" font-size="11" fill="#222">"##);
        let _ = writeln!(s, r##"<rect width="{WIDTH}" height="{HEIGHT}" fill="#fbfbfa"/>"##);
        let _ = writeln!(s, r#"<text x="{LEFT}" y="22" font-size="13" font-weight="600">{}</text>"#, escape(&self.title));
        let _ = writeln!(s, r#"<clipPath id="plot"><rect x="{LEFT}" y="{TOP}" width="{pw}" height="{ph}"/></clipPath>"#);
        for (i, b) in self.y_bands.iter().enumerate() {
            let (top, bottom) = (py(b.high.min(y1)), py(b.low.max(y0)));
            let _ = writeln!(s, r#"<rect x="{LEFT}" y="{top:.1}" width="{pw}" height="{:.1}" fill="{BAND_FILL}" fill-opacity="0.16"/>"#, (bottom - top).max(0.0));
            let _ = writeln!(s, r##"<text x="{:.1}" y="{:.1}" fill="#556" font-size="10">{}</text>"##, LEFT + 4.0 + 150.0 * i as f64, top + 11.0, escape(&b.label));
        }
        for b in &self.x_bands {
            let (l, r) = (px(b.low).max(LEFT), px(b.high).min(LEFT + pw));
            let _ = writeln!(s, r#"<rect x="{l:.1}" y="{TOP}" width="{:.1}" height="{ph}" fill="{BAND_FILL}" fill-opacity="0.16"/>"#, (r - l).max(0.0));
            let _ = writeln!(s, r##"<text x="{:.1}" y="{:.1}" fill="#556" font-size="10">{}</text>"##, l + 3.0, TOP + 11.0, escape(&b.label));
        }
        for t in ticks(y0, y1) {
            let y = py(t);
            let _ = writeln!(s, r##"<line x1="{LEFT}" x2="{:.1}" y1="{y:.1}" y2="{y:.1}" stroke="#ddd"/>"##, LEFT + pw);
            let _ = writeln!(s, r#"<text x="{:.1}" y="{:.1}" text-anchor="end">{}</text>"#, LEFT - 6.0, y + 4.0, label(t));
        }
        let x_ticks: Vec<(f64, f64)> = if self.log_x { log_ticks(x0, x1) } else { ticks(x0, x1).into_iter().map(|t| (t, t)).collect() };
        for (at, value) in x_ticks {
            let x = LEFT + (at - x0) / (x1 - x0) * pw;
            let _ = writeln!(s, r##"<line x1="{x:.1}" x2="{x:.1}" y1="{TOP}" y2="{:.1}" stroke="#ddd"/>"##, TOP + ph);
            let _ = writeln!(s, r#"<text x="{x:.1}" y="{:.1}" text-anchor="middle">{}</text>"#, TOP + ph + 16.0, label(value));
        }
        if y0 < 0.0 && y1 > 0.0 {
            let _ = writeln!(s, r##"<line x1="{LEFT}" x2="{:.1}" y1="{:.1}" y2="{:.1}" stroke="#999"/>"##, LEFT + pw, py(0.0), py(0.0));
        }
        let _ = writeln!(s, r##"<rect x="{LEFT}" y="{TOP}" width="{pw}" height="{ph}" fill="none" stroke="#888"/>"##);
        let _ = writeln!(s, r#"<text x="{:.1}" y="{:.1}" text-anchor="middle">{}</text>"#, LEFT + 0.5 * pw, HEIGHT - 14.0, escape(&self.x_label));
        let _ = writeln!(s, r#"<text transform="translate(18 {:.1}) rotate(-90)" text-anchor="middle">{}</text>"#, TOP + 0.5 * ph, escape(&self.y_label));
        for (i, series) in self.series.iter().enumerate() {
            let colour = COLOURS[i % COLOURS.len()];
            let pts: Vec<String> = series.points.iter().filter(|p| p.0.is_finite() && p.1.is_finite()).map(|p| format!("{:.1},{:.1}", px(p.0), py(p.1))).collect();
            let _ = writeln!(s, r#"<polyline clip-path="url(#plot)" fill="none" stroke="{colour}" stroke-width="1.6" points="{}"/>"#, pts.join(" "));
            if series.markers {
                for p in &pts {
                    let (x, y) = p.split_once(',').unwrap_or(("0", "0"));
                    let _ = writeln!(s, r#"<circle cx="{x}" cy="{y}" r="2.6" fill="{colour}"/>"#);
                }
            }
            let ly = TOP + 8.0 + 18.0 * i as f64;
            let lx = LEFT + pw + 12.0;
            let _ = writeln!(s, r#"<line x1="{lx:.1}" x2="{:.1}" y1="{ly:.1}" y2="{ly:.1}" stroke="{colour}" stroke-width="2"/>"#, lx + 18.0);
            let _ = writeln!(s, r#"<text x="{:.1}" y="{:.1}">{}</text>"#, lx + 24.0, ly + 4.0, escape(&series.name));
        }
        s.push_str("</svg>\n");
        s
    }
}

fn extent(values: impl Iterator<Item = f64>) -> (f64, f64) {
    values.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| (lo.min(v), hi.max(v)))
}

fn padded((lo, hi): (f64, f64), share: f64) -> (f64, f64) {
    if !lo.is_finite() || !hi.is_finite() {
        return (0.0, 1.0);
    }
    if hi - lo < 1e-9 {
        return (lo - 0.5, hi + 0.5);
    }
    let pad = share * (hi - lo);
    (lo - pad, hi + pad)
}

fn ticks(lo: f64, hi: f64) -> Vec<f64> {
    let raw = (hi - lo) / 6.0;
    let mag = 10f64.ppowf(raw.plog10().floor());
    let step = [1.0, 2.0, 2.5, 5.0, 10.0].iter().map(|m| m * mag).find(|s| *s >= raw).unwrap_or(10.0 * mag);
    let first = (lo / step - 1e-9).ceil() as i64;
    let last = (hi / step + 1e-9).floor() as i64;
    (first..=last).map(|k| k as f64 * step).collect()
}

fn log_ticks(lo: f64, hi: f64) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for decade in (lo.floor() as i32)..=(hi.ceil() as i32) {
        for m in [1.0, 2.0, 5.0] {
            let v = m * 10f64.powi(decade);
            let at = v.plog10();
            if (lo..=hi).contains(&at) {
                out.push((at, v));
            }
        }
    }
    out
}

fn label(v: f64) -> String {
    if v == 0.0 {
        return "0".into();
    }
    let s = format!("{v:.3}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

fn escape(s: &str) -> String {
    s.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_chart_draws_each_series_band_and_legend() {
        let svg = Chart::new("t <1>", "x", "y")
            .with(Series::line("a", vec![(0.0, 0.0), (1.0, 2.0)]))
            .with(Series::dots("b", vec![(0.5, 1.0)]))
            .y_band(Band::new("band", 0.5, 1.5))
            .svg();
        assert_eq!(svg.matches("<polyline").count(), 2);
        assert_eq!(svg.matches("<circle").count(), 1);
        assert!(svg.contains("t &lt;1&gt;"));
        assert!(svg.contains(">band<"));
    }

    #[test]
    fn ticks_are_round_numbers_inside_the_range() {
        let rounded: Vec<f64> = ticks(0.0, 1.2).iter().map(|t| (t * 1e6).round() / 1e6).collect();
        assert_eq!(rounded, vec![0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.2]);
        assert_eq!(log_ticks(-0.7, 0.61).iter().map(|t| t.1).collect::<Vec<_>>(), vec![0.2, 0.5, 1.0, 2.0]);
    }
}
