//! Strip charts as overlay rectangles: one strip per channel, stacked,
//! newest data at the right edge. Each pixel column is drawn as a bar from
//! the column's minimum to its maximum (joined to its neighbours), so a
//! one-sample spike is never lost however many samples share a pixel.

use crate::store::{Store, Streams};
use apex_render::Overlay;

const BACKGROUND: [f32; 4] = [0.006, 0.007, 0.009, 1.0];
const STRIP: [f32; 4] = [0.018, 0.020, 0.025, 1.0];
const GRID: [f32; 4] = [0.05, 0.05, 0.06, 1.0];
const ZERO: [f32; 4] = [0.12, 0.12, 0.13, 1.0];
const TEXT: [f32; 4] = [0.75, 0.75, 0.75, 1.0];
const DIM: [f32; 4] = [0.30, 0.30, 0.32, 1.0];
const WARN: [f32; 4] = [0.9, 0.25, 0.05, 1.0];
/// Behind labels, so a trace running under one does not hide it.
const LABEL_BACK: [f32; 4] = [0.018, 0.020, 0.025, 0.8];
/// Trace colours, cycled per strip (linear RGB).
const TRACES: [[f32; 4]; 6] = [
    [0.05, 0.45, 1.0, 1.0],
    [1.0, 0.35, 0.02, 1.0],
    [0.1, 0.75, 0.15, 1.0],
    [0.85, 0.12, 0.6, 1.0],
    [0.9, 0.75, 0.02, 1.0],
    [0.05, 0.7, 0.75, 1.0],
];

/// What the status line says besides the store's counters.
#[derive(Debug, Clone, Copy)]
pub struct Status<'a> {
    pub listening: &'a str,
    pub paused: bool,
}

/// Compact number: about four significant digits, no exponent for the
/// ranges telemetry carries.
pub fn format_value(v: f64) -> String {
    if !v.is_finite() {
        return "-".into();
    }
    let a = v.abs();
    if a >= 10_000.0 {
        format!("{v:.0}")
    } else if a >= 100.0 {
        format!("{v:.1}")
    } else if a >= 1.0 {
        format!("{v:.2}")
    } else {
        format!("{v:.3}")
    }
}

/// The vertical scale for a strip: the visible range padded by 5 %,
/// widened around a flat line so it still draws mid-strip.
pub fn scale(range: Option<(f64, f64)>) -> (f64, f64) {
    match range {
        None => (-1.0, 1.0),
        Some((lo, hi)) if hi - lo < 1e-9 * (1.0 + lo.abs().max(hi.abs())) => {
            let pad = 0.5 * lo.abs().max(1e-3);
            (lo - pad, hi + pad)
        }
        Some((lo, hi)) => {
            let pad = 0.05 * (hi - lo);
            (lo - pad, hi + pad)
        }
    }
}

/// Draw the whole window: status line on top, then one strip per selected
/// (lane, channel). Each strip's time axis ends at its own lane's newest row.
pub fn draw(o: &mut Overlay, streams: &Streams, selected: &[(usize, usize)], status: Status, width: f32, height: f32) {
    let store = streams.primary();
    let px = (height / 540.0).clamp(1.0, 3.0).round();
    let line = 9.0 * px;
    let margin = 4.0 * px;
    o.rect(0.0, 0.0, width, height, BACKGROUND);

    // Status line.
    let mut x = margin;
    let header = match store.session() {
        None => format!("WAITING FOR TELEMETRY ON {}", status.listening),
        Some(s) => {
            let loss = if store.received + store.lost > 0 {
                100.0 * store.lost as f64 / (store.received + store.lost) as f64
            } else {
                0.0
            };
            format!(
                "STREAM {s:08X}  {:.0} HZ  {} CHANNELS  RECEIVED {}  LOST {} ({loss:.2}%)  WINDOW {:.0} S",
                store.rate_hz(),
                store.channels().len(),
                store.received,
                store.lost,
                store.window
            )
        }
    };
    x += o.text(x, margin, px, &header, TEXT);
    for (lane, st) in streams.lanes().iter().enumerate().skip(1).filter(|(_, st)| st.session().is_some()) {
        let lane_text = format!("  LANE {lane}: {} CH {:.0} HZ RECEIVED {} LOST {}", st.channels().len(), st.rate_hz(), st.received, st.lost);
        x += o.text(x, margin, px, &lane_text, TEXT);
    }
    if status.paused {
        o.text(x + 4.0 * margin, margin, px, "PAUSED (SPACE)", WARN);
    }

    let top = margin + line + margin;
    let n = selected.len().max(1) as f32;
    let strip_h = ((height - top - margin) / n - margin).max(4.0 * line);
    let plot_x = margin;
    let plot_w = (width - 2.0 * margin).max(1.0);
    for (k, &(lane, ch)) in selected.iter().enumerate() {
        let y = top + k as f32 * (strip_h + margin);
        if y + strip_h > height {
            break;
        }
        let Some(st) = streams.lane(lane) else { continue };
        draw_strip(o, st, ch, TRACES[k % TRACES.len()], plot_x, y, plot_w, strip_h, px);
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_strip(o: &mut Overlay, store: &Store, ch: usize, color: [f32; 4], x: f32, y: f32, w: f32, h: f32, px: f32) {
    o.rect(x, y, w, h, STRIP);
    // Vertical grid: one line per second, moving with the data.
    if let Some(t_end) = store.latest_time() {
        let t0 = t_end - store.window;
        let mut t = t0.ceil();
        while t <= t_end {
            let gx = x + ((t - t0) / store.window) as f32 * w;
            o.rect(gx.floor(), y, 1.0, h, GRID);
            t += 1.0;
        }
    }
    let (lo, hi) = scale(store.range(ch));
    let to_y = |v: f64| y + h - ((v - lo) / (hi - lo)) as f32 * h;
    if lo < 0.0 && hi > 0.0 {
        o.rect(x, to_y(0.0).floor(), w, 1.0, ZERO);
    }

    // Trace: one bar per column (2 px wide on wide windows).
    let col_w = if w > 1200.0 { 2.0 } else { 1.0 };
    let n = (w / col_w) as usize;
    let mut prev: Option<(f32, f32)> = None;
    for (i, bin) in store.bins(ch, n).into_iter().enumerate() {
        let Some((vmin, vmax)) = bin else {
            prev = None;
            continue;
        };
        let (mut top, mut bottom) = (to_y(vmax), to_y(vmin));
        // Join to the previous column so steep edges stay continuous.
        if let Some((pt, pb)) = prev {
            top = top.min(pb);
            bottom = bottom.max(pt);
        }
        prev = Some((to_y(vmax), to_y(vmin)));
        let top = top.clamp(y, y + h);
        let bottom = bottom.clamp(y, y + h);
        o.rect(x + i as f32 * col_w, top, col_w, (bottom - top).max(px), color);
    }

    // Labels: name and unit, latest value; scale at the corners.
    let c = &store.channels()[ch];
    let m = 3.0 * px;
    let name = format!("{} [{}]", c.name, c.unit);
    let value = store.latest(ch).map(format_value);
    let hi_s = format_value(hi);
    let lo_s = format_value(lo);
    let label_w = 10.0 * px
        + Overlay::text_width(&name, px)
        + value.as_ref().map_or(0.0, |v| 4.0 * m + Overlay::text_width(v, px));
    let back = |o: &mut Overlay, lx: f32, ly: f32, lw: f32| o.rect(lx - px, ly - px, lw + 2.0 * px, 9.0 * px, LABEL_BACK);
    back(o, x + m, y + m, label_w);
    back(o, x + w - m - Overlay::text_width(&hi_s, px), y + m, Overlay::text_width(&hi_s, px));
    back(o, x + w - m - Overlay::text_width(&lo_s, px), y + h - m - 7.0 * px, Overlay::text_width(&lo_s, px));
    // A colour swatch, then the name in plain text (keeps the trace's
    // colour for the trace alone).
    o.rect(x + m, y + m, 7.0 * px, 7.0 * px, color);
    let mut lx = x + m + 10.0 * px;
    lx += o.text(lx, y + m, px, &name, TEXT);
    if let Some(v) = &value {
        o.text(lx + 4.0 * m, y + m, px, v, TEXT);
    }
    o.text(x + w - m - Overlay::text_width(&hi_s, px), y + m, px, &hi_s, DIM);
    o.text(x + w - m - Overlay::text_width(&lo_s, px), y + h - m - 7.0 * px, px, &lo_s, DIM);
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_core::telemetry::Channel;
    use apex_core::telemetry::stream::Message;

    #[test]
    fn values_read_compactly() {
        assert_eq!(format_value(6543.21), "6543.2");
        assert_eq!(format_value(-12.345), "-12.35");
        assert_eq!(format_value(0.01234), "0.012");
        assert_eq!(format_value(f64::NAN), "-");
    }

    #[test]
    fn scale_pads_and_never_collapses() {
        assert_eq!(scale(Some((0.0, 10.0))), (-0.5, 10.5));
        let (lo, hi) = scale(Some((3.0, 3.0)));
        assert!(lo < 3.0 && hi > 3.0);
        let (lo, hi) = scale(Some((0.0, 0.0)));
        assert!(lo < 0.0 && hi > 0.0);
    }

    #[test]
    fn trace_spans_the_strip_and_keeps_the_spike() {
        let mut st = Store::new(1.0);
        st.ingest(Message::Schema { session: 1, lane: 0, rate_hz: 1000.0, channels: vec![Channel::new("x", "N m")] });
        // 1 s ramp from -1 to 1, with a spike to 3 at 0.5 s.
        let seqs: Vec<u64> = (0..=1000).collect();
        let values = seqs.iter().map(|&s| if s == 500 { 3.0 } else { s as f64 / 500.0 - 1.0 }).collect();
        st.ingest(Message::Rows { session: 1, lane: 0, width: 1, seqs, values });
        let mut o = Overlay::new();
        let (x, y, w, h) = (0.0, 100.0, 500.0, 200.0);
        draw_strip(&mut o, &st, 0, TRACES[0], x, y, w, h, 1.0);
        let trace: Vec<_> = o.rects().iter().filter(|r| r.color == TRACES[0] && r.w == 1.0 && r.x < w).collect();
        assert!(trace.len() >= 499, "one bar per column, got {}", trace.len());
        // The spike reaches the top of the scale (3 + 5 % padding of 4).
        let (lo, hi) = scale(Some((-1.0, 3.0)));
        let spike_top = y + h - ((3.0 - lo) / (hi - lo)) as f32 * h;
        let top = trace.iter().map(|r| r.y).fold(f32::MAX, f32::min);
        assert!((top - spike_top).abs() < 1.0, "{top} vs {spike_top}");
        // The ramp starts at the bottom left and ends at the right.
        let first = trace.iter().min_by(|a, b| a.x.total_cmp(&b.x)).unwrap();
        let last = trace.iter().max_by(|a, b| a.x.total_cmp(&b.x)).unwrap();
        assert!(first.x < 2.0 && last.x > w - 2.0);
        assert!(first.y + first.h > last.y + last.h, "rises left to right");
        // Everything stays inside the strip.
        assert!(o.rects().iter().all(|r| r.y >= y - 0.01 && r.y + r.h <= y + h + 0.01));
    }

    #[test]
    fn full_window_fits_the_renderer_budget() {
        // 30 channels at 1 kHz, six strips on a 2560 x 1440 window.
        let names: Vec<Channel> = (0..30).map(|i| Channel::new(format!("ch_{i}"), "-")).collect();
        let mut st = Streams::new(10.0);
        st.ingest(Message::Schema { session: 1, lane: 0, rate_hz: 1000.0, channels: names });
        let seqs: Vec<u64> = (0..10_000).collect();
        let values = seqs.iter().flat_map(|&s| (0..30).map(move |c| ((s + c) as f64 * 0.37).sin())).collect();
        st.ingest(Message::Rows { session: 1, lane: 0, width: 30, seqs: seqs.clone(), values });
        // Plus the FFB lane, two of whose channels are plotted.
        let ffb: Vec<Channel> = (0..10).map(|i| Channel::new(format!("ffb_{i}"), "-")).collect();
        st.ingest(Message::Schema { session: 1, lane: 1, rate_hz: 1000.0, channels: ffb });
        let values = seqs.iter().flat_map(|&s| (0..10).map(move |c| ((s + c) as f64 * 0.11).cos())).collect();
        st.ingest(Message::Rows { session: 1, lane: 1, width: 10, seqs, values });
        let mut o = Overlay::new();
        let selected = [(0, 0), (0, 1), (0, 2), (0, 3), (1, 1), (1, 2)];
        draw(&mut o, &st, &selected, Status { listening: "x", paused: false }, 2560.0, 1440.0);
        // apex-render draws at most 16384 overlay rectangles.
        assert!(o.rects().len() < 16_384, "{} rects", o.rects().len());
    }
}
