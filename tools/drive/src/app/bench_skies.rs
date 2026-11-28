use super::AnyResult;
use super::display::DisplayArgs;

pub(crate) struct BenchSky {
    pub(crate) name: &'static str,
    pub(crate) date: &'static str,
    pub(crate) time: &'static str,
}

pub(crate) const BENCH_SKIES: [BenchSky; 3] = [
    BenchSky { name: "june", date: "06-20", time: "14:00" },
    BenchSky { name: "january", date: "01-15", time: "14:00" },
    BenchSky { name: "evening", date: "06-20", time: "20:00" },
];
const BENCH_DEFAULT_SKIES: usize = 2;

pub(crate) fn bench_skies(display: &DisplayArgs) -> AnyResult<Vec<&'static BenchSky>> {
    let by_hand = display.date.is_some() || display.time.is_some() || display.sun.is_some();
    match display.skies.as_deref() {
        None if by_hand => Ok(Vec::new()),
        Some(_) if by_hand => Err("bench: --skies or --date/--time/--sun, not both".into()),
        None => Ok(BENCH_SKIES[..BENCH_DEFAULT_SKIES].iter().collect()),
        Some("all") => Ok(BENCH_SKIES.iter().collect()),
        Some(list) => list
            .split(',')
            .map(|n| {
                BENCH_SKIES.iter().find(|s| s.name == n.trim()).ok_or_else(|| {
                    let names: Vec<&str> = BENCH_SKIES.iter().map(|s| s.name).collect();
                    format!("bench: no sky {n:?} (--skies takes {} or all)", names.join(", ")).into()
                })
            })
            .collect(),
    }
}
