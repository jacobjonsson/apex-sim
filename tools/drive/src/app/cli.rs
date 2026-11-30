pub(crate) const USAGE: &str = "usage: drive [COMMAND] [OPTIONS]

  (no command)               drive: wheel, pedals and force feedback
  calibrate [DEVICE]         detect pedal axes (DEVICE: part of its name)
  calibrate-buttons          detect shift paddles, reset, starter and pause buttons
  calibrate-shifter          detect an H-pattern shifter's gear slots
  calibrate-menu             detect wheel buttons for the menus
  menu                       the front end; Drive starts driving
  menu-preview               the front end with no devices
  preview [SECONDS]          renderer check, a robot drives (default 10)
  bench [SECONDS]            the preview per quality preset (default 20)
  lap [LAPS]                 headless robot laps (default 2)
  audio [SECONDS]            the robot's sound to a WAV (default 70)
  audio FILE [SECONDS]       a recorded session's sound to a WAV
  replay FILE                plays a recorded session back (--headless:
                             no window; --trajectory OUT: every step to OUT)
  tracks                     lists the track library
  scenario NAME|all|list     headless scenarios, checked, traced [--seeds N]
                             [--jobs N] [--trace PATH] [--set K=V] [--car FILE]
  campaign NAME|all|list     seeded sweeps of a scenario (data/campaigns/): the
                             behaviour per cell, the limit, a repro per incident
                             [--seeds N] [--jobs N] [--out DIR] [--car FILE]
  campaign compare BASE NOW  two campaign runs' cells, what moved
  textures [standin [DIR] | fetch [--dry-run] [--force] [--optional] [SET...]]
  fixtures NAME|all|list     visual regression fixtures: named scenes at a fixed
                             camera, clock, weather and size, the car parked
                             (data/visual/fixtures.toml) [--out DIR] [--twice]

The command comes first, then the options (--track ID, --car FILE,
--triple, --quality low|medium|high, ...): docs/DRIVE.md has all
of them, the keys and the config.";

pub(crate) const COMMANDS: [&str; 11] = [
    "calibrate",
    "calibrate-buttons",
    "calibrate-shifter",
    "calibrate-menu",
    "preview",
    "bench",
    "lap",
    "replay",
    "audio",
    "menu",
    "menu-preview",
];

pub(crate) fn value<'a>(it: &mut std::slice::Iter<'a, String>, flag: &str, what: &str) -> Result<&'a str, String> {
    match it.next() {
        Some(v) if !v.starts_with("--") => Ok(v),
        Some(v) => Err(format!("{flag} needs {what}, got the option {v:?}")),
        None => Err(format!("{flag} needs {what}")),
    }
}

pub(crate) fn parsed<T: std::str::FromStr>(flag: &str, v: &str, what: &str) -> Result<T, String> {
    v.trim().parse().map_err(|_| format!("{flag} {v:?}: expected {what}"))
}

pub(crate) fn real(flag: &str, v: &str, what: &str, ok: impl Fn(f64) -> bool) -> Result<f64, String> {
    match v.trim().parse::<f64>() {
        Ok(x) if x.is_finite() && ok(x) => Ok(x),
        _ => Err(format!("{flag} {v:?}: expected {what}")),
    }
}

pub(crate) fn seconds(command: &str, v: &str) -> Result<f64, String> {
    real(&format!("drive {command}"), v, "a positive number of SECONDS", |s| s > 0.0)
}
