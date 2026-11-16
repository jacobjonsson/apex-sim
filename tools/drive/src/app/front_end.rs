//! `drive menu` and `drive menu-preview`: the front end.

use apex_platform::dinput::{Access, Device, DirectInput};
use crate::frontend::{self, FrontEnd};
use std::fs;
use std::path::PathBuf;
use super::bench::BENCH_SIZE;
use super::config::{CONFIG_PATH, ControlsConfig, TripleScreenConfig, check_config};
use super::display::DisplayArgs;
use super::AnyResult;

/// The front end's settings for a run: the config's display (with the
/// command line's over it) and where the wheel's buttons are read.
fn front_end_settings(display: &DisplayArgs, track: Option<&str>, config: PathBuf) -> AnyResult<FrontEnd> {
    let cfg: Option<ControlsConfig> = fs::read_to_string(CONFIG_PATH).ok().and_then(|s| toml::from_str(&s).ok());
    let d = display.apply(cfg.as_ref().map(|c| c.display.clone()).unwrap_or_default());
    let triple = if d.triple_screen.enabled { Some(d.triple_screen.geometry()?) } else { None };
    Ok(FrontEnd {
        data: PathBuf::from("data"),
        size: display.size.unwrap_or(if triple.is_some() { BENCH_SIZE } else { (1600, 900) }),
        triple,
        span_all_monitors: d.triple_screen.span_all_monitors,
        options: d.render_options(),
        vertical_fov_deg: 38.0,
        track_id: track.map(str::to_string),
        config,
        shots: None,
        shot_prefix: String::new(),
        devices: None,
        check_config,
        test_library: false,
        textures: display.textures.clone(),
    })
}

/// Every game controller (wheel, pedals, shifter, button box), read
/// shared: never force feedback. The front end's menus and
/// calibrations read them (APE-200).
struct InputDevices {
    /// Before `di`: the devices go first.
    open: Vec<(apex_platform::dinput::DeviceInfo, Device)>,
    di: DirectInput,
}

impl InputDevices {
    fn new() -> AnyResult<Self> {
        let mut d = Self { open: Vec::new(), di: DirectInput::new()? };
        frontend::Devices::rescan(&mut d);
        Ok(d)
    }
}

impl frontend::Devices for InputDevices {
    fn poll(&mut self) -> Vec<crate::menu::calibrate::DeviceSample> {
        // One that does not answer (unplugged) is left out until it does.
        self.open
            .iter_mut()
            .filter_map(|(info, dev)| {
                dev.poll().ok().map(|s| crate::menu::calibrate::DeviceSample { name: info.product_name.clone(), axes: s.axes, buttons: s.button_mask(), pov: s.pov })
            })
            .collect()
    }

    fn rescan(&mut self) {
        let Ok(list) = self.di.devices() else { return };
        for info in list {
            if !self.open.iter().any(|(o, _)| o.instance == info.instance) {
                match self.di.open(&info, Access::Shared) {
                    Ok(dev) => self.open.push((info, dev)),
                    Err(e) => println!("menu: {} not opened: {e}", info.product_name),
                }
            }
        }
    }
}

/// `drive menu`: the front end, reading every game controller (shared,
/// never force feedback): the wheel's buttons and hat drive the menus,
/// and the controls screen calibrates them all.
pub(crate) fn front_end(display: &DisplayArgs, track: Option<&str>) -> AnyResult<Option<crate::menu::Selection>> {
    let mut fe = front_end_settings(display, track, PathBuf::from(CONFIG_PATH))?;
    match InputDevices::new() {
        Ok(d) => {
            println!("menu: input devices: {:?}", d.open.iter().map(|(i, _)| &i.product_name).collect::<Vec<_>>());
            fe.devices = Some(Box::new(d));
        }
        Err(e) => println!("menu: no input devices ({e}); keyboard only"),
    }
    frontend::run(fe)
}

/// `drive menu-preview`: the front end with no devices at all. With
/// `--shots DIR` it walks through every screen by itself and
/// photographs each, then does it again on triple screens (5760 x 1080,
/// the menus on the centre one; `--triple` for only that). The
/// settings screen writes to a copy of the config,
/// out/menu-preview/controls.toml, never the config itself.
pub(crate) fn menu_preview(display: &DisplayArgs, track: Option<&str>) -> AnyResult<()> {
    let _gpu = apex_platform::gpu_lock::acquire("drive menu-preview")?;
    let copy = PathBuf::from("out/menu-preview/controls.toml");
    let fresh_copy = || -> AnyResult<()> {
        fs::create_dir_all("out/menu-preview")?;
        match fs::read_to_string(CONFIG_PATH) {
            Ok(text) => fs::write(&copy, text)?,
            Err(_) => {
                let _ = fs::remove_file(&copy);
            }
        }
        Ok(())
    };
    let runs: Vec<(bool, &str)> = match (&display.shots, display.triple) {
        (Some(_), false) => vec![(false, ""), (true, "triple_")],
        (_, triple) => vec![(triple, "")],
    };
    for (triple, prefix) in runs {
        fresh_copy()?;
        let mut args = display.clone();
        args.triple = triple;
        // The extra triple-screen walk is always three 1920 x 1080
        // screens (`--size` is for the single one).
        if triple && (display.size.is_none() || !display.triple) {
            args.size = Some(BENCH_SIZE);
        }
        let mut fe = front_end_settings(&args, track, copy.clone())?;
        // A rig without a triple-screen config still gets the default
        // geometry.
        if triple && fe.triple.is_none() {
            fe.triple = Some(TripleScreenConfig::default().geometry()?);
        }
        // The single-screen walk is single even if the rig's config
        // turns triple screens on.
        if !triple && display.shots.is_some() && !display.triple {
            fe.triple = None;
            fe.size = display.size.unwrap_or((1600, 900));
        }
        fe.shots = display.shots.clone();
        fe.shot_prefix = prefix.to_string();
        fe.test_library = display.test_library;
        match frontend::run(fe)? {
            Some(sel) => println!("menu-preview: Drive would start {} with {}, {}", sel.track_id, sel.car_file, sel.session()),
            None => println!("menu-preview: closed"),
        }
    }
    println!("menu-preview: settings went to {} (config/controls.toml untouched)", copy.display());
    Ok(())
}
