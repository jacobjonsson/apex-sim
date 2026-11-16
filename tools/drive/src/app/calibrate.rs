//! `drive calibrate`, `calibrate-buttons`, `calibrate-shifter` and
//! `calibrate-menu`: finding the devices' axes and buttons.

use apex_platform::dinput::{Access, Device, DirectInput};
use crate::menu::input::MenuButtons;
use std::fs;
use std::io::Write;
use std::thread;
use std::time::{Duration, Instant};
use super::config::{AudioConfig, ButtonMap, CONFIG_PATH, ControlsConfig, DashConfig, DisplayConfig, PedalAxis, ShifterMap, default_fov, default_pedal_reserve, save_config};
use super::AnyResult;
use super::venue::Venue;

/// Detect the wheel buttons that drive the front end's menus.
pub(crate) fn calibrate_menu() -> AnyResult<()> {
    let text = fs::read_to_string(CONFIG_PATH).map_err(|_| format!("no {CONFIG_PATH} yet: run `drive calibrate` first"))?;
    let mut cfg: ControlsConfig = toml::from_str(&text).map_err(|e| format!("{CONFIG_PATH}: {e}"))?;
    let di = DirectInput::new()?;
    let info = di
        .devices()?
        .into_iter()
        .find(|d| d.product_name.contains(&cfg.wheel_device))
        .ok_or_else(|| format!("wheel {:?} not found", cfg.wheel_device))?;
    // Shared: buttons only, no force feedback.
    let mut dev = di.open(&info, Access::Shared)?;
    println!("Wheel buttons for the menus on {}. A hat (D-pad) is used by itself; skip what it covers.\n", info.product_name);
    wait_enter("Let go of all wheel buttons and paddles, then press Enter.")?;
    let rest = dev.poll()?.button_mask();
    let mut detect = |what: &str| -> AnyResult<Option<u32>> {
        println!("Press the button for {what} now (10 s; wait to skip).");
        let deadline = Instant::now() + Duration::from_secs(10);
        while Instant::now() < deadline {
            let new = dev.poll()?.button_mask() & !rest;
            if new != 0 {
                let b = new.trailing_zeros();
                println!("  -> {what}: button {b}");
                while dev.poll()?.button_mask() & !rest != 0 {
                    thread::sleep(Duration::from_millis(10));
                }
                return Ok(Some(b));
            }
            thread::sleep(Duration::from_millis(10));
        }
        println!("  -> {what}: skipped");
        Ok(None)
    };
    let buttons = MenuButtons {
        up: detect("UP")?,
        down: detect("DOWN")?,
        left: detect("LEFT (the downshift paddle if skipped)")?,
        right: detect("RIGHT (the upshift paddle if skipped)")?,
        select: detect("SELECT")?,
        back: detect("BACK")?,
        page_up: detect("PAGE UP in long lists (optional)")?,
        page_down: detect("PAGE DOWN in long lists (optional)")?,
    };
    cfg.menu_buttons = Some(buttons);
    save_config(&cfg)?;
    println!("\nSaved {CONFIG_PATH}.");
    Ok(())
}

fn wait_enter(prompt: &str) -> AnyResult<()> {
    print!("{prompt} ");
    std::io::stdout().flush()?;
    let mut s = String::new();
    std::io::stdin().read_line(&mut s)?;
    Ok(())
}

/// Average axis values over half a second.
fn sample(dev: &mut Device) -> AnyResult<[f64; 8]> {
    let mut sum = [0.0; 8];
    const N: usize = 50;
    for _ in 0..N {
        let s = dev.poll()?;
        for (acc, v) in sum.iter_mut().zip(s.axes) {
            *acc += v;
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    Ok(sum.map(|v| v / N as f64))
}

/// The axis (not in `exclude`) that moved most between `rest` and `now`.
fn moved_axis(rest: &[f64; 8], now: &[f64; 8], exclude: &[usize]) -> Option<(usize, f64)> {
    (0..8)
        .filter(|i| !exclude.contains(i))
        .map(|i| (i, now[i] - rest[i]))
        .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
        .filter(|(_, d)| d.abs() > 0.3)
}

/// `drive calibrate [DEVICE]`: DEVICE is part of the pedals' name.
pub(crate) fn calibrate(device: Option<&str>) -> AnyResult<()> {
    let di = DirectInput::new()?;
    let devices = di.devices()?;
    let wanted = device.map_or_else(|| "pedal".into(), str::to_lowercase);
    let info = devices
        .iter()
        .find(|d| d.product_name.to_lowercase().contains(&wanted))
        .ok_or_else(|| {
            let names: Vec<_> = devices.iter().map(|d| d.product_name.clone()).collect();
            format!("no device matching {wanted:?}; found {names:?}. Pass part of the name: drive calibrate NAME")
        })?;
    let mut dev = di.open(info, Access::Shared)?;
    println!("Calibrating {}.\n", info.product_name);

    wait_enter("1/4  Take your feet off all pedals, then press Enter.")?;
    let rest = sample(&mut dev)?;

    let mut detect = |name: &str, exclude: &[usize], optional: bool| -> AnyResult<Option<PedalAxis>> {
        let hint = if name == "BRAKE" { " (as hard as you would at the limit)" } else { "" };
        let skip = if optional { ", or just press Enter to skip" } else { "" };
        wait_enter(&format!("     Press and hold the {name} fully{hint}, then press Enter{skip}."))?;
        let now = sample(&mut dev)?;
        match moved_axis(&rest, &now, exclude) {
            Some((axis, _)) => {
                println!("     -> {name}: axis {axis}, released {:.3}, pressed {:.3}", rest[axis], now[axis]);
                wait_enter("     Release it, then press Enter.")?;
                Ok(Some(PedalAxis { axis, released: rest[axis], pressed: now[axis] }))
            }
            None if optional => {
                println!("     -> no {name}");
                Ok(None)
            }
            None => Err(format!("no axis moved for {name}; try again").into()),
        }
    };
    print!("2/4");
    let throttle = detect("THROTTLE", &[], false)?.expect("required");
    print!("3/4");
    let brake = detect("BRAKE", &[throttle.axis], false)?.expect("required");
    print!("4/4");
    let clutch = detect("CLUTCH", &[throttle.axis, brake.axis], true)?;

    // Keep wheel/FFB settings from an existing config if there is one.
    let previous: Option<ControlsConfig> =
        fs::read_to_string(CONFIG_PATH).ok().and_then(|s| toml::from_str(&s).ok());
    let cfg = ControlsConfig {
        pedal_device: info.product_name.clone(),
        throttle,
        brake,
        clutch,
        ..previous.unwrap_or(ControlsConfig {
            wheel_device: "SIMAGIC".into(),
            pedal_device: String::new(),
            wheel_rotation_deg: 900.0,
            base_max_torque_nm: 12.0,
            ffb_gain: 0.5,
            ffb_max_output: 0.8,
            ffb_damping: None,
            vertical_fov_deg: default_fov(),
            brake_long_pedal: false,
            brake_pedal_reserve: default_pedal_reserve(),
            abs: true,
            traction_control: true,
            stability_control: true,
            throttle: PedalAxis { axis: 0, released: 0.0, pressed: 0.0 },
            brake: PedalAxis { axis: 0, released: 0.0, pressed: 0.0 },
            clutch: None,
            buttons: ButtonMap::default(),
            shifter: None,
            display: DisplayConfig::default(),
            dash: DashConfig::default(),
            audio: AudioConfig::default(),
            menu_buttons: None,
        })
    };
    save_config(&cfg)?;
    println!("\nSaved {CONFIG_PATH}. Check wheel_rotation_deg ({}) and base_max_torque_nm ({}) in it.", cfg.wheel_rotation_deg, cfg.base_max_torque_nm);
    Ok(())
}

/// Detect shift paddles, a reset button and (optional) starter and
/// pause buttons on the wheel: press each when asked (15 s each, or wait it out to
/// skip), [`BUTTON_PROMPTS`].
pub(crate) fn calibrate_buttons() -> AnyResult<()> {
    let text = fs::read_to_string(CONFIG_PATH)
        .map_err(|_| format!("no {CONFIG_PATH} yet: run `drive calibrate` first"))?;
    let mut cfg: ControlsConfig = toml::from_str(&text).map_err(|e| format!("{CONFIG_PATH}: {e}"))?;
    let di = DirectInput::new()?;
    let info = di
        .devices()?
        .into_iter()
        .find(|d| d.product_name.contains(&cfg.wheel_device))
        .ok_or_else(|| format!("wheel {:?} not found", cfg.wheel_device))?;
    let mut dev = di.open(&info, Access::Shared)?;
    println!("Calibrating buttons on {}.\n", info.product_name);
    wait_enter("Let go of all wheel buttons and paddles, then press Enter.")?;
    let rest = dev.poll()?.button_mask();

    let mut detect = |what: &str| -> AnyResult<Option<u32>> {
        println!("Press the {what} now (15 s; wait to skip).");
        let deadline = Instant::now() + Duration::from_secs(15);
        while Instant::now() < deadline {
            let new = dev.poll()?.button_mask() & !rest;
            if new != 0 {
                let b = new.trailing_zeros();
                println!("  -> {what}: button {b}");
                // Wait for release so it isn't picked up by the next prompt.
                while dev.poll()?.button_mask() & !rest != 0 {
                    thread::sleep(Duration::from_millis(10));
                }
                return Ok(Some(b));
            }
            thread::sleep(Duration::from_millis(10));
        }
        println!("  -> {what}: skipped");
        Ok(None)
    };
    for prompt in BUTTON_PROMPTS {
        let found = detect(prompt.what)?;
        prompt.take(&mut cfg.buttons, found);
    }
    save_config(&cfg)?;
    println!("\nSaved {CONFIG_PATH}.");
    Ok(())
}

/// One `calibrate-buttons` prompt: what to press, and where the button
/// goes under `[buttons]`.
#[derive(Clone, Copy)]
pub(crate) struct ButtonPrompt {
    pub(crate) what: &'static str,
    slot: fn(&mut ButtonMap) -> &mut Option<u32>,
    /// Optional: skipping keeps the button set now (a required one is
    /// cleared, as the paddles and reset always were).
    pub(crate) optional: bool,
}

impl ButtonPrompt {
    /// Store the button found for this prompt (None: skipped).
    pub(crate) fn take(&self, buttons: &mut ButtonMap, found: Option<u32>) {
        if found.is_some() || !self.optional {
            *(self.slot)(buttons) = found;
        }
    }
}

/// `calibrate-buttons` asks for these, in order. The starter (APE-75)
/// and pause (APE-244, as the front end's Controls screen) are
/// optional: S and P on the keyboard always work.
pub(crate) const BUTTON_PROMPTS: [ButtonPrompt; 5] = [
    ButtonPrompt { what: "UPSHIFT paddle", slot: |b| &mut b.upshift, optional: false },
    ButtonPrompt { what: "DOWNSHIFT paddle", slot: |b| &mut b.downshift, optional: false },
    ButtonPrompt { what: "button you want for RESET", slot: |b| &mut b.reset, optional: false },
    ButtonPrompt {
        what: "button you want as the STARTER (optional: S on the keyboard always works; skipping keeps the one set now)",
        slot: |b| &mut b.starter,
        optional: true,
    },
    ButtonPrompt {
        what: "button you want for PAUSE (optional: P on the keyboard always works; skipping keeps the one set now)",
        slot: |b| &mut b.pause,
        optional: true,
    },
];

/// Detect an H-pattern shifter: put the lever in each slot when asked.
/// Any connected device may be the shifter (a standalone one, or slots
/// on the wheel or pedal base); the first slot found picks the device.
pub(crate) fn calibrate_shifter(venue: &Venue) -> AnyResult<()> {
    let text = fs::read_to_string(CONFIG_PATH)
        .map_err(|_| format!("no {CONFIG_PATH} yet: run `drive calibrate` first"))?;
    let mut cfg: ControlsConfig = toml::from_str(&text).map_err(|e| format!("{CONFIG_PATH}: {e}"))?;
    let di = DirectInput::new()?;
    let mut devices: Vec<(String, Device)> = di
        .devices()?
        .iter()
        .filter_map(|info| di.open(info, Access::Shared).ok().map(|d| (info.product_name.clone(), d)))
        .collect();
    if devices.is_empty() {
        return Err("no input devices found".into());
    }
    println!("Watching {} device(s): {:?}\n", devices.len(), devices.iter().map(|d| &d.0).collect::<Vec<_>>());
    wait_enter("Put the shifter in NEUTRAL, let go of all buttons, then press Enter.")?;
    let masks = |devices: &mut Vec<(String, Device)>| -> Vec<u128> {
        devices.iter_mut().map(|(_, d)| d.poll().map(|s| s.button_mask()).unwrap_or(0)).collect()
    };
    let rest = masks(&mut devices);

    let mut detect = |what: &str, only: Option<usize>| -> AnyResult<Option<(usize, u32)>> {
        println!("Put the lever in {what} and hold it (15 s; wait to skip).");
        let deadline = Instant::now() + Duration::from_secs(15);
        while Instant::now() < deadline {
            let now = masks(&mut devices);
            let hit = (0..now.len())
                .filter(|&i| only.is_none_or(|o| o == i))
                .find_map(|i| Some(now[i] & !rest[i]).filter(|&m| m != 0).map(|m| (i, m.trailing_zeros())));
            if let Some((i, b)) = hit {
                println!("  -> {what}: {} button {b}", devices[i].0);
                println!("     Back to neutral.");
                while masks(&mut devices)[i] & !rest[i] != 0 {
                    thread::sleep(Duration::from_millis(10));
                }
                return Ok(Some((i, b)));
            }
            thread::sleep(Duration::from_millis(10));
        }
        println!("  -> {what}: skipped");
        Ok(None)
    };
    let (device, first) = detect("1st gear", None)?.ok_or("no shifter slot detected for 1st gear")?;
    let mut gears = vec![first];
    for g in 2..=venue.def.params.gearbox.ratios.len() {
        let (_, b) = detect(&format!("gear {g}"), Some(device))?.ok_or(format!("no slot detected for gear {g}"))?;
        gears.push(b);
    }
    let reverse = detect("REVERSE", Some(device))?.map(|(_, b)| b);
    let name = devices[device].0.clone();
    cfg.shifter = Some(ShifterMap { device: name, gears, reverse });
    save_config(&cfg)?;
    println!("\nSaved {CONFIG_PATH}. Remove the [shifter] section to go back to sequential shifting.");
    Ok(())
}
