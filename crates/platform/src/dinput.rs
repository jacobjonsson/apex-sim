//! DirectInput 8: game controller enumeration, axis input and constant-force
//! force feedback.
//!
//! Force feedback is driven as a single, infinitely long constant-force
//! effect whose magnitude we rewrite every tick. All the force *shaping*
//! (rack force, damping, kerbs) happens in our own code; the wheelbase is
//! only asked to output a torque. This is the approach the serious sims take
//! and it keeps the feel under our control, not the driver's.

use std::ffi::c_void;
use std::mem::size_of;
use std::rc::Rc;
use windows::Win32::Devices::HumanInterfaceDevice::*;
use windows::Win32::Foundation::HWND;
use windows::Win32::System::LibraryLoader::GetModuleHandleW;
use windows::Win32::UI::WindowsAndMessaging::{
    CreateWindowExW, DestroyWindow, WINDOW_EX_STYLE, WS_OVERLAPPED,
};
use windows::core::{BOOL, GUID, Interface, w};

pub use windows::core::Error;
pub type Result<T> = windows::core::Result<T>;

/// Axis values are normalised to this range on the device (-MAX..=MAX).
const AXIS_MAX: i32 = 32767;
const AXIS_COUNT: usize = 8;
/// DirectInput's maximum (DIJOYSTATE2). Wheelbases expose many: the Alpha
/// EVO reports 116, and paddles are not necessarily among the first 32.
pub const BUTTON_COUNT: usize = 128;
/// Required by the DirectInput data format API and absent from the crate.
const DIDFT_OPTIONAL: u32 = 0x8000_0000;

/// DirectInput's predefined property IDs are small integers smuggled through
/// a `*const GUID` (`MAKEDIPROP`). The `windows` crate exposes them as GUID
/// *values*, so taking their address would pass the wrong thing.
fn diprop(id: usize) -> *const GUID {
    std::ptr::without_provenance(id)
}
const DIPROP_RANGE_ID: usize = 4;
const DIPROP_AUTOCENTER_ID: usize = 9;

/// Our device data format: 8 axes, 128 buttons, then the first hat (POV).
/// Layout must match the object table built in [`set_data_format`].
#[repr(C)]
#[derive(Debug, Clone, Copy)]
struct RawState {
    axes: [i32; AXIS_COUNT],
    buttons: [u8; BUTTON_COUNT],
    pov: u32,
}

impl Default for RawState {
    fn default() -> Self {
        Self { axes: [0; AXIS_COUNT], buttons: [0; BUTTON_COUNT], pov: CENTRED_POV }
    }
}

/// A hat at rest reads 0xFFFF in its low word (DirectInput).
const CENTRED_POV: u32 = 0xFFFF_FFFF;

/// Names of the 8 axis slots, in data-format order.
pub const AXIS_NAMES: [&str; AXIS_COUNT] = ["X", "Y", "Z", "Rx", "Ry", "Rz", "Slider0", "Slider1"];

/// One sample of device input.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InputState {
    /// Normalised -1..=1. Axes the device does not have read 0.
    pub axes: [f64; AXIS_COUNT],
    pub buttons: [bool; BUTTON_COUNT],
    /// The first hat switch (a D-pad on many rims), in hundredths of a
    /// degree clockwise from up; None when it is centred or the device has
    /// none.
    pub pov: Option<u32>,
}

impl Default for InputState {
    fn default() -> Self {
        Self { axes: [0.0; AXIS_COUNT], buttons: [false; BUTTON_COUNT], pov: None }
    }
}

impl InputState {
    /// Buttons as a bit mask: bit i set = button i held.
    pub fn button_mask(&self) -> u128 {
        self.buttons.iter().enumerate().fold(0u128, |m, (i, &b)| m | (u128::from(b) << i))
    }
}

#[derive(Debug, Clone)]
pub struct DeviceInfo {
    pub instance: GUID,
    pub instance_name: String,
    pub product_name: String,
}

#[derive(Debug, Clone, Copy)]
pub struct Capabilities {
    pub axes: u32,
    pub buttons: u32,
    /// Hat switches (POVs).
    pub povs: u32,
    pub force_feedback: bool,
    /// Device-reported FFB sample period [us] (0 = unknown).
    pub ff_sample_period_us: u32,
    /// Device-reported FFB minimum time resolution [us] (0 = unknown).
    pub ff_min_time_resolution_us: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Access {
    /// Read input alongside other applications. No force feedback.
    Shared,
    /// Exclusive access, required by DirectInput for force feedback.
    /// Works in the background (no window focus needed).
    ExclusiveForceFeedback,
}

/// A hidden top-level window. DirectInput requires one for cooperative
/// levels even when the app has no visible UI (or renders elsewhere).
#[derive(Debug)]
struct HiddenWindow(HWND);

impl HiddenWindow {
    fn new() -> Result<Self> {
        // SAFETY: "STATIC" is a system window class; the window is never shown.
        let hwnd = unsafe {
            CreateWindowExW(
                WINDOW_EX_STYLE(0),
                w!("STATIC"),
                w!("apex-sim input"),
                WS_OVERLAPPED,
                0,
                0,
                0,
                0,
                None,
                None,
                None,
                None,
            )?
        };
        Ok(Self(hwnd))
    }
}

impl Drop for HiddenWindow {
    fn drop(&mut self) {
        // SAFETY: we created this window and destroy it once.
        unsafe {
            let _ = DestroyWindow(self.0);
        }
    }
}

#[derive(Debug)]
pub struct DirectInput {
    di: IDirectInput8W,
    window: Rc<HiddenWindow>,
}

impl DirectInput {
    pub fn new() -> Result<Self> {
        // SAFETY: standard DirectInput8Create call; the out pointer is filled
        // with an owned interface reference which `from_raw` takes over.
        let di = unsafe {
            let hinst = GetModuleHandleW(None)?;
            let mut raw: *mut c_void = std::ptr::null_mut();
            DirectInput8Create(hinst.into(), DIRECTINPUT_VERSION, &IDirectInput8W::IID, &mut raw, None)?;
            IDirectInput8W::from_raw(raw)
        };
        Ok(Self { di, window: Rc::new(HiddenWindow::new()?) })
    }

    /// Attached game controllers (wheels, pedals, shifters, button boxes).
    pub fn devices(&self) -> Result<Vec<DeviceInfo>> {
        unsafe extern "system" fn collect(inst: *mut DIDEVICEINSTANCEW, user: *mut c_void) -> BOOL {
            // SAFETY: DirectInput passes a valid instance; `user` is our Vec.
            unsafe {
                let inst = &*inst;
                let list = &mut *(user as *mut Vec<DeviceInfo>);
                list.push(DeviceInfo {
                    instance: inst.guidInstance,
                    instance_name: wide_to_string(&inst.tszInstanceName),
                    product_name: wide_to_string(&inst.tszProductName),
                });
            }
            BOOL(DIENUM_CONTINUE as i32)
        }

        let mut list: Vec<DeviceInfo> = Vec::new();
        // SAFETY: the callback only runs during this call, while `list` lives.
        unsafe {
            self.di.EnumDevices(
                DI8DEVCLASS_GAMECTRL,
                Some(collect),
                &mut list as *mut Vec<DeviceInfo> as *mut c_void,
                DIEDFL_ATTACHEDONLY,
            )?;
        }
        Ok(list)
    }

    pub fn open(&self, info: &DeviceInfo, access: Access) -> Result<Device> {
        let mut dev: Option<IDirectInputDevice8W> = None;
        // SAFETY: valid GUID pointer and out-param.
        unsafe { self.di.CreateDevice(&info.instance, &mut dev, None)? };
        let dev = dev.ok_or_else(Error::empty)?;

        set_data_format(&dev)?;
        let flags = match access {
            Access::Shared => DISCL_NONEXCLUSIVE | DISCL_BACKGROUND,
            Access::ExclusiveForceFeedback => DISCL_EXCLUSIVE | DISCL_BACKGROUND,
        };
        // SAFETY: the window outlives the device (Device holds an Rc to it).
        unsafe { dev.SetCooperativeLevel(self.window.0, flags)? };

        // Normalise every axis to a symmetric range. Not all devices accept
        // this; we then fall back to whatever they report and clamp.
        let mut range = DIPROPRANGE {
            diph: prop_header::<DIPROPRANGE>(0, DIPH_DEVICE),
            lMin: -AXIS_MAX,
            lMax: AXIS_MAX,
        };
        // SAFETY: header describes the struct it is embedded in.
        let _ = unsafe { dev.SetProperty(diprop(DIPROP_RANGE_ID), &mut range.diph) };

        let mut caps = DIDEVCAPS { dwSize: size_of::<DIDEVCAPS>() as u32, ..Default::default() };
        // SAFETY: dwSize set as the API requires.
        unsafe { dev.GetCapabilities(&mut caps)? };
        let caps = Capabilities {
            axes: caps.dwAxes,
            buttons: caps.dwButtons,
            povs: caps.dwPOVs,
            force_feedback: caps.dwFlags & DIDC_FORCEFEEDBACK != 0,
            ff_sample_period_us: caps.dwFFSamplePeriod,
            ff_min_time_resolution_us: caps.dwFFMinTimeResolution,
        };

        if access == Access::ExclusiveForceFeedback {
            if !caps.force_feedback {
                return Err(Error::new(windows::core::HRESULT(DIERR_UNSUPPORTED), "device has no force feedback"));
            }
            // Turn off the wheel's built-in centering spring: all forces
            // must come from us. Must be done before Acquire.
            let mut ac = DIPROPDWORD {
                diph: prop_header::<DIPROPDWORD>(0, DIPH_DEVICE),
                dwData: DIPROPAUTOCENTER_OFF,
            };
            // SAFETY: header describes the struct it is embedded in.
            unsafe { dev.SetProperty(diprop(DIPROP_AUTOCENTER_ID), &mut ac.diph)? };
        }

        // SAFETY: device fully configured.
        unsafe { dev.Acquire()? };
        Ok(Device { dev, effect: None, caps, _window: Rc::clone(&self.window) })
    }
}

#[derive(Debug)]
pub struct Device {
    dev: IDirectInputDevice8W,
    effect: Option<IDirectInputEffect>,
    caps: Capabilities,
    _window: Rc<HiddenWindow>,
}

impl Device {
    pub fn capabilities(&self) -> Capabilities {
        self.caps
    }

    /// Read the current input state. Reacquires once if the device was lost
    /// (unplugged/replugged, another app grabbed it, etc.).
    pub fn poll(&mut self) -> Result<InputState> {
        let raw = match self.read_raw() {
            Ok(raw) => raw,
            Err(_) => {
                // SAFETY: re-acquiring a configured device.
                unsafe { self.dev.Acquire()? };
                self.read_raw()?
            }
        };
        let mut state = InputState::default();
        for (out, &v) in state.axes.iter_mut().zip(&raw.axes) {
            *out = (f64::from(v) / f64::from(AXIS_MAX)).clamp(-1.0, 1.0);
        }
        for (out, &b) in state.buttons.iter_mut().zip(&raw.buttons) {
            *out = b & 0x80 != 0;
        }
        // Only a device with a hat fills its slot.
        state.pov = (self.caps.povs > 0 && raw.pov & 0xFFFF != 0xFFFF).then_some(raw.pov);
        Ok(state)
    }

    fn read_raw(&self) -> Result<RawState> {
        let mut raw = RawState::default();
        // SAFETY: buffer size matches the data format we registered. Poll
        // fails harmlessly (S_FALSE / DI_NOEFFECT) on interrupt-driven devices.
        unsafe {
            let _ = self.dev.Poll();
            self.dev.GetDeviceState(size_of::<RawState>() as u32, &mut raw as *mut RawState as *mut c_void)?;
        }
        Ok(raw)
    }

    /// Create and start the constant-force effect on the X (steering) axis,
    /// at zero force. Call once, then [`Device::set_force`] every tick.
    pub fn start_constant_force(&mut self) -> Result<()> {
        let mut axes = [0u32]; // byte offset of X in RawState
        let mut direction = [0i32];
        let mut cf = DICONSTANTFORCE { lMagnitude: 0 };
        let mut eff = effect_params(&mut cf);
        eff.dwFlags = DIEFF_CARTESIAN | DIEFF_OBJECTOFFSETS;
        eff.dwDuration = u32::MAX; // INFINITE
        eff.dwGain = DI_FFNOMINALMAX;
        eff.dwTriggerButton = DIEB_NOTRIGGER;
        eff.cAxes = 1;
        eff.rgdwAxes = axes.as_mut_ptr();
        eff.rglDirection = direction.as_mut_ptr();

        let mut effect: Option<IDirectInputEffect> = None;
        // SAFETY: all pointers in `eff` reference locals alive for this call.
        unsafe {
            self.dev.CreateEffect(&GUID_ConstantForce, &mut eff, &mut effect, None)?;
        }
        let effect = effect.ok_or_else(Error::empty)?;
        // SAFETY: valid effect object.
        unsafe { effect.Start(1, 0)? };
        self.effect = Some(effect);
        Ok(())
    }

    /// Set steering torque as a fraction of the device's maximum, -1..=1.
    /// Positive pushes toward positive X (normally clockwise / right).
    pub fn set_force(&mut self, fraction: f64) -> Result<()> {
        let Some(effect) = &self.effect else {
            return Err(Error::new(DIERR_NOTINITIALIZED, "force effect not started"));
        };
        let mut cf = DICONSTANTFORCE { lMagnitude: quantize_force(fraction) };
        let mut eff = effect_params(&mut cf);
        eff.dwFlags = DIEFF_CARTESIAN | DIEFF_OBJECTOFFSETS;
        // SAFETY: `eff` points at `cf`, alive for this call.
        unsafe { effect.SetParameters(&mut eff, DIEP_TYPESPECIFICPARAMS) }
    }
}

impl Drop for Device {
    fn drop(&mut self) {
        // Zero, stop and unload the effect before releasing the device, so a
        // crash or early exit never leaves the wheel holding a force.
        // SAFETY: plain COM calls on objects we own.
        unsafe {
            if let Some(effect) = self.effect.take() {
                let mut cf = DICONSTANTFORCE { lMagnitude: 0 };
                let mut eff = effect_params(&mut cf);
                let _ = effect.SetParameters(&mut eff, DIEP_TYPESPECIFICPARAMS);
                let _ = effect.Stop();
                let _ = effect.Unload();
            }
            let _ = self.dev.Unacquire();
        }
    }
}

/// The device-level magnitude a force fraction maps to. Two fractions with
/// the same quantized value are indistinguishable at the wheel, so callers
/// can skip the (blocking) write. Non-finite input maps to zero.
pub fn quantize_force(fraction: f64) -> i32 {
    if !fraction.is_finite() {
        return 0;
    }
    (fraction.clamp(-1.0, 1.0) * f64::from(DI_FFNOMINALMAX)).round() as i32
}

fn effect_params(cf: &mut DICONSTANTFORCE) -> DIEFFECT {
    DIEFFECT {
        dwSize: size_of::<DIEFFECT>() as u32,
        cbTypeSpecificParams: size_of::<DICONSTANTFORCE>() as u32,
        lpvTypeSpecificParams: cf as *mut DICONSTANTFORCE as *mut c_void,
        ..Default::default()
    }
}

fn prop_header<T>(obj: u32, how: u32) -> DIPROPHEADER {
    DIPROPHEADER {
        dwSize: size_of::<T>() as u32,
        dwHeaderSize: size_of::<DIPROPHEADER>() as u32,
        dwObj: obj,
        dwHow: how,
    }
}

fn set_data_format(dev: &IDirectInputDevice8W) -> Result<()> {
    let axis_guids: [&'static GUID; AXIS_COUNT] = [
        &GUID_XAxis,
        &GUID_YAxis,
        &GUID_ZAxis,
        &GUID_RxAxis,
        &GUID_RyAxis,
        &GUID_RzAxis,
        &GUID_Slider,
        &GUID_Slider,
    ];
    let mut objects: Vec<DIOBJECTDATAFORMAT> = Vec::with_capacity(AXIS_COUNT + BUTTON_COUNT + 1);
    for (i, guid) in axis_guids.into_iter().enumerate() {
        objects.push(DIOBJECTDATAFORMAT {
            pguid: guid,
            dwOfs: (i * size_of::<i32>()) as u32,
            dwType: DIDFT_AXIS | DIDFT_OPTIONAL | DIDFT_ANYINSTANCE,
            dwFlags: 0,
        });
    }
    let buttons_ofs = AXIS_COUNT * size_of::<i32>();
    for i in 0..BUTTON_COUNT {
        objects.push(DIOBJECTDATAFORMAT {
            pguid: std::ptr::null(),
            dwOfs: (buttons_ofs + i) as u32,
            dwType: DIDFT_BUTTON | DIDFT_OPTIONAL | DIDFT_ANYINSTANCE,
            dwFlags: 0,
        });
    }
    // The first hat, after the buttons (optional: most pedals have none).
    objects.push(DIOBJECTDATAFORMAT {
        pguid: &GUID_POV,
        dwOfs: std::mem::offset_of!(RawState, pov) as u32,
        dwType: DIDFT_POV | DIDFT_OPTIONAL | DIDFT_ANYINSTANCE,
        dwFlags: 0,
    });
    let mut format = DIDATAFORMAT {
        dwSize: size_of::<DIDATAFORMAT>() as u32,
        dwObjSize: size_of::<DIOBJECTDATAFORMAT>() as u32,
        dwFlags: DIDF_ABSAXIS,
        dwDataSize: size_of::<RawState>() as u32,
        dwNumObjs: objects.len() as u32,
        rgodf: objects.as_mut_ptr(),
    };
    // SAFETY: DirectInput copies the format during this call; `objects`
    // outlives it and every GUID pointer is 'static.
    unsafe { dev.SetDataFormat(&mut format) }
}

fn wide_to_string(buf: &[u16]) -> String {
    let len = buf.iter().position(|&c| c == 0).unwrap_or(buf.len());
    String::from_utf16_lossy(&buf[..len])
}
