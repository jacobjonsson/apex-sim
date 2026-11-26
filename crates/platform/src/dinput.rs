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

const AXIS_MAX: i32 = 32767;
pub const AXIS_COUNT: usize = 8;
pub const BUTTON_COUNT: usize = 128;
const DIDFT_OPTIONAL: u32 = 0x8000_0000;

fn diprop(id: usize) -> *const GUID {
    std::ptr::without_provenance(id)
}
const DIPROP_RANGE_ID: usize = 4;
const DIPROP_AUTOCENTER_ID: usize = 9;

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

const CENTRED_POV: u32 = 0xFFFF_FFFF;

pub const AXIS_NAMES: [&str; AXIS_COUNT] = ["X", "Y", "Z", "Rx", "Ry", "Rz", "Slider0", "Slider1"];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct InputState {
    pub axes: [f64; AXIS_COUNT],
    pub buttons: [bool; BUTTON_COUNT],
    pub pov: Option<u32>,
}

impl Default for InputState {
    fn default() -> Self {
        Self { axes: [0.0; AXIS_COUNT], buttons: [false; BUTTON_COUNT], pov: None }
    }
}

impl InputState {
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
    pub povs: u32,
    pub force_feedback: bool,
    pub ff_sample_period_us: u32,
    pub ff_min_time_resolution_us: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Access {
    Shared,
    ExclusiveForceFeedback,
}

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

    pub fn start_constant_force(&mut self) -> Result<()> {
        let mut axes = [0u32];
        let mut direction = [0i32];
        let mut cf = DICONSTANTFORCE { lMagnitude: 0 };
        let mut eff = effect_params(&mut cf);
        eff.dwFlags = DIEFF_CARTESIAN | DIEFF_OBJECTOFFSETS;
        eff.dwDuration = u32::MAX;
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

pub use crate::ffb_policy::quantize_force;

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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn force_steps_are_directinputs_nominal_max() {
        assert_eq!(u32::try_from(crate::ffb_policy::FORCE_STEPS), Ok(DI_FFNOMINALMAX));
        assert_eq!(quantize_force(2.0), 10_000);
    }
}
