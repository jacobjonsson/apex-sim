//! A Win32 window for the renderer.
//!
//! Window events are collected through process-wide state, so there is one
//! window per process, which is all a sim needs (multi-monitor setups span
//! one borderless window across the displays).

use std::mem::size_of;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, Ordering};
use windows::Win32::Foundation::{HWND, LPARAM, LRESULT, RECT, WPARAM};
use windows::Win32::Graphics::Gdi::{GetMonitorInfoW, MONITOR_DEFAULTTONEAREST, MONITORINFO, MonitorFromWindow};
use windows::Win32::System::LibraryLoader::GetModuleHandleW;
use windows::Win32::UI::WindowsAndMessaging::*;
use windows::core::{HSTRING, w};

pub type Result<T> = windows::core::Result<T>;

static CLOSE_REQUESTED: AtomicBool = AtomicBool::new(false);
static RESIZE: Mutex<Option<(u32, u32)>> = Mutex::new(None);
static KEYS: Mutex<Vec<u32>> = Mutex::new(Vec::new());

/// Virtual-key codes for the keys the sim uses.
pub mod keys {
    pub const ESCAPE: u32 = 0x1B;
    pub const F11: u32 = 0x7A;
    pub const C: u32 = 0x43;
    pub const R: u32 = 0x52;
    pub const UP: u32 = 0x26;
    pub const DOWN: u32 = 0x28;
}

unsafe extern "system" fn wndproc(hwnd: HWND, msg: u32, wparam: WPARAM, lparam: LPARAM) -> LRESULT {
    match msg {
        WM_SIZE => {
            let packed = lparam.0 as u32;
            if let Ok(mut r) = RESIZE.lock() {
                *r = Some((packed & 0xFFFF, packed >> 16));
            }
            LRESULT(0)
        }
        WM_CLOSE => {
            // The owner decides when to destroy the window (after shutdown).
            CLOSE_REQUESTED.store(true, Ordering::SeqCst);
            LRESULT(0)
        }
        WM_KEYDOWN => {
            // Ignore auto-repeat (bit 30 = key was already down).
            if lparam.0 & (1 << 30) == 0
                && let Ok(mut k) = KEYS.lock()
            {
                k.push(wparam.0 as u32);
            }
            LRESULT(0)
        }
        // SAFETY: forwarding unhandled messages unchanged.
        _ => unsafe { DefWindowProcW(hwnd, msg, wparam, lparam) },
    }
}

#[derive(Debug)]
pub struct Window {
    hwnd: HWND,
    windowed_rect: RECT,
    fullscreen: bool,
}

impl Window {
    /// Create and show a window with a client area of `width` x `height`.
    pub fn new(title: &str, width: u32, height: u32) -> Result<Self> {
        let class = w!("apex-sim");
        // SAFETY: standard class registration and window creation; all
        // pointers reference locals or 'static data valid for the calls.
        unsafe {
            let instance = GetModuleHandleW(None)?;
            let wc = WNDCLASSEXW {
                cbSize: size_of::<WNDCLASSEXW>() as u32,
                style: CS_HREDRAW | CS_VREDRAW,
                lpfnWndProc: Some(wndproc),
                hInstance: instance.into(),
                hCursor: LoadCursorW(None, IDC_ARROW)?,
                lpszClassName: class,
                ..Default::default()
            };
            if RegisterClassExW(&wc) == 0 {
                return Err(windows::core::Error::from_thread());
            }
            let mut rect = RECT { left: 0, top: 0, right: width as i32, bottom: height as i32 };
            AdjustWindowRect(&mut rect, WS_OVERLAPPEDWINDOW, false)?;
            let hwnd = CreateWindowExW(
                WINDOW_EX_STYLE::default(),
                class,
                &HSTRING::from(title),
                WS_OVERLAPPEDWINDOW | WS_VISIBLE,
                CW_USEDEFAULT,
                CW_USEDEFAULT,
                rect.right - rect.left,
                rect.bottom - rect.top,
                None,
                None,
                Some(instance.into()),
                None,
            )?;
            Ok(Self { hwnd, windowed_rect: RECT::default(), fullscreen: false })
        }
    }

    pub fn hwnd(&self) -> HWND {
        self.hwnd
    }

    pub fn client_size(&self) -> (u32, u32) {
        let mut r = RECT::default();
        // SAFETY: valid window handle owned by self.
        let _ = unsafe { GetClientRect(self.hwnd, &mut r) };
        ((r.right - r.left).max(0) as u32, (r.bottom - r.top).max(0) as u32)
    }

    /// Process pending window messages. Returns false once the user asked to
    /// close the window.
    pub fn pump(&mut self) -> bool {
        let mut msg = MSG::default();
        // SAFETY: standard message loop on the thread that owns the window.
        unsafe {
            while PeekMessageW(&mut msg, None, 0, 0, PM_REMOVE).as_bool() {
                let _ = TranslateMessage(&msg);
                DispatchMessageW(&msg);
            }
        }
        !CLOSE_REQUESTED.load(Ordering::SeqCst)
    }

    /// New client size if the window was resized since the last call.
    pub fn take_resize(&self) -> Option<(u32, u32)> {
        RESIZE.lock().ok()?.take()
    }

    /// Virtual-key codes pressed since the last call (see [`keys`]).
    pub fn take_keys(&self) -> Vec<u32> {
        KEYS.lock().map(|mut k| std::mem::take(&mut *k)).unwrap_or_default()
    }

    /// Switch between a normal window and borderless fullscreen on the
    /// current monitor.
    pub fn toggle_fullscreen(&mut self) -> Result<()> {
        // SAFETY: plain window-style/position calls on our own window.
        unsafe {
            if self.fullscreen {
                SetWindowLongPtrW(self.hwnd, GWL_STYLE, (WS_OVERLAPPEDWINDOW | WS_VISIBLE).0 as isize);
                let r = self.windowed_rect;
                SetWindowPos(self.hwnd, Some(HWND_TOP), r.left, r.top, r.right - r.left, r.bottom - r.top, SWP_FRAMECHANGED)?;
            } else {
                GetWindowRect(self.hwnd, &mut self.windowed_rect)?;
                let monitor = MonitorFromWindow(self.hwnd, MONITOR_DEFAULTTONEAREST);
                let mut mi = MONITORINFO { cbSize: size_of::<MONITORINFO>() as u32, ..Default::default() };
                let _ = GetMonitorInfoW(monitor, &mut mi);
                let r = mi.rcMonitor;
                SetWindowLongPtrW(self.hwnd, GWL_STYLE, (WS_POPUP | WS_VISIBLE).0 as isize);
                SetWindowPos(self.hwnd, Some(HWND_TOP), r.left, r.top, r.right - r.left, r.bottom - r.top, SWP_FRAMECHANGED)?;
            }
        }
        self.fullscreen = !self.fullscreen;
        Ok(())
    }
}

impl Drop for Window {
    fn drop(&mut self) {
        // SAFETY: we created this window and destroy it once.
        unsafe {
            let _ = DestroyWindow(self.hwnd);
        }
    }
}
