use std::sync::atomic::{AtomicBool, Ordering};
use windows::Win32::Foundation::TRUE;
use windows::Win32::System::Console::SetConsoleCtrlHandler;
use windows::core::BOOL;

static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);

unsafe extern "system" fn handler(_ctrl_type: u32) -> BOOL {
    STOP_REQUESTED.store(true, Ordering::SeqCst);
    TRUE
}

pub fn install_ctrl_c_handler() -> windows::core::Result<()> {
    // SAFETY: `handler` is a valid `extern "system"` fn for the whole program.
    unsafe { SetConsoleCtrlHandler(Some(handler), true) }
}

pub fn stop_requested() -> bool {
    STOP_REQUESTED.load(Ordering::SeqCst)
}
