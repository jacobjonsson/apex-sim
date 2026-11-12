//! Console Ctrl+C / close handling, so FFB tools can always zero the wheel
//! force on the way out instead of being killed mid-effect.

use std::sync::atomic::{AtomicBool, Ordering};
use windows::Win32::Foundation::TRUE;
use windows::Win32::System::Console::SetConsoleCtrlHandler;
use windows::core::BOOL;

static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);

unsafe extern "system" fn handler(_ctrl_type: u32) -> BOOL {
    STOP_REQUESTED.store(true, Ordering::SeqCst);
    TRUE // handled: let the program shut down cleanly on its own
}

/// Install the handler. After this, Ctrl+C sets a flag instead of killing
/// the process; poll [`stop_requested`] in your loop.
pub fn install_ctrl_c_handler() -> windows::core::Result<()> {
    // SAFETY: `handler` is a valid `extern "system"` fn for the whole program.
    unsafe { SetConsoleCtrlHandler(Some(handler), true) }
}

pub fn stop_requested() -> bool {
    STOP_REQUESTED.load(Ordering::SeqCst)
}
