//! OS integration layer. This is the only crate allowed to use `unsafe`:
//! every FFI call lives here behind a safe API, so the simulation crates stay
//! fully safe Rust.
//!
//! Windows only for now (DirectInput is the API wheelbases implement FFB on).

#![allow(unsafe_code)]

pub mod alloc_count;

#[cfg(windows)]
pub mod audio;
#[cfg(windows)]
pub mod console;
#[cfg(windows)]
pub mod dinput;
#[cfg(windows)]
pub mod ffb;
#[cfg(windows)]
pub mod gpu_lock;
#[cfg(windows)]
pub mod shared_memory;
#[cfg(windows)]
pub mod timing;
#[cfg(windows)]
pub mod window;
