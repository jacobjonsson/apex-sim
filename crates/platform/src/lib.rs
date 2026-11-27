#![allow(unsafe_code)]

pub mod alloc_count;

#[cfg(windows)]
pub mod audio;
#[cfg(windows)]
pub mod console;
#[cfg(windows)]
pub mod cpu_load;
#[cfg(windows)]
pub mod dinput;
#[cfg(windows)]
pub mod ffb;
pub mod ffb_policy;
#[cfg(windows)]
pub mod gpu_lock;
#[cfg(windows)]
pub mod shared_memory;
#[cfg(windows)]
pub mod timing;
#[cfg(windows)]
pub mod window;
