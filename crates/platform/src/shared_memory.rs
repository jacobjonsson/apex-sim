//! Named shared memory that other programs can read: a page-file-backed
//! file mapping (`CreateFileMappingW`) mapped writable into this process.
//!
//! The drive tool publishes its dash telemetry this way (see
//! `tools/drive/src/dash.rs`): wheel and dash software (SimPro Manager,
//! SimHub) open the mapping by name and read it.

use std::ffi::c_void;
use windows::Win32::Foundation::{CloseHandle, ERROR_ALREADY_EXISTS, GetLastError, HANDLE, INVALID_HANDLE_VALUE};
use windows::Win32::System::Memory::{
    CreateFileMappingW, FILE_MAP_ALL_ACCESS, MEMORY_MAPPED_VIEW_ADDRESS, MapViewOfFile, PAGE_READWRITE,
    UnmapViewOfFile,
};
use windows::core::HSTRING;

/// A named, writable shared-memory block of a fixed size. It exists for as
/// long as this or any other process keeps it open, and starts zeroed when
/// this process creates it.
#[derive(Debug)]
pub struct SharedMemory {
    mapping: HANDLE,
    view: *mut u8,
    len: usize,
    existed: bool,
}

// SAFETY: the view is plain memory owned by this value; nothing in it is
// tied to the creating thread.
unsafe impl Send for SharedMemory {}

impl SharedMemory {
    /// Creates (or opens, if it exists already) the mapping `name`, e.g.
    /// `Local\acpmf_physics`, and maps its first `len` bytes. Fails if an
    /// existing mapping of that name is smaller than `len`.
    pub fn create(name: &str, len: usize) -> windows::core::Result<Self> {
        let size = len as u64;
        // SAFETY: INVALID_HANDLE_VALUE asks for page-file backing; the name is
        // a valid null-terminated wide string for the duration of the call.
        // The handle is owned and closed in Drop (or below on failure).
        let mapping = unsafe {
            CreateFileMappingW(
                INVALID_HANDLE_VALUE,
                None,
                PAGE_READWRITE,
                (size >> 32) as u32,
                size as u32,
                &HSTRING::from(name),
            )?
        };
        // SAFETY: reads this thread's last error, set by the call above.
        let existed = unsafe { GetLastError() } == ERROR_ALREADY_EXISTS;
        // SAFETY: `mapping` is a valid file-mapping handle; a failed map
        // returns a null address, checked below.
        let view = unsafe { MapViewOfFile(mapping, FILE_MAP_ALL_ACCESS, 0, 0, len) };
        if view.Value.is_null() {
            let err = windows::core::Error::from_thread();
            // SAFETY: we own the handle and close it once, here.
            unsafe {
                let _ = CloseHandle(mapping);
            }
            return Err(err);
        }
        Ok(Self { mapping, view: view.Value.cast(), len, existed })
    }

    /// Size of the mapped block [bytes].
    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Whether the mapping existed before (another process had it open).
    pub fn existed(&self) -> bool {
        self.existed
    }

    /// Copies `bytes` to the start of the block. Panics if they don't fit.
    /// Readers in other processes may see a write half done; the formats we
    /// publish carry a packet counter for that.
    pub fn write(&mut self, bytes: &[u8]) {
        assert!(bytes.len() <= self.len, "{} bytes into a {}-byte shared block", bytes.len(), self.len);
        // SAFETY: the view is valid and writable for `self.len` bytes while
        // `self` lives, and `bytes` (ours) cannot overlap it.
        unsafe { std::ptr::copy_nonoverlapping(bytes.as_ptr(), self.view, bytes.len()) };
    }
}

impl Drop for SharedMemory {
    fn drop(&mut self) {
        // SAFETY: we own the view and the handle and release each once.
        unsafe {
            let _ = UnmapViewOfFile(MEMORY_MAPPED_VIEW_ADDRESS { Value: self.view.cast::<c_void>() });
            let _ = CloseHandle(self.mapping);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A second mapping of the same name sees what the first wrote.
    #[test]
    fn a_second_mapping_reads_what_the_first_wrote() {
        let name = format!("Local\\apex_sim_shm_test_{}", std::process::id());
        let mut a = SharedMemory::create(&name, 64).unwrap();
        assert!(!a.existed());
        a.write(&[1, 2, 3, 4]);
        let b = SharedMemory::create(&name, 64).unwrap();
        assert!(b.existed());
        // SAFETY: `b`'s view is valid for 64 bytes.
        let seen = unsafe { std::slice::from_raw_parts(b.view, 6) };
        assert_eq!(seen, &[1, 2, 3, 4, 0, 0]);
    }
}
