use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::ops::Sub;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Allocations {
    pub count: u64,
    pub bytes: u64,
}

impl Sub for Allocations {
    type Output = Allocations;
    fn sub(self, rhs: Allocations) -> Allocations {
        Allocations { count: self.count - rhs.count, bytes: self.bytes - rhs.bytes }
    }
}

thread_local! {
    static COUNT: Cell<u64> = const { Cell::new(0) };
    static BYTES: Cell<u64> = const { Cell::new(0) };
}

#[inline]
fn note(size: usize) {
    let _ = COUNT.try_with(|c| c.set(c.get() + 1));
    let _ = BYTES.try_with(|b| b.set(b.get() + size as u64));
}

#[derive(Debug, Clone, Copy, Default)]
pub struct CountingAlloc;

// SAFETY: every call goes straight to `System` with the caller's
// arguments; the count touches only const thread-locals, which neither
// allocate nor run destructors.
unsafe impl GlobalAlloc for CountingAlloc {
    #[inline]
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        note(layout.size());
        // SAFETY: the caller upholds `GlobalAlloc::alloc`'s contract.
        unsafe { System.alloc(layout) }
    }

    #[inline]
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        note(layout.size());
        // SAFETY: as `alloc`.
        unsafe { System.alloc_zeroed(layout) }
    }

    #[inline]
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        // SAFETY: the caller upholds `GlobalAlloc::dealloc`'s contract.
        unsafe { System.dealloc(ptr, layout) }
    }

    #[inline]
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        note(new_size);
        // SAFETY: the caller upholds `GlobalAlloc::realloc`'s contract.
        unsafe { System.realloc(ptr, layout, new_size) }
    }
}

pub fn this_thread() -> Allocations {
    Allocations { count: COUNT.try_with(Cell::get).unwrap_or(0), bytes: BYTES.try_with(Cell::get).unwrap_or(0) }
}

pub fn installed() -> bool {
    let before = this_thread();
    drop(std::hint::black_box(Box::new(std::hint::black_box(1u64))));
    this_thread().count > before.count
}
