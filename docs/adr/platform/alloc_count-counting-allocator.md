# Heap allocations are counted per thread by an opt-in global allocator in apex-platform

- Status: accepted
- Code: `crates/platform/src/alloc_count.rs` (`CountingAlloc`, `this_thread`, `installed`, the `COUNT` thread-local)
- Issues: APE-318

## Context

A test or a run must be able to say whether a physics step allocates
(docs/ARCHITECTURE.md, rule 4), while other tests run in the same process.

## Decision

- `CountingAlloc` is the system allocator with a count. A binary or test
  binary that wants the counts installs it as its `#[global_allocator]`
  and reads its own thread's count with `this_thread` before and after
  the code it checks. Counts are per thread, so tests running beside it
  do not add to them.
- It lives in apex-platform because a `GlobalAlloc` is an `unsafe impl`,
  and this is one of the two crates allowed `unsafe`; the sim crates use
  it safely.
- The counter is a `const`-initialised thread-local `Cell` without `Drop`:
  plain thread-local storage that never allocates or registers a
  destructor, so the allocator itself may use it. The cost per allocation
  is two thread-local adds.

## Consequences

A crate cannot install the allocator for its users: `apex_core::phase`
takes the count function from the binary.
