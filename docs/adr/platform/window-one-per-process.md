# One Win32 window per process, allowed past the desktop's size

- Status: accepted
- Code: `crates/platform/src/window.rs` (`Window::new`, the window procedure, `MAX_WINDOW`)
- Issues: none

## Context

The renderer needs one window; triple screens span one borderless window
across the displays.

## Decision

- Window events are collected through process-wide state, so there is
  one window per process.
- The window class is registered once per process: a window made before
  (`drive bench` runs one per preset; GPU tests run side by side) already
  registered it, and it serves again.
- Windows caps a window at the desktop's size. A triple-screen benchmark
  (`drive bench`, 5760x1080) on one smaller monitor needs it bigger, so
  `WM_GETMINMAXINFO` raises the cap to 16384 px (Direct3D 12's largest
  texture), running off the screen's edge.

## Consequences

A second simultaneous window in one process would share the event state.
