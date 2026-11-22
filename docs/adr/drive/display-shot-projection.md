# A screenshot with its own camera is drawn with one symmetric projection, never split over the triple screens

- Status: accepted
- Code: `tools/drive/src/app/display.rs` (`frame_screens`, `ShotView::own_projection`), `tools/drive/src/app/render_loop.rs`
- Issues: APE-116

## Context

On triple screens each third of the window is one monitor with its own off-axis projection, which sets the field of view from the rig's geometry. A shot that brings its own camera and field of view (an orbit, a mirror zoom, a scenery camera) loses its field of view under that projection: a mirror shot came out as the arm and the dash (APE-116).

## Decision

`frame_screens` returns no screen split for a shot whose view has its own projection: that frame is drawn with the shot camera's one symmetric projection over the whole window, as on a single screen. The live view and the driver's-eye shots (cockpit, posed cockpit) keep the triple screens.

## Consequences

Own-camera shots taken on a triple-screen rig look as they do on one screen. A new `ShotView` must say whether it brings its own projection.
