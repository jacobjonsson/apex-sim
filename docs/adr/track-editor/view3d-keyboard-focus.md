# The 3D view takes the keyboard focus when it opens

- Status: accepted
- Code: `tools/track-editor/web/view3d.js` (opening the view)
- Issues: APE-427

## Context

The 3D view's keys (+ and - stretch the heights, Esc closes) are its
canvas's. Opened from its button, the focus stayed on the button: Esc did
nothing while + and - zoomed the hidden map.

## Decision

Opening the view focuses its canvas.

## Consequences

Keys typed while the 3D view is open go to it, not to the map below.
