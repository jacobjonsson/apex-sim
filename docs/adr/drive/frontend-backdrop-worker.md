# The front end builds each backdrop on a worker thread and the render thread only swaps it in

- Status: accepted
- Code: `tools/drive/src/frontend.rs` (`run`, `Build`, `Backdrop::apply`, `SETTLE_CHOICE`, `Devices`)
- Issues: APE-93, APE-137, APE-150, APE-200

## Context

The menus are drawn over the scene the driving mode draws (track, scenery, the car), following the highlighted track and car live. Building a track's meshes, scenery, surface maps and sky takes seconds; doing it on the render thread froze the menus. The front end reads input devices only when handed them, and never runs force feedback.

## Decision

- Once a choice has stayed put for `SETTLE_CHOICE` (0.3 s), a worker thread builds the new track's meshes, scenery, surface maps and sky and the car's meshes (`Build`), and packs the meshes into GPU memory through the renderer's copy queue (`MeshPacker`); the sky and maps are uploaded on the worker too. One build at a time; scrolling through a list builds only where it stops, and a build whose choice has moved on is dropped for the newer one.
- The render thread then drops the old track from the one renderer the front end keeps (`Renderer::clear_track`), adds the packed meshes and points the maps and the sky at their textures: no upload and no wait on the render thread (APE-137). The old backdrop keeps moving behind the menus meanwhile.
- The photo-scanned texture sets are decoded on a thread while the window, renderer and first backdrop start (APE-93), and go in before the first backdrop shows: no frame has been drawn yet, so none waits for the upload, and track switches never touch them. The first backdrop waits for them, so the ground never shows procedural first and then changes; it goes in on the next pass round the loop, not the one with the upload. They are loaded once per process, so driving afterwards takes them as they are (APE-150).
- Input order each frame: every device is polled and the calibration under way sees it first. The wheel's buttons and hat then drive the menus, unless a calibration is waiting for a button (before or after this poll): the press that answers it must not also choose on the screen it leads to. The wheel is read every frame regardless, so a button still held when the menu has it back is not a new press.
- Devices are read shared, never for force feedback (APE-200); `drive menu-preview` runs with the keyboard only.

## Consequences

A frame's hitch at a backdrop switch is the swap alone, measured by the front end's switch watch. Anything new in a backdrop must be built and uploaded on the worker to keep that.
