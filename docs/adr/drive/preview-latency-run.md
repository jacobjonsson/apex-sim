# The preview times input to force against a simulated wheel, and its run starts with the render loop's first frame

- Status: accepted
- Code: `tools/drive/src/app/preview.rs` (`preview`), `tools/drive/src/app/shared.rs` (`Shared::rendering`, `SIMULATED_WRITE_TIME`)
- Issues: APE-139, APE-406

## Context

`drive preview` is the device-free check of the renderer and of the latency chains `drive` has with a real wheel (input to force, input to photon). It must time the same software path without touching a device, and its screenshots are due at fixed shares of the run.

## Decision

- The FFB thread runs against a simulated wheel (`ForceFeedback::start_simulated`, no device): the robot turns it, physics stamps each torque with the wheel poll it read, and each force write blocks `SIMULATED_WRITE_TIME`, 1 ms, as measured on the Alpha EVO base. This times the software part of input to force exactly as `drive` runs it.
- The FFB meter uses the configured wheel's scale (`ffb_gain / base_max_torque_nm`) when there is a config; nothing is sent to any device.
- The telemetry stream starts before the FFB thread: its FFB lane's producer is handed to the FFB thread, which pushes its output there every tick.
- Physics publishes the car where it stands, then waits for the render loop to set `Shared::rendering` before its clock starts. The renderer takes seconds to start (shaders, sky, scenery); a run timed from before that ended that much before the shots due late in it, which were dropped (APE-139). The robot's run and the screenshots share one clock.
- In lockstep (`--repeatable`), physics waits for the render loop to ask for the next frame's steps before it stamps the input. Stamped before the wait, the input aged by however long the last frame took (the first frame's pipelines, a screenshot's copy), and the next frame's input -> present counted it (APE-406).

## Consequences

The preview's latency numbers are the software path only; the base's own latency is the 1 ms stand-in. Changing the order of these waits changes the latency the preview reports.
