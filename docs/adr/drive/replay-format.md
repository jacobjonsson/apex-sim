# A replay stores only the setup and the per-step inputs, XOR-coded, and ends with the car's digest

- Status: accepted
- Code: `tools/drive/src/replay.rs` (`VERSION`, `Header`, `Command`, `TapeWriter`, `Taped`, `CarInputs`, `Tape::parse`, `Player`)
- Issues: APE-386, APE-189, APE-222, APE-238, APE-259, APE-264, APE-167, APE-31

## Context

The physics is deterministic (docs/CONVENTIONS.md, Time): the same car,
track, weather and per-step inputs give the same state, bit for bit, in
the same build. A session must replay exactly and prove that it did, at a
cost the physics thread can carry every step.

## Decision

A replay stores no state, only the session's setup (header) and what the
car was told, in order: the controls of each step and the discrete
commands between steps (reset, shifts, starter, H lever, back on the
track). Wall-clock pacing, device polling, FFB and telemetry never reach
the car and are not recorded. The file ends with the step count and the
car's final `Car::state_digest`, so playback can prove it ended where the
recording did.

File format, version 14, little-endian (`str` = u16 length + UTF-8):

```text
magic        8 bytes  "APEXRPLY"
version      u16      14 (1 to 13 are read too)
dt           f64      physics step [s]
car          str      car file, relative to data/
track        str      track file, relative to data/; empty = proving ground
track id     str      track library id; empty = none (v2 on)
track digest u8 + u64 1 and Track::data_digest, or 0 and 0 (v2 on)
wetness      u8 + f64 1 and the --wet override, or 0 and 0.0 (track's own)
air, road    f64 f64  ambient temperatures [K]
flags        u8       bit 0 warm tires, 1 thermal grip, 2 auto-start,
                      3 damage (v5), 4 brush tire model (APE-167; 0: Magic
                      Formula), 5 warm brakes (v9, APE-222; before it bit 0
                      warmed both), 6 cold engine (v11, APE-259)
source       str      who drove ("driver", "robot", ...), informational
start digest u64      Car::state_digest of the car as set up, before step 1
fuel         u8 + f64 1 and the fuel at the start [kg], or 0 and 0 (v8, APE-189)
brakes       u8 + 6 x f64  bit 0 pads given, 1 fluid water given, 2 brake
                      pedal read as travel, 3 4 5 ABS, TC, ESC switched off
                      (v12, APE-264); the pads [m] FL FR RL RR, the fluid's
                      water [%], the pedal's reserve (v10, APE-238); bit 6
                      the driver started in the pit box (v13)
body         ops until the end op (or the end of the file, if cut short)
```

Ops, each starting with a tag byte:

```text
0x80 | m     one physics step; m says what changed since the previous step:
             bit 0 steering, 1 throttle, 2 brake, 3 clutch value,
             bit 4 clutch pedal present (Controls::clutch is Some).
             Each changed value follows, in that order, as the XOR of its
             f64 bits with the previous step's: a length n (1..=8) and the
             n low bytes (the XOR's zero high bytes dropped).
             Before the first step every value is 0.0 and the clutch absent.
0x01         reset (back to the start, tires keep their temperatures)
0x02 0x03    shift up, shift down (sequential)
0x04 0x05    starter released, held
0x06         H lever: none (sequential shifting)
0x07 i32     H lever position (-1 R, 0 N, 1.. gears)
0x08 u64     other cars' combined digest (v4 to 13 with a field; never
             in a file this build plays)
0x09 3 x f64 back on the track (v5): x, y [m], yaw [rad], at rest
0x7F         end: u64 steps, u64 final Car::state_digest
```

- Starter and lever are written only when they change (they are setters,
  called every frame); a reset forgets the last values, so the first call
  on the new car is always written.
- XOR coding against the previous step makes nearby values cost fewer
  bytes and unchanged ones none: measured 12.0 bytes per step for `drive
  lap 2` (the robot modulates steering, throttle and brake every step;
  144 s, 1.72 MB, 12 kB/s), 8.9 for the track preview, 2.2 on the proving
  ground. Raw f64 controls would be 33.
- Files from versions 3 to 13 carry a grid slot, a field of robot cars, a
  race, qualifying and a grid after the start digest (APE-24, APE-37,
  APE-39). They are read; one car in practice plays, and a recording that
  used any of them is refused, saying why, as the sim is practice only
  (APE-386).
- The robot drives through `CarInputs`, so a recording wrapper (`Taped`)
  sees every command it gives. `TapeWriter::step` is called with each
  step's controls just before `Car::step`.
- The writer takes storage in blocks of 1 MiB (`BLOCK`, 1 << 20 bytes), so a long session
  never copies what it already recorded: no reallocation stall on the
  physics thread. The file is written when the session ends.

## Consequences

Exactness needs the same build and the same data: the header names the car
and track files (and the library id), the start digest catches a changed
car or tire file, and the track digest a changed track file or heightmap.
A file cut off mid-op plays up to the last whole op; anything malformed is
an error. A new input that reaches the car needs a new version.
