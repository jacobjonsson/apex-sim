# Declarative scenarios

A scenario written as data (APE-333): one TOML file in `data/scenarios/`
says which car on which track, where it starts and how fast, a timeline of
inputs, the weather, and named assertions over the run's telemetry. It
runs headless through `drive scenario` beside the scenarios in code
(`tools/drive/src/scenario/list.rs`), with the same event trace, result
schema and evidence bundle (docs/VERIFICATION.md), and its telemetry as a
CSV. The code is `tools/drive/src/scenario/spec.rs`.

```bash
cargo run --release -p apex-drive -- scenario list              # every scenario, its checks, the channels
cargo run --release -p apex-drive -- scenario ff1600_braking    # one
cargo run --release -p apex-drive -- scenario all --seeds 4     # code and specs, 4 seeds each
cargo run --release -p apex-drive -- scenario --file my.toml    # a spec from anywhere
cargo run --release -p apex-drive -- scenario ff1600_braking --set start.speed=20
```

Each run writes `out/scenario/<name>/<seed>.trace` (the inputs as they
take effect, spins, offs, barrier hits, the checks), `<seed>.csv` (car 0's
channels, 100 rows a second), `summary.jsonl` (each assertion's number:
`cargo xtask ab BASE scenario:NAME` compares them) and `result.json`: a
check per run whose metrics are the assertions, each with its band and
the band's source.

## The examples

| Spec | What | Bands |
|---|---|---|
| `ff1600_launch` | standing start on Zandvoort's main straight, full throttle, upshifts at 6500 rpm | 0-100 km/h 4.8..6.5 s [pub] |
| `ff1600_braking` | 100 km/h held for 1 s on the main straight, then the best constant pedal (0.85) to a stop, measured from the pedal (APE-410) | 26..36 m [est], mean 90-20 km/h -1.55..-1.1 g [est] |
| `ff1600_skidpad` | a 40 m skidpad (`data/scenarios/tracks/skidpad.toml`), speed rising until the car runs wide | 1.2..1.5 g [est] |
| `ff1600_kerb` | Tarzan at 80 % of the robot's speed, the right wheels 0.4 m onto the raised apex kerb | rides it, upright, < 0.05 s on the grass, no spin [policy] |
| `ff1600_rollover` | dropped on its roof on the main straight at 5 m/s, full throttle, the robot from 1 s (APE-484) | rear wheels <= 10 N and no faster than dropped on its roof, the robot off the pedals with no spin recovery, <= 4 s on its roof, righted by the marshal [policy] |
| `f4_launch` | the F4's standing start, the robot on the pedals and paddles (flat out in 1st its full boost spins the rears) (APE-509) | 0-100 km/h 3.3..4.5 s [est], no slide over 3 deg, no spin [policy] |
| `f4_braking` | the F4 at 100 km/h for 1 s (the hold asks 28.0 m/s), then its best constant pedal (0.80) to a stop | 20.5..26 m [est], mean 90-20 km/h -1.85..-1.5 g [est] |
| `f4_skidpad` | the F4 on the 40 m skidpad, the speed rising to 30 m/s | 1.4..1.75 g [est] |
| `f4_kerb` | the F4 through Tarzan at 80 % of its robot's speed, the right wheels 0.4 m onto the apex kerb | rides it, upright, < 0.05 s on the grass, no spin [policy] |
| `wall_burnout` | into the fence after the back straight, held at full throttle: the inside rear spins at the limiter | tire surface <= 300 degC pinned (from 30 s), <= 320 degC through the spin [est] (APE-369) |

The physical bands are each car's validation targets
(`data/targets/validation/<car>.toml`, docs/VALIDATION.md), measured here
on the real track's surface rather than the chassis rig's flat ground.
The `f4_*` specs name `car = "cars/f4.toml"`; `cargo xtask envelope --car
f4` runs them.

## The long-run suite (APE-335)

Specs with `suite = "long"` run only on request: `drive scenario long`,
`cargo xtask verify --long`, or `cargo test -p apex-drive long_suite --
--ignored`. Each runs for minutes of simulated time, the car's
invariants checked every step (docs/PROPERTIES.md), and with `repeat =
true` it is run twice and the car's state compared each second: a run
that does not reproduce fails `reproducible`. About 2 minutes on 16
threads. One car on the track: the pack race went with the robot
opponents (APE-386).

| Spec | What | Measured (seed 1) |
|---|---|---|
| `long_wet_dry_laps` | the robot alone, 8 laps (1000 s), the track dry, 0.3, 0.7, fully wet, 0.4 and dry again | 7.5 laps, 1 marshal reset, 5 spins, tires to 192 degC |

| `long_stress_inputs` | noisy steering and pedals, a rest with the engine off and a restart, resets, gear hunting, full-lock doughnuts, clutch dumps (240 s) | 3.4 km, 4 spins, engine off 0 rpm then restarted |
| `long_barrier_strikes` | 16 strikes into the barriers, alternating sides at up to 25 m/s, braking after each and reset | 26 barrier hits, never over 36 m from the centreline |

When a run goes wrong, a **minimal trace** sits beside its trace
(`<seed>.min.trace`, also in the evidence bundle): for a broken invariant
the seconds before it and the car's state; for a run that did not
reproduce, the events of both runs from the last identical checkpoint, and
car 0's channels at the first sample that differs. `--inject nudge@N`
(the velocity nudged by 1 um/s, which breaks no invariant) shows a repeat
catching it.

The suite found that a rear tire spinning against a wall or in a pile
heats past 600 degC with nothing to stop it (APE-369); the specs brake
after a hit until that is fixed, and report their hottest tire.

## Campaigns (APE-344)

A campaign sweeps one scenario over a grid of `--set` values and seeds,
and reports how the car and the robot behave in each cell: where the
limit is, and a command that reproduces every run that went wrong. The
files are `data/campaigns/*.toml`; the code is
`tools/drive/src/scenario/campaign.rs`.

```bash
cargo run --release -p apex-drive -- campaign list
cargo run --release -p apex-drive -- campaign ff1600_pace_grip          # one
cargo run --release -p apex-drive -- campaign all --seeds 4             # every campaign, 4 seeds a cell
cargo run --release -p apex-drive -- campaign compare BASE_DIR NOW_DIR  # two runs' cells, what moved
```

| Campaign | Scenario | Sweeps | Found (2 seeds) |
|---|---|---|---|
| `ff1600_pace_grip` | `campaign_pace_lap`: one flying lap by the robot | pace 1.0..1.4 g x wetness 0, 0.25, 0.5 | clean dry to 1.2 g (117.9 s), to 1.1 g at 0.25, to 1.0 g at 0.5 |
| `ff1600_kerb_strikes` | `campaign_kerb_strike`: Tarzan on its apex kerb | speed 0.8..1.1 of the robot's x the wheels 0.4..1.4 m onto the kerb | clean to 1.0 at every overlap; at 1.1 it spins at turn-in |
| `ff1600_steer_kicks` | `campaign_steer_kick`: a 0.3 s steering kick, the robot driving before and after | 10..90 deg x the main and back straights | main straight clean only at 10 deg; at 60 deg it rolls (APE-484) |

The scenarios a campaign runs are specs with `suite = "campaign"`: `drive
scenario NAME` runs one alone, `scenario all` and `long` leave them out.

Each run is judged by the spec's assertions and by its incidents: the
trace's events for car 0 named in `incidents` (by default `spin`, `off`,
`barrier`, `marshal.reset` and `lap.invalid`). A run is **clean** when
its checks pass and it has none. Per cell the report gives runs, passed,
clean, incidents, marshal resets, the median best lap and the median peak
body slip. Along the first sweep, for each value of the others, it gives
the **limit**: the last value where every seed is clean before the first
that is not, and what happened first there. Every run that is not clean
gets its trace and a `drive scenario NAME --seed K --set ...` line that
reruns it alone, step for step the same.

`out/campaign/<name>/` holds `report.md` (the tables, limits and
reproductions), `runs.jsonl` (one line per run: the cell, the seed, the
behaviour numbers, the spec's metrics, the repro), `runs.csv`, and
`runs/<cell>/<seed>.trace` (`.min.trace` beside a broken invariant).
`campaign compare` reads two `runs.jsonl` (or their directories) and
lists the cells whose clean count, incidents, marshal resets, median lap
or median slip moved, before -> after.

```toml
name = "ff1600_pace_grip"        # must be the file's name
about = "one line"
scenario = "campaign_pace_lap"   # a scenario by name (a spec or one in code)
seeds = 2                        # per cell (default 2; --seeds overrides)
incidents = ["spin", "off"]      # optional: what counts against clean

[[sweep]]                        # the first sweep is the one the limit walks
name = "pace_g"
keys = ["start.pace_g"]          # --set keys, all set to each value
values = [1.0, 1.1, 1.2, 1.3, 1.4]

[[sweep]]
name = "wetness"
keys = ["conditions.wetness"]
values = [0.0, 0.25, 0.5]
```

The sim has one car (practice only, APE-386), so a disturbance is
scripted on the car itself (a steering kick, a kerb, water), not traffic.

## The file

```toml
name = "ff1600_braking"          # must be the file's name
about = "one line"
seeds = "what a seed other than 1 changes"   # optional
track = "zandvoort"              # a library id, or a track file under data/
car = "cars/ff1600_placeholder.toml"         # optional, the default
limit = 10.0                     # time limit [s]
sample_hz = 1000.0               # optional: telemetry kept per second (default every step)
suite = "quick"                  # or "long": run by `drive scenario long` only
repeat = false                   # true: run twice, states compared every checkpoint_s
checkpoint_s = 1.0
marshal = false                  # true: the marshal may put car 0 back while the timeline drives
```


### `[conditions]` (optional)

| Key | Default | |
|---|---|---|
| `wetness` | 0 | water on the track, 0 dry .. 1 wet (`Track::set_wetness`) |
| `air_c`, `road_c` | 20, 25 | air and road temperature [degC] |
| `[[conditions.change]]` | | `t` [s], `wetness`: the track changes during the run |

### `[start]`

Where car 0 starts: one of `s` (metres along the lap), `straight` (the
k-th straight by length, 0 the longest), `corner` (the k-th bend in lap
order, at its tightest point) or `kerb` (the k-th kerb in lap order; the
trace's header says which), plus:

| Key | Default | |
|---|---|---|
| `into` | 0 | metres on from that place (negative: before) |
| `offset` | `"line"` | `"line"` (the robot's racing line), `"centre"`, `"kerb"`, or metres left of the centreline |
| `across` | 0 | metres left of `offset` |
| `yaw_deg` | 0 | turned from the lane's heading, left positive |
| `speed` | 0 | m/s, or `"line"`: the robot's planned speed there |
| `speed_share` | 1 | a share of `speed` |
| `warm` | true | tires and brakes warm, else at the air's temperature |
| `grid` | false | stay in grid slot 1 rather than be placed |
| `pace_g` | | car 0's robot plans at this pace [g] |
| `roll_deg`, `lift` | 0 | rolled about its length this far (180: on its roof) and lifted this far [m] once placed, to drop it |
| `[start.jitter]` | | `into`, `across`, `yaw_deg`, `speed`: seeds other than 1 move the start by up to +- this |

### `[[input]]`: the timeline

Keys in time order. Each value holds until a later key sets it again;
`ramp` [s] blends a key's numbers in from where they were.

| Key | |
|---|---|
| `t` | from this time [s] |
| `ramp` | blend this key's numbers in over this long [s] |
| `throttle`, `brake` | pedals 0..1 (setting either stops a speed hold) |
| `clutch` | 0..1 (1 down); negative: the automatic clutch (the default) |
| `steer_deg` | steering-wheel angle [deg], left positive (stops a lane hold) |
| `lane` | hold a lane: `"line"`, `"centre"`, `"kerb"` or metres left (pure pursuit 15 m ahead, with an integral term) |
| `kerb_overlap` | for `lane = "kerb"`: the wheels on the kerb's side this far onto it [m] (0.3). The kerb lane is the racing line, blended onto the start's kerb over the 30 m before it and back by its end |
| `speed`, `speed_share` | hold a speed with the pedals: m/s or `"line"`. A PI hold: it starts from 0.3 throttle and learns the throttle that holds the speed (1 per m/s short, learning 1 per m/s per s, not while the pedal is flat out or off), and brakes 0.2 per m/s over |
| `robot` | true: the reference robot drives; false: the timeline again |
| `shift_up_rpm`, `shift_down_rpm` | shift above / below these [rpm]; 0 never |
| `reset` | once: car 0 put back at rest on the racing line where it is |
| `engine_off` | once: the engine switched off (a rest) |
| `starter`, `auto_start` | the starter held; the engine restarting by itself when stalled (the car's default) |
| `noise_steer_deg`, `noise_pedal`, `noise_hz` | seeded noise on the timeline's inputs (not the robot's): steering +- deg, pedals +-, a new value `noise_hz` times a second (4) |

### `[stop]` (optional)

`when = "speed <= 0.3"`, `after = 0.5`: end the run that long after the
condition first holds.

### `[[assert]]`

| Key | |
|---|---|
| `name` | unique in the file; the check's name |
| `metric` | `max`, `min`, `mean`, `first`, `final` (of `channel`), `time` (the window's length), `distance` (driven through the window), `count` (trace events named `event`: spin, off, barrier, marshal.reset, recover, ...; `car` for one car's), `duration` (how long `when` held) |
| `channel` | for max, min, mean, first, final |
| `from`, `to` | the window: a time [s], or a condition (the first sample where it holds; `to` searched from `from`). Default the whole run |
| `when` | only the samples where this holds (and what `duration` times) |
| `smooth` | a trailing moving average over this long first [s] |
| `min`, `max` | the band; neither: the number is reported, not judged |
| `unit` | default the channel's (or s, m, count) |
| `source` | required: `measured`, `regulatory`, `published`, `estimated`, `baseline` or `policy` (docs/VERIFICATION.md) |
| `note` | where the band comes from |

A metric that cannot be measured (a condition that never held) fails.

Conditions are `CHANNEL OP NUMBER` with `>=`, `<=`, `>` or `<`
(`speed_kmh >= 100`).

### Channels (car 0)

`drive scenario list` prints them with units: `t`, `speed`, `speed_kmh`,
`vx`, `long_g`, `lat_g`, `yaw_rate`, `slip_deg`, `abs_slip`, `lap_s`,
`offset`, `abs_offset`, `progress`, `laps`, `rescues`, `distance`, `rpm`, `gear`,
`throttle`, `brake`, `steer_deg` (as applied, the robot's too), `fz_min`,
`fz_max`, `fz_fl`, `fz_fr`, `fz_rl`, `fz_rr`, `airborne`, `on_kerb`,
`off_track`, `stop_force`, `pitch_deg`, `roll_deg`, `upright`,
`rollover_force` (the ground on the roll hoop, nose and gearbox),
`wetness`, `rim_torque`, `slip_max`, `tire_temp`.

While the timeline drives car 0 the marshal leaves it alone (the
timeline has `reset`; `marshal = true` changes that); once `robot =
true`, the marshal looks after it as in `drive lap`.

## `--set`

Every number in a file is a `--set` key by its path: `limit`,
`start.speed`, `conditions.wetness`, `input.0.brake`, `assert.1.max`
(arrays by index). The run's result lists what was set, and the trace's
header the file's SHA-256.

## `--car`

`drive scenario ... --car FILE` and `drive campaign ... --car FILE`
(a car file relative to `data/`, `cars/NAME.toml`) run every scenario of
the run with that car (APE-502): the scenarios in code, which otherwise
drive the FF1600, and the spec files too, whose own `car =` it
overrides. One flag for the whole run, so a second car is checked
against the same starts, timelines and bands as the first; a band that
was set for the FF1600 judges the other car by the FF1600's numbers, so
read a failure there as a difference, not necessarily a fault. The
result's inputs name the car; with `--car`, so do the trace's header and
every rerun and repro line.

## Governance

The specs' bands are governed references (`scenario_specs` in
`data/verify/references.toml`, APE-332): `cargo xtask verify`'s `refs`
check reports every change a branch makes under `data/scenarios/` as
needs review, each assertion classified: a narrower band `tightened`, a
wider one (or a dropped end) `loosened`, a moved one `shifted`, a new or
dropped assertion `added` / `removed`, a changed `source` or a change to
the scenario itself (start, inputs, conditions) `changed`. A new spec is
`added`. Say where a band comes from in its `source` and `note`; an
estimate is not a measurement.
