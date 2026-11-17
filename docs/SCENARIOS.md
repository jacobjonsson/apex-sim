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
| `ff1600_braking` | 100 km/h to a stop at full pedal on the main straight | 26..36 m [est], mean 90-20 km/h -1.55..-1.1 g [est] |
| `ff1600_skidpad` | a 40 m skidpad (`data/scenarios/tracks/skidpad.toml`), speed rising until the car runs wide | 1.2..1.5 g [est] |
| `ff1600_kerb` | Tarzan at 80 % of the robot's speed, the right wheels 0.4 m onto the raised apex kerb | rides it, upright, < 0.05 s on the grass, no spin [policy] |

The physical bands are the FF1600 validation targets
(`crates/vehicle/src/validation.rs`, docs/VALIDATION.md), measured here on
the real track's surface rather than the chassis rig's flat ground.

## The file

```toml
name = "ff1600_braking"          # must be the file's name
about = "one line"
seeds = "what a seed other than 1 changes"   # optional
track = "zandvoort"              # a library id, or a track file under data/
car = "cars/ff1600_placeholder.toml"         # optional, the default
limit = 10.0                     # time limit [s]
sample_hz = 1000.0               # optional: telemetry kept per second (default every step)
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
| `speed`, `speed_share` | hold a speed with the pedals: m/s or `"line"` |
| `robot` | true: the reference robot drives; false: the timeline again |
| `shift_up_rpm`, `shift_down_rpm` | shift above / below these [rpm]; 0 never |

### `[stop]` (optional)

`when = "speed <= 0.3"`, `after = 0.5`: end the run that long after the
condition first holds.

### `[[assert]]`

| Key | |
|---|---|
| `name` | unique in the file; the check's name |
| `metric` | `max`, `min`, `mean`, `first`, `final` (of `channel`), `time` (the window's length), `distance` (driven through the window), `count` (trace events named `event`: spin, off, barrier, contact, ...), `duration` (how long `when` held) |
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
`offset`, `abs_offset`, `progress`, `distance`, `rpm`, `gear`,
`throttle`, `brake`, `steer_deg` (as applied, the robot's too), `fz_min`,
`fz_max`, `airborne`, `on_kerb`, `off_track`, `stop_force`, `pitch_deg`,
`roll_deg`, `upright`, `wetness`, `rim_torque`, `slip_max`.

## `--set`

Every number in a file is a `--set` key by its path: `limit`,
`start.speed`, `conditions.wetness`, `input.0.brake`, `assert.1.max`
(arrays by index). The run's result lists what was set, and the trace's
header the file's SHA-256.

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
