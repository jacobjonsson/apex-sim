# A car's drawn body is a data file of parts, and its driver and cockpit move with it as one block

- Status: accepted
- Code: `tools/drive/src/body.rs` (`Body`, `Part`, `Finish`, `Kit`), `tools/drive/src/car_model.rs` (`in_order`, `part_mesh`, `wing_mesh`, `plate_mesh`, `panel_meshes`, `parts_at`), `tools/drive/src/cockpit.rs` (`CockpitMeshes`), `tools/drive/src/livery.rs` (`car_textures`), `data/visual/bodies/*.toml`, `crates/vehicle/src/params.rs` (`VisualParams::body`)
- Issues: APE-511

## Context

The procedural car (`car_model-ground-frame-and-detail.md`) was the FF1600's loft tables and constants in code: nose, tub, engine cover, cowl, sidepods, roll hoop, mirrors, exhaust, the race numbers' and sponsors' places. A second car (the F4, APE-506) needs a different body with wings, endplates, a halo, a high nose, a floor and an airbox. The glTF route (`visual-gltf-model.md`) loses the cockpit, the arms, the livery, the spoke blur and the moving suspension, so the procedural route has to take a second body. Bodies are drawn, never felt: nothing here reaches physics.

## Decision

- **A body file per car**, `data/visual/bodies/<id>.toml`, named by the car file's `[visual] body`. A car file without one draws `bodies/ff1600.toml`, the first car's (compiled in with `include_str!`, so the FF1600's car file, a frozen input of its reference envelope, stays as it was). The file is read once when the car is loaded (`CarModel::new`); the meshes are built from it then, never per frame.
- **Parts** are a list of four shapes, each with a finish: `loft` (superellipse sections along x, the shape the FF1600 was always drawn with), `wing` (an aerofoil across the car: a NACA four-digit thickness with an open trailing edge, a parabolic camber that bows the chord line down, turned about its leading edge; a multi-element wing is several), `plate` (an outline in x-z extruded across y: endplates, fins), `tubes` (a path of tubes with spheres at the bends: roll hoop, stays, halo). A wing's ends are closed rung by rung between its upper and lower surfaces, not as a fan, because a thin cambered section does not see its own centre.
- **Finishes**: a painted panel (nose, tub, engine_cover, cowl, cockpit_side, sidepod: the livery prints on them as before; plain: the livery's body colour, no print) or a bare material (dark, kit, frame, casting, exhaust). A mirrored part is drawn at -y and +y.
- **Order**: within a finish the parts drawn once come first in file order, then each mirrored part at -y in file order, then at +y. That is the order the FF1600's code appended its meshes in, so its texture atlas packs the panels in the same places and its pictures are the same bits (APE-511: `drive fixtures all` before and after, `apex-shots fixtures`: 136 of 136 images identical).
- **Exact numbers**: values the code used to compute (the hoop's `HOOP_TOP - 0.07`) are written as the doubles they gave (0.95: Python's and Rust's shortest round-trip print agree), and the exhaust's tail is placed from the rear axle as the code did, so `rear_x + -0.45` is `rear_x - 0.45` to the bit.
- **The driver and cockpit are one block**: the driver (helmet, visor, HANS, suit, seat, arms), the harness, the steering wheel, the dash and its instruments stay in code in one cockpit frame (`cockpit.rs`, `arms.rs`, `HELMET`, `EYE`), where the arms' reach, the sight lines past the rim and the eye inside the helmet are tested. A body moves that whole block by `[driver] at` (the FF1600: zero, so its every vertex is the same bits). Its eye is `EYE + at`; the mirrors are on the body and aim at that eye.
- **Cockpit kits**: `[cockpit] kit` picks the instruments as a set, so no car gets a nonsense mix: `dash` is the FF1600's (round suede wheel, tachometer and shift lights on a carbon dash, switches, H-gate lever, a deflector standing on the body's cowl loft).
- **Livery places** in the body: the nose's and engine cover's seams, the race numbers' roundels on the nose and sidepods, the sponsors' names (centre, letter height, panel, weight). The helmet's and suit's designs are the driver's and follow the block.

## Consequences

A new car's look is a data file and a line in its car file, with no code change, as long as its parts are lofts, wings, plates and tubes and its cockpit one of the kits. A new kind of part or kit is code. The car file's `[rollover]` points must stay where its body is drawn: `car_model` tests every car file in `data/cars` and fails a point more than 5 cm from the drawn body. A body file has no tie to the car file's wheelbase and tracks: the body is drawn for one car's geometry, and `body_fits_between_the_wheels` checks it clears the wheels at full lock and travel.
