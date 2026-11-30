# The car menu lists the cars up the ladder and starts on the last car driven

- Status: accepted
- Code: `tools/drive/src/menu/mod.rs` (`CarInfo::all`, `ladder_order`, `Menu::new`, `Menu::car_to_remember`, `downforce_spec`), `tools/drive/src/menu/settings.rs` (`last_car`, `write_car`), `tools/drive/src/frontend.rs` (`remember_car`)
- Issues: APE-513

## Context

With a second car (the F4) the car menu sorted the files by name, so the
F4 came first, and the menu always started on the FF1600 whatever was
driven last. The cars are one ladder (FF1600, F4, F3, F2, F1), and a
driver who moved up wants to stay on the car he chose.

## Decision

- The list is ordered by peak power below the rev limit, ties by file:
  that is the ladder's order without a rank to keep in each car file.
- The car is remembered as the top-level key `car = "cars/<file>.toml"` in
  config/controls.toml, written only when Drive is chosen with a car other
  than the one remembered (the last car driven, not the last one looked
  at). It is edited in place like the settings
  (`settings-config-in-place.md`) and read back before it is kept; with no
  config yet nothing is written.
- The menu starts on the remembered car; when that file is gone, or
  nothing is remembered, on `DEFAULT_CAR` (the FF1600), else the first car.
- Downforce is quoted at 200 km/h at the design ride height as
  `0.5 rho v^2 ClA` with the simulation's own air density
  (`apex_vehicle::car::AIR_DENSITY`), in kg (over `GRAVITY`) and N; a car
  without lift coefficients reads "None". Top speed is the limiter in top
  gear on the loaded rear radius, not drag-limited.

## Consequences

`drive` without the menu still takes `--car` (default the FF1600); it
neither reads nor writes the remembered car. A car file added with more
power than the others goes to the end of the list.
