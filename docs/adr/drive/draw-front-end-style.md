# The front end is laid out on a 1920 x 1080 grid in one restrained style

- Status: accepted
- Code: `tools/drive/src/menu/draw.rs` (`build`, `Ui`, `shade`, `highlight`, `chooser`)
- Issues: APE-200

## Context

The front end should look like an instrument, not an arcade game, and must
work on one screen or the centre of three.

## Decision

- Everything is laid out on a 1920 x 1080 reference grid scaled to the
  screen the menus are on (the centre one on triple screens; the side
  screens are only darkened), centred when the screen is not 16:9.
- One style throughout: dark glass panels with soft corners, white text in
  two weights and a grey for what is secondary, and one accent (signal
  orange) for what is highlighted; a bar at the left of the highlighted
  row, `‹ ›` round a value that can be changed, and key hints along the
  bottom.

## Consequences

New screens reuse the grid and the one accent; colour carries meaning only
where something is highlighted.
