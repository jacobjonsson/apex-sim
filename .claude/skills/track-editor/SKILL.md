---
name: track-editor
description: Fix an imported track by hand with the track editor's command line, and answer Jacob's notes on it. Use when Jacob asks to work the open notes on a track ("look at my notes on Zandvoort"), to fix a track's asphalt edges, centreline, kerbs, run-off, barriers, stands or start line, or to iterate on a track in the editor (preview, before/after pictures, robot laps).
---

# Working a track in the track editor

The editor (`tools/track-editor`, docs/TRACK_EDITOR.md) shows a built track
over its aerial photo and LiDAR. Jacob pins notes on the map in his
browser; you answer them from the command line. Hand fixes go into the
**edits file**, `data/tracks/edits/<id>.edits.toml`, which `track-import`
applies on every build. You never edit the track file itself.

Run the commands from the repository. They touch no devices:

```bash
cargo run --profile fast-release -p apex-track-editor -- COMMAND TRACK ...
```

(`--release` works the same, slower to build. Below, `te` stands for that
command line.) Every picture is a PNG of at most 2000 px: Read it.

## The loop

1. **Read the notes.** `te notes zandvoort` prints each note that is not
   resolved: its id (`n3`), where it is (grid point, s and offset on the
   current build), its thread, and a picture 60 m round it in
   `out/track-editor/zandvoort/notes/n3.png`. Read every picture. Under
   each picture is the line that turns its pixels into grid points (step 3).
2. **Look around.** `te render zandvoort --at 330 --size 60 --px 1000
   out/track-editor/look/tarzan.png` centres on lap distance 330 m
   (`--offset D`: D metres to the left; `--grid E,N` centres on a grid
   point). Pick the layers for the question:
   - `photo` (default): edges, kerbs, gravel, white lines;
   - `asphalt`: the photo's asphalt-ness band, black asphalt, bright verge
     (the edge search measures in it);
   - `height` (surface minus ground): walls, barriers, fences, stands,
     trees; `hillshade` and `slope`: the ground's shape;
   - `heightmap`: the build's own terrain (all there is without raw data).
   Overlays (`--overlays`): `track` (edges cyan left, violet right, s every
   50 m), `kerbs`, `runoff`, `barriers`, `buildings`, `pit`, `edits`
   (magenta, with ids), `notes`, `grid` (10 m in the track frame).
   `--compare` draws the preview with the current build's edges dashed
   under it. `te findings zandvoort` lists the build's suspicious places
   (unmeasured or off-measurement edges, width jumps, edges past walls,
   odd kerbs, plane-fit residuals), each with s, side and a grid point to
   render at; `out/track-import/<stem>/stations.csv` says per 1 m station
   where each edge came from (photo, intensity, grass, hand, filled) and
   how far the smoothing moved it.
3. **Get grid coordinates.** Every position in the edits file is on the
   recipe's source grid (easting, northing in metres: RD New for
   Zandvoort, UTM 31N for Magny-Cours), not in the track frame. `render`
   prints how its pixels map:

   ```text
   centre E 97569.24 N 489659.13, 0.1200 m a pixel, north up: pixel (u, v) from the top left is E = 97509.24 + (u + 0.5) * 0.1200, N = 489719.13 - (v + 0.5) * 0.1200
   ```

   Find the pixel of what you want to mark (column u, row v; `cargo run
   --release -p apex-shots -- crop IN OUT --rect x,y,w,h --zoom 4` to look
   closer, the rect in the picture's own pixels), then work out E and N
   with that line. Render small (40-60 m at 1000 px, 4-6 cm a pixel) where
   it matters; trace an edge with a point every 5-10 m, closer in a tight
   corner. Other sources of grid points: a note's `at`; `te geometry
   zandvoort` (JSON) has `frame.origin` [E, N, z] and the stations in the
   track frame, so a station's grid point is `origin + (x, y)` and its
   edges are in `edges.left_x/left_y/right_x/right_y`.
4. **Edit the file.** `data/tracks/edits/<id>.edits.toml`; the schema with
   an example of every kind is the header of
   `tools/track-import/src/edits.rs` (one of each in
   `tools/track-import/testdata/zandvoort_example.edits.toml`). One edit
   per fix, ids short and unique (`e3`, `k2`, `r1`, `b4`), `note` saying
   why and naming the note (`note = "n3: the edge follows the white
   line"`). Points in driving order; kerb and run-off stretches `from`
   then `to` in driving order. Keep two decimals. Then `te edits
   zandvoort`: one line an edit with the stretch of the lap it covers (s),
   or why the file does not parse.
5. **Preview.** `te preview zandvoort` builds the track with the edits into
   `out/track-editor/zandvoort/preview/` (data/ is left alone) and prints
   the summary:
   - each edit `applied`, `skipped` (disabled) or `failed`, with a message
     (an edge: the stations it set; none set is a failure; a centreline
     end over 30 m from the outline fails);
   - the checks (`[warn]`, `[fail]`: read them; a new warn or fail is your
     edit's doing until shown otherwise);
   - length and width before -> after.
   Read the before/after picture of every edit in
   `out/track-editor/zandvoort/preview/edits/<edit id>.png` (the current
   build's edges dashed green under the preview's). Does the line now sit
   on what the note asked for? If not, back to step 2.
6. **Drive it (when the edit changes the asphalt).** `te lap zandvoort
   --build preview --laps 3` runs headless robot laps on the preview: lap
   times, track-limit offs (s) and the marshal's rescues. Compare with
   `te lap zandvoort --laps 3` on the current build. An off near your
   edit, or a lap several tenths away, is worth a look.
7. **Answer.** `te note zandvoort reply n3 "Moved the outside edge onto the
   white line from s 3680 to 3712 (e3, 33 stations); width there 12.1 ->
   13.4 m; robot laps unchanged (1:38.2)." --edits e3`. An agent's reply
   makes an open note `answered`; Jacob resolves it (or answers back,
   which opens it again). Do not resolve his notes yourself unless he asks.
   If he has the editor open, his browser shows the edits, the preview
   and the reply as they land.

## Rules

- **Never apply to `data/` without Jacob's OK in chat.** Applying (the
  browser's Apply, or a build with `"target": "apply", "confirm": true`)
  rebuilds the track file, heightmap and scenery in `data/`: the FF1600
  envelope's frozen track inputs. `cargo xtask envelope` then needs
  review, and saving its reference again needs Jacob's approval. Preview
  only, then tell him the edits are ready to apply.
- **The edits and notes files are committed with the issue** (they are
  the source of the fix, read on every build); `out/` is not. Commit only
  when asked, as always.
- Edits on a track without raw data (`has_raw: false` in `/api/tracks`)
  cannot be previewed: the build needs the photo and LiDAR. Say so rather
  than editing blind.
- `te serve` is the browser editor (http://127.0.0.1:8417, local only);
  you need not run it. If you do, `--port` another port when 8417 is taken.
