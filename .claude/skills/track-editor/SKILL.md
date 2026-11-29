---
name: track-editor
description: Fix an imported track by hand with the track editor's command line, and answer Jacob's notes on it. Use when Jacob asks to work the open notes on a track ("look at my notes on Zandvoort"), to fix a track's asphalt edges, centreline, kerbs, run-off, barriers, stands, start line, height or banking, or to iterate on a track in the editor (preview, before/after pictures, robot laps).
---

# Working a track in the track editor

The editor (`tools/track-editor`, docs/TRACK_EDITOR.md) shows a built track
over its aerial photo and LiDAR. Jacob pins notes on the map in his
browser; you answer them from the command line. Hand fixes go into the
**edits file**, `data/tracks/edits/<id>.edits.toml`, which every build
(`track-editor build`, the editor's Preview and Apply) applies. You never edit the
track file itself. The editor is the only way to build or import a track:
`track-editor build TRACK` (a preview), `fetch TRACK --dry-run`, `new ...` for
a new circuit (docs/TRACK_EDITOR.md).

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
2. **Look around.** For a whole track or a long stretch, `te sheet
   zandvoort [--from 1000 --to 1600] [--every 50]`: north-up crops at the
   round lap distances, 3 x 3 on `sheet_<k>.png`, with `index.txt` (s,
   corner, width, tightest bend, kerb metres, each crop's pixel -> E, N
   line). Then `te render zandvoort --at 330 --size 60 --px 1000
   out/track-editor/look/tarzan.png` centres on lap distance 330 m
   (`--offset D` or `--s 330:D`: D metres to the left; `--grid E,N`
   centres on a grid point). Pick the layers for the question:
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
   how far the smoothing moved it. `te report zandvoort` runs every
   located check at once (findings, geometry, start, grid and pit
   placement, boundaries, the terrain edge, barriers on the asphalt, the
   robot's racing line): `out/track-editor/<id>/report/` has `map.png`,
   a picture per problem in `at/`, `coverage.txt` and `result.json`,
   where each problem has the command that reruns just it
   (`--check ID --from S --to S`).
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
   corner. The mappings are for the PNG at its native size: if your
   viewer scaled it, scale back first. Lap distance to grid and back:
   `te at zandvoort 330 [--offset -6]` prints E, N, the edges' E, N, the
   width, kerbs and run-off there; `te where zandvoort E,N` prints s,
   offset (left +), how far inside or beyond each edge, the corner and any
   other leg of the lap within 40 m (a hairpin's). Check every point you
   write with `where`.
   **Trace rather than click** an edge that follows something measurable:
   `te trace zandvoort --side left --from 2420 --to 2525 --line
   [--line-side inner|middle|outer]` (the painted line or a narrow kerb;
   default its outer side), `--face` (a barrier's face: the LiDAR step,
   moved onto the wall in the photo) or `--edge` (the asphalt-ness
   band's end) prints a point every 2 m with a confidence, smoothed, gaps
   where nothing was found. Read the gaps and low confidences, then
   `--write e7 --note "..."` puts it in the edits file as `[[edge]]` e7
   (others kept); `--against e2` measures it against an existing edge.
   `te section zandvoort 2455 [--png OUT]` prints one cross-section every
   0.5 m (LiDAR, luma, asphalt-ness, built surface) to see why.
   **Kerbs:** `te kerbs zandvoort [--build preview] --from 300 --to 450`
   lists the kerbs there (side, s, width, kind, source: photo, curvature
   or hand edit id) and crops the importer's straightened `kerbs.png` and
   `runoff.png` to that stretch (s labelled every 50 m): Read it to see
   where the paint starts and ends.
4. **Edit the file.** `data/tracks/edits/<id>.edits.toml`; the schema with
   an example of every kind is the header of
   `tools/track-import/src/edits.rs` (one of each in
   `tools/track-import/testdata/zandvoort_example.edits.toml`). One edit
   per fix, ids short and unique (`e3`, `k2`, `r1`, `b4`), `note` saying
   why and naming the note (`note = "n3: the edge follows the white
   line"`). Points in driving order; kerb and run-off stretches `from`
   then `to` in driving order, each just beyond the edge on the edit's
   side (in a hairpin that is what picks the right leg). A kerb `set` trims
   what it overlaps and leaves the rest; `replace = "whole"` removes those
   kerbs entirely (no leftover piece, no extra delete edit). Name corners
   OpenStreetMap does not (the editor then shows T1, T2, ...) with
   `[[corner]] name, from, to` (no id). **Height and bank**
   (`[[elevation]]`, APE-424: a crest, dip or banked corner the terrain
   misses, most of all on Copernicus GLO-30): `what` height or bank,
   `mode` set (the value there: a height in the terrain's own datum, as
   `te at` and `te profile` print it, a bank in degrees left edge up +) or
   shift (added to the measured), `blend` (the fade beyond the end points,
   tens of metres for metres of change), `source` (where the number came
   from: always say), points `[E, N, value]` on the centreline (take E, N
   from `te at TRACK S`) in driving order, at most half the lap per edit.
   `te profile TRACK --from S --to S [--against OTHER]` shows height, bank
   and grade to pick the points from. Keep two decimals. Then `te edits
   zandvoort`: one line an edit with the stretch of the lap it covers (s),
   or why the file does not parse.
5. **Preview.** `te preview zandvoort` builds the track with the edits into
   `out/track-editor/zandvoort/preview/` (data/ is left alone), prints the
   build's lines that matter (warnings, capped widths, edge coverage,
   edits; `--log` for all) and the summary:
   - each edit `applied`, `skipped` (disabled) or `failed`, with a message
     (an edge: the stations it set; none set is a failure; a centreline
     end over 30 m from the outline fails);
   - the checks (`[warn]`, `[fail]`: read them; a new warn or fail is your
     edit's doing until shown otherwise);
   - length and width before -> after;
   - each edge edit before -> after on the current build's station
     centres: the edge's distance from your line (mean, largest) and how
     far it moved;
   - each elevation edit before -> after: height and bank at its points
     and what each asked for, the largest change over its stretch. `te
     profile zandvoort --from S --to S` then compares the current and the
     preview build along it (dz, dbank, grade).
   Read `out/track-editor/zandvoort/preview/edits/all.png` (every edit's
   before/after on one sheet), then the ones to check closer in
   `edits/<edit id>.png` (the preview's edges solid, the current build's
   dashed). Does the line now sit
   on what the note asked for? If not, back to step 2.
6. **Drive it (when the edit changes the asphalt).** `te lap zandvoort
   --build preview --laps 3` runs headless robot laps on the preview: lap
   times, track-limit offs (s) and the marshal's rescues (it uses the
   newest built `drive`, or builds one once). Compare with
   `te lap zandvoort --laps 3` on the current build. An off near your
   edit, or a lap several tenths away, is worth a look. If the track has
   a recorded lap (in `out/track-editor/<id>/reference/` or
   `data/tracks/reference/<id>/`; the editor's Laps tab lists them), `te trace-check zandvoort LAP.gpx --build preview`
   says whether a real car's line still stays on the asphalt there and
   how the height compares, beside the robot's sectors.
7. **Answer.** `te note zandvoort reply n3 "Moved the outside edge onto the
   white line from s 3680 to 3712 (e3, 33 stations); width there 12.1 ->
   13.4 m; robot laps unchanged (1:38.2)." --edits e3`. An agent's reply
   makes an open note `answered`; Jacob resolves it (or answers back,
   which opens it again). Do not resolve his notes yourself unless he asks.
   If he has the editor open, his browser shows the edits, the preview
   and the reply as they land. `--pictures out/...png,...` attaches
   pictures he can open from the thread. When `track-editor watch`
   started you (the prompt says so), work only that note, reply once, and
   leave the trail to the watcher: it posts the edits, findings, laps and
   the preview's pictures after you.

## Rules

- **Never apply to `data/` without Jacob's OK in chat.** Applying (the
  browser's Apply, `te build TRACK --apply`, or a build with `"target":
  "apply", "confirm": true`)
  rebuilds the track file, heightmap and scenery in `data/`: the FF1600
  envelope's frozen track inputs. `cargo xtask envelope` then needs
  review, and saving its reference again needs Jacob's approval. Preview
  only, then tell him the edits are ready to apply.
- **The edits and notes files are committed with the issue** (they are
  the source of the fix, read on every build); `out/` is not. Commit only
  when asked, as always.
- **No elevation edits in Zandvoort's edits file** (or any change to its
  heights) without Jacob's OK: its track is the FF1600 envelope's frozen
  input.
- Edits on a track without raw data (`has_raw: false` in `/api/tracks`)
  cannot be previewed: the build needs the photo and LiDAR. Say so rather
  than editing blind.
- `te serve` is the browser editor (http://127.0.0.1:8417, local only);
  you need not run it. If you do, `--port` another port when 8417 is taken.
