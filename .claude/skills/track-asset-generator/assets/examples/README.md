# Examples

Results of the two reference builds (standard quality), kept small: the
contact sheet, the validation report and the quality/provenance report.
The full packages (GLBs about 80 MB, physics surface 25-30 MB) are
regenerated deterministically into `out/track-gen/<id>/`.

## fictional_gp: Circuito Valle Verde (original)

```bash
python .claude/skills/track-asset-generator/scripts/track_gen.py generate .claude/skills/track-asset-generator/assets/examples/fictional_gp/track.json
python .claude/skills/track-asset-generator/scripts/track_gen.py sim-check out/track-gen/valle_verde --laps 3
```

4101 m clockwise, 12 corners (a hairpin, a chicane, esses), 20 m of
elevation, 51 of 51 checks passed, kinematic lap 93.5 s. In apex-sim the
robot drives 3 of 3 valid laps (1:43.5, 1:40.3, 1:39.7). Every element is
procedural.

## spa_reconstruction: Circuit de Spa-Francorchamps (real)

```bash
python .claude/skills/track-asset-generator/scripts/track_gen.py discover "Circuit de Spa-Francorchamps"
python .claude/skills/track-asset-generator/scripts/track_gen.py reconstruct "Circuit de Spa-Francorchamps" --sim-check
```

Built from public data through track-import (SPW LiDAR MNT 1 m, CC BY
4.0; OpenStreetMap, ODbL), from the raw files already on disk. 7018 m.
Against its sources: centreline 0.83 m mean / 1.89 m p95 from the
OpenStreetMap ways, heights 0.012 m RMS from the raw DTM, length +0.21 %
on the published 7003 m (Wikidata). 48 checks passed, 2 warnings (the
grid sits on a gentle curve; the Raidillon crest's lift-off margin). In
apex-sim the robot drives 2 of 2 valid laps. Layout and widths are GIS,
heights survey (airborne LiDAR, not a road scan), kerbs and trees
procedural.
