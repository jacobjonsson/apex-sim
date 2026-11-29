# A recorded lap is timed by crossings of the unwrapped lap distance, and its height judged after its own datum

- Status: accepted
- Code: `tools/track-editor/src/recorded.rs` (`locate`, `laps`, `heights`, `NEAR`, `OFF_STRETCH`)
- Issues: APE-425

## Context

A recorded lap (GPX or CSV from a logger, phone or camera) is the one
check of a built track that does not come from its own sources. It has
1 to 25 fixes a second, a position error of a metre or more, may start
in the paddock, drop fixes, and carries heights in whatever datum the
device uses (ellipsoid or geoid, plus the antenna above the road).

## Decision

- Each fix is placed on the lap with `Track::locate`. A fix more than
  60 m (`NEAR`) from the centreline is off the lap (paddock, car park):
  it moves no distance and times no line.
- Distance is unwrapped along the recording: each near fix adds the
  shortest signed step in s from the last near one, so a lap is one
  more `length` and a car going backwards a short way undoes it. A line
  (start or sector) is crossed where the unwrapped distance passes
  `k * length + s_line`, timed by linear interpolation between the two
  fixes either side: at 10 Hz and 50 m/s that is within a few
  milliseconds of the robot's own timer on its own lap. A lap is two
  start-line crossings of consecutive k; a lost crossing loses that lap
  rather than inventing one.
- Off the asphalt is `|offset| - half width` at the fix's s; a stretch
  is reported where it is over 0.5 m (`OFF_STRETCH`), so the device's
  own error on a line through the kerbs does not flood the list.
- Height: the mean of recorded minus built surface is reported as the
  recording's datum and taken off before the rms and the worst point.
  A constant offset says nothing about the build; a slope or a bump
  does.
- Files that are not ours to keep go to `out/`; `data/tracks/reference/`
  is read too for laps we may commit.

## Consequences

A recording with gaps longer than half a lap between near fixes
unwraps wrongly; real loggers do not do that. A tilted or drifting
barometric height shows as a long-wave difference, not a datum; read
the profile before blaming the build. The robot comparison uses the
build's last `lap-<build>-summary.json`, so it is as fresh as the last
robot laps run in the editor.
