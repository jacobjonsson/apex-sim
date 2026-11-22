# The wheel's dash is fed by posing as Assetto Corsa: its shared-memory pages and a stand-in acs.exe

- Status: accepted
- Code: `tools/drive/src/dash.rs` (`Publisher`, `encode_physics`, `encode_graphics`, `encode_static`, `Page`, `spawn_beacon`, `beacon`, `PAGE_BYTES`, `CREATE_NO_WINDOW`)
- Issues: APE-103, APE-238

## Context

Wheel software only drives its dash and rev lights for games it knows. SimPro Manager (Simagic) and SimHub both know Assetto Corsa: they look for a process named `acs.exe`, then read AC's shared memory, three named pages (`Local\acpmf_physics`, `Local\acpmf_graphics`, `Local\acpmf_static`) laid out as AC's `SPageFilePhysics`, `SPageFileGraphic` and `SPageFileStatic` (shared memory v1.7, `#pragma pack(4)`).

## Decision

- While `drive` runs, `Publisher` creates the three pages and fills them, and keeps a stand-in `acs.exe` running: `out/dash/acs.exe`, a hard link (or a copy) of the drive binary started as `drive dash-beacon`, which does nothing and exits when its stdin closes, i.e. when `drive` exits or dies.
- A fresh link is made each run, so it follows rebuilds. If the old one is still running (Windows refuses to remove it), it is still a drive binary: it is used as it is.
- The beacon is started with `CREATE_NO_WINDOW` (0x0800_0000): no console, so Ctrl+C in drive's console does not reach it.
- Each page is 4096 bytes, larger than any version of the structs (ACC's are the largest, under 2 KB): readers map their own struct size, which must fit.
- On drop the graphics page is written once more with status 0 (AC_STATUS off), so dashes go back to idle even if a reader keeps the pages open. Live, status is 2.
- Fields are written in pack(4) order (4-byte fields aligned to 4); only those below are filled, the rest stay zero. AC conventions: gear 0 = R, 1 = N, 2 = 1st; temperatures in degC, pressures in psi, times in ms, wide strings UTF-16 with a terminating null. Wheel order FL, FR, RL, RR (ours too).
- Past AC's fields the physics page goes on with ACC's (its shared memory 1.8 extension, same page and packing). The brakes fill two of them (APE-238): `brakePressure` (each corner's share of full line pressure, which falls when the pedal is on the floor) and `padLife` (friction material left [mm], as ACC gives it). There is no field for a caliper's temperature or the fluid boiling: the HUD shows those.

The fields in the order `encode_*` writes them (skipped fields zero; counts are 4-byte slots):

```text
SPageFilePhysics
  packetId, gas (throttle), brake, fuel [l], gear (+1), rpms, steerAngle (0),
  speedKmh,
  skip 6: velocity[3], accG[3]
  skip 4: wheelSlip[4]
  wheelLoad[4], wheelsPressure[4] [psi],
  skip 12: wheelAngularSpeed[4], tyreWear[4], tyreDirtyLevel[4]
  tyreCoreTemperature[4],
  skip 4: camberRAD[4]
  suspensionTravel[4],
  skip 37: drs, tc, heading, pitch, roll, cgHeight, carDamage[5],
           numberOfTyresOut, pitLimiterOn, abs, kersCharge, kersInput,
           autoShifterOn, rideHeight[2], turboBoost, ballast, airDensity,
           airTemp, roadTemp, localAngularVel[3], finalFF, performanceMeter,
           engineBrake, ersRecoveryLevel, ersPowerLevel, ersHeatCharging,
           ersIsCharging, kersCurrentKJ, drsAvailable, drsEnabled
  brakeTemp[4],
  skip 1: clutch
  tyreTempI[4], tyreTempM[4], tyreTempO[4]  (all three the tread surface)
  skip 75: isAIControlled, tyreContactPoint/Normal/Heading[4][3], brakeBias,
           localVelocity[3]; then ACC's: P2PActivations, P2PStatus,
           currentMaxRpm, mz[4], fx[4], fy[4], slipRatio[4], slipAngle[4],
           tcinAction, absInAction, suspensionDamage[4], tyreTemp[4], waterTemp
  brakePressure[4],
  skip 2: frontBrakeCompound, rearBrakeCompound
  padLife[4]

SPageFileGraphic
  packetId, status, session (0: practice),
  currentTime, lastTime, bestTime, split (last sector)  (wchar_t[15] each),
  completedLaps, position (1), iCurrentTime, iLastTime, iBestTime,
  sessionTimeLeft (0), distanceTraveled, isInPit (0), currentSectorIndex,
  lastSectorTime, numberOfLaps (0: open session)

SPageFileStatic
  smVersion "1.7", acVersion "apex-sim"  (wchar_t[15]),
  numberOfSessions (1), numCars (1),
  carModel, track, playerName, playerSurname, playerNick  (wchar_t[33]),
  sectorCount, maxTorque (0), maxPower (0), maxRpm, maxFuel,
  skip 25: suspensionMaxTravel[4], tyreRadius[4], maxTurboBoost,
           deprecated_1, deprecated_2, penaltiesEnabled, aidFuelRate,
           aidTireRate, aidMechanicalDamage, aidAllowTyreBlankets,
           aidStability, aidAutoClutch, aidAutoBlip, hasDRS, hasERS,
           hasKERS, kersMaxJ, engineBrakeSettingsCount,
           ersPowerControllerCount
  trackSPlineLength
```

Byte offsets the tests pin, as readers such as SimHub use them:

```text
physics: gas 4, brake 8, fuel 12, gear 16, rpms 20, speedKmh 28,
  wheelLoad[0] 72, wheelsPressure[0] 88, tyreCoreTemperature[0] 152,
  suspensionTravel[3] 196, brakeTemp[0] 348, brakeTemp[3] 360, clutch 364,
  tyreTempI[0] 368, tyreTempM[3] 396, tyreTempO[0] 400, isAIControlled 416,
  brakePressure[0] 716, brakePressure[3] 728, frontBrakeCompound 732,
  padLife[0] 740, padLife[3] 752, discLife[0] 756 (not written)
graphics: currentTime 12, lastTime 42, bestTime 72, completedLaps 132,
  position 136, iCurrentTime 140, iLastTime 144, iBestTime 148,
  distanceTraveled 156, currentSectorIndex 164, lastSectorTime 168,
  numberOfLaps 172
static: numberOfSessions 60, carModel 68, track 134, sectorCount 400,
  maxRpm 412, maxFuel 416, trackSPlineLength 520
```

## Consequences

If Assetto Corsa itself is running, it holds the same pages (the publisher says so). A new dash field must be written at its AC offset, with every field before it written or skipped; the offset tests catch a slip.
