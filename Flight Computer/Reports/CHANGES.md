# Additions, Features and Changes

Your existing files were **not** edited, moved or deleted. Everything here is new, inside the `Flight Computer` folder.

## Files added

| File | What it is |
|---|---|
| `1_BENCH_Flight_Computer/` `.ino` and `.py` | Version for desk testing |
| `2_RC_Flight_Computer/` `.ino` and `.py` | Version for RC planes and drones |
| `3_ROCKET_Flight_Computer/` `.ino` and `.py` | Version for rockets, balloons and CanSats |
| `adi_viewer.py` | Live artificial horizon on your computer |
| `simulated_hardware.py` | Pretend sensors for the Python copies. This was not in the original plan; it avoids repeating the same code in three files |
| `Reports/REPORT.md` | What is built and how it works |
| `Reports/CHANGES.md` | This file |

## Features

**All versions**
- Reads the MPU9250 and BMP180 directly, with no extra libraries to install
- Calibrates itself at start-up
- Roll, pitch, heading, altitude and climb rate, 100 times per second
- Saves to a new SD card file each run, and keeps going if the card is missing
- Sends live data over USB
- Reports sensor problems in the last column
- Compass calibration by sending `m`

**Only in 2 RC**
- Stronger vibration filter and wider sensor ranges
- `CRUISE_SPEED` setting to correct banked turns

**Only in 3 ROCKET**
- Quaternion attitude, which works pointing straight up
- Ignores gravity during thrust and freefall
- Rejects impossible pressure readings
- Widest sensor ranges (16 g, 2000 deg/s)

**Live horizon**
- Sky and ground, pitch lines, bank scale, numbers and warnings
- Demo mode for all three versions, and USB mode for the real Uno
- Ignores damaged data lines

## What changed from your Kalman filter

These are changes in the new copies. `Kfilter_fixed.ino` itself is untouched.

| In `Kfilter_fixed.ino` | In the flight computers | Why |
|---|---|---|
| `dt` is always 1 second | `dt` is measured every loop | The loop runs about every 0.01 s |
| `acceleration` is always 2.0 | Live vertical acceleration | Real movement is not constant |
| Measures position **and** velocity | Measures height only | The BMP180 cannot measure speed |
| `accelerationError` is 0 | 0.5, 1.0 or 3.0 | Your own comment says to raise it for real sensors |
| Four example measurements | Continuous BMP180 readings | Real data |

The `State` and `Covariance` structures, `predictState`, `predictCovariance` and the Joseph update are still your design.

Your complementary filter idea (mostly gyro, a little accelerometer) became the attitude filter, which now works out the mix by itself.

## Fixes made after independent testing

A separate tester that did not write the code checked it. These problems were found and fixed:

| # | Version | Problem | Fix |
|---|---|---|---|
| 1 | ROCKET | Vibration could switch off the gravity correction completely | The 1 g check now uses a smoothed value |
| 2 | All | After a brief power glitch the motion sensor used the wrong scale | The sensor is set up again before it is trusted |
| 3 | All | One lost message to the BMP180 could shift altitude by up to 90 m with no warning | Lost messages are detected, flagged and repeated |
| 4 | All | A sensor failing during calibration caused bad numbers or an endless wait | It stops with a clear error message |
| 5 | All | Removing the SD card sometimes gave no warning | Every write is now checked |
| 6 | All | The compass might not restart correctly after a reset | It is switched off before changing mode |
| 7 | RC | Too slow to correct gyro drift | Attitude filter setting changed |
| 8 | ROCKET | Vibration filter too weak for 100 readings per second | Changed from 92 Hz to 41 Hz |
| 9 | Viewer | The end of a demo looked like a fault | It now says "DEMO FINISHED" |

A second round checked those fixes and found two problems they had caused, also fixed:

| # | Version | Problem | Fix |
|---|---|---|---|
| 10 | ROCKET | An all-zero reading could freeze the attitude | Such readings are not used for the gravity correction |
| 11 | All | A dead compass could stop the motion sensor from restarting | The compass no longer affects that check |

**Known and left as they are** (explained in `REPORT.md`):
- Versions 1 and 2 are not accurate beyond about 80° nose up or down.
- RC is inaccurate in long turns until `CRUISE_SPEED` is set.

---

# Round 2: glass-cockpit display and barometer pitch

No new files were added. Changes were made only to existing files.

## Changes

| File | Change |
|---|---|
| `adi_viewer.py` | Display redrawn as a glass-cockpit primary flight display (PFD) |
| `2_RC_Flight_Computer.ino` and `.py` | Optional barometer help for pitch, plus three new lines of settings |
| `2_RC_Flight_Computer.py` | Simulated flight: the nose now sits 3° above the climb path, like a real plane, and the climb path is worked out correctly |
| `Reports/REPORT.md` | Display section, sensor table, barometer test results, updated RC accuracy |
| `Reports/CHANGES.md` | This section |

BENCH and ROCKET are unchanged.

## New features

**Glass-cockpit display** (`python adi_viewer.py bench`, `rc`, `rocket` or a COM port)
- Large artificial horizon with a 2.5° / 5° / 10° pitch ladder
- Bank scale with a sky pointer, and a fixed aircraft symbol
- Altitude tape with an exact-value box (metres)
- Vertical speed scale with a needle and number (m/s)
- Heading tape with N/E/S/W and an exact-value box
- Left panel: "NO AIRSPEED SENSOR" (there is no airspeed sensor), roll, pitch and warnings
- Larger window: 860 × 590; big numbers switch to whole numbers so they fit their boxes

**RC barometer help for pitch**
- New settings: `CLIMB_ANGLE_ERROR` (0 = off, the default) and `NOSE_ABOVE_CLIMB_PATH`
- When on, the climb rate from your altitude Kalman filter, divided by `CRUISE_SPEED`, gives the climb angle. That pulls pitch gently towards the climb angle plus the nose offset.
- It reuses the existing `updateAngle()` filter step, so no new filter code was needed

## Why the barometer help is off by default
- **With the nose angle set correctly, it helps.** Typical pitch error drops from 0.60–0.72° to 0.44–0.47°. With a slightly offset accelerometer it drops from 1.36–1.45° to 0.82–0.92°.
- **With the nose angle 3° or more wrong, it hurts** (1.6–3.2°).
- The code's 3° is a guess, so it stays off until you measure the angle for your plane. How to do that is in `REPORT.md`.

## Fixes after independent review

| # | Problem | Fix |
|---|---|---|
| 1 | With the barometer help on, a plane on the ground showed about 0.8° nose up | It now works only above 2 m |
| 2 | My first barometer test added the nose offset twice, so its results were wrong | Test fixed and re-run; the numbers above and in `REPORT.md` are the corrected ones |
| 3 | My first check that the `.ino` matched the `.py` with the help on actually tested the switched-off build | Re-run with the switched-on build: they match within 0.01 |
| 4 | The simulated climb path was worked out slightly wrong, which made the barometer help look better | Corrected |
| 5 | Very large altitude or vertical speed values overflowed their boxes; a warning overlapped the horizon; the heading box overlapped the horizon; "-0.0" appeared | Wider layout, smaller warning text, and whole numbers above 1000 |

## Tests
- All three versions still compile for the Uno. Memory use is unchanged, because when switched off the compiler removes the new code.
- The `.ino` and `.py` copies matched within 0.01, both with the barometer help off and with it switched on.
- All 12 fault tests (power glitch, dead compass, lost BMP180 commands) still pass on all three versions.
- The display was checked in all three demos and with extreme values. It shows no problems in VS Code.
