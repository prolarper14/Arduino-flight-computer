# Flight Computer Report

**Status:** the code is finished and tested on a PC. It has not run on real hardware yet.

## 1. What is being built

An Arduino Uno that works out which way it is tilted and how high it is, 100 times per second. It:

- measures **roll, pitch, heading, altitude and climb rate**
- saves them to an SD card 20 times per second
- sends them over USB to your computer, where `adi_viewer.py` draws a live glass-cockpit display like an airliner's (see section 3)

There are three versions. The name is in the folder, the first lines of the code, the SD file name and the viewer's title bar.

| Version | Use it for | Attitude method | SD file |
|---|---|---|---|
| **1 BENCH** | Desk testing, tilting by hand | Kalman filter | `BENCH00.CSV` |
| **2 RC** | RC planes and drones | Kalman filter, tuned for vibration | `RC00.CSV` |
| **3 ROCKET** | Rockets, balloons, CanSats | Quaternion | `ROCKET00.CSV` |

**Start with version 1.** Versions 1 and 2 are only accurate up to about 80° nose up or down. For loops, or for pointing straight up, use version 3.

## 2. Files

| File | Purpose |
|---|---|
| `N_..._Flight_Computer.ino` | The Arduino code. Each one is complete by itself |
| `N_..._Flight_Computer.py` | Readable Python copy with the same functions, names and order |
| `adi_viewer.py` | The live glass-cockpit display |
| `simulated_hardware.py` | Pretend sensors, so the Python copies run without parts |
| `Reports/CHANGES.md` | List of additions, features and changes |

## 3. Try it now, without hardware

In a terminal opened in the `Flight Computer` folder:

```powershell
python adi_viewer.py bench
```

Replace `bench` with `rc` or `rocket` for the other two. The first few seconds are calibration, so the picture starts level.

### What the display shows
It is laid out like the primary flight display (PFD) in an airliner or a flight simulator's glass cockpit:

| Part | Where | What it shows |
|---|---|---|
| Artificial horizon | Centre | Blue sky and brown ground. The pitch ladder has lines every 2.5°, 5° and 10° |
| Bank scale | Top of the horizon | Marks at 10, 20, 30, 45 and 60°. The yellow pointer always points at the sky |
| Aircraft symbol | Centre, fixed | Black wings and dot outlined in yellow: your aircraft, with the world moving around it |
| Altitude tape | Right | Scrolls with height; the box shows the exact height in metres |
| Vertical speed | Far right | Green needle and number, in m/s. The needle stops at ±10 m/s; the number does not |
| Heading tape | Bottom | Scrolling compass: N, 3 (30°), 6 (60°), E … The box shows the exact heading |
| Left panel | Left | Roll and pitch numbers, and orange warnings |

A real PFD has an airspeed tape on the left. This one says **NO AIRSPEED SENSOR** there instead, because the parts can't measure airspeed.

Running a version's `.py` file directly prints the numbers and saves a CSV in a `simulated_sd_card` folder beside it. You can open that CSV with pandas.

## 4. Wiring

| Part | Pin | Arduino Uno |
|---|---|---|
| MPU9250 and BMP180 | SDA | A4 |
| | SCL | A5 |
| | GND | GND |
| | VCC | See the voltage warning |
| MPU9250 | AD0 | GND (or not connected, on most boards) |
| SD module | CS | 10 |
| | MOSI | 11 |
| | MISO | 12 |
| | SCK | 13 |
| | VCC, GND | See the voltage warning |

**Voltage warning.** The sensor chips and SD cards run on 3.3 V, but the Uno's signals are 5 V.
- Check what your exact boards accept. Many have a regulator and take 5 V on VCC; others are 3.3 V only.
- Use an SD module with a built-in **level shifter**. A bare SD socket wired to 5 V pins can damage the card.
- The Uno also pulls SDA and SCL towards 5 V. An I2C level shifter is the safe choice if your sensor boards don't have one.

**Mounting.** The X arrow on the MPU9250 points forward with Z up. On the rocket, X points at the nose. Fix it firmly, and keep it away from motors, magnets and battery wires, which disturb the compass.

## 5. How it works

### Start-up (about 3 seconds, keep it still)
1. Finds the sensors. If the MPU9250 or BMP180 is missing it stops with an error message.
2. Averages 500 gyro readings, because a still gyro never reads exactly zero. That error is subtracted from then on. If the board moves, it starts again.
3. Scales the accelerometer so that "still" reads exactly 1 g.
4. Averages 20 pressure readings. This height becomes **0 m**.

### Attitude: which way is it pointing?

| Sensor | Good at | Bad at |
|---|---|---|
| Gyro (rotation speed) | Fast, smooth movement | Slowly drifts |
| Accelerometer (feels gravity) | Never drifts | Fooled by acceleration and vibration |
| Compass | Never drifts | Slow, disturbed by metal and magnets |

The code turns the angle using the gyro, then gently corrects it with the other two.

**Which sensors feed the attitude**

| Sensor | BENCH | RC | ROCKET |
|---|---|---|---|
| Gyro | Yes | Yes | Yes |
| Accelerometer | Yes | Yes, with turn correction | Yes, only when steady |
| Compass | Heading | Heading | Heading |
| BMP180 (barometer) | No | Optional for pitch, off by default | No |

The BMP180 measures height, not tilt. It can only help pitch on a plane flying at a known speed: climb rate ÷ speed gives the climb angle, and a plane's nose points close to that. It can't help BENCH (no forward speed) or ROCKET (its sideways speed is unknown).

**Versions 1 and 2: Kalman filter.** Your complementary filter always mixed 98% gyro with 2% accelerometer. This filter works out the best mix every loop. It also estimates the gyro's remaining error. When the accelerometer feels more or less than 1 g, it trusts it less.

**Version 2: turns.** In a balanced turn a plane's accelerometer feels as if it is level. Set `CRUISE_SPEED` near the top of the file and the code can calculate and remove that effect.

> **For a plane, set `CRUISE_SPEED` to its normal speed in m/s.** Left at 0, long turns gave up to 13° of tilt error in simulation. At the right speed it was about 2°. Leave it at 0 for a drone.

**Version 2: barometer help for pitch (optional, off by default).** With `CRUISE_SPEED` set, setting `CLIMB_ANGLE_ERROR` to 10 also pulls pitch gently towards the climb angle from the BMP180. It only works above 2 m, because on the ground there is no climb path. It helps **only if `NOSE_ABOVE_CLIMB_PATH` is right for your plane**:

| Simulated test (`CRUISE_SPEED` = 15, nose really 3° above the path) | Barometer help off | On |
|---|---|---|
| Good accelerometer, nose setting correct | 0.60–0.72° | 0.44–0.47° |
| Accelerometer slightly offset (0.6 m/s²), nose setting correct | 1.36–1.45° | 0.82–0.92° |
| Nose setting 3° wrong | 0.60–0.72° | 1.6–1.9° |
| Nose setting 5° wrong | 0.60–0.72° | 3.0–3.2° |

Numbers are the root-mean-square (typical) pitch error over the whole flight, from two runs each.

That is why it is off by default: the 3° in the code is only a guess. To use it, measure the nose angle in steady level flight (the pitch the display shows while altitude stays constant). Put that in `NOSE_ABOVE_CLIMB_PATH`, then set `CLIMB_ANGLE_ERROR` to 10.

**Version 3: quaternion.** Roll and pitch angles break down when pointing straight up. A quaternion stores the attitude as four numbers and has no such weak spot. Gravity is used only after a steady period near 1 g, so during thrust and freefall it relies on the gyro and compass.

### Altitude: how high is it?
1. The BMP180 measures air pressure, which falls as you climb. The standard formula turns it into metres: `44330 × (1 − (pressure / ground pressure)^0.1903)`
2. Those readings are noisy, so **your Kalman filter from `Kfilter_fixed.ino`** cleans them up:
   - **Predict:** the accelerometer, with tilt and gravity removed, says how the height should have changed.
   - **Correct:** the BMP180 pulls the prediction back to the truth.

This also gives a smooth climb rate, which the BMP180 cannot measure directly. Altitude is height above the start point, not above sea level.

## 6. Using the real hardware

1. In the Arduino IDE open the version's `.ino`, choose **Arduino Uno** and your port, and upload. The SD library comes with the IDE.
2. Install the USB library for the viewer (once):

```powershell
python -m pip install pyserial
```

3. Close the Serial Monitor, then start the viewer with your own port number:

```powershell
python adi_viewer.py COM3
```

### Compass calibration (once per build)
1. Open the Serial Monitor at **115200 baud** and wait for the `ADI` lines.
2. Send `m`, then turn the board slowly in every direction for 30 seconds.
3. Copy the last three numbers into `COMPASS_OFFSET` at the top of the `.ino` and upload again.

Until you do this, heading can be wrong by 25° or more. Heading is magnetic north, not true north.

### First power-on checklist
- [ ] Start-up finishes with no `ERROR` line
- [ ] Lying flat: roll and pitch are within a few degrees of 0
- [ ] Right side down: roll is **positive**, and the right side of the horizon rises
- [ ] Nose up: pitch is **positive**, and there is more blue
- [ ] Turning right: heading **increases**
- [ ] Lifting it 1 m: altitude rises by about 1 m
- [ ] The SD card has a new CSV file

If a direction is backwards, check how the board is mounted before changing code.

### Warnings
The last column of the output adds these numbers together:

| Number | Viewer shows | Meaning |
|---|---|---|
| 1 | MOTION SENSOR | MPU9250 did not answer. Attitude is held |
| 2 | PRESSURE SENSOR | BMP180 did not answer, or (ROCKET) gave an impossible value |
| 4 | NO COMPASS | Heading uses the gyro only and will drift. Common on clone MPU9250 boards |
| 8 | NO SD CARD | Nothing is being saved |

If MOTION SENSOR appears during a run, press reset with the board still before trusting the attitude again.

## 7. Test results

All results come from **simulated** flights with sensor noise. Expect real sensors to do worse.

**Largest error in each simulated flight** (worst of two runs)

| Version | Tilt | Altitude | Climb rate |
|---|---|---|---|
| 1 BENCH | 0.3° | 0.2 m | 0.1 m/s |
| 2 RC, `CRUISE_SPEED` set to 15 | 2.3° | 0.5 m | 0.7 m/s |
| 2 RC, `CRUISE_SPEED` left at 0 | 13.1° | 1.0 m | 1.3 m/s |
| 3 ROCKET | 0.3° | 0.3 m | 0.6 m/s |

**Memory on the Uno**

| Version | Program space used | Memory (RAM) used by variables |
|---|---|---|
| 1 BENCH | 28,058 bytes (86%) | 1,272 of 2,048 bytes |
| 2 RC | 28,110 bytes (87%) | 1,268 of 2,048 bytes |
| 3 ROCKET | 30,744 bytes (95%) | 1,265 of 2,048 bytes |

ROCKET has little room left for new features.

**Other checks**
- All three compile for the Arduino Uno with no warnings from this code.
- The real `.ino` code was run on a PC with the same sensor data as its `.py` copy. Every printed value matched within 0.01.
- The BMP180 formula gives exactly 69964 Pa for the example in its datasheet.
- A separate tester ran the compiled programs on an emulated Uno. It averaged about 98 loops per second with the SD card and 100 without. The last two small fixes came after that, and were checked with the PC method above.
- Power glitches, lost messages and a dead compass were simulated. All were flagged, and the readings recovered.

- The glass-cockpit display was checked in all three demos, including tapes wrapping through north, negative altitude and all warnings. It shows no problems in VS Code.

**Not tested:** real sensors, wiring, a real SD card, or a real USB connection to the viewer.

## 8. Limits

- **BMP180:** weather changes move the altitude by metres over hours. The formula assumes standard air temperature, so a day 10 °C warmer or colder adds about 4% error. It works up to about 9 km.
- **Fast flight:** pressure readings are about 0.03 s old, so altitude can lag by a few metres at 100 m/s. Give the electronics bay small vent holes.
- **Accelerometer offset:** cheap sensors can be 3 to 5° off even when still.
- **SD card:** saving can pause the sensors for 20 ms, or longer with a slow card. The code measures the real time step, so this has little effect. A power cut can lose the last second.
- **Rocket thrust over 16 g** is beyond what the MPU9250 can measure.
- **Not for an orbiting satellite:** in orbit there is no air pressure to measure and gravity cannot be felt, so altitude and tilt would both fail.
- **This is a learning project.** Do not use it to navigate a crewed aircraft, or to fire parachute charges.
