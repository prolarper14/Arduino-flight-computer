# Hardware Guide

How to wire the flight computer, upload the code and use it. The wiring is the same for all three versions.

> **Status:** the code has been tested in simulation, but not yet on real hardware. Do the checks in step 5 before you fly it.

## 1. Parts

- Arduino Uno and USB cable
- MPU9250 board (gyro, accelerometer and compass)
- BMP180 board (air pressure, used for altitude)
- SD card module **with a level shifter**, and a microSD or SD card to fit it, formatted as FAT16 or FAT32
- Jumper wires and a breadboard
- I2C level shifter, if your sensor boards don't have one built in

## 2. Wiring

**Unplug the Uno before connecting or moving any wires.**

### MPU9250

| MPU9250 pin | Arduino Uno pin |
|---|---|
| VCC | 3.3V or 5V, see "Choosing the voltage" |
| GND | GND |
| SDA | A4 |
| SCL | A5 |
| AD0 | GND (most boards also work with it unconnected) |
| Other pins | Leave unconnected |

### BMP180

| BMP180 pin | Arduino Uno pin |
|---|---|
| VCC (or VIN) | 3.3V or 5V, see "Choosing the voltage" |
| GND | GND |
| SDA | A4 |
| SCL | A5 |

Both sensors share A4 and A5. This is correct: each one has its own address (MPU9250 `0x68`, BMP180 `0x77`).

### SD card module

| SD module pin | Arduino Uno pin |
|---|---|
| VCC | 3.3V or 5V, see "Choosing the voltage" |
| GND | GND |
| CS | 10 |
| MOSI | 11 |
| MISO | 12 |
| SCK | 13 |

### Overview

```text
Arduino Uno
  A4  ------ SDA ----+---- MPU9250
                     +---- BMP180
  A5  ------ SCL ----+---- MPU9250
                     +---- BMP180
  10  ------ CS   -------- SD module
  11  ------ MOSI -------- SD module
  12  ------ MISO -------- SD module
  13  ------ SCK  -------- SD module
  GND ------ GND of every board, and AD0 of the MPU9250
```

### Choosing the voltage

The sensor chips and the SD card run on 3.3 V, but the Uno's signal pins use 5 V. The wrong voltage can damage a part.

- Check the seller's page or datasheet for **your exact boards**. Boards with a voltage regulator often accept 5V on VCC. Boards without one need 3.3V. If you can't tell, don't connect 5V.
- A regulator only protects the power pin. SDA and SCL are still pulled towards 5 V by the Uno, so use an I2C level shifter if your sensor boards don't have one.
- Don't wire a bare SD socket straight to the Uno. Use a module with a level shifter.

### Mounting the MPU9250

Look for the small X arrow printed on the board.

| Version | X arrow points | Z arrow points |
|---|---|---|
| BENCH and RC | Forward | Up |
| ROCKET | At the nose | Any sideways direction |

Fix the board firmly so it can't wobble. Keep it away from motors, magnets and battery wires, because they disturb the compass.

## 3. Upload the code

1. Choose a version:

| Version | Use it for | File to open |
|---|---|---|
| BENCH (start here) | Testing on a desk | `1_BENCH_Flight_Computer.ino` |
| RC | RC planes and drones, no loops | `2_RC_Flight_Computer.ino` |
| ROCKET | Rockets, balloons, CanSats | `3_ROCKET_Flight_Computer.ino` |

2. Open the file in the Arduino IDE. No extra sensor libraries are needed.
3. Under **Tools**, choose the board **Arduino Uno** and your port, such as `COM3`.
4. Click **Upload**.

**RC planes only:** set `CRUISE_SPEED` near the top of the file to the plane's normal speed in m/s. Leave it at 0 for a drone.

## 4. First start

1. Put the SD card in **before** turning the power on. The code only looks for it at start-up.
2. Open the Serial Monitor and set it to **115200 baud**.
3. Keep the board completely still for about 3 seconds while it says `Calibrating: keep still`. If it moves, calibration starts again.
4. Lines starting with `ADI,` mean it is running. The height at start-up counts as 0 m.

Each `ADI` line contains: time (ms), roll, pitch, heading (degrees), altitude (m), climb rate (m/s), warning number.

### Calibrate the compass (once per build)

1. With the `ADI` lines showing, type `m` in the Serial Monitor and send it.
2. Turn the board slowly in every direction for 30 seconds.
3. Copy the three numbers from the last line into `COMPASS_OFFSET` near the top of the `.ino` file. For example, `12.50, -8.10, 3.40` becomes:

```cpp
const Vector COMPASS_OFFSET = {12.50f, -8.10f, 3.40f};
```

4. Upload the code again. Do this for each version you use, because each file has its own setting.

## 5. Check that it works

Do these checks with the **BENCH** version:

- [ ] There is no `ERROR` line at start-up
- [ ] Lying flat: roll and pitch are within a few degrees of 0
- [ ] Right side down: roll is positive
- [ ] Nose up: pitch is positive
- [ ] Turning right: heading increases (it goes back to 0 after 359)
- [ ] Lifting it 1 m: altitude rises by about 1 m
- [ ] The SD card has a new `.CSV` file

If a direction is backwards, check how the MPU9250 is mounted first.

## 6. Live display on your computer

You need Python 3. Install the USB library once:

```powershell
python -m pip install pyserial
```

Close the Serial Monitor, because only one program can use the port. Then open a terminal in the `Flight Computer` folder and use your own port number:

```powershell
python adi_viewer.py COM3
```

Opening the display normally restarts the Uno, so keep the board still until the picture appears.

To try the display without any hardware, run `python adi_viewer.py bench` (or `rc`, or `rocket`).

## 7. Record without a computer

1. With the power off, insert the SD card.
2. Power the Uno from a battery: 7 to 12 V into the barrel jack or VIN, or a 5 V USB power bank. **Never put more than 5 V into the 5V pin.**
3. Keep it still for at least 5 seconds after turning it on. There is no "ready" light, so test the battery setup on a desk first.
4. When finished, turn the power off and then take the card out. At most, about the last second of data is lost.

Every start makes a new file, such as `BENCH00.CSV`, then `BENCH01.CSV`. RC files start with `RC` and rocket files with `ROCKET`. Open them in Excel or pandas. After 100 files (00 to 99), clear the card or nothing more is saved.

## 8. Fixing problems

| What you see | What to do |
|---|---|
| `ERROR,MPU9250 not found` | Check its power, GND, SDA to A4, SCL to A5 and AD0 to GND |
| `ERROR,BMP180 not found` | Check its power, GND, SDA to A4 and SCL to A5 |
| `ERROR,... stopped answering` | Look for a loose wire, then press reset |
| `Calibrating` keeps repeating | The board is moving or shaking. Put it on a solid table |
| Unreadable characters | Set the Serial Monitor to 115200 baud |
| `Could not open COM3` | Close the Serial Monitor and check the port number |
| Heading is wrong | Calibrate the compass and move the board away from metal and magnets |

After fixing a wire, press reset with the board still.

### Warning numbers

The last number on each `ADI` line is 0 when all is well. Otherwise it is these numbers added together, so 12 means 4 + 8.

| Number | On the display | Meaning |
|---|---|---|
| 1 | MOTION SENSOR | The MPU9250 stopped answering. Press reset with the board still |
| 2 | PRESSURE SENSOR | The BMP180 did not answer, or (ROCKET) gave an impossible value |
| 4 | NO COMPASS | Heading will slowly drift. Common on copies of the MPU9250 |
| 8 | NO SD CARD | Nothing is being saved. Check the card and its wiring, then press reset |

## Safety

This is a learning project. Do not use it to navigate a crewed aircraft or to fire parachute charges.

For how the code works and its limits, see `Reports/REPORT.md`.
