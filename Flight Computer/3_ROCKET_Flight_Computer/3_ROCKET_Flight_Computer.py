# =====================================================================
#  VERSION 3: ROCKET / PAYLOAD FLIGHT COMPUTER
#  Use for: rockets, balloons and CanSats (not an orbiting satellite)
# =====================================================================
#  Readable Python copy of 3_ROCKET_Flight_Computer.ino
#  Same functions, names and order. The real sensors, USB and SD card are
#  replaced by simulated_hardware.py, so you can run it without the parts:
#      python 3_ROCKET_Flight_Computer.py
#
#  Directions used below: x = forward, y = right, z = down.

import sys
from dataclasses import dataclass
from math import asin, atan2, cos, degrees, exp, radians, sin, sqrt
from pathlib import Path

sys.path.append(str(Path(__file__).parent.parent))
from simulated_hardware import Flight, SimulatedBoard, smooth


@dataclass
class Vector:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


# ---------------------------- SETTINGS -------------------------------

GYRO_RANGE = 3   # 0, 1, 2, 3 = 250, 500, 1000, 2000 deg/s
ACCEL_RANGE = 3  # 0, 1, 2, 3 = 2, 4, 8, 16 g
LOW_PASS = 3     # vibration filter: 2 = 92 Hz, 3 = 41 Hz, 4 = 20 Hz

# Compass correction, measured with calibrateCompass().
COMPASS_OFFSET = Vector(0.0, 0.0, 0.0)

# Attitude correction strength.
GRAVITY_GAIN = 1.0    # tilt, per second
BIAS_GAIN = 0.05      # gyro bias learning
COMPASS_GAIN = 0.2    # heading, per second
STEADY_LIMIT = 0.1    # gravity is used within 1 g +/- this
STEADY_SECONDS = 1.0  # and only after this long

# Altitude filter (standard deviations).
altitudeObservationError = 0.5  # BMP180 noise, m
accelerationError = 3.0         # vertical acceleration, m/s^2
MAX_ALTITUDE_JUMP = 30.0        # m

# ------------------------- FIXED VALUES ------------------------------

MPU9250 = 0x68  # I2C addresses
AK8963 = 0x0C   # the compass inside the MPU9250
BMP180 = 0x77

GRAVITY = 9.80665
ACCEL_SCALE = (2 << ACCEL_RANGE) * GRAVITY / 32768
GYRO_SCALE = (250 << GYRO_RANGE) / 32768
OVERSAMPLING = 3  # BMP180 most accurate mode

LOOP_MICROS = 10000  # 100 loops per second

# Problems reported in the last column of the output (added together).
FLAG_IMU = 1
FLAG_BAROMETER = 2
FLAG_COMPASS = 4
FLAG_SD = 8

# ---------------------------- VARIABLES ------------------------------

accel = Vector()    # m/s^2
gyro = Vector()     # deg/s
compass = Vector()  # microtesla
gyroBias = Vector()
compassScale = Vector()
accelCorrection = 1.0
compassFound = False
imuLost = False

# BMP180 factory calibration
ac1 = ac2 = ac3 = ac4 = ac5 = ac6 = b1 = b2 = mc = md = 0
rawTemperature = 0
measuringPressure = False
commandSent = False
barometerStart = 0
groundPressure = 0.0

# Attitude as a quaternion (w, x, y, z): it has no weak spot at 90 deg pitch.
qw, qx, qy, qz = 1.0, 0.0, 0.0, 0.0
steadyTime = 0.0
averageSize = GRAVITY  # accelerometer total, vibration smoothed out
roll = pitch = heading = 0.0  # deg, worked out from the quaternion
rejectedReadings = 0


# Altitude filter, from Kfilter_fixed.ino
@dataclass
class State:
    x: float         # height above the start point, m
    velocity: float  # climb rate, m/s


@dataclass
class Covariance:
    xx: float
    xv: float
    vx: float
    vv: float


state = State(0.0, 0.0)
covariance = Covariance(1.0, 0.0, 0.0, 0.1)

logFile = None
flags = 0
loopCount = 0
lastLoop = 0

# ---------------- SIMULATED FLIGHT (not in the .ino) -----------------

FLIGHT_SECONDS = 60


def simulatedFlight(t):
    """1.5 s of thrust from 8 s, freefall to about 480 m, then a parachute."""
    launch, burn, thrust, sink = 8.0, 1.5, 60.0, 15.0
    burnoutSpeed = thrust * burn
    burnoutHeight = 0.5 * thrust * burn**2
    coast = burnoutSpeed / GRAVITY
    top = burnoutHeight + burnoutSpeed**2 / (2 * GRAVITY)

    s = t - launch
    if s < 0:
        altitude = 0.0
    elif s < burn:
        altitude = 0.5 * thrust * s**2
    elif s < burn + coast:
        s -= burn
        altitude = burnoutHeight + burnoutSpeed * s - 0.5 * GRAVITY * s**2
    else:
        s -= burn + coast
        slowing = sink / GRAVITY  # the parachute settles at `sink` m/s
        altitude = top - sink * (s - slowing * (1 - exp(-s / slowing)))
    return Flight(
        roll=720 * smooth(t, launch, 10),        # spins twice on the way up
        pitch=88 - 68 * smooth(t, 17, 5),        # tips over at the top
        heading=90 * smooth(t, 25, 20),
        altitude=altitude,
        vibration=0.5 * (smooth(t, launch, 0.1) - smooth(t, launch + burn, 0.1)))

board = SimulatedBoard(simulatedFlight, Path(__file__).parent / "simulated_sd_card")

# ------------------------------ I2C ----------------------------------

def writeRegister(device, reg, value):
    """Returns False if the chip did not answer."""
    return board.write_register(device, reg, value)


def readRegisters(device, reg, count):
    """Returns the bytes, or None if the chip did not answer."""
    return board.read_registers(device, reg, count)


def joinBytes(high, low):
    value = high << 8 | low
    return value - 65536 if value >= 32768 else value


# ---------------------- MPU9250: GYRO + ACCEL ------------------------

def setupImu():
    if readRegisters(MPU9250, 0x75, 1) is None:
        return False
    writeRegister(MPU9250, 0x6B, 0x80)  # reset
    board.delay(100)
    configured = configureImu()
    board.delay(100)
    return configured


def configureImu():
    """Also used in flight, because a power glitch erases these settings."""
    configured = (
        writeRegister(MPU9250, 0x6B, 0x01)  # wake up, best clock
        and writeRegister(MPU9250, 0x1A, LOW_PASS)
        and writeRegister(MPU9250, 0x1B, GYRO_RANGE << 3)
        and writeRegister(MPU9250, 0x1C, ACCEL_RANGE << 3)
        and writeRegister(MPU9250, 0x1D, LOW_PASS)
        and writeRegister(MPU9250, 0x37, 0x02))  # let the Uno talk to the compass
    if configured and compassFound:
        startCompass()
    return configured


def readImu():
    d = readRegisters(MPU9250, 0x3B, 14)
    if d is None:
        return False
    # The chip's axes are forward, left, up, so y and z change sign.
    scale = ACCEL_SCALE * accelCorrection
    accel.x = joinBytes(d[0], d[1]) * scale
    accel.y = joinBytes(d[2], d[3]) * -scale
    accel.z = joinBytes(d[4], d[5]) * -scale
    gyro.x = joinBytes(d[8], d[9]) * GYRO_SCALE - gyroBias.x
    gyro.y = joinBytes(d[10], d[11]) * -GYRO_SCALE - gyroBias.y
    gyro.z = joinBytes(d[12], d[13]) * -GYRO_SCALE - gyroBias.z
    return True


def magnitude(v):
    return sqrt(v.x * v.x + v.y * v.y + v.z * v.z)


def calibrateImu():
    """Averages 500 readings while still. Starts again if the board moves."""
    global gyroBias, accelCorrection
    samples = 500
    moved = True

    while moved:
        board.write("Calibrating: keep still\n")
        gyroSum = Vector()
        accelSum = Vector()
        moved = False
        readImu()
        first = Vector(gyro.x, gyro.y, gyro.z)

        for i in range(samples):
            if not readImu():
                stopWithError("ERROR,MPU9250 stopped answering")
            gyroSum.x += gyro.x
            gyroSum.y += gyro.y
            gyroSum.z += gyro.z
            accelSum.x += accel.x
            accelSum.y += accel.y
            accelSum.z += accel.z
            if (abs(gyro.x - first.x) > 3 or abs(gyro.y - first.y) > 3
                    or abs(gyro.z - first.z) > 3):
                moved = True
            board.delay(4)

    gyroBias = Vector(gyroSum.x / samples, gyroSum.y / samples, gyroSum.z / samples)

    # At rest the accelerometer must read exactly 1 g.
    accelCorrection = GRAVITY * samples / magnitude(accelSum)
    accel.x = accelSum.x / samples * accelCorrection
    accel.y = accelSum.y / samples * accelCorrection
    accel.z = accelSum.z / samples * accelCorrection


# ------------------------- MPU9250: COMPASS --------------------------

def setupCompass():
    d = readRegisters(AK8963, 0x00, 1)
    if d is None or d[0] != 0x48:
        return False
    writeRegister(AK8963, 0x0A, 0x00)  # it must be off before changing mode
    board.delay(10)
    writeRegister(AK8963, 0x0A, 0x0F)  # open the factory calibration
    board.delay(10)
    d = readRegisters(AK8963, 0x10, 3)
    if d is None:
        return False
    compassScale.x = 0.15 * ((d[0] - 128) / 256 + 1)
    compassScale.y = 0.15 * ((d[1] - 128) / 256 + 1)
    compassScale.z = 0.15 * ((d[2] - 128) / 256 + 1)
    writeRegister(AK8963, 0x0A, 0x00)
    board.delay(10)
    startCompass()
    board.delay(20)
    return True


def startCompass():
    writeRegister(AK8963, 0x0A, 0x16)  # 16-bit, 100 readings per second


def readCompass():
    """Returns True only when there is a new, valid reading."""
    global flags
    d = readRegisters(AK8963, 0x02, 8) if compassFound else None
    if d is None:
        flags |= FLAG_COMPASS
        return False
    if not (d[0] & 0x01) or (d[7] & 0x08):  # not ready, or overloaded
        return False
    # The compass axes are turned relative to the gyro axes.
    compass.x = joinBytes(d[4], d[3]) * compassScale.y - COMPASS_OFFSET.x
    compass.y = joinBytes(d[2], d[1]) * -compassScale.x - COMPASS_OFFSET.y
    compass.z = joinBytes(d[6], d[5]) * compassScale.z - COMPASS_OFFSET.z
    return True


def calibrateCompass():
    """Prints the values for COMPASS_OFFSET until stopped.

    The .ino runs this when you send 'm' in the Serial Monitor.
    """
    low = Vector(1000.0, 1000.0, 1000.0)
    high = Vector(-1000.0, -1000.0, -1000.0)
    board.write("Turn the board slowly in every direction for 30 s.\n")
    board.write("Copy the last line into COMPASS_OFFSET and upload.\n")

    while True:
        for i in range(100):
            if readCompass():
                low.x = min(low.x, compass.x + COMPASS_OFFSET.x)
                low.y = min(low.y, compass.y + COMPASS_OFFSET.y)
                low.z = min(low.z, compass.z + COMPASS_OFFSET.z)
                high.x = max(high.x, compass.x + COMPASS_OFFSET.x)
                high.y = max(high.y, compass.y + COMPASS_OFFSET.y)
                high.z = max(high.z, compass.z + COMPASS_OFFSET.z)
            board.delay(10)
        board.write(f"{(low.x + high.x) / 2:.2f}, {(low.y + high.y) / 2:.2f}, "
                    f"{(low.z + high.z) / 2:.2f}\n")


# ------------------------------ BMP180 -------------------------------

def setupBarometer():
    global ac1, ac2, ac3, ac4, ac5, ac6, b1, b2, mc, md
    d = readRegisters(BMP180, 0xAA, 22)
    if d is None:
        return False
    ac1 = joinBytes(d[0], d[1])
    ac2 = joinBytes(d[2], d[3])
    ac3 = joinBytes(d[4], d[5])
    ac4 = joinBytes(d[6], d[7]) & 0xFFFF  # these three are never negative
    ac5 = joinBytes(d[8], d[9]) & 0xFFFF
    ac6 = joinBytes(d[10], d[11]) & 0xFFFF
    b1 = joinBytes(d[12], d[13])
    b2 = joinBytes(d[14], d[15])
    mc = joinBytes(d[18], d[19])
    md = joinBytes(d[20], d[21])
    startTemperature()
    return True


def startTemperature():
    global measuringPressure, commandSent, barometerStart
    commandSent = writeRegister(BMP180, 0xF4, 0x2E)
    measuringPressure = False
    barometerStart = board.millis()


def calculatePressure(rawPressure):
    """The integer steps come straight from the BMP180 datasheet. Result in Pa.

    int(a / b) is used because Arduino division drops the decimals.
    """
    x1 = ((rawTemperature - ac6) * ac5) >> 15
    x2 = int((mc << 11) / (x1 + md))
    b6 = x1 + x2 - 4000

    x1 = (b2 * ((b6 * b6) >> 12)) >> 11
    x2 = (ac2 * b6) >> 11
    b3 = int((((ac1 * 4 + x1 + x2) << OVERSAMPLING) + 2) / 4)

    x1 = (ac3 * b6) >> 13
    x2 = (b1 * ((b6 * b6) >> 12)) >> 16
    b4 = (ac4 * (((x1 + x2 + 2) >> 2) + 32768)) >> 15
    b7 = (rawPressure - b3) * (50000 >> OVERSAMPLING)

    p = (b7 * 2) // b4 if b7 < 0x80000000 else (b7 // b4) * 2
    x1 = (p >> 8) * (p >> 8)
    x1 = (x1 * 3038) >> 16
    x2 = (-7357 * p) >> 16
    return p + ((x1 + x2 + 3791) >> 4)


def readBarometer():
    """Never waits: returns a pressure only when a new one is ready, else None."""
    global flags, rawTemperature, measuringPressure, commandSent, barometerStart
    waitTime = 27 if measuringPressure else 6  # ms
    if board.millis() - barometerStart < waitTime:
        return None

    d = readRegisters(BMP180, 0xF6, 3) if commandSent else None
    if d is None:
        flags |= FLAG_BAROMETER
        startTemperature()
        return None
    if not measuringPressure:
        rawTemperature = joinBytes(d[0], d[1]) & 0xFFFF
        commandSent = writeRegister(BMP180, 0xF4, 0x34 | (OVERSAMPLING << 6))
        measuringPressure = True
        barometerStart = board.millis()
        return None
    rawPressure = (d[0] << 16 | d[1] << 8 | d[2]) >> (8 - OVERSAMPLING)
    pressure = calculatePressure(rawPressure)
    startTemperature()
    return pressure


def calibrateGround():
    """Averages 20 readings so that the start point counts as 0 m."""
    global groundPressure
    for i in range(20):
        pressure = readBarometer()
        while pressure is None:
            if flags & FLAG_BAROMETER:
                stopWithError("ERROR,BMP180 stopped answering")
            pressure = readBarometer()
        groundPressure += pressure / 20


def pressureToAltitude(pressure):
    return 44330 * (1 - (pressure / groundPressure) ** 0.1903)


# ------------------------------ ATTITUDE -----------------------------

def toEarth(v):
    """Turns a direction measured on the rocket into north, east, down."""
    return Vector(
        (1 - 2 * (qy * qy + qz * qz)) * v.x
        + 2 * (qx * qy - qw * qz) * v.y + 2 * (qx * qz + qw * qy) * v.z,
        2 * (qx * qy + qw * qz) * v.x
        + (1 - 2 * (qx * qx + qz * qz)) * v.y
        + 2 * (qy * qz - qw * qx) * v.z,
        2 * (qx * qz - qw * qy) * v.x + 2 * (qy * qz + qw * qx) * v.y
        + (1 - 2 * (qx * qx + qy * qy)) * v.z)


def downInBody():
    """Which way is down, as seen from the rocket."""
    return Vector(2 * (qx * qz - qw * qy),
                  2 * (qy * qz + qw * qx),
                  1 - 2 * (qx * qx + qy * qy))


def updateAngles():
    global roll, pitch, heading
    down = downInBody()
    roll = degrees(atan2(down.y, down.z))
    pitch = degrees(asin(min(max(-down.x, -1), 1)))
    heading = degrees(atan2(2 * (qx * qy + qw * qz), 1 - 2 * (qy * qy + qz * qz)))


def setAttitude(rollRad, pitchRad, headingRad):
    """Builds the quaternion from three angles in radians."""
    global qw, qx, qy, qz
    sr = sin(rollRad / 2)
    cr = cos(rollRad / 2)
    sp = sin(pitchRad / 2)
    cp = cos(pitchRad / 2)
    sh = sin(headingRad / 2)
    ch = cos(headingRad / 2)
    qw = cr * cp * ch + sr * sp * sh
    qx = sr * cp * ch - cr * sp * sh
    qy = cr * sp * ch + sr * cp * sh
    qz = cr * cp * sh - sr * sp * ch


def startAttitude():
    rollRad = atan2(-accel.y, -accel.z)
    pitchRad = atan2(accel.x, sqrt(accel.y * accel.y + accel.z * accel.z))
    setAttitude(rollRad, pitchRad, 0.0)
    if readCompass():
        field = toEarth(compass)
        setAttitude(rollRad, pitchRad, -atan2(field.y, field.x))
    updateAngles()


def updateAttitude(dt):
    global qw, qx, qy, qz, steadyTime, averageSize
    down = downInBody()
    rate = Vector(radians(gyro.x), radians(gyro.y), radians(gyro.z))

    # Under thrust or in freefall the accelerometer cannot show which way is
    # down, so gravity is used only after a steady period at about 1 g.
    size = magnitude(accel)
    averageSize += 0.02 * (size - averageSize)
    if abs(averageSize / GRAVITY - 1) < STEADY_LIMIT:
        steadyTime += dt
    else:
        steadyTime = 0.0
    if steadyTime > STEADY_SECONDS and size > 0.5 * GRAVITY:
        # Cross product of measured down (-accel / size) and estimated down.
        ex = (accel.z * down.y - accel.y * down.z) / size
        ey = (accel.x * down.z - accel.z * down.x) / size
        ez = (accel.y * down.x - accel.x * down.y) / size
        rate.x += GRAVITY_GAIN * ex
        rate.y += GRAVITY_GAIN * ey
        rate.z += GRAVITY_GAIN * ez
        gyroBias.x -= degrees(BIAS_GAIN * ex * dt)
        gyroBias.y -= degrees(BIAS_GAIN * ey * dt)
        gyroBias.z -= degrees(BIAS_GAIN * ez * dt)

    # The compass only turns the estimate around the vertical.
    if readCompass():
        field = toEarth(compass)
        correction = -COMPASS_GAIN * atan2(field.y, field.x)
        rate.x += correction * down.x
        rate.y += correction * down.y
        rate.z += correction * down.z

    # Rotate the quaternion by this step's movement.
    speed = magnitude(rate)
    if speed > 0:
        c = cos(speed * dt / 2)
        s = sin(speed * dt / 2) / speed
        w = qw * c - (qx * rate.x + qy * rate.y + qz * rate.z) * s
        x = qx * c + (qw * rate.x + qy * rate.z - qz * rate.y) * s
        y = qy * c + (qw * rate.y - qx * rate.z + qz * rate.x) * s
        z = qz * c + (qw * rate.z + qx * rate.y - qy * rate.x) * s
        length = sqrt(w * w + x * x + y * y + z * z)
        qw = w / length
        qx = x / length
        qy = y / length
        qz = z / length
    updateAngles()


def verticalAcceleration():
    """Upward acceleration with gravity removed, m/s^2."""
    return -toEarth(accel).z - GRAVITY



# ------------------- ALTITUDE (your Kalman filter) -------------------

def predictState(current, acceleration, dt):
    return State(
        x=current.x + current.velocity * dt + 0.5 * acceleration * dt * dt,
        velocity=current.velocity + acceleration * dt)


def predictCovariance(current, dt):
    # P = A P A^T + Q, with A = [[1, dt], [0, 1]].
    q = accelerationError * accelerationError
    return Covariance(
        xx=current.xx + dt * current.vx + dt * current.xv
           + dt**2 * current.vv + 0.25 * dt**4 * q,
        xv=current.xv + dt * current.vv + 0.5 * dt**3 * q,
        vx=current.vx + dt * current.vv + 0.5 * dt**3 * q,
        vv=current.vv + dt**2 * q)


def updateKalman(estimated, p, measuredAltitude):
    """The BMP180 only measures height, so H = [1, 0] and K has two values."""
    r = altitudeObservationError * altitudeObservationError
    s = p.xx + r
    kx = p.xx / s
    kv = p.vx / s

    residual = measuredAltitude - estimated.x
    estimated.x += kx * residual
    estimated.velocity += kv * residual

    # Joseph covariance update: (I-KH)P(I-KH)^T + KRK^T,
    # with I-KH = [[a, 0], [c, 1]].
    a = 1 - kx
    c = -kv
    pvx = c * p.xx + p.vx
    pvv = c * p.xv + p.vv

    p.xx = a * p.xx * a + kx * kx * r
    p.xv = a * pvx + kx * kv * r
    p.vx = p.xv
    p.vv = pvx * c + pvv + kv * kv * r


def plausible(pressure, measuredAltitude):
    """Rejects pressures the BMP180 cannot measure, and sudden jumps such as a
    parachute charge. A jump that lasts 50 readings (about 2 s) is believed."""
    global rejectedReadings
    if pressure < 30000 or pressure > 110000:
        return False
    if abs(measuredAltitude - state.x) < MAX_ALTITUDE_JUMP:
        rejectedReadings = 0
        return True
    if rejectedReadings < 50:
        rejectedReadings += 1
        return False
    return True


# ------------------------------ OUTPUT -------------------------------

def startLog():
    """Opens the first unused name: ROCKET00.CSV, ROCKET01.CSV, ..."""
    global logFile
    board.sd_folder.mkdir(exist_ok=True)
    for i in range(100):
        name = board.sd_folder / f"ROCKET{i:02d}.CSV"
        if not name.exists():
            logFile = open(name, "w")
            logFile.write("time_ms,roll_deg,pitch_deg,heading_deg,"
                          "altitude_m,climb_m_s,flags\n")
            return


def writeData(out):
    shownHeading = heading + 360 if heading < 0 else heading
    out.write(f"{board.millis()},{roll:.2f},{pitch:.2f},{shownHeading:.2f},"
              f"{state.x:.2f},{state.velocity:.2f},{flags}\n")


# ------------------------------- MAIN --------------------------------

def stopWithError(message):
    sys.exit(message)


def setup():
    global compassFound, lastLoop
    board.write("VERSION,3 ROCKET\n")
    if not setupImu():
        stopWithError("ERROR,MPU9250 not found")
    if not setupBarometer():
        stopWithError("ERROR,BMP180 not found")
    compassFound = setupCompass()
    startLog()
    calibrateImu()
    calibrateGround()
    startAttitude()
    lastLoop = board.micros()


def loop():
    global flags, loopCount, lastLoop, state, covariance, imuLost

    now = board.micros()
    if now - lastLoop < LOOP_MICROS:
        return
    dt = (now - lastLoop) * 0.000001
    lastLoop = now

    acceleration = 0.0
    if imuLost:
        imuLost = not configureImu()
    if not imuLost and readImu():
        updateAttitude(dt)
        acceleration = verticalAcceleration()
    else:
        imuLost = True
        flags |= FLAG_IMU

    state = predictState(state, acceleration, dt)
    covariance = predictCovariance(covariance, dt)
    pressure = readBarometer()
    if pressure is not None:
        measured = pressureToAltitude(pressure)
        if plausible(pressure, measured):
            updateKalman(state, covariance, measured)
        else:
            flags |= FLAG_BAROMETER

    loopCount += 1
    if loopCount % 5 == 0:  # 20 times per second
        if logFile is None:
            flags |= FLAG_SD
        board.write("ADI,")
        writeData(board)
        if logFile is not None:
            writeData(logFile)
        flags = 0
    if loopCount == 100:  # once per second
        loopCount = 0
        if logFile is not None:
            logFile.flush()


if __name__ == "__main__":
    setup()
    while board.time < FLIGHT_SECONDS:
        loop()
