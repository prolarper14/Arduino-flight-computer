# =====================================================================
#  VERSION 2: RC PLANE / DRONE FLIGHT COMPUTER
#  Use for: model aircraft, up to 80 deg nose up/down (no loops)
# =====================================================================
#  Readable Python copy of 2_RC_Flight_Computer.ino
#  Same functions, names and order. The real sensors, USB and SD card are
#  replaced by simulated_hardware.py, so you can run it without the parts:
#      python 2_RC_Flight_Computer.py
#
#  Directions used below: x = forward, y = right, z = down.

import sys
from dataclasses import dataclass
from math import asin, atan2, cos, degrees, radians, sin, sqrt
from pathlib import Path

sys.path.append(str(Path(__file__).parent.parent))
from simulated_hardware import Flight, SimulatedBoard, smooth


@dataclass
class Vector:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


# ---------------------------- SETTINGS -------------------------------

GYRO_RANGE = 2   # 0, 1, 2, 3 = 250, 500, 1000, 2000 deg/s
ACCEL_RANGE = 2  # 0, 1, 2, 3 = 2, 4, 8, 16 g
LOW_PASS = 4     # vibration filter: 2 = 92 Hz, 3 = 41 Hz, 4 = 20 Hz

# Compass correction, measured with calibrateCompass().
COMPASS_OFFSET = Vector(0.0, 0.0, 0.0)

# Attitude filter (standard deviations).
ANGLE_ERROR = 6.0          # accelerometer angle, deg
ANGLE_ERROR_PER_G = 100.0  # extra when not at 1 g, deg
GYRO_ERROR = 0.3           # deg/s
BIAS_DRIFT = 0.001         # gyro bias change, deg/s

# Plane: normal flying speed in m/s, which corrects long banked turns.
# Drone, or speed unknown: leave at 0.
CRUISE_SPEED = 0.0
# Barometer help for pitch (needs CRUISE_SPEED). Off by default: it only
# helped in tests when NOSE_ABOVE_CLIMB_PATH was measured for your plane.
# To try it: set CLIMB_ANGLE_ERROR to 10 (how far the nose may stray, deg).
CLIMB_ANGLE_ERROR = 0.0
NOSE_ABOVE_CLIMB_PATH = 3.0  # deg, in level flight

# Altitude filter (standard deviations).
altitudeObservationError = 0.5  # BMP180 noise, m
accelerationError = 1.0         # vertical acceleration, m/s^2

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


# One attitude filter: estimates an angle and the gyro's leftover bias.
@dataclass
class AngleFilter:
    angle: float = 0.0  # deg
    bias: float = 0.0   # deg/s
    p00: float = 1.0    # covariance
    p01: float = 0.0
    p11: float = 0.01


roll = AngleFilter()
pitch = AngleFilter()
heading = 0.0  # deg, -180 to 180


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

FLIGHT_SECONDS = 90
FLYING_SPEED = 15.0  # m/s


def simulatedFlight(t):
    """Take off, climb to 60 m, one long turn each way, then land."""
    h = 0.005
    height = lambda t: 60 * (smooth(t, 7, 16) - smooth(t, 77, 11))
    climbRate = (height(t + h) - height(t - h)) / (2 * h)
    turnAngle = lambda t: 360 * (smooth(t, 25, 25) - smooth(t, 52, 25))
    turnRate = radians(turnAngle(t + h) - turnAngle(t - h)) / (2 * h)
    heading = turnAngle(t)
    sideways = FLYING_SPEED * turnRate
    return Flight(
        roll=degrees(atan2(sideways, GRAVITY)),  # a balanced banked turn
        # The nose sits 3 deg above the climb path while flying.
        pitch=degrees(atan2(climbRate, FLYING_SPEED))
              + 3 * (smooth(t, 6, 1) - smooth(t, 86, 1)),
        heading=heading,
        altitude=height(t),
        north=-sideways * sin(radians(heading)),
        east=sideways * cos(radians(heading)),
        vibration=smooth(t, 6, 1) - smooth(t, 88, 1))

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

def wrap180(angle):
    if angle > 180:
        return angle - 360
    if angle < -180:
        return angle + 360
    return angle


# Angles worked out from the direction of gravity.
def gravityRoll(a):
    return degrees(atan2(-a.y, -a.z))


def gravityPitch(a):
    return degrees(atan2(a.x, sqrt(a.y * a.y + a.z * a.z)))


def compassHeading():
    """Tilt-corrected compass heading."""
    sinRoll = sin(radians(roll.angle))
    cosRoll = cos(radians(roll.angle))
    sinPitch = sin(radians(pitch.angle))
    cosPitch = cos(radians(pitch.angle))
    north = (compass.x * cosPitch
             + (compass.y * sinRoll + compass.z * cosRoll) * sinPitch)
    east = compass.y * cosRoll - compass.z * sinRoll
    return degrees(atan2(-east, north))


def startAttitude():
    global heading
    roll.angle = gravityRoll(accel)
    pitch.angle = gravityPitch(accel)
    if readCompass():
        heading = compassHeading()


def updateAngle(f, rate, measured, error, dt):
    # Predict: turn the angle by the gyro rate.
    f.angle += (rate - f.bias) * dt
    f.p00 += dt * (dt * f.p11 - 2 * f.p01) + GYRO_ERROR * GYRO_ERROR * dt * dt
    f.p01 -= dt * f.p11
    f.p11 += BIAS_DRIFT * BIAS_DRIFT * dt

    # Correct: pull towards the angle measured from gravity.
    s = f.p00 + error * error
    k0 = f.p00 / s
    k1 = f.p01 / s
    residual = wrap180(measured - f.angle)
    f.angle = wrap180(f.angle + k0 * residual)
    f.bias += k1 * residual
    f.p11 -= k1 * f.p01
    f.p01 -= k0 * f.p01
    f.p00 -= k0 * f.p00


def updateAttitude(dt):
    global heading
    sinRoll = sin(radians(roll.angle))
    cosRoll = cos(radians(roll.angle))
    sinPitch = sin(radians(pitch.angle))
    # Limited because the sums below divide by it (zero at 90 deg pitch).
    cosPitch = max(cos(radians(pitch.angle)), 0.1)

    # Convert body rotation rates into roll, pitch and heading rates.
    turn = gyro.y * sinRoll + gyro.z * cosRoll
    rollRate = gyro.x + turn * sinPitch / cosPitch
    pitchRate = gyro.y * cosRoll - gyro.z * sinRoll

    # In a turn the accelerometer also feels the turn itself. Remove it.
    gravity = Vector(accel.x,
                     accel.y - radians(gyro.z) * CRUISE_SPEED,
                     accel.z + radians(gyro.y) * CRUISE_SPEED)

    # Trust the accelerometer less when it feels more or less than 1 g.
    error = (ANGLE_ERROR + ANGLE_ERROR_PER_G
             * abs(magnitude(gravity) / GRAVITY - 1))
    updateAngle(roll, rollRate, gravityRoll(gravity), error / cosPitch, dt)
    updateAngle(pitch, pitchRate, gravityPitch(gravity), error, dt)

    # A plane's nose points close to its climb path: climb rate / speed.
    # The climb rate comes from the altitude filter (BMP180 + accelerometer).
    # Only in the air: on the ground the nose is not above any climb path.
    if CRUISE_SPEED > 0 and CLIMB_ANGLE_ERROR > 0 and state.x > 2:
        climbAngle = NOSE_ABOVE_CLIMB_PATH + degrees(
            asin(min(max(state.velocity / CRUISE_SPEED, -1), 1)))
        updateAngle(pitch, 0.0, climbAngle, CLIMB_ANGLE_ERROR, 0.0)
    pitch.angle = min(max(pitch.angle, -90), 90)

    heading = wrap180(heading + turn / cosPitch * dt)
    if readCompass():
        heading = wrap180(heading + 0.01 * wrap180(compassHeading() - heading))


def verticalAcceleration():
    """Upward acceleration with gravity removed, m/s^2."""
    rollRad = radians(roll.angle)
    pitchRad = radians(pitch.angle)
    down = (-accel.x * sin(pitchRad)
            + (accel.y * sin(rollRad) + accel.z * cos(rollRad)) * cos(pitchRad))
    return -down - GRAVITY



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


# ------------------------------ OUTPUT -------------------------------

def startLog():
    """Opens the first unused name: RC00.CSV, RC01.CSV, ..."""
    global logFile
    board.sd_folder.mkdir(exist_ok=True)
    for i in range(100):
        name = board.sd_folder / f"RC{i:02d}.CSV"
        if not name.exists():
            logFile = open(name, "w")
            logFile.write("time_ms,roll_deg,pitch_deg,heading_deg,"
                          "altitude_m,climb_m_s,flags\n")
            return


def writeData(out):
    shownHeading = heading + 360 if heading < 0 else heading
    out.write(f"{board.millis()},{roll.angle:.2f},{pitch.angle:.2f},{shownHeading:.2f},"
              f"{state.x:.2f},{state.velocity:.2f},{flags}\n")


# ------------------------------- MAIN --------------------------------

def stopWithError(message):
    sys.exit(message)


def setup():
    global compassFound, lastLoop
    board.write("VERSION,2 RC\n")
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
        updateKalman(state, covariance, pressureToAltitude(pressure))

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
