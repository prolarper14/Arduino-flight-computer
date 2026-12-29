"""Pretend Arduino hardware, so the .py flight computers run without the parts.

It answers the same register reads as the real MPU9250 and BMP180, using a
made-up flight, so the .py files can stay line-for-line copies of the .ino files.
Nothing in this file is needed on the Arduino.
"""
import random
from collections import namedtuple
from math import atan2, cos, radians, sin
from pathlib import Path

GRAVITY = 9.80665

# What the aircraft is really doing at one moment. Angles in degrees, altitude
# in m, north/east acceleration in m/s^2, vibration from 0 (none) to 1 (full).
Flight = namedtuple("Flight", "roll pitch heading altitude north east vibration",
                    defaults=(0.0, 0.0, 0.0))

EARTH_FIELD = (20.0, 0.0, 45.0)     # magnetic field north, east, down (microtesla)
GYRO_BIAS = (1.0, -0.7, 0.4)        # deg/s error the flight computer must remove
ACCEL_SCALE_ERROR = 1.01            # the accelerometer reads 1% high
GROUND_PRESSURE = 100000.0          # Pa

# BMP180 calibration values from the worked example in its datasheet
BMP180_CALIBRATION = (408, -72, -14383, 32741, 32757, 23153,
                      6190, 4, -32768, -8711, 2868)
RAW_TEMPERATURE = 27898             # 15.0 deg C in the same example


def smooth(t, start, duration):
    """Goes smoothly from 0 to 1, beginning at `start`."""
    s = min(max((t - start) / duration, 0.0), 1.0)
    return s * s * (3 - 2 * s)


def earth_to_body(vector, roll, pitch, heading):
    """Turn a north/east/down vector into forward/right/down of the aircraft."""
    n, e, d = vector
    r, p, h = radians(roll), radians(pitch), radians(heading)
    n, e = n * cos(h) + e * sin(h), -n * sin(h) + e * cos(h)
    n, d = n * cos(p) - d * sin(p), n * sin(p) + d * cos(p)
    e, d = e * cos(r) + d * sin(r), -e * sin(r) + d * cos(r)
    return n, e, d


class SimulatedBoard:
    def __init__(self, flight, sd_folder):
        self.flight = flight              # function: time in s -> Flight
        self.sd_folder = Path(sd_folder)  # stands in for the SD card
        self.time = 0.0
        self.registers = {}
        self.random = random.Random(1)    # same noise every run

    # ---- Arduino functions ----

    def micros(self):
        self.time += 0.0002
        return int(self.time * 1e6)

    def millis(self):
        self.time += 0.0002
        return int(self.time * 1e3)

    def delay(self, ms):
        self.time += ms / 1000

    def write(self, text):                # Serial.print
        print(text, end="")

    # ---- I2C ----

    def write_register(self, device, reg, value):
        """Return True, or False if the chip does not answer."""
        self.time += 0.0001
        self.registers[device, reg] = value
        return True

    def read_registers(self, device, reg, count):
        """Return a list of bytes, or None if the chip does not answer."""
        self.time += 0.0004
        if (device, reg) == (0x68, 0x75):
            return [0x71]
        if (device, reg) == (0x68, 0x3B):
            return self.imu_bytes()
        if (device, reg) == (0x0C, 0x00):
            return [0x48]
        if (device, reg) == (0x0C, 0x10):
            return [128, 128, 128]
        if (device, reg) == (0x0C, 0x02):
            return self.compass_bytes()
        if (device, reg) == (0x77, 0xAA):
            return self.to_bytes(BMP180_CALIBRATION, "big")
        if (device, reg) == (0x77, 0xF6):
            return self.barometer_bytes()
        return None

    @staticmethod
    def to_bytes(values, order):
        data = []
        for value in values:
            value = min(max(round(value), -32768), 32767)
            data += (value & 0xFFFF).to_bytes(2, order)
        return data

    # ---- the sensors ----

    def imu_bytes(self):
        t, h = self.time, 0.005
        before, now, after = self.flight(t - h), self.flight(t), self.flight(t + h)
        angles = now.roll, now.pitch, now.heading

        # The gyro feels how fast the angles change.
        roll_rate = (after.roll - before.roll) / (2 * h)
        pitch_rate = (after.pitch - before.pitch) / (2 * h)
        heading_rate = (after.heading - before.heading) / (2 * h)
        r, p = radians(now.roll), radians(now.pitch)
        gyro = (roll_rate - heading_rate * sin(p),
                pitch_rate * cos(r) + heading_rate * cos(p) * sin(r),
                -pitch_rate * sin(r) + heading_rate * cos(p) * cos(r))

        # The accelerometer feels movement minus gravity.
        up = (after.altitude - 2 * now.altitude + before.altitude) / h**2
        accel = earth_to_body((now.north, now.east, -up - GRAVITY), *angles)

        gyro_noise = 0.1 + 1.0 * now.vibration
        accel_noise = 0.05 + 2.0 * now.vibration
        gyro = [g + b + self.random.gauss(0, gyro_noise)
                for g, b in zip(gyro, GYRO_BIAS)]
        accel = [a * ACCEL_SCALE_ERROR + self.random.gauss(0, accel_noise)
                 for a in accel]

        gyro_scale = 32768 / (250 << (self.registers[0x68, 0x1B] >> 3))
        accel_scale = 32768 / ((2 << (self.registers[0x68, 0x1C] >> 3)) * GRAVITY)
        ax, ay, az = (a * accel_scale for a in accel)
        gx, gy, gz = (g * gyro_scale for g in gyro)
        return self.to_bytes((ax, -ay, -az, 0, gx, -gy, -gz), "big")

    def compass_bytes(self):
        now = self.flight(self.time)
        x, y, z = (v / 0.15 + self.random.gauss(0, 3) for v in
                   earth_to_body(EARTH_FIELD, now.roll, now.pitch, now.heading))
        return [0x01] + self.to_bytes((-y, x, z), "little") + [0x10]

    def barometer_bytes(self):
        command = self.registers[0x77, 0xF4]
        if command == 0x2E:
            return self.to_bytes([RAW_TEMPERATURE], "big") + [0]
        altitude = self.flight(self.time).altitude
        pressure = GROUND_PRESSURE * (1 - altitude / 44330) ** (1 / 0.1903)
        oversampling = command >> 6
        raw = self.raw_pressure(pressure + self.random.gauss(0, 3), oversampling)
        return list((round(raw) << (8 - oversampling)).to_bytes(3, "big"))

    @staticmethod
    def raw_pressure(pressure, oversampling):
        """The datasheet pressure formula, worked backwards."""
        ac1, ac2, ac3, ac4, ac5, ac6, b1, b2, _, mc, md = BMP180_CALIBRATION
        x1 = (RAW_TEMPERATURE - ac6) * ac5 / 2**15
        b6 = x1 + mc * 2**11 / (x1 + md) - 4000
        b3 = ((ac1 * 4 + b2 * b6**2 / 2**23 + ac2 * b6 / 2**11)
              * 2**oversampling + 2) / 4
        b4 = ac4 * ((ac3 * b6 / 2**13 + b1 * b6**2 / 2**28 + 2) / 4 + 32768) / 2**15
        p = pressure
        for _ in range(5):
            p = pressure - ((p / 256)**2 * 3038 / 2**16
                            - 7357 * p / 2**16 + 3791) / 16
        return p * b4 / 2 / (50000 >> oversampling) + b3
