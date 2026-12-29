// =====================================================================
//  VERSION 3: ROCKET / PAYLOAD FLIGHT COMPUTER
//  Use for: rockets, balloons and CanSats (not an orbiting satellite)
// =====================================================================
//  Board:   Arduino Uno
//  Sensors: MPU9250 (gyro, accelerometer, compass) and BMP180 (pressure)
//  Storage: SD card module
//  Readable copy of this file: 3_ROCKET_Flight_Computer.py
//
//  Mount the MPU9250 with its X arrow pointing at the nose.
//  Directions used below: x = forward, y = right, z = down.

#include <SD.h>
#include <Wire.h>

struct Vector {
  float x;
  float y;
  float z;
};

// ---------------------------- SETTINGS -------------------------------

const byte SD_PIN = 10;  // the SD module's CS pin

const byte GYRO_RANGE = 3;   // 0, 1, 2, 3 = 250, 500, 1000, 2000 deg/s
const byte ACCEL_RANGE = 3;  // 0, 1, 2, 3 = 2, 4, 8, 16 g
const byte LOW_PASS = 3;     // vibration filter: 2 = 92 Hz, 3 = 41 Hz, 4 = 20 Hz

// Compass correction. Send 'm' in the Serial Monitor to measure these.
const Vector COMPASS_OFFSET = {0.0f, 0.0f, 0.0f};

// Attitude correction strength.
const float GRAVITY_GAIN = 1.0f;   // tilt, per second
const float BIAS_GAIN = 0.05f;     // gyro bias learning
const float COMPASS_GAIN = 0.2f;   // heading, per second
const float STEADY_LIMIT = 0.1f;   // gravity is used within 1 g +/- this
const float STEADY_SECONDS = 1.0f; // and only after this long

// Altitude filter (standard deviations).
const float altitudeObservationError = 0.5f;  // BMP180 noise, m
const float accelerationError = 3.0f;         // vertical acceleration, m/s^2
const float MAX_ALTITUDE_JUMP = 30.0f;       // m

// ------------------------- FIXED VALUES ------------------------------

const byte MPU9250 = 0x68;  // I2C addresses
const byte AK8963 = 0x0C;   // the compass inside the MPU9250
const byte BMP180 = 0x77;

const float GRAVITY = 9.80665f;
const float ACCEL_SCALE = (2 << ACCEL_RANGE) * GRAVITY / 32768.0f;
const float GYRO_SCALE = (250 << GYRO_RANGE) / 32768.0f;
const byte OVERSAMPLING = 3;  // BMP180 most accurate mode

const unsigned long LOOP_MICROS = 10000;  // 100 loops per second

// Problems reported in the last column of the output (added together).
const byte FLAG_IMU = 1;
const byte FLAG_BAROMETER = 2;
const byte FLAG_COMPASS = 4;
const byte FLAG_SD = 8;

// ---------------------------- VARIABLES ------------------------------

Vector accel;    // m/s^2
Vector gyro;     // deg/s
Vector compass;  // microtesla
Vector gyroBias = {0.0f, 0.0f, 0.0f};
Vector compassScale;
float accelCorrection = 1.0f;
bool compassFound;
bool imuLost = false;

// BMP180 factory calibration
int16_t ac1, ac2, ac3, b1, b2, mc, md;
uint16_t ac4, ac5, ac6;
int32_t rawTemperature;
bool measuringPressure;
bool commandSent;
unsigned long barometerStart;
float groundPressure = 0.0f;

// Attitude as a quaternion (w, x, y, z): it has no weak spot at 90 deg pitch.
float qw, qx, qy, qz;
float steadyTime = 0.0f;
float averageSize = GRAVITY;  // accelerometer total, vibration smoothed out
float roll, pitch, heading;  // deg, worked out from the quaternion
byte rejectedReadings = 0;

// Altitude filter, from Kfilter_fixed.ino
struct State {
  float x;         // height above the start point, m
  float velocity;  // climb rate, m/s
};

struct Covariance {
  float xx;
  float xv;
  float vx;
  float vv;
};

State state = {0.0f, 0.0f};
Covariance covariance = {1.0f, 0.0f, 0.0f, 0.1f};

File logFile;
byte flags = 0;
byte loopCount = 0;
unsigned long lastLoop;

// ------------------------------ I2C ----------------------------------

// Both return false if the chip did not answer.
bool writeRegister(byte device, byte reg, byte value)
{
  Wire.beginTransmission(device);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegisters(byte device, byte reg, byte* data, byte count)
{
  Wire.beginTransmission(device);
  Wire.write(reg);
  if (Wire.endTransmission() != 0
      || Wire.requestFrom(device, count) != count) {
    return false;
  }
  for (byte i = 0; i < count; i++) {
    data[i] = Wire.read();
  }
  return true;
}

int16_t joinBytes(byte high, byte low)
{
  return (int16_t)((uint16_t)high << 8 | low);
}

// ---------------------- MPU9250: GYRO + ACCEL ------------------------

bool setupImu()
{
  byte id;
  if (!readRegisters(MPU9250, 0x75, &id, 1)) {
    return false;
  }
  writeRegister(MPU9250, 0x6B, 0x80);  // reset
  delay(100);
  const bool configured = configureImu();
  delay(100);
  return configured;
}

// Also used in flight, because a power glitch erases these settings.
bool configureImu()
{
  const bool configured =
    writeRegister(MPU9250, 0x6B, 0x01)  // wake up, best clock
    && writeRegister(MPU9250, 0x1A, LOW_PASS)
    && writeRegister(MPU9250, 0x1B, GYRO_RANGE << 3)
    && writeRegister(MPU9250, 0x1C, ACCEL_RANGE << 3)
    && writeRegister(MPU9250, 0x1D, LOW_PASS)
    && writeRegister(MPU9250, 0x37, 0x02);  // let the Uno talk to the compass
  if (configured && compassFound) {
    startCompass();
  }
  return configured;
}

bool readImu()
{
  byte d[14];
  if (!readRegisters(MPU9250, 0x3B, d, 14)) {
    return false;
  }
  // The chip's axes are forward, left, up, so y and z change sign.
  const float scale = ACCEL_SCALE * accelCorrection;
  accel.x = joinBytes(d[0], d[1]) * scale;
  accel.y = joinBytes(d[2], d[3]) * -scale;
  accel.z = joinBytes(d[4], d[5]) * -scale;
  gyro.x = joinBytes(d[8], d[9]) * GYRO_SCALE - gyroBias.x;
  gyro.y = joinBytes(d[10], d[11]) * -GYRO_SCALE - gyroBias.y;
  gyro.z = joinBytes(d[12], d[13]) * -GYRO_SCALE - gyroBias.z;
  return true;
}

float magnitude(const Vector& v)
{
  return sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

// Averages 500 readings while still. Starts again if the board moves.
void calibrateImu()
{
  const int samples = 500;
  Vector gyroSum;
  Vector accelSum;
  bool moved;

  do {
    Serial.println(F("Calibrating: keep still"));
    gyroSum = {0.0f, 0.0f, 0.0f};
    accelSum = {0.0f, 0.0f, 0.0f};
    moved = false;
    readImu();
    const Vector first = gyro;

    for (int i = 0; i < samples; i++) {
      if (!readImu()) {
        stopWithError(F("ERROR,MPU9250 stopped answering"));
      }
      gyroSum.x += gyro.x;
      gyroSum.y += gyro.y;
      gyroSum.z += gyro.z;
      accelSum.x += accel.x;
      accelSum.y += accel.y;
      accelSum.z += accel.z;
      if (fabs(gyro.x - first.x) > 3.0f || fabs(gyro.y - first.y) > 3.0f
          || fabs(gyro.z - first.z) > 3.0f) {
        moved = true;
      }
      delay(4);
    }
  } while (moved);

  gyroBias = {gyroSum.x / samples, gyroSum.y / samples, gyroSum.z / samples};

  // At rest the accelerometer must read exactly 1 g.
  accelCorrection = GRAVITY * samples / magnitude(accelSum);
  accel.x = accelSum.x / samples * accelCorrection;
  accel.y = accelSum.y / samples * accelCorrection;
  accel.z = accelSum.z / samples * accelCorrection;
}

// ------------------------- MPU9250: COMPASS --------------------------

bool setupCompass()
{
  byte d[3];
  if (!readRegisters(AK8963, 0x00, d, 1) || d[0] != 0x48) {
    return false;
  }
  writeRegister(AK8963, 0x0A, 0x00);  // it must be off before changing mode
  delay(10);
  writeRegister(AK8963, 0x0A, 0x0F);  // open the factory calibration
  delay(10);
  if (!readRegisters(AK8963, 0x10, d, 3)) {
    return false;
  }
  compassScale.x = 0.15f * ((d[0] - 128) / 256.0f + 1.0f);
  compassScale.y = 0.15f * ((d[1] - 128) / 256.0f + 1.0f);
  compassScale.z = 0.15f * ((d[2] - 128) / 256.0f + 1.0f);
  writeRegister(AK8963, 0x0A, 0x00);
  delay(10);
  startCompass();
  delay(20);
  return true;
}

void startCompass()
{
  writeRegister(AK8963, 0x0A, 0x16);  // 16-bit, 100 readings per second
}

// Returns true only when there is a new, valid reading.
bool readCompass()
{
  byte d[8];
  if (!compassFound || !readRegisters(AK8963, 0x02, d, 8)) {
    flags |= FLAG_COMPASS;
    return false;
  }
  if (!(d[0] & 0x01) || (d[7] & 0x08)) {  // not ready, or overloaded
    return false;
  }
  // The compass axes are turned relative to the gyro axes.
  compass.x = joinBytes(d[4], d[3]) * compassScale.y - COMPASS_OFFSET.x;
  compass.y = joinBytes(d[2], d[1]) * -compassScale.x - COMPASS_OFFSET.y;
  compass.z = joinBytes(d[6], d[5]) * compassScale.z - COMPASS_OFFSET.z;
  return true;
}

// Prints the values for COMPASS_OFFSET until the Uno is reset.
void calibrateCompass()
{
  Vector low = {1000.0f, 1000.0f, 1000.0f};
  Vector high = {-1000.0f, -1000.0f, -1000.0f};
  Serial.println(F("Turn the board slowly in every direction for 30 s."));
  Serial.println(F("Copy the last line into COMPASS_OFFSET and upload."));

  while (true) {
    for (byte i = 0; i < 100; i++) {
      if (readCompass()) {
        low.x = min(low.x, compass.x + COMPASS_OFFSET.x);
        low.y = min(low.y, compass.y + COMPASS_OFFSET.y);
        low.z = min(low.z, compass.z + COMPASS_OFFSET.z);
        high.x = max(high.x, compass.x + COMPASS_OFFSET.x);
        high.y = max(high.y, compass.y + COMPASS_OFFSET.y);
        high.z = max(high.z, compass.z + COMPASS_OFFSET.z);
      }
      delay(10);
    }
    Serial.print((low.x + high.x) / 2);
    Serial.print(F(", "));
    Serial.print((low.y + high.y) / 2);
    Serial.print(F(", "));
    Serial.println((low.z + high.z) / 2);
  }
}

// ------------------------------ BMP180 -------------------------------

bool setupBarometer()
{
  byte d[22];
  if (!readRegisters(BMP180, 0xAA, d, 22)) {
    return false;
  }
  ac1 = joinBytes(d[0], d[1]);
  ac2 = joinBytes(d[2], d[3]);
  ac3 = joinBytes(d[4], d[5]);
  ac4 = joinBytes(d[6], d[7]);
  ac5 = joinBytes(d[8], d[9]);
  ac6 = joinBytes(d[10], d[11]);
  b1 = joinBytes(d[12], d[13]);
  b2 = joinBytes(d[14], d[15]);
  mc = joinBytes(d[18], d[19]);
  md = joinBytes(d[20], d[21]);
  startTemperature();
  return true;
}

void startTemperature()
{
  commandSent = writeRegister(BMP180, 0xF4, 0x2E);
  measuringPressure = false;
  barometerStart = millis();
}

// The integer steps come straight from the BMP180 datasheet. Result in Pa.
int32_t calculatePressure(int32_t rawPressure)
{
  int32_t x1 = ((rawTemperature - ac6) * ac5) >> 15;
  int32_t x2 = ((int32_t)mc << 11) / (x1 + md);
  const int32_t b6 = x1 + x2 - 4000;

  x1 = (b2 * ((b6 * b6) >> 12)) >> 11;
  x2 = (ac2 * b6) >> 11;
  const int32_t b3 =
    ((((int32_t)ac1 * 4 + x1 + x2) << OVERSAMPLING) + 2) / 4;

  x1 = (ac3 * b6) >> 13;
  x2 = (b1 * ((b6 * b6) >> 12)) >> 16;
  const uint32_t b4 =
    (ac4 * (uint32_t)(((x1 + x2 + 2) >> 2) + 32768)) >> 15;
  const uint32_t b7 =
    (uint32_t)(rawPressure - b3) * (50000UL >> OVERSAMPLING);

  int32_t p = b7 < 0x80000000UL ? (b7 * 2) / b4 : (b7 / b4) * 2;
  x1 = (p >> 8) * (p >> 8);
  x1 = (x1 * 3038) >> 16;
  x2 = (-7357 * p) >> 16;
  return p + ((x1 + x2 + 3791) >> 4);
}

// Never waits: returns true only when a new pressure is ready.
bool readBarometer(float& pressure)
{
  const byte waitTime = measuringPressure ? 27 : 6;  // ms
  if (millis() - barometerStart < waitTime) {
    return false;
  }

  byte d[3];
  if (!commandSent || !readRegisters(BMP180, 0xF6, d, 3)) {
    flags |= FLAG_BAROMETER;
    startTemperature();
    return false;
  }
  if (!measuringPressure) {
    rawTemperature = (uint16_t)joinBytes(d[0], d[1]);
    commandSent = writeRegister(BMP180, 0xF4, 0x34 | (OVERSAMPLING << 6));
    measuringPressure = true;
    barometerStart = millis();
    return false;
  }
  const int32_t rawPressure =
    ((int32_t)d[0] << 16 | (uint16_t)joinBytes(d[1], d[2]))
    >> (8 - OVERSAMPLING);
  pressure = calculatePressure(rawPressure);
  startTemperature();
  return true;
}

// Averages 20 readings so that the start point counts as 0 m.
void calibrateGround()
{
  float pressure;
  for (byte i = 0; i < 20; i++) {
    while (!readBarometer(pressure)) {
      if (flags & FLAG_BAROMETER) {
        stopWithError(F("ERROR,BMP180 stopped answering"));
      }
    }
    groundPressure += pressure / 20;
  }
}

float pressureToAltitude(float pressure)
{
  return 44330.0f * (1.0f - pow(pressure / groundPressure, 0.1903f));
}

// ------------------------------ ATTITUDE -----------------------------

// Turns a direction measured on the rocket into north, east, down.
Vector toEarth(const Vector& v)
{
  Vector earth;
  earth.x = (1 - 2 * (qy * qy + qz * qz)) * v.x
            + 2 * (qx * qy - qw * qz) * v.y + 2 * (qx * qz + qw * qy) * v.z;
  earth.y = 2 * (qx * qy + qw * qz) * v.x
            + (1 - 2 * (qx * qx + qz * qz)) * v.y
            + 2 * (qy * qz - qw * qx) * v.z;
  earth.z = 2 * (qx * qz - qw * qy) * v.x + 2 * (qy * qz + qw * qx) * v.y
            + (1 - 2 * (qx * qx + qy * qy)) * v.z;
  return earth;
}

// Which way is down, as seen from the rocket.
Vector downInBody()
{
  Vector down;
  down.x = 2 * (qx * qz - qw * qy);
  down.y = 2 * (qy * qz + qw * qx);
  down.z = 1 - 2 * (qx * qx + qy * qy);
  return down;
}

void updateAngles()
{
  const Vector down = downInBody();
  roll = atan2(down.y, down.z) * RAD_TO_DEG;
  pitch = asin(constrain(-down.x, -1.0f, 1.0f)) * RAD_TO_DEG;
  heading = atan2(2 * (qx * qy + qw * qz), 1 - 2 * (qy * qy + qz * qz))
            * RAD_TO_DEG;
}

// Builds the quaternion from three angles in radians.
void setAttitude(float rollRad, float pitchRad, float headingRad)
{
  const float sr = sin(rollRad / 2);
  const float cr = cos(rollRad / 2);
  const float sp = sin(pitchRad / 2);
  const float cp = cos(pitchRad / 2);
  const float sh = sin(headingRad / 2);
  const float ch = cos(headingRad / 2);
  qw = cr * cp * ch + sr * sp * sh;
  qx = sr * cp * ch - cr * sp * sh;
  qy = cr * sp * ch + sr * cp * sh;
  qz = cr * cp * sh - sr * sp * ch;
}

void startAttitude()
{
  const float rollRad = atan2(-accel.y, -accel.z);
  const float pitchRad =
    atan2(accel.x, sqrt(accel.y * accel.y + accel.z * accel.z));
  setAttitude(rollRad, pitchRad, 0.0f);
  if (readCompass()) {
    const Vector field = toEarth(compass);
    setAttitude(rollRad, pitchRad, -atan2(field.y, field.x));
  }
  updateAngles();
}

void updateAttitude(float dt)
{
  const Vector down = downInBody();
  Vector rate = {gyro.x * DEG_TO_RAD, gyro.y * DEG_TO_RAD,
                 gyro.z * DEG_TO_RAD};

  // Under thrust or in freefall the accelerometer cannot show which way is
  // down, so gravity is used only after a steady period at about 1 g.
  const float size = magnitude(accel);
  averageSize += 0.02f * (size - averageSize);
  if (fabs(averageSize / GRAVITY - 1.0f) < STEADY_LIMIT) {
    steadyTime += dt;
  } else {
    steadyTime = 0.0f;
  }
  if (steadyTime > STEADY_SECONDS && size > 0.5f * GRAVITY) {
    // Cross product of measured down (-accel / size) and estimated down.
    const float ex = (accel.z * down.y - accel.y * down.z) / size;
    const float ey = (accel.x * down.z - accel.z * down.x) / size;
    const float ez = (accel.y * down.x - accel.x * down.y) / size;
    rate.x += GRAVITY_GAIN * ex;
    rate.y += GRAVITY_GAIN * ey;
    rate.z += GRAVITY_GAIN * ez;
    gyroBias.x -= BIAS_GAIN * ex * dt * RAD_TO_DEG;
    gyroBias.y -= BIAS_GAIN * ey * dt * RAD_TO_DEG;
    gyroBias.z -= BIAS_GAIN * ez * dt * RAD_TO_DEG;
  }

  // The compass only turns the estimate around the vertical.
  if (readCompass()) {
    const Vector field = toEarth(compass);
    const float correction = -COMPASS_GAIN * atan2(field.y, field.x);
    rate.x += correction * down.x;
    rate.y += correction * down.y;
    rate.z += correction * down.z;
  }

  // Rotate the quaternion by this step's movement.
  const float speed = magnitude(rate);
  if (speed > 0.0f) {
    const float c = cos(speed * dt / 2);
    const float s = sin(speed * dt / 2) / speed;
    const float w = qw * c - (qx * rate.x + qy * rate.y + qz * rate.z) * s;
    const float x = qx * c + (qw * rate.x + qy * rate.z - qz * rate.y) * s;
    const float y = qy * c + (qw * rate.y - qx * rate.z + qz * rate.x) * s;
    const float z = qz * c + (qw * rate.z + qx * rate.y - qy * rate.x) * s;
    const float length = sqrt(w * w + x * x + y * y + z * z);
    qw = w / length;
    qx = x / length;
    qy = y / length;
    qz = z / length;
  }
  updateAngles();
}

// Upward acceleration with gravity removed, m/s^2.
float verticalAcceleration()
{
  return -toEarth(accel).z - GRAVITY;
}

// ------------------- ALTITUDE (your Kalman filter) -------------------

State predictState(const State& current, float acceleration, float dt)
{
  State predicted;
  predicted.x = current.x + current.velocity * dt
                + 0.5f * acceleration * dt * dt;
  predicted.velocity = current.velocity + acceleration * dt;
  return predicted;
}

Covariance predictCovariance(const Covariance& current, float dt)
{
  // P = A P A^T + Q, with A = [[1, dt], [0, 1]].
  const float q = accelerationError * accelerationError;

  Covariance predicted;
  predicted.xx = current.xx + dt * current.vx
                 + dt * current.xv + dt * dt * current.vv
                 + 0.25f * dt * dt * dt * dt * q;
  predicted.xv = current.xv + dt * current.vv + 0.5f * dt * dt * dt * q;
  predicted.vx = current.vx + dt * current.vv + 0.5f * dt * dt * dt * q;
  predicted.vv = current.vv + dt * dt * q;
  return predicted;
}

// The BMP180 only measures height, so H = [1, 0] and K has two values.
void updateKalman(State& estimated, Covariance& p, float measuredAltitude)
{
  const float r = altitudeObservationError * altitudeObservationError;
  const float s = p.xx + r;
  const float kx = p.xx / s;
  const float kv = p.vx / s;

  const float residual = measuredAltitude - estimated.x;
  estimated.x += kx * residual;
  estimated.velocity += kv * residual;

  // Joseph covariance update: (I-KH)P(I-KH)^T + KRK^T,
  // with I-KH = [[a, 0], [c, 1]].
  const float a = 1.0f - kx;
  const float c = -kv;
  const float pvx = c * p.xx + p.vx;
  const float pvv = c * p.xv + p.vv;

  p.xx = a * p.xx * a + kx * kx * r;
  p.xv = a * pvx + kx * kv * r;
  p.vx = p.xv;
  p.vv = pvx * c + pvv + kv * kv * r;
}

// Rejects pressures the BMP180 cannot measure, and sudden jumps such as a
// parachute charge. A jump that lasts 50 readings (about 2 s) is believed.
bool plausible(float pressure, float measuredAltitude)
{
  if (pressure < 30000.0f || pressure > 110000.0f) {
    return false;
  }
  if (fabs(measuredAltitude - state.x) < MAX_ALTITUDE_JUMP) {
    rejectedReadings = 0;
    return true;
  }
  if (rejectedReadings < 50) {
    rejectedReadings++;
    return false;
  }
  return true;
}

// ------------------------------ OUTPUT -------------------------------

// Opens the first unused name: ROCKET00.CSV, ROCKET01.CSV, ...
void startLog()
{
  char name[] = "ROCKET00.CSV";
  const byte digits = 6;  // position of the number in the name

  if (!SD.begin(SD_PIN)) {
    return;
  }
  for (byte i = 0; i < 100; i++) {
    name[digits] = '0' + i / 10;
    name[digits + 1] = '0' + i % 10;
    if (!SD.exists(name)) {
      logFile = SD.open(name, FILE_WRITE);
      logFile.println(F("time_ms,roll_deg,pitch_deg,heading_deg,"
                        "altitude_m,climb_m_s,flags"));
      return;
    }
  }
}

// Returns false if the line could not be written.
bool writeData(Print& out)
{
  out.print(millis());
  out.print(',');
  out.print(roll);
  out.print(',');
  out.print(pitch);
  out.print(',');
  out.print(heading < 0.0f ? heading + 360.0f : heading);
  out.print(',');
  out.print(state.x);
  out.print(',');
  out.print(state.velocity);
  out.print(',');
  return out.println(flags) > 0;
}

// ------------------------------- MAIN --------------------------------

void stopWithError(const __FlashStringHelper* message)
{
  Serial.println(message);
  while (true) {
  }
}

void setup()
{
  Serial.begin(115200);
  Serial.println(F("VERSION,3 ROCKET"));
  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);  // a loose wire must not freeze the Uno

  if (!setupImu()) {
    stopWithError(F("ERROR,MPU9250 not found"));
  }
  if (!setupBarometer()) {
    stopWithError(F("ERROR,BMP180 not found"));
  }
  compassFound = setupCompass();
  startLog();
  calibrateImu();
  calibrateGround();
  startAttitude();
  lastLoop = micros();
}

void loop()
{
  if (Serial.read() == 'm') {
    calibrateCompass();
  }

  const unsigned long now = micros();
  if (now - lastLoop < LOOP_MICROS) {
    return;
  }
  const float dt = (now - lastLoop) * 0.000001f;
  lastLoop = now;

  float acceleration = 0.0f;
  if (imuLost) {
    imuLost = !configureImu();
  }
  if (!imuLost && readImu()) {
    updateAttitude(dt);
    acceleration = verticalAcceleration();
  } else {
    imuLost = true;
    flags |= FLAG_IMU;
  }

  state = predictState(state, acceleration, dt);
  covariance = predictCovariance(covariance, dt);
  float pressure;
  if (readBarometer(pressure)) {
    const float measured = pressureToAltitude(pressure);
    if (plausible(pressure, measured)) {
      updateKalman(state, covariance, measured);
    } else {
      flags |= FLAG_BAROMETER;
    }
  }

  loopCount++;
  if (loopCount % 5 == 0) {  // 20 times per second
    if (!logFile) {
      flags |= FLAG_SD;
    }
    Serial.print(F("ADI,"));
    writeData(Serial);
    if (logFile) {
      if (!writeData(logFile) || logFile.getWriteError()) {
        logFile.close();
      }
    }
    flags = 0;
  }
  if (loopCount == 100) {  // once per second
    loopCount = 0;
    if (logFile) {
      logFile.flush();  // so a power cut loses at most 1 second
    }
  }
}
