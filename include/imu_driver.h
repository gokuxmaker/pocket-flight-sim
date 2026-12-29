#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// =============================================================================
// Auto-Detecting Built-in I2C Gyro / IMU Driver
// Supports:
//   - QMI8658 (0x6B / 0x6A, WHO_AM_I reg 0x00 == 0x05)
//   - LSM6DS3 / LSM6DSO / LSM6DS3TR-C (0x6A / 0x6B, reg 0x0F == 0x69/0x6A/0x6C)
//   - MPU6050 / MPU6500 / ICM20600 (0x68 / 0x69, reg 0x75 ==
//   0x68/0x70/0x71/0x98)
// Runs a fast complementary filter so tilting the device smoothly steers
// pitch & roll with zero drift!
// =============================================================================
enum class ImuType : uint8_t { NONE = 0, QMI8658, LSM6DS, MPU6050 };

class PocketIMU {
  // Rotate IMU axes to match landscape display orientation (0, 90, 180, 270)
  static constexpr int IMU_ROT_DEG = 0;

  ImuType _type = ImuType::NONE;
  uint8_t _addr = 0;

  // Filtered tilt angles (radians) and normalized gravity baseline
  float _pitch = 0.0f;
  float _roll = 0.0f;

  // User zero-calibration baseline (works flat, angled, or upright!)
  float _zeroAx = 0.0f;
  float _zeroAy = 0.0f;
  float _zeroAz = 1.0f;
  float _zeroPitch = 0.0f;
  float _zeroRoll = 0.0f;

  // Smooth filtered normalized gravity vector (immune to atan2 gimbal wrap)
  float _gxFilt = 0.0f;
  float _gyFilt = 0.0f;
  float _gzFilt = 1.0f;

  bool writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(_addr);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
  }

  bool readRegs(uint8_t reg, uint8_t *buf, uint8_t len) {
    Wire.beginTransmission(_addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0)
      return false;
    if (Wire.requestFrom(_addr, len) < len)
      return false;
    for (uint8_t i = 0; i < len; i++)
      buf[i] = Wire.read();
    return true;
  }

  uint8_t readReg(uint8_t reg) {
    uint8_t v = 0;
    return readRegs(reg, &v, 1) ? v : 0;
  }

  bool tryProbe(uint8_t addr, uint8_t whoReg, const uint8_t *validIds,
                size_t nIds) {
    _addr = addr;
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() != 0)
      return false;
    uint8_t id = readReg(whoReg);
    for (size_t i = 0; i < nIds; i++) {
      if (id == validIds[i])
        return true;
    }
    return false;
  }

  bool readRaw(float &ax, float &ay, float &az, float &gx, float &gy,
               float &gz) {
    uint8_t buf[14];
    bool ok = false;
    if (_type == ImuType::QMI8658) {
      // AX_L..GZ_H contiguous starting at 0x35 (12 bytes, little-endian)
      if (!readRegs(0x35, buf, 12))
        return false;
      int16_t rawAx = (int16_t)(buf[0] | (buf[1] << 8));
      int16_t rawAy = (int16_t)(buf[2] | (buf[3] << 8));
      int16_t rawAz = (int16_t)(buf[4] | (buf[5] << 8));
      int16_t rawGx = (int16_t)(buf[6] | (buf[7] << 8));
      int16_t rawGy = (int16_t)(buf[8] | (buf[9] << 8));
      int16_t rawGz = (int16_t)(buf[10] | (buf[11] << 8));
      ax = rawAx / 8192.0f; // ±4g
      ay = rawAy / 8192.0f;
      az = rawAz / 8192.0f;
      gx = (rawGx / 64.0f) * (PI / 180.0f); // ±512 dps -> rad/s
      gy = (rawGy / 64.0f) * (PI / 180.0f);
      gz = (rawGz / 64.0f) * (PI / 180.0f);
      ok = true;
    } else if (_type == ImuType::LSM6DS) {
      // OUTX_L_G..OUTZ_H_XL starting at 0x22 (12 bytes, little-endian)
      if (!readRegs(0x22, buf, 12))
        return false;
      int16_t rawGx = (int16_t)(buf[0] | (buf[1] << 8));
      int16_t rawGy = (int16_t)(buf[2] | (buf[3] << 8));
      int16_t rawGz = (int16_t)(buf[4] | (buf[5] << 8));
      int16_t rawAx = (int16_t)(buf[6] | (buf[7] << 8));
      int16_t rawAy = (int16_t)(buf[8] | (buf[9] << 8));
      int16_t rawAz = (int16_t)(buf[10] | (buf[11] << 8));
      ax = rawAx / 8192.0f; // ±4g
      ay = rawAy / 8192.0f;
      az = rawAz / 8192.0f;
      gx = (rawGx * 0.0175f) * (PI / 180.0f); // ±500 dps -> rad/s
      gy = (rawGy * 0.0175f) * (PI / 180.0f);
      gz = (rawGz * 0.0175f) * (PI / 180.0f);
      ok = true;
    } else if (_type == ImuType::MPU6050) {
      // ACCEL_XOUT_H..GYRO_ZOUT_L starting at 0x3B (14 bytes, big-endian)
      if (!readRegs(0x3B, buf, 14))
        return false;
      int16_t rawAx = (int16_t)((buf[0] << 8) | buf[1]);
      int16_t rawAy = (int16_t)((buf[2] << 8) | buf[3]);
      int16_t rawAz = (int16_t)((buf[4] << 8) | buf[5]);
      int16_t rawGx = (int16_t)((buf[8] << 8) | buf[9]);
      int16_t rawGy = (int16_t)((buf[10] << 8) | buf[11]);
      int16_t rawGz = (int16_t)((buf[12] << 8) | buf[13]);
      ax = rawAx / 8192.0f; // ±4g
      ay = rawAy / 8192.0f;
      az = rawAz / 8192.0f;
      gx = (rawGx / 65.5f) * (PI / 180.0f); // ±500 dps -> rad/s
      gy = (rawGy / 65.5f) * (PI / 180.0f);
      gz = (rawGz / 65.5f) * (PI / 180.0f);
      ok = true;
    }
    if (!ok)
      return false;

    // Apply 2D rotation in XY plane to align IMU with landscape screen
    if (IMU_ROT_DEG == 90) {
      float tax = ax, tgx = gx;
      ax = ay;
      ay = -tax;
      gx = gy;
      gy = -tgx;
    } else if (IMU_ROT_DEG == 180) {
      ax = -ax;
      ay = -ay;
      gx = -gx;
      gy = -gy;
    } else if (IMU_ROT_DEG == 270) {
      float tax = ax, tgx = gx;
      ax = -ay;
      ay = tax;
      gx = -gy;
      gy = tgx;
    }
    return true;
  }

public:
  bool begin() {
    // 1. Check QMI8658 (0x6B / 0x6A)
    const uint8_t qmiIds[] = {0x05};
    if (tryProbe(0x6B, 0x00, qmiIds, 1) || tryProbe(0x6A, 0x00, qmiIds, 1)) {
      _type = ImuType::QMI8658;
      writeReg(0x02, 0x60); // CTRL1: auto address increment
      writeReg(0x03, 0x15); // CTRL2: Accel ±4g, 250Hz
      writeReg(0x04, 0x55); // CTRL3: Gyro ±512 dps, 250Hz
      writeReg(0x08, 0x03); // CTRL7: Enable Accel + Gyro
      Serial.printf("[IMU] QMI8658 ready at 0x%02X\n", _addr);
      delay(20);
      calibrateZero();
      return true;
    }

    // 2. Check LSM6DS3 / LSM6DSO (0x6A / 0x6B)
    const uint8_t lsmIds[] = {0x69, 0x6A, 0x6C};
    if (tryProbe(0x6A, 0x0F, lsmIds, 3) || tryProbe(0x6B, 0x0F, lsmIds, 3)) {
      _type = ImuType::LSM6DS;
      writeReg(0x10, 0x48); // CTRL1_XL: 104Hz, ±4g
      writeReg(0x11, 0x44); // CTRL2_G:  104Hz, ±500 dps
      Serial.printf("[IMU] LSM6DS ready at 0x%02X\n", _addr);
      delay(20);
      calibrateZero();
      return true;
    }

    // 3. Check MPU6050 / MPU6500 / ICM20600 (0x68 / 0x69)
    const uint8_t mpuIds[] = {0x68, 0x70, 0x71, 0x98};
    if (tryProbe(0x68, 0x75, mpuIds, 4) || tryProbe(0x69, 0x75, mpuIds, 4)) {
      _type = ImuType::MPU6050;
      writeReg(0x6B, 0x00); // Wake up
      writeReg(0x1C, 0x08); // ±4g
      writeReg(0x1B, 0x08); // ±500 dps
      Serial.printf("[IMU] MPU6050/6500 ready at 0x%02X\n", _addr);
      delay(20);
      calibrateZero();
      return true;
    }

    // Scan bus for helpful diagnostics
    Serial.print("[IMU] No known IMU detected. I2C devices found:");
    for (uint8_t a = 1; a < 127; a++) {
      Wire.beginTransmission(a);
      if (Wire.endTransmission() == 0)
        Serial.printf(" 0x%02X", a);
    }
    Serial.println(
        "\n[IMU] Falling back to touch steering until IMU is connected.");
    _type = ImuType::NONE;
    return false;
  }

  bool isAvailable() const { return _type != ImuType::NONE; }

  const char *name() const {
    switch (_type) {
    case ImuType::QMI8658:
      return "QMI8658";
    case ImuType::LSM6DS:
      return "LSM6DS";
    case ImuType::MPU6050:
      return "MPU6050";
    default:
      return "TOUCH";
    }
  }

  void update(float dt) {
    if (_type == ImuType::NONE || dt <= 0.0f)
      return;
    float ax, ay, az, gx, gy, gz;
    if (!readRaw(ax, ay, az, gx, gy, gz))
      return;

    float mag = sqrtf(ax * ax + ay * ay + az * az);
    if (mag > 0.25f) {
      float nx = ax / mag;
      float ny = ay / mag;
      float nz = az / mag;
      // Ignore sharp hand-bump spikes > 1.35g so steering stays rock steady
      float baseK = (fabsf(mag - 1.0f) < 0.35f) ? 14.0f : 4.0f;
      const float k = constrain(dt * baseK, 0.08f, 0.50f);
      _gxFilt += (nx - _gxFilt) * k;
      _gyFilt += (ny - _gyFilt) * k;
      _gzFilt += (nz - _gzFilt) * k;
    }

    // Exact signed angular delta in XZ plane (works identically flat, 45°, or upright!)
    float curPitch = atan2f(_gxFilt, _gzFilt);
    float dp = curPitch - _zeroPitch;
    while (dp > PI)  dp -= TWO_PI;
    while (dp < -PI) dp += TWO_PI;

    // Exact bank angle delta relative to calibrated neutral hold
    float curRoll = atan2f(_gyFilt, sqrtf(_gxFilt * _gxFilt + _gzFilt * _gzFilt));
    float dr = curRoll - _zeroRoll;
    while (dr > PI)  dr -= TWO_PI;
    while (dr < -PI) dr += TWO_PI;

    _pitch = dp;
    _roll  = dr;
  }

  void calibrateZero() {
    if (_type == ImuType::NONE)
      return;
    float sumX = 0.0f, sumY = 0.0f, sumZ = 0.0f;
    int good = 0;
    for (int i = 0; i < 12; i++) {
      float ax, ay, az, gx, gy, gz;
      if (readRaw(ax, ay, az, gx, gy, gz)) {
        float mag = sqrtf(ax * ax + ay * ay + az * az);
        if (mag > 0.25f) {
          sumX += ax / mag;
          sumY += ay / mag;
          sumZ += az / mag;
          good++;
        }
      }
      delay(4);
    }
    if (good > 0) {
      _zeroAx = sumX / good;
      _zeroAy = sumY / good;
      _zeroAz = sumZ / good;
      _gxFilt = _zeroAx;
      _gyFilt = _zeroAy;
      _gzFilt = _zeroAz;
      _zeroPitch = atan2f(_zeroAx, _zeroAz);
      _zeroRoll  = atan2f(_zeroAy, sqrtf(_zeroAx * _zeroAx + _zeroAz * _zeroAz));
      _pitch = 0.0f;
      _roll  = 0.0f;
    }
  }

  // Returns normalized steering commands in [-1.0, +1.0] (radians-based, exact!)
  float getPitchCmd() const {
    float rel = _pitch; // Non-inverted push-up pitch control
    float dead = 0.045f; // ~2.5 deg deadzone
    if (fabsf(rel) < dead)
      return 0.0f;
    return constrain((rel - copysignf(dead, rel)) / 0.36f, -1.0f, 1.0f); // full climb at ~23 deg tilt
  }

  float getRollCmd() const {
    float rel = _roll;
    float dead = 0.045f; // ~2.5 deg deadzone
    if (fabsf(rel) < dead)
      return 0.0f;
    return constrain((rel - copysignf(dead, rel)) / 0.42f, -1.0f, 1.0f); // full bank at ~27 deg tilt
  }
};
