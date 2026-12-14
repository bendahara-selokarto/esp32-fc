#include "imu_mpu6050.h"

#include <algorithm>

#include "config.h"

namespace {
constexpr uint8_t REG_SMPLRT_DIV = 0x19;
constexpr uint8_t REG_CONFIG = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t REG_WHO_AM_I = 0x75;

constexpr float GYRO_LSB_PER_DPS = 16.4f;  // rentang +-2000 dps
constexpr float ACC_LSB_PER_G = 4096.0f;   // rentang +-8 g

void toBody(const float chip[3], float body[3]) {
  for (int i = 0; i < 3; ++i) body[i] = cfg::IMU_AXIS_SIGN[i] * chip[cfg::IMU_AXIS_IDX[i]];
}
}  // namespace

bool Mpu6050::writeReg(uint8_t reg, uint8_t val) {
  wire_->beginTransmission(addr_);
  wire_->write(reg);
  wire_->write(val);
  return wire_->endTransmission() == 0;
}

bool Mpu6050::readRegs(uint8_t reg, uint8_t* buf, size_t len) {
  wire_->beginTransmission(addr_);
  wire_->write(reg);
  if (wire_->endTransmission(false) != 0) return false;
  if (wire_->requestFrom(addr_, static_cast<uint8_t>(len)) != len) return false;
  for (size_t i = 0; i < len; ++i) buf[i] = wire_->read();
  return true;
}

bool Mpu6050::begin(TwoWire& wire, uint8_t addr) {
  wire_ = &wire;
  addr_ = addr;

  uint8_t who = 0;
  if (!readRegs(REG_WHO_AM_I, &who, 1)) {
    Serial.println("[IMU] tidak merespon di I2C, cek kabel SDA/SCL/VCC");
    return false;
  }
  // MPU6050 asli = 0x68; banyak modul klon/MPU6500 mengembalikan nilai lain.
  if (who != 0x68) Serial.printf("[IMU] WHO_AM_I = 0x%02X (bukan 0x68, mungkin klon)\n", who);

  if (!writeReg(REG_PWR_MGMT_1, 0x80)) return false;  // reset
  delay(100);
  bool ok = writeReg(REG_PWR_MGMT_1, 0x01);  // bangun, clock dari PLL gyro X
  delay(10);
  ok &= writeReg(REG_SMPLRT_DIV, 0x00);
  ok &= writeReg(REG_CONFIG, 0x02);        // DLPF ~94/98 Hz
  ok &= writeReg(REG_GYRO_CONFIG, 0x18);   // +-2000 dps
  ok &= writeReg(REG_ACCEL_CONFIG, 0x10);  // +-8 g
  if (!ok) Serial.println("[IMU] gagal menulis konfigurasi");
  return ok;
}

bool Mpu6050::readRaw(float gyroDps[3], float accG[3]) {
  uint8_t b[14];
  if (!readRegs(REG_ACCEL_XOUT_H, b, sizeof(b))) return false;
  auto s16 = [&](int i) { return static_cast<int16_t>((b[i] << 8) | b[i + 1]); };

  const float accChip[3] = {s16(0) / ACC_LSB_PER_G, s16(2) / ACC_LSB_PER_G, s16(4) / ACC_LSB_PER_G};
  const float gyroChip[3] = {s16(8) / GYRO_LSB_PER_DPS, s16(10) / GYRO_LSB_PER_DPS,
                             s16(12) / GYRO_LSB_PER_DPS};
  toBody(accChip, accG);
  toBody(gyroChip, gyroDps);
  return true;
}

bool Mpu6050::calibrateGyro(int samples) {
  float sum[3] = {0, 0, 0};
  float lo[3] = {1e9f, 1e9f, 1e9f};
  float hi[3] = {-1e9f, -1e9f, -1e9f};
  float g[3], a[3];

  for (int n = 0; n < samples; ++n) {
    if (!readRaw(g, a)) return false;
    for (int i = 0; i < 3; ++i) {
      sum[i] += g[i];
      lo[i] = std::min(lo[i], g[i]);
      hi[i] = std::max(hi[i], g[i]);
    }
    delay(2);
  }
  for (int i = 0; i < 3; ++i) {
    if (hi[i] - lo[i] > 10.0f) {
      Serial.println("[IMU] kalibrasi gagal: drone bergerak, letakkan diam lalu ulangi");
      return false;
    }
  }
  for (int i = 0; i < 3; ++i) gyroBias_[i] = sum[i] / samples;
  calibrated_ = true;
  Serial.printf("[IMU] bias gyro: %.2f %.2f %.2f dps\n", gyroBias_[0], gyroBias_[1], gyroBias_[2]);
  return true;
}

bool Mpu6050::read(ImuSample& out) {
  if (!readRaw(out.gyroDps, out.accG)) return false;
  for (int i = 0; i < 3; ++i) out.gyroDps[i] -= gyroBias_[i];
  return true;
}
