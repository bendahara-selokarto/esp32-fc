#pragma once
#include <Arduino.h>
#include <Wire.h>

struct ImuSample {
  float gyroDps[3];  // sumbu badan FRD, derajat/detik, bias sudah dikurangi
  float accG[3];     // sumbu badan FRD, satuan g
};

class Mpu6050 {
 public:
  bool begin(TwoWire& wire, uint8_t addr);
  // Drone harus diam. Gagal jika terdeteksi gerakan.
  bool calibrateGyro(int samples = 500);
  bool read(ImuSample& out);
  bool calibrated() const { return calibrated_; }

 private:
  bool writeReg(uint8_t reg, uint8_t val);
  bool readRegs(uint8_t reg, uint8_t* buf, size_t len);
  bool readRaw(float gyroDps[3], float accG[3]);

  TwoWire* wire_ = nullptr;
  uint8_t addr_ = 0x68;
  float gyroBias_[3] = {0, 0, 0};
  bool calibrated_ = false;
};
