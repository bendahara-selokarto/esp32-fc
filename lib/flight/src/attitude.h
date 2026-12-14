#pragma once
// Estimasi sudut roll/pitch dengan complementary filter.
// Konvensi sumbu badan FRD: x depan, y kanan, z bawah.
//   roll  positif = sayap kanan turun
//   pitch positif = hidung naik
// Yaw tidak diestimasi (perlu magnetometer); yaw dikendalikan dalam mode rate.
#include <cmath>

namespace flight {

class ComplementaryFilter {
 public:
  explicit ComplementaryFilter(float tauS = 0.5f) : tau_(tauS) {}

  void reset() { init_ = false; roll_ = pitch_ = 0.0f; }

  // gyroDps: derajat/detik, accG: satuan g, keduanya di sumbu FRD.
  void update(const float gyroDps[3], const float accG[3], float dt) {
    const float ax = accG[0], ay = accG[1], az = accG[2];
    const float accRoll = std::atan2(-ay, -az) * kRadToDeg;
    const float accPitch = std::atan2(ax, std::sqrt(ay * ay + az * az)) * kRadToDeg;

    if (!init_) {
      roll_ = accRoll;
      pitch_ = accPitch;
      init_ = true;
      return;
    }

    // Integrasi gyro (pendekatan sudut kecil, cukup untuk mode angle).
    roll_ += gyroDps[0] * dt;
    pitch_ += gyroDps[1] * dt;

    // Koreksi accelerometer hanya jika percepatan mendekati 1 g (tidak sedang bermanuver keras).
    const float norm = std::sqrt(ax * ax + ay * ay + az * az);
    if (std::fabs(norm - 1.0f) < 0.25f) {
      const float a = dt / (tau_ + dt);
      roll_ += a * (accRoll - roll_);
      pitch_ += a * (accPitch - pitch_);
    }
  }

  float roll() const { return roll_; }
  float pitch() const { return pitch_; }

 private:
  static constexpr float kRadToDeg = 57.2957795f;
  float tau_;
  float roll_ = 0.0f;
  float pitch_ = 0.0f;
  bool init_ = false;
};

}  // namespace flight
