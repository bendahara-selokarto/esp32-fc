#pragma once
#include <Arduino.h>

// Output PWM ke 4 ESC memakai periferal LEDC ESP32.
class Motors {
 public:
  void begin();
  void writeUs(int idx, uint16_t us);
  void stopAll();
  // n[i] 0..1 dipetakan ke MOTOR_IDLE_US..MOTOR_MAX_US
  void writeNormalized(const float n[4]);
  uint16_t lastUs(int idx) const { return last_[idx]; }

 private:
  uint16_t last_[4] = {0, 0, 0, 0};
};
