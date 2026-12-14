#include "motors.h"

#include <algorithm>

#include "config.h"

namespace {
constexpr uint8_t PWM_BITS = 16;
constexpr uint32_t PWM_MAX = (1UL << PWM_BITS) - 1;
constexpr uint32_t PERIOD_US = 1000000UL / cfg::ESC_PWM_HZ;

uint32_t usToDuty(uint16_t us) { return static_cast<uint32_t>(us) * PWM_MAX / PERIOD_US; }
}  // namespace

void Motors::begin() {
  for (int i = 0; i < 4; ++i) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(cfg::PIN_MOTOR[i], cfg::ESC_PWM_HZ, PWM_BITS);
#else
    ledcSetup(i, cfg::ESC_PWM_HZ, PWM_BITS);
    ledcAttachPin(cfg::PIN_MOTOR[i], i);
#endif
  }
  stopAll();
}

void Motors::writeUs(int idx, uint16_t us) {
  if (idx < 0 || idx > 3) return;
  us = std::clamp(us, cfg::MOTOR_STOP_US, cfg::MOTOR_MAX_US);
  last_[idx] = us;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(cfg::PIN_MOTOR[idx], usToDuty(us));
#else
  ledcWrite(idx, usToDuty(us));
#endif
}

void Motors::stopAll() {
  for (int i = 0; i < 4; ++i) writeUs(i, cfg::MOTOR_STOP_US);
}

void Motors::writeNormalized(const float n[4]) {
  constexpr float span = cfg::MOTOR_MAX_US - cfg::MOTOR_IDLE_US;
  for (int i = 0; i < 4; ++i) {
    const float v = std::clamp(n[i], 0.0f, 1.0f);
    writeUs(i, static_cast<uint16_t>(cfg::MOTOR_IDLE_US + v * span + 0.5f));
  }
}
