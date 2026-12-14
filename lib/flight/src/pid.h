#pragma once
// PID tanpa ketergantungan Arduino: bisa diuji di PC.
#include <algorithm>

namespace flight {

struct PidGains {
  float kp = 0.0f;
  float ki = 0.0f;
  float kd = 0.0f;
  float iLimit = 0.0f;     // batas mutlak integrator (anti wind-up)
  float outLimit = 0.0f;   // batas mutlak output
  float dCutoffHz = 0.0f;  // low-pass D-term, 0 = tanpa filter
};

class Pid {
 public:
  constexpr explicit Pid(const PidGains& g = {}) : g_(g) {}

  void setGains(const PidGains& g) { g_ = g; }
  const PidGains& gains() const { return g_; }

  void reset() {
    integ_ = 0.0f;
    prevMeas_ = 0.0f;
    dFilt_ = 0.0f;
    first_ = true;
  }

  // D dihitung dari pengukuran (bukan error) supaya tidak ada lonjakan saat setpoint berubah.
  float update(float setpoint, float measurement, float dt) {
    if (dt <= 0.0f) return 0.0f;

    const float err = setpoint - measurement;
    const float p = g_.kp * err;

    integ_ = std::clamp(integ_ + g_.ki * err * dt, -g_.iLimit, g_.iLimit);

    float dRaw = 0.0f;
    if (!first_) dRaw = -(measurement - prevMeas_) / dt;
    first_ = false;
    prevMeas_ = measurement;

    if (g_.dCutoffHz > 0.0f) {
      const float rc = 1.0f / (2.0f * 3.14159265f * g_.dCutoffHz);
      dFilt_ += (dt / (rc + dt)) * (dRaw - dFilt_);
    } else {
      dFilt_ = dRaw;
    }

    return std::clamp(p + integ_ + g_.kd * dFilt_, -g_.outLimit, g_.outLimit);
  }

  float integrator() const { return integ_; }

 private:
  PidGains g_;
  float integ_ = 0.0f;
  float prevMeas_ = 0.0f;
  float dFilt_ = 0.0f;
  bool first_ = true;
};

}  // namespace flight
