#pragma once
// Mixer quadcopter X. Semua nilai ternormalisasi: throttle 0..1, roll/pitch/yaw kira-kira -1..1.
//
// Urutan motor (dilihat dari atas):
//   3 depan-kiri (CW)     1 depan-kanan (CCW)
//   2 belakang-kiri (CCW) 0 belakang-kanan (CW)
//
// roll  +  (kanan turun) -> motor kiri naik
// pitch +  (hidung naik) -> motor depan naik
// yaw   +  (hidung ke kanan) -> motor CCW naik (torsi reaksinya memutar badan searah jarum jam)
#include <algorithm>

namespace flight {

//                                    roll  pitch  yaw
inline constexpr float kQuadX[4][3] = {{-1.f, -1.f, -1.f},   // 0 belakang-kanan CW
                                       {-1.f, +1.f, +1.f},   // 1 depan-kanan CCW
                                       {+1.f, -1.f, +1.f},   // 2 belakang-kiri CCW
                                       {+1.f, +1.f, -1.f}};  // 3 depan-kiri CW

// Jika koreksi tidak muat di rentang 0..1, koreksi diperkecil lalu throttle digeser
// supaya kontrol sikap tetap diutamakan di atas throttle.
inline void mixQuadX(float throttle, float roll, float pitch, float yaw, float out[4]) {
  float d[4];
  float lo = 0.0f, hi = 0.0f;
  for (int i = 0; i < 4; ++i) {
    d[i] = roll * kQuadX[i][0] + pitch * kQuadX[i][1] + yaw * kQuadX[i][2];
    lo = (i == 0) ? d[i] : std::min(lo, d[i]);
    hi = (i == 0) ? d[i] : std::max(hi, d[i]);
  }

  const float range = hi - lo;
  const float scale = (range > 1.0f) ? 1.0f / range : 1.0f;
  lo *= scale;
  hi *= scale;

  float thr = std::clamp(throttle, 0.0f, 1.0f);
  if (thr + hi > 1.0f) thr = 1.0f - hi;
  if (thr + lo < 0.0f) thr = -lo;

  for (int i = 0; i < 4; ++i) out[i] = std::clamp(thr + d[i] * scale, 0.0f, 1.0f);
}

}  // namespace flight
