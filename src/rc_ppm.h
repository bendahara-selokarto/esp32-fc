#pragma once
#include <Arduino.h>

struct RcFrame {
  static constexpr int kMaxCh = 8;
  uint16_t ch[kMaxCh];  // lebar pulsa mikrodetik, ~1000..2000
  uint8_t count;        // jumlah kanal di frame terakhir
  uint32_t ageMs;       // umur frame terakhir; besar = sinyal hilang
};

// Pembaca sinyal PPM (satu kabel, semua kanal) dengan interrupt.
class RcPpm {
 public:
  void begin(int pin);
  // false jika belum pernah ada frame valid.
  bool read(RcFrame& out) const;
};
