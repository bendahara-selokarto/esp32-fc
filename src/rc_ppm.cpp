#include "rc_ppm.h"

#include <esp_timer.h>

namespace {
portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

// Ditulis oleh ISR, dibaca di loop (dilindungi s_mux).
volatile uint16_t s_ch[RcFrame::kMaxCh];
volatile uint8_t s_count = 0;
volatile int64_t s_lastFrameUs = 0;
volatile bool s_haveFrame = false;

// Hanya dipakai di dalam ISR.
uint16_t s_work[RcFrame::kMaxCh];
int s_idx = -1;  // -1 = menunggu jeda sinkronisasi
int64_t s_lastEdgeUs = 0;

void IRAM_ATTR onPpmEdge() {
  const int64_t now = esp_timer_get_time();
  const int64_t width = now - s_lastEdgeUs;
  s_lastEdgeUs = now;

  if (width > 3000) {  // jeda sinkronisasi = akhir frame
    if (s_idx >= 4) {
      portENTER_CRITICAL_ISR(&s_mux);
      for (int i = 0; i < s_idx; ++i) s_ch[i] = s_work[i];
      s_count = static_cast<uint8_t>(s_idx);
      s_lastFrameUs = now;
      s_haveFrame = true;
      portEXIT_CRITICAL_ISR(&s_mux);
    }
    s_idx = 0;
    return;
  }
  if (s_idx < 0) return;
  if (width < 800 || width > 2200) {  // pulsa rusak: buang frame ini
    s_idx = -1;
    return;
  }
  if (s_idx < RcFrame::kMaxCh) s_work[s_idx++] = static_cast<uint16_t>(width);
}
}  // namespace

void RcPpm::begin(int pin) {
  pinMode(pin, INPUT);
  attachInterrupt(digitalPinToInterrupt(pin), onPpmEdge, RISING);
}

bool RcPpm::read(RcFrame& out) const {
  int64_t last;
  bool have;
  portENTER_CRITICAL(&s_mux);
  have = s_haveFrame;
  last = s_lastFrameUs;
  out.count = s_count;
  for (int i = 0; i < RcFrame::kMaxCh; ++i) out.ch[i] = s_ch[i];
  portEXIT_CRITICAL(&s_mux);

  if (!have) {
    out.ageMs = UINT32_MAX;
    return false;
  }
  out.ageMs = static_cast<uint32_t>((esp_timer_get_time() - last) / 1000);
  return true;
}
