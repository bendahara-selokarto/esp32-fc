// Flight controller belajar berbasis ESP32 + MPU6050.
// Mode terbang: ANGLE (self-level) untuk roll/pitch, RATE untuk yaw.
//
// Alur tiap siklus (250 Hz):
//   baca IMU -> estimasi sudut -> baca RC -> logika arm/failsafe
//   -> PID sudut (P) -> PID rate -> mixer -> ESC
//
// UJI SELALU TANPA PROPELLER sampai arah koreksi motor terbukti benar.

#include <Arduino.h>
#include <Wire.h>

#include <algorithm>
#include <cmath>
#include <cstring>

#include "attitude.h"
#include "config.h"
#include "imu_mpu6050.h"
#include "mixer.h"
#include "motors.h"
#include "pid.h"
#include "rc_ppm.h"

namespace {

Mpu6050 imu;
RcPpm rc;
Motors motors;
flight::ComplementaryFilter att(cfg::ATT_TAU_S);
flight::Pid pidRoll(cfg::PID_RATE_RP);
flight::Pid pidPitch(cfg::PID_RATE_RP);
flight::Pid pidYaw(cfg::PID_RATE_YAW);

enum class State { Disarmed, Armed, Error };
State state = State::Disarmed;

ImuSample imuS{};
bool imuOk = false;
int imuFailCount = 0;

RcFrame rcF{};
bool rcOk = false;
bool armSwitchPrev = true;  // anggap "naik" saat boot supaya harus diturunkan dulu

bool telemetryOn = false;
int testMotor = -1;
uint16_t testUs = 0;
uint32_t testUntilMs = 0;

uint32_t nextTickUs = 0;
uint32_t lastTickUs = 0;
uint32_t maxLoopUs = 0;
uint32_t overruns = 0;
uint32_t tickCount = 0;

float rateOut[3] = {0, 0, 0};

// ---------------------------------------------------------------- helper

float stickCentered(uint16_t us) {
  int v = static_cast<int>(us) - 1500;
  if (v >= -cfg::RC_DEADBAND_US && v <= cfg::RC_DEADBAND_US) return 0.0f;
  v += (v > 0) ? -cfg::RC_DEADBAND_US : cfg::RC_DEADBAND_US;
  return std::clamp(v / (500.0f - cfg::RC_DEADBAND_US), -1.0f, 1.0f);
}

float stickThrottle(uint16_t us) { return std::clamp((static_cast<int>(us) - 1000) / 1000.0f, 0.0f, 1.0f); }

void resetPids() {
  pidRoll.reset();
  pidPitch.reset();
  pidYaw.reset();
  rateOut[0] = rateOut[1] = rateOut[2] = 0.0f;
}

void disarm(const char* reason) {
  if (state == State::Armed) Serial.printf("[FC] DISARM: %s\n", reason);
  if (state != State::Error) state = State::Disarmed;
  motors.stopAll();
  resetPids();
}

// Mengembalikan nullptr jika boleh arm, atau alasan penolakan.
const char* armBlocker() {
  if (!imuOk || !imu.calibrated()) return "IMU belum siap";
  if (!rcOk) return "tidak ada sinyal RC";
  if (stickThrottle(rcF.ch[cfg::RC_CH_THROTTLE]) > cfg::THROTTLE_ACTIVE) return "throttle belum di bawah";
  if (std::fabs(att.roll()) > cfg::ARM_MAX_TILT_DEG || std::fabs(att.pitch()) > cfg::ARM_MAX_TILT_DEG)
    return "drone miring";
  if (testMotor >= 0) return "uji motor sedang berjalan";
  return nullptr;
}

// ---------------------------------------------------------------- serial

void printHelp() {
  Serial.println(
      "Perintah:\n"
      "  k          kill / disarm segera\n"
      "  t          telemetri on/off (10 Hz)\n"
      "  rc         tampilkan kanal RC\n"
      "  cal        kalibrasi ulang gyro (disarmed, drone diam)\n"
      "  m N US     uji motor N (0-3) pada US mikrodetik selama 2 detik, TANPA PROPELLER\n"
      "  stat       status loop\n");
}

void handleCommand(char* line) {
  if (!strcmp(line, "k")) {
    disarm("perintah serial");
    testMotor = -1;
    Serial.println("[FC] kill");
  } else if (!strcmp(line, "t")) {
    telemetryOn = !telemetryOn;
  } else if (!strcmp(line, "rc")) {
    Serial.printf("RC ok=%d n=%u umur=%lums:", rcOk, rcF.count, static_cast<unsigned long>(rcF.ageMs));
    for (int i = 0; i < RcFrame::kMaxCh; ++i) Serial.printf(" %u", rcF.ch[i]);
    Serial.println();
  } else if (!strcmp(line, "cal")) {
    if (state != State::Disarmed) {
      Serial.println("[FC] hanya bisa saat disarmed");
      return;
    }
    if (imu.calibrateGyro()) att.reset();
  } else if (!strcmp(line, "stat")) {
    Serial.printf("loop max=%luus overrun=%lu periode=%luus\n", static_cast<unsigned long>(maxLoopUs),
                  static_cast<unsigned long>(overruns), static_cast<unsigned long>(cfg::LOOP_PERIOD_US));
    maxLoopUs = 0;
  } else if (line[0] == 'm' && line[1] == ' ') {
    int n = -1, us = 0;
    if (sscanf(line + 2, "%d %d", &n, &us) != 2 || n < 0 || n > 3) {
      Serial.println("format: m N US   contoh: m 0 1150");
      return;
    }
    if (state != State::Disarmed || (rcOk && rcF.ch[cfg::RC_CH_ARM] > cfg::RC_ARM_LOW_US)) {
      Serial.println("[FC] uji motor hanya saat disarmed dan saklar arm OFF");
      return;
    }
    testMotor = n;
    testUs = static_cast<uint16_t>(std::clamp(us, static_cast<int>(cfg::MOTOR_STOP_US),
                                              static_cast<int>(cfg::MOTOR_TEST_MAX_US)));
    testUntilMs = millis() + 2000;
    Serial.printf("[FC] motor %d -> %uus selama 2 detik\n", n, testUs);
  } else if (line[0] != '\0') {
    printHelp();
  }
}

void pollSerial() {
  static char buf[48];
  static size_t len = 0;
  while (Serial.available()) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r') continue;
    if (c == '\n') {
      buf[len] = '\0';
      handleCommand(buf);
      len = 0;
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
}

// ---------------------------------------------------------------- loop kontrol

void controlStep(float dt) {
  // 1. IMU + estimasi sudut
  if (imu.read(imuS)) {
    imuFailCount = 0;
    imuOk = true;
    att.update(imuS.gyroDps, imuS.accG, dt);
  } else if (++imuFailCount > 10) {
    imuOk = false;
    disarm("IMU gagal dibaca");
  }

  // 2. RC + failsafe
  rcOk = rc.read(rcF) && rcF.ageMs < cfg::RC_TIMEOUT_MS && rcF.count > cfg::RC_CH_ARM;
  const bool armSwitch = rcOk && rcF.ch[cfg::RC_CH_ARM] > cfg::RC_ARM_HIGH_US;
  const bool armSwitchLow = rcOk && rcF.ch[cfg::RC_CH_ARM] < cfg::RC_ARM_LOW_US;

  if (state == State::Armed) {
    if (!rcOk) disarm("failsafe: sinyal RC hilang");
    else if (armSwitchLow) disarm("saklar arm");
    else if (std::fabs(att.roll()) > cfg::CRASH_TILT_DEG || std::fabs(att.pitch()) > cfg::CRASH_TILT_DEG)
      disarm("terlalu miring / jatuh");
  } else if (state == State::Disarmed && armSwitch && !armSwitchPrev) {
    // Arm hanya pada transisi saklar OFF -> ON.
    const char* why = armBlocker();
    if (!why) {
      resetPids();
      state = State::Armed;
      Serial.println("[FC] ARMED");
    } else {
      Serial.printf("[FC] tidak bisa arm: %s\n", why);
    }
  }
  if (rcOk) armSwitchPrev = armSwitch;

  // 3. Output
  if (state != State::Armed) {
    if (testMotor >= 0 && static_cast<int32_t>(millis() - testUntilMs) < 0 && !armSwitch) {
      for (int i = 0; i < 4; ++i) motors.writeUs(i, i == testMotor ? testUs : cfg::MOTOR_STOP_US);
    } else {
      testMotor = -1;
      motors.stopAll();
    }
    return;
  }

  const float thr = stickThrottle(rcF.ch[cfg::RC_CH_THROTTLE]);
  if (thr < cfg::THROTTLE_ACTIVE) {
    // Di darat: motor idle, integrator tidak boleh menumpuk.
    resetPids();
    const float idle[4] = {0, 0, 0, 0};
    motors.writeNormalized(idle);
    return;
  }

  // Loop luar (sudut -> setpoint rate). Stik pitch maju = hidung turun = pitch negatif.
  const float rollSp = stickCentered(rcF.ch[cfg::RC_CH_ROLL]) * cfg::MAX_ANGLE_DEG;
  const float pitchSp = -stickCentered(rcF.ch[cfg::RC_CH_PITCH]) * cfg::MAX_ANGLE_DEG;
  const float rollRateSp =
      std::clamp(cfg::ANGLE_KP * (rollSp - att.roll()), -cfg::MAX_RATE_RP_DPS, cfg::MAX_RATE_RP_DPS);
  const float pitchRateSp =
      std::clamp(cfg::ANGLE_KP * (pitchSp - att.pitch()), -cfg::MAX_RATE_RP_DPS, cfg::MAX_RATE_RP_DPS);
  const float yawRateSp = stickCentered(rcF.ch[cfg::RC_CH_YAW]) * cfg::MAX_YAW_RATE_DPS;

  // Loop dalam (rate -> koreksi motor)
  rateOut[0] = pidRoll.update(rollRateSp, imuS.gyroDps[0], dt);
  rateOut[1] = pidPitch.update(pitchRateSp, imuS.gyroDps[1], dt);
  rateOut[2] = pidYaw.update(yawRateSp, imuS.gyroDps[2], dt);

  float out[4];
  flight::mixQuadX(thr, rateOut[0], rateOut[1], rateOut[2], out);
  motors.writeNormalized(out);
}

void telemetry() {
  Serial.printf("%s r=%6.1f p=%6.1f gz=%6.1f | out %5.3f %5.3f %5.3f | M %u %u %u %u\n",
                state == State::Armed ? "ARM" : "dis", att.roll(), att.pitch(), imuS.gyroDps[2], rateOut[0],
                rateOut[1], rateOut[2], motors.lastUs(0), motors.lastUs(1), motors.lastUs(2), motors.lastUs(3));
}

void updateLed() {
  const uint32_t ms = millis();
  bool on = false;
  switch (state) {
    case State::Armed: on = true; break;
    case State::Disarmed: on = (ms / 500) % 2; break;
    case State::Error: on = (ms / 100) % 2; break;
  }
  digitalWrite(cfg::PIN_LED, on);
}

}  // namespace

void setup() {
  // ESC harus segera menerima sinyal "stop" agar tidak masuk mode kalibrasi.
  motors.begin();
  pinMode(cfg::PIN_LED, OUTPUT);

  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== ESP32 FC (belajar) ===  LEPAS PROPELLER saat uji di meja!");

  Wire.begin(cfg::PIN_SDA, cfg::PIN_SCL, 400000);
  Wire.setTimeOut(5);

  if (!imu.begin(Wire, cfg::IMU_I2C_ADDR)) {
    state = State::Error;
  } else {
    // Ulangi kalibrasi sampai drone diam.
    for (int attempt = 0; attempt < 10 && !imu.calibrateGyro(); ++attempt) delay(500);
    imuOk = imu.calibrated();
    if (!imuOk) state = State::Error;
  }

  rc.begin(cfg::PIN_PPM);
  printHelp();

  nextTickUs = lastTickUs = micros();
}

void loop() {
  pollSerial();
  updateLed();

  const uint32_t now = micros();
  if (static_cast<int32_t>(now - nextTickUs) < 0) return;  // belum waktunya

  if (static_cast<int32_t>(now - nextTickUs) > static_cast<int32_t>(cfg::LOOP_PERIOD_US)) {
    ++overruns;
    nextTickUs = now;
  }
  nextTickUs += cfg::LOOP_PERIOD_US;

  // dt dibatasi supaya gangguan sesaat tidak membuat PID melonjak.
  constexpr float nominal = cfg::LOOP_PERIOD_US * 1e-6f;
  const float dt = std::clamp((now - lastTickUs) * 1e-6f, 0.5f * nominal, 2.0f * nominal);
  lastTickUs = now;

  if (state == State::Error) {
    motors.stopAll();
  } else {
    controlStep(dt);
  }

  if (telemetryOn && ++tickCount % (cfg::LOOP_HZ / 10) == 0) telemetry();

  maxLoopUs = std::max<uint32_t>(maxLoopUs, micros() - now);
}
