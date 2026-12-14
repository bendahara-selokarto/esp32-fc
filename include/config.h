#pragma once
// Semua konstanta yang perlu disesuaikan dengan hardware dan tuning ada di sini.
#include <cstdint>
#include "pid.h"

namespace cfg {

// ---------------- Pin ESP32 ----------------
inline constexpr int PIN_SDA = 21;
inline constexpr int PIN_SCL = 22;
inline constexpr int PIN_PPM = 34;  // input-only, cocok untuk sinyal PPM receiver
inline constexpr int PIN_LED = 2;   // LED bawaan DevKit

// Urutan motor (dilihat dari atas, depan drone di atas):
//   3 depan-kiri (CW)    1 depan-kanan (CCW)
//   2 belakang-kiri (CCW) 0 belakang-kanan (CW)
// Hindari GPIO 0, 2, 5, 12, 14, 15: berbunyi/berpulsa saat boot.
inline constexpr int PIN_MOTOR[4] = {25, 26, 32, 33};

// ---------------- Timing ----------------
inline constexpr uint32_t LOOP_HZ = 250;
inline constexpr uint32_t LOOP_PERIOD_US = 1000000UL / LOOP_HZ;

// ---------------- ESC ----------------
// PWM standar 400 Hz (didukung ESC BLHeli_S/BLHeli_32 dan kebanyakan ESC SimonK).
inline constexpr uint32_t ESC_PWM_HZ = 400;
inline constexpr uint16_t MOTOR_STOP_US = 1000;  // motor mati
inline constexpr uint16_t MOTOR_IDLE_US = 1080;  // berputar pelan saat armed
inline constexpr uint16_t MOTOR_MAX_US = 2000;
inline constexpr uint16_t MOTOR_TEST_MAX_US = 1300;  // batas perintah uji motor via serial

// ---------------- IMU (MPU6050) ----------------
inline constexpr uint8_t IMU_I2C_ADDR = 0x68;  // 0x69 bila pin AD0 = HIGH
// Pemetaan sumbu chip -> sumbu badan FRD (x depan, y kanan, z bawah).
// Default: modul dipasang dengan panah X ke depan, Y ke kiri, komponen menghadap atas.
// body[i] = IMU_AXIS_SIGN[i] * chip[IMU_AXIS_IDX[i]]
inline constexpr int IMU_AXIS_IDX[3] = {0, 1, 2};
inline constexpr int IMU_AXIS_SIGN[3] = {+1, -1, -1};
inline constexpr float ATT_TAU_S = 0.5f;  // konstanta waktu complementary filter

// ---------------- RC (PPM) ----------------
// Urutan kanal AETR: 0 roll, 1 pitch, 2 throttle, 3 yaw, 4 saklar arm (AUX1)
inline constexpr int RC_CH_ROLL = 0;
inline constexpr int RC_CH_PITCH = 1;
inline constexpr int RC_CH_THROTTLE = 2;
inline constexpr int RC_CH_YAW = 3;
inline constexpr int RC_CH_ARM = 4;
inline constexpr int RC_DEADBAND_US = 10;
inline constexpr uint16_t RC_ARM_HIGH_US = 1700;
inline constexpr uint16_t RC_ARM_LOW_US = 1300;
inline constexpr uint32_t RC_TIMEOUT_MS = 250;  // tanpa frame selama ini -> failsafe

// ---------------- Batas terbang ----------------
inline constexpr float MAX_ANGLE_DEG = 30.0f;      // sudut maksimum mode angle
inline constexpr float MAX_RATE_RP_DPS = 200.0f;   // batas setpoint rate roll/pitch
inline constexpr float MAX_YAW_RATE_DPS = 180.0f;
inline constexpr float ARM_MAX_TILT_DEG = 20.0f;   // tidak bisa arm kalau miring
inline constexpr float CRASH_TILT_DEG = 60.0f;     // auto-disarm kalau terbalik
inline constexpr float THROTTLE_ACTIVE = 0.05f;    // di bawah ini PID tidak aktif

// ---------------- Gain (NILAI AWAL, WAJIB TUNING DI RIG) ----------------
// Output PID dalam satuan "fraksi rentang motor" (0..1).
inline constexpr float ANGLE_KP = 4.0f;  // (derajat error) -> (derajat/detik setpoint)
inline constexpr flight::PidGains PID_RATE_RP{
    /*kp*/ 0.0010f, /*ki*/ 0.0015f, /*kd*/ 0.00002f,
    /*iLimit*/ 0.10f, /*outLimit*/ 0.30f, /*dCutoffHz*/ 40.0f};
inline constexpr flight::PidGains PID_RATE_YAW{
    /*kp*/ 0.0020f, /*ki*/ 0.0020f, /*kd*/ 0.0f,
    /*iLimit*/ 0.10f, /*outLimit*/ 0.20f, /*dCutoffHz*/ 0.0f};

}  // namespace cfg
