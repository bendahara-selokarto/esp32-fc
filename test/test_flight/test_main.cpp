// Unit test logika terbang di PC: pio test -e native
#include <unity.h>

#include "attitude.h"
#include "mixer.h"
#include "pid.h"

using namespace flight;

void setUp() {}
void tearDown() {}

void test_pid_proportional() {
  Pid pid({1.0f, 0.0f, 0.0f, 0.0f, 100.0f, 0.0f});
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 5.0f, pid.update(10.0f, 5.0f, 0.004f));
}

void test_pid_integrator_clamped() {
  Pid pid({0.0f, 10.0f, 0.0f, 0.5f, 100.0f, 0.0f});
  for (int i = 0; i < 1000; ++i) pid.update(100.0f, 0.0f, 0.004f);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f, pid.integrator());
  pid.reset();
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, pid.integrator());
}

void test_pid_output_clamped() {
  Pid pid({1.0f, 0.0f, 0.0f, 0.0f, 0.3f, 0.0f});
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.3f, pid.update(100.0f, 0.0f, 0.004f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.3f, pid.update(-100.0f, 0.0f, 0.004f));
}

void test_pid_no_derivative_kick_on_setpoint_step() {
  Pid pid({0.0f, 0.0f, 1.0f, 0.0f, 100.0f, 0.0f});
  pid.update(0.0f, 0.0f, 0.004f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, pid.update(500.0f, 0.0f, 0.004f));
}

void test_mixer_hover_equal() {
  float o[4];
  mixQuadX(0.5f, 0, 0, 0, o);
  for (float v : o) TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, v);
}

void test_mixer_roll_right_raises_left_motors() {
  float o[4];
  mixQuadX(0.5f, 0.1f, 0, 0, o);
  TEST_ASSERT_TRUE(o[2] > o[0] && o[3] > o[1]);  // kiri > kanan
}

void test_mixer_pitch_up_raises_front_motors() {
  float o[4];
  mixQuadX(0.5f, 0, 0.1f, 0, o);
  TEST_ASSERT_TRUE(o[1] > o[0] && o[3] > o[2]);  // depan > belakang
}

void test_mixer_yaw_right_raises_ccw_motors() {
  float o[4];
  mixQuadX(0.5f, 0, 0, 0.1f, o);
  TEST_ASSERT_TRUE(o[1] > o[0] && o[2] > o[3]);  // CCW (1,2) > CW (0,3)
}

void test_mixer_saturation_stays_in_range_and_keeps_difference() {
  float o[4];
  mixQuadX(0.95f, 0.3f, 0, 0, o);
  for (float v : o) TEST_ASSERT_TRUE(v >= 0.0f && v <= 1.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.6f, o[2] - o[0]);  // koreksi roll utuh, throttle yang turun
}

void test_attitude_converges_to_accel() {
  ComplementaryFilter f(0.5f);
  const float gyro[3] = {0, 0, 0};
  // Miring ke kanan 20 derajat: f = (0, -sin, -cos)
  const float s = 0.3420201f, c = 0.9396926f;
  const float acc[3] = {0, -s, -c};
  for (int i = 0; i < 2000; ++i) f.update(gyro, acc, 0.004f);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 20.0f, f.roll());
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, f.pitch());
}

void test_attitude_nose_up_is_positive_pitch() {
  ComplementaryFilter f(0.5f);
  const float gyro[3] = {0, 0, 0};
  const float s = 0.1736482f, c = 0.9848078f;  // 10 derajat
  const float acc[3] = {s, 0, -c};
  f.update(gyro, acc, 0.004f);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 10.0f, f.pitch());
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_pid_proportional);
  RUN_TEST(test_pid_integrator_clamped);
  RUN_TEST(test_pid_output_clamped);
  RUN_TEST(test_pid_no_derivative_kick_on_setpoint_step);
  RUN_TEST(test_mixer_hover_equal);
  RUN_TEST(test_mixer_roll_right_raises_left_motors);
  RUN_TEST(test_mixer_pitch_up_raises_front_motors);
  RUN_TEST(test_mixer_yaw_right_raises_ccw_motors);
  RUN_TEST(test_mixer_saturation_stays_in_range_and_keeps_difference);
  RUN_TEST(test_attitude_converges_to_accel);
  RUN_TEST(test_attitude_nose_up_is_positive_pitch);
  return UNITY_END();
}
