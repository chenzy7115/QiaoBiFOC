/*
 * QiaoBi FOC
 * Copyright (C) 2026 Qiaobi
 * Based on DengFOC V0.2; Copyright (C) 灯哥 (DengFOC).
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Licensed under the GNU General Public License, version 3 or later.
 * See LICENSE and NOTICE for attribution and license terms.
 */
#include <unity.h>
#include <cmath>
#include <cstdint>

#include "qiaobi_pid.h"
#include "qiaobi_lowpass_filter.h"
#include "qiaobi_svpwm.h"
#include "qiaobi_math.h"

static unsigned long mock_time_us = 0;
unsigned long qb_test_micros() { return mock_time_us; }

static void advanceUs(unsigned long elapsed) { mock_time_us += elapsed; }

void setUp() {
  mock_time_us = 1000;
}

void tearDown() {}

void test_pid_proportional_and_output_limit() {
  QiaoBiPIDController pid(2.0f, 0.0f, 0.0f, 0.0f, 3.0f);
  advanceUs(1000);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 3.0f, pid(2.0f));
  advanceUs(1000);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, -3.0f, pid(-2.0f));
}

void test_pid_trapezoidal_integral_uses_actual_dt() {
  QiaoBiPIDController pid(0.0f, 1.0f, 0.0f, 0.0f, 10.0f);
  advanceUs(1000);
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.0005f, pid(1.0f));
  advanceUs(2000);
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.0025f, pid(1.0f));
}

void test_pid_ramp_limits_output_rate() {
  QiaoBiPIDController pid(1.0f, 0.0f, 0.0f, 2.0f, 10.0f);
  advanceUs(1000);
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.002f, pid(1.0f));
  advanceUs(1000);
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.004f, pid(1.0f));
}

void test_pid_non_finite_error_resets_to_zero() {
  QiaoBiPIDController pid(1.0f, 1.0f, 0.0f, 0.0f, 10.0f);
  advanceUs(1000);
  pid(1.0f);
  advanceUs(1000);
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.0f, pid(NAN));
}

void test_lowpass_first_order_response() {
  QiaoBiLowPassFilter filter(0.01f);
  advanceUs(1000);
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.9090909f, filter(10.0f));
  advanceUs(1000);
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 1.7355372f, filter(10.0f));
}

void test_lowpass_non_finite_input_resets() {
  QiaoBiLowPassFilter filter(0.01f);
  advanceUs(1000);
  filter(10.0f);
  advanceUs(1000);
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.0f, filter(INFINITY));
}

void test_svpwm_zero_voltage_has_balanced_duty() {
  float duties[3] = {};
  TEST_ASSERT_TRUE(QB_computeSvpwmDuties(0.0f, 1.0f, 12.6f, duties));
  for (float duty : duties) TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.5f, duty);
}

void test_svpwm_all_angles_stay_in_range() {
  for (int sector = 0; sector < 12; ++sector) {
    float duties[3] = {};
    const float angle = static_cast<float>(sector) * 0.5235987756f;
    TEST_ASSERT_TRUE(QB_computeSvpwmDuties(7.27f, angle, 12.6f, duties));
    for (float duty : duties) {
      TEST_ASSERT_TRUE(std::isfinite(duty));
      TEST_ASSERT_GREATER_OR_EQUAL(0.0f, duty);
      TEST_ASSERT_LESS_OR_EQUAL(1.0f, duty);
    }
  }
}

void test_svpwm_negative_voltage_matches_angle_shift() {
  float positive[3] = {};
  float negative[3] = {};
  float shifted[3] = {};
  const float shifted_angle = 0.7f + 3.14159265359f;
  TEST_ASSERT_TRUE(QB_computeSvpwmDuties(2.0f, 0.7f, 12.6f, positive));
  TEST_ASSERT_TRUE(QB_computeSvpwmDuties(-2.0f, 0.7f, 12.6f, negative));
  TEST_ASSERT_TRUE(QB_computeSvpwmDuties(2.0f, shifted_angle, 12.6f, shifted));
  for (int phase = 0; phase < 3; ++phase) {
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, shifted[phase], negative[phase]);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 1.0f - positive[phase], negative[phase]);
  }
}

void test_angle_normalization_wraps_negative_values() {
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 5.0f, QB_mathNormalizeAngle(-1.28318530718f));
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 1.0f, QB_mathNormalizeAngle(1.0f + 12.56637061436f));
}

void test_clarke_park_q_axis_values() {
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, 0.57735026919f, QB_mathCalculateIq(1.0f, 0.0f, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.00001f, -1.0f, QB_mathCalculateIq(1.0f, 0.0f, 1.57079632679f));
}

void test_angle_wrap_counts_forward_and_reverse_turns() {
  int32_t rotations = 0;
  QB_mathUpdateWrappedAngle(6.2f, 0.1f, rotations);
  TEST_ASSERT_EQUAL_INT32(1, rotations);
  QB_mathUpdateWrappedAngle(0.1f, 6.2f, rotations);
  TEST_ASSERT_EQUAL_INT32(0, rotations);
  QB_mathUpdateWrappedAngle(1.0f, 2.0f, rotations);
  TEST_ASSERT_EQUAL_INT32(0, rotations);
}

void test_velocity_uses_wrapped_turn_delta() {
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 6283.185f, QB_mathCalculateVelocity(1, 1.0f, 0, 1.0f, 1000));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 1000.0f, QB_mathCalculateVelocity(0, 1.0f, 0, 0.0f, 0));
}

void test_position_target_preserves_relative_offset_from_accumulated_angle() {
  const float max_offset = 6283.18530718f;
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 29808.553f,
                           QB_mathConstrainPositionTarget(29808.553f, 29807.553111, max_offset));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 6470.374f,
                           QB_mathConstrainPositionTarget(6470.374f, 6469.373939, max_offset));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, -2.0f,
                           QB_mathConstrainPositionTarget(-2.0f, -3.0, max_offset));
}

void test_position_target_clamps_to_current_angle_plus_or_minus_limit() {
  const float max_offset = 6283.18530718f;
  const double current_angle = 29807.553111;
  TEST_ASSERT_FLOAT_WITHIN(0.001f, static_cast<float>(current_angle + max_offset),
                           QB_mathConstrainPositionTarget(40000.0f, current_angle, max_offset));
  TEST_ASSERT_FLOAT_WITHIN(0.001f, static_cast<float>(current_angle - max_offset),
                           QB_mathConstrainPositionTarget(20000.0f, current_angle, max_offset));
}

void test_svpwm_rejects_invalid_inputs() {
  float duties[3] = {};
  TEST_ASSERT_FALSE(QB_computeSvpwmDuties(NAN, 0.0f, 12.6f, duties));
  TEST_ASSERT_FALSE(QB_computeSvpwmDuties(1.0f, INFINITY, 12.6f, duties));
  TEST_ASSERT_FALSE(QB_computeSvpwmDuties(1.0f, 0.0f, 0.0f, duties));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_pid_proportional_and_output_limit);
  RUN_TEST(test_pid_trapezoidal_integral_uses_actual_dt);
  RUN_TEST(test_pid_ramp_limits_output_rate);
  RUN_TEST(test_pid_non_finite_error_resets_to_zero);
  RUN_TEST(test_lowpass_first_order_response);
  RUN_TEST(test_lowpass_non_finite_input_resets);
  RUN_TEST(test_svpwm_zero_voltage_has_balanced_duty);
  RUN_TEST(test_svpwm_all_angles_stay_in_range);
  RUN_TEST(test_svpwm_negative_voltage_matches_angle_shift);
  RUN_TEST(test_angle_normalization_wraps_negative_values);
  RUN_TEST(test_clarke_park_q_axis_values);
  RUN_TEST(test_angle_wrap_counts_forward_and_reverse_turns);
  RUN_TEST(test_velocity_uses_wrapped_turn_delta);
  RUN_TEST(test_position_target_preserves_relative_offset_from_accumulated_angle);
  RUN_TEST(test_position_target_clamps_to_current_angle_plus_or_minus_limit);
  RUN_TEST(test_svpwm_rejects_invalid_inputs);
  return UNITY_END();
}
