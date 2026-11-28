/*
 * QiaoBi FOC
 * Copyright (C) 2026 Qiaobi
 * Based on DengFOC V0.2; Copyright (C) 灯哥 (DengFOC).
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Licensed under the GNU General Public License, version 3 or later.
 * See LICENSE and NOTICE for attribution and license terms.
 */
// GNU General Public License：从原 FOC 实现提取的纯数学核心。
#include "qiaobi_math.h"
#include <cmath>

namespace {
constexpr float kTwoPi = 6.28318530718f;
constexpr float kOneOverSqrt3 = 0.57735026919f;
constexpr float kTwoOverSqrt3 = 1.15470053838f;
}

float QB_mathNormalizeAngle(float angle) {
  float a = std::fmod(angle, kTwoPi);
  return a >= 0.0f ? a : (a + kTwoPi);
}

float QB_mathCalculateIq(float current_a, float current_b, float angle_el) {
  float I_alpha = current_a;
  float I_beta = kOneOverSqrt3 * current_a + kTwoOverSqrt3 * current_b;
  const float ct = std::cos(angle_el);
  const float st = std::sin(angle_el);
  return I_beta * ct - I_alpha * st;
}

void QB_mathUpdateWrappedAngle(float previous, float current, int32_t& full_rotations) {
  const float d_angle = current - previous;
  if (std::fabs(d_angle) > (0.8f * kTwoPi)) {
    full_rotations += (d_angle > 0.0f) ? -1 : 1;
  }
}

float QB_mathCalculateVelocity(int32_t rotations, float angle, int32_t previous_rotations,
                           float previous_angle, uint32_t elapsed_us) {
  float Ts = elapsed_us * 1e-6f;
  if (Ts <= 0.0f) Ts = 1e-3f;
  return (static_cast<float>(rotations - previous_rotations) * kTwoPi +
          (angle - previous_angle)) / Ts;
}

float QB_mathConstrainPositionTarget(float target, double current_angle, float max_offset) {
  const double minimum = current_angle - max_offset;
  const double maximum = current_angle + max_offset;
  if (static_cast<double>(target) < minimum) return static_cast<float>(minimum);
  if (static_cast<double>(target) > maximum) return static_cast<float>(maximum);
  return target;
}
