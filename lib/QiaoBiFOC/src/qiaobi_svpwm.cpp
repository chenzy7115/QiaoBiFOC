/*
 * QiaoBi FOC
 * Copyright (C) 2026 Qiaobi
 * Based on DengFOC V0.2; Copyright (C) 灯哥 (DengFOC).
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Licensed under the GNU General Public License, version 3 or later.
 * See LICENSE and NOTICE for attribution and license terms.
 */
// GNU General Public License：由原 SVPWM 实现提取的可测试计算核心，保留原坐标约定与数值路径。
#include "qiaobi_svpwm.h"

#include <cmath>
#include <cstdint>

namespace {
constexpr float kPi = 3.14159265359f;
constexpr float kPi2 = 1.57079632679f;
constexpr float kPi3 = 1.0471975512f;
constexpr float kSqrt3 = 1.73205080757f;
constexpr float kLinearModulationRatio = 0.57735026919f;

float qbConstrain(float value, float low, float high) {
  return value < low ? low : (value > high ? high : value);
}

float qbNormalizeAngle(float angle) {
  float a = std::fmod(angle, 2.0f * kPi);
  return a >= 0.0f ? a : (a + 2.0f * kPi);
}
}  // namespace

bool QB_computeSvpwmDuties(float Uq, float angle_el, float voltage_power_supply,
                        float duties[3]) {
  if (duties == nullptr || !std::isfinite(Uq) || !std::isfinite(angle_el) ||
      !std::isfinite(voltage_power_supply) || voltage_power_supply <= 0.0f) {
    return false;
  }

  if (Uq < 0.0f) angle_el += kPi;
  Uq = std::fabs(Uq);
  Uq = qbConstrain(Uq, 0.0f, voltage_power_supply * kLinearModulationRatio);

  angle_el = qbNormalizeAngle(angle_el + kPi2);
  int sector = static_cast<int>(std::floor(angle_el / kPi3)) + 1;
  sector = static_cast<int>(qbConstrain(static_cast<float>(sector), 1.0f, 6.0f));

  float T1 = kSqrt3 * std::sin(sector * kPi3 - angle_el) * Uq / voltage_power_supply;
  float T2 = kSqrt3 * std::sin(angle_el - (sector - 1.0f) * kPi3) * Uq / voltage_power_supply;
  float T0 = qbConstrain(1.0f - T1 - T2, 0.0f, 1.0f);

  float Ta = 0.0f;
  float Tb = 0.0f;
  float Tc = 0.0f;
  switch (sector) {
    case 1:
      Ta = T1 + T2 + T0 / 2.0f;
      Tb = T2 + T0 / 2.0f;
      Tc = T0 / 2.0f;
      break;
    case 2:
      Ta = T1 + T0 / 2.0f;
      Tb = T1 + T2 + T0 / 2.0f;
      Tc = T0 / 2.0f;
      break;
    case 3:
      Ta = T0 / 2.0f;
      Tb = T1 + T2 + T0 / 2.0f;
      Tc = T2 + T0 / 2.0f;
      break;
    case 4:
      Ta = T0 / 2.0f;
      Tb = T1 + T0 / 2.0f;
      Tc = T1 + T2 + T0 / 2.0f;
      break;
    case 5:
      Ta = T2 + T0 / 2.0f;
      Tb = T0 / 2.0f;
      Tc = T1 + T2 + T0 / 2.0f;
      break;
    case 6:
      Ta = T1 + T2 + T0 / 2.0f;
      Tb = T0 / 2.0f;
      Tc = T1 + T0 / 2.0f;
      break;
    default:
      return false;
  }

  duties[0] = Ta;
  duties[1] = Tb;
  duties[2] = Tc;
  return true;
}
