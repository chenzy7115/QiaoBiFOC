/*
 * QiaoBi FOC
 * Copyright (C) 2026 Qiaobi
 * Based on DengFOC V0.2; Copyright (C) 灯哥 (DengFOC).
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Licensed under the GNU General Public License, version 3 or later.
 * See LICENSE and NOTICE for attribution and license terms.
 */
// GNU General Public License：从原 FOC 实现提取的纯数学核心。
#ifndef QIAOBI_MATH_H
#define QIAOBI_MATH_H

#include <cstdint>

float QB_mathNormalizeAngle(float angle);
float QB_mathCalculateIq(float current_a, float current_b, float angle_el);
void QB_mathUpdateWrappedAngle(float previous, float current, int32_t& full_rotations);
float QB_mathCalculateVelocity(int32_t rotations, float angle, int32_t previous_rotations,
                           float previous_angle, uint32_t elapsed_us);
float QB_mathConstrainPositionTarget(float target, double current_angle, float max_offset);

#endif
