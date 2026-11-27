/*
 * QiaoBi FOC
 * Copyright (C) 2026 Qiaobi
 * Based on DengFOC V0.2; Copyright (C) 灯哥 (DengFOC).
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Licensed under the GNU General Public License, version 3 or later.
 * See LICENSE and NOTICE for attribution and license terms.
 */
// GNU General Public License：由原 SVPWM 实现提取的可测试计算核心，保留原坐标约定与数值路径。
#ifndef QIAOBI_SVPWM_H
#define QIAOBI_SVPWM_H

#include <cstddef>

/**
 * @brief 计算七段式 SVPWM 的三相占空比，输出范围为 [0, 1]。
 * @param Uq q 轴电压，单位 V；负值等效于电角度旋转 180°。
 * @param angle_el 电角度，单位 rad。
 * @param voltage_power_supply 母线电压，单位 V。
 * @param duties 长度至少为 3 的占空比输出数组。
 * @return 输入有限且母线电压为正时返回 true；调用方负责安全停机。
 */
bool QB_computeSvpwmDuties(float Uq, float angle_el, float voltage_power_supply,
                        float duties[3]);

#endif
