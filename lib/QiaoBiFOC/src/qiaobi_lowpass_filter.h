/*
 * QiaoBi FOC
 * Copyright (C) 2026 Qiaobi
 * Based on DengFOC V0.2; Copyright (C) 灯哥 (DengFOC).
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Licensed under the GNU General Public License, version 3 or later.
 * See LICENSE and NOTICE for attribution and license terms.
 */

#ifndef QIAOBI_LOWPASS_FILTER_H
#define QIAOBI_LOWPASS_FILTER_H

#ifdef QIAOBI_NATIVE_TEST
#include "qiaobi_native_test.h"
#else
#include <Arduino.h>
#endif

/**
 * @file qiaobi_lowpass_filter.h
 * @brief 一阶低通滤波器，根据实际时间间隔自动更新滤波系数。
 */
class QiaoBiLowPassFilter
{
public:
    /**
     * @brief 构造低通滤波器。
     * @param Tf 滤波时间常数，单位 s；越大输出越平滑、延迟越高
     */
    QiaoBiLowPassFilter(float Tf);
    ~QiaoBiLowPassFilter() = default;

    /**
     * @brief 输入一个新采样值并返回滤波结果。
     * @param x 本次输入采样值
     * @return 低通滤波后的输出值
     */
    float operator() (float x);
    /** @brief 重置滤波历史；可选指定新的初始输出。 */
    void reset(float initial_value = 0.0f);
    float Tf; //!< 低通滤波时间常数，单位 s

protected:
    unsigned long timestamp_prev;  //!< 上次执行时间戳，单位 us
    float y_prev; //!< 上一次滤波输出
};

#endif
