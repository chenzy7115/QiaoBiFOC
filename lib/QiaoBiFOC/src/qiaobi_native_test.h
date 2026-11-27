/*
 * QiaoBi FOC
 * Copyright (C) 2026 Qiaobi
 * Based on DengFOC V0.2; Copyright (C) 灯哥 (DengFOC).
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Licensed under the GNU General Public License, version 3 or later.
 * See LICENSE and NOTICE for attribution and license terms.
 */
#pragma once

#include <cstdint>

// native 单元测试共用的可控时间源，避免多个头文件重复定义 micros()。
extern unsigned long qb_test_micros();
inline unsigned long micros() { return qb_test_micros(); }
