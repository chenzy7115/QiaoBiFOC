/*
 * QiaoBi FOC
 * Copyright (C) 2026 Qiaobi
 * Based on DengFOC V0.2; Copyright (C) 灯哥 (DengFOC).
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Licensed under the GNU General Public License, version 3 or later.
 * See LICENSE and NOTICE for attribution and license terms.
 */
// GNU General Public License：串口控制台与运行状态接口。
#ifndef QIAOBI_CONSOLE_H
#define QIAOBI_CONSOLE_H

#include <Arduino.h>
#include <cstdint>

enum QiaoBiControlMode : uint8_t {
  QIAOBI_CONTROL_TORQUE = 0,
  QIAOBI_CONTROL_VELOCITY,
  QIAOBI_CONTROL_POSITION,
  QIAOBI_CONTROL_VELOCITY_POSITION,
};

struct QiaoBiPidSnapshot {
  float p;
  float i;
  float d;
  float ramp;
  float limit;
};

struct QiaoBiRuntimeSnapshot {
  float vbus;
  float configured_voltage;
  float target_limit;
  float over_current_limit[2];
  float max_velocity[2];
  bool timeout_enabled;
  uint32_t timeout_ms;
  bool stream_enabled;
  bool extended_stream;
  uint32_t report_interval_loops;
  bool faulted;
  bool ready;
  bool enabled;
  const char* fault_reason;
  const char* recovery_guide;
  float targets[2];
  bool target_active[2];
  QiaoBiControlMode modes[2];
  QiaoBiPidSnapshot current_pid[2];
  QiaoBiPidSnapshot velocity_pid[2];
  QiaoBiPidSnapshot angle_pid[2];
  uint32_t cycle_max_us;
  uint32_t cycle_average_us;
  uint32_t cycle_overruns;
};

/** @brief 查询安全故障锁存状态。 */
bool QB_isFaulted();
/** @brief 刷新串口活动时间，供可选失联停止保护使用；每条完整命令均刷新。 */
void QB_noteCommand();

/** 处理一条已去除换行的串口命令；裸浮点数继续作为双电机共享目标。GET/FAULT? 可选 nonce 原样回显。 */
void QB_handleCommand(const char* command);
/** @brief 每轮循环最多输出一次 GET 应答；合并时保留已有 nonce，后续裸 GET 不得将其清零。 */
void QB_flushPendingGet();
void QB_printStartupHelp();
void QB_printConsoleHelp();
void QB_reportFaultIfDue();
void QB_printTelemetryHeader();

bool QB_setTarget(int motor, float target, bool* clamped = nullptr);
float QB_getTarget(int motor);
/** @brief 停止单路输出；位置模式保留当前累计坐标，避免把 0 限幅成大位置目标。 */
bool QB_stopMotor(int motor);
bool QB_setRuntimePid(int motor, int loop, char field, float value);
bool QB_setRuntimeVoltage(float value);
bool QB_setTargetLimit(float value);
bool QB_setOverCurrentLimit(int motor, float value);
bool QB_setMaxVelocity(int motor, float value);
bool QB_setTimeout(bool enabled, uint32_t timeout_ms);
bool QB_setControlMode(int motor, QiaoBiControlMode mode);
bool QB_setReportConfig(bool enabled, bool extended, uint32_t interval_loops);
QiaoBiRuntimeSnapshot QB_runtimeSnapshot();

bool QB_requestClearFault();
bool QB_calibrateCurrentOffsets();
bool QB_alignRuntime(int motor);  // motor: 0、1 或 2 表示两路
bool QB_zeroPosition(int motor);  // 要求两路目标为零，避免位置参考跳变

bool QB_saveConfig();
bool QB_loadConfig();
bool QB_saveAlignment();
bool QB_loadAlignment();
bool QB_factoryReset();

bool QB_prepareRun();
void QB_updateControl();
bool QB_isReady();
void QB_initWatchdog();
void QB_feedWatchdog();
void QB_recordCycleTime(uint32_t elapsed_us);
void QB_reportTelemetry();

#endif
