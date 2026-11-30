/*
 * QiaoBi FOC
 * Copyright (C) 2026 Qiaobi
 * Based on DengFOC V0.2; Copyright (C) 灯哥 (DengFOC).
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Licensed under the GNU General Public License, version 3 or later.
 * See LICENSE and NOTICE for attribution and license terms.
 */

#include <Arduino.h>

// FOC 算法、参数配置与串口命令接口。
#include "QiaoBiFOC.h"
#include "qiaobi_config.h"
#include "qiaobi_console.h"

/**
 * @brief ESP32 上电初始化。
 * @note 驱动器保持禁用直到 PWM、编码器与电流采样就绪；默认每次上电执行机械对齐。
 */
void setup() {
  // 先建立串口输出，便于显示初始化进度和故障原因。
  // 扩大发送缓冲：GET 响应等突发打印若超过默认 256 字节缓冲会阻塞写，
  // 卡停 1 kHz 控制循环导致电机抖动；2048 字节可容纳整帧突发并由后台排空。
  Serial.setTxBufferSize(2048);
  Serial.begin(qiaobi_config::kSerialBaudRate);
  QB_initTelemetry();
  Serial.println("QiaoBi FOC startup: check wiring, mechanical safety, and driver parameters first");

  // 母线电压是 SVPWM 占空比计算的基准；参数非法时直接进入故障态。
  QB_Vbus(qiaobi_config::kPowerSupplyVoltage);
  if (QB_isFaulted()) return;

  // 优先从 NVS 恢复运行参数和机械对齐数据，减少重复上电对齐。
  // 未开启自动加载，或 NVS 中没有有效数据时，继续使用编译期默认配置。
  bool loaded_config = false;
  if (qiaobi_config::kAutoLoadConfig) loaded_config = QB_loadConfig();
  if (qiaobi_config::kSkipAlignIfSaved) {
    if (!QB_loadAlignment()) Serial.println("No valid alignment data found; continuing with power-on alignment");
  }

  // 参数已从 NVS 恢复时不得再被编译期默认 PID 覆盖。
  // 只有本次上电未加载配置时，才将 qiaobi_config.h 中的默认 PID 写入算法对象。
  if (!loaded_config) {
    QB_M0_SET_CURRENT_PID(qiaobi_config::kCurrentPidP,
                           qiaobi_config::kCurrentPidI,
                           qiaobi_config::kCurrentPidD,
                           qiaobi_config::kCurrentPidRamp);
    QB_M1_SET_CURRENT_PID(qiaobi_config::kCurrentPidP,
                           qiaobi_config::kCurrentPidI,
                           qiaobi_config::kCurrentPidD,
                           qiaobi_config::kCurrentPidRamp);
  }

  // 统一执行驱动器、PWM、编码器和电流采样初始化；失败时不进入控制循环。
  if (!QB_prepareRun()) {
    Serial.println("Power-on self-test or alignment failed; control loop not started");
    return;
  }

  // 初始化完成后再输出命令帮助并启动 loopTask 看门狗。
  QB_printStartupHelp();
  QB_initWatchdog();
}

/**
 * @brief 将主循环限制到固定周期。
 * @details 使用 micros() 的 32 位无符号回绕特性计算剩余时间；若控制周期已超时，
 *          则从当前时刻重新对齐，不追赶积压周期，避免故障后短时间连续执行控制。
 */
void waitForNextControlCycle() {
  // 首次调用只建立时间基准，不额外延时，使 setup 结束后立即开始第一轮控制。
  static uint32_t next_control_us = 0;
  const uint32_t now = micros();
  if (next_control_us == 0) {
    next_control_us = now + qiaobi_config::kControlPeriodUs;
    return;
  }

  // 有符号差值可正确处理 micros() 回绕；remaining > 0 表示尚未到下一控制时刻。
  const int32_t remaining = (int32_t)(next_control_us - now);
  if (remaining > 0) delayMicroseconds(remaining);
  next_control_us += qiaobi_config::kControlPeriodUs;

  // 若等待结束后仍已超过目标时刻，说明本轮控制超时，直接重新排定下一周期。
  if ((int32_t)(micros() - next_control_us) >= 0) {
    next_control_us = micros() + qiaobi_config::kControlPeriodUs;
  }
}

/**
 * @brief 双电机控制主循环。
 * @note 保持默认 1 ms 周期与旧串口 CSV；故障时只接收命令并周期提示，不执行控制。
 * @details 每轮依次完成故障恢复、电流/速度/位置控制、串口超时保护、遥测、命令处理，
 *          最后喂看门狗并记录周期耗时。任何控制故障都会立即跳过后续闭环输出。
 */
void loop() {
  // 记录本轮总耗时，用于统计控制周期是否超时。
  const uint32_t cycle_start_us = micros();
  bool faulted = QB_isFaulted();

  // 某些故障（例如首次对齐失败）可在执行 CLEAR 后恢复；恢复成功时确保看门狗已初始化。
  if (!faulted && !QB_isReady()) {
    if (QB_prepareRun()) QB_initWatchdog();
    else faulted = true;
  }

  // 先执行 FOC 采样与电流环，再检查故障，避免故障后继续更新双电机控制量。
  if (!faulted) {
    QB_runFOC();
    faulted = QB_isFaulted();
  }

  if (!faulted) {
    // 串口失联停止默认关闭；开启时同时撤销两路独立目标。
    QB_serialMotorTarget();
    // 根据当前模式更新速度环/位置环，并输出最终电流指令。
    QB_updateControl();

    // 默认仍输出五字段 CSV；扩展遥测由串口命令临时切换。
    QB_reportTelemetry();
  }

  // 故障期间也持续解析串口命令，允许用户查看状态、修改参数或执行恢复操作。
  QB_serialReceiveUserCommand();

  // 故障信息按固定间隔重复提示，避免每个控制周期都刷屏。
  if (QB_isFaulted()) QB_reportFaultIfDue();

  // 即使本轮发生故障，也要在完成必要处理后喂狗，防止 loopTask 被误复位。
  QB_feedWatchdog();
  QB_recordCycleTime(micros() - cycle_start_us);

  // 最后等待到下一控制周期，维持默认 1 ms 调度节拍。
  waitForNextControlCycle();
}
