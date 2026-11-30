/*
 * QiaoBi FOC
 * Copyright (C) 2026 Qiaobi
 * Based on DengFOC V0.2; Copyright (C) 灯哥 (DengFOC).
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Licensed under the GNU General Public License, version 3 or later.
 * See LICENSE and NOTICE for attribution and license terms.
 */
#include <Arduino.h>
#include "qiaobi_as5600.h"
#include "qiaobi_lowpass_filter.h"
#include "qiaobi_pid.h"
#include "qiaobi_current.h"
#include "qiaobi_config.h"
#include "qiaobi_svpwm.h"
#include "qiaobi_console.h"
#include "QiaoBiFOC.h"
#include "qiaobi_math.h"
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <cstdio>
#include <cstring>

/**
 * @file QiaoBiFOC.cpp
 * @brief 双电机有感 FOC 核心实现：传感器、电流环、SVPWM 和多级闭环。
 */

#define _constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))
float voltage_power_supply = qiaobi_config::kPowerSupplyVoltage; //!< 当前母线电压，单位 V

// 安全故障锁存：触发后关闭驱动器并清零 PWM，修复后可重新上电或显式 CLEAR。
static bool g_safety_fault = false;
static bool g_pwm_ready = false;
static bool g_system_ready = false;
static bool g_driver_enabled = false;
static bool g_target_active[2] = {false, false};
static const char* g_safety_fault_reason = "";
static const char* g_safety_recovery_guide = "";
static bool g_aligned[2] = {false, false};
static QiaoBiControlMode g_modes[2] = {QIAOBI_CONTROL_TORQUE, QIAOBI_CONTROL_TORQUE};
static float g_target_limit = qiaobi_config::kMaxTargetCurrentA;
static float g_over_current_limit[2] = {qiaobi_config::kOverCurrentThresholdA,
                                       qiaobi_config::kOverCurrentThresholdA};
static float g_max_velocity[2] = {0.0f, 0.0f};
static bool g_timeout_enabled = qiaobi_config::kSerialCommandTimeoutEnabled;
static uint32_t g_timeout_ms = qiaobi_config::kSerialCommandTimeoutMs;
static bool g_stream_enabled = true;
static bool g_extended_stream = false;
static uint32_t g_report_interval = qiaobi_config::kSerialReportIntervalLoops;
static uint32_t g_cycle_max_us = 0;
static uint32_t g_cycle_average_us = 0;
static uint32_t g_cycle_overruns = 0;
static uint32_t g_cycle_samples = 0;
static bool g_watchdog_subscribed = false;
static void qbLatchSafetyFault(const char* reason);
float M0_target = 0.0f;   //!< M0 当前模式目标：力矩为 A，速度为 rad/s，位置为 rad
float M1_target = 0.0f;   //!< M1 当前模式目标：力矩为 A，速度为 rad/s，位置为 rad

namespace {
struct QbTelemetryFrame {
  uint32_t timestamp_ms;
  float m0_current;
  float m1_current;
  double m0_angle;
  float m0_velocity;
  float m0_target;
  double m1_angle;
  float m1_velocity;
  float m1_target;
  bool extended;
  bool faulted;
};

QueueHandle_t g_telemetry_queue = nullptr;
TaskHandle_t g_telemetry_task = nullptr;

void qbTelemetryTask(void*) {
  QbTelemetryFrame frame = {};
  char buffer[192];
  for (;;) {
    if (xQueueReceive(g_telemetry_queue, &frame, portMAX_DELAY) != pdTRUE) continue;
    int length = 0;
    if (frame.extended) {
      length = snprintf(buffer, sizeof(buffer),
                        "%lu,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d\n",
                        static_cast<unsigned long>(frame.timestamp_ms),
                        frame.m0_current, frame.m1_current, frame.m0_angle,
                        frame.m0_velocity, frame.m0_target, frame.m1_angle,
                        frame.m1_velocity, frame.m1_target, frame.faulted ? 1 : 0);
    } else {
      length = snprintf(buffer, sizeof(buffer), "%.6f,%.6f,%.6f,%.6f,%.6f\n",
                        frame.m0_current, frame.m1_current, frame.m0_angle,
                        frame.m0_velocity, frame.m0_target);
    }
    if (length <= 0) continue;
    const size_t count = static_cast<size_t>(length) < sizeof(buffer)
                             ? static_cast<size_t>(length)
                             : sizeof(buffer) - 1;
    Serial.write(reinterpret_cast<const uint8_t*>(buffer), count);
  }
}

bool qbEnsureTelemetryTask() {
  if (g_telemetry_task != nullptr) return true;
  if (g_telemetry_queue == nullptr) {
    g_telemetry_queue = xQueueCreate(6, sizeof(QbTelemetryFrame));
  }
  if (g_telemetry_queue == nullptr) return false;
  if (xTaskCreatePinnedToCore(qbTelemetryTask, "qb_telemetry", 4096, nullptr, 1,
                              &g_telemetry_task, 0) != pdPASS) {
    vQueueDelete(g_telemetry_queue);
    g_telemetry_queue = nullptr;
    g_telemetry_task = nullptr;
    return false;
  }
  return true;
}

void qbPrintTelemetryDirect(const QbTelemetryFrame& frame) {
  if (frame.extended) {
    Serial.printf("%lu,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d\n",
                  static_cast<unsigned long>(frame.timestamp_ms),
                  frame.m0_current, frame.m1_current, frame.m0_angle,
                  frame.m0_velocity, frame.m0_target, frame.m1_angle,
                  frame.m1_velocity, frame.m1_target, frame.faulted ? 1 : 0);
  } else {
    Serial.printf("%.6f,%.6f,%.6f,%.6f,%.6f\n", frame.m0_current,
                  frame.m1_current, frame.m0_angle, frame.m0_velocity,
                  frame.m0_target);
  }
}

void qbResetMotorState(int motor);
}  // namespace

/** @brief 停止单路控制：位置模式保持当前累计坐标，其余模式清零目标。 */
static void qbStopMotorTarget(int motor) {
  const QiaoBiControlMode mode = g_modes[motor];
  const bool hold_position = g_system_ready &&
      (mode == QIAOBI_CONTROL_POSITION || mode == QIAOBI_CONTROL_VELOCITY_POSITION);
  if (motor == 0) M0_target = hold_position ? static_cast<float>(QB_M0_Angle()) : 0.0f;
  else M1_target = hold_position ? static_cast<float>(QB_M1_Angle()) : 0.0f;
  g_target_active[motor] = false;
  qbResetMotorState(motor);
}

/** @brief 停止两路控制；位置模式保留当前坐标并撤销输出，不执行位置限幅。 */
static void qbStopTargets() {
  qbStopMotorTarget(0);
  qbStopMotorTarget(1);
}
#define _PI 3.14159265359f       //!< 圆周率 π
#define _PI_2 1.57079632679f     //!< π/2
#define _PI_3 1.0471975512f      //!< π/3，SVPWM 每个扇区角度
#define _3PI_2 4.71238898038f    //!< 3π/2，编码器对齐方向

// 两路编码器零电角度在每次上电对齐后更新。
float S0_zero_electric_angle = 0;
float S1_zero_electric_angle = 0;
// 磁极对数和方向可由对齐接口在运行时更新。
int M0_PP = qiaobi_config::kM0PolePairs, M0_DIR = qiaobi_config::kM0Direction;
int M1_PP = qiaobi_config::kM1PolePairs, M1_DIR = qiaobi_config::kM1Direction;

// 两路电机分别使用独立的速度和电流低通滤波器。
QiaoBiLowPassFilter M0_Vel_Flt = QiaoBiLowPassFilter(qiaobi_config::kVelocityFilterTimeConstant);
QiaoBiLowPassFilter M1_Vel_Flt = QiaoBiLowPassFilter(qiaobi_config::kVelocityFilterTimeConstant);
QiaoBiLowPassFilter M0_Curr_Flt = QiaoBiLowPassFilter(qiaobi_config::kCurrentFilterTimeConstant);
QiaoBiLowPassFilter M1_Curr_Flt = QiaoBiLowPassFilter(qiaobi_config::kCurrentFilterTimeConstant);
// 每路电机拥有独立的速度环、角度环和电流环。
QiaoBiPIDController vel_loop_M0 = QiaoBiPIDController(qiaobi_config::kDefaultVelocityP, qiaobi_config::kDefaultVelocityI, qiaobi_config::kDefaultVelocityD, qiaobi_config::kDefaultVelocityRamp, qiaobi_config::kMaxTargetCurrentA);
QiaoBiPIDController angle_loop_M0 = QiaoBiPIDController(qiaobi_config::kDefaultAngleP, qiaobi_config::kDefaultAngleI, qiaobi_config::kDefaultAngleD, qiaobi_config::kDefaultVelocityRamp, qiaobi_config::kDefaultAngleLimit);
QiaoBiPIDController current_loop_M0 = QiaoBiPIDController(qiaobi_config::kDefaultCurrentP, qiaobi_config::kDefaultCurrentI, qiaobi_config::kDefaultCurrentD, qiaobi_config::kDefaultCurrentRamp, voltage_power_supply * qiaobi_config::kSvpwmLinearModulationRatio);
QiaoBiPIDController vel_loop_M1 = QiaoBiPIDController(qiaobi_config::kDefaultVelocityP, qiaobi_config::kDefaultVelocityI, qiaobi_config::kDefaultVelocityD, qiaobi_config::kDefaultVelocityRamp, qiaobi_config::kMaxTargetCurrentA);
QiaoBiPIDController angle_loop_M1 = QiaoBiPIDController(qiaobi_config::kDefaultAngleP, qiaobi_config::kDefaultAngleI, qiaobi_config::kDefaultAngleD, qiaobi_config::kDefaultVelocityRamp, qiaobi_config::kDefaultAngleLimit);
QiaoBiPIDController current_loop_M1 = QiaoBiPIDController(qiaobi_config::kDefaultCurrentP, qiaobi_config::kDefaultCurrentI, qiaobi_config::kDefaultCurrentD, qiaobi_config::kDefaultCurrentRamp, voltage_power_supply * qiaobi_config::kSvpwmLinearModulationRatio);
// 两路编码器分别绑定独立 I²C 控制器，避免共用总线造成地址/时序冲突。
QiaoBiAS5600 S0 = QiaoBiAS5600(0);
QiaoBiAS5600 S1 = QiaoBiAS5600(1);

#define _SQRT3 1.73205080757f    //!< √3，用于 SVPWM 有效矢量时间
#define _1_SQRT3 0.57735026919f  //!< 1/√3，用于 Clarke 变换
#define _2_SQRT3 1.15470053838f  //!< 2/√3，用于 Clarke 变换

// 两路电流采样对象在 QB_Vbus() 中配置 ADC 并校准零偏。
QiaoBiCurrentSense CS_M0 = QiaoBiCurrentSense(0);
QiaoBiCurrentSense CS_M1 = QiaoBiCurrentSense(1);

//=================PID 设置函数=================
/** @brief 更新 M0 速度环 P/I/D、输出变化率和输出限幅。 */
void QB_M0_SET_VEL_PID(float P, float I, float D, float ramp, float limit) {
  vel_loop_M0.P = P;
  vel_loop_M0.I = I;
  vel_loop_M0.D = D;
  vel_loop_M0.output_ramp = ramp;
  vel_loop_M0.limit = limit;
}
/** @brief 更新 M0 角度环 P/I/D、输出变化率和输出限幅。 */
void QB_M0_SET_ANGLE_PID(float P, float I, float D, float ramp, float limit) {
  angle_loop_M0.P = P;
  angle_loop_M0.I = I;
  angle_loop_M0.D = D;
  angle_loop_M0.output_ramp = ramp;
  angle_loop_M0.limit = limit;
}
/** @brief 更新 M0 电流环 P/I/D 和输出变化率，输出限幅保持不变。 */
void QB_M0_SET_CURRENT_PID(float P, float I, float D, float ramp) {
  current_loop_M0.P = P;
  current_loop_M0.I = I;
  current_loop_M0.D = D;
  current_loop_M0.output_ramp = ramp;
}
/** @brief 更新 M1 速度环 P/I/D、输出变化率和输出限幅。 */
void QB_M1_SET_VEL_PID(float P, float I, float D, float ramp, float limit) {
  vel_loop_M1.P = P;
  vel_loop_M1.I = I;
  vel_loop_M1.D = D;
  vel_loop_M1.output_ramp = ramp;
  vel_loop_M1.limit = limit;
}
/** @brief 更新 M1 角度环 P/I/D、输出变化率和输出限幅。 */
void QB_M1_SET_ANGLE_PID(float P, float I, float D, float ramp, float limit) {
  angle_loop_M1.P = P;
  angle_loop_M1.I = I;
  angle_loop_M1.D = D;
  angle_loop_M1.output_ramp = ramp;
  angle_loop_M1.limit = limit;
}
/** @brief 更新 M1 电流环 P/I/D 和输出变化率，输出限幅保持不变。 */
void QB_M1_SET_CURRENT_PID(float P, float I, float D, float ramp) {
  current_loop_M1.P = P;
  current_loop_M1.I = I;
  current_loop_M1.D = D;
  current_loop_M1.output_ramp = ramp;
}

/** @brief 输入 M0 速度误差，返回速度环电流目标。 */
float QB_M0_VEL_PID(float error) {
  return vel_loop_M0(error);
}
/** @brief 输入 M0 角度误差，返回角度环速度目标。 */
float QB_M0_ANGLE_PID(float error) {
  return angle_loop_M0(error);
}
/** @brief 输入 M1 速度误差，返回速度环电流目标。 */
float QB_M1_VEL_PID(float error) {
  return vel_loop_M1(error);
}
/** @brief 输入 M1 角度误差，返回角度环速度目标。 */
float QB_M1_ANGLE_PID(float error) {
  return angle_loop_M1(error);
}

/** @brief 使用 fmod 将任意角度归一化到 [0, 2π)，负角度加 2π。 */
float QB_normalizeAngle(float angle) {
  return QB_mathNormalizeAngle(angle);
}

/**
 * @brief 将 M0 三相相电压转换为占空比并写入 LEDC。
 * @note 相电压限制在 0..母线电压，占空比限制在 0..1。
 */
void QB_M0_setPwm(float Ua, float Ub, float Uc) {
  // 非有限电压或非法母线电压一律输出零占空比，避免 NaN 转换为整数。
  if (!isfinite(Ua) || !isfinite(Ub) || !isfinite(Uc) ||
      !isfinite(voltage_power_supply) || voltage_power_supply <= 0.0f) {
    ledcWrite(qiaobi_config::kM0PwmPins[0], 0);
    ledcWrite(qiaobi_config::kM0PwmPins[1], 0);
    ledcWrite(qiaobi_config::kM0PwmPins[2], 0);
    return;
  }
  Ua = _constrain(Ua, 0.0f, voltage_power_supply);
  Ub = _constrain(Ub, 0.0f, voltage_power_supply);
  Uc = _constrain(Uc, 0.0f, voltage_power_supply);

  float dc_a = _constrain(Ua / voltage_power_supply, 0.0f, 1.0f);
  float dc_b = _constrain(Ub / voltage_power_supply, 0.0f, 1.0f);
  float dc_c = _constrain(Uc / voltage_power_supply, 0.0f, 1.0f);

  // Arduino-ESP32 3.x 按 GPIO 写入，通道在 QB_Vbus() 中绑定。
  ledcWrite(qiaobi_config::kM0PwmPins[0], static_cast<uint32_t>(dc_a * qiaobi_config::kPwmMaxDuty));
  ledcWrite(qiaobi_config::kM0PwmPins[1], static_cast<uint32_t>(dc_b * qiaobi_config::kPwmMaxDuty));
  ledcWrite(qiaobi_config::kM0PwmPins[2], static_cast<uint32_t>(dc_c * qiaobi_config::kPwmMaxDuty));
}

/** @brief 将 M1 三相相电压转换为占空比并写入对应的三个 LEDC 通道。 */
void QB_M1_setPwm(float Ua, float Ub, float Uc) {
  if (!isfinite(Ua) || !isfinite(Ub) || !isfinite(Uc) ||
      !isfinite(voltage_power_supply) || voltage_power_supply <= 0.0f) {
    ledcWrite(qiaobi_config::kM1PwmPins[0], 0);
    ledcWrite(qiaobi_config::kM1PwmPins[1], 0);
    ledcWrite(qiaobi_config::kM1PwmPins[2], 0);
    return;
  }
  Ua = _constrain(Ua, 0.0f, voltage_power_supply);
  Ub = _constrain(Ub, 0.0f, voltage_power_supply);
  Uc = _constrain(Uc, 0.0f, voltage_power_supply);

  float dc_a = _constrain(Ua / voltage_power_supply, 0.0f, 1.0f);
  float dc_b = _constrain(Ub / voltage_power_supply, 0.0f, 1.0f);
  float dc_c = _constrain(Uc / voltage_power_supply, 0.0f, 1.0f);

  ledcWrite(qiaobi_config::kM1PwmPins[0], static_cast<uint32_t>(dc_a * qiaobi_config::kPwmMaxDuty));
  ledcWrite(qiaobi_config::kM1PwmPins[1], static_cast<uint32_t>(dc_b * qiaobi_config::kPwmMaxDuty));
  ledcWrite(qiaobi_config::kM1PwmPins[2], static_cast<uint32_t>(dc_c * qiaobi_config::kPwmMaxDuty));
}

/**
 * @brief 根据 M0 q 轴电压和电角度计算七段式 SVPWM 占空比。
 * @param Uq q 轴电压，单位 V；负值通过反转电角度实现反向力矩
 * @param angle_el 电角度，单位 rad
 */
void QB_M0_setTorque(float Uq, float angle_el) {
  float duties[3] = {0.0f, 0.0f, 0.0f};
  if (!QB_computeSvpwmDuties(Uq, angle_el, voltage_power_supply, duties)) {
    qbLatchSafetyFault("Invalid SVPWM input");
    QB_M0_setPwm(0.0f, 0.0f, 0.0f);
    return;
  }
  QB_M0_setPwm(duties[0] * voltage_power_supply, duties[1] * voltage_power_supply,
            duties[2] * voltage_power_supply);
}

/** @brief M1 的七段式 SVPWM 实现，计算流程和坐标约定与 M0 完全一致。 */
void QB_M1_setTorque(float Uq, float angle_el) {
  float duties[3] = {0.0f, 0.0f, 0.0f};
  if (!QB_computeSvpwmDuties(Uq, angle_el, voltage_power_supply, duties)) {
    qbLatchSafetyFault("Invalid SVPWM input");
    QB_M1_setPwm(0.0f, 0.0f, 0.0f);
    return;
  }
  QB_M1_setPwm(duties[0] * voltage_power_supply, duties[1] * voltage_power_supply,
            duties[2] * voltage_power_supply);
}

/** @brief 在 PWM 已初始化为零占空比后使能驱动器。 */
void QB_enable() {
  if (g_safety_fault || !g_pwm_ready) return;
  pinMode(qiaobi_config::kEnablePin, OUTPUT);
  // 先写无效电平，再拉高有效电平，避免使能边沿前状态不确定。
  digitalWrite(qiaobi_config::kEnablePin, !qiaobi_config::kEnableActiveLevel);
  digitalWrite(qiaobi_config::kEnablePin, qiaobi_config::kEnableActiveLevel);
  g_driver_enabled = true;
}

/** @brief 禁用驱动器、清零六路 PWM，并复位全部控制环和滤波状态。 */
void QB_disable() {
  g_driver_enabled = false;
  pinMode(qiaobi_config::kEnablePin, OUTPUT);
  digitalWrite(qiaobi_config::kEnablePin, !qiaobi_config::kEnableActiveLevel);
  QB_M0_setPwm(0.0f, 0.0f, 0.0f);
  QB_M1_setPwm(0.0f, 0.0f, 0.0f);
  qbStopTargets();

  vel_loop_M0.reset();
  angle_loop_M0.reset();
  current_loop_M0.reset();
  vel_loop_M1.reset();
  angle_loop_M1.reset();
  current_loop_M1.reset();
  M0_Vel_Flt.reset();
  M1_Vel_Flt.reset();
  M0_Curr_Flt.reset();
  M1_Curr_Flt.reset();
}

/** @brief 查询安全故障锁存状态。 */
bool QB_isFaulted() {
  return g_safety_fault;
}

/** @brief 获取当前安全故障原因。 */
const char* QB_faultReason() {
  return g_safety_fault_reason;
}

/** @brief 锁存安全故障：停止输出、关闭驱动器并打印一次故障原因。 */
static void qbLatchSafetyFault(const char* reason) {
  if (g_safety_fault) return;
  g_safety_fault = true;
  g_safety_fault_reason = reason;
  if (strstr(reason, "overcurrent") != nullptr) {
    g_safety_recovery_guide = "STOP/power off first; check for short circuits, load, and the OC threshold; after resolving the fault, power cycle or send CLEAR";
  } else if (strstr(reason, "encoder") != nullptr) {
    g_safety_recovery_guide = "Power off and check encoder power, SDA/SCL wiring, pull-ups, and address; power cycle to reinitialize";
  } else if (strstr(reason, "alignment") != nullptr) {
    g_safety_recovery_guide = "Power off and check pole pairs, phase sequence, and mechanical binding; allow safe rotation, then power cycle or use ALIGN";
  } else if (strstr(reason, "current sensing") != nullptr || strstr(reason, "SVPWM") != nullptr) {
    g_safety_recovery_guide = "Power off and check the ADC, shunt resistors, amplifier gain, and bus voltage settings";
  } else {
    g_safety_recovery_guide = "Power off and resolve the abnormal condition; confirm mechanical safety before powering on again; use FAULT? to query again";
  }
  qbStopTargets();
  g_system_ready = false;
  QB_disable();
  Serial.printf("SAFETY FAULT: %s\nRECOVERY GUIDE: %s\n", reason, g_safety_recovery_guide);
}

/**
 * @brief 释放复位期间可能拉住 SDA 的 I²C 从机。
 * @note ESP32 在 I²C 读取中途复位（如烧录）时，AS5600 可能停在发送中途并拉低 SDA；
 *       主机复位不会释放它。这里 bit-bang 最多 9 个 SCL 脉冲让从机走完剩余位，
 *       再补一个 STOP 条件使总线回到空闲，随后才交给 Wire 驱动。
 */
static void qbI2cBusRecover(int sda_pin, int scl_pin) {
  pinMode(sda_pin, INPUT_PULLUP);
  pinMode(scl_pin, OUTPUT_OPEN_DRAIN);
  digitalWrite(scl_pin, HIGH);
  delayMicroseconds(5);
  for (int i = 0; i < 9 && digitalRead(sda_pin) == LOW; ++i) {
    digitalWrite(scl_pin, LOW);
    delayMicroseconds(5);
    digitalWrite(scl_pin, HIGH);
    delayMicroseconds(5);
  }
  pinMode(sda_pin, OUTPUT_OPEN_DRAIN);
  digitalWrite(sda_pin, LOW);
  delayMicroseconds(5);
  digitalWrite(scl_pin, HIGH);
  delayMicroseconds(5);
  digitalWrite(sda_pin, HIGH);
  delayMicroseconds(5);
  pinMode(sda_pin, INPUT);
  pinMode(scl_pin, INPUT);
}

/**
 * @brief 初始化双电机运行所需的全部外设。
 * @param power_supply 实际驱动器母线电压，单位 V，用于占空比换算和速度环限幅
 * @note 两路电流采样各校准 1000 次，因此初始化会有约 2 s 延时。
 */
void QB_Vbus(float power_supply) {
  // 初始化期间保持驱动器禁用，所有 PWM 绑定完成并清零后才允许 main 使能。
  pinMode(qiaobi_config::kEnablePin, OUTPUT);
  digitalWrite(qiaobi_config::kEnablePin, !qiaobi_config::kEnableActiveLevel);

  if (!isfinite(power_supply) || power_supply <= 0.0f) {
    qbLatchSafetyFault("Invalid bus voltage parameter");
    return;
  }
  voltage_power_supply = power_supply;
  g_aligned[0] = g_aligned[1] = false;
  pinMode(qiaobi_config::kM0PwmPins[0], OUTPUT);
  pinMode(qiaobi_config::kM0PwmPins[1], OUTPUT);
  pinMode(qiaobi_config::kM0PwmPins[2], OUTPUT);
  pinMode(qiaobi_config::kM1PwmPins[0], OUTPUT);
  pinMode(qiaobi_config::kM1PwmPins[1], OUTPUT);
  pinMode(qiaobi_config::kM1PwmPins[2], OUTPUT);

  // 为两路电机绑定六个 LEDC 通道，频率和分辨率由 qiaobi_config.h 统一设置。
  for (int i = 0; i < 3; i++) {
    ledcAttachChannel(qiaobi_config::kM0PwmPins[i], qiaobi_config::kPwmFrequencyHz, qiaobi_config::kPwmResolutionBits, qiaobi_config::kM0PwmChannels[i]);
    ledcAttachChannel(qiaobi_config::kM1PwmPins[i], qiaobi_config::kPwmFrequencyHz, qiaobi_config::kPwmResolutionBits, qiaobi_config::kM1PwmChannels[i]);
  }
  // 明确输出零占空比，随后才允许使能驱动器。
  QB_M0_setPwm(0.0f, 0.0f, 0.0f);
  QB_M1_setPwm(0.0f, 0.0f, 0.0f);
  g_pwm_ready = true;
  Serial.println("PWM initialization complete");

  // ADC 衰减/位宽在 QiaoBiCurrentSense::configureADCInline 中按通道直接配置，
  // 不再使用 Arduino analogRead 全局设置。

  // 使用两个独立 I²C 总线初始化两路 AS5600，任一路失败都禁止运行。
  // 先做总线恢复，释放烧录/复位中途可能拉住 SDA 的从机。
  qbI2cBusRecover(qiaobi_config::kM0I2cSdaPin, qiaobi_config::kM0I2cSclPin);
  qbI2cBusRecover(qiaobi_config::kM1I2cSdaPin, qiaobi_config::kM1I2cSclPin);
  const bool encoder0_ok = S0.Sensor_init(qiaobi_config::kM0I2cBus,
                                          qiaobi_config::kM0I2cSdaPin,
                                          qiaobi_config::kM0I2cSclPin,
                                          qiaobi_config::kI2cFrequencyHz);
  const bool encoder1_ok = S1.Sensor_init(qiaobi_config::kM1I2cBus,
                                          qiaobi_config::kM1I2cSdaPin,
                                          qiaobi_config::kM1I2cSclPin,
                                          qiaobi_config::kI2cFrequencyHz);
  if (!encoder0_ok || !encoder1_ok) {
    qbLatchSafetyFault("encoder initialization failed");
    return;
  }
  Serial.println("Encoder initialization complete");

  // 速度环限幅跟随目标电流限幅，避免积分饱和；电流环限制在 SVPWM 线性区内。
  vel_loop_M0 = QiaoBiPIDController(qiaobi_config::kDefaultVelocityP, qiaobi_config::kDefaultVelocityI, qiaobi_config::kDefaultVelocityD, qiaobi_config::kDefaultVelocityRamp, qiaobi_config::kMaxTargetCurrentA);
  vel_loop_M1 = QiaoBiPIDController(qiaobi_config::kDefaultVelocityP, qiaobi_config::kDefaultVelocityI, qiaobi_config::kDefaultVelocityD, qiaobi_config::kDefaultVelocityRamp, qiaobi_config::kMaxTargetCurrentA);
  const float current_limit = voltage_power_supply * qiaobi_config::kSvpwmLinearModulationRatio;
  current_loop_M0 = QiaoBiPIDController(qiaobi_config::kDefaultCurrentP, qiaobi_config::kDefaultCurrentI, qiaobi_config::kDefaultCurrentD, qiaobi_config::kDefaultCurrentRamp, current_limit);
  current_loop_M1 = QiaoBiPIDController(qiaobi_config::kDefaultCurrentP, qiaobi_config::kDefaultCurrentI, qiaobi_config::kDefaultCurrentD, qiaobi_config::kDefaultCurrentRamp, current_limit);

  // PWM 已清零且驱动器仍禁用，可安全完成两路 ADC 零偏校准。
  CS_M0.init();
  CS_M1.init();
}

/** @brief 由 M0 机械角、磁极对数、方向和零电角度计算归一化电角度。 */
float QB_M0_electricalAngle() {
  return QB_normalizeAngle((float)(M0_DIR * M0_PP) * S0.getMechanicalAngle() - S0_zero_electric_angle);
}

/** @brief 由 M1 机械角、磁极对数、方向和零电角度计算归一化电角度。 */
float QB_M1_electricalAngle() {
  return QB_normalizeAngle((float)(M1_DIR * M1_PP) * S1.getMechanicalAngle() - S1_zero_electric_angle);
}

/** @brief 检查对齐期间原始相电流是否有限且未超过软件过流阈值。 */
static bool qbAlignmentCurrentWithinLimit(QiaoBiCurrentSense& current_sense, float current_limit) {
  current_sense.getPhaseCurrents();
  const float peak_a = fabs(current_sense.current_a);
  const float peak_b = fabs(current_sense.current_b);
  const float peak_c = fabs(current_sense.current_c);
  const float peak = peak_a > peak_b ? peak_a : peak_b;
  const float overall_peak = peak > peak_c ? peak : peak_c;
  return isfinite(overall_peak) && overall_peak <= current_limit;
}

/**
 * @brief 施加固定方向力矩使 M0 转子对齐，再记录零电角度。
 * @param _PP 电机磁极对数
 * @param _DIR 电机/编码器方向，1 或 -1
 * @return 编码器通信和对齐电流均正常时返回 true
 */
bool QB_M0_alignSensor(int _PP, int _DIR) {
  if (g_safety_fault || !S0.isHealthy() || _PP <= 0 || (_DIR != 1 && _DIR != -1)) {
    qbLatchSafetyFault("M0 alignment parameters or encoder fault");
    return false;
  }
  M0_PP = _PP;
  M0_DIR = _DIR;
  const double angle_before = S0.getAngle();
  QB_M0_setTorque(qiaobi_config::kAlignVoltage, _3PI_2);
  delay(qiaobi_config::kAlignSettleTimeMs);
  S0.Sensor_update();
  const double movement = fabs(S0.getAngle() - angle_before);
  if (!S0.isHealthy() || !qbAlignmentCurrentWithinLimit(CS_M0, g_over_current_limit[0]) ||
      movement > qiaobi_config::kAlignMaxMovementRad) {
    qbLatchSafetyFault("M0 alignment failed");
    return false;
  }
  S0_zero_electric_angle = QB_M0_electricalAngle();
  QB_M0_setTorque(0, _3PI_2);
  Serial.print("M0 zero electrical angle: ");
  Serial.println(S0_zero_electric_angle);
  g_aligned[0] = true;
  return true;
}

/** @brief M1 编码器对齐流程：施加力矩、检查通信与电流、记录零电角度后撤去力矩。 */
bool QB_M1_alignSensor(int _PP, int _DIR) {
  if (g_safety_fault || !S1.isHealthy() || _PP <= 0 || (_DIR != 1 && _DIR != -1)) {
    qbLatchSafetyFault("M1 alignment parameters or encoder fault");
    return false;
  }
  M1_PP = _PP;
  M1_DIR = _DIR;
  const double angle_before = S1.getAngle();
  QB_M1_setTorque(qiaobi_config::kAlignVoltage, _3PI_2);
  delay(qiaobi_config::kAlignSettleTimeMs);
  S1.Sensor_update();
  const double movement = fabs(S1.getAngle() - angle_before);
  if (!S1.isHealthy() || !qbAlignmentCurrentWithinLimit(CS_M1, g_over_current_limit[1]) ||
      movement > qiaobi_config::kAlignMaxMovementRad) {
    qbLatchSafetyFault("M1 alignment failed");
    return false;
  }
  S1_zero_electric_angle = QB_M1_electricalAngle();
  QB_M1_setTorque(0, _3PI_2);
  Serial.print("M1 zero electrical angle: ");
  Serial.println(S1_zero_electric_angle);
  g_aligned[1] = true;
  return true;
}

/** @brief 获取 M0 按方向修正后的累计机械角度，单位 rad。 */
double QB_M0_Angle() {
  return M0_DIR * S0.getAngle();
}
/** @brief 获取 M1 按方向修正后的累计机械角度，单位 rad。 */
double QB_M1_Angle() {
  return M1_DIR * S1.getAngle();
}

/**
 * @brief 使用两相电流执行 Clarke/Park 变换并返回 q 轴电流。
 * @param current_a A 相电流，单位 A
 * @param current_b B 相电流，单位 A
 * @param angle_el 当前电角度，单位 rad
 * @return q 轴电流 Iq，单位 A
 */
float QB_calculateIq(float current_a, float current_b, float angle_el) {
  return QB_mathCalculateIq(current_a, current_b, angle_el);
}

/** @brief 获取 M0 原始 Iq 并经过电流低通滤波，返回单位 A。 */
float QB_M0_Current() {
  float I_q_M0_ori = QB_calculateIq(CS_M0.current_a, CS_M0.current_b, QB_M0_electricalAngle());
  float I_q_M0_flit = M0_Curr_Flt(I_q_M0_ori);
  return I_q_M0_flit;
}

/** @brief 获取 M1 原始 Iq 并经过电流低通滤波，返回单位 A。 */
float QB_M1_Current() {
  float I_q_M1_ori = QB_calculateIq(CS_M1.current_a, CS_M1.current_b, QB_M1_electricalAngle());
  float I_q_M1_flit = M1_Curr_Flt(I_q_M1_ori);
  return I_q_M1_flit;
}

/** @brief 获取 M0 角速度并按电机方向修正后低通滤波，返回单位 rad/s。 */
float QB_M0_Velocity() {
  float vel_M0_ori = S0.getVelocity();
  float vel_M0_flit = M0_Vel_Flt(M0_DIR * vel_M0_ori);
  return vel_M0_flit;
}

/** @brief 获取 M1 角速度并按电机方向修正后低通滤波，返回单位 rad/s。 */
float QB_M1_Velocity() {
  float vel_M1_ori = S1.getVelocity();
  float vel_M1_flit = M1_Vel_Flt(M1_DIR * vel_M1_ori);
  return vel_M1_flit;
}

//==============串口接收==============
static uint32_t g_last_command_ms = 0;   //!< 最近一次有效串口命令时刻
static bool g_command_received = false;   //!< 是否收到过有效命令

/**
 * @brief 使用固定长度缓冲接收换行结尾的串口命令。
 * @return 本次调用中最后一条完整命令；没有完整命令时返回空字符串
 * @note 每条完整命令立即处理，支持一次粘贴多条；裸浮点数保持旧协议。
 */
String QB_serialReceiveUserCommand() {
  static char buffer[qiaobi_config::kSerialCommandBufferSize];
  static uint8_t length = 0;
  static bool dropping = false;
  String command = "";

  while (Serial.available()) {
    const char in_char = (char)Serial.read();
    if (in_char == '\n') {
      if (dropping) {
        Serial.printf("ERR command exceeds %u bytes; discarded through newline\n",
                      static_cast<unsigned>(sizeof(buffer) - 1));
      } else {
        buffer[length] = '\0';
        if (strcmp(buffer, "PING") == 0) {
          // 高频保活走无堆分配快路径，不进入完整命令解析。
          QB_noteCommand();
        } else {
          command = buffer;
          if (command.length() > 0) QB_handleCommand(command.c_str());
        }
      }
      length = 0;
      dropping = false;
    } else if (!dropping) {
      if (length < sizeof(buffer) - 1) {
        buffer[length++] = in_char;
      } else {
        // 超长命令直接丢弃到换行，避免固定缓冲溢出和堆分配。
        dropping = true;
        length = 0;
      }
    }
  }
  // 本轮积压的 GET 只应答一次，避免突发状态打印阻塞发送并卡停控制环。
  QB_flushPendingGet();
  return command;
}

/** @brief 记录串口活动；启用失联保护时每条完整命令都可刷新计时。 */
void QB_noteCommand() {
  g_last_command_ms = millis();
  g_command_received = true;
}

/** @brief 返回共享电流目标；默认保持到新命令或发送 0，单位 A。 */
float QB_serialMotorTarget() {
  // 默认关闭超时停止，便于单次输入后持续运行；需要失联保护时可启用。
  if (g_timeout_enabled && g_command_received &&
      (uint32_t)(millis() - g_last_command_ms) > g_timeout_ms) {
    qbStopTargets();
  }
  return M0_target;
}

//================简易接口函数================
/** @brief M0 电流闭环：目标电流减去反馈 Iq，经 PID 得到 q 轴电压后执行 SVPWM。 */
void QB_M0_setTorque(float Target)  //电流力矩环
{
  QB_M0_setTorque(current_loop_M0(Target - QB_M0_Current()), QB_M0_electricalAngle());
}

/** @brief M1 电流闭环：目标电流减去反馈 Iq，经 PID 得到 q 轴电压后执行 SVPWM。 */
void QB_M1_setTorque(float Target)  //电流力矩环
{
  QB_M1_setTorque(current_loop_M1(Target - QB_M1_Current()), QB_M1_electricalAngle());
}

/** @brief M0 位置-速度-电流三级闭环；位置 rad 误差直入角度环，逐级生成速度/电流目标。 */
void QB_M0_set_Velocity_Angle(float Target)  //角度-速度-力 位置闭环
{
  QB_M0_setTorque(QB_M0_VEL_PID(QB_M0_ANGLE_PID(Target - QB_M0_Angle()) - QB_M0_Velocity()));
}

/** @brief M1 位置-速度-电流三级闭环；位置 rad 误差直入角度环，逐级生成速度/电流目标。 */
void QB_M1_set_Velocity_Angle(float Target)  //角度-速度-力 位置闭环
{
  QB_M1_setTorque(QB_M1_VEL_PID(QB_M1_ANGLE_PID(Target - QB_M1_Angle()) - QB_M1_Velocity()));
}

/** @brief M0 速度-电流闭环；rad/s 误差直接交给速度 PID。 */
void QB_M0_setVelocity(float Target)  //速度闭环
{
  QB_M0_setTorque(QB_M0_VEL_PID(Target - QB_M0_Velocity()));
}

/** @brief M1 速度-电流闭环；rad/s 误差直接交给速度 PID。 */
void QB_M1_setVelocity(float Target)  //速度闭环
{
  QB_M1_setTorque(QB_M1_VEL_PID(Target - QB_M1_Velocity()));
}

/** @brief M0 位置-电流闭环；角度 PID 输出直接作为电流目标，误差单位 rad。 */
void QB_M0_set_Force_Angle(float Target)  //力位闭环
{
  QB_M0_setTorque(QB_M0_ANGLE_PID(Target - QB_M0_Angle()));
}

/** @brief M1 位置-电流闭环；角度 PID 输出直接作为电流目标，误差单位 rad。 */
void QB_M1_set_Force_Angle(float Target)  //力位闭环
{
  QB_M1_setTorque(QB_M1_ANGLE_PID(Target - QB_M1_Angle()));
}

/** @brief 每个 FOC 循环先更新两路编码器，再读取电流并执行安全监测。 */
void QB_runFOC() {
  //====传感器更新====
  S0.Sensor_update();
  S1.Sensor_update();
  CS_M0.getPhaseCurrents();
  CS_M1.getPhaseCurrents();

  // 编码器连续读取失败达到阈值后锁存故障，立即封锁 PWM。
  if (!S0.isHealthy() || !S1.isHealthy()) {
    qbLatchSafetyFault("encoder communication fault");
    return;
  }

  const float peak0a = fabs(CS_M0.current_a);
  const float peak0b = fabs(CS_M0.current_b);
  const float peak1a = fabs(CS_M1.current_a);
  const float peak1b = fabs(CS_M1.current_b);
  const float peaks[2] = {peak0a > peak0b ? peak0a : peak0b,
                          peak1a > peak1b ? peak1a : peak1b};
  if (!isfinite(peaks[0]) || !isfinite(peaks[1])) {
    qbLatchSafetyFault("current sensing fault");
    return;
  }

  // 两路独立连续计数，保持原 3 周期去抖语义，阈值可在线分别设置。
  static uint8_t overcurrent_cycles[2] = {0, 0};
  for (int motor = 0; motor < 2; ++motor) {
    if (peaks[motor] > g_over_current_limit[motor]) {
      if (overcurrent_cycles[motor] < qiaobi_config::kOverCurrentDebounceCycles) {
        overcurrent_cycles[motor]++;
      }
      if (overcurrent_cycles[motor] >= qiaobi_config::kOverCurrentDebounceCycles) {
        qbLatchSafetyFault(motor == 0 ? "M0 software overcurrent protection" : "M1 software overcurrent protection");
        return;
      }
    } else {
      overcurrent_cycles[motor] = 0;
    }
  }

  // 超速保护默认关闭；只有显式设置阈值时才每周期计算速度。
  if (g_max_velocity[0] > 0.0f && fabs(QB_M0_Velocity()) > g_max_velocity[0]) {
    qbLatchSafetyFault("M0 overspeed protection");
  } else if (g_max_velocity[1] > 0.0f && fabs(QB_M1_Velocity()) > g_max_velocity[1]) {
    qbLatchSafetyFault("M1 overspeed protection");
  }
}

//================运行参数、模式与安全状态================
namespace {
QiaoBiPIDController* qbCurrentPid(int motor) {
  return motor == 0 ? &current_loop_M0 : &current_loop_M1;
}
QiaoBiPIDController* qbVelocityPid(int motor) {
  return motor == 0 ? &vel_loop_M0 : &vel_loop_M1;
}
QiaoBiPIDController* qbAnglePid(int motor) {
  return motor == 0 ? &angle_loop_M0 : &angle_loop_M1;
}
QiaoBiPidSnapshot qbPidSnapshot(const QiaoBiPIDController& pid) {
  return {pid.P, pid.I, pid.D, pid.output_ramp, pid.limit};
}
void qbResetMotorState(int motor) {
  qbCurrentPid(motor)->reset();
  qbVelocityPid(motor)->reset();
  qbAnglePid(motor)->reset();
  (motor == 0 ? &M0_Vel_Flt : &M1_Vel_Flt)->reset();
  (motor == 0 ? &M0_Curr_Flt : &M1_Curr_Flt)->reset();
}
bool qbTargetsAreStopped() {
  return !g_target_active[0] && !g_target_active[1];
}
void qbRestoreDriverIfNeeded(bool was_enabled) {
  if (was_enabled && g_system_ready && !g_safety_fault) QB_enable();
}

constexpr uint32_t kConfigMagic = 0x464f4331;  // FOC1
constexpr uint32_t kAlignmentMagic = 0x464f4131;  // FOA1
struct PidRecord {
  float values[5];
};
struct StoredConfig {
  uint32_t crc;
  uint32_t magic;
  uint32_t version;
  uint32_t size;
  float vbus;
  float target_limit;
  float over_current[2];
  float max_velocity[2];
  uint32_t timeout_ms;
  uint32_t report_interval;
  uint8_t timeout_enabled;
  uint8_t stream_enabled;
  uint8_t extended_stream;
  uint8_t modes[2];
  PidRecord pids[2][3];
};
struct StoredAlignment {
  uint32_t crc;
  uint32_t magic;
  uint32_t version;
  uint32_t size;
  float zero_angle[2];
  int pole_pairs[2];
  int direction[2];
  float current_offset_a[2];
  float current_offset_b[2];
};

uint32_t qbDataCrc(const uint8_t* data, size_t size) {
  uint32_t crc = 2166136261u;
  for (size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    crc *= 16777619u;
  }
  return crc;
}
template <typename T>
void qbFinalizeRecord(T& record, uint32_t magic) {
  record.magic = magic;
  record.version = qiaobi_config::kConfigurationVersion;
  record.size = sizeof(T);
  record.crc = qbDataCrc(reinterpret_cast<const uint8_t*>(&record) + sizeof(record.crc),
                       sizeof(T) - sizeof(record.crc));
}
template <typename T>
bool qbValidRecord(const T& record, uint32_t magic) {
  return record.magic == magic && record.version == qiaobi_config::kConfigurationVersion &&
         record.size == sizeof(T) &&
         record.crc == qbDataCrc(reinterpret_cast<const uint8_t*>(&record) + sizeof(record.crc),
                               sizeof(T) - sizeof(record.crc));
}
StoredConfig qbCaptureConfig() {
  StoredConfig record = {};
  record.vbus = voltage_power_supply;
  record.target_limit = g_target_limit;
  memcpy(record.over_current, g_over_current_limit, sizeof(record.over_current));
  memcpy(record.max_velocity, g_max_velocity, sizeof(record.max_velocity));
  record.timeout_ms = g_timeout_ms;
  record.report_interval = g_report_interval;
  record.timeout_enabled = g_timeout_enabled ? 1 : 0;
  record.stream_enabled = g_stream_enabled ? 1 : 0;
  record.extended_stream = g_extended_stream ? 1 : 0;
  for (int motor = 0; motor < 2; ++motor) record.modes[motor] = static_cast<uint8_t>(g_modes[motor]);
  QiaoBiPIDController* pids[2][3] = {{qbCurrentPid(0), qbVelocityPid(0), qbAnglePid(0)},
                               {qbCurrentPid(1), qbVelocityPid(1), qbAnglePid(1)}};
  for (int motor = 0; motor < 2; ++motor) {
    for (int loop = 0; loop < 3; ++loop) {
      const QiaoBiPidSnapshot pid = qbPidSnapshot(*pids[motor][loop]);
      record.pids[motor][loop] = {{pid.p, pid.i, pid.d, pid.ramp, pid.limit}};
    }
  }
  qbFinalizeRecord(record, kConfigMagic);
  return record;
}
bool qbValidConfig(const StoredConfig& record) {
  if (!qbValidRecord(record, kConfigMagic) || !isfinite(record.vbus) ||
      record.vbus <= 0.0f || record.vbus > qiaobi_config::kMaxAllowedVoltageV ||
      !isfinite(record.target_limit) || record.target_limit <= 0.0f ||
      record.target_limit > qiaobi_config::kMaxAllowedTargetCurrentA ||
      record.timeout_ms < qiaobi_config::kMinCommandTimeoutMs ||
      record.timeout_ms > qiaobi_config::kMaxCommandTimeoutMs ||
      record.report_interval < qiaobi_config::kMinReportIntervalLoops ||
      record.report_interval > qiaobi_config::kMaxReportIntervalLoops ||
      record.timeout_enabled > 1 || record.stream_enabled > 1 || record.extended_stream > 1 ||
      record.modes[0] > QIAOBI_CONTROL_VELOCITY_POSITION || record.modes[1] > QIAOBI_CONTROL_VELOCITY_POSITION) {
    return false;
  }
  for (int motor = 0; motor < 2; ++motor) {
    if (!isfinite(record.over_current[motor]) ||
        record.over_current[motor] <= record.target_limit ||
        record.over_current[motor] > qiaobi_config::kMaxAllowedOverCurrentA ||
        !isfinite(record.max_velocity[motor]) || record.max_velocity[motor] < 0.0f ||
        record.max_velocity[motor] > qiaobi_config::kMaxAllowedVelocityRadS) {
      return false;
    }
    for (int loop = 0; loop < 3; ++loop) {
      for (float value : record.pids[motor][loop].values) {
        if (!isfinite(value) || value < 0.0f) return false;
      }
      const float max_limit = loop == 0
                                  ? record.vbus * qiaobi_config::kSvpwmLinearModulationRatio
                                  : (loop == 1 ? qiaobi_config::kMaxAllowedVoltageV
                                               : qiaobi_config::kMaxAllowedVelocityRadS);
      if (record.pids[motor][loop].values[0] > qiaobi_config::kMaxAllowedPidGain ||
          record.pids[motor][loop].values[1] > qiaobi_config::kMaxAllowedPidGain ||
          record.pids[motor][loop].values[2] > qiaobi_config::kMaxAllowedPidGain ||
          record.pids[motor][loop].values[3] > qiaobi_config::kMaxAllowedPidRamp ||
          record.pids[motor][loop].values[4] <= 0.0f ||
          record.pids[motor][loop].values[4] > max_limit) {
        return false;
      }
    }
  }
  return true;
}
void qbRestoreRuntimeDefaults() {
  voltage_power_supply = qiaobi_config::kPowerSupplyVoltage;
  g_target_limit = qiaobi_config::kMaxTargetCurrentA;
  g_over_current_limit[0] = g_over_current_limit[1] = qiaobi_config::kOverCurrentThresholdA;
  g_max_velocity[0] = g_max_velocity[1] = 0.0f;
  g_timeout_enabled = qiaobi_config::kSerialCommandTimeoutEnabled;
  g_timeout_ms = qiaobi_config::kSerialCommandTimeoutMs;
  g_stream_enabled = true;
  g_extended_stream = false;
  g_report_interval = qiaobi_config::kSerialReportIntervalLoops;
  for (int motor = 0; motor < 2; ++motor) {
    *qbCurrentPid(motor) = QiaoBiPIDController(qiaobi_config::kCurrentPidP,
                                       qiaobi_config::kCurrentPidI,
                                       qiaobi_config::kCurrentPidD,
                                       qiaobi_config::kCurrentPidRamp,
                                       voltage_power_supply * qiaobi_config::kSvpwmLinearModulationRatio);
    *qbVelocityPid(motor) = QiaoBiPIDController(qiaobi_config::kDefaultVelocityP,
                                        qiaobi_config::kDefaultVelocityI,
                                        qiaobi_config::kDefaultVelocityD,
                                        qiaobi_config::kDefaultVelocityRamp,
                                        qiaobi_config::kMaxTargetCurrentA);
    *qbAnglePid(motor) = QiaoBiPIDController(qiaobi_config::kDefaultAngleP,
                                     qiaobi_config::kDefaultAngleI,
                                     qiaobi_config::kDefaultAngleD,
                                     qiaobi_config::kDefaultVelocityRamp,
                                     qiaobi_config::kDefaultAngleLimit);
    g_modes[motor] = QIAOBI_CONTROL_TORQUE;
  }
  qbStopTargets();
}
}  // namespace

bool QB_setTarget(int motor, float target, bool* clamped) {
  if (motor < 0 || motor > 1 || !isfinite(target) || g_safety_fault) return false;
  float applied = _constrain(target, -g_target_limit, g_target_limit);
  if (g_modes[motor] == QIAOBI_CONTROL_VELOCITY) {
    applied = _constrain(target, -qiaobi_config::kMaxAllowedVelocityRadS,
                         qiaobi_config::kMaxAllowedVelocityRadS);
  } else if (g_modes[motor] == QIAOBI_CONTROL_POSITION ||
             g_modes[motor] == QIAOBI_CONTROL_VELOCITY_POSITION) {
    const double current_angle = motor == 0 ? QB_M0_Angle() : QB_M1_Angle();
    applied = QB_mathConstrainPositionTarget(target, current_angle,
                                              qiaobi_config::kMaxAllowedPositionRad);
  }
  if (clamped != nullptr) *clamped = fabs(applied - target) > 1.0e-6f;
  if (motor == 0) M0_target = applied;
  else M1_target = applied;
  g_target_active[motor] = applied != 0.0f;
  if (!g_target_active[motor]) qbResetMotorState(motor);
  QB_noteCommand();
  return true;
}

float QB_getTarget(int motor) {
  return motor == 0 ? M0_target : M1_target;
}

bool QB_stopMotor(int motor) {
  if (motor < 0 || motor > 1) return false;
  qbStopMotorTarget(motor);
  QB_noteCommand();
  return true;
}

bool QB_setRuntimePid(int motor, int loop, char field, float value) {
  if (motor < 0 || motor > 1 || loop < 0 || loop > 2 || !isfinite(value) ||
      value < 0.0f || g_safety_fault || !g_system_ready) {
    return false;
  }
  if ((field == 'P' || field == 'I' || field == 'D') &&
      value > qiaobi_config::kMaxAllowedPidGain) return false;
  if (field == 'R' && value > qiaobi_config::kMaxAllowedPidRamp) return false;
  if (field == 'L') {
    const float max_limit = loop == 0
                                ? voltage_power_supply * qiaobi_config::kSvpwmLinearModulationRatio
                                : (loop == 1 ? qiaobi_config::kMaxAllowedVoltageV
                                             : qiaobi_config::kMaxAllowedVelocityRadS);
    if (value <= 0.0f || value > max_limit) return false;
  }
  if (field != 'P' && field != 'I' && field != 'D' && field != 'R' && field != 'L') return false;
  QiaoBiPIDController* pid = loop == 0 ? qbCurrentPid(motor) : (loop == 1 ? qbVelocityPid(motor) : qbAnglePid(motor));
  if (field == 'P') pid->P = value;
  else if (field == 'I') pid->I = value;
  else if (field == 'D') pid->D = value;
  else if (field == 'R') pid->output_ramp = value;
  else pid->limit = value;
  pid->reset();
  return true;
}

bool QB_setRuntimeVoltage(float value) {
  if (!isfinite(value) || value <= 0.0f || value > qiaobi_config::kMaxAllowedVoltageV ||
      g_safety_fault || !g_system_ready) return false;
  voltage_power_supply = value;
  qbCurrentPid(0)->limit = qbCurrentPid(1)->limit =
      value * qiaobi_config::kSvpwmLinearModulationRatio;
  qbVelocityPid(0)->limit = qbVelocityPid(1)->limit = g_target_limit;
  qbCurrentPid(0)->reset();
  qbCurrentPid(1)->reset();
  qbVelocityPid(0)->reset();
  qbVelocityPid(1)->reset();
  return true;
}

bool QB_setTargetLimit(float value) {
  if (!isfinite(value) || value <= 0.0f ||
      value > qiaobi_config::kMaxAllowedTargetCurrentA || g_safety_fault ||
      value >= g_over_current_limit[0] || value >= g_over_current_limit[1]) return false;
  g_target_limit = value;
  qbVelocityPid(0)->limit = qbVelocityPid(1)->limit = value;
  qbVelocityPid(0)->reset();
  qbVelocityPid(1)->reset();
  if (g_modes[0] == QIAOBI_CONTROL_TORQUE) M0_target = _constrain(M0_target, -value, value);
  if (g_modes[1] == QIAOBI_CONTROL_TORQUE) M1_target = _constrain(M1_target, -value, value);
  return true;
}

bool QB_setOverCurrentLimit(int motor, float value) {
  if (motor < 0 || motor > 1 || !isfinite(value) || value <= g_target_limit ||
      value > qiaobi_config::kMaxAllowedOverCurrentA || g_safety_fault) return false;
  g_over_current_limit[motor] = value;
  return true;
}

bool QB_setMaxVelocity(int motor, float value) {
  if (motor < 0 || motor > 1 || !isfinite(value) || value < 0.0f ||
      value > qiaobi_config::kMaxAllowedVelocityRadS || g_safety_fault) return false;
  g_max_velocity[motor] = value;
  return true;
}

bool QB_setTimeout(bool enabled, uint32_t timeout_ms) {
  if (timeout_ms < qiaobi_config::kMinCommandTimeoutMs ||
      timeout_ms > qiaobi_config::kMaxCommandTimeoutMs) return false;
  g_timeout_enabled = enabled;
  g_timeout_ms = timeout_ms;
  if (enabled && g_command_received) g_last_command_ms = millis();
  return true;
}

bool QB_setControlMode(int motor, QiaoBiControlMode mode) {
  if (motor < 0 || motor > 1 || mode > QIAOBI_CONTROL_VELOCITY_POSITION ||
      g_safety_fault || !g_system_ready) return false;
  g_modes[motor] = mode;
  if (mode == QIAOBI_CONTROL_POSITION || mode == QIAOBI_CONTROL_VELOCITY_POSITION) {
    // 进入位置模式时保持当前机械位置，禁止把 0 当作绝对位置造成突然回零。
    const double current_angle = motor == 0 ? QB_M0_Angle() : QB_M1_Angle();
    if (motor == 0) M0_target = static_cast<float>(current_angle);
    else M1_target = static_cast<float>(current_angle);
    g_target_active[motor] = true;
  } else {
    qbStopMotorTarget(motor);
  }
  qbResetMotorState(motor);
  return true;
}

bool QB_setReportConfig(bool enabled, bool extended, uint32_t interval_loops) {
  if (interval_loops < qiaobi_config::kMinReportIntervalLoops ||
      interval_loops > qiaobi_config::kMaxReportIntervalLoops) return false;
  g_stream_enabled = enabled;
  g_extended_stream = extended;
  g_report_interval = interval_loops;
  return true;
}

QiaoBiRuntimeSnapshot QB_runtimeSnapshot() {
  QiaoBiRuntimeSnapshot state = {};
  state.vbus = NAN;
  state.configured_voltage = voltage_power_supply;
  state.target_limit = g_target_limit;
  memcpy(state.over_current_limit, g_over_current_limit, sizeof(state.over_current_limit));
  memcpy(state.max_velocity, g_max_velocity, sizeof(state.max_velocity));
  state.timeout_enabled = g_timeout_enabled;
  state.timeout_ms = g_timeout_ms;
  state.stream_enabled = g_stream_enabled;
  state.extended_stream = g_extended_stream;
  state.report_interval_loops = g_report_interval;
  state.faulted = g_safety_fault;
  state.ready = g_system_ready;
  state.enabled = g_driver_enabled;
  state.fault_reason = g_safety_fault_reason;
  state.recovery_guide = g_safety_recovery_guide;
  state.targets[0] = M0_target;
  state.targets[1] = M1_target;
  memcpy(state.target_active, g_target_active, sizeof(state.target_active));
  memcpy(state.modes, g_modes, sizeof(state.modes));
  for (int motor = 0; motor < 2; ++motor) {
    state.current_pid[motor] = qbPidSnapshot(*qbCurrentPid(motor));
    state.velocity_pid[motor] = qbPidSnapshot(*qbVelocityPid(motor));
    state.angle_pid[motor] = qbPidSnapshot(*qbAnglePid(motor));
  }
  state.cycle_max_us = g_cycle_max_us;
  state.cycle_average_us = g_cycle_average_us;
  state.cycle_overruns = g_cycle_overruns;
  return state;
}

bool QB_requestClearFault() {
  if (!g_safety_fault || !S0.isHealthy() || !S1.isHealthy() ||
      !qbTargetsAreStopped()) return false;
  g_safety_fault = false;
  g_safety_fault_reason = "";
  g_safety_recovery_guide = "";
  g_system_ready = false;
  g_aligned[0] = g_aligned[1] = false;
  QB_disable();
  return true;
}

bool QB_calibrateCurrentOffsets() {
  if (g_safety_fault || !qbTargetsAreStopped()) return false;
  const bool was_enabled = g_driver_enabled;
  QB_disable();
  Serial.println("Starting current offset calibration: confirm the mechanism is unloaded and the driver is disabled");
  CS_M0.init();
  CS_M1.init();
  if (!isfinite(CS_M0.offset_ia) || !isfinite(CS_M0.offset_ib) ||
      !isfinite(CS_M1.offset_ia) || !isfinite(CS_M1.offset_ib) ||
      CS_M0.offset_ia < 0.0f || CS_M0.offset_ia > qiaobi_config::kAdcReferenceVoltage ||
      CS_M0.offset_ib < 0.0f || CS_M0.offset_ib > qiaobi_config::kAdcReferenceVoltage ||
      CS_M1.offset_ia < 0.0f || CS_M1.offset_ia > qiaobi_config::kAdcReferenceVoltage ||
      CS_M1.offset_ib < 0.0f || CS_M1.offset_ib > qiaobi_config::kAdcReferenceVoltage) {
    qbLatchSafetyFault("current offset calibration failed");
    return false;
  }
  qbRestoreDriverIfNeeded(was_enabled);
  Serial.println("Current offset calibration complete; SAVE ALIGN saves both offsets and zero electrical angles");
  return true;
}

bool QB_alignRuntime(int motor) {
  if (g_safety_fault || !g_pwm_ready || motor < 0 || motor > 2 ||
      !qbTargetsAreStopped()) return false;
  QB_disable();
  QB_enable();
  const bool ok0 = motor == 1 || QB_M0_alignSensor(M0_PP, M0_DIR);
  const bool ok1 = motor == 0 || QB_M1_alignSensor(M1_PP, M1_DIR);
  if (!ok0 || !ok1) {
    g_system_ready = false;
    QB_disable();
    return false;
  }
  g_system_ready = g_aligned[0] && g_aligned[1];
  return g_system_ready;
}

bool QB_zeroPosition(int motor) {
  if (motor < 0 || motor > 1 || !g_system_ready || g_safety_fault || !qbTargetsAreStopped()) return false;
  (motor == 0 ? S0 : S1).zeroAngle();
  if (motor == 0) M0_target = 0.0f;
  else M1_target = 0.0f;
  qbResetMotorState(motor);
  return true;
}

bool QB_saveConfig() {
  if (g_safety_fault || !qbTargetsAreStopped()) return false;
  const StoredConfig record = qbCaptureConfig();
  const bool was_enabled = g_driver_enabled;
  QB_disable();
  bool ok = false;
  {
    Preferences preferences;
    if (preferences.begin(qiaobi_config::kPreferencesNamespace, false)) {
      ok = preferences.putBytes("config", &record, sizeof(record)) == sizeof(record);
      preferences.end();
    }
  }
  qbRestoreDriverIfNeeded(was_enabled);
  return ok;
}

bool QB_loadConfig() {
  if (g_safety_fault || !qbTargetsAreStopped()) return false;
  StoredConfig record = {};
  Preferences preferences;
  if (!preferences.begin(qiaobi_config::kPreferencesNamespace, true) ||
      preferences.getBytes("config", &record, sizeof(record)) != sizeof(record) ||
      !qbValidConfig(record)) return false;
  preferences.end();
  const bool was_enabled = g_driver_enabled;
  QB_disable();
  voltage_power_supply = record.vbus;
  g_target_limit = record.target_limit;
  memcpy(g_over_current_limit, record.over_current, sizeof(g_over_current_limit));
  memcpy(g_max_velocity, record.max_velocity, sizeof(g_max_velocity));
  g_timeout_enabled = record.timeout_enabled != 0;
  g_timeout_ms = record.timeout_ms;
  g_stream_enabled = record.stream_enabled != 0;
  g_extended_stream = record.extended_stream != 0;
  g_report_interval = record.report_interval;
  for (int motor = 0; motor < 2; ++motor) {
    g_modes[motor] = static_cast<QiaoBiControlMode>(record.modes[motor]);
  }
  QiaoBiPIDController* pids[2][3] = {{qbCurrentPid(0), qbVelocityPid(0), qbAnglePid(0)},
                               {qbCurrentPid(1), qbVelocityPid(1), qbAnglePid(1)}};
  for (int motor = 0; motor < 2; ++motor) {
    for (int loop = 0; loop < 3; ++loop) {
      const float* values = record.pids[motor][loop].values;
      *pids[motor][loop] = QiaoBiPIDController(values[0], values[1], values[2], values[3], values[4]);
    }
  }
  qbRestoreDriverIfNeeded(was_enabled);
  return true;
}

bool QB_saveAlignment() {
  if (!g_system_ready || g_safety_fault || !qbTargetsAreStopped()) return false;
  StoredAlignment record = {};
  record.zero_angle[0] = S0_zero_electric_angle;
  record.zero_angle[1] = S1_zero_electric_angle;
  record.pole_pairs[0] = M0_PP;
  record.pole_pairs[1] = M1_PP;
  record.direction[0] = M0_DIR;
  record.direction[1] = M1_DIR;
  record.current_offset_a[0] = CS_M0.offset_ia;
  record.current_offset_a[1] = CS_M1.offset_ia;
  record.current_offset_b[0] = CS_M0.offset_ib;
  record.current_offset_b[1] = CS_M1.offset_ib;
  qbFinalizeRecord(record, kAlignmentMagic);
  const bool was_enabled = g_driver_enabled;
  QB_disable();
  bool ok = false;
  {
    Preferences preferences;
    if (preferences.begin(qiaobi_config::kPreferencesNamespace, false)) {
      ok = preferences.putBytes("alignment", &record, sizeof(record)) == sizeof(record);
      preferences.end();
    }
  }
  qbRestoreDriverIfNeeded(was_enabled);
  return ok;
}

bool QB_loadAlignment() {
  if (g_safety_fault || !qbTargetsAreStopped() || !S0.isHealthy() || !S1.isHealthy()) return false;
  StoredAlignment record = {};
  Preferences preferences;
  if (!preferences.begin(qiaobi_config::kPreferencesNamespace, true) ||
      preferences.getBytes("alignment", &record, sizeof(record)) != sizeof(record) ||
      !qbValidRecord(record, kAlignmentMagic)) return false;
  preferences.end();
  for (int motor = 0; motor < 2; ++motor) {
    if (!isfinite(record.zero_angle[motor]) || record.zero_angle[motor] < 0.0f ||
        record.zero_angle[motor] >= 2.0f * PI || record.pole_pairs[motor] <= 0 ||
        record.pole_pairs[motor] > 100 ||
        (record.direction[motor] != 1 && record.direction[motor] != -1) ||
        !isfinite(record.current_offset_a[motor]) || !isfinite(record.current_offset_b[motor]) ||
        record.current_offset_a[motor] < 0.0f ||
        record.current_offset_a[motor] > qiaobi_config::kAdcReferenceVoltage ||
        record.current_offset_b[motor] < 0.0f ||
        record.current_offset_b[motor] > qiaobi_config::kAdcReferenceVoltage) return false;
  }
  const bool was_enabled = g_driver_enabled;
  QB_disable();
  S0_zero_electric_angle = record.zero_angle[0];
  S1_zero_electric_angle = record.zero_angle[1];
  M0_PP = record.pole_pairs[0];
  M1_PP = record.pole_pairs[1];
  M0_DIR = record.direction[0];
  M1_DIR = record.direction[1];
  CS_M0.offset_ia = record.current_offset_a[0];
  CS_M1.offset_ia = record.current_offset_a[1];
  CS_M0.offset_ib = record.current_offset_b[0];
  CS_M1.offset_ib = record.current_offset_b[1];
  g_aligned[0] = g_aligned[1] = true;
  qbRestoreDriverIfNeeded(was_enabled);
  return true;
}

bool QB_factoryReset() {
  if (g_safety_fault || !qbTargetsAreStopped()) return false;
  const bool was_enabled = g_driver_enabled;
  QB_disable();
  bool ok = false;
  {
    Preferences preferences;
    if (preferences.begin(qiaobi_config::kPreferencesNamespace, false)) {
      ok = preferences.clear();
      preferences.end();
    }
  }
  if (!ok) {
    qbRestoreDriverIfNeeded(was_enabled);
    return false;
  }
  qbRestoreRuntimeDefaults();
  g_aligned[0] = g_aligned[1] = false;
  g_system_ready = false;
  return true;
}

bool QB_prepareRun() {
  if (g_safety_fault || !g_pwm_ready) return false;
  qbStopTargets();
  if (g_aligned[0] && g_aligned[1]) {
    QB_enable();
    g_system_ready = true;
    return true;
  }
  QB_disable();
  QB_enable();
  const bool ok0 = QB_M0_alignSensor(M0_PP, M0_DIR);
  const bool ok1 = QB_M1_alignSensor(M1_PP, M1_DIR);
  if (!ok0 || !ok1) {
    g_system_ready = false;
    QB_disable();
    return false;
  }
  g_system_ready = true;
  return true;
}

bool QB_isReady() {
  return g_system_ready && !g_safety_fault;
}

void QB_updateControl() {
  if (!QB_isReady() || !g_driver_enabled) return;
  auto qbBoundedCurrent = [](float target) {
    return _constrain(target, -g_target_limit, g_target_limit);
  };

  if (!g_target_active[0]) {
    QB_M0_setTorque(0.0f);
  } else if (g_modes[0] == QIAOBI_CONTROL_TORQUE) {
    QB_M0_setTorque(M0_target);
  } else if (g_modes[0] == QIAOBI_CONTROL_VELOCITY) {
    QB_M0_setTorque(qbBoundedCurrent(QB_M0_VEL_PID(
        M0_target - QB_M0_Velocity())));
  } else if (g_modes[0] == QIAOBI_CONTROL_POSITION) {
    QB_M0_setTorque(qbBoundedCurrent(QB_M0_ANGLE_PID(
        M0_target - QB_M0_Angle())));
  } else {
    const float velocity_target = QB_M0_ANGLE_PID(
        M0_target - QB_M0_Angle());
    QB_M0_setTorque(qbBoundedCurrent(QB_M0_VEL_PID(
        velocity_target - QB_M0_Velocity())));
  }
  if (QB_isFaulted()) return;

  if (!g_target_active[1]) {
    QB_M1_setTorque(0.0f);
  } else if (g_modes[1] == QIAOBI_CONTROL_TORQUE) {
    QB_M1_setTorque(M1_target);
  } else if (g_modes[1] == QIAOBI_CONTROL_VELOCITY) {
    QB_M1_setTorque(qbBoundedCurrent(QB_M1_VEL_PID(
        M1_target - QB_M1_Velocity())));
  } else if (g_modes[1] == QIAOBI_CONTROL_POSITION) {
    QB_M1_setTorque(qbBoundedCurrent(QB_M1_ANGLE_PID(
        M1_target - QB_M1_Angle())));
  } else {
    const float velocity_target = QB_M1_ANGLE_PID(
        M1_target - QB_M1_Angle());
    QB_M1_setTorque(qbBoundedCurrent(QB_M1_VEL_PID(
        velocity_target - QB_M1_Velocity())));
  }
}

void QB_initWatchdog() {
  if (g_watchdog_subscribed) return;
  esp_task_wdt_config_t config = {};
  config.timeout_ms = qiaobi_config::kWatchdogTimeoutS * 1000u;
  config.idle_core_mask = 0;
  config.trigger_panic = true;
  esp_err_t result = esp_task_wdt_init(&config);
  if (result == ESP_ERR_INVALID_STATE) result = ESP_OK;
  if (result == ESP_OK) result = esp_task_wdt_add(nullptr);
  if (result == ESP_OK || result == ESP_ERR_INVALID_STATE) {
    g_watchdog_subscribed = true;
    Serial.printf("loopTask watchdog enabled: %lu s\n",
                  static_cast<unsigned long>(qiaobi_config::kWatchdogTimeoutS));
  } else {
    Serial.printf("Watchdog initialization failed: %s\n", esp_err_to_name(result));
  }
}

void QB_feedWatchdog() {
  if (g_watchdog_subscribed) esp_task_wdt_reset();
}

void QB_recordCycleTime(uint32_t elapsed_us) {
  if (elapsed_us > g_cycle_max_us) g_cycle_max_us = elapsed_us;
  if (g_cycle_samples == 0) g_cycle_average_us = elapsed_us;
  else g_cycle_average_us = (g_cycle_average_us * 15u + elapsed_us) / 16u;
  if (++g_cycle_samples >= 60000u) {
    g_cycle_samples = 0;
    g_cycle_max_us = 0;
  }
  if (elapsed_us >= qiaobi_config::kControlPeriodUs) g_cycle_overruns++;
}

void QB_reportTelemetry() {
  if (!g_stream_enabled || g_safety_fault) return;
  static uint32_t count = 0;
  if (++count <= g_report_interval) return;
  count = 0;
  QbTelemetryFrame frame = {};
  frame.timestamp_ms = millis();
  frame.m0_current = QB_M0_Current();
  frame.m1_current = QB_M1_Current();
  frame.m0_angle = QB_M0_Angle();
  frame.m0_velocity = QB_M0_Velocity();
  frame.m0_target = M0_target;
  frame.extended = g_extended_stream;
  frame.faulted = g_safety_fault;
  if (g_extended_stream) {
    frame.m1_angle = QB_M1_Angle();
    frame.m1_velocity = QB_M1_Velocity();
    frame.m1_target = M1_target;
  }
  if (!qbEnsureTelemetryTask()) {
    qbPrintTelemetryDirect(frame);
    return;
  }
  if (xQueueSend(g_telemetry_queue, &frame, 0) != pdTRUE) {
    QbTelemetryFrame discarded = {};
    xQueueReceive(g_telemetry_queue, &discarded, 0);
    xQueueSend(g_telemetry_queue, &frame, 0);
  }
}

void QB_initTelemetry() {
  (void)qbEnsureTelemetryTask();
}
