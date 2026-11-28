/*
 * QiaoBi FOC
 * Copyright (C) 2026 Qiaobi
 * Based on DengFOC V0.2; Copyright (C) 灯哥 (DengFOC).
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Licensed under the GNU General Public License, version 3 or later.
 * See LICENSE and NOTICE for attribution and license terms.
 */

#ifndef QIAOBIFOC_H
#define QIAOBIFOC_H

#include <Arduino.h>
#include "qiaobi_console.h"

/**
 * @file QiaoBiFOC.h
 * @brief 双电机有感 FOC 与 SVPWM 公共接口。
 * @note 角度默认使用 rad，速度使用 rad/s，电流及力矩电压使用 A/V。
 */

// ---------- 底层 PWM 与驱动器 ----------
/** @brief 将 M0 三相相电压写入 PWM；输入单位为 V。 */
void QB_M0_setPwm(float Ua, float Ub, float Uc);
/** @brief 将 M1 三相相电压写入 PWM；输入单位为 V。 */
void QB_M1_setPwm(float Ua, float Ub, float Uc);
/** @brief 在 PWM 已初始化为零占空比后使能驱动器；存在安全故障时拒绝使能。 */
void QB_enable();
/** @brief 禁用驱动器、清零六路 PWM，并复位全部控制环和滤波状态。 */
void QB_disable();
/** @brief 查询安全故障锁存状态。 */
bool QB_isFaulted();
/** @brief 获取当前安全故障原因；无故障时返回空字符串。 */
const char* QB_faultReason();

// ---------- SVPWM 底层力矩接口 ----------
/** @brief 用 M0 电角度和 q 轴电压执行 SVPWM；Uq 单位为 V。 */
void QB_M0_setTorque(float Uq, float angle_el);
/** @brief 用 M1 电角度和 q 轴电压执行 SVPWM；Uq 单位为 V。 */
void QB_M1_setTorque(float Uq, float angle_el);

// ---------- 数学、初始化与传感器 ----------
/** @brief 将任意角度归一化到 [0, 2π)。 */
float QB_normalizeAngle(float angle);
/** @brief 设置母线电压并初始化 PWM、I²C、编码器和 ADC 电流采样。 */
void QB_Vbus(float power_supply);
/** @brief 对齐 M0 编码器；参数为磁极对数和方向，成功返回 true。 */
bool QB_M0_alignSensor(int _PP, int _DIR);
/** @brief 对齐 M1 编码器；参数为磁极对数和方向，成功返回 true。 */
bool QB_M1_alignSensor(int _PP, int _DIR);
/** @brief 获取 M0 归一化电角度，单位 rad。 */
float QB_M0_electricalAngle();
/** @brief 获取 M1 归一化电角度，单位 rad。 */
float QB_M1_electricalAngle();
/** @brief 由 A/B 相电流和电角度计算 q 轴电流，返回单位 A。 */
float QB_calculateIq(float current_a, float current_b, float angle_el);

// ---------- 串口 ----------
/** @brief 获取 M0 当前目标（力矩模式为 A）；同时检查运行时失联超时。 */
float QB_serialMotorTarget();
/** @brief 读取换行结尾的串口命令；裸浮点数保持双电机共享目标协议。 */
String QB_serialReceiveUserCommand();

// ---------- 运行时配置、模式与遥测 ----------
/** @brief 初始化默认模式并执行两路对齐；有效保存数据可显式跳过对齐。 */
bool QB_prepareRun();
/** @brief 按每路运行时模式执行闭环；默认两路均为电流力矩模式。 */
void QB_updateControl();
/** @brief 两路均完成对齐且无故障时返回 true。 */
bool QB_isReady();
/** @brief 启用 loopTask 看门狗；应在 setup 末尾调用。 */
void QB_initWatchdog();
/** @brief 每个 loop 调用一次，喂看门狗。 */
void QB_feedWatchdog();
/** @brief 记录控制循环执行耗时与超载次数。 */
void QB_recordCycleTime(uint32_t elapsed_us);
/** @brief 创建后台遥测发送任务，避免浮点格式化阻塞控制循环。 */
void QB_initTelemetry();
/** @brief 按运行时配置输出默认五字段或扩展 CSV。 */
void QB_reportTelemetry();

// ---------- 传感器数据 ----------
/** @brief 获取 M0 滤波后的速度，单位 rad/s。 */
float QB_M0_Velocity();
/** @brief 获取 M1 滤波后的速度，单位 rad/s。 */
float QB_M1_Velocity();
/** @brief 获取 M0 累计机械角度，单位 rad。 */
double QB_M0_Angle();
/** @brief 获取 M1 累计机械角度，单位 rad。 */
double QB_M1_Angle();
/** @brief 获取 M0 滤波后的 q 轴电流，单位 A。 */
float QB_M0_Current();
/** @brief 获取 M1 滤波后的 q 轴电流，单位 A。 */
float QB_M1_Current();

// ---------- PID 参数设置 ----------
/** @brief 设置 M0 角度 PID；ramp 为输出变化率，limit 为输出限幅。 */
void QB_M0_SET_ANGLE_PID(float P, float I, float D, float ramp, float limit);
/** @brief 设置 M0 速度 PID；ramp 为输出变化率，limit 为输出限幅。 */
void QB_M0_SET_VEL_PID(float P, float I, float D, float ramp, float limit);
/** @brief 设置 M0 电流 PID；输出限幅沿用初始化值。 */
void QB_M0_SET_CURRENT_PID(float P, float I, float D, float ramp);
/** @brief 设置 M1 角度 PID；ramp 为输出变化率，limit 为输出限幅。 */
void QB_M1_SET_ANGLE_PID(float P, float I, float D, float ramp, float limit);
/** @brief 设置 M1 速度 PID；ramp 为输出变化率，limit 为输出限幅。 */
void QB_M1_SET_VEL_PID(float P, float I, float D, float ramp, float limit);
/** @brief 设置 M1 电流 PID；输出限幅沿用初始化值。 */
void QB_M1_SET_CURRENT_PID(float P, float I, float D, float ramp);

// ---------- PID 计算接口 ----------
/** @brief 根据 M0 速度误差计算电流目标，返回单位 A。 */
float QB_M0_VEL_PID(float error);
/** @brief 根据 M0 角度误差计算速度目标，返回单位 rad/s。 */
float QB_M0_ANGLE_PID(float error);
/** @brief 根据 M1 速度误差计算电流目标，返回单位 A。 */
float QB_M1_VEL_PID(float error);
/** @brief 根据 M1 角度误差计算速度目标，返回单位 rad/s。 */
float QB_M1_ANGLE_PID(float error);

// ---------- 闭环控制接口 ----------
/** @brief M0 位置-速度-电流三级闭环，目标位置单位 rad。 */
void QB_M0_set_Velocity_Angle(float Target);
/** @brief M0 速度-电流闭环，目标速度单位 rad/s。 */
void QB_M0_setVelocity(float Target);
/** @brief M0 位置-电流闭环，目标位置单位 rad。 */
void QB_M0_set_Force_Angle(float Target);
/** @brief M1 位置-速度-电流三级闭环，目标位置单位 rad。 */
void QB_M1_set_Velocity_Angle(float Target);
/** @brief M1 速度-电流闭环，目标速度单位 rad/s。 */
void QB_M1_setVelocity(float Target);
/** @brief M1 位置-电流闭环，目标位置单位 rad。 */
void QB_M1_set_Force_Angle(float Target);
/** @brief M0 电流闭环，目标 q 轴电流单位 A。 */
void QB_M0_setTorque(float Target);
/** @brief M1 电流闭环，目标 q 轴电流单位 A。 */
void QB_M1_setTorque(float Target);

/** @brief 每个控制循环调用一次，更新编码器、电流采样并执行安全监测。 */
void QB_runFOC();

#endif
