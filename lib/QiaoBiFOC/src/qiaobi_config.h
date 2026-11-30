/*
 * QiaoBi FOC
 * Copyright (C) 2026 Qiaobi
 * Based on DengFOC V0.2; Copyright (C) 灯哥 (DengFOC).
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Licensed under the GNU General Public License, version 3 or later.
 * See LICENSE and NOTICE for attribution and license terms.
 */
#pragma once

#include <Arduino.h>
#include <cstdint>

/**
 * @file qiaobi_config.h
 * @brief 双电机工程的硬件、控制和通信参数。
 * @note 修改接线或电机参数时优先修改本文件；所有引脚均为 ESP32 GPIO 编号。
 */
namespace qiaobi_config {

// 驱动器与电机
// GPIO12 是 ESP32 的 strapping 引脚（MTDI），硬件上必须保证复位期间为低电平。
constexpr int kEnablePin = 12;                    //!< 两路驱动器共用使能 GPIO
constexpr uint8_t kEnableActiveLevel = HIGH;       //!< 使能有效电平；低有效时改为 LOW
constexpr float kPowerSupplyVoltage = 12.6f;       //!< 驱动器母线电压配置值，单位 V；非实测采样
constexpr int kM0PolePairs = 7;                    //!< M0 电机磁极对数
constexpr int kM0Direction = 1;                    //!< M0 编码器/电机方向符号，1 或 -1
constexpr int kM1PolePairs = 7;                    //!< M1 电机磁极对数
constexpr int kM1Direction = 1;                    //!< M1 编码器/电机方向符号，1 或 -1
constexpr float kAlignVoltage = 3.0f;              //!< 编码器对齐时施加的 q 轴电压，单位 V
constexpr uint32_t kAlignSettleTimeMs = 1000;      //!< 对齐后等待转子稳定的时间，单位 ms
constexpr float kAlignMaxMovementRad = 6.28318530718f; //!< 对齐期间允许的最大机械角变化，1 圈

// 六路 LEDC PWM：通道、频率、精度均与源例程一致。
constexpr int kM0PwmPins[3] = {32, 33, 25};       //!< M0 A/B/C 相 PWM GPIO
constexpr uint8_t kM0PwmChannels[3] = {0, 1, 2};   //!< M0 A/B/C 相 LEDC 通道
constexpr int kM1PwmPins[3] = {26, 27, 14};       //!< M1 A/B/C 相 PWM GPIO
constexpr uint8_t kM1PwmChannels[3] = {3, 4, 5};   //!< M1 A/B/C 相 LEDC 通道
constexpr uint32_t kPwmFrequencyHz = 30000;       //!< PWM 开关频率，单位 Hz
constexpr uint8_t kPwmResolutionBits = 8;         //!< PWM 占空比分辨率，单位 bit
constexpr uint32_t kPwmMaxDuty = (1UL << kPwmResolutionBits) - 1; //!< 最大 PWM 计数值

// 两路 AS5600 使用独立 I²C 总线。
constexpr uint8_t kM0I2cBus = 0;                //!< M0 编码器使用的 I²C 控制器编号
constexpr int kM0I2cSdaPin = 19;                  //!< M0 编码器 SDA GPIO
constexpr int kM0I2cSclPin = 18;                  //!< M0 编码器 SCL GPIO
constexpr uint8_t kM1I2cBus = 1;                //!< M1 编码器使用的 I²C 控制器编号
constexpr int kM1I2cSdaPin = 23;                  //!< M1 编码器 SDA GPIO
constexpr int kM1I2cSclPin = 5;                   //!< M1 编码器 SCL GPIO
constexpr uint8_t kAs5600I2cAddress = 0x36;       //!< 两路 AS5600 的 7 位 I²C 地址
constexpr uint32_t kI2cFrequencyHz = 1000000;    //!< 编码器 I²C 时钟，单位 Hz；AS5600 上限 1 MHz
constexpr uint8_t kEncoderMaxConsecutiveErrors = 20; //!< 单路编码器连续读取失败上限
constexpr uint32_t kI2cTimeoutMs = 20;          //!< 单次编码器 I²C 操作超时

// 两路驱动器均只采样 A/B 相电流，C 相保持无效状态。
constexpr int kM0CurrentPins[2] = {39, 36};      //!< M0 A/B 相电流采样 ADC GPIO
constexpr int kM1CurrentPins[2] = {35, 34};      //!< M1 A/B 相电流采样 ADC GPIO
constexpr int kAdcPinNotConnected = -1;          //!< 未连接 ADC 引脚的标记值
constexpr float kAdcReferenceVoltage = 3.3f;     //!< ESP32 ADC 参考电压，单位 V
constexpr uint8_t kAdcResolutionBits = 12;       //!< ADC 分辨率，单位 bit
constexpr float kAdcMaxCount = 4095.0f;          //!< 12 位 ADC 最大原始计数
constexpr float kShuntResistanceOhm = 0.01f;     //!< 电流采样电阻，单位 Ω
constexpr float kCurrentSenseAmplifierGain = 50.0f; //!< 电流检测运放增益倍数
constexpr float kM0CurrentGainSign = 1.0f;       //!< M0 电流方向校正，测量反向时改为 -1
constexpr float kM1CurrentGainSign = 1.0f;       //!< M1 电流方向校正，测量反向时改为 -1

// 控制环与滤波参数
constexpr float kDefaultVelocityP = 0.15f;       //!< 默认速度环比例增益，A/(rad/s)
constexpr float kDefaultVelocityI = 1.0f;        //!< 默认速度环积分增益，A/(rad/s·s)
constexpr float kDefaultVelocityD = 0.0f;        //!< 默认速度环微分增益
constexpr float kDefaultVelocityRamp = 100000.0f; //!< 默认速度环输出变化率
constexpr float kDefaultAngleP = 2.0f;           //!< 默认角度环比例增益，误差单位 rad
constexpr float kDefaultAngleI = 0.0f;           //!< 默认角度环积分增益
constexpr float kDefaultAngleD = 0.0f;           //!< 默认角度环微分增益
constexpr float kDefaultAngleLimit = 100.0f;      //!< 默认角度环输出限幅
constexpr float kSvpwmLinearModulationRatio = 0.57735026919f; //!< SVPWM 线性区上限 Vbus/√3
constexpr float kDefaultCurrentP = 1.2f;         //!< 初始化时的电流环比例增益
constexpr float kDefaultCurrentI = 0.0f;         //!< 初始化时的电流环积分增益
constexpr float kDefaultCurrentD = 0.0f;         //!< 初始化时的电流环微分增益
constexpr float kDefaultCurrentRamp = 100000.0f; //!< 初始化时的电流环输出变化率
constexpr float kVelocityFilterTimeConstant = 0.03f; //!< 速度低通时间常数，单位 s；抑制 AS5600 量化噪声
constexpr float kCurrentFilterTimeConstant = 0.01f; //!< 电流低通时间常数，单位 s

// 入口程序的有效控制参数，保留源例程设置。
constexpr float kCurrentPidP = 5.0f;             //!< 主程序实际使用的电流环比例增益
constexpr float kCurrentPidI = 200.0f;           //!< 主程序实际使用的电流环积分增益
constexpr float kCurrentPidD = 0.0f;             //!< 主程序实际使用的电流环微分增益
constexpr float kCurrentPidRamp = 100000.0f;    //!< 主程序实际使用的电流环输出变化率

// 串口与控制安全
constexpr uint32_t kSerialBaudRate = 115200;    //!< 串口波特率，单位 bit/s
constexpr uint32_t kSerialReportIntervalLoops = 100; //!< 串口数据上报循环间隔；实际为间隔值加 1
constexpr uint8_t kSerialCommandBufferSize = 64; //!< 串口命令固定缓冲长度，单位字节
constexpr bool kSerialCommandTimeoutEnabled = false; //!< 串口超时保护；false 时目标保持到新命令或发送 0
constexpr uint32_t kSerialCommandTimeoutMs = 500; //!< 启用串口超时保护后的超时时间，单位 ms
constexpr float kMaxTargetCurrentA = 0.5f;       //!< 串口目标电流绝对限幅，单位 A
constexpr float kOverCurrentThresholdA = 1.5f;  //!< 原始相电流软件过流阈值，单位 A
constexpr uint8_t kOverCurrentDebounceCycles = 3; //!< 过流连续超阈值次数，避免瞬时误触发
constexpr uint32_t kControlPeriodUs = 1000;     //!< 主控制循环固定周期，单位 us
constexpr uint32_t kWatchdogTimeoutS = 5;         //!< loopTask 看门狗超时，单位 s
constexpr uint32_t kFaultReportIntervalMs = 1500; //!< 故障锁存后的串口提醒间隔
constexpr char kPreferencesNamespace[] = "qiaobi_foc"; //!< Preferences/NVS 命名空间
constexpr uint32_t kConfigurationVersion = 1;     //!< NVS 配置结构版本（QiaoBi FOC 初始版本）
constexpr bool kSkipAlignIfSaved = false;         //!< 是否允许使用已保存的零电角度跳过上电对齐
constexpr bool kAutoLoadConfig = false;          //!< 是否自动加载 NVS 控制参数

// 所有运行时可调参数共用这些安全边界；非法命令不会改变当前参数。
constexpr float kMaxAllowedTargetCurrentA = 20.0f;
constexpr float kMaxAllowedOverCurrentA = 30.0f;
constexpr float kMaxAllowedPidGain = 100000.0f;
constexpr float kMaxAllowedPidRamp = 1.0e9f;
constexpr float kMaxAllowedVoltageV = 60.0f;
constexpr float kMaxAllowedVelocityRadS = 100000.0f;
constexpr float kMaxAllowedPositionRad = 6283.18530718f; //!< 位置目标相对当前位置的最大偏移，1000 圈
constexpr uint32_t kMinReportIntervalLoops = 1;
constexpr uint32_t kMaxReportIntervalLoops = 10000;
constexpr uint32_t kMinCommandTimeoutMs = 20;
constexpr uint32_t kMaxCommandTimeoutMs = 60000;

// 编译期检查可避免引脚、ADC、PWM 和缓冲长度错误进入运行时。
static_assert(kEnablePin >= 0 && kEnablePin <= 39, "EN GPIO 必须是 ESP32 的有效 GPIO");
static_assert(kEnableActiveLevel == HIGH || kEnableActiveLevel == LOW, "EN 有效电平非法");
static_assert(kPowerSupplyVoltage > 0.0f && kPowerSupplyVoltage <= kMaxAllowedVoltageV, "母线电压默认值非法");
static_assert(kM0PolePairs > 0 && kM1PolePairs > 0, "磁极对数必须为正");
static_assert((kM0Direction == 1 || kM0Direction == -1) &&
              (kM1Direction == 1 || kM1Direction == -1), "电机方向只能为 1 或 -1");
static_assert(kAlignVoltage > 0.0f, "对齐电压必须为正");
static_assert(kAlignMaxMovementRad > 0.0f, "对齐最大机械角必须为正");
static_assert(kPwmFrequencyHz > 0 && kPwmResolutionBits >= 1 && kPwmResolutionBits <= 20,
              "PWM 频率或分辨率非法");
static_assert(uint64_t(kPwmFrequencyHz) * (1ULL << kPwmResolutionBits) <= 80000000ULL,
              "LEDC 时钟超过 80 MHz，PWM 参数无法实现");
static_assert(kM0PwmPins[0] >= 0 && kM0PwmPins[0] <= 39 &&
              kM0PwmPins[1] >= 0 && kM0PwmPins[1] <= 39 &&
              kM0PwmPins[2] >= 0 && kM0PwmPins[2] <= 39 &&
              kM1PwmPins[0] >= 0 && kM1PwmPins[0] <= 39 &&
              kM1PwmPins[1] >= 0 && kM1PwmPins[1] <= 39 &&
              kM1PwmPins[2] >= 0 && kM1PwmPins[2] <= 39, "PWM GPIO 非法");
static_assert(kM0PwmChannels[0] <= 7 && kM0PwmChannels[1] <= 7 && kM0PwmChannels[2] <= 7 &&
              kM1PwmChannels[0] <= 7 && kM1PwmChannels[1] <= 7 && kM1PwmChannels[2] <= 7 &&
              kM0PwmChannels[0] != kM0PwmChannels[1] && kM0PwmChannels[0] != kM0PwmChannels[2] &&
              kM0PwmChannels[1] != kM0PwmChannels[2] && kM1PwmChannels[0] != kM1PwmChannels[1] &&
              kM1PwmChannels[0] != kM1PwmChannels[2] && kM1PwmChannels[1] != kM1PwmChannels[2] &&
              kM0PwmChannels[0] != kM1PwmChannels[0] && kM0PwmChannels[0] != kM1PwmChannels[1] &&
              kM0PwmChannels[0] != kM1PwmChannels[2] && kM0PwmChannels[1] != kM1PwmChannels[0] &&
              kM0PwmChannels[1] != kM1PwmChannels[1] && kM0PwmChannels[1] != kM1PwmChannels[2] &&
              kM0PwmChannels[2] != kM1PwmChannels[0] && kM0PwmChannels[2] != kM1PwmChannels[1] &&
              kM0PwmChannels[2] != kM1PwmChannels[2], "六个 LEDC 通道必须唯一且位于 0–7");
static_assert(kM0I2cBus <= 1 && kM1I2cBus <= 1 && kM0I2cBus != kM1I2cBus,
              "两路编码器必须使用不同的 ESP32 I²C 控制器");
static_assert(kI2cFrequencyHz > 0 && kI2cFrequencyHz <= 1000000, "I²C 频率非法");
static_assert(kEncoderMaxConsecutiveErrors > 0 && kI2cTimeoutMs > 0, "编码器保护阈值必须为正");
static_assert(kM0I2cSdaPin >= 0 && kM0I2cSdaPin <= 39 && kM0I2cSclPin >= 0 && kM0I2cSclPin <= 39 &&
              kM1I2cSdaPin >= 0 && kM1I2cSdaPin <= 39 && kM1I2cSclPin >= 0 && kM1I2cSclPin <= 39,
              "I²C GPIO 非法");
static_assert(kM0CurrentPins[0] >= 34 && kM0CurrentPins[0] <= 39 &&
              kM0CurrentPins[1] >= 34 && kM0CurrentPins[1] <= 39 &&
              kM1CurrentPins[0] >= 34 && kM1CurrentPins[0] <= 39 &&
              kM1CurrentPins[1] >= 34 && kM1CurrentPins[1] <= 39,
              "经典 ESP32 的电流采样应使用 ADC1 输入 GPIO34–39");
static_assert(kAdcReferenceVoltage > 0.0f && kAdcResolutionBits >= 1 && kAdcResolutionBits <= 12 &&
              kAdcMaxCount == static_cast<float>((1UL << kAdcResolutionBits) - 1), "ADC 参数非法");
static_assert(kShuntResistanceOhm > 0.0f && kCurrentSenseAmplifierGain > 0.0f, "电流采样换算参数非法");
static_assert(kM0CurrentGainSign == 1.0f || kM0CurrentGainSign == -1.0f, "M0 电流方向符号非法");
static_assert(kM1CurrentGainSign == 1.0f || kM1CurrentGainSign == -1.0f, "M1 电流方向符号非法");
static_assert(kSvpwmLinearModulationRatio > 0.0f && kSvpwmLinearModulationRatio <= 1.0f,
              "SVPWM 线性调制比例非法");
static_assert(kAlignVoltage <= kPowerSupplyVoltage * kSvpwmLinearModulationRatio,
              "对齐电压超出 SVPWM 线性调制区");
static_assert(kDefaultAngleLimit > 0.0f && kDefaultAngleLimit <= kMaxAllowedVelocityRadS,
              "默认角度环输出限幅非法");
static_assert(kCurrentPidP >= 0.0f && kCurrentPidP <= kMaxAllowedPidGain &&
              kCurrentPidI >= 0.0f && kCurrentPidI <= kMaxAllowedPidGain &&
              kCurrentPidD >= 0.0f && kCurrentPidD <= kMaxAllowedPidGain &&
              kCurrentPidRamp >= 0.0f && kCurrentPidRamp <= kMaxAllowedPidRamp,
              "默认电流 PID 参数超出安全边界");
static_assert(kMaxAllowedPositionRad > 0.0f, "位置目标安全边界必须为正");
static_assert(kSerialCommandBufferSize >= 8 && kSerialCommandBufferSize <= 255, "串口命令缓冲长度非法");
static_assert(kSerialBaudRate > 0 && kSerialReportIntervalLoops >= kMinReportIntervalLoops &&
              kSerialReportIntervalLoops <= kMaxReportIntervalLoops, "串口参数非法");
static_assert(kMaxTargetCurrentA > 0.0f && kMaxTargetCurrentA <= kMaxAllowedTargetCurrentA,
              "默认目标电流限幅非法");
static_assert(kOverCurrentThresholdA > kMaxTargetCurrentA && kOverCurrentThresholdA <= kMaxAllowedOverCurrentA,
              "软件过流阈值必须高于目标限幅且不超过安全边界");
static_assert(kOverCurrentDebounceCycles > 0 && kControlPeriodUs > 0 && kWatchdogTimeoutS > 0,
              "保护阈值或控制周期非法");
static_assert(kSerialCommandTimeoutMs >= kMinCommandTimeoutMs && kSerialCommandTimeoutMs <= kMaxCommandTimeoutMs,
              "串口失联超时默认值非法");

}  // namespace qiaobi_config
