/*
 * QiaoBi FOC
 * Copyright (C) 2026 Qiaobi
 * Based on DengFOC V0.2; Copyright (C) 灯哥 (DengFOC).
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Licensed under the GNU General Public License, version 3 or later.
 * See LICENSE and NOTICE for attribution and license terms.
 */
#include <Arduino.h>
#include "qiaobi_current.h"
#include "qiaobi_config.h"

/** @file qiaobi_current.cpp @brief ADC 电流采样、零偏校准及电压到电流换算实现。 */
#define _ADC_CONV ((qiaobi_config::kAdcReferenceVoltage) / (qiaobi_config::kAdcMaxCount)) //!< ADC 计数到电压
#define _isset(a) ((a) != (qiaobi_config::kAdcPinNotConnected)) //!< 判断 ADC 引脚是否有效

// 两路电流采样共用一个 ADC1 oneshot 单元句柄；首次配置时创建。
static adc_oneshot_unit_handle_t s_adc1_handle = nullptr;

/** @brief 将 GPIO 映射为 ADC1 通道并完成衰减/位宽配置；失败返回 false。 */
static bool qbAdcSetupChannel(int pin, adc_channel_t& channel) {
  adc_unit_t unit = ADC_UNIT_1;
  if (adc_oneshot_io_to_channel(pin, &unit, &channel) != ESP_OK || unit != ADC_UNIT_1) {
    return false;
  }
  if (s_adc1_handle == nullptr) {
    adc_oneshot_unit_init_cfg_t unit_cfg = {};
    unit_cfg.unit_id = ADC_UNIT_1;
    unit_cfg.ulp_mode = ADC_ULP_MODE_DISABLE;
    if (adc_oneshot_new_unit(&unit_cfg, &s_adc1_handle) != ESP_OK) return false;
  }
  adc_oneshot_chan_cfg_t chan_cfg = {};
  chan_cfg.bitwidth = ADC_BITWIDTH_12;
  chan_cfg.atten = ADC_ATTEN_DB_12;
  return adc_oneshot_config_channel(s_adc1_handle, channel, &chan_cfg) == ESP_OK;
}

/**
 * @brief 根据电机编号加载 ADC 引脚、采样电阻、运放增益和方向符号。
 * @note 所有成员先赋安全初值，未连接的 C 相不会参与配置或读取。
 */
QiaoBiCurrentSense::QiaoBiCurrentSense(int Mot_Num)
{
  _Mot_Num = Mot_Num;
  // 初始时将所有可选引脚和状态置为无效/零值。
  pinA = qiaobi_config::kAdcPinNotConnected;
  pinB = qiaobi_config::kAdcPinNotConnected;
  pinC = qiaobi_config::kAdcPinNotConnected;
  offset_ia = 0.0f;
  offset_ib = 0.0f;
  offset_ic = 0.0f;
  current_a = 0.0f;
  current_b = 0.0f;
  current_c = 0.0f;
  _shunt_resistor = qiaobi_config::kShuntResistanceOhm;
  amp_gain = qiaobi_config::kCurrentSenseAmplifierGain;
  // 采样电压先除以采样电阻，再除以运放增益得到电流。
  volts_to_amps_ratio = 1.0f / _shunt_resistor / amp_gain;

  // 按电机编号选择 A/B 相 ADC，并应用硬件电流方向校正。
  if (Mot_Num == 0) {
    pinA = qiaobi_config::kM0CurrentPins[0];
    pinB = qiaobi_config::kM0CurrentPins[1];
    gain_a = volts_to_amps_ratio * qiaobi_config::kM0CurrentGainSign;
    gain_b = volts_to_amps_ratio * qiaobi_config::kM0CurrentGainSign;
  } else if (Mot_Num == 1) {
    pinA = qiaobi_config::kM1CurrentPins[0];
    pinB = qiaobi_config::kM1CurrentPins[1];
    gain_a = volts_to_amps_ratio * qiaobi_config::kM1CurrentGainSign;
    gain_b = volts_to_amps_ratio * qiaobi_config::kM1CurrentGainSign;
  } else {
    gain_a = 0.0f;
    gain_b = 0.0f;
  }
  gain_c = 0.0f;
}

/** @brief 用缓存通道读取 ADC 原始计数并转换为电压，返回单位 V。 */
float QiaoBiCurrentSense::readADCVoltageInline(const int pin){
  adc_channel_t channel;
  if (pin == this->pinA) channel = chan_a;
  else if (pin == this->pinB) channel = chan_b;
  else if (_isset(this->pinC) && pin == this->pinC) channel = chan_c;
  else return 0.0f;
  int raw_adc = 0;
  if (s_adc1_handle == nullptr || adc_oneshot_read(s_adc1_handle, channel, &raw_adc) != ESP_OK) {
    return 0.0f;
  }
  return raw_adc * _ADC_CONV;
}

/** @brief 配置有效电流采样通道（12 位、约 3.3 V 量程），跳过未连接的 C 相。 */
void QiaoBiCurrentSense::configureADCInline(const int pinA,const int pinB, const int pinC){
  qbAdcSetupChannel(pinA, chan_a);
  qbAdcSetupChannel(pinB, chan_b);
  if (_isset(pinC)) qbAdcSetupChannel(pinC, chan_c);
}

/**
 * @brief 累计 1000 次零电流 ADC 读数并求平均，得到各相零偏电压。
 * @note 校准时驱动器不应输出电流；每次循环延时约 1 ms。
 */
void QiaoBiCurrentSense::calibrateOffsets(){
    const int calibration_rounds = 1000;

    // 清零各相累加器，准备计算零电流平均电压。
    offset_ia = 0;
    offset_ib = 0;
    offset_ic = 0;
    // 读数1000次
    for (int i = 0; i < calibration_rounds; i++) {
        offset_ia += readADCVoltageInline(pinA);
        offset_ib += readADCVoltageInline(pinB);
        if(_isset(pinC)) offset_ic += readADCVoltageInline(pinC);
        delay(1);
    }
    // 求平均，得到误差
    offset_ia = offset_ia / calibration_rounds;
    offset_ib = offset_ib / calibration_rounds;
    if(_isset(pinC)) offset_ic = offset_ic / calibration_rounds;
}

/** @brief 依次完成 ADC 引脚配置和零偏校准。 */
void QiaoBiCurrentSense::init(){
    configureADCInline(pinA,pinB,pinC);
    calibrateOffsets();
}

/**
 * @brief 读取相电压、扣除零偏并换算为相电流。
 * @note 返回结果单位 A；未连接 C 相时 current_c 固定为 0。
 */
void QiaoBiCurrentSense::getPhaseCurrents(){
    current_a = (readADCVoltageInline(pinA) - offset_ia)*gain_a;  // A 相电流，单位 A
    current_b = (readADCVoltageInline(pinB) - offset_ib)*gain_b;  // B 相电流，单位 A
    current_c = (!_isset(pinC)) ? 0 : (readADCVoltageInline(pinC) - offset_ic)*gain_c;  // C 相电流，未连接时为 0
}
