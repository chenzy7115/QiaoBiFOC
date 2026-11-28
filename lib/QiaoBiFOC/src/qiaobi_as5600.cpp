/*
 * QiaoBi FOC
 * Copyright (C) 2026 Qiaobi
 * Based on DengFOC V0.2; Copyright (C) 灯哥 (DengFOC).
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Licensed under the GNU General Public License, version 3 or later.
 * See LICENSE and NOTICE for attribution and license terms.
 */
#include "qiaobi_as5600.h"
#include <Arduino.h>
#include "qiaobi_config.h"
#include "qiaobi_math.h"

/** @file qiaobi_as5600.cpp @brief AS5600 寄存器读取、圈数累计和速度计算实现。 */
#define _2PI 6.28318530718f  //!< 一整圈对应的弧度值

/** @brief 记录一次通信失败，连续失败达到配置阈值后锁存故障。 */
void QiaoBiAS5600::recordReadFailure() {
  if (consecutive_errors < 255) consecutive_errors++;
  if (consecutive_errors >= qiaobi_config::kEncoderMaxConsecutiveErrors) {
    fault_latched = true;
  }
}

/**
 * @brief 执行带返回值检查的 I²C 角度读取。
 * @param angle 读取成功时写入单圈机械角度，单位 rad
 * @return 通信成功且角度有效返回 true
 * @note 单次 transmit_receive 完成 0x0C 寄存器写入 + 重复起始 + 2 字节读取。
 */
bool QiaoBiAS5600::readAngleRad(float& angle) {
  if (dev_handle == nullptr) {
    recordReadFailure();
    return false;
  }

  const uint8_t reg = 0x0C;
  uint8_t raw[2] = {0, 0};
  if (i2c_master_transmit_receive(dev_handle, &reg, 1, raw, 2,
                                  qiaobi_config::kI2cTimeoutMs) != ESP_OK) {
    recordReadFailure();
    return false;
  }

  // AS5600 角度为 12 位：高字节低 4 位 + 低字节全部 8 位。
  const uint16_t raw_angle = (uint16_t(raw[0] & 0x0F) << 8) | raw[1];
  angle = (float(raw_angle) / 4096.0f) * _2PI;
  if (!isfinite(angle)) {
    recordReadFailure();
    return false;
  }

  consecutive_errors = 0;
  return true;
}

/**
 * @brief 读取 AS5600 的 12 位角度并转换为 [0, 2π)。
 * @return 当前单圈机械角度，单位 rad；通信失败返回 NAN
 */
double QiaoBiAS5600::getSensorAngle() {
  float angle = 0.0f;
  return readAngleRad(angle) ? angle : NAN;
}

/** @brief 保存电机编号，具体 I²C 引脚在初始化时由外部总线传入。 */
QiaoBiAS5600::QiaoBiAS5600(int Mot_Num) {
   _Mot_Num=Mot_Num;
}

/**
 * @brief 创建独立 I²C 总线与 AS5600 设备，等待编码器稳定并建立角度/速度初始基准。
 * @param bus_num I²C 控制器编号（0/1，两路编码器必须不同）
 * @param sda_pin SDA GPIO
 * @param scl_pin SCL GPIO
 * @param frequency_hz I²C 时钟，单位 Hz
 */
bool QiaoBiAS5600::Sensor_init(int bus_num, int sda_pin, int scl_pin, uint32_t frequency_hz) {
    consecutive_errors = 0;
    fault_latched = false;
    sensor_ready = false;
    bus_handle = nullptr;
    dev_handle = nullptr;

    i2c_master_bus_config_t bus_cfg = {};
    bus_cfg.i2c_port = bus_num;
    bus_cfg.sda_io_num = (gpio_num_t)sda_pin;
    bus_cfg.scl_io_num = (gpio_num_t)scl_pin;
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.glitch_ignore_cnt = 7;
    bus_cfg.flags.enable_internal_pullup = true;
    if (i2c_new_master_bus(&bus_cfg, &bus_handle) != ESP_OK) {
      fault_latched = true;
      return false;
    }

    i2c_device_config_t dev_cfg = {};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = qiaobi_config::kAs5600I2cAddress;
    dev_cfg.scl_speed_hz = frequency_hz;
    if (i2c_master_bus_add_device(bus_handle, &dev_cfg, &dev_handle) != ESP_OK) {
      fault_latched = true;
      return false;
    }
    delay(500);      // 等待 AS5600 上电稳定

    float first_angle = 0.0f;
    if (!readAngleRad(first_angle)) {
      fault_latched = true;
      return false;
    }

    angle_prev = first_angle;
    vel_angle_prev = first_angle;
    angle_prev_ts = micros();
    vel_angle_prev_ts = angle_prev_ts;
    sensor_ready = true;
    return true;
}
/** @brief 更新单圈角度，并在跨过 0/2π 边界时修正累计圈数。 */
void QiaoBiAS5600::Sensor_update() {
    float val = 0.0f;
    if (!readAngleRad(val)) {
      // 读取失败时保留上次有效角度，避免错误数据污染圈数和电角度。
      return;
    }

    angle_prev_ts = micros();
    QB_mathUpdateWrappedAngle(angle_prev, val, full_rotations);
    angle_prev = val;
}

/** @brief 返回最近一次更新的单圈机械角度，单位 rad。 */
float QiaoBiAS5600::getMechanicalAngle() {
    return angle_prev;
}

/** @brief 将当前机械位置设为累计零点，并重置速度计算基准。 */
void QiaoBiAS5600::zeroAngle() {
    if (!isHealthy()) return;
    full_rotations = 0;
    vel_full_rotations = 0;
    // 以最近一次有效单圈角度为新零点；重复 ZERO 也必须使 getAngle() 返回 0。
    position_offset = -static_cast<double>(angle_prev);
    vel_angle_prev = angle_prev;
    vel_angle_prev_ts = angle_prev_ts;
}

/** @brief 返回累计圈数与单圈角度之和，单位 rad。 */
double QiaoBiAS5600::getAngle(){
    return double(full_rotations) * _2PI + angle_prev + position_offset;
}

/**
 * @brief 使用上次速度计算以来的角度增量及时间差计算角速度。
 * @return 机械角速度，单位 rad/s
 */
float QiaoBiAS5600::getVelocity() {
    // 角度增量同时包含完整圈数差和当前单圈角差。
    float vel = QB_mathCalculateVelocity(full_rotations, angle_prev, vel_full_rotations,
                                     vel_angle_prev, angle_prev_ts - vel_angle_prev_ts);
    // 保存本次角度基准，供下一次速度计算使用。
    vel_angle_prev = angle_prev;
    vel_full_rotations = full_rotations;
    vel_angle_prev_ts = angle_prev_ts;
    return vel;
}
