/*
 * QiaoBi FOC
 * Copyright (C) 2026 Qiaobi
 * Based on DengFOC V0.2; Copyright (C) 灯哥 (DengFOC).
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Licensed under the GNU General Public License, version 3 or later.
 * See LICENSE and NOTICE for attribution and license terms.
 */
#ifndef QIAOBI_AS5600_H
#define QIAOBI_AS5600_H

#include <Arduino.h>
#include "driver/i2c_master.h"

/**
 * @file qiaobi_as5600.h
 * @brief AS5600 磁编码器驱动，支持单圈读取、圈数累计和速度计算。
 * @note 使用 IDF 新版 i2c_master 驱动：单次 transmit_receive 完成写寄存器+读数据，
 *       相比 Arduino Wire（legacy 驱动）每次读取节省约 150 µs 事务开销。
 */
class QiaoBiAS5600
{
  public:
    /** @brief 构造编码器对象；Mot_Num 用于区分 M0/M1，当前引脚由 qiaobi_config.h 管理。 */
    QiaoBiAS5600(int Mot_Num);
    /** @brief 创建独立 I²C 总线并初始化角度、时间戳；成功返回 true。 */
    bool Sensor_init(int bus_num, int sda_pin, int scl_pin, uint32_t frequency_hz);
    /** @brief 读取单圈角度并检测跨零圈数，应在每个 FOC 循环调用。 */
    void Sensor_update();
    /** @brief 获取累计机械角度，单位 rad；内部使用 double 降低长时间累计精度损失。 */
    double getAngle();
    /** @brief 编码器是否已完成初始化且未锁存通信故障。 */
    bool isHealthy() const { return sensor_ready && !fault_latched; }
    /** @brief 获取当前连续读取失败次数，便于诊断。 */
    uint8_t getConsecutiveErrors() const { return consecutive_errors; }
    /** @brief 根据最近两次更新的角度差计算速度，单位 rad/s。 */
    float getVelocity();
    /** @brief 获取当前单圈机械角度，范围 [0, 2π)，单位 rad。 */
    float getMechanicalAngle();
    /** @brief 将当前机械位置设为累计零点，并重置速度计算基准。 */
    void zeroAngle();
    /** @brief 从 AS5600 的 0x0C/0x0D 寄存器读取 12 位原始角度并转换为 rad；失败返回 NAN。 */
    double getSensorAngle();
  private:
    /** @brief 执行带返回值检查的 I²C 角度读取；成功时写入 angle。 */
    bool readAngleRad(float& angle);
    /** @brief 记录一次通信失败，连续失败达到阈值后锁存故障。 */
    void recordReadFailure();

    int _Mot_Num;                         //!< 电机编号，0 表示 M0，1 表示 M1
    float angle_prev=0;                   //!< 上次有效单圈角度，用于累计圈数
    unsigned long angle_prev_ts=0;         //!< 上次角度更新时刻，单位 us
    float vel_angle_prev=0;                //!< 上次计算速度时保存的单圈角度
    unsigned long vel_angle_prev_ts=0;     //!< 上次计算速度的时刻，单位 us
    int32_t full_rotations=0;              //!< 累计完整圈数
    double position_offset=0.0;           //!< ZERO 命令设置的位置参考偏移
    int32_t vel_full_rotations=0;          //!< 上次计算速度时的累计圈数
    i2c_master_bus_handle_t bus_handle = nullptr;  //!< 独立 I²C 总线句柄
    i2c_master_dev_handle_t dev_handle = nullptr;  //!< AS5600 设备句柄
    uint8_t consecutive_errors=0;         //!< 连续 I²C 读取失败次数
    bool sensor_ready=false;              //!< 是否已完成初始化
    bool fault_latched=false;             //!< 通信故障锁存，需重启或重新初始化
};

#endif
