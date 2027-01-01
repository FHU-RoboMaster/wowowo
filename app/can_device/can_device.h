/**
 * @file can_device.h
 * @brief 从板 FDCAN 总线与电机注册入口（FDCAN2: 四轮底盘/拨盘，FDCAN3: 双板通信）。
 */
#pragma once

#include "board_config.h"
#include "dj_motor_ctrl.h"
#include "dm_motor_ctrl.h"

#ifndef BOARD_IS_SLAVE
#error "This can_device.h belongs to the slave board (BOARD_IS_SLAVE)"
#endif

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化从板 FDCAN2/FDCAN3、注册底盘/拨盘电机、启动 CAN3 通信并进入安全状态。 */
void can_device_Init(void);

dj_motor_t *can_device_get_chassis(uint8_t index);
motor_t *can_device_get_trigger(void);

/* 兼容旧版 VT13 底盘控制源码；从板 FDCAN2 电机总线。 */
dj_motor_bus_t *can_device_get_fdcan2_dj_bus(void);

#ifdef __cplusplus
}
#endif
