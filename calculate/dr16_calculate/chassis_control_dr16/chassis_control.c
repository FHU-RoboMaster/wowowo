/**
 * @file chassis_control.c
 * @brief 从板底盘控制实现（DR16 遥控器经 CAN3 下发 -> 四路 M3508 速度闭环与小陀螺）。
 */
#include "chassis_control.h"

#include <math.h>
#include <stdbool.h>

#include "board_comm.h"
#include "bsp_log.h"
#include "can_device.h"
#include "chassis_dynamics.h"
#include "dj_motor_ctrl.h"
#include "main.h"
#include "pid_device.h"
#include "pid_location.h"

#define CHASSIS_MOTOR_TIMEOUT_MS (20U)

/* 小陀螺：四轮逻辑轮速平均值闭环，command.wz 作前馈/目标。 */
#define CHASSIS_SPIN_PID_KP (5.0f)
#define CHASSIS_SPIN_PID_KI (0.5f)
#define CHASSIS_SPIN_PID_KD (0.0f)
#define CHASSIS_SPIN_PID_MAX (1500.0f)
#define CHASSIS_SPIN_PID_IMAX (1000.0f)

/* 底盘 wz 统一斜坡，防止进/出档和模式切换突变。 */
#define CHASSIS_WZ_SLEW (150000.0f) /* rpm/s，2 ms 一步约 300 */

/* 四轮基础 PID 参数对称化（实车落地后再按轮系特性微调）。 */
static const float chassis_pid_kp[4] = {10.0f, 10.0f, 10.0f, 10.0f};
static const float chassis_pid_ki[4] = {0.5f, 0.5f, 0.5f, 0.5f};
static const float chassis_pid_kd[4] = {0.0f, 0.0f, 0.0f, 0.0f};
#define CHASSIS_PID_MAX_OUTPUT (12000.0f)
#define CHASSIS_PID_INTEGRAL_LIMIT (3000.0f)
#define CHASSIS_PID_OUTPUT_RC (0.0002f)
#define CHASSIS_PID_DERIVATIVE_RC (0.0002f)

static dj_motor_t *chassis[4];
static PIDInstance chassis_pid[4];
static PIDInstance spin_pid;
static pid_device_t chassis_pid_device[4];
static float wz_cmd;
static bool link_prev;
static bool chassis_feedback_ok_prev;
static err_t chassis_stop_err = OK;

void chassis_control_init(void) {
  for (uint8_t i = 0U; i < 4U; ++i) {
    chassis[i] = can_device_get_chassis(i);
  }
  wz_cmd = 0.0f;
  link_prev = false;
  chassis_feedback_ok_prev = true;
  chassis_stop_err = OK;
}

void chassis_speed_pid_init(void) {
  for (uint8_t i = 0U; i < 4U; ++i) {
    PIDInit(&chassis_pid[i], chassis_pid_kp[i], chassis_pid_ki[i],
            chassis_pid_kd[i], CHASSIS_PID_MAX_OUTPUT,
            CHASSIS_PID_INTEGRAL_LIMIT, 0.0f,
            PID_Integral_Limit | PID_Derivative_On_Measurement |
                PID_OutputFilter | PID_DerivativeFilter,
            0.0f, 0.0f, CHASSIS_PID_OUTPUT_RC, CHASSIS_PID_DERIVATIVE_RC);
    const err_t bind = pid_device_init(&chassis_pid_device[i], chassis[i],
                                       PID_DEVICE_POSITIONAL, &chassis_pid[i],
                                       NULL);
    if (bind != OK) {
      LOG_ERROR("底盘计算", "底盘 PID 设备绑定失败 index=%u err=%d",
                (unsigned)i, (int)bind);
    }
  }

  PIDInit(&spin_pid, CHASSIS_SPIN_PID_KP, CHASSIS_SPIN_PID_KI,
          CHASSIS_SPIN_PID_KD, CHASSIS_SPIN_PID_MAX, CHASSIS_SPIN_PID_IMAX,
          0.0f, PID_Integral_Limit | PID_OutputFilter, 0.0f, 0.0f, 0.002f,
          0.0f);
}

/* 小陀螺项：四轮逻辑轮速平均值的闭环修正量；command.wz 作前馈。 */
static float chassis_spin_compute(float target_rpm) {
  float sum = 0.0f;
  for (uint8_t i = 0U; i < 4U; ++i) {
    dj_motor_feedback_t feedback = {0};
    if ((dj_motor_get_feedback(chassis[i], &feedback) != OK) ||
        !feedback.valid) {
      return 0.0f;
    }
    sum += (float)feedback.speed_rpm;
  }
  return PIDCalculate(&spin_pid, target_rpm, sum * 0.25f);
}

void Chassis_Mode(void) {
  const uint32_t now = HAL_GetTick();

  board_comm_command_t command = {0};
  const bool link = board_comm_get_command(now, &command);
  if (link != link_prev) {
    if (link) {
      LOG_INFO("底盘计算", "CAN3 链路恢复");
    } else {
      LOG_WARN("底盘计算", "CAN3 链路丢失");
    }
    link_prev = link;
  }

  if ((chassis[0] == NULL) || (chassis[1] == NULL) ||
      (chassis[2] == NULL) || (chassis[3] == NULL)) {
    return;
  }

  const bool armed = link && ((command.flags & BOARD_CMD_ARMED) != 0U);
  const bool spin = armed && ((command.flags & BOARD_CMD_SPIN) != 0U);

  float spin_wz = 0.0f;
  if (spin) {
    spin_wz = chassis_spin_compute(command.wz);
    if (!isfinite(spin_wz)) {
      spin_wz = 0.0f;
      PIDReset(&spin_pid);
    }
  } else {
    PIDReset(&spin_pid);
  }

  const float wz_target = command.wz + spin_wz;
  const float wz_step = CHASSIS_WZ_SLEW * 0.002f;
  if (wz_target > (wz_cmd + wz_step)) {
    wz_cmd += wz_step;
  } else if (wz_target < (wz_cmd - wz_step)) {
    wz_cmd -= wz_step;
  } else {
    wz_cmd = wz_target;
  }

  float targets[4] = {0.0f};
  chassis_dynamics_inverse(command.vx, command.vy, wz_cmd, targets);

  bool chassis_stop = !armed;
  if (armed) {
    bool all_ok = true;
    for (uint8_t i = 0U; i < 4U; ++i) {
      if (!isfinite(targets[i]) ||
          !dj_motor_is_online(chassis[i], now, CHASSIS_MOTOR_TIMEOUT_MS)) {
        all_ok = false;
      }
    }

    if (all_ok) {
      for (uint8_t i = 0U; i < 4U; ++i) {
        if (pid_device_control_speed(&chassis_pid_device[i], targets[i],
                                     0.0f) != OK) {
          all_ok = false;
        }
      }
    }
    if (!all_ok) {
      chassis_stop = true;
    }

    if (all_ok != chassis_feedback_ok_prev) {
      if (all_ok) {
        LOG_INFO("底盘计算", "底盘反馈与控制恢复");
      } else {
        LOG_WARN("底盘计算", "底盘反馈或控制异常，底盘停止");
      }
      chassis_feedback_ok_prev = all_ok;
    }
  } else {
    chassis_feedback_ok_prev = true;
  }

  if (chassis_stop) {
    wz_cmd = 0.0f;
    PIDReset(&spin_pid);
    for (uint8_t i = 0U; i < 4U; ++i) {
      PIDReset(&chassis_pid[i]);
    }
    const err_t result =
        dj_motor_zero_and_flush(chassis[0]->bus, DJ_MOTOR_GROUP_200);
    if (result != chassis_stop_err) {
      if ((result != OK) && (result != BUSY) && (result != FAILED)) {
        LOG_ERROR("底盘计算", "底盘停机帧发送失败 err=%d", (int)result);
      }
      chassis_stop_err = result;
    }
  }
}
