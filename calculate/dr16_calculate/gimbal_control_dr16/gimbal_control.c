/**
 * @file gimbal_control.c
 * @brief 云台控制实现 (DR16 遥控器)
 */
#include "gimbal_control.h"
#include "bsp_log.h"

#include <stdbool.h>

#include "bsp_fdcan.h"
#include "can_device.h"
#include "comp_utils.h"
#include "dj_motor_ctrl.h"
#include "dr16.h"
#include "fdcan.h"
#include "pid_incremental.h"

/* DR16 task owns the decoded command and updates it periodically. */
extern DR16_t* dr16;

/* 云台电机总线（复用 FDCAN1 共享总线）与实例 */
static dj_motor_bus_t* gimbal_bus;
static dj_motor_t gimbal_motors[2];
static err_t gimbal_init_result[2];
/* 速度环 PID 实例 */
static PIDInstance_jie pid_speed[2];
static PIDInstance_jie pid_location[2];
static pid_device_t gimbal_pid_devices[2];
/* 云台状态与目标速度 */
// static gimbal_control_state_t gimbal_control_state_;

/**
 * @brief 初始化云台 CAN 总线与两个 GM6020 电机
 * @return OK 或错误码
 */
err_t gimbal_control_init(void) {
  LOG_DEBUG("云台计算", "开始初始化云台 FDCAN 电机（复用 FDCAN1 共享总线）");
  gimbal_bus = can_device_get_fdcan1_dj_bus();
  ASSERT(gimbal_bus != NULL);
  if (gimbal_bus == NULL) {
    LOG_ERROR("云台计算", "FDCAN1 共享 DJI 总线未初始化");
    return STATE_ERR;
  }

  /* 初始化两个 GM6020 云台电机（控制组 0x1FF）
   * 实车电机编号与轮位的对应关系：
   *   偏航电机 YAW = 1 号电机
   *   俯仰电机 PITCH = 2 号电机
   * reversed 参数根据实际机械安装方向设置 */
  gimbal_init_result[0] =
      dj_motor_init(&gimbal_motors[0], gimbal_bus, DJ_MOTOR_GM6020, 1,
                    false); /* 偏航YAW电机 = 1 号 */
  if (gimbal_init_result[0] != OK) {
    LOG_ERROR("云台计算", "偏航电机初始化失败，错误码=%d",
              (int)gimbal_init_result[0]);
    VERIFY(gimbal_init_result[0] == OK);
    return gimbal_init_result[0];
  }

  gimbal_init_result[1] =
      dj_motor_init(&gimbal_motors[1], gimbal_bus, DJ_MOTOR_GM6020, 2,
                    false); /* 俯仰PITCH电机 = 2 号 */
  if (gimbal_init_result[1] != OK) {
    LOG_ERROR("云台计算", "俯仰电机初始化失败，错误码=%d",
              (int)gimbal_init_result[1]);
    VERIFY(gimbal_init_result[1] == OK);
    return gimbal_init_result[1];
  }

  LOG_DEBUG("云台计算", "云台 CAN 和两个电机初始化完成");
  return OK;
}
void gimbal_speed_pid_init(void) {
  // 初始化偏航电机速度 PID 参数
  PID_Init_Params_jie(
      &pid_speed[0], 12.0f, 0.0f, 0.0f, 0.0002f, 12000.0f, 3000.0f, 0.0f,
      PID_INC_INTEGRAL_LIMIT | PID_INC_DERIVATIVE_ON_MEASUREMENT |
          PID_INC_OUTPUT_FILTER | PID_INC_DERIVATIVE_FILTER);
  PID_Init_Params_jie(
      &pid_location[0], 12.0f, 0.0f, 0.0f, 0.0002f, 12000.0f, 3000.0f, 0.0f,
      PID_INC_INTEGRAL_LIMIT | PID_INC_DERIVATIVE_ON_MEASUREMENT |
          PID_INC_OUTPUT_FILTER | PID_INC_DERIVATIVE_FILTER);
  // 初始化俯仰电机速度 PID 参数
  PID_Init_Params_jie(
      &pid_speed[1], 8.0f, 0.0f, 0.0f, 0.0002f, 12000.0f, 3000.0f, 0.0f,
      PID_INC_INTEGRAL_LIMIT | PID_INC_DERIVATIVE_ON_MEASUREMENT |
          PID_INC_OUTPUT_FILTER | PID_INC_DERIVATIVE_FILTER);
  PID_Init_Params_jie(
      &pid_location[1], 12.0f, 0.0f, 0.0f, 0.0002f, 12000.0f, 3000.0f, 0.0f,
      PID_INC_INTEGRAL_LIMIT | PID_INC_DERIVATIVE_ON_MEASUREMENT |
          PID_INC_OUTPUT_FILTER | PID_INC_DERIVATIVE_FILTER);

  for (uint8_t i = 0; i < 2; ++i) {
    VERIFY(pid_device_init(&gimbal_pid_devices[i], &gimbal_motors[i],
                           PID_DEVICE_INCREMENTAL, &pid_speed[i],
                           &pid_location[i]) == OK);
  }
  LOG_DEBUG("云台计算", "云台速度环和位置环 PID 初始化完成");
}

pid_device_t* gimbal_get_pid_device(uint8_t motor_index) {
  return motor_index < 2 ? &gimbal_pid_devices[motor_index] : NULL;
}

void Gimbal_Mode(void) {
  static bool warning_logged = false;
  if (!warning_logged) {
    LOG_WARN("云台计算", "云台模式控制尚未实现");
    warning_logged = true;
  }
}
