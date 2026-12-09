/**
 * @file chassis_task.c
 * @brief 底盘控制任务实现
 */
#include "chassis_task.h"
#include "bsp_log.h"

#include "FreeRTOS.h"
#include "chassis_control.h"
#include "comp_utils.h"
#include "task.h"

/* 底盘任务状态（用于调试和错误监控） */
volatile err_t chassis_status = PENDING;

/**
 * @brief 底盘控制任务入口函数
 * @param argument FreeRTOS 任务参数（未使用）
 *
 * @details 任务执行流程：
 *   1. 使用 can_device 已注册并启动的 CAN1 舵向电机与 CAN2 驱动电机
 *   2. 初始化底盘驱动速度环与舵向串级 PID 参数
 *   3. 周期性调用底盘控制函数（2ms 周期）
 */
void chassis_task(void* argument) {
  RM_UNUSED(argument);

  LOG_DEBUG("底盘任务", "任务开始初始化底盘控制");
  /* CAN1/CAN2 及底盘驱动、舵向电机已由 can_device 完成注册和启动。 */
  chassis_status = OK;

  /* 初始化底盘驱动速度环与舵向串级 PID */
  chassis_speed_pid_init();
  LOG_INFO("底盘任务", "底盘驱动与舵向 PID 已初始化");

  /* 主控制循环（固定 2ms = 500Hz 控制周期，消除任务执行耗时带来的周期抖动） */
  TickType_t last_wake = xTaskGetTickCount();
  while (1) {
    /* 执行底盘模式控制（根据遥控器状态） */
    Chassis_Mode();

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(2U));
  }
}
