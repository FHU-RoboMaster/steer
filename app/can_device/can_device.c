#include "can_device.h"

#include "bsp_fdcan.h"
#include "chassis_control.h"
#include "dj_motor_ctrl.h"
#include "fdcan.h"
#include "gimbal_control.h"
#include "main.h"
#include "shoot_control.h"

/* 三路 FDCAN 控制块：
 * - FDCAN1：4 台底盘舵向 GM6020 (ID 1..4, 0x1FF) + 云台 YAW GM6020 (ID 5, 0x2FF)
 * - FDCAN2：4 台底盘驱动 M3508 (ID 1..4, 0x200) + 拨弹 M2006 (ID 6, 0x1FF)
 * - FDCAN3：2 台摩擦轮 M3508 (ID 7..8, 0x1FF) + 云台 PITCH GM6020 (ID 2, 0x1FF) */
static STM32FDCAN_t fdcan1_instance;
static STM32FDCAN_t fdcan2_instance;
static STM32FDCAN_t fdcan3_instance;

/* 每条物理 CAN 仅维护一个共享 DJI 总线对象，统一 RX 分发并防止同组槽位互相清零。 */
static dj_motor_bus_t fdcan1_dj_bus;
static dj_motor_bus_t fdcan2_dj_bus;
static dj_motor_bus_t fdcan3_dj_bus;

dj_motor_bus_t* can_device_get_fdcan1_dj_bus(void) {
  return fdcan1_dj_bus.initialized ? &fdcan1_dj_bus : NULL;
}

dj_motor_bus_t* can_device_get_fdcan2_dj_bus(void) {
  return fdcan2_dj_bus.initialized ? &fdcan2_dj_bus : NULL;
}

dj_motor_bus_t* can_device_get_fdcan3_dj_bus(void) {
  return fdcan3_dj_bus.initialized ? &fdcan3_dj_bus : NULL;
}

/**
 * @brief 统一检查初始化步骤的返回码。
 * @param status 任一步骤的返回码；非 OK 即进入 Error_Handler()。
 */
static void can_device_check(err_t status) {
  if (status != OK) {
    Error_Handler();
  }
}

/**
 * @brief 完成三路 FDCAN 对象绑定、全通过滤器配置、设备注册与总线启动。
 *
 * 须在 RTOS 调度器启动前调用一次。先绑定全部 HAL 句柄并完成过滤器配置，
 * 建立三路共享 DJI 电机总线并完成全车电机注册后，再统一启动三路总线。
 */
void can_device_Init(void) {
  can_device_check(STM32FDCAN_Init(&fdcan1_instance, &hfdcan1));
  can_device_check(STM32FDCAN_Init(&fdcan2_instance, &hfdcan2));
  can_device_check(STM32FDCAN_Init(&fdcan3_instance, &hfdcan3));

  can_device_check(
      STM32FDCAN_ConfigAcceptAllFilter(&fdcan1_instance, FDCAN_RX_FIFO1));
  can_device_check(
      STM32FDCAN_ConfigAcceptAllFilter(&fdcan2_instance, FDCAN_RX_FIFO0));
  can_device_check(
      STM32FDCAN_ConfigAcceptAllFilter(&fdcan3_instance, FDCAN_RX_FIFO0));

  can_device_check(FDCAN_RegisterAllDevices());
  can_device_check(FDCAN_StartAll());
}

err_t FDCAN_RegisterAllDevices(void) {
  err_t status;

  /* 初始化三路共享 DJI 总线（每路仅占用 1 个 bsp_fdcan RX 订阅槽）。 */
  status = dj_motor_bus_init(&fdcan1_dj_bus, &fdcan1_instance);
  if (status != OK) {
    return status;
  }

  status = dj_motor_bus_init(&fdcan2_dj_bus, &fdcan2_instance);
  if (status != OK) {
    return status;
  }

  status = dj_motor_bus_init(&fdcan3_dj_bus, &fdcan3_instance);
  if (status != OK) {
    return status;
  }

  /* 底盘：CAN2 4 台 M3508 驱动 (FL=1,FR=2,RR=3,RL=4) + CAN1 4 台 GM6020 舵向 (FL=1,FR=2,RR=3,RL=4)。 */
  status = chassis_control_init();
  if (status != OK) {
    return status;
  }

  /* 发射机构：CAN3 2 台 M3508 摩擦轮 (ID 7,8) + CAN2 1 台 M2006 拨弹 (ID 6)。 */
  status = shoot_control_init();
  if (status != OK) {
    return status;
  }

  /* 云台：CAN1 GM6020 YAW (ID 5) + CAN3 GM6020 PITCH (ID 2)。 */
  return gimbal_control_init();
}

/**
 * @brief 启动全部 FDCAN 总线（FDCAN1 / FDCAN2 / FDCAN3）。
 *
 * 所有设备注册完成后才允许调用；调用后禁止新增 RX 订阅者。
 */
err_t FDCAN_StartAll(void) {
  err_t status = STM32FDCAN_Start(&fdcan1_instance);
  if (status != OK) {
    return status;
  }
  status = STM32FDCAN_Start(&fdcan2_instance);
  if (status != OK) {
    return status;
  }
  return STM32FDCAN_Start(&fdcan3_instance);
}
