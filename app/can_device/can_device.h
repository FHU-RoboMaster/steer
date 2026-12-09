#pragma once

#include "comp_cmd.h"
#include "dj_motor_def.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 获取 FDCAN1 共享的 DJI 电机总线对象。
 *
 * 挂载设备：4 台底盘舵向 GM6020（ID 1..4，控制组 0x1FF）+
 *          云台 YAW GM6020（ID 5，控制组 0x2FF）。
 * @return 已初始化的共享总线指针；未初始化时返回 NULL。
 */
dj_motor_bus_t* can_device_get_fdcan1_dj_bus(void);

/**
 * @brief 获取 FDCAN2 共享的 DJI 电机总线对象。
 *
 * 挂载设备：4 台底盘驱动 M3508（ID 1..4，控制组 0x200）+
 *          拨弹 M2006（ID 6，控制组 0x1FF）。
 * @return 已初始化的共享总线指针；未初始化时返回 NULL。
 */
dj_motor_bus_t* can_device_get_fdcan2_dj_bus(void);

/**
 * @brief 获取 FDCAN3 共享的 DJI 电机总线对象。
 *
 * 挂载设备：2 台摩擦轮 M3508（ID 7..8，控制组 0x1FF 槽 2..3）+
 *          云台 PITCH GM6020（ID 2，控制组 0x1FF 槽 1）。
 * 同属 0x1FF 控制组的发射机构与云台必须复用该总线实例，避免拼包互相覆盖。
 * @return 已初始化的共享总线指针；未初始化时返回 NULL。
 */
dj_motor_bus_t* can_device_get_fdcan3_dj_bus(void);

/**
 * @brief 完成三路 FDCAN 对象绑定、过滤器配置、设备注册与总线启动。
 *
 * 在 RTOS 调度器启动前调用一次即可；内部任一步骤失败即进入 Error_Handler()。
 */
void can_device_Init(void);

/**
 * @brief 注册所有 FDCAN 设备及其 RX 回调。
 *
 * 须在 STM32FDCAN_Init() 之后、FDCAN_StartAll() 之前调用，确保任务之间不会
 * 竞争 STM32FDCAN_SubscribeRx() 与设备对象初始化。
 * @return OK 成功；否则为失败步骤返回的错误码。
 */
err_t FDCAN_RegisterAllDevices(void);

/**
 * @brief 启动全部 FDCAN 总线（FDCAN1 / FDCAN2 / FDCAN3）。
 *
 * 所有设备注册完成后才允许调用；调用后禁止新增 RX 订阅者。
 * @return OK 成功；否则为失败步骤返回的错误码。
 */
err_t FDCAN_StartAll(void);

#ifdef __cplusplus
}
#endif
