#pragma once

#include "comp_cmd.h"
#include "dj_motor_def.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 获取 FDCAN1 共享的 DJI 电机总线对象。
 *
 * 同一物理 CAN 总线（如 FDCAN1 上共用 0x1FF 组的发射机构与云台）必须共用
 * 同一个 dj_motor_bus_t，避免不同模块发送 0x1FF 时互相把对方槽位清零。
 * @return 已初始化的共享总线指针；未初始化时返回 NULL。
 */
dj_motor_bus_t* can_device_get_fdcan1_dj_bus(void);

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
