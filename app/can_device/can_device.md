# can_device

> FDCAN 设备统一初始化模块

`can_device` 是全车三路 FDCAN 总线设备的**集中初始化与注册入口**。它负责 HAL FDCAN 句柄与 BSP 对象的绑定、全通过滤器/全局过滤器配置、三路共享 DJI 电机总线的初始化与全车电机注册，以及三路 FDCAN 总线的统一启动。

## 文件说明

| 文件 | 说明 |
| --- | --- |
| `can_device.h` | 对外 API：`can_device_Init()`、`FDCAN_RegisterAllDevices()`、`FDCAN_StartAll()` 及三路共享总线获取接口 `can_device_get_fdcan1/2/3_dj_bus()` |
| `can_device.c` | 模块实现：持有 FDCAN1 / FDCAN2 / FDCAN3 的 `STM32FDCAN_t` 与共享 `dj_motor_bus_t` 实例，完成初始化时序 |

## 全车 CAN 总线与电机分配

| 总线 | Message RAM 区间 | 过滤器配置 | 挂载电机与 CAN ID | 控制组 / 反馈 ID |
| --- | --- | --- | --- | --- |
| **CAN1 (`FDCAN1`)** | `[0, 736)` | 全通 → FIFO1 | 4 台舵向 GM6020：左前 1、右前 2、右后 3、左后 4<br>云台 YAW GM6020：5 | `0x1FF` (`0x205..0x208`)<br>`0x2FF` (`0x209`) |
| **CAN2 (`FDCAN2`)** | `[800, 1536)` | 全通 → FIFO0 | 4 台驱动 M3508：左前 1、右前 2、右后 3、左后 4<br>拨弹 M2006：6 | `0x200` (`0x201..0x204`)<br>`0x1FF` (`0x206`) |
| **CAN3 (`FDCAN3`)** | `[1600, 2336)` | 全通 → FIFO0 | 2 台摩擦轮 M3508：7、8<br>云台 PITCH GM6020：2 | `0x1FF` 槽 2、3 (`0x207..0x208`)<br>`0x1FF` 槽 1 (`0x206`) |

> 每条物理 FDCAN 仅维护一个共享 `dj_motor_bus_t`，特别保证 CAN3 上共享 `0x1FF` 控制组的摩擦轮（槽 2/3）与云台 PITCH（槽 1）协同拼包、互不覆盖。

## 初始化时序

`can_device_Init()` 须在 **RTOS 调度器启动前**调用一次（`main.c` 中 `MX_FDCAN1/2/3_Init()` 之后、`osKernelStart()` 之前）。内部任一步骤失败立即进入 `Error_Handler()`：

```text
main.c (CubeMX)
  └─ MX_FDCAN1_Init() / MX_FDCAN2_Init() / MX_FDCAN3_Init()

can_device_Init()                                              # 调度器启动前调用
  ├─ STM32FDCAN_Init(&fdcan1/2/3_instance, &hfdcan1/2/3)       # 1. 绑定对象并校验 Message RAM
  ├─ STM32FDCAN_ConfigAcceptAllFilter(...)                     # 2. 配置三路过滤器与全局过滤器
  ├─ FDCAN_RegisterAllDevices()                                # 3. 初始化共享总线并注册全车电机
  │    ├─ dj_motor_bus_init(&fdcan1/2/3_dj_bus, ...)
  │    ├─ chassis_control_init()                               #    CAN2 驱动 M3508 + CAN1 舵向 GM6020
  │    ├─ shoot_control_init()                                 #    CAN3 摩擦轮 M3508 + CAN2 拨弹 M2006
  │    └─ gimbal_control_init()                                #    CAN1 YAW GM6020 + CAN3 PITCH GM6020
  └─ FDCAN_StartAll()                                          # 4. 启动 FDCAN1 / FDCAN2 / FDCAN3
```
