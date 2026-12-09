# chassis_control_dr16

> 四轮组舵轮底盘控制模块 (DR16 遥控器)

## 概述

本模块负责底盘遥控指令映射、电机/PID 生命周期管理、安全停机与 3D 仿真遥测汇总；舵轮运动学逆解、劣弧优化与三次余弦降速公式封装在 [chassis_dynamics](../../../app/chassis/chassis_dynamics.md) 中：
- **CAN2 (`0x200`)**：4 台 M3508 驱动电机（左前 1、右前 2、右后 3、左后 4）
- **CAN1 (`0x1FF`)**：4 台 GM6020 舵向电机（左前 1、右前 2、右后 3、左后 4）

## 电机与重新装配标定配置

| 轮位 / 索引 | 设备 ID | 驱动 M3508 | 舵向 GM6020 |
| --- | :---: | --- | --- |
| 左前 `FL` (`[0]`) | 1 | CAN2 `0x200` 槽 0 (`0x201`) | CAN1 `0x1FF` 槽 0 (`0x205`) |
| 右前 `FR` (`[1]`) | 2 | CAN2 `0x200` 槽 1 (`0x202`) | CAN1 `0x1FF` 槽 1 (`0x206`) |
| 右后 `RR` (`[2]`) | 3 | CAN2 `0x200` 槽 2 (`0x203`) | CAN1 `0x1FF` 槽 2 (`0x207`) |
| 左后 `RL` (`[3]`) | 4 | CAN2 `0x200` 槽 3 (`0x204`) | CAN1 `0x1FF` 槽 3 (`0x208`) |

1. 拆装 GM6020 后：左拨杆打到 `UP`（停机卸载），手动将四轮摆正朝向 `+X`，读取 `g_chassis_sim_telemetry.steer_encoder_raw[0..3]`（`0..8191`）直接填入 `chassis_control.c` 顶部 `chassis_wheel_calib[]` 的 `.steer_zero_enc`（或在线调用 `chassis_set_steer_zero_deg()`）。
2. 按实车安装方向核对 `chassis_wheel_calib[]` 中的 `steer_reversed` 与 `drive_reversed`；几何尺寸在 `chassis_dynamics.h` 中维护。

## API 说明

| 接口 | 说明 |
| --- | --- |
| `err_t chassis_control_init(void)` | 获取 CAN2/CAN1 共享总线并注册 4 台驱动 M3508 与 4 台舵向 GM6020（须在 `FDCAN_StartAll()` 前调用） |
| `void chassis_speed_pid_init(void)` | 初始化驱动速度环 PID 与舵向位置-速度串级 PID |
| `pid_device_t* chassis_get_pid_device(uint8_t motor_index)` | 获取驱动 M3508 公共 PID 设备 |
| `pid_device_t* chassis_get_steer_pid_device(uint8_t motor_index)` | 获取舵向 GM6020 公共串级 PID 设备 |
| `dj_motor_t* chassis_get_steer_motor(uint8_t motor_index)` | 获取舵向 GM6020 电机实例 |
| `err_t chassis_set_steer_zero_deg(uint8_t motor_index, float zero_deg)` | 在线设置舵向正前方机械零点角度（°） |
| `const chassis_control_state_t* chassis_get_state(void)` | 获取底盘目标指令及四组舵轮实时解算状态快照 |
| `const chassis_sim_telemetry_t* chassis_get_sim_telemetry(void)` | 获取 3D 仿真遥测只读快照 |
| `void Chassis_Mode(void)` | 2 ms 周期入口：左拨杆中档正常舵轮控制，下档小陀螺模式，离线或上档安全停止 |
