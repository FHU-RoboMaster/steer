# chassis_dynamics

底盘运动学与动力学模块：实现四轮组舵轮**刚体运动学逆解**、**等比例速度限幅**、**`±90°` 劣弧优化**、**三次余弦 $\cos^3(e)$ 降速**及**姿态重力前馈补偿**，与硬件电机驱动和遥控协议解耦。

## 物理与几何参数

| 参数 | 值 | 说明 |
| --- | --- | --- |
| `CHASSIS_DYNAMICS_WHEEL_RADIUS_M` | `0.0525f` | 舵轮有效半径 `r = 52.5 mm` |
| `CHASSIS_DYNAMICS_WHEELBASE_M` | `0.3171285f` | 前后轴距 `L = 317.1285 mm` |
| `CHASSIS_DYNAMICS_TRACK_WIDTH_M` | `0.3171285f` | 左右轮距 `W = 317.1285 mm` |
| `CHASSIS_DYNAMICS_CMD_DEADZONE_RPM` | `20.0f` | 底盘整体速度指令死区 (RPM) |
| `CHASSIS_DYNAMICS_WHEEL_DEADZONE_RPM` | `20.0f` | 单轮停转与锁角死区 (RPM) |

## 常用接口

### 1. 四轮组舵轮运动学逆解

```c
#include "chassis_dynamics.h"

float kinematic_deg[CHASSIS_DYNAMICS_WHEEL_COUNT];
float kinematic_rpm[CHASSIS_DYNAMICS_WHEEL_COUNT];
chassis_dynamics_swerve_inverse(vx, vy, wz, max_wheel_rpm, hold_deg,
                                kinematic_deg, kinematic_rpm);
```

- **坐标系**：`+X` 前 (`0°`)、`+Y` 左 (`90°`)、`+Z` 上、`+wz` 俯视顺时针旋转。
- **轮位顺序**：固定顺时针 `[0]=FL(ID1), [1]=FR(ID2), [2]=RR(ID3), [3]=RL(ID4)`。
- **刚体合成公式**：$v_{ix} = v_x + \omega_z r_{iy}$，$v_{iy} = v_y - \omega_z r_{ix}$，$v_i = \sqrt{v_{ix}^2 + v_{iy}^2}$，$\alpha_i = \operatorname{atan2}(v_{iy}, v_{ix})$。

### 2. 单轮劣弧优化与三次余弦降速

```c
float target_deg, error_deg, drive_rpm;
chassis_dynamics_swerve_optimize_wheel(current_deg, prev_target_deg,
                                       kinematic_deg[i], kinematic_rpm[i],
                                       &target_deg, &error_deg, &drive_rpm);
```

- **死区锁角**：`desired_rpm < 20 RPM` 时保持 `prev_target_deg` 不变，驱动轮速置 `0`。
- **`±90°` 劣弧优化**：舵角最短路径误差超过 `±90°` 时，目标舵角旋转 `180°` 并翻转驱动轮方向。
- **三次余弦降速**：驱动转速乘以 $\max(0, \cos e)^3$，在大角度偏差（`45°~90°`）时显著抑制转向侧滑拖拽。
