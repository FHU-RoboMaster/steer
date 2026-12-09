/**
 * @file chassis_dynamics.h
 * @brief 底盘运动学与动力学模块接口（四轮组舵轮运动学逆解、劣弧优化、三次余弦降速与姿态前馈）
 */
#pragma once

#define CHASSIS_DYNAMICS_WHEEL_COUNT (4U)

/** 车体几何尺寸与死区阈值（实车测量：轮半径 52.5 mm，相邻轮中心距 317.1285 mm） */
#define CHASSIS_DYNAMICS_WHEEL_RADIUS_M (0.0525f)
#define CHASSIS_DYNAMICS_WHEELBASE_M (0.3171285f)
#define CHASSIS_DYNAMICS_TRACK_WIDTH_M (0.3171285f)
#define CHASSIS_DYNAMICS_CMD_DEADZONE_RPM (20.0f)
#define CHASSIS_DYNAMICS_WHEEL_DEADZONE_RPM (20.0f)
/** 舵轮劣弧优化翻转阈值（>90° 加入 2° 滞回区，避免 ±90° 临界处来回翻转抖动） */
#define CHASSIS_DYNAMICS_OPTIMIZE_FLIP_DEG (92.0f)

/**
 * @brief 将任意有限角度归一化到严格左闭右开区间 [0, 360)°
 */
float chassis_dynamics_wrap_deg_360(float deg);

/**
 * @brief 四轮组舵轮运动学逆解与等比例速度限幅
 *
 * 坐标系约定：+X 前 (0°)、+Y 左 (90°)、+Z 上、+wz 顺时针旋转。
 * 数组顺序固定为顺时针 [FL, FR, RR, RL] = [0, 1, 2, 3]（对应 1, 2, 3, 4 号电机）。
 *
 * @param vx              底盘前进速度指令（+X，M3508 转子 RPM 等效量）
 * @param vy              底盘左移速度指令（+Y，M3508 转子 RPM 等效量）
 * @param wz              底盘顺时针旋转指令（+wz，M3508 转子 RPM 等效量）
 * @param max_wheel_rpm   单轮最大允许转速限幅（<= 0 时不限幅）
 * @param hold_angle_deg  单轮速度落入死区时保持的参考舵角 [4]（可为 NULL，为 NULL 时默认 0°）
 * @param out_angle_deg   输出四轮纯运动学期望舵角 [0, 360)°
 * @param out_speed_rpm   输出四轮等比例限幅后的期望轮速 RPM（非负）
 */
void chassis_dynamics_swerve_inverse(
    float vx, float vy, float wz, float max_wheel_rpm,
    const float hold_angle_deg[CHASSIS_DYNAMICS_WHEEL_COUNT],
    float out_angle_deg[CHASSIS_DYNAMICS_WHEEL_COUNT],
    float out_speed_rpm[CHASSIS_DYNAMICS_WHEEL_COUNT]);

/**
 * @brief 单组舵轮 ±90° 劣弧优化与三次余弦 cos^3(e) 降速
 *
 * @param current_deg     当前舵轮逻辑角 [0, 360)°（相对车体正前方 +X）
 * @param hold_deg        死区停转时保持的上一周期目标逻辑角 [0, 360)°
 * @param desired_deg     纯运动学解算出的期望舵角 [0, 360)°
 * @param desired_rpm     纯运动学解算出的期望轮速 RPM（非负）
 * @param out_target_deg  输出劣弧优化后的目标逻辑舵角 [0, 360)°
 * @param out_error_deg   输出劣弧优化后的舵角误差 [-90, 90]°
 * @param out_drive_rpm   输出劣弧反向与 cos^3(e) 降速后的驱动轮目标转子 RPM
 */
void chassis_dynamics_swerve_optimize_wheel(float current_deg, float hold_deg,
                                            float desired_deg,
                                            float desired_rpm,
                                            float *out_target_deg,
                                            float *out_error_deg,
                                            float *out_drive_rpm);

/* ==================== 姿态重力前馈与兼容接口 ==================== */

void chassis_dynamics_set_attitude(float yaw, float pitch, float roll,
                                   float motor_yaw, float motor_pitch);

/**
 * @brief 单组舵轮坡面重力前馈补偿（将车体坡面重力投影到单轮当前滚动方向）
 * @param wheel_angle_deg 该轮当前逻辑舵角 [0, 360)°（相对正前方 +X）
 * @return 驱动轮 M3508 前馈电流指令
 */
float chassis_dynamics_swerve_wheel_feedforward(float wheel_angle_deg);

/**
 * @brief 四轮组舵轮坡面重力前馈补偿（按各轮当前舵角将车体坡面重力投影到轮面滚动方向）
 *
 * @param wheel_angle_deg  四轮当前逻辑舵角 [0, 360)°（相对正前方 +X），顺序 [FL, FR, RR, RL]
 * @param out_current      输出各驱动轮 M3508 前馈电流指令（叠加到速度环 PID 输出）
 */
void chassis_dynamics_swerve_feedforward(
    const float wheel_angle_deg[CHASSIS_DYNAMICS_WHEEL_COUNT],
    float out_current[CHASSIS_DYNAMICS_WHEEL_COUNT]);

/** @deprecated 麦轮旧兼容接口（供未编译的 vt13 旧代码兼容，舵轮请使用 chassis_dynamics_swerve_*） */
void chassis_dynamics_feedforward(
    float out_current[CHASSIS_DYNAMICS_WHEEL_COUNT]);

/** @deprecated 麦轮旧兼容接口（供未编译的 vt13 旧代码兼容，舵轮请使用 chassis_dynamics_swerve_inverse） */
void chassis_dynamics_inverse(float vx, float vy, float wz,
                              float out[CHASSIS_DYNAMICS_WHEEL_COUNT]);
