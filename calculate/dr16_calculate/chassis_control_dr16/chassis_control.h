/**
 * @file chassis_control.h
 * @brief 四轮组舵轮底盘控制接口
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "comp_cmd.h"
#include "dj_motor_ctrl.h"
#include "pid_device.h"

/** 底盘轮组数量（四轮组舵轮） */
#define CHASSIS_WHEEL_COUNT (4U)

/** 底盘电机索引枚举（顺时针：[FL, FR, RR, RL] = [0, 1, 2, 3]，对应 ID 1, 2, 3, 4） */
typedef enum {
  CHASSIS_MOTOR_FL = 0, /**< 左前轮（ID 1） */
  CHASSIS_MOTOR_FR = 1, /**< 右前轮（ID 2） */
  CHASSIS_MOTOR_RR = 2, /**< 右后轮（ID 3） */
  CHASSIS_MOTOR_RL = 3  /**< 左后轮（ID 4） */
} chassis_motor_index_e;

typedef struct {
  float vx;
  float vy;
  float wz;
} chassis_control_command_t;

/** 单组舵轮解算与闭环调试状态 */
typedef struct {
  float target_angle_deg;  /**< 舵轮逻辑目标角（相对正前方 +X，[0, 360)°） */
  float motor_target_deg;  /**< 叠加零点偏置后的 GM6020 目标编码器角 [0, 360)° */
  float current_angle_deg; /**< 舵轮当前逻辑角（相对正前方 +X，[0, 360)°） */
  float angle_error_deg;   /**< 劣弧优化后的舵角误差 [-90, 90]° */
  float target_speed_rpm;  /**< 驱动轮 M3508 目标转子转速 (RPM) */
  bool steer_valid;        /**< 舵向电机是否已收到有效反馈 */
} chassis_swerve_module_state_t;

typedef struct {
  chassis_control_command_t command;
  float command_limit;
  uint8_t enabled;
  chassis_swerve_module_state_t modules[CHASSIS_WHEEL_COUNT];
} chassis_control_state_t;

/**
 * @brief 舵轮 3D 仿真遥测快照（连续紧凑全局结构，供 EmberProbe SWD 实时采样）。
 *
 * 轮序固定为 [FL, FR, RR, RL] = [0, 1, 2, 3]（对应 1, 2, 3, 4 号电机）。
 * 坐标系：+X 正前方(0°)、+Y 正左方(90°)、+Z 正上方、+wz 顺时针旋转。
 */
typedef struct {
  uint32_t seq;     /**< 周期递增序号（每 2ms 控制周期自增 1） */
  uint32_t tick_ms; /**< HAL_GetTick() 时间戳 (ms) */
  float cmd_vx;     /**< 死区处理后前进速度指令（M3508 转子 RPM 等效量） */
  float cmd_vy;     /**< 死区处理后左移速度指令（M3508 转子 RPM 等效量） */
  float cmd_wz;     /**< 死区处理后顺时针旋转指令（M3508 转子 RPM 等效量） */
  float kinematic_angle_deg[CHASSIS_WHEEL_COUNT]; /**< 纯运动学期望舵角 [0, 360)°（无电机在线时亦可观测） */
  float kinematic_speed_rpm[CHASSIS_WHEEL_COUNT]; /**< 纯运动学限幅轮速 RPM（无电机在线时亦可观测） */
  float target_angle_deg[CHASSIS_WHEEL_COUNT];    /**< 劣弧优化后的舵轮逻辑目标角 [0, 360)° */
  float current_angle_deg[CHASSIS_WHEEL_COUNT];   /**< GM6020 当前舵轮逻辑角 [0, 360)°（停机手转轮亦实时更新） */
  float angle_error_deg[CHASSIS_WHEEL_COUNT];     /**< 劣弧优化后的舵角误差 [-90, 90]° */
  float target_speed_rpm[CHASSIS_WHEEL_COUNT];    /**< 劣弧反向+余弦降速后的驱动轮目标转子 RPM */
  float actual_speed_rpm[CHASSIS_WHEEL_COUNT];    /**< M3508 实测转子 RPM（停机推车亦实时更新） */
  uint16_t steer_encoder_raw[CHASSIS_WHEEL_COUNT];/**< GM6020 硬件原始编码器值 0..8191（便于核对零点标定） */
  float imu_yaw_deg;         /**< DM-IMU 航向角 (°) */
  float imu_pitch_deg;       /**< DM-IMU 俯仰角 (°) */
  float imu_roll_deg;        /**< DM-IMU 横滚角 (°) */
  uint8_t mode;              /**< 0=离线停止, 1=正常舵轮, 2=小陀螺, 3=UP停止, 4=异常停止 */
  uint8_t steer_online_mask; /**< bit0..3 对应 FL/FR/RR/RL 舵向电机在线位 */
  uint8_t drive_online_mask; /**< bit0..3 对应 FL/FR/RR/RL 驱动电机在线位 */
  uint8_t imu_online;        /**< 1=DM-IMU 在线且欧拉角有效，0=离线 */
} chassis_sim_telemetry_t;

/** 全局 3D 仿真遥测实例（位于 DTCMRAM，支持 EmberProbe 无侵入采样）。 */
extern chassis_sim_telemetry_t g_chassis_sim_telemetry;

/**
 * @brief 注册底盘驱动与舵向电机（须在共享总线初始化后、CAN Start 前调用）
 * @return OK 成功；其他为错误码
 */
err_t chassis_control_init(void);

/**
 * @brief 初始化底盘驱动速度环与舵向串级 PID 参数
 */
void chassis_speed_pid_init(void);

/** 获取驱动 M3508 公共 PID 设备；索引见 chassis_motor_index_e，越界返回 NULL。
 *  控制前须完成 chassis_control_init 和 chassis_speed_pid_init。 */
pid_device_t* chassis_get_pid_device(uint8_t motor_index);

/** 获取舵向 GM6020 公共串级 PID 设备；索引见 chassis_motor_index_e，越界返回 NULL。
 *  控制前须完成 chassis_control_init 和 chassis_speed_pid_init。 */
pid_device_t* chassis_get_steer_pid_device(uint8_t motor_index);

/** 获取舵向 GM6020 实例；索引见 chassis_motor_index_e，越界返回 NULL。 */
dj_motor_t* chassis_get_steer_motor(uint8_t motor_index);

/**
 * @brief 在线标定单个舵向电机的机械零点角度（对应轮朝正前方 +X）。
 * @param motor_index 轮位索引，见 chassis_motor_index_e。
 * @param zero_deg 轮朝正前方时 GM6020 逻辑编码器角度（°）。
 * @return OK 成功；索引越界或参数非有限值返回 ARG_ERR。
 */
err_t chassis_set_steer_zero_deg(uint8_t motor_index, float zero_deg);

/** 获取当前底盘指令与四组舵轮只读状态快照，供调试观察。 */
const chassis_control_state_t* chassis_get_state(void);

/** 获取当前舵轮 3D 仿真遥测只读快照。 */
const chassis_sim_telemetry_t* chassis_get_sim_telemetry(void);

/**
 * @brief 底盘模式控制（周期调用）。中档正常舵轮控制，下档小陀螺模式，其余安全停止。
 */
void Chassis_Mode(void);
