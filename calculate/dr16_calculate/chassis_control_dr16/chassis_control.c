/**
 * @file chassis_control.c
 * @brief 四轮组舵轮底盘控制实现（DR16 遥控器）
 */
#include "chassis_control.h"
#include "bsp_log.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "can_device.h"
#include "chassis_dynamics.h"
#include "comp_utils.h"
#include "dj_motor_ctrl.h"
#include "dr16.h"
#include "imu_485_task.h"
#include "pid_location.h"

/* DR16 task owns the decoded command and updates it periodically. */
extern DR16_t *dr16;

typedef enum {
  CHASSIS_MODE_OFFLINE = 0U,
  CHASSIS_MODE_NORMAL = 1U,
  CHASSIS_MODE_SMALL_GYRO = 2U,
  CHASSIS_MODE_SW_UP_STOP = 3U,
  CHASSIS_MODE_INVALID_STOP = 4U,
} chassis_mode_e;

/**
 * @brief 单组舵轮硬件映射与标定参数（顺时针：[FL, FR, RR, RL] = [0, 1, 2, 3]）
 *
 * 【重新装配舵向 GM6020 / 驱动 M3508 后的标定步骤】
 * 1. 核对 CAN ID：CAN1(舵向 6020) 与 CAN2(驱动 C620) 均为 FL=1, FR=2, RR=3, RL=4。
 * 2. 标定舵向零点 steer_zero_enc（拆装 6020 后必做）：
 *    (1) 左拨杆打到 UP（停机卸载，电机无力矩但遥测持续刷新）；
 *    (2) 手动将四轮摆正朝向车体正前方 (+X)；
 *    (3) 读取 g_chassis_sim_telemetry.steer_encoder_raw[0..3] (0..8191) 直接填入
 *        .steer_zero_enc（无需手算 8192 - raw；若需偏转 180° 可直接写 raw + 4096U）。
 * 3. 核对舵向方向 steer_reversed：
 *    停机下从车顶俯视逆时针掰轮（正前 -> 正左），current_angle_deg 应从 0° 增至 90°；
 *    若反向减至 270°，将该轮 .steer_reversed 取反。
 * 4. 核对驱动方向 drive_reversed：
 *    左拨杆 MID 轻推左摇杆向前 (+vx)，若单轮向后拉，将该轮 .drive_reversed 取反
 *    （或 .steer_zero_enc 加 4096U，二选一，勿同时改）。
 * 5. 原地旋转复验：轻推右摇杆向右 (+wz 顺时针)，四轮应切向排成圆形平稳顺时针自转。
 */
typedef struct {
  uint8_t can_id;          /**< CAN1 舵向与 CAN2 驱动共用的电机 ID (1..4) */
  uint16_t steer_zero_enc; /**< 轮朝正前 (+X) 时 GM6020 原始编码器值 (0..8191) */
  bool steer_reversed;     /**< 舵向 GM6020 方向取反（俯视逆时针为正） */
  bool drive_reversed;     /**< 驱动 M3508 方向取反（0° 时向前为正） */
  const char *name;        /**< 轮位名称（日志打印用） */
} chassis_wheel_calib_t;

static const chassis_wheel_calib_t chassis_wheel_calib[CHASSIS_WHEEL_COUNT] = {
    /*                    ID  零点编码  舵向反向  驱动反向   轮位 */
    [CHASSIS_MOTOR_FL] = {1U, 3405U,    true,     true,     "左前"},
    [CHASSIS_MOTOR_FR] = {2U, 4069U,    true,     false,    "右前"},
    [CHASSIS_MOTOR_RR] = {3U, 4115U,    true,     false,    "右后"},
    [CHASSIS_MOTOR_RL] = {4U, 6750U,    true,     true,     "左后"},
};

/* 底盘速度映射参数（M3508 转子 RPM 等效量） */
#define CHASSIS_NORMAL_LINEAR_SPEED (3000.0f)
#define CHASSIS_NORMAL_WZ_SPEED (3000.0f)
#define CHASSIS_SMALL_GYRO_LINEAR_SPEED (5000.0f)
#define CHASSIS_SMALL_GYRO_WZ_SPEED (3000.0f)
#define CHASSIS_DRIVE_MAX_SPEED (8000.0f)
#define CHASSIS_STEER_OFFLINE_TIMEOUT_MS (50U)

/* 底盘电机总线与实例（CAN2 驱动 M3508 + CAN1 舵向 GM6020） */
static dj_motor_bus_t *chassis_drive_bus;
static dj_motor_bus_t *chassis_steer_bus;
dj_motor_t chassis_motors[CHASSIS_WHEEL_COUNT];
static dj_motor_t chassis_steer_motors[CHASSIS_WHEEL_COUNT];

/* 驱动速度环与舵向串级 PID 实例 */
static PIDInstance pid_speed[CHASSIS_WHEEL_COUNT];
static pid_device_t chassis_pid_devices[CHASSIS_WHEEL_COUNT];
static PIDInstance pid_steer_speed[CHASSIS_WHEEL_COUNT];
static PIDInstance pid_steer_location[CHASSIS_WHEEL_COUNT];
static pid_device_t chassis_steer_pid_devices[CHASSIS_WHEEL_COUNT];

/* 底盘状态、标定零点与前馈缓存 */
static chassis_control_state_t chassis_control_state_;
__attribute__((used)) chassis_sim_telemetry_t g_chassis_sim_telemetry;
static float chassis_steer_zero_deg[CHASSIS_WHEEL_COUNT];
static float torque_ff_current[CHASSIS_WHEEL_COUNT];
static bool chassis_stop_pid_reset_done;
static bool chassis_steer_angle_latched[CHASSIS_WHEEL_COUNT];
static uint8_t chassis_steer_fb_missing_mask;

/** 根据原始编码器零点与舵向安装方向，计算运行时逻辑零点角 [0, 360)°。 */
static float chassis_calc_steer_zero_deg(uint16_t encoder_raw,
                                         bool steer_reversed) {
  float zero_deg = dj_motor_drv_encoder_to_deg((uint16_t)(encoder_raw % 8192U));
  if (steer_reversed) {
    zero_deg = -zero_deg;
  }
  return chassis_dynamics_wrap_deg_360(zero_deg);
}

/** 复位底盘驱动与舵向所有 PID 实例。 */
static void chassis_reset_all_pids(void) {
  for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i) {
    PIDReset(&pid_speed[i]);
    PIDReset(&pid_steer_speed[i]);
    PIDReset(&pid_steer_location[i]);
  }
}

/** 在 VERIFY 停机前记录轮位和控制目标，仅在故障路径格式化浮点数。 */
static void chassis_log_motor_failure(const char *bus_name, uint8_t motor_index,
                                      const char *operation, err_t result,
                                      const char *val_label, float target_val,
                                      float feedforward) {
#if BSP_LOG_ENABLED
  char target_text[32];
  char feedforward_text[32];
  LOG_FATAL(
      "底盘计算", "%s %s失败 wheel=%s motor=%u err=%d %s=%s ff=%s", bus_name,
      operation, chassis_wheel_calib[motor_index].name,
      (unsigned)chassis_wheel_calib[motor_index].can_id, (int)result, val_label,
      Float2StrN(target_text, sizeof(target_text), target_val) >= 0
          ? target_text
          : "<invalid>",
      Float2StrN(feedforward_text, sizeof(feedforward_text), feedforward) >= 0
          ? feedforward_text
          : "<invalid>");
#else
  RM_UNUSED(bus_name);
  RM_UNUSED(motor_index);
  RM_UNUSED(operation);
  RM_UNUSED(result);
  RM_UNUSED(val_label);
  RM_UNUSED(target_val);
  RM_UNUSED(feedforward);
#endif
}

/** 执行单轮驱动速度环闭环；瞬态 CAN 发送拥塞允许下周期重试。 */
static void chassis_apply_drive_speed(uint8_t motor_index,
                                      const char *operation) {
  const float target_rpm =
      chassis_control_state_.modules[motor_index].target_speed_rpm;
  const float feedforward = torque_ff_current[motor_index];
  const err_t result =
      isfinite(target_rpm) && isfinite(feedforward)
          ? pid_device_control_speed(&chassis_pid_devices[motor_index],
                                     target_rpm, feedforward)
          : ARG_ERR;
  if ((result != OK) && (result != BUSY) && (result != FAILED)) {
    chassis_log_motor_failure("CAN2", motor_index, operation, result, "rpm",
                              target_rpm, feedforward);
    VERIFY(result == OK);
  }
}

/** 执行单轮舵向位置串级闭环（跨 0°/360° 最短路径）；瞬态 CAN 拥塞允许下周期重试。 */
static void chassis_apply_steer_angle(uint8_t motor_index,
                                      const char *operation) {
  const float target_deg =
      chassis_control_state_.modules[motor_index].motor_target_deg;
  const err_t result =
      isfinite(target_deg)
          ? pid_device_control_location(&chassis_steer_pid_devices[motor_index],
                                        target_deg, 0.0f, true)
          : ARG_ERR;
  if ((result != OK) && (result != BUSY) && (result != FAILED)) {
    chassis_log_motor_failure("CAN1", motor_index, operation, result, "deg",
                              target_deg, 0.0f);
    VERIFY(result == OK);
  }
}

/**
 * @brief 注册底盘四个驱动 M3508（CAN2）与四个舵向 GM6020（CAN1）电机
 * @return OK 或错误码
 */
err_t chassis_control_init(void) {
  LOG_DEBUG("底盘计算", "开始注册 CAN2 驱动 M3508 与 CAN1 舵向 GM6020 电机");
  chassis_drive_bus = can_device_get_fdcan2_dj_bus();
  chassis_steer_bus = can_device_get_fdcan1_dj_bus();
  ASSERT((chassis_drive_bus != NULL) && (chassis_steer_bus != NULL));
  if ((chassis_drive_bus == NULL) || (chassis_steer_bus == NULL)) {
    LOG_FATAL("底盘计算", "FDCAN2 驱动或 FDCAN1 舵向共享总线未初始化 err=%d",
              (int)STATE_ERR);
    return STATE_ERR;
  }

  memset(&chassis_control_state_, 0, sizeof(chassis_control_state_));
  memset(&g_chassis_sim_telemetry, 0, sizeof(g_chassis_sim_telemetry));
  memset(torque_ff_current, 0, sizeof(torque_ff_current));
  chassis_control_state_.command_limit = CHASSIS_DRIVE_MAX_SPEED;
  chassis_stop_pid_reset_done = false;
  memset(chassis_steer_angle_latched, 0, sizeof(chassis_steer_angle_latched));
  chassis_steer_fb_missing_mask = 0U;

  /* 实车轮位与编号顺时针对应：[0] FL=1, [1] FR=2, [2] RR=3, [3] RL=4 */
  for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i) {
    const chassis_wheel_calib_t *calib = &chassis_wheel_calib[i];
    chassis_steer_zero_deg[i] = chassis_calc_steer_zero_deg(
        calib->steer_zero_enc, calib->steer_reversed);

    const err_t drive_err =
        dj_motor_init(&chassis_motors[i], chassis_drive_bus, DJ_MOTOR_M3508,
                      calib->can_id, calib->drive_reversed);
    if (drive_err != OK) {
      LOG_FATAL("底盘计算", "CAN2 驱动电机初始化失败 wheel=%s motor=%u err=%d",
                calib->name, (unsigned)calib->can_id, (int)drive_err);
      VERIFY(drive_err == OK);
      return drive_err;
    }

    const err_t steer_err =
        dj_motor_init(&chassis_steer_motors[i], chassis_steer_bus,
                      DJ_MOTOR_GM6020, calib->can_id, calib->steer_reversed);
    if (steer_err != OK) {
      LOG_FATAL("底盘计算", "CAN1 舵向电机初始化失败 wheel=%s motor=%u err=%d",
                calib->name, (unsigned)calib->can_id, (int)steer_err);
      VERIFY(steer_err == OK);
      return steer_err;
    }
  }

  LOG_DEBUG("底盘计算", "底盘四个驱动 M3508 与四个舵向 GM6020 初始化完成");
  return OK;
}

static void chassis_speed_pid_init_single(PIDInstance *pid, float kp, float ki,
                                          float kd, float max_out) {
  ASSERT(pid != NULL);
  ASSERT(isfinite(kp) && isfinite(ki) && isfinite(kd));
  ASSERT(max_out > 0.0f);
  PIDInit(pid, kp, ki, kd, max_out, 3000.0f, 0.0f,
          PID_Integral_Limit | PID_Derivative_On_Measurement |
              PID_OutputFilter | PID_DerivativeFilter,
          0.0f, 0.0f, 0.0002f, 0.0002f);
}

static void chassis_steer_speed_pid_init_single(PIDInstance *pid, float kp,
                                                float ki, float kd,
                                                float max_out) {
  ASSERT(pid != NULL);
  ASSERT(isfinite(kp) && isfinite(ki) && isfinite(kd));
  ASSERT(max_out > 0.0f);
  PIDInit(pid, kp, ki, kd, max_out, 8000.0f, 0.0f,
          PID_Integral_Limit | PID_Derivative_On_Measurement |
              PID_OutputFilter | PID_DerivativeFilter,
          0.0f, 0.0f, 0.0005f, 0.0005f);
}

/** 舵向位置外环：is_optimize=true 传入误差与 0，禁止开启 PID_Derivative_On_Measurement。 */
static void chassis_steer_location_pid_init_single(PIDInstance *pid, float kp,
                                                   float ki, float kd,
                                                   float max_out) {
  ASSERT(pid != NULL);
  ASSERT(isfinite(kp) && isfinite(ki) && isfinite(kd));
  ASSERT(max_out > 0.0f);
  PIDInit(pid, kp, ki, kd, max_out, 50.0f, 0.3f,
          PID_Integral_Limit | PID_OutputFilter | PID_DerivativeFilter, 0.0f,
          0.0f, 0.0005f, 0.0005f);
}

void chassis_speed_pid_init(void) {
  /* 驱动 M3508 速度环 PID（四轮采用对称参数，避免直线加减速跑偏） */
  chassis_speed_pid_init_single(&pid_speed[CHASSIS_MOTOR_FL], 10.0f, 0.0f, 0.0f,
                                12000.0f);
  chassis_speed_pid_init_single(&pid_speed[CHASSIS_MOTOR_FR], 10.0f, 0.0f, 0.0f,
                                12000.0f);
  chassis_speed_pid_init_single(&pid_speed[CHASSIS_MOTOR_RR], 10.0f, 0.0f, 0.0f,
                                12000.0f);
  chassis_speed_pid_init_single(&pid_speed[CHASSIS_MOTOR_RL], 10.0f, 0.0f, 0.0f,
                                12000.0f);

  /* 舵向 GM6020 速度内环 PID（RPM -> 电压指令） */
  chassis_steer_speed_pid_init_single(&pid_steer_speed[CHASSIS_MOTOR_FL],
                                      100.0f, 10.0f, 0.0f, 25000.0f);
  chassis_steer_speed_pid_init_single(&pid_steer_speed[CHASSIS_MOTOR_FR],
                                      100.0f, 10.0f, 0.0f, 25000.0f);
  chassis_steer_speed_pid_init_single(&pid_steer_speed[CHASSIS_MOTOR_RR],
                                      100.0f, 10.0f, 0.0f, 25000.0f);
  chassis_steer_speed_pid_init_single(&pid_steer_speed[CHASSIS_MOTOR_RL],
                                      100.0f, 10.0f, 0.0f, 25000.0f);

  /* 舵向 GM6020 位置外环 PID（角度误差 ° -> 目标转速 RPM） */
  chassis_steer_location_pid_init_single(&pid_steer_location[CHASSIS_MOTOR_FL],
                                         6.0f, 0.0f, 0.0f, 300.0f);
  chassis_steer_location_pid_init_single(&pid_steer_location[CHASSIS_MOTOR_FR],
                                         6.0f, 0.0f, 0.0f, 300.0f);
  chassis_steer_location_pid_init_single(&pid_steer_location[CHASSIS_MOTOR_RR],
                                         6.0f, 0.0f, 0.0f, 300.0f);
  chassis_steer_location_pid_init_single(&pid_steer_location[CHASSIS_MOTOR_RL],
                                         6.0f, 0.0f, 0.0f, 300.0f);

  for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i) {
    const err_t drive_result =
        pid_device_init(&chassis_pid_devices[i], &chassis_motors[i],
                        PID_DEVICE_POSITIONAL, &pid_speed[i], NULL);
    if (drive_result != OK) {
      LOG_FATAL("底盘计算", "CAN2 驱动 PID绑定失败 wheel=%s motor=%u err=%d",
                chassis_wheel_calib[i].name,
                (unsigned)chassis_wheel_calib[i].can_id, (int)drive_result);
      VERIFY(drive_result == OK);
    }

    const err_t steer_result = pid_device_init(
        &chassis_steer_pid_devices[i], &chassis_steer_motors[i],
        PID_DEVICE_POSITIONAL, &pid_steer_speed[i], &pid_steer_location[i]);
    if (steer_result != OK) {
      LOG_FATAL("底盘计算", "CAN1 舵向 PID绑定失败 wheel=%s motor=%u err=%d",
                chassis_wheel_calib[i].name,
                (unsigned)chassis_wheel_calib[i].can_id, (int)steer_result);
      VERIFY(steer_result == OK);
    }
  }
  LOG_DEBUG("底盘计算", "四轮驱动速度环与舵向串级 PID 初始化完成");
}

pid_device_t *chassis_get_pid_device(uint8_t motor_index) {
  return motor_index < CHASSIS_WHEEL_COUNT ? &chassis_pid_devices[motor_index]
                                           : NULL;
}

pid_device_t *chassis_get_steer_pid_device(uint8_t motor_index) {
  return motor_index < CHASSIS_WHEEL_COUNT
             ? &chassis_steer_pid_devices[motor_index]
             : NULL;
}

dj_motor_t *chassis_get_steer_motor(uint8_t motor_index) {
  return motor_index < CHASSIS_WHEEL_COUNT ? &chassis_steer_motors[motor_index]
                                           : NULL;
}

err_t chassis_set_steer_zero_deg(uint8_t motor_index, float zero_deg) {
  if ((motor_index >= CHASSIS_WHEEL_COUNT) || !isfinite(zero_deg)) {
    return ARG_ERR;
  }
  chassis_steer_zero_deg[motor_index] = chassis_dynamics_wrap_deg_360(zero_deg);
  return OK;
}

const chassis_control_state_t *chassis_get_state(void) {
  return &chassis_control_state_;
}

const chassis_sim_telemetry_t *chassis_get_sim_telemetry(void) {
  return &g_chassis_sim_telemetry;
}

/** 刷新全局 3D 仿真遥测快照（停机状态下亦持续同步电机编码器与 IMU 反馈）。 */
static void chassis_update_sim_telemetry(
    uint8_t mode, float cmd_vx, float cmd_vy, float cmd_wz,
    const float kinematic_deg[CHASSIS_WHEEL_COUNT],
    const float kinematic_rpm[CHASSIS_WHEEL_COUNT]) {
  const uint32_t now_tick = HAL_GetTick();
  chassis_sim_telemetry_t snap = g_chassis_sim_telemetry;

  snap.seq += 1U;
  snap.tick_ms = now_tick;
  snap.cmd_vx = cmd_vx;
  snap.cmd_vy = cmd_vy;
  snap.cmd_wz = cmd_wz;
  snap.mode = mode;
  snap.steer_online_mask = 0U;
  snap.drive_online_mask = 0U;

  for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i) {
    if ((kinematic_deg != NULL) && (kinematic_rpm != NULL)) {
      snap.kinematic_angle_deg[i] = kinematic_deg[i];
      snap.kinematic_speed_rpm[i] = kinematic_rpm[i];
    } else {
      snap.kinematic_speed_rpm[i] = 0.0f;
    }

    snap.target_angle_deg[i] = chassis_control_state_.modules[i].target_angle_deg;
    snap.angle_error_deg[i] = chassis_control_state_.modules[i].angle_error_deg;
    snap.target_speed_rpm[i] = chassis_control_state_.modules[i].target_speed_rpm;

    dj_motor_feedback_t steer_fb;
    if ((dj_motor_get_feedback(&chassis_steer_motors[i], &steer_fb) == OK) &&
        steer_fb.valid && isfinite(steer_fb.position_deg)) {
      const float cur_deg = chassis_dynamics_wrap_deg_360(
          steer_fb.position_deg - chassis_steer_zero_deg[i]);
      snap.current_angle_deg[i] = cur_deg;
      snap.steer_encoder_raw[i] = steer_fb.encoder_raw;
      chassis_control_state_.modules[i].current_angle_deg = cur_deg;
      if (dj_motor_is_online(&chassis_steer_motors[i], now_tick, 20U)) {
        snap.steer_online_mask |= (uint8_t)(1U << i);
      }
    }

    dj_motor_feedback_t drive_fb;
    if ((dj_motor_get_feedback(&chassis_motors[i], &drive_fb) == OK) &&
        drive_fb.valid) {
      snap.actual_speed_rpm[i] = (float)drive_fb.speed_rpm;
      if (dj_motor_is_online(&chassis_motors[i], now_tick, 20U)) {
        snap.drive_online_mask |= (uint8_t)(1U << i);
      }
    } else {
      snap.actual_speed_rpm[i] = 0.0f;
    }
  }

  if ((imu_485_device != NULL) && imu_485_device->online_ &&
      ((imu_485_device->meta.valid & IMU485_VALID_EULER) != 0U) &&
      isfinite(imu_485_device->data.yaw) &&
      isfinite(imu_485_device->data.pitch) &&
      isfinite(imu_485_device->data.roll)) {
    snap.imu_yaw_deg = imu_485_device->data.yaw;
    snap.imu_pitch_deg = imu_485_device->data.pitch;
    snap.imu_roll_deg = imu_485_device->data.roll;
    snap.imu_online = 1U;
  } else {
    snap.imu_online = 0U;
  }

  g_chassis_sim_telemetry = snap;
}

/** 安全清零并发送底盘独占 CAN 控制组，仅在错误码变化时记录告警。 */
static void chassis_stop_bus_group(dj_motor_bus_t *bus, dj_motor_group_e group,
                                   const char *bus_name, const char *desc,
                                   err_t *last_err) {
  const err_t err = dj_motor_zero_and_flush(bus, group);
  if (err != *last_err) {
    if (err != OK) {
      LOG_WARN("底盘计算", "%s %s失败 err=%d", bus_name, desc, (int)err);
    }
    *last_err = err;
  }
  if ((err != OK) && (err != BUSY) && (err != FAILED)) {
    VERIFY(err == OK);
  }
}

static void chassis_stop(chassis_mode_e mode) {
  static err_t last_drive_err = OK;
  static err_t last_steer_err = OK;

  chassis_control_state_.command.vx = 0.0f;
  chassis_control_state_.command.vy = 0.0f;
  chassis_control_state_.command.wz = 0.0f;
  chassis_control_state_.enabled = 0U;

  for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i) {
    torque_ff_current[i] = 0.0f;
    chassis_steer_angle_latched[i] = false;
    chassis_control_state_.modules[i].target_speed_rpm = 0.0f;
    chassis_control_state_.modules[i].angle_error_deg = 0.0f;
  }

  if (!chassis_stop_pid_reset_done) {
    chassis_reset_all_pids();
    chassis_stop_pid_reset_done = true;
  }

  /* 使用 zero_and_flush 安全停机（CAN2 0x200 驱动组与 CAN1 0x1FF 舵向组均为底盘独占） */
  chassis_stop_bus_group(chassis_drive_bus, DJ_MOTOR_GROUP_200, "CAN2",
                         "发送停机零电流(0x200)", &last_drive_err);
  chassis_stop_bus_group(chassis_steer_bus, DJ_MOTOR_GROUP_1FF, "CAN1",
                         "发送舵向停机零电压(0x1FF)", &last_steer_err);

  chassis_update_sim_telemetry((uint8_t)mode, 0.0f, 0.0f, 0.0f, NULL, NULL);
}

/** 调用 chassis_dynamics 完成四轮舵轮运动学逆解、劣弧优化并下发双总线 PID 闭环。 */
static void chassis_execute_swerve(const char *operation, chassis_mode_e mode) {
  float vx = chassis_control_state_.command.vx;
  float vy = chassis_control_state_.command.vy;
  float wz = chassis_control_state_.command.wz;

  if (fabsf(vx) < CHASSIS_DYNAMICS_CMD_DEADZONE_RPM) vx = 0.0f;
  if (fabsf(vy) < CHASSIS_DYNAMICS_CMD_DEADZONE_RPM) vy = 0.0f;
  if (fabsf(wz) < CHASSIS_DYNAMICS_CMD_DEADZONE_RPM) wz = 0.0f;

  chassis_control_state_.enabled = 1U;
  chassis_stop_pid_reset_done = false;

  const float speed_limit = (chassis_control_state_.command_limit > 0.0f)
                                ? chassis_control_state_.command_limit
                                : CHASSIS_DRIVE_MAX_SPEED;

  /* 1. 舵轮运动学逆解与等比例限幅（见 chassis_dynamics.c） */
  float kinematic_deg[CHASSIS_WHEEL_COUNT];
  float kinematic_rpm[CHASSIS_WHEEL_COUNT];
  chassis_dynamics_swerve_inverse(
      vx, vy, wz, speed_limit, g_chassis_sim_telemetry.kinematic_angle_deg,
      kinematic_deg, kinematic_rpm);

  /* 2. 单轮在线检测、锁角防甩轮、劣弧优化、三次余弦降速、坡面重力前馈与闭环执行 */
  const uint32_t now_tick = HAL_GetTick();
  for (uint8_t i = 0U; i < CHASSIS_WHEEL_COUNT; ++i) {
    chassis_swerve_module_state_t *module = &chassis_control_state_.modules[i];

    dj_motor_feedback_t steer_fb;
    const bool steer_online = dj_motor_is_online(
        &chassis_steer_motors[i], now_tick, CHASSIS_STEER_OFFLINE_TIMEOUT_MS);
    if (!steer_online ||
        (dj_motor_get_feedback(&chassis_steer_motors[i], &steer_fb) != OK) ||
        !steer_fb.valid || !isfinite(steer_fb.position_deg)) {
      module->steer_valid = false;
      module->target_speed_rpm = 0.0f;
      module->angle_error_deg = 0.0f;
      torque_ff_current[i] = 0.0f;
      chassis_steer_angle_latched[i] = false;
      PIDReset(&pid_steer_location[i]);
      PIDReset(&pid_steer_speed[i]);

      if ((chassis_steer_fb_missing_mask & (1U << i)) == 0U) {
        chassis_steer_fb_missing_mask |= (uint8_t)(1U << i);
        LOG_WARN(
            "底盘计算",
            "CAN1 舵向电机离线或尚无有效反馈 wheel=%s motor=%u，该轮保持零输出",
            chassis_wheel_calib[i].name,
            (unsigned)chassis_wheel_calib[i].can_id);
      }

      /* 写入 0 指令保证 CAN1 0x1FF 四槽写齐发送，不阻塞其余在线舵向轮 */
      const err_t zero_err = dj_motor_set_command(&chassis_steer_motors[i], 0);
      if ((zero_err != OK) && (zero_err != BUSY) && (zero_err != FAILED)) {
        chassis_log_motor_failure("CAN1", i, operation, zero_err, "deg", 0.0f,
                                  0.0f);
        VERIFY(zero_err == OK);
      }
      chassis_apply_drive_speed(i, operation);
      continue;
    }

    if ((chassis_steer_fb_missing_mask & (1U << i)) != 0U) {
      chassis_steer_fb_missing_mask &= (uint8_t)~(1U << i);
      LOG_INFO("底盘计算", "CAN1 舵向电机反馈已恢复 wheel=%s motor=%u",
               chassis_wheel_calib[i].name,
               (unsigned)chassis_wheel_calib[i].can_id);
    }

    module->steer_valid = true;
    module->current_angle_deg = chassis_dynamics_wrap_deg_360(
        steer_fb.position_deg - chassis_steer_zero_deg[i]);

    /* 从停机切入使能的首周期锁存当前舵角，避免摇杆回中时舵轮突然回甩 */
    if (!chassis_steer_angle_latched[i]) {
      module->target_angle_deg = module->current_angle_deg;
      chassis_steer_angle_latched[i] = true;
    }

    chassis_dynamics_swerve_optimize_wheel(
        module->current_angle_deg, module->target_angle_deg, kinematic_deg[i],
        kinematic_rpm[i], &module->target_angle_deg, &module->angle_error_deg,
        &module->target_speed_rpm);

    module->motor_target_deg = chassis_dynamics_wrap_deg_360(
        module->target_angle_deg + chassis_steer_zero_deg[i]);
    torque_ff_current[i] =
        chassis_dynamics_swerve_wheel_feedforward(module->current_angle_deg);

    chassis_apply_steer_angle(i, operation);
    chassis_apply_drive_speed(i, operation);
  }

  chassis_update_sim_telemetry((uint8_t)mode, vx, vy, wz, kinematic_deg,
                               kinematic_rpm);
}

static const cmd_rc_t *chassis_get_valid_rc_cmd(const char *mode_name,
                                                bool check_rx) {
  if (dr16 == NULL) {
    LOG_FATAL("底盘计算", "%s遥控器对象为空 err=%d", mode_name, (int)PTR_NULL);
  }
  ASSERT(dr16 != NULL);

  const cmd_rc_t *command = &dr16->dr16_cmd;
  const bool valid = isfinite(command->ch.l.x) && isfinite(command->ch.l.y) &&
                     (!check_rx || isfinite(command->ch.r.x));
  if (!valid) {
    LOG_FATAL("底盘计算",
              "%s遥控输入非法 err=%d lx_finite=%u ly_finite=%u rx_finite=%u",
              mode_name, (int)ARG_ERR, (unsigned)isfinite(command->ch.l.x),
              (unsigned)isfinite(command->ch.l.y),
              (unsigned)isfinite(command->ch.r.x));
  }
  ASSERT(valid);
  return command;
}

static void chassis_control(void) {
  const cmd_rc_t *command = chassis_get_valid_rc_cmd("正常模式", true);

  /*
   * 统一底盘坐标系：+X 前 (0°)、+Y 左 (90°)、+Z 上、+wz 顺时针
   *   [0] 1号 FL (左前)    [1] 2号 FR (右前)
   *   [3] 4号 RL (左后)    [2] 3号 RR (右后)
   */
  chassis_control_state_.command.vx =
      -command->ch.l.y * CHASSIS_NORMAL_LINEAR_SPEED; // +X：前
  chassis_control_state_.command.vy =
      command->ch.l.x * CHASSIS_NORMAL_LINEAR_SPEED;  // +Y：左
  /* 左拨杆 MID + 右拨杆 MID 时右摇杆 X 交由云台 YAW 自由转动，取消底盘转向 */
  chassis_control_state_.command.wz =
      (command->sw_r == CMD_SW_MID)
          ? 0.0f
          : (-command->ch.r.x * CHASSIS_NORMAL_WZ_SPEED); // +wz：顺时针

  chassis_execute_swerve("正常模式舵轮控制", CHASSIS_MODE_NORMAL);
}

/**
 * @brief 小陀螺模式（左拨杆 DOWN：左摇杆平移 + 固定 wz 原地旋转，右摇杆不参与）
 */
static void chassis_small_gyro_control(void) {
  const cmd_rc_t *command = chassis_get_valid_rc_cmd("小陀螺模式", false);

  chassis_control_state_.command.vx =
      -command->ch.l.y * CHASSIS_SMALL_GYRO_LINEAR_SPEED;
  chassis_control_state_.command.vy =
      command->ch.l.x * CHASSIS_SMALL_GYRO_LINEAR_SPEED;
  chassis_control_state_.command.wz = CHASSIS_SMALL_GYRO_WZ_SPEED;

  chassis_execute_swerve("小陀螺模式舵轮控制", CHASSIS_MODE_SMALL_GYRO);
}

void Chassis_Mode(void) {
  static uint8_t last_mode = 0xFFU;

  /* 接收机掉线：底盘必须停止 */
  if ((dr16 == NULL) || !dr16->online_) {
    if (last_mode != (uint8_t)CHASSIS_MODE_OFFLINE) {
      LOG_WARN("底盘计算", "遥控器%s，底盘进入停止模式",
               dr16 == NULL ? "对象为空" : "离线");
      last_mode = (uint8_t)CHASSIS_MODE_OFFLINE;
    }
    chassis_stop(CHASSIS_MODE_OFFLINE);
    return;
  }

  switch (dr16->dr16_cmd.sw_l) {
    case CMD_SW_MID:
      if (last_mode != (uint8_t)CHASSIS_MODE_NORMAL) {
        LOG_INFO("底盘计算", "进入正常底盘控制模式");
        last_mode = (uint8_t)CHASSIS_MODE_NORMAL;
      }
      chassis_control();
      break;

    case CMD_SW_DOWN:
      if (last_mode != (uint8_t)CHASSIS_MODE_SMALL_GYRO) {
        LOG_INFO("底盘计算", "进入小陀螺模式");
        last_mode = (uint8_t)CHASSIS_MODE_SMALL_GYRO;
      }
      chassis_small_gyro_control();
      break;

    case CMD_SW_UP:
      if (last_mode != (uint8_t)CHASSIS_MODE_SW_UP_STOP) {
        LOG_INFO("底盘计算", "左拨杆处于 UP，底盘进入停止模式");
        last_mode = (uint8_t)CHASSIS_MODE_SW_UP_STOP;
      }
      chassis_stop(CHASSIS_MODE_SW_UP_STOP);
      break;

    default:
      if (last_mode != (uint8_t)CHASSIS_MODE_INVALID_STOP) {
        LOG_WARN("底盘计算", "左拨杆档位非法 sw_l=%u，底盘停止",
                 (unsigned)dr16->dr16_cmd.sw_l);
        last_mode = (uint8_t)CHASSIS_MODE_INVALID_STOP;
      }
      chassis_stop(CHASSIS_MODE_INVALID_STOP);
      break;
  }
}
