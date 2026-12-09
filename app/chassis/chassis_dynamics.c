/**
 * @file chassis_dynamics.c
 * @brief 底盘运动学与动力学模块 - 实现四轮组舵轮运动学逆解、劣弧优化、三次余弦降速与姿态前馈
 */

#include "chassis_dynamics.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>

#include "comp_utils.h"

/* ==================== 物理与数学常量 ==================== */
#define CHASSIS_DYN_RAD_PER_DEG (0.017453292519943295f)
#define CHASSIS_DYN_DEG_PER_RAD (57.29577951308232f)

#define G (20.0f)                           // 车重等效系数，用于坡面重力前馈
#define R (CHASSIS_DYNAMICS_WHEEL_RADIUS_M) // 舵轮半径 0.0525 m (52.5 mm)
#define K (1000.0f)                         // 力矩到电调指令转换系数

/* 四轮位置方向符号表：顺时针 [0=FL, 1=FR, 2=RR, 3=RL] -> ID [1, 2, 3, 4]
 *   +X 前轴为 +1，后轴为 -1；+Y 左轮为 +1，右轮为 -1 */
static const float kWheelRxSign[CHASSIS_DYNAMICS_WHEEL_COUNT] = {1.0f, 1.0f,
                                                                 -1.0f, -1.0f};
static const float kWheelRySign[CHASSIS_DYNAMICS_WHEEL_COUNT] = {1.0f, -1.0f,
                                                                 -1.0f, 1.0f};

/* ==================== 静态变量 - 姿态信息 ==================== */
static float pitch_; // 当前俯仰角 (rad)
static float roll_;  // 当前横滚角 (rad)
static float mp_;    // 机械俯仰角偏移 (rad)

float chassis_dynamics_wrap_deg_360(float deg) {
  float wrapped = fmodf(deg, 360.0f);
  if (wrapped < 0.0f) {
    wrapped += 360.0f;
  }
  if (wrapped >= 360.0f) {
    wrapped = 0.0f;
  }
  return wrapped;
}

/**
 * @brief 四轮组舵轮刚体运动学逆解与等比例限幅
 *
 * 统一底盘坐标系：
 *   +X：正前方（对应舵角 0°）
 *   +Y：正左方（对应舵角 90°）
 *   +Z：正上方
 *   +wz：从车顶俯视顺时针旋转（绕 +Z 负方向，omega = (0, 0, -wz)）
 *
 * 轮位布局（俯视图）：
 *             前 (+X, 0°)
 *                 ↑
 *      [0] 1号 FL     [1] 2号 FR
 *         左前           右前
 *
 *      [3] 4号 RL     [2] 3号 RR
 *         左后           右后
 *
 * 刚体速度合成（v_i = v + omega × r_i）：
 *   v_ix = vx + wz * r_iy
 *   v_iy = vy - wz * r_ix
 *   v_i  = hypot(v_ix, v_iy)
 *   alpha_i = atan2(v_iy, v_ix)
 */
void chassis_dynamics_swerve_inverse(
    float vx, float vy, float wz, float max_wheel_rpm,
    const float hold_angle_deg[CHASSIS_DYNAMICS_WHEEL_COUNT],
    float out_angle_deg[CHASSIS_DYNAMICS_WHEEL_COUNT],
    float out_speed_rpm[CHASSIS_DYNAMICS_WHEEL_COUNT]) {
  if ((out_angle_deg == NULL) || (out_speed_rpm == NULL)) {
    return;
  }

  /* 车体几何归一化系数只需初始化计算一次，避免每 2ms 重复调用 hypotf */
  static bool geom_ready = false;
  static float rx_norm = 0.70710678f;
  static float ry_norm = 0.70710678f;
  if (!geom_ready) {
    const float half_l = CHASSIS_DYNAMICS_WHEELBASE_M * 0.5f;
    const float half_w = CHASSIS_DYNAMICS_TRACK_WIDTH_M * 0.5f;
    const float radius = hypotf(half_l, half_w);
    if (radius > 0.0f) {
      rx_norm = half_l / radius;
      ry_norm = half_w / radius;
    }
    geom_ready = true;
  }

  float wheel_vx[CHASSIS_DYNAMICS_WHEEL_COUNT];
  float wheel_vy[CHASSIS_DYNAMICS_WHEEL_COUNT];
  float raw_speed[CHASSIS_DYNAMICS_WHEEL_COUNT];
  float max_speed = 0.0f;

  for (uint8_t i = 0U; i < CHASSIS_DYNAMICS_WHEEL_COUNT; ++i) {
    const float rx = kWheelRxSign[i] * rx_norm;
    const float ry = kWheelRySign[i] * ry_norm;
    wheel_vx[i] = vx + wz * ry;
    wheel_vy[i] = vy - wz * rx;
    raw_speed[i] = hypotf(wheel_vx[i], wheel_vy[i]);
    if (raw_speed[i] > max_speed) {
      max_speed = raw_speed[i];
    }
  }

  /* 等比例缩放限幅：保持车体瞬心与合成运动方向不变 */
  if ((max_wheel_rpm > 0.0f) && (max_speed > max_wheel_rpm)) {
    const float scale = max_wheel_rpm / max_speed;
    for (uint8_t i = 0U; i < CHASSIS_DYNAMICS_WHEEL_COUNT; ++i) {
      raw_speed[i] *= scale;
    }
  }

  for (uint8_t i = 0U; i < CHASSIS_DYNAMICS_WHEEL_COUNT; ++i) {
    if (raw_speed[i] < CHASSIS_DYNAMICS_WHEEL_DEADZONE_RPM) {
      out_angle_deg[i] = (hold_angle_deg != NULL)
                             ? chassis_dynamics_wrap_deg_360(hold_angle_deg[i])
                             : 0.0f;
      out_speed_rpm[i] = 0.0f;
    } else {
      out_angle_deg[i] = chassis_dynamics_wrap_deg_360(
          atan2f(wheel_vy[i], wheel_vx[i]) * CHASSIS_DYN_DEG_PER_RAD);
      out_speed_rpm[i] = raw_speed[i];
    }
  }
}

void chassis_dynamics_swerve_optimize_wheel(float current_deg, float hold_deg,
                                            float desired_deg,
                                            float desired_rpm,
                                            float *out_target_deg,
                                            float *out_error_deg,
                                            float *out_drive_rpm) {
  if ((out_target_deg == NULL) || (out_error_deg == NULL) ||
      (out_drive_rpm == NULL)) {
    return;
  }

  const float cur_wrapped = chassis_dynamics_wrap_deg_360(current_deg);

  /* 1. 速度死区内锁角停转：保持上一周期目标朝向，避免零向量引起舵轮乱转 */
  if (desired_rpm < CHASSIS_DYNAMICS_WHEEL_DEADZONE_RPM) {
    const float target_hold = chassis_dynamics_wrap_deg_360(hold_deg);
    *out_target_deg = target_hold;
    *out_error_deg = circle_error(target_hold, cur_wrapped, 360.0f);
    *out_drive_rpm = 0.0f;
    return;
  }

  /* 2. ±92° 劣弧优化（含 2° 滞回）：偏差超过 92° 时舵向少转 180° 并翻转驱动轮方向 */
  float opt_deg = chassis_dynamics_wrap_deg_360(desired_deg);
  float err_deg = circle_error(opt_deg, cur_wrapped, 360.0f);
  float opt_rpm = desired_rpm;

  if (err_deg > CHASSIS_DYNAMICS_OPTIMIZE_FLIP_DEG) {
    opt_deg = chassis_dynamics_wrap_deg_360(opt_deg - 180.0f);
    err_deg -= 180.0f;
    opt_rpm = -opt_rpm;
  } else if (err_deg < -CHASSIS_DYNAMICS_OPTIMIZE_FLIP_DEG) {
    opt_deg = chassis_dynamics_wrap_deg_360(opt_deg + 180.0f);
    err_deg += 180.0f;
    opt_rpm = -opt_rpm;
  }

  /* 3. 三次余弦降速 cos^3(e)：大角度偏差时强力压低驱动轮速，减小转向侧滑拖拽 */
  float cos_e = cosf(err_deg * CHASSIS_DYN_RAD_PER_DEG);
  if (cos_e < 0.0f) {
    cos_e = 0.0f;
  }
  const float cos_e3 = cos_e * cos_e * cos_e;

  *out_target_deg = opt_deg;
  *out_error_deg = err_deg;
  *out_drive_rpm = opt_rpm * cos_e3;
}

void chassis_dynamics_set_attitude(float y, float p, float r, float my,
                                   float mp) {
  (void)y;
  (void)my;
  pitch_ = p;
  roll_ = r;
  mp_ = mp;
}

float chassis_dynamics_swerve_wheel_feedforward(float wheel_angle_deg) {
  /* 将底盘坐标系下的坡面重力补偿分量 (fx, fy) 投影到轮面当前滚动方向 (cos α, sin α)：
   *   p = pitch_ - mp_（抬头爬坡为正，需要沿 +X 施加正向前馈推力）
   *   r = roll_       （向右倾斜时需沿 +Y 施加正向侧向补偿，符号可按实车 IMU 安装方向调整）
   * 未调用 chassis_dynamics_set_attitude() 时 pitch_/roll_/mp_ 均为 0，输出严格为 0。 */
  const float p = pitch_ - mp_;
  const float r = roll_;
  const float gain = G * R * K;
  const float rad = wheel_angle_deg * CHASSIS_DYN_RAD_PER_DEG;
  return (sinf(p) * cosf(rad) + sinf(r) * sinf(rad)) * gain;
}

void chassis_dynamics_swerve_feedforward(
    const float wheel_angle_deg[CHASSIS_DYNAMICS_WHEEL_COUNT],
    float out_current[CHASSIS_DYNAMICS_WHEEL_COUNT]) {
  if ((wheel_angle_deg == NULL) || (out_current == NULL)) {
    return;
  }

  for (uint8_t i = 0U; i < CHASSIS_DYNAMICS_WHEEL_COUNT; ++i) {
    out_current[i] =
        chassis_dynamics_swerve_wheel_feedforward(wheel_angle_deg[i]);
  }
}

/* ==================== 以下为麦轮旧兼容接口（舵轮勿调用） ==================== */

void chassis_dynamics_feedforward(float o[CHASSIS_DYNAMICS_WHEEL_COUNT]) {
  if (o == NULL) {
    return;
  }
  const float p = pitch_ - mp_;
  const float r = roll_;
  const float q = 1.41421356237f * R * K;

  /* 顺序 [0=FL, 1=FR, 2=RR, 3=RL] */
  o[0] = (-G * sinf(r) - G * sinf(p)) * q; // FL
  o[1] = (G * sinf(r) - G * sinf(p)) * q;  // FR
  o[2] = (G * sinf(r) + G * sinf(p)) * q;  // RR
  o[3] = (-G * sinf(r) + G * sinf(p)) * q; // RL
}

void chassis_dynamics_inverse(float vx, float vy, float wz,
                              float o[CHASSIS_DYNAMICS_WHEEL_COUNT]) {
  if (o == NULL) {
    return;
  }
  const float s = 0.70710678118f;
  o[0] = -s * vx - s * vy + wz;
  o[1] = s * vx - s * vy + wz;
  o[2] = s * vx + s * vy + wz;
  o[3] = -s * vx + s * vy + wz;
}
