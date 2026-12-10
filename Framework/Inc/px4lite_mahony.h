/**
 * @file px4lite_mahony.h
 * @brief Framework 姿态估计器私用的六轴 Mahony 数值步骤，四元数按 w、x、y、z 排列。
 * @details q 将机体系转到参考系。正向静止测量为 +Z，角度采用 ZYX 欧拉角。
 * 仅由 px4lite_attitude.c 引入，依赖 C99 单精度数学库。不访问设备、RTOS 或全局状态。
 * 重力只约束倾斜，航向始终相对。使用上游 BIAS 补偿，不再积分重力误差估计偏置。
 */
#ifndef PX4LITE_MAHONY_H
#define PX4LITE_MAHONY_H

#include <math.h>
#include <stdint.h>
#include <string.h>

#define MAHONY_RAD_TO_DEG   57.295779513f
#define MAHONY_HALF_RAD     0.00872664626f   /**< 度乘此数得到半角弧度。 */
#define MAHONY_KP           2.0f             /**< 重力误差比例增益，单位 1/s。 */

/** @brief 检查 IEEE-754 单精度指数，兼容 ARMCC 快速浮点配置。 */
static uint8_t Mahony_Finite(float value)
{
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  return (uint8_t)((bits & 0x7F800000UL) != 0x7F800000UL);
}

/** @brief 将有限的 atan2 组合结果（至多 ±540°）换到 [-180°,180°)。 */
static float Mahony_Wrap(float value)
{
  if (value >= 180.0f) { value -= 360.0f; }
  if (value < -180.0f) { value += 360.0f; }
  return value >= 180.0f ? value - 360.0f : value;
}

/** @brief 从已知初始姿态（度）建立 ZYX 四元数，仅冷启动或状态损坏时计算。 */
static void Mahony_Seed(float q[4], float roll, float pitch, float yaw)
{
  float cr, sr, cp, sp, cy, sy;
  if (!Mahony_Finite(roll) || fabsf(roll) > 360.0f) { roll = 0.0f; }
  if (!Mahony_Finite(pitch) || fabsf(pitch) > 360.0f) { pitch = 0.0f; }
  if (!Mahony_Finite(yaw) || fabsf(yaw) > 360.0f) { yaw = 0.0f; }
  cr = cosf(roll * MAHONY_HALF_RAD);
  sr = sinf(roll * MAHONY_HALF_RAD);
  cp = cosf(pitch * MAHONY_HALF_RAD);
  sp = sinf(pitch * MAHONY_HALF_RAD);
  cy = cosf(yaw * MAHONY_HALF_RAD);
  sy = sinf(yaw * MAHONY_HALF_RAD);
  q[0] = cr * cp * cy + sr * sp * sy;
  q[1] = sr * cp * cy - cr * sp * sy;
  q[2] = cr * sp * cy + sr * cp * sy;
  q[3] = cr * cp * sy - sr * sp * cy;
}

/** @brief 机体系增量右乘；输入为半角旋转向量（rad），由调用者约束总转角不超过 90°。 */
static void Mahony_Rotate(float q[4], float x, float y, float z)
{
  float w = q[0], i = q[1], j = q[2], k = q[3];
  float u = x*x + y*y + z*z;
  /* 在半角 0～π/4 上展开 cos 和 sinc，避免每帧重复调用三角函数和零角除法。 */
  float c = 1.0f + u * (-0.5f + u * (1.0f/24.0f + u * (-1.0f/720.0f + u/40320.0f)));
  float s = 1.0f + u * (-1.0f/6.0f + u * (1.0f/120.0f + u * (-1.0f/5040.0f + u/362880.0f)));
  x *= s;
  y *= s;
  z *= s;
  q[0] = w*c - i*x - j*y - k*z;
  q[1] = i*c + w*x + j*z - k*y;
  q[2] = j*c + w*y + k*x - i*z;
  q[3] = k*c + w*z + i*y - j*x;
}

/** @brief 从机体到参考系的方向余弦矩阵提取角度，垂直俯仰处维持上次相对航向。 */
static void Mahony_Angles(const float q[4], float *roll, float *pitch, float *yaw)
{
  float w = q[0], x = q[1], y = q[2], z = q[3];
  float gx = 2.0f * (x*z - w*y);
  float gy = 2.0f * (y*z + w*x);
  float gz = 1.0f - 2.0f * (x*x + y*y);
  float horizontal = sqrtf(gy*gy + gz*gz);
  *pitch = atan2f(-gx, horizontal) * MAHONY_RAD_TO_DEG;
  if (horizontal < 0.0001f) {
    /* pitch = ±90° 时只能观测 roll ∓ yaw，直接用两个接近零的矩阵元素会放大噪声。 */
    if (!Mahony_Finite(*yaw) || fabsf(*yaw) > 180.0f) { *yaw = 0.0f; }
    *roll = Mahony_Wrap(2.0f * atan2f(x, w) * MAHONY_RAD_TO_DEG + (gx < 0.0f ? *yaw : -*yaw));
  } else {
    *roll = Mahony_Wrap(atan2f(gy, gz) * MAHONY_RAD_TO_DEG);
    *yaw = Mahony_Wrap(atan2f(2.0f * (x*y + w*z), 1.0f - 2.0f * (y*y + z*z)) * MAHONY_RAD_TO_DEG);
  }
}

/**
 * @brief 按实测周期预测当前姿态，再按同一时刻的重力方向误差作比例校正。
 * @param[in,out] q 机体到参考系四元数，零值按传入的初始欧拉角构造。
 * @param[in] gyro_x_dps 已扣零偏的机体 X 轴角速度，度/秒。
 * @param[in] gyro_y_dps 已扣零偏的机体 Y 轴角速度，度/秒。
 * @param[in] gyro_z_dps 已扣零偏的机体 Z 轴角速度，度/秒。
 * @param[in] ax_g,ay_g,az_g 当前时刻机体三轴比力，单位 g。
 * @param[in] trust 加速度可信度 0～1，零向量或异常值不参与校正。
 * @param[in] dt_s 相邻有效样本间隔，秒。零、过长或异常时保持已有姿态。
 * @param[in,out] roll_deg,pitch_deg,yaw_deg 横滚、俯仰、相对偏航，单位度。
 */
static void Px4Lite_MahonyStep(float q[4], float gyro_x_dps, float gyro_y_dps, float gyro_z_dps,
                               float ax_g, float ay_g, float az_g, float trust, float dt_s,
                               float *roll_deg, float *pitch_deg, float *yaw_deg)
{
  float n, x, y, z, gain;
  if (!q || !roll_deg || !pitch_deg || !yaw_deg) { return; }
  n = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
  if (!Mahony_Finite(n) || n < 0.99f || n > 1.01f) {
    Mahony_Seed(q, *roll_deg, *pitch_deg, *yaw_deg);
  }
  if (Mahony_Finite(dt_s) && dt_s > 0.0f && dt_s <= 0.2f &&
      Mahony_Finite(gyro_x_dps) && Mahony_Finite(gyro_y_dps) && Mahony_Finite(gyro_z_dps)) {
    gain = MAHONY_HALF_RAD * dt_s;
    x = gain * gyro_x_dps;
    y = gain * gyro_y_dps;
    z = gain * gyro_z_dps;
    n = x*x + y*y + z*z;
    if (Mahony_Finite(n) && n <= 0.616851f) {
      /* 超过 π/4 的半角视为不可靠间隔，不截断后继续积分。 */
      Mahony_Rotate(q, x, y, z);
      n = ax_g*ax_g + ay_g*ay_g + az_g*az_g;
      if (Mahony_Finite(trust) && trust > 0.0f && trust <= 1.0f && Mahony_Finite(n) && n > 1.0e-10f) {
        x = 2.0f * (q[1]*q[3] - q[0]*q[2]);
        y = 2.0f * (q[2]*q[3] + q[0]*q[1]);
        z = 1.0f - 2.0f * (q[1]*q[1] + q[2]*q[2]);
        gain = 0.5f * MAHONY_KP * trust * dt_s / sqrtf(n);
        Mahony_Rotate(q, gain * (ay_g*z - az_g*y), gain * (az_g*x - ax_g*z), gain * (ax_g*y - ay_g*x));
      }
      n = 1.0f / sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
      q[0] *= n;
      q[1] *= n;
      q[2] *= n;
      q[3] *= n;
    }
  }
  Mahony_Angles(q, roll_deg, pitch_deg, yaw_deg);
}

#endif
