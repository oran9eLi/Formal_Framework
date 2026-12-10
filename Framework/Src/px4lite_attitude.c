/**
 * @file px4lite_attitude.c
 * @brief 六轴 Mahony 姿态解算与一次性陀螺仪静止校准。
 *
 * @details
 * 重力修正倾斜，三轴角速度共同推进四元数。教学互补滤波在测量模块中独立运行。
 * yaw 尚未引入磁力计或双天线 GNSS 绝对航向约束。
 */

#include "px4lite_attitude.h"
#include "px4lite_mahony.h"

#include <math.h>
#include <string.h>
#include "px4lite_config.h"
#include "px4lite_log_message_ids.h"
#include "px4lite_local_msglog.h"

#define PX4LITE_ATTITUDE_RAD_TO_DEG              57.2957795f
#define PX4LITE_ATTITUDE_DEFAULT_DT_S            0.02f
#define PX4LITE_ATTITUDE_MAX_DT_S                0.2f
#define PX4LITE_ATTITUDE_ACCEL_FULL_MIN_G        0.95f
#define PX4LITE_ATTITUDE_ACCEL_FULL_MAX_G        1.05f
#define PX4LITE_ATTITUDE_ACCEL_TRUST_MIN_G       0.85f
#define PX4LITE_ATTITUDE_ACCEL_TRUST_MAX_G       1.15f
#define PX4LITE_ATTITUDE_GYRO_STATIC_LIMIT_DPS   0.5f
#define PX4LITE_CAL_PEAK_DPS                     1.0f  /**< 单帧强运动门限，仅校准窗口使用。 */
#define PX4LITE_CAL_BLOCK_FRAMES                 32U   /**< 每段独立检查三轴平均角速度。 */
#define PX4LITE_CAL_SD_DPS                       0.22f /**< 校准窗口内各轴的波动上限。 */
#define PX4LITE_ATTITUDE_GYRO_BIAS_SAMPLE_COUNT  128U
#define PX4LITE_ATTITUDE_CAL_TIMEOUT_MS         10000U
#define PX4LITE_AUTO_STABLE_MS                 3000U
#define PX4LITE_CAL_MAX_GAP_MS                 50U
/* 校准窗口内判稳只用于采样准入，正常姿态积分不设死区。 */
#define PX4LITE_ATTITUDE_STATIC_ACCEL_NORM_TOL_G 0.05f
#define PX4LITE_ATTITUDE_STATIC_ACCEL_DELTA_G    0.03f
#define PX4LITE_ATTITUDE_STATIC_GYRO_DELTA_DPS   2.0f

/** @brief 姿态操作所有者直接产生事件，禁止显示层推断完成。 */
static void Px4Lite_AttitudeLog(uint16_t message, uint32_t now_ms)
{
  Px4Lite_LocalMsgLogEvent(message, now_ms, 0U, PX4LITE_MODULE_IMU,
    (Px4Lite_LogMessageSeverity(message) != 0U) ? 1U : 0U);
}
/** @brief 请求入口与执行入口共用拒绝原因目录；只允许任务上下文、临界区外调用。 */
void Px4Lite_AttitudeLogRejected(Px4Lite_AttitudeAction_t action, Px4Lite_Result_t result, uint32_t now_ms)
{
  uint16_t message;
  if (action == PX4LITE_ATTITUDE_ACTION_BIAS) {
    message = (result == PX4LITE_BUSY) ? PX4LITE_LOGMSG_BIAS_BUSY : PX4LITE_LOGMSG_BIAS_NO_DATA;
  } else if (action == PX4LITE_ATTITUDE_ACTION_ZERO) {
    message = (result == PX4LITE_BUSY) ? PX4LITE_LOGMSG_ZERO_BUSY : PX4LITE_LOGMSG_ZERO_NO_DATA;
  } else if (action == PX4LITE_ATTITUDE_ACTION_RESTORE) {
    message = (result == PX4LITE_BUSY) ? PX4LITE_LOGMSG_RESTORE_BUSY : PX4LITE_LOGMSG_RESTORE_NO_DATA;
  } else { return; }
  Px4Lite_AttitudeLog(message, now_ms);
}

/**
 * @brief 计算浮点绝对值，避免依赖库实现差异。
 *
 * @param[in] value 输入值。
 *
 * @return 输入值的绝对值。
 */
static float Px4Lite_AttitudeAbsFloat(float value)
{
  return (value >= 0.0f) ? value : -value;
}

/**
 * @brief 将 degree 浮点角度转换为 degree*100 定点值。
 *
 * @param[in] value 角度值，单位 degree。
 *
 * @return 四舍五入后的 degree * 100。
 */
static int32_t Px4Lite_AttitudeRoundDeg100(float value)
{
  if (value >= 0.0f) { return (int32_t)((value * 100.0f) + 0.5f); }
  return (int32_t)((value * 100.0f) - 0.5f);
}

/**
 * @brief 将角度归一化到 [-180, 180) 范围。
 *
 * @param[in] value 待归一化角度，单位 degree。
 *
 * @return 归一化后的角度，单位 degree。
 */
static float Px4Lite_AttitudeWrapDeg(float value)
{
  while (value >= 180.0f) { value -= 360.0f; }
  while (value < -180.0f) { value += 360.0f; }
  return value;
}

/**
 * @brief 计算加速度模长。
 *
 * @param[in] accel_x_g X 轴加速度，单位 g。
 * @param[in] accel_y_g Y 轴加速度，单位 g。
 * @param[in] accel_z_g Z 轴加速度，单位 g。
 *
 * @return 加速度模长，单位 g。
 */
static float Px4Lite_AttitudeAccelNorm(float accel_x_g, float accel_y_g, float accel_z_g)
{
  return sqrtf((accel_x_g * accel_x_g) + (accel_y_g * accel_y_g) + (accel_z_g * accel_z_g));
}

/**
 * @brief 按加速度模长估算重力方向可信度。
 *
 * @details 加速度模长接近 1g 时认为主要由重力贡献，可用于修正 roll/pitch；
 * 偏离 1g 过多时通常包含线加速度或冲击，此时降低或关闭加速度修正。
 *
 * @param[in] accel_norm_g 加速度模长，单位 g。
 *
 * @return 0.0 表示不可信，1.0 表示完全可信。
 */
static float Px4Lite_AttitudeAccelTrust(float accel_norm_g)
{
  if ((accel_norm_g <= PX4LITE_ATTITUDE_ACCEL_TRUST_MIN_G) || (accel_norm_g >= PX4LITE_ATTITUDE_ACCEL_TRUST_MAX_G)) { return 0.0f; }
  if ((accel_norm_g >= PX4LITE_ATTITUDE_ACCEL_FULL_MIN_G) && (accel_norm_g <= PX4LITE_ATTITUDE_ACCEL_FULL_MAX_G)) { return 1.0f; }
  if (accel_norm_g < PX4LITE_ATTITUDE_ACCEL_FULL_MIN_G) {
    return (accel_norm_g - PX4LITE_ATTITUDE_ACCEL_TRUST_MIN_G) / (PX4LITE_ATTITUDE_ACCEL_FULL_MIN_G - PX4LITE_ATTITUDE_ACCEL_TRUST_MIN_G);
  }
  return (PX4LITE_ATTITUDE_ACCEL_TRUST_MAX_G - accel_norm_g) / (PX4LITE_ATTITUDE_ACCEL_TRUST_MAX_G - PX4LITE_ATTITUDE_ACCEL_FULL_MAX_G);
}

/**
 * @brief 判断设备当前是否物理静止。
 *
 * @details
 * 常规观测保持原瞬时判据。校准允许短时噪声越过均值门限，另查分段均值和整窗方差。
 * 六轴测量无法区分足够慢的恒定偏航与零偏，校准期间仍需放稳模块。
 *
 * @param[in] state 估计器状态(读取上一帧加速度/陀螺)。
 * @retval 1 静止；0 运动。
 */
static uint8_t Px4Lite_AttitudeIsStatic(const Px4Lite_AttitudeState_t *state, float accel_norm_g, float accel_x_g, float accel_y_g, float accel_z_g, float gyro_x_dps, float gyro_y_dps, float gyro_z_dps)
{
  const float peak = (state->operation.phase == PX4LITE_ATTITUDE_WAIT_STILL ||
                      state->operation.phase == PX4LITE_ATTITUDE_COLLECTING) ?
                     PX4LITE_CAL_PEAK_DPS : PX4LITE_ATTITUDE_GYRO_STATIC_LIMIT_DPS;
  if ((Px4Lite_AttitudeAbsFloat(gyro_x_dps) > peak) ||
      (Px4Lite_AttitudeAbsFloat(gyro_y_dps) > peak) ||
      (Px4Lite_AttitudeAbsFloat(gyro_z_dps) > peak)) { return 0U; }
  if (Px4Lite_AttitudeAbsFloat(accel_norm_g - 1.0f) > PX4LITE_ATTITUDE_STATIC_ACCEL_NORM_TOL_G) { return 0U; }
  if (state->motion_ref_valid == 0U) { return 0U; }
  if (Px4Lite_AttitudeAbsFloat(accel_x_g - state->accel_prev_g[0]) > PX4LITE_ATTITUDE_STATIC_ACCEL_DELTA_G) { return 0U; }
  if (Px4Lite_AttitudeAbsFloat(accel_y_g - state->accel_prev_g[1]) > PX4LITE_ATTITUDE_STATIC_ACCEL_DELTA_G) { return 0U; }
  if (Px4Lite_AttitudeAbsFloat(accel_z_g - state->accel_prev_g[2]) > PX4LITE_ATTITUDE_STATIC_ACCEL_DELTA_G) { return 0U; }
  if (Px4Lite_AttitudeAbsFloat(gyro_x_dps - state->gyro_prev_dps[0]) > PX4LITE_ATTITUDE_STATIC_GYRO_DELTA_DPS) { return 0U; }
  if (Px4Lite_AttitudeAbsFloat(gyro_y_dps - state->gyro_prev_dps[1]) > PX4LITE_ATTITUDE_STATIC_GYRO_DELTA_DPS) { return 0U; }
  if (Px4Lite_AttitudeAbsFloat(gyro_z_dps - state->gyro_prev_dps[2]) > PX4LITE_ATTITUDE_STATIC_GYRO_DELTA_DPS) { return 0U; }
  return 1U;
}

/**
 * @brief 对完整短窗检查持续转动，并对累计采样段检查均值和方差。
 * @details 使用包含峰值在内的全部样本，不按符号裁掉越限点。方差比较采用
 * n·Σx²－(Σx)² ≤ n²·σ²，避免平方根。自动校准末尾不足 32 帧的部分也计入整窗。
 */
static uint8_t Attitude_BiasWindowAccept(Px4Lite_AttitudeState_t *state)
{
  uint8_t i;
  uint16_t count = (uint16_t)(state->gyro_bias_sample_count + 1U);
  uint16_t block = (uint16_t)(state->gyro_bias_sample_count % PX4LITE_CAL_BLOCK_FRAMES);
  float n = (float)count;
  for (i = 0U; i < 3U; ++i) {
    float value = state->gyro_prev_dps[i];
    float sum;
    if (block == 0U) { state->bias_block_sum[i] = 0.0f; }
    if (count == 1U) { state->bias_square_sum[i] = 0.0f; }
    state->bias_block_sum[i] += value;
    state->bias_square_sum[i] += value * value;
    sum = state->gyro_bias_sum_dps[i] + value;
    if (block + 1U == PX4LITE_CAL_BLOCK_FRAMES &&
        fabsf(state->bias_block_sum[i]) > PX4LITE_ATTITUDE_GYRO_STATIC_LIMIT_DPS * PX4LITE_CAL_BLOCK_FRAMES) {
      return 0U;
    }
    if (count >= PX4LITE_CAL_BLOCK_FRAMES &&
        (fabsf(sum) > n * PX4LITE_ATTITUDE_GYRO_STATIC_LIMIT_DPS ||
         n * state->bias_square_sum[i] - sum * sum > n * n * PX4LITE_CAL_SD_DPS * PX4LITE_CAL_SD_DPS)) {
      return 0U;
    }
  }
  return 1U;
}

/**
 * @brief 更新陀螺零偏校准状态。
 *
 * @param[in,out] state 姿态估计器状态。
 * @param[in] is_static 当前样本是否满足静止判据。
 * @param[in] gyro_x_dps X 轴角速度，单位 degree/s。
 * @param[in] gyro_y_dps Y 轴角速度，单位 degree/s。
 * @param[in] gyro_z_dps Z 轴角速度，单位 degree/s。
 * @param[in] sample_ms 当前样本采集 Uptime，单位 ms；请求前缓存样本不参与校准。
 *
 * @note 仅在开机或显式校准期间采样，完成前继续使用旧零偏，测量姿态始终正常积分。
 */
static void Px4Lite_AttitudeUpdateGyroBias(Px4Lite_AttitudeState_t *state, uint8_t is_static, float gyro_x_dps, float gyro_y_dps, float gyro_z_dps, uint32_t sample_ms)
{
  if ((state->operation.phase != PX4LITE_ATTITUDE_WAIT_STILL) &&
      (state->operation.phase != PX4LITE_ATTITUDE_COLLECTING)) { return; }

  /* FIFO 中可能还留有请求前采样；这些帧只推进测量，不参与本次主动校准。 */
  if ((int32_t)(sample_ms - state->operation.started_ms) < 0) { return; }

  /* 拒绝跨断流和缓慢倾斜的样本。首帧用作本次静止窗口的方向参考。 */
  if (sample_ms - state->last_sample_time_ms > PX4LITE_CAL_MAX_GAP_MS) { is_static = 0U; }
  if (state->gyro_bias_sample_count == 0U) {
    state->stable_since_ms = sample_ms;
    memcpy(state->stable_accel_g, state->accel_prev_g, sizeof(state->stable_accel_g));
  } else {
    uint8_t i;
    for (i = 0U; i < 3U; ++i) {
      if (fabsf(state->stable_accel_g[i] - state->accel_prev_g[i]) > 0.015f) { is_static = 0U; }
    }
  }
  if (!is_static || !Attitude_BiasWindowAccept(state)) {
    if (state->operation.phase == PX4LITE_ATTITUDE_COLLECTING) { Px4Lite_AttitudeLog(PX4LITE_LOGMSG_BIAS_RESTARTED, sample_ms); }
    state->gyro_bias_sum_dps[0] = 0.0f;
    state->gyro_bias_sum_dps[1] = 0.0f;
    state->gyro_bias_sum_dps[2] = 0.0f;
    state->gyro_bias_sample_count = 0U;
    state->operation.phase = PX4LITE_ATTITUDE_WAIT_STILL;
    state->operation.progress = 0U;
    return;
  }

  if (state->calibration_started == 0U) { Px4Lite_AttitudeLog(PX4LITE_LOGMSG_BIAS_STARTED, sample_ms); state->calibration_started = 1U; }
  state->gyro_bias_sum_dps[0] += gyro_x_dps;
  state->gyro_bias_sum_dps[1] += gyro_y_dps;
  state->gyro_bias_sum_dps[2] += gyro_z_dps;
  state->gyro_bias_sample_count++;
  state->operation.phase = PX4LITE_ATTITUDE_COLLECTING;
  {
    uint32_t progress = state->gyro_bias_sample_count * 100U / PX4LITE_ATTITUDE_GYRO_BIAS_SAMPLE_COUNT;
    if (state->operation.auto_calibrating) {
      uint32_t elapsed = sample_ms - state->stable_since_ms;
      uint32_t timed = elapsed * 100U / PX4LITE_AUTO_STABLE_MS;
      if (timed < progress) { progress = timed; }
    }
    state->operation.progress = (uint8_t)(progress < 100U ? progress : 100U);
    if (progress < 100U) { return; }
  }
  {
    const float sample_count = (float)state->gyro_bias_sample_count;
    state->gyro_bias_dps[0] = state->gyro_bias_sum_dps[0] / sample_count;
    state->gyro_bias_dps[1] = state->gyro_bias_sum_dps[1] / sample_count;
    state->gyro_bias_dps[2] = state->gyro_bias_sum_dps[2] / sample_count;
    state->bias_saved = 1U;
    state->operation.auto_calibrating = 0U;
    state->gyro_bias_valid = 1U;
    state->operation.bias_valid = 1U;
    state->operation.phase = PX4LITE_ATTITUDE_SUCCEEDED;
    Px4Lite_AttitudeLog(PX4LITE_LOGMSG_BIAS_COMPLETED, sample_ms);
  }
}

/**
 * @brief 计算当前 IMU 样本与上一样本之间的时间间隔。
 *
 * @param[in] state 姿态估计器状态。
 * @param[in] imu 当前 IMU 样本。
 *
 * @return 可用于积分的时间间隔，单位 s。
 */
static float Px4Lite_AttitudeDtSeconds(Px4Lite_AttitudeState_t *state, const Px4Lite_SensorImu_t *imu)
{
  float dt_s = PX4LITE_ATTITUDE_DEFAULT_DT_S;

  if (state->valid != 0U) {
    dt_s = ((float)(uint32_t)(imu->header.sample_time_ms - state->last_sample_time_ms)) / 1000.0f;
  } else if (imu->sample_period_us != 0U) {
    dt_s = ((float)imu->sample_period_us) / 1000000.0f;
  }

  /* 丢样本后的未知运动不能用当前角速度补算。 */
  if ((dt_s <= 0.0f) || (dt_s > PX4LITE_ATTITUDE_MAX_DT_S)) { dt_s = 0.0f; }
  return dt_s;
}

/** @brief 初始化估计器内部状态；只由资源所属估计任务使用。 */
void Px4Lite_AttitudeInit(Px4Lite_AttitudeState_t *state)
{
  if (state != 0) { memset(state, 0, sizeof(*state)); }
}

/** @brief 更新样本新鲜度及校准失联/超时，失败时保留旧零偏和相对基准。 */
void Px4Lite_AttitudeService(Px4Lite_AttitudeState_t *state, uint32_t now_ms)
{
  if (state == 0) { return; }
  state->operation.last_sample_ms = state->last_sample_time_ms;
  state->operation.measurement_valid = (uint8_t)((state->valid != 0U) &&
      (Px4Lite_ElapsedMs(now_ms, state->last_sample_time_ms) <= PX4LITE_IMU_MAX_AGE_MS));
  if ((state->operation.phase != PX4LITE_ATTITUDE_WAIT_STILL) &&
      (state->operation.phase != PX4LITE_ATTITUDE_COLLECTING)) { return; }
  if (state->operation.measurement_valid == 0U) {
    state->operation.phase = PX4LITE_ATTITUDE_FAILED;
    state->operation.reason = PX4LITE_ATTITUDE_REASON_NO_DATA;
    Px4Lite_AttitudeLog(PX4LITE_LOGMSG_BIAS_ABORT_NO_DATA, now_ms);
  } else if ((uint32_t)(now_ms - state->operation.started_ms) >= PX4LITE_ATTITUDE_CAL_TIMEOUT_MS) {
    state->operation.phase = PX4LITE_ATTITUDE_FAILED;
    state->operation.reason = PX4LITE_ATTITUDE_REASON_NOT_STILL;
    Px4Lite_AttitudeLog(PX4LITE_LOGMSG_BIAS_FAILED_STILL, now_ms);
  }
  if (state->operation.phase == PX4LITE_ATTITUDE_FAILED) { state->operation.auto_calibrating = 0U; }
}

/** @brief 校准只改变将来测量使用的角速度，保留既有的姿态及显示参考。 */
static void Attitude_BeginBias(Px4Lite_AttitudeState_t *state, uint32_t now_ms, uint8_t automatic)
{
  state->operation.action = PX4LITE_ATTITUDE_ACTION_BIAS;
  state->operation.started_ms = now_ms;
  state->operation.reason = PX4LITE_ATTITUDE_REASON_NONE;
  state->operation.progress = 0U;
  state->operation.auto_calibrating = automatic;
  state->calibration_started = 0U;
  memset(state->gyro_bias_sum_dps, 0, sizeof(state->gyro_bias_sum_dps));
  state->gyro_bias_sample_count = 0U;
  state->motion_ref_valid = 0U;
  state->operation.phase = PX4LITE_ATTITUDE_WAIT_STILL;
  Px4Lite_AttitudeLog(PX4LITE_LOGMSG_BIAS_ACCEPTED, now_ms);
}

/** @brief 首帧有可信重力参考后启动一次。状态在 IMU 热插拔期间保留。 */
void Px4Lite_AttitudeStartAuto(Px4Lite_AttitudeState_t *state, uint32_t now_ms)
{
  if (!state || !state->valid || state->auto_attempted || state->operation.bias_locked ||
      state->operation.bias_mode != PX4LITE_BIAS_AUTO || state->gyro_bias_valid ||
      Px4Lite_ElapsedMs(now_ms, state->last_sample_time_ms) > PX4LITE_IMU_MAX_AGE_MS) { return; }
  state->auto_attempted = 1U;
  Attitude_BeginBias(state, now_ms, 1U);
}

/** @brief 仅估计任务调用；校准、屏幕相对归零和恢复基准相互独立。 */
Px4Lite_Result_t Px4Lite_AttitudeRequest(Px4Lite_AttitudeState_t *state, Px4Lite_AttitudeAction_t action, uint32_t now_ms)
{
  if ((state == 0) || (action < PX4LITE_ATTITUDE_ACTION_BIAS) || (action > PX4LITE_ATTITUDE_ACTION_MODE)) { return PX4LITE_INVALID_PARAM; }
  Px4Lite_AttitudeService(state, now_ms);
  if ((state->operation.phase == PX4LITE_ATTITUDE_WAIT_STILL) ||
      (state->operation.phase == PX4LITE_ATTITUDE_COLLECTING)) { Px4Lite_AttitudeLogRejected(action, PX4LITE_BUSY, now_ms); return PX4LITE_BUSY; }
  if ((action == PX4LITE_ATTITUDE_ACTION_MODE || action == PX4LITE_ATTITUDE_ACTION_BIAS) &&
      state->operation.bias_locked) { return PX4LITE_BUSY; }
  if (action == PX4LITE_ATTITUDE_ACTION_BIAS && state->operation.bias_mode == PX4LITE_BIAS_OFF) {
    return PX4LITE_NOT_READY;
  }
  state->operation.action = (uint8_t)action;
  state->operation.started_ms = now_ms;
  state->operation.reason = PX4LITE_ATTITUDE_REASON_NONE;
  state->operation.progress = 0U;
  if (state->operation.measurement_valid == 0U) {
    state->operation.phase = PX4LITE_ATTITUDE_FAILED;
    state->operation.reason = PX4LITE_ATTITUDE_REASON_NO_DATA;
    Px4Lite_AttitudeLogRejected(action, PX4LITE_NOT_READY, now_ms);
    return PX4LITE_NOT_READY;
  }
  if (action == PX4LITE_ATTITUDE_ACTION_BIAS) {
    state->auto_attempted = 1U;
    Attitude_BeginBias(state, now_ms, 0U);
  } else if (action == PX4LITE_ATTITUDE_ACTION_MODE) {
    uint8_t mode = (uint8_t)((state->operation.bias_mode + 1U) % 3U);
    state->operation.bias_mode = mode;
    state->gyro_bias_valid = (uint8_t)(mode == PX4LITE_BIAS_AUTO && state->bias_saved);
    state->operation.bias_valid = state->gyro_bias_valid;
    state->operation.phase = PX4LITE_ATTITUDE_SUCCEEDED;
    state->operation.progress = 100U;
    if (mode == PX4LITE_BIAS_AUTO && !state->bias_saved) {
      state->auto_attempted = 1U;
      Attitude_BeginBias(state, now_ms, 1U);
    }
  } else {
    Px4Lite_AttitudeLog((action == PX4LITE_ATTITUDE_ACTION_ZERO) ? PX4LITE_LOGMSG_ZERO_ACCEPTED : PX4LITE_LOGMSG_RESTORE_ACCEPTED, now_ms);
    Px4Lite_AttitudeLog((action == PX4LITE_ATTITUDE_ACTION_ZERO) ? PX4LITE_LOGMSG_ZERO_STARTED : PX4LITE_LOGMSG_RESTORE_STARTED, now_ms);
    state->operation.reference_active = (uint8_t)(action == PX4LITE_ATTITUDE_ACTION_ZERO);
    state->operation.offset_deg100[0] = (action == PX4LITE_ATTITUDE_ACTION_ZERO) ? Px4Lite_AttitudeRoundDeg100(state->roll_deg) : 0;
    state->operation.offset_deg100[1] = (action == PX4LITE_ATTITUDE_ACTION_ZERO) ? Px4Lite_AttitudeRoundDeg100(state->pitch_deg) : 0;
    state->operation.offset_deg100[2] = (action == PX4LITE_ATTITUDE_ACTION_ZERO) ? Px4Lite_AttitudeRoundDeg100(state->yaw_deg) : 0;
    state->operation.phase = PX4LITE_ATTITUDE_SUCCEEDED;
    state->operation.progress = 100U;
    Px4Lite_AttitudeLog((action == PX4LITE_ATTITUDE_ACTION_ZERO) ? PX4LITE_LOGMSG_ZERO_COMPLETED : PX4LITE_LOGMSG_RESTORE_COMPLETED, now_ms);
  }
  return PX4LITE_OK;
}

/** @brief 消费新鲜 IMU 测量，推进校准并输出绝对测量角；相对归零只影响显示基准。 */
Px4Lite_Result_t Px4Lite_AttitudeUpdate(Px4Lite_AttitudeState_t *state, const Px4Lite_SensorImu_t *imu, int32_t *roll_deg100, int32_t *pitch_deg100, int32_t *yaw_deg100)
{
  float accel_x_g;
  float accel_y_g;
  float accel_z_g;
  float gyro_x_dps;
  float gyro_y_dps;
  float gyro_z_dps;
  float roll_acc;
  float pitch_acc;
  float dt_s;
  float accel_norm_g;
  float accel_trust;
  uint8_t is_static;

  if ((state == 0) || (imu == 0) || (roll_deg100 == 0) || (pitch_deg100 == 0) || (yaw_deg100 == 0)) { return PX4LITE_INVALID_PARAM; }
  if (imu->header.valid == 0U) { return PX4LITE_NOT_READY; }
  if ((state->valid != 0U) && ((int32_t)(imu->header.sample_time_ms - state->last_sample_time_ms) <= 0)) { return PX4LITE_IDLE; }

  accel_x_g  = ((float)imu->accel_mg[0]) / 1000.0f;
  accel_y_g  = ((float)imu->accel_mg[1]) / 1000.0f;
  accel_z_g  = ((float)imu->accel_mg[2]) / 1000.0f;
  gyro_x_dps = ((float)imu->gyro_mdps[0]) / 1000.0f;
  gyro_y_dps = ((float)imu->gyro_mdps[1]) / 1000.0f;
  gyro_z_dps = ((float)imu->gyro_mdps[2]) / 1000.0f;

  accel_norm_g = Px4Lite_AttitudeAccelNorm(accel_x_g, accel_y_g, accel_z_g);
  accel_trust  = Px4Lite_AttitudeAccelTrust(accel_norm_g);
  if ((state->valid == 0U) && (accel_trust <= 0.0f)) { return PX4LITE_NOT_READY; }
  if ((state->valid != 0U) && ((uint32_t)(imu->header.sample_time_ms - state->last_sample_time_ms) > 200U)) {
    state->motion_ref_valid = 0U;
  }
  is_static    = Px4Lite_AttitudeIsStatic(state, accel_norm_g, accel_x_g, accel_y_g, accel_z_g, gyro_x_dps, gyro_y_dps, gyro_z_dps);
  /* 记录本帧原始加速度/陀螺，供下一帧静止检测做变化量比较(必须在零偏扣除之前)。 */
  state->accel_prev_g[0]  = accel_x_g;
  state->accel_prev_g[1]  = accel_y_g;
  state->accel_prev_g[2]  = accel_z_g;
  state->gyro_prev_dps[0] = gyro_x_dps;
  state->gyro_prev_dps[1] = gyro_y_dps;
  state->gyro_prev_dps[2] = gyro_z_dps;
  state->motion_ref_valid = 1U;
  Px4Lite_AttitudeUpdateGyroBias(state, is_static, gyro_x_dps, gyro_y_dps, gyro_z_dps, imu->header.sample_time_ms);
  if (state->gyro_bias_valid != 0U) {
    gyro_x_dps -= state->gyro_bias_dps[0];
    gyro_y_dps -= state->gyro_bias_dps[1];
    gyro_z_dps -= state->gyro_bias_dps[2];
  }
  roll_acc  = atan2f(accel_y_g, accel_z_g) * PX4LITE_ATTITUDE_RAD_TO_DEG;
  pitch_acc = atan2f(-accel_x_g, sqrtf((accel_y_g * accel_y_g) + (accel_z_g * accel_z_g))) * PX4LITE_ATTITUDE_RAD_TO_DEG;
  /* 只保留已计算的同帧中间量，教学参数不参与生产滤波。 */
  state->lab_acc_deg[0] = roll_acc;
  state->lab_acc_deg[1] = pitch_acc;
  state->lab_norm_g = accel_norm_g;
  state->lab_trust = accel_trust;
  state->lab_still = is_static;

  dt_s = 0.0f;
  if (!state->valid) {
    state->roll_deg = Px4Lite_AttitudeWrapDeg(roll_acc);
    state->pitch_deg = pitch_acc;
    state->yaw_deg = 0.0f;
    memset(state->q, 0, sizeof(state->q));
    state->valid = 1U;
  } else {
    dt_s = Px4Lite_AttitudeDtSeconds(state, imu);
  }
  Px4Lite_MahonyStep(state->q, gyro_x_dps, gyro_y_dps, gyro_z_dps,
                     accel_x_g, accel_y_g, accel_z_g, accel_trust, dt_s,
                     &state->roll_deg, &state->pitch_deg, &state->yaw_deg);

  state->last_sample_time_ms = imu->header.sample_time_ms;

  *roll_deg100               = Px4Lite_AttitudeRoundDeg100(state->roll_deg);
  *pitch_deg100              = Px4Lite_AttitudeRoundDeg100(state->pitch_deg);
  *yaw_deg100                = Px4Lite_AttitudeRoundDeg100(state->yaw_deg);
  return PX4LITE_OK;
}
