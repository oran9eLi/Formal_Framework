/**
 * @file px4lite_imu_lab.c
 * @brief Framework 层 IMU 测量、RAM 记录、独立积分和互补滤波。
 * @details 仅估计器所有者推进状态。复用已通过准入的同帧 IMU 与姿态中间量，
 * 不抢读 FIFO，不修改系统姿态、校准及显示基准，不分配堆内存或缓存整段波形。
 */
#include "px4lite_imu_lab.h"
#include "px4lite_config.h"
#include <math.h>
#include <string.h>

#define LAB_MAX_STEP_MS  (3U * PX4LITE_IMU_WORK_PERIOD_MS) /**< 超过三个采样周期不推算缺口运动。 */
#define LAB_DEFAULT_TAU  490U /**< 教学互补滤波的初始时间常数，单位 ms。 */

/** @brief 已发布视图中各组首通道偏移，保持 18 路连续布局。 */
static const uint8_t s_first[IMULAB_GROUPS + 1] = {0U, 3U, 6U, 9U, 12U, 14U, 16U, 18U};

/** @brief 将角度差换算为最短弧，单位 °。 */
static float Lab_Wrap(float angle)
{
  if (angle >= 540.0f || angle < -540.0f) {
    angle -= (float)((int32_t)(angle / 360.0f)) * 360.0f;
  }
  if (angle >= 180.0f) { angle -= 360.0f; }
  if (angle < -180.0f) { angle += 360.0f; }
  return angle;
}

/** @brief 教学互补滤波的陀螺权重，输入为实际采样间隔和时间常数（ms）以及重力可信度。 */
static float Lab_Alpha(uint32_t dt_ms, uint32_t tau_ms, float trust)
{
  float alpha = (float)tau_ms / (float)(tau_ms + dt_ms);
  if (alpha < 0.90f) { alpha = 0.90f; }
  if (alpha > 0.999f) { alpha = 0.999f; }
  return 1.0f - (1.0f - alpha) * trust;
}

/** @brief 比较短期限和真实毫秒时刻，允许 uint32_t 时钟回绕。 */
static uint8_t Lab_Due(uint32_t now, uint32_t due)
{
  return (uint8_t)((int32_t)(now - due) >= 0);
}

/** @brief 断流或超时后不复用旧帧，不冲掉锁存和已有统计。 */
static void Lab_Abort(Px4Lite_ImuLabState_t *s, Px4Lite_ImuLabEndReason_t reason)
{
  s->phase = IMULAB_PARTIAL;
  s->partial = 1U;
  s->end_reason = (uint8_t)reason;
  s->result = (uint8_t)(s->count ? PX4LITE_STALE : PX4LITE_NOT_READY);
}

/** @brief 采集和统计共用实时帧，但各有独立的状态、计时和错误反馈。 */
static uint8_t Record_Active(const Px4Lite_ImuLabState_t *s)
{
  return (uint8_t)(s->record_phase == IMULAB_WAIT || s->record_phase == IMULAB_RUNNING);
}

/** @brief 同一张表逐次追加，先检查全部剩余容量。清除只撤销记录有效范围。 */
static Px4Lite_Result_t Record_Command(Px4Lite_ImuLabState_t *s, const Px4Lite_ImuLabRequest_t *r, uint32_t now)
{
  if (r->action == IMULAB_RECORD_STOP) {
    if (Record_Active(s)) {
      s->record_phase = s->record_count ? IMULAB_DONE : IMULAB_IDLE;
      s->record_target = s->record_count;
    }
    return PX4LITE_OK;
  }
  if (Record_Active(s)) { return PX4LITE_BUSY; }
  if (r->action == IMULAB_RECORD_CLEAR) {
    s->record_count = s->record_target = s->record_interval_s = 0U;
    s->record_phase = IMULAB_IDLE;
    s->record_due_ms = 0U;
    return PX4LITE_OK;
  }
  if (!r->samples || r->samples > IMULAB_RECORD_CAPACITY ||
      !(r->delay_s == 0U || r->delay_s == 3U || r->delay_s == 5U || r->delay_s == 10U)) {
    return PX4LITE_INVALID_PARAM;
  }
  switch (r->interval_s) {
    case 0U: if (r->samples != 1U) { return PX4LITE_INVALID_PARAM; } break;
    case 1U: case 2U: case 5U: case 10U: case 15U: case 30U: case 60U: break;
    default: return PX4LITE_INVALID_PARAM;
  }
  if (s->record_count + r->samples > IMULAB_RECORD_CAPACITY) { return PX4LITE_OVERFLOW; }
  s->record_target = (uint8_t)(s->record_count + r->samples);
  s->record_interval_s = r->interval_s;
  s->record_due_ms = now + (uint32_t)r->delay_s * 1000U;
  s->record_phase = IMULAB_WAIT;
  return PX4LITE_OK;
}

/** @brief 首次到期按实际首帧对齐，后续按计划时刻递进，防止刷新延迟累积或补写旧值。 */
static void Record_Push(Px4Lite_ImuLabState_t *s)
{
  if (!Record_Active(s) || !Lab_Due(s->live.sample_ms, s->record_due_ms)) { return; }
  if (s->record_phase == IMULAB_WAIT) { s->record_due_ms = s->live.sample_ms; }
  s->records[s->record_count++] = s->live;
  s->record_result = PX4LITE_OK;
  if (s->record_count == s->record_target) {
    s->record_phase = IMULAB_DONE;
  } else {
    s->record_phase = IMULAB_RUNNING;
    s->record_due_ms += (uint32_t)s->record_interval_s * 1000U;
  }
}

/** @brief 记录、锁存和统计独立超时。周期采集遇到断流即停，保留已取得的各帧。 */
static void Lab_Expire(Px4Lite_ImuLabState_t *s, uint32_t now, uint8_t reset)
{
  if (Record_Active(s) && (reset || Lab_Due(now, s->record_due_ms + PX4LITE_IMU_MAX_AGE_MS + 1U) ||
      (s->record_phase == IMULAB_RUNNING && Lab_Due(now, s->live.sample_ms + PX4LITE_IMU_MAX_AGE_MS + 1U)))) {
    s->record_result = s->record_phase == IMULAB_RUNNING ? PX4LITE_STALE : PX4LITE_NOT_READY;
    s->record_phase = IMULAB_PARTIAL;
  }
  if (s->latch_pending && (reset || Lab_Due(now, s->latch_ms + PX4LITE_IMU_MAX_AGE_MS + 1U))) {
    s->latch_pending = 0U;
    s->result = PX4LITE_NOT_READY;
  }
  if (s->phase == IMULAB_WAIT && (reset || Lab_Due(now, s->due_ms + PX4LITE_IMU_MAX_AGE_MS + 1U))) {
    Lab_Abort(s, reset ? IMULAB_END_SOURCE_RESET : IMULAB_END_NO_START_SAMPLE);
  }
}

/** @brief 仅清测量区；保留正在运行的独立姿态和已锁存帧。 */
static void Lab_Clear(Px4Lite_ImuLabState_t *s)
{
  s->phase = IMULAB_IDLE;
  s->start_ms = s->end_ms = s->count = 0U;
  s->duration_s = 0U;
  s->measured_tau_ms = 0U;
  s->partial = 0U;
  s->gap_count = 0U;
  s->max_interval_ms = 0U;
  s->end_reason = IMULAB_END_NONE;
  memset(s->net, 0, sizeof(s->net));
  memset(s->travel, 0, sizeof(s->travel));
  memset(s->net_residual, 0, sizeof(s->net_residual));
  memset(s->travel_residual, 0, sizeof(s->travel_residual));
  /* 统计量在首个有效样本覆盖，count=0 时读取接口不导出残存数据。 */
}

/** @brief 用同一重力姿态建立独立积分角和教学融合角的公共起点。 */
static void Lab_Seed(Px4Lite_ImuLabFrame_t *f)
{
  uint8_t i;
  for (i = 0U; i < 2U; ++i) {
    f->integral[i] = f->tilt[i];
    f->fusion[i] = f->tilt[i];
  }
  f->alpha = 0.0f;
}

/** @brief 初始化工作区，单例内存由估计任务静态持有。 */
void Px4Lite_ImuLabInit(Px4Lite_ImuLabState_t *s)
{
  if (!s) { return; }
  memset(s, 0, sizeof(*s));
  s->tau_ms = LAB_DEFAULT_TAU;
}

/** @brief 按命令类型只检查实际生效的参数。开始和锁存的起点必须来自新采样。 */
static Px4Lite_Result_t Lab_Apply(Px4Lite_ImuLabState_t *s, const Px4Lite_ImuLabRequest_t *r, uint32_t now)
{
  uint8_t active = (uint8_t)(s->phase == IMULAB_WAIT || s->phase == IMULAB_RUNNING);
  uint32_t due = now + (uint32_t)r->delay_s * 1000U;
  if ((r->action == IMULAB_LATCH || r->action == IMULAB_START) &&
      !(r->delay_s == 0U || r->delay_s == 3U || r->delay_s == 5U || r->delay_s == 10U)) {
    return PX4LITE_INVALID_PARAM;
  }

  switch (r->action) {
    case IMULAB_LATCH:
      if (s->latch_pending) { return PX4LITE_BUSY; }
      s->latch_ms = due;
      s->latch_pending = 1U;
      break;
    case IMULAB_LIVE:
      s->held = 0U;
      s->latch_pending = 0U;
      break;
    case IMULAB_START:
      if (active) { return PX4LITE_BUSY; }
      if (!(r->duration_s == 0U || r->duration_s == 5U || r->duration_s == 10U ||
            r->duration_s == 30U || r->duration_s == 60U || r->duration_s == 180U)) {
        return PX4LITE_INVALID_PARAM;
      }
      Lab_Clear(s);
      s->due_ms = due;
      s->duration_s = r->duration_s;
      s->phase = IMULAB_WAIT;
      break;
    case IMULAB_STOP:
      if (s->phase == IMULAB_WAIT) { Lab_Clear(s); }
      else if (s->phase == IMULAB_RUNNING) {
        if (Lab_Due(now, s->end_ms + PX4LITE_IMU_MAX_AGE_MS + 1U)) {
          Lab_Abort(s, IMULAB_END_TIMEOUT);
          return PX4LITE_STALE;
        }
        s->phase = IMULAB_DONE;
      }
      break;
    case IMULAB_CLEAR:
      if (active) { return PX4LITE_BUSY; }
      Lab_Clear(s);
      break;
    case IMULAB_TAU:
    case IMULAB_INIT:
      if (active || s->held || s->latch_pending) { return PX4LITE_BUSY; }
      if (r->action == IMULAB_TAU) {
        if (r->tau_ms < 100U || r->tau_ms > 2000U) { return PX4LITE_INVALID_PARAM; }
        s->tau_ms = r->tau_ms;
      } else if (!s->live.valid || Lab_Due(now, s->live.sample_ms + PX4LITE_IMU_MAX_AGE_MS + 1U)) {
        return PX4LITE_NOT_READY;
      }
      s->live.tau_ms = s->tau_ms;
      Lab_Seed(&s->live);
      break;
    default:
      return PX4LITE_INVALID_PARAM;
  }
  return PX4LITE_OK;
}

/** @brief 记录实际执行结果，非法操作不改变既有测量和参数。 */
Px4Lite_Result_t Px4Lite_ImuLabCommand(Px4Lite_ImuLabState_t *s, const Px4Lite_ImuLabRequest_t *r, uint32_t now)
{
  if (!s) { return PX4LITE_INVALID_PARAM; }
  if (r && r->action >= IMULAB_RECORD && r->action <= IMULAB_RECORD_CLEAR) {
    s->record_result = (uint8_t)Record_Command(s, r, now);
    return (Px4Lite_Result_t)s->record_result;
  }
  s->result = (uint8_t)(r ? Lab_Apply(s, r, now) : PX4LITE_INVALID_PARAM);
  return (Px4Lite_Result_t)s->result;
}

/** @brief 同步保存工程量、零偏和系统姿态，不叠加显示端 ZERO 的相对偏移。 */
static void Lab_Load(Px4Lite_ImuLabFrame_t *f, const Px4Lite_SensorImu_t *imu, const Px4Lite_AttitudeState_t *a)
{
  uint8_t i;
  f->sequence = imu->header.sequence;
  f->sample_ms = imu->header.sample_time_ms;
  f->temp_cdeg = imu->temperature_cdeg;
  f->period_us = imu->sample_period_us;
  f->norm_g = a->lab_norm_g;
  f->trust = a->lab_trust;
  f->still = a->lab_still;
  f->bias_valid = a->gyro_bias_valid;
  f->bias_mode = a->operation.bias_mode;
  f->system[0] = a->roll_deg;
  f->system[1] = a->pitch_deg;
  f->system[2] = a->yaw_deg;
  f->tilt[0] = a->lab_acc_deg[0];
  f->tilt[1] = a->lab_acc_deg[1];
  for (i = 0U; i < 3U; ++i) {
    f->accel[i] = (float)imu->accel_mg[i];
    f->gyro[i] = (float)imu->gyro_mdps[i] / 1000.0f;
    f->bias[i] = a->gyro_bias_valid ? a->gyro_bias_dps[i] : 0.0f;
    f->corr[i] = f->gyro[i] - f->bias[i];
  }
  f->valid = 1U;
}

/** @brief 逐样本 Welford 二阶中心矩；角度按相邻最短差展开，跨 ±180° 不产生虚假峰值。 */
static void Lab_Stats(Px4Lite_ImuLabState_t *s, uint8_t group, const float *values, float weight)
{
  uint8_t i;
  for (i = s_first[group]; i < s_first[group + 1U]; ++i) {
    Px4Lite_ImuLabStat_t *st = &s->stat[i];
    float value = *values++;
    float delta;
    if (s->count == 1U) {
      st->first = st->last = st->min = st->max = st->mean = value;
      st->sd = st->max_dev = 0.0f;
      continue;
    }
    if (group >= IMULAB_SYSTEM) { value = st->last + Lab_Wrap(value - st->last); }
    st->last = value;
    if (value < st->min) { st->min = value; }
    if (value > st->max) { st->max = value; }
    delta = value - st->mean;
    st->mean += delta * weight;
    st->sd += delta * (value - st->mean);
    delta = fabsf(value - st->first);
    if (delta > st->max_dev) { st->max_dev = delta; }
  }
}

/** @brief Kahan 补偿累加。显式保留单精度舍入，避免长时手动测量丢失小增量。 */
static void Lab_AddTurn(float *total, float *residual, float increment)
{
  float corrected = increment - *residual;
  volatile float next = *total + corrected;
  *residual = (next - *total) - corrected;
  *total = next;
}

/** @brief 每帧同步更新全部 18 个统计通道及三轴积分，首次测量样本只建立基准。 */
static void Lab_Accumulate(Px4Lite_ImuLabState_t *s, float dt_s)
{
  const Px4Lite_ImuLabFrame_t *f = &s->live;
  uint8_t i;
  float weight;
  if (s->count >= 0x01000000UL) {
    Lab_Abort(s, IMULAB_END_SAMPLE_LIMIT);
    s->result = PX4LITE_OVERFLOW;
    return;
  }
  s->count++;
  s->end_ms = f->sample_ms;
  weight = 1.0f / (float)s->count;
  Lab_Stats(s, IMULAB_ACCEL, f->accel, weight);
  Lab_Stats(s, IMULAB_GYRO, f->gyro, weight);
  Lab_Stats(s, IMULAB_CORR, f->corr, weight);
  Lab_Stats(s, IMULAB_SYSTEM, f->system, weight);
  Lab_Stats(s, IMULAB_TILT, f->tilt, weight);
  Lab_Stats(s, IMULAB_INTEGRAL, f->integral, weight);
  Lab_Stats(s, IMULAB_FUSION, f->fusion, weight);
  if (s->count > 1U) {
    for (i = 0U; i < 3U; ++i) {
      float step = f->corr[i] * dt_s;
      Lab_AddTurn(&s->net[i], &s->net_residual[i], step);
      Lab_AddTurn(&s->travel[i], &s->travel_residual[i], fabsf(step));
    }
  }
  if (s->duration_s && s->end_ms - s->start_ms >= (uint32_t)s->duration_s * 1000U) {
    s->phase = IMULAB_DONE;
    s->result = PX4LITE_OK;
  }
}

/** @brief 校准前后不混算；同一会话中的偏置必须完全相同，比较的是保存值而非噪声样本。 */
static uint8_t Lab_BiasChanged(const Px4Lite_ImuLabFrame_t *f, const Px4Lite_AttitudeState_t *a)
{
  return (uint8_t)(f->bias_mode != a->operation.bias_mode || f->bias_valid != a->gyro_bias_valid ||
                   (f->bias_valid && memcmp(f->bias, a->gyro_bias_dps, sizeof(f->bias)) != 0));
}

/** @brief 只读系统姿态，直接消费估计器已处理的当前样本，不重复计算三角函数。 */
void Px4Lite_ImuLabPush(Px4Lite_ImuLabState_t *s, const Px4Lite_SensorImu_t *imu, const Px4Lite_AttitudeState_t *att)
{
  Px4Lite_ImuLabFrame_t *f;
  uint32_t now, dt;
  uint8_t i, seed, gap, bias_changed;
  float seconds;
  if (!s || !imu || !att || !imu->header.valid || !att->valid) { return; }
  now = imu->header.sample_time_ms;
  if (now != att->last_sample_time_ms) { return; }
  f = &s->live;
  dt = now - f->sample_ms;
  if (f->valid && (int32_t)dt <= 0) { return; }
  Lab_Expire(s, now, 0U);
  bias_changed = (uint8_t)(f->valid && Lab_BiasChanged(f, att));
  gap = (uint8_t)(f->valid &&
                  (dt > LAB_MAX_STEP_MS || imu->header.sequence != f->sequence + 1U));
  seed = (uint8_t)(!f->valid || bias_changed || (gap && s->phase != IMULAB_RUNNING));
  if (s->phase == IMULAB_RUNNING) {
    if (!f->valid || dt > PX4LITE_IMU_MAX_AGE_MS) {
      Lab_Abort(s, IMULAB_END_TIMEOUT);
      seed = 1U;
    } else if (bias_changed) {
      Lab_Abort(s, IMULAB_END_BIAS_CHANGED);
    } else {
      if (dt > s->max_interval_ms) { s->max_interval_ms = (uint16_t)dt; }
      if (gap) {
        s->gap_count++;
        s->partial = 1U;
      }
    }
  }
  Lab_Load(f, imu, att);
  f->tau_ms = s->tau_ms;
  if (s->phase == IMULAB_WAIT && Lab_Due(now, s->due_ms)) {
    s->start_ms = now;
    s->measured_tau_ms = s->tau_ms;
    s->phase = IMULAB_RUNNING;
    s->result = PX4LITE_OK;
    seed = 1U;
  }
  seconds = (!seed && !gap) ? (float)dt / 1000.0f : 0.0f;
  if (seed) { Lab_Seed(f); }
  else if (gap) {
    /* 保留两种教学角的连续起点。缺失区间无积分量，也不应用重力修正。 */
    f->alpha = 1.0f;
  }
  else {
    f->alpha = Lab_Alpha(dt, s->tau_ms, f->trust);
    for (i = 0U; i < 2U; ++i) {
      float step = f->corr[i] * seconds;
      float pred = f->fusion[i] + step;
      f->integral[i] = Lab_Wrap(f->integral[i] + step);
      f->fusion[i] = Lab_Wrap(pred + (1.0f - f->alpha) * Lab_Wrap(f->tilt[i] - pred));
    }
  }
  if (s->phase == IMULAB_RUNNING) { Lab_Accumulate(s, seconds); }
  Record_Push(s);
  if (s->latch_pending && Lab_Due(now, s->latch_ms)) {
    s->hold = *f;
    s->held = 1U;
    s->latch_pending = 0U;
    s->result = PX4LITE_OK;
  }
}

/** @brief 即使 FIFO 没有样本到达也推进超时。锁存帧作为有明确时刻的历史记录留存。 */
void Px4Lite_ImuLabService(Px4Lite_ImuLabState_t *s, uint32_t now, uint8_t reset)
{
  if (!s) { return; }
  Lab_Expire(s, now, reset);
  if (reset || (s->live.valid && Lab_Due(now, s->live.sample_ms + PX4LITE_IMU_MAX_AGE_MS + 1U))) {
    s->live.valid = 0U;
    if (s->phase == IMULAB_RUNNING) {
      Lab_Abort(s, reset ? IMULAB_END_SOURCE_RESET : IMULAB_END_TIMEOUT);
    }
  }
}

/** @brief 按需输出一组 2～3 路统计；只读时开方，避免每个 IMU 样本执行 18 次开方。 */
Px4Lite_Result_t Px4Lite_ImuLabRead(const Px4Lite_ImuLabState_t *s, uint8_t group, Px4Lite_ImuLabView_t *out, uint32_t now)
{
  uint32_t due;
  uint8_t i, base;
  if (!s || !out || group >= IMULAB_GROUPS) { return PX4LITE_INVALID_PARAM; }
  memset(out, 0, sizeof(*out));
  out->frame = s->held ? s->hold : s->live;
  if (!s->held && Lab_Due(now, out->frame.sample_ms + PX4LITE_IMU_MAX_AGE_MS + 1U)) {
    out->frame.valid = 0U;
  }
  out->count = s->count;
  out->gap_count = s->gap_count;
  out->max_interval_ms = s->max_interval_ms;
  out->end_reason = s->end_reason;
  out->elapsed_ms = s->end_ms - s->start_ms;
  out->phase = s->phase;
  out->held = s->held;
  out->latch_pending = s->latch_pending;
  out->partial = s->partial;
  out->result = s->result;
  out->tau_ms = s->tau_ms;
  out->measured_tau_ms = s->measured_tau_ms;
  out->duration_s = s->duration_s;
  out->record_phase = s->record_phase;
  out->record_count = s->record_count;
  out->record_target = s->record_target;
  out->record_interval_s = s->record_interval_s;
  out->record_result = s->record_result;
  if (Record_Active(s) && !Lab_Due(now, s->record_due_ms)) {
    out->record_remaining_ms = s->record_due_ms - now;
  }
  if (s->latch_pending || s->phase == IMULAB_WAIT) {
    due = s->latch_pending ? s->latch_ms : s->due_ms;
    if (!Lab_Due(now, due)) { out->remaining_ms = due - now; }
  }
  memcpy(out->net, s->net, sizeof(out->net));
  memcpy(out->travel, s->travel, sizeof(out->travel));
  if (s->count) {
    base = s_first[group];
    for (i = base; i < s_first[group + 1U]; ++i) {
      Px4Lite_ImuLabStat_t *st = &out->stat[i - base];
      *st = s->stat[i];
      st->sd = st->sd > 0.0f ? sqrtf(st->sd / (float)s->count) : 0.0f;
    }
  }
  return PX4LITE_OK;
}

/** @brief 历史记录按采集顺序读取。过期判定只用于实时源，已保存的快照仍可查看。 */
Px4Lite_Result_t Px4Lite_ImuLabRecord(const Px4Lite_ImuLabState_t *s, uint8_t index, Px4Lite_ImuLabFrame_t *out)
{
  if (!s || !out || index >= IMULAB_RECORD_CAPACITY) { return PX4LITE_INVALID_PARAM; }
  if (index >= s->record_count) { return PX4LITE_NOT_READY; }
  *out = s->records[index];
  return PX4LITE_OK;
}
