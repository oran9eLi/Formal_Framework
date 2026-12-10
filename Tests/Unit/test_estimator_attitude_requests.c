/** @file test_estimator_attitude_requests.c
 * @brief 真实估计任务请求/快照/发布联动；IMU FIFO 用受控输入替代硬件采样。
 */
#include <assert.h>
#include <stdio.h>
/** @brief 单线程主机夹具所需FreeRTOS公开类型，不创建调度器任务。 */
typedef int BaseType_t;
typedef void *TaskHandle_t;

#include "px4lite_log_message_ids.h"
#include "px4lite_local_msglog.h"
/** @brief 日志边界替身；本用例仅验证姿态数学与状态，不启动日志服务。 */
uint8_t Px4Lite_LogMessageSeverity(uint16_t message_id)
{ (void)message_id; return 0U; }
/** @brief 接收姿态事件，保持生产接口完整，不修改待测姿态状态。 */
void Px4Lite_LocalMsgLogEvent(uint16_t message_id, uint32_t now_ms, uint16_t fault_code,
                            uint8_t source_id, uint8_t active)
{ (void)message_id; (void)now_ms; (void)fault_code; (void)source_id; (void)active; }

#include "../../Framework/Src/px4lite_modules.c"
#include "../../Framework/Src/px4lite_attitude.c"
#include "../../Framework/Src/px4lite_imu_lab.c"
static uint32_t now;
static uint8_t available;
static Px4Lite_SensorImu_t input;
static Px4Lite_VehicleNavigation_t published;
uint32_t Px4Lite_PlatformGetMs(void) { return now; }
Px4Lite_Result_t Px4Lite_CopyGnss(Px4Lite_SensorGnss_t *out) { (void)out; return PX4LITE_NOT_READY; }
Px4Lite_Result_t Px4Lite_PopImu(Px4Lite_SensorImu_t *out)
{
  if (available == 0U) { return PX4LITE_NOT_READY; }
  *out = input;
  --available;
  out->header.sequence -= available;
  out->header.sample_time_ms -= (uint32_t)available * 10U;
  return PX4LITE_OK;
}
void Px4Lite_PublishNavigation(const Px4Lite_VehicleNavigation_t *out) { published = *out; }
/** @brief 单样本估计周期。 */
static void Step(void)
{
  now += 20U; input.header.sample_time_ms = now; input.header.sequence++; available = 1U;
  Px4Lite_EstimatorRun(now);
}
/** @brief 两个 10 ms 样本共用一轮 20 ms 调度。 */
static void StepPair(void)
{
  input.header.sequence += 2U;
  input.header.sample_time_ms += 20U;
  now = input.header.sample_time_ms;
  available = 2U;
  Px4Lite_EstimatorRun(now);
}

/** @brief 手动停止落在批内两帧之间，保留截止前积分且实时教学角不因漏喂一帧被重置。 */
static void CheckBatchedStop(void)
{
  Px4Lite_ImuLabRequest_t cmd = {IMULAB_START, 0U, 0U, 0U, 0U, 0U};
  Px4Lite_ImuLabView_t view;
  input.gyro_mdps[0] = 100000;
  input.sample_period_us = 10000U;
  assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_OK);
  StepPair();
  now += 15U;
  cmd.action = IMULAB_STOP;
  assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_OK);
  StepPair();
  assert(Px4Lite_CopyImuLab(IMULAB_INTEGRAL, &view, now) == PX4LITE_OK);
  assert(view.count == 3U && view.phase == IMULAB_DONE && view.elapsed_ms == 20U);
  assert(fabsf(view.net[0] - 2.0f) < 0.001f);
  assert(view.frame.sample_ms == now && view.frame.sequence == input.header.sequence);
  assert(fabsf(view.frame.integral[0] - view.stat[0].first - 3.0f) < 0.001f);
  StepPair();
  assert(Px4Lite_CopyImuLab(IMULAB_INTEGRAL, &view, now) == PX4LITE_OK);
  assert(view.count == 3U && fabsf(view.frame.integral[0] - view.stat[0].first - 5.0f) < 0.001f);
  input.gyro_mdps[0] = 0;
  input.sample_period_us = 20000U;
}
/** @brief 验证命令单槽、跨页锁存、独立解算、后台统计和生产姿态共存。 */
static void CheckLab(void)
{
  Px4Lite_ImuLabRequest_t cmd = {IMULAB_LATCH, 0U, 0U, 0U, 0U, 0U};
  Px4Lite_ImuLabView_t view;
  uint32_t held;
  unsigned i;
  assert(Px4Lite_CopyImuLab(IMULAB_GROUPS, &view, now) == PX4LITE_INVALID_PARAM);
  assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_OK);
  assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_BUSY);
  assert(Px4Lite_CopyImuLab(IMULAB_SYSTEM, &view, now) == PX4LITE_OK && view.pending);
  Step();
  assert(Px4Lite_CopyImuLab(IMULAB_ACCEL, &view, now) == PX4LITE_OK && view.held && view.frame.valid);
  held = view.frame.sequence;
  assert(view.frame.sample_ms == now && view.frame.system[0] > 29.9f);
  cmd.action = IMULAB_START;
  assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_OK);
  for (i = 0; i < 101U; ++i) { Step(); }
  assert(Px4Lite_CopyImuLab(IMULAB_TILT, &view, now) == PX4LITE_OK && view.held);
  assert(view.frame.sequence == held && view.count == 101U && view.elapsed_ms == 2000U);
  assert(view.phase == IMULAB_RUNNING && view.stat[0].mean > 29.9f && !view.partial);
  cmd.action = IMULAB_STOP;
  assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_OK);
  Step();
  assert(Px4Lite_CopyImuLab(IMULAB_ACCEL, &view, now) == PX4LITE_OK);
  assert(view.phase == IMULAB_DONE && view.count == 101U && view.stat[1].mean == 500.0f);
  cmd.action = IMULAB_LIVE;
  assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_OK);
  Step();
  assert(Px4Lite_CopyImuLab(IMULAB_TILT, &view, now) == PX4LITE_OK && !view.held);
  assert(view.frame.sequence == input.header.sequence && view.count == 101U);
  cmd.action = IMULAB_TAU;
  cmd.tau_ms = 1000U;
  assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_OK);
  Step();
  assert(Px4Lite_CopyImuLab(IMULAB_FUSION, &view, now) == PX4LITE_OK && view.tau_ms == 1000U);
  assert(view.measured_tau_ms == 490U && published.roll_deg100 >= 2990);
}

/** @brief 请求和记录都在估计任务内推进。七秒不刷新详情页，统计停止后仍应后台取满三帧。 */
static void CheckBackgroundRecords(void)
{
  Px4Lite_ImuLabRequest_t cmd = {IMULAB_RECORD, 3U, 0U, 0U, 2U, 3U};
  Px4Lite_ImuLabView_t view;
  Px4Lite_ImuLabFrame_t frame;
  uint32_t base_ms = now, base_seq = input.header.sequence;
  unsigned i;
  input.sample_period_us = 10000U;
  assert(Px4Lite_CopyImuRecord(0U, NULL) == PX4LITE_INVALID_PARAM);
  assert(Px4Lite_CopyImuRecord(IMULAB_RECORD_CAPACITY, &frame) == PX4LITE_INVALID_PARAM);
  assert(Px4Lite_CopyImuRecord(0U, &frame) == PX4LITE_NOT_READY);
  now += 15U; /* 下一轮 FIFO 中首帧比点击时刻早 5 ms。 */
  assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_OK);
  assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_BUSY);
  for (i = 0; i < 351U; ++i) { StepPair(); }
  assert(Px4Lite_CopyImuLab(IMULAB_SYSTEM, &view, now) == PX4LITE_OK);
  assert(view.record_phase == IMULAB_DONE && view.record_count == 3U && view.record_result == PX4LITE_OK);
  assert(view.phase == IMULAB_DONE && view.count == 3U); /* 之前的手动统计不受记录请求影响。 */
  for (i = 0; i < 3U; ++i) {
    assert(Px4Lite_CopyImuRecord((uint8_t)i, &frame) == PX4LITE_OK);
    assert(frame.valid && frame.sample_ms == base_ms + 3020U + i * 2000U);
    assert(frame.sequence == base_seq + 302U + i * 200U && frame.period_us == 10000U);
    assert(frame.system[0] > 29.9f && frame.accel[1] == 500.0f);
  }
  assert(Px4Lite_CopyImuRecord(3U, &frame) == PX4LITE_NOT_READY);
  cmd.action = IMULAB_RECORD_CLEAR;
  assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_OK);
  StepPair();
  assert(Px4Lite_CopyImuRecord(0U, &frame) == PX4LITE_NOT_READY);
  cmd.action = 255U;
  assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_INVALID_PARAM);
  input.sample_period_us = 20000U;
}

/** @brief 停采发生在目标前后各 5 ms 时，按采样时钟区分同一批 FIFO，避免漏记或多记。 */
static void CheckRecordStopBoundary(void)
{
  Px4Lite_ImuLabView_t view;
  Px4Lite_ImuLabFrame_t frame;
  unsigned side, i;
  input.sample_period_us = 10000U;
  for (side = 0; side < 2U; ++side) {
    Px4Lite_ImuLabRequest_t cmd = {IMULAB_RECORD, 0U, 0U, 0U, 1U, 3U};
    uint32_t start = now;
    assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_OK);
    for (i = 0; i < 50U; ++i) { StepPair(); }
    cmd.action = IMULAB_RECORD_STOP;
    now += side ? 15U : 5U;
    assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_OK);
    StepPair();
    assert(Px4Lite_CopyImuLab(IMULAB_SYSTEM, &view, now) == PX4LITE_OK);
    assert(view.record_phase == IMULAB_DONE && view.record_count == 1U + side);
    assert(Px4Lite_CopyImuRecord((uint8_t)side, &frame) == PX4LITE_OK);
    assert(frame.sample_ms == start + 10U + side * 1000U);
    assert(view.frame.sample_ms == now && published.attitude_update_ms == now);
    cmd.action = IMULAB_RECORD_CLEAR;
    assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_OK);
    StepPair();
  }
  input.sample_period_us = 20000U;
}

/** @brief 超过单轮八帧预算时保留记录停止时刻；处理已到期样本后再判断超时。 */
static void CheckRecordBacklog(void)
{
  Px4Lite_ImuLabRequest_t cmd = {IMULAB_RECORD, 0U, 0U, 0U, 1U, 3U};
  Px4Lite_ImuLabFrame_t frame;
  Px4Lite_ImuLabView_t view;
  unsigned i;
  uint32_t start = now;
  assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_OK);
  for (i = 0U; i < 45U; ++i) { StepPair(); }
  now = start + 1015U;
  cmd.action = IMULAB_RECORD_STOP;
  assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_OK);
  available = 12U;
  input.header.sequence += available;
  input.header.sample_time_ms = now = start + 1020U;
  Px4Lite_EstimatorRun(now);
  assert(available == 4U && Px4Lite_RequestImuLab(&cmd) == PX4LITE_BUSY);
  Px4Lite_EstimatorRun(now);
  assert(Px4Lite_CopyImuLab(IMULAB_ACCEL, &view, now) == PX4LITE_OK && !view.pending);
  assert(view.record_count == 2U && view.record_phase == IMULAB_DONE);
  assert(Px4Lite_CopyImuRecord(1U, &frame) == PX4LITE_OK && frame.sample_ms == start + 1010U);
  /* 上轮进行过采集，新命令生效后无新帧。调度推迟 201 ms 时，FIFO 仍有一帧年龄 191 ms。 */
  cmd.action = IMULAB_RECORD;
  cmd.interval_s = 0U;
  cmd.samples = 1U;
  assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_OK);
  Px4Lite_EstimatorRun(now);
  input.header.sequence++;
  input.header.sample_time_ms = now + 10U;
  available = 1U;
  now += 201U;
  Px4Lite_EstimatorRun(now);
  assert(Px4Lite_CopyImuRecord(2U, &frame) == PX4LITE_OK && frame.sample_ms == now - 191U);
  /* 结束积压场景，恢复正常采样后再测试既有 BIAS，避免校准首拍触发 200 ms 超时。 */
  Step();
}

/** @brief 校准进入队列及采集新偏置期间均不允许启动测量、记录或锁存。 */
static void CheckCollectionBlocked(void)
{
  Px4Lite_ImuLabRequest_t cmd = {IMULAB_START, 0U, 0U, 0U, 0U, 0U};
  assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_BUSY);
  cmd.action = IMULAB_LATCH;
  assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_BUSY);
  cmd.action = IMULAB_RECORD;
  cmd.samples = 1U;
  assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_BUSY);
}

/** @brief 仪器命令一经排队，模式和零偏切换不能穿过未消费的命令槽。 */
static void CheckBiasBlocked(void)
{
  assert(Px4Lite_RequestAttitudeAction(PX4LITE_ATTITUDE_ACTION_MODE) == PX4LITE_BUSY);
  assert(Px4Lite_RequestAttitudeAction(PX4LITE_ATTITUDE_ACTION_BIAS) == PX4LITE_BUSY);
}

/** @brief 验证单次启动校准使用样本时间而非把 20 ms 调度周期当作 10 ms 样本数。 */
static void CheckBootBias(void)
{
  Px4Lite_AttitudeStatus_t status;
  unsigned i;
  assert(Px4Lite_CopyAttitudeStatus(&status) == PX4LITE_OK);
  assert(status.bias_mode == PX4LITE_BIAS_AUTO && status.auto_calibrating && !status.bias_valid);
  CheckCollectionBlocked();
  for (i = 0U; i < 145U; ++i) { Step(); }
  assert(Px4Lite_CopyAttitudeStatus(&status) == PX4LITE_OK && status.auto_calibrating && !status.bias_valid);
  for (i = 0U; i < 9U; ++i) { Step(); }
  assert(Px4Lite_CopyAttitudeStatus(&status) == PX4LITE_OK && !status.auto_calibrating && status.bias_valid);
  assert(status.phase == PX4LITE_ATTITUDE_SUCCEEDED && status.progress == 100U);
}

/** @brief 统计、记录和锁存分别验证排队、倒计时、执行及结束后的互锁释放。 */
static void CheckBiasInterlocks(void)
{
  Px4Lite_AttitudeStatus_t status;
  Px4Lite_ImuLabRequest_t cmd = {IMULAB_START, 3U, 0U, 0U, 0U, 0U};
  unsigned n, i;
  const uint8_t action[] = {IMULAB_START, IMULAB_RECORD, IMULAB_LATCH};
  const uint8_t finish[] = {IMULAB_STOP, IMULAB_RECORD_STOP, IMULAB_LIVE};
  for (n = 0U; n < 3U; ++n) {
    cmd.action = action[n];
    cmd.interval_s = n == 1U ? 1U : 0U;
    cmd.samples = n == 1U ? 2U : 0U;
    assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_OK);
    CheckBiasBlocked();
    Step();
    assert(Px4Lite_CopyAttitudeStatus(&status) == PX4LITE_OK && status.bias_locked);
    CheckBiasBlocked();
    for (i = 0U; i < 150U; ++i) { Step(); }
    assert(Px4Lite_CopyAttitudeStatus(&status) == PX4LITE_OK);
    if (n < 2U) {
      assert(status.bias_locked);
      CheckBiasBlocked();
    } else {
      /* 保留在屏幕上的锁存历史不消耗新样本，不阻拦后续操作。 */
      assert(!status.bias_locked);
    }
    cmd.action = finish[n];
    assert(Px4Lite_RequestImuLab(&cmd) == PX4LITE_OK);
    Step();
    assert(Px4Lite_CopyAttitudeStatus(&status) == PX4LITE_OK && !status.bias_locked);
  }
  assert(Px4Lite_RequestAttitudeAction(PX4LITE_ATTITUDE_ACTION_MODE) == PX4LITE_OK);
  Step();
  assert(Px4Lite_CopyAttitudeStatus(&status) == PX4LITE_OK);
  assert(status.bias_mode == PX4LITE_BIAS_OFF && !status.bias_valid);
  assert(Px4Lite_RequestAttitudeAction(PX4LITE_ATTITUDE_ACTION_BIAS) == PX4LITE_NOT_READY);
  assert(Px4Lite_RequestAttitudeAction(PX4LITE_ATTITUDE_ACTION_MODE) == PX4LITE_OK);
  Step();
  assert(Px4Lite_CopyAttitudeStatus(&status) == PX4LITE_OK);
  assert(status.bias_mode == PX4LITE_BIAS_MANUAL && !status.bias_valid && status.reference_active);
}

int main(void)
{
  Px4Lite_AttitudeStatus_t status;
  unsigned i;
  assert(Px4Lite_EstimatorInit() == PX4LITE_OK);
  assert(Px4Lite_RequestAttitudeAction(PX4LITE_ATTITUDE_ACTION_BIAS) == PX4LITE_NOT_READY);
  memset(&input, 0, sizeof(input)); input.header.valid = 1U; input.sample_period_us = 20000U;
  input.accel_mg[1] = 500; input.accel_mg[2] = 866;
  Step();
  CheckBootBias();
  assert(Px4Lite_RequestAttitudeLevelCalibration() == PX4LITE_OK);
  assert(Px4Lite_CopyAttitudeStatus(&status) == PX4LITE_OK && status.phase == PX4LITE_ATTITUDE_REQUESTED);
  assert(Px4Lite_RequestAttitudeLevelCalibration() == PX4LITE_BUSY);
  Step();
  assert(Px4Lite_CopyAttitudeStatus(&status) == PX4LITE_OK && status.phase == PX4LITE_ATTITUDE_SUCCEEDED);
  assert(status.reference_active == 1U && status.offset_deg100[0] >= 2990);
  assert(published.roll_deg100 >= 2990); /* 控制/日志真值未被屏幕归零污染。 */
  CheckLab();
  CheckBatchedStop();
  CheckBackgroundRecords();
  CheckRecordStopBoundary();
  CheckRecordBacklog();
  CheckBiasInterlocks();
  assert(Px4Lite_RequestAttitudeAction(PX4LITE_ATTITUDE_ACTION_BIAS) == PX4LITE_OK);
  CheckCollectionBlocked();
  Step();
  CheckCollectionBlocked();
  for (i = 0; i < 140U; i++) { Step(); }
  assert(Px4Lite_CopyAttitudeStatus(&status) == PX4LITE_OK && status.bias_valid == 1U);
  assert(status.phase == PX4LITE_ATTITUDE_SUCCEEDED && status.reference_active == 1U);
  assert(Px4Lite_RequestAttitudeAction(PX4LITE_ATTITUDE_ACTION_BIAS) == PX4LITE_OK);
  Step(); now += 2000U; Px4Lite_EstimatorRun(now);
  assert(Px4Lite_CopyAttitudeStatus(&status) == PX4LITE_OK);
  assert(status.phase == PX4LITE_ATTITUDE_FAILED && status.reason == PX4LITE_ATTITUDE_REASON_NO_DATA);
  assert(Px4Lite_RequestAttitudeLevelCalibration() == PX4LITE_NOT_READY);
  puts("estimator attitude request tests passed"); return 0;
}
