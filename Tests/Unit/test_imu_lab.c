/**
 * @file test_imu_lab.c
 * @brief 主机回归测试，使用真实姿态估计器和 IMU 教学测量模块验证同源测量。
 * @details 仅替身日志出口。测试使用模拟毫秒时钟，不依赖 RTOS、显示、SD 或通信设备。
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "px4lite_imu_lab.h"
#include "px4lite_log_message_ids.h"
#include "px4lite_local_msglog.h"

/** @brief 姿态操作产生日志时，测试不依赖消息的显示等级。 */
uint8_t Px4Lite_LogMessageSeverity(uint16_t message_id)
{
  (void)message_id;
  return 0U;
}

/** @brief 隔离日志服务，保留实际姿态操作的全部状态转移。 */
void Px4Lite_LocalMsgLogEvent(uint16_t message_id, uint32_t now_ms, uint16_t fault_code,
                            uint8_t source_id, uint8_t active)
{
  (void)message_id;
  (void)now_ms;
  (void)fault_code;
  (void)source_id;
  (void)active;
}

static Px4Lite_AttitudeState_t attitude;
static Px4Lite_SensorImu_t imu;
static Px4Lite_ImuLabState_t lab;
static Px4Lite_ImuLabView_t view;

/** @brief 带容差比较，同时拒绝非有限结果。 */
static void ExpectNear(float got, float expected, float tolerance)
{
  if (!(fabsf(got - expected) <= tolerance)) {
    fprintf(stderr, "got %.9g, expected %.9g +/- %.9g\n", (double)got, (double)expected, (double)tolerance);
    assert(0);
  }
}

/** @brief 在当前样本时刻提交一次命令，延时和时长单位为秒。 */
static Px4Lite_Result_t Command(uint8_t action, uint8_t delay_s, uint16_t duration_s, uint16_t tau_ms)
{
  const Px4Lite_ImuLabRequest_t request = {action, delay_s, duration_s, tau_ms, 0U, 0U};
  return Px4Lite_ImuLabCommand(&lab, &request, imu.header.sample_time_ms);
}

/** @brief 请求追加本机实测快照，延时和采样间隔的单位均为秒。 */
static Px4Lite_Result_t Record(uint8_t delay_s, uint8_t interval_s, uint8_t samples)
{
  const Px4Lite_ImuLabRequest_t r = {IMULAB_RECORD, delay_s, 0U, 0U, interval_s, samples};
  return Px4Lite_ImuLabCommand(&lab, &r, imu.header.sample_time_ms);
}

/** @brief 模拟界面反复换组，统计读取不能更改工作区内的方差累计量。 */
static void Read(uint8_t group)
{
  Px4Lite_ImuLabState_t before;
  memcpy(&before, &lab, sizeof(before));
  assert(Px4Lite_ImuLabRead(&lab, group, &view, imu.header.sample_time_ms) == PX4LITE_OK);
  assert(memcmp(&before, &lab, sizeof(before)) == 0);
}

/** @brief 模拟每个有效采样先更新生产姿态，再将同帧只读输入交给教学模块。 */
static void Step(uint32_t dt_ms)
{
  int32_t r, p, y;
  Px4Lite_AttitudeState_t before;
  imu.header.sequence++;
  imu.header.sample_time_ms += dt_ms;
  assert(Px4Lite_AttitudeUpdate(&attitude, &imu, &r, &p, &y) == PX4LITE_OK);
  memcpy(&before, &attitude, sizeof(before));
  Px4Lite_ImuLabPush(&lab, &imu, &attitude);
  Px4Lite_ImuLabService(&lab, imu.header.sample_time_ms, 0U);
  assert(memcmp(&before, &attitude, sizeof(before)) == 0);
  Px4Lite_AttitudeService(&attitude, imu.header.sample_time_ms);
}

/** @brief 以任意开机时刻开始，首帧静止、水平、传感器温度为 23.45℃。 */
static void Reset(uint32_t start_ms)
{
  Px4Lite_AttitudeInit(&attitude);
  Px4Lite_ImuLabInit(&lab);
  memset(&imu, 0, sizeof(imu));
  imu.header.valid = 1U;
  imu.header.sample_time_ms = start_ms - 10U;
  imu.accel_mg[2] = 1000;
  imu.temperature_cdeg = 2345;
  imu.sample_period_us = 10000U;
  Step(10U);
}

/** @brief 以最近的真实样本时刻切换一次模式。 */
static void ChangeBiasMode(Px4Lite_BiasMode_t expected)
{
  assert(Px4Lite_AttitudeRequest(&attitude, PX4LITE_ATTITUDE_ACTION_MODE, imu.header.sample_time_ms) == PX4LITE_OK);
  assert(attitude.operation.bias_mode == (uint8_t)expected);
}

/** @brief AUTO 按真实时间执行一次，OFF 和未校准的 MANUAL 不应用旧值，手动成功后恢复 AUTO 复用新值。 */
static void TestBiasModes(void)
{
  Px4Lite_ImuLabFrame_t saved;
  unsigned i;
  Reset(UINT32_MAX - 1600U);
  imu.gyro_mdps[2] = 200;
  assert(attitude.operation.bias_mode == PX4LITE_BIAS_AUTO && !attitude.operation.auto_calibrating);
  Px4Lite_AttitudeStartAuto(&attitude, imu.header.sample_time_ms);
  assert(attitude.operation.auto_calibrating && !attitude.operation.bias_valid);
  for (i = 0; i < 290U; ++i) { Step(10U); }
  assert(attitude.operation.auto_calibrating && !attitude.operation.bias_valid);
  for (i = 0; i < 15U; ++i) { Step(10U); }
  assert(!attitude.operation.auto_calibrating && attitude.operation.bias_valid);
  assert(attitude.operation.phase == PX4LITE_ATTITUDE_SUCCEEDED);
  assert(Record(0U, 0U, 1U) == PX4LITE_OK);
  Step(10U);
  Read(IMULAB_CORR);
  assert(view.frame.bias_valid && view.frame.bias_mode == PX4LITE_BIAS_AUTO);
  ExpectNear(view.frame.corr[2], 0.0f, 0.0001f);
  ChangeBiasMode(PX4LITE_BIAS_OFF);
  Step(10U);
  assert(Px4Lite_AttitudeRequest(&attitude, PX4LITE_ATTITUDE_ACTION_BIAS, imu.header.sample_time_ms) == PX4LITE_NOT_READY);
  Read(IMULAB_CORR);
  assert(!view.frame.bias_valid && view.frame.bias_mode == PX4LITE_BIAS_OFF);
  ExpectNear(view.frame.gyro[2], 0.2f, 0.0001f);
  ExpectNear(view.frame.corr[2], 0.2f, 0.0001f);
  ChangeBiasMode(PX4LITE_BIAS_MANUAL);
  Step(10U);
  Read(IMULAB_CORR);
  assert(!view.frame.bias_valid && view.frame.bias_mode == PX4LITE_BIAS_MANUAL);
  ExpectNear(view.frame.corr[2], 0.2f, 0.0001f);
  ChangeBiasMode(PX4LITE_BIAS_AUTO);
  Step(10U);
  Read(IMULAB_CORR);
  assert(!attitude.operation.auto_calibrating && view.frame.bias_valid);
  ExpectNear(view.frame.bias[2], 0.2f, 0.0001f);
  ChangeBiasMode(PX4LITE_BIAS_OFF);
  ChangeBiasMode(PX4LITE_BIAS_MANUAL);
  imu.gyro_mdps[2] = -100;
  assert(Px4Lite_AttitudeRequest(&attitude, PX4LITE_ATTITUDE_ACTION_BIAS, imu.header.sample_time_ms) == PX4LITE_OK);
  for (i = 0; i < 127U; ++i) { Step(10U); }
  assert(!attitude.operation.bias_valid && !attitude.operation.auto_calibrating);
  for (i = 0; i < 2U; ++i) { Step(10U); }
  assert(attitude.operation.bias_valid && attitude.operation.phase == PX4LITE_ATTITUDE_SUCCEEDED);
  ChangeBiasMode(PX4LITE_BIAS_AUTO);
  Step(10U);
  Read(IMULAB_CORR);
  assert(view.frame.bias_valid && !attitude.operation.auto_calibrating);
  ExpectNear(view.frame.bias[2], -0.1f, 0.0001f);
  ExpectNear(view.frame.corr[2], 0.0f, 0.0001f);
  assert(Px4Lite_ImuLabRecord(&lab, 0U, &saved) == PX4LITE_OK);
  assert(saved.bias_mode == PX4LITE_BIAS_AUTO && saved.bias_valid);
  ExpectNear(saved.bias[2], 0.2f, 0.0001f);
}

/** @brief 运动中不能按累计时长完成静止校准，失败后不循环重试，用户可显式切回 AUTO。 */
static void TestAutoTimeout(void)
{
  unsigned i;
  Reset(0U);
  Px4Lite_AttitudeStartAuto(&attitude, imu.header.sample_time_ms);
  for (i = 0; i < 200U; ++i) { Step(10U); }
  imu.gyro_mdps[2] = 10000;
  Step(10U);
  imu.gyro_mdps[2] = 0;
  for (i = 0; i < 200U; ++i) { Step(10U); }
  assert(!attitude.operation.bias_valid && attitude.operation.auto_calibrating);
  imu.gyro_mdps[2] = 10000;
  for (i = 0; i < 600U; ++i) { Step(10U); }
  assert(attitude.operation.phase == PX4LITE_ATTITUDE_FAILED);
  assert(attitude.operation.reason == PX4LITE_ATTITUDE_REASON_NOT_STILL && !attitude.operation.auto_calibrating);
  imu.gyro_mdps[2] = 0;
  for (i = 0; i < 350U; ++i) {
    Step(10U);
    Px4Lite_AttitudeStartAuto(&attitude, imu.header.sample_time_ms);
  }
  assert(!attitude.operation.auto_calibrating && !attitude.operation.bias_valid);
  ChangeBiasMode(PX4LITE_BIAS_OFF);
  ChangeBiasMode(PX4LITE_BIAS_MANUAL);
  ChangeBiasMode(PX4LITE_BIAS_AUTO);
  assert(attitude.operation.auto_calibrating);
  for (i = 0; i < 305U; ++i) { Step(10U); }
  assert(attitude.operation.bias_valid && !attitude.operation.auto_calibrating);
}

/** @brief 稀疏样本不能仅靠时间提前完成。超过连续性窗口时重新收集，缓慢倾斜也不能通过。 */
static void TestBiasContinuity(void)
{
  unsigned i;
  Reset(500U);
  Px4Lite_AttitudeStartAuto(&attitude, imu.header.sample_time_ms);
  for (i = 0; i < 100U; ++i) { Step(40U); }
  assert(attitude.operation.auto_calibrating && !attitude.operation.bias_valid);
  assert(attitude.gyro_bias_sample_count > 90U && attitude.gyro_bias_sample_count < 128U);
  Step(60U);
  assert(!attitude.gyro_bias_sample_count && !attitude.operation.progress);
  for (i = 0; i < 320U; ++i) {
    imu.accel_mg[0] = (int32_t)(i % 60U);
    Step(10U);
  }
  assert(attitude.operation.auto_calibrating && !attitude.operation.bias_valid);
  assert(attitude.gyro_bias_sample_count < 30U);
  Px4Lite_AttitudeService(&attitude, imu.header.sample_time_ms + 201U);
  assert(attitude.operation.phase == PX4LITE_ATTITUDE_FAILED && !attitude.operation.auto_calibrating);
  assert(attitude.operation.reason == PX4LITE_ATTITUDE_REASON_NO_DATA && !attitude.operation.bias_valid);
}

/** @brief 锁存与统计互不覆盖，校准不改写原始值，ZERO 不进入教学角。 */
static void TestLatchAndBias(void)
{
  unsigned i;
  uint32_t sample, sequence;
  Reset(1000U);
  imu.accel_mg[0] = -500;
  imu.accel_mg[2] = 866;
  imu.gyro_mdps[2] = 200;
  assert(Px4Lite_AttitudeRequest(&attitude, PX4LITE_ATTITUDE_ACTION_BIAS, 1000U) == PX4LITE_OK);
  for (i = 0; i < 400U; ++i) { Step(10U); }
  assert(attitude.gyro_bias_valid);
  assert(Px4Lite_AttitudeRequest(&attitude, PX4LITE_ATTITUDE_ACTION_ZERO, imu.header.sample_time_ms) == PX4LITE_OK);
  assert(Command(IMULAB_LATCH, 0, 0, 0) == PX4LITE_OK);
  Step(10U);
  sample = imu.header.sample_time_ms;
  sequence = imu.header.sequence;
  assert(Command(IMULAB_START, 0, 0, 0) == PX4LITE_OK);
  imu.accel_mg[0] = 0;
  imu.accel_mg[2] = 1000;
  imu.temperature_cdeg = 2650;
  for (i = 0; i < 12U; ++i) { Step(10U); }
  Read(IMULAB_ACCEL);
  assert(view.held && view.frame.valid && view.frame.sample_ms == sample && view.frame.sequence == sequence);
  assert(view.frame.still && view.frame.bias_valid && view.frame.temp_cdeg == 2345);
  assert(view.frame.period_us == 10000U && view.frame.accel[0] == -500.0f);
  ExpectNear(view.frame.norm_g, 1.0f, 0.001f);
  ExpectNear(view.frame.tilt[1], 30.0f, 0.01f);
  ExpectNear(view.frame.system[1], 30.0f, 0.02f);
  ExpectNear(view.frame.gyro[2], 0.2f, 0.0001f);
  ExpectNear(view.frame.bias[2], 0.2f, 0.0001f);
  ExpectNear(view.frame.corr[2], 0.0f, 0.0001f);
  assert(view.count == 12U && view.phase == IMULAB_RUNNING);
  assert(view.stat[0].max == 0.0f && view.stat[2].mean == 1000.0f);
  Read(IMULAB_CORR);
  assert(view.held && view.frame.sample_ms == sample);
  ExpectNear(view.stat[2].mean, 0.0f, 0.0001f);
  ExpectNear(view.travel[2], 0.0f, 0.0001f);
  assert(Command(IMULAB_LIVE, 0, 0, 0) == PX4LITE_OK);
  Read(IMULAB_GYRO);
  assert(!view.held && view.frame.temp_cdeg == 2650 && view.phase == IMULAB_RUNNING);
  ExpectNear(view.stat[2].mean, 0.2f, 0.0001f);
}

/** @brief 跨毫秒和样本序号回绕，延时到达前不取样，定时从首帧到末帧计时。 */
static void TestDelayedWindow(void)
{
  unsigned i;
  Reset(UINT32_MAX - 3009U);
  imu.header.sequence = UINT32_MAX - 300U;
  Step(10U);
  assert(Command(IMULAB_START, 3, 5, 0) == PX4LITE_OK);
  assert(Command(IMULAB_LATCH, 3, 0, 0) == PX4LITE_OK);
  for (i = 0; i < 299U; ++i) { Step(10U); }
  Read(IMULAB_SYSTEM);
  assert(view.phase == IMULAB_WAIT && !view.count && !view.held && view.latch_pending);
  assert(view.remaining_ms == 10U);
  Step(10U);
  Read(IMULAB_SYSTEM);
  assert(view.phase == IMULAB_RUNNING && view.count == 1U && view.elapsed_ms == 0U);
  assert(view.held && !view.latch_pending && view.frame.sequence == 0U && view.frame.sample_ms == 0U);
  for (i = 0; i < 499U; ++i) { Step(10U); }
  Read(IMULAB_SYSTEM);
  assert(view.phase == IMULAB_RUNNING && view.count == 500U && view.elapsed_ms == 4990U);
  Step(10U);
  imu.accel_mg[0] = 1000;
  Step(10U);
  Read(IMULAB_ACCEL);
  assert(view.held && view.phase == IMULAB_DONE && !view.partial);
  assert(view.count == 501U && view.elapsed_ms == 5000U && view.stat[0].max == 0.0f);
  assert(Command(IMULAB_CLEAR, 0, 0, 0) == PX4LITE_OK);
  Read(IMULAB_ACCEL);
  assert(view.phase == IMULAB_IDLE && !view.count && !view.elapsed_ms);
}

/** @brief 三点总体标准差、符号峰值、非均匀时间间隔及往返净角和路程。 */
static void TestStatisticsAndIntegral(void)
{
  Reset(5000U);
  assert(Command(IMULAB_START, 0, 0, 0) == PX4LITE_OK);
  Step(10U);
  imu.gyro_mdps[0] = 30000;
  imu.gyro_mdps[1] = -60000;
  imu.gyro_mdps[2] = 10000;
  Step(20U);
  imu.gyro_mdps[0] = -60000;
  imu.gyro_mdps[1] = 30000;
  Step(10U);
  assert(Command(IMULAB_STOP, 0, 0, 0) == PX4LITE_OK);
  Read(IMULAB_GYRO);
  assert(view.phase == IMULAB_DONE && view.count == 3U && view.elapsed_ms == 30U);
  ExpectNear(view.stat[0].min, -60.0f, 0.001f);
  ExpectNear(view.stat[0].max, 30.0f, 0.001f);
  ExpectNear(view.stat[0].first, 0.0f, 0.001f);
  ExpectNear(view.stat[0].last, -60.0f, 0.001f);
  ExpectNear(view.stat[0].max_dev, 60.0f, 0.001f);
  ExpectNear(view.stat[0].mean, -10.0f, 0.001f);
  ExpectNear(view.stat[0].sd, sqrtf(1400.0f), 0.001f);
  ExpectNear(view.net[0], 0.0f, 0.0001f);
  ExpectNear(view.travel[0], 1.2f, 0.0001f);
  ExpectNear(view.net[1], -0.9f, 0.0001f);
  ExpectNear(view.travel[1], 1.5f, 0.0001f);
  ExpectNear(view.net[2], 0.3f, 0.0001f);
}

/** @brief 正负两个方向跨越 ±180°。连续角度、标准差和偏差均使用短弧。 */
static void TestWrap(void)
{
  int sign;
  unsigned i;
  for (sign = -1; sign <= 1; sign += 2) {
    Reset(200U);
    attitude.yaw_deg = (float)sign * 179.0f;
    memset(attitude.q, 0, sizeof(attitude.q)); /* 人工预置欧拉角后，撤销旧四元数以触发同姿态重建。 */
    assert(Command(IMULAB_START, 0, 0, 0) == PX4LITE_OK);
    Step(10U);
    imu.gyro_mdps[2] = sign * 200000;
    Step(10U);
    Read(IMULAB_SYSTEM);
    ExpectNear(view.stat[2].last - view.stat[2].first, (float)sign * 2.0f, 0.001f);
    ExpectNear(view.stat[2].max_dev, 2.0f, 0.001f);
    ExpectNear(view.stat[2].sd, 1.0f, 0.001f);
    for (i = 0; i < 540U; ++i) { Step(10U); }
    Read(IMULAB_SYSTEM);
    ExpectNear(view.stat[2].last - view.stat[2].first, (float)sign * 1082.0f, 0.01f);
    ExpectNear(view.stat[2].max_dev, 1082.0f, 0.01f);
  }
}

/** @brief 加速度测角、纯积分、教学融合各自独立，教学参数不会写回生产滤波器。 */
static void TestFusion(void)
{
  float strong = 0.0f, weak = 0.0f;
  /* +Z 预测重力与 [-500,0,866] mg 的叉积幅值是 500 / hypot(500,866)。 */
  const float first_pitch = (float)(0.01 * 2.0 * 500.0 / hypot(500.0, 866.0) * 180.0 / acos(-1.0));
  unsigned pass;
  for (pass = 0; pass < 3U; ++pass) {
    uint16_t tau = pass == 0U ? 100U : (pass == 1U ? 2000U : 490U);
    float teaching_pitch;
    Reset(100U);
    assert(Command(IMULAB_TAU, 0, 0, tau) == PX4LITE_OK);
    assert(Command(IMULAB_START, 0, 0, 0) == PX4LITE_OK);
    Step(10U);
    assert(Command(IMULAB_INIT, 0, 0, 0) == PX4LITE_BUSY);
    assert(Command(IMULAB_TAU, 0, 0, 490) == PX4LITE_BUSY);
    imu.accel_mg[0] = -500;
    imu.accel_mg[2] = 866;
    Step(10U);
    Read(IMULAB_TILT);
    ExpectNear(view.stat[1].max_dev, 30.0f, 0.01f);
    ExpectNear(view.frame.trust, 1.0f, 0.0001f);
    ExpectNear(view.frame.alpha, (float)tau / ((float)tau + 10.0f), 0.0001f);
    ExpectNear(view.frame.system[1], first_pitch, 0.001f);
    Read(IMULAB_INTEGRAL);
    ExpectNear(view.stat[1].max_dev, 0.0f, 0.0001f);
    Read(IMULAB_FUSION);
    ExpectNear(view.stat[1].max_dev, 30.0f * (1.0f - view.frame.alpha), 0.001f);
    teaching_pitch = view.frame.fusion[1];
    if (pass == 0U) { strong = teaching_pitch; }
    else if (pass == 1U) { weak = teaching_pitch; }
    else { ExpectNear(teaching_pitch, 0.6f, 0.001f); }
    imu.accel_mg[0] = 0;
    imu.accel_mg[2] = 1500;
    imu.gyro_mdps[1] = 10000;
    Step(10U);
    Read(IMULAB_FUSION);
    ExpectNear(view.frame.trust, 0.0f, 0.0001f);
    ExpectNear(view.frame.alpha, 1.0f, 0.0001f);
    ExpectNear(view.frame.integral[1], 0.1f, 0.0001f);
    ExpectNear(view.frame.fusion[1], teaching_pitch + 0.1f, 0.0001f);
    ExpectNear(view.frame.system[1], first_pitch + 0.1f, 0.001f);
    assert(Command(IMULAB_STOP, 0, 0, 0) == PX4LITE_OK);
    imu.gyro_mdps[1] = 0;
    imu.accel_mg[2] = 1000;
    Step(10U);
    assert(Command(IMULAB_INIT, 0, 0, 0) == PX4LITE_OK);
    Step(10U);
    Read(IMULAB_INTEGRAL);
    ExpectNear(view.frame.integral[1], 0.0f, 0.0001f);
    ExpectNear(view.frame.fusion[1], 0.0f, 0.0001f);
    assert(attitude.pitch_deg > 0.5f);
    assert(Command(IMULAB_TAU, 0, 0, 490) == PX4LITE_OK);
    Read(IMULAB_FUSION);
    assert(view.tau_ms == 490U && view.measured_tau_ms == tau && view.phase == IMULAB_DONE);
    assert(Command(IMULAB_CLEAR, 0, 0, 0) == PX4LITE_OK);
    Read(IMULAB_FUSION);
    assert(!view.measured_tau_ms && view.tau_ms == 490U && !view.count);
  }
  assert(strong > weak && weak > 0.0f);
}

/** @brief 静态横滚约 30° 后绕参考系竖直轴旋转，机体 Y、Z 分量共同构成偏航角。 */
static void TestTiltedHeading(void)
{
  int sign;
  unsigned i;
  const double r = atan2(500.0, 866.0);
  for (sign = -1; sign <= 1; sign += 2) {
    Reset(100U);
    Px4Lite_AttitudeInit(&attitude);
    imu.accel_mg[1] = 500;
    imu.accel_mg[2] = 866;
    Step(10U);
    assert(Command(IMULAB_START, 0, 0, 0) == PX4LITE_OK);
    Step(10U);
    imu.gyro_mdps[1] = sign * (int32_t)lround(30000.0 * sin(r));
    imu.gyro_mdps[2] = sign * (int32_t)lround(30000.0 * cos(r));
    for (i = 0; i < 300U; ++i) {
      const float *q = attitude.q;
      Step(10U);
      ExpectNear(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3], 1.0f, 0.00001f);
    }
    Read(IMULAB_SYSTEM);
    ExpectNear(view.frame.system[0], (float)(r * 180.0 / acos(-1.0)), 0.01f);
    ExpectNear(view.frame.system[1], 0.0f, 0.01f);
    ExpectNear(view.frame.system[2], sign * 90.0f, 0.01f);
    ExpectNear(view.net[2], (float)(sign * 90.0 * cos(r)), 0.01f);
    assert(fabsf(view.frame.system[2] - view.net[2]) > 10.0f);
  }
}

/** @brief 真正断流、撤销或偏置变化才停止统计，保留中断前结果及原因。 */
static void TestPartial(void)
{
  static const uint8_t reasons[] = {
    IMULAB_END_TIMEOUT, IMULAB_END_SOURCE_RESET, IMULAB_END_BIAS_CHANGED, IMULAB_END_TIMEOUT
  };
  unsigned reason;
  for (reason = 0; reason < sizeof(reasons); ++reason) {
    Reset(3000U);
    assert(Command(IMULAB_START, 0, 0, 0) == PX4LITE_OK);
    imu.gyro_mdps[2] = 30000;
    Step(10U);
    Step(10U);
    Px4Lite_ImuLabPush(&lab, &imu, &attitude);
    Read(IMULAB_GYRO);
    assert(view.count == 2U && view.phase == IMULAB_RUNNING);
    switch (reason) {
      case 0: Step(201U); break;
      case 1: Px4Lite_ImuLabService(&lab, imu.header.sample_time_ms, 1U); break;
      case 2: attitude.gyro_bias_valid = 1U; attitude.gyro_bias_dps[2] = 0.1f; Step(10U); break;
      default: Px4Lite_ImuLabService(&lab, imu.header.sample_time_ms + 201U, 0U); break;
    }
    Read(IMULAB_GYRO);
    assert(view.phase == IMULAB_PARTIAL && view.partial && view.count == 2U);
    assert(view.end_reason == reasons[reason]);
    assert(view.elapsed_ms == 10U);
    ExpectNear(view.net[2], 0.3f, 0.0001f);
    ExpectNear(view.travel[2], 0.3f, 0.0001f);
  }
}

/** @brief 180 秒统计允许少量短缺口，所有有效样本计数，缺口不补积分。 */
static void TestFullWindowWithGaps(void)
{
  uint32_t i;
  int32_t roll, pitch, yaw;
  Reset(UINT32_MAX - 5000U);
  assert(Command(IMULAB_START, 3, 180, 0) == PX4LITE_OK);
  imu.gyro_mdps[0] = 100;
  imu.gyro_mdps[2] = 100;
  for (i = 0U; i < 300U; ++i) { Step(10U); }
  assert(lab.phase == IMULAB_RUNNING && lab.count == 1U);
  for (i = 1U; i <= 18000U; ++i) {
    if (i == 100U) {
      imu.header.sequence++;
      assert(Px4Lite_AttitudeUpdate(&attitude, &imu, &roll, &pitch, &yaw) == PX4LITE_IDLE);
    }
    if (i == 1000U) { Step(40U); i += 3U; }
    else if (i == 2000U) { Step(200U); i += 19U; }
    else { Step(10U); }
  }
  Read(IMULAB_INTEGRAL);
  assert(view.phase == IMULAB_DONE && view.partial && view.elapsed_ms == 180000U);
  assert(view.gap_count == 3U && view.max_interval_ms == 200U && view.count == 17979U);
  assert(view.end_reason == IMULAB_END_NONE);
  ExpectNear(view.net[2], 17.975f, 0.00001f);
  ExpectNear(view.frame.integral[0], 17.975f, 0.002f);
  assert(Command(IMULAB_CLEAR, 0, 0, 0) == PX4LITE_OK);
  Read(IMULAB_GYRO);
  assert(!view.gap_count && !view.max_interval_ms && !view.partial);
}

/** @brief 非法参数、取消请求及超时拒绝，不可使用旧样本替代本次结果。 */
static void TestRejectedAndExpired(void)
{
  Reset(1000U);
  assert(Command(IMULAB_TAU, 0, 0, 99) == PX4LITE_INVALID_PARAM);
  assert(Command(IMULAB_TAU, 0, 0, 2001) == PX4LITE_INVALID_PARAM);
  assert(Command(IMULAB_START, 0, 4, 0) == PX4LITE_INVALID_PARAM);
  assert(Command(IMULAB_LATCH, 2, 0, 0) == PX4LITE_INVALID_PARAM);
  assert(Px4Lite_ImuLabRead(&lab, IMULAB_GROUPS, &view, 1000U) == PX4LITE_INVALID_PARAM);
  assert(Command(IMULAB_LATCH, 3, 0, 0) == PX4LITE_OK);
  assert(Command(IMULAB_LIVE, 0, 0, 0) == PX4LITE_OK);
  assert(Command(IMULAB_START, 3, 5, 0) == PX4LITE_OK);
  assert(Command(IMULAB_STOP, 0, 0, 0) == PX4LITE_OK);
  Step(3000U);
  Read(IMULAB_ACCEL);
  assert(!view.count && !view.held && !view.latch_pending && view.phase != IMULAB_RUNNING);
  assert(Command(IMULAB_LATCH, 0, 0, 0) == PX4LITE_OK);
  assert(Command(IMULAB_START, 0, 5, 0) == PX4LITE_OK);
  Step(201U);
  Read(IMULAB_ACCEL);
  assert(!view.count && !view.held && !view.latch_pending && view.phase != IMULAB_RUNNING);
  assert(view.phase == IMULAB_PARTIAL && view.result == PX4LITE_NOT_READY);
}

/** @brief 传感器撤销、超时重锁存和过时样本均不能破坏已锁存的原始证据。 */
static void TestSourceLoss(void)
{
  Reset(9000U);
  assert(Command(IMULAB_LATCH, 0, 0, 0) == PX4LITE_OK);
  Step(10U);
  assert(Command(IMULAB_TAU, 0, 0, 490) == PX4LITE_BUSY);
  assert(Command(IMULAB_LATCH, 3, 0, 0) == PX4LITE_OK);
  Px4Lite_ImuLabService(&lab, 9011U, 1U);
  assert(Px4Lite_ImuLabRead(&lab, IMULAB_SYSTEM, &view, 9400U) == PX4LITE_OK);
  assert(view.held && view.frame.valid && view.frame.sample_ms == 9010U && !view.latch_pending);
  imu.header.sample_time_ms = 9400U;
  assert(Command(IMULAB_LIVE, 0, 0, 0) == PX4LITE_OK);
  Read(IMULAB_ACCEL);
  assert(!view.held && !view.frame.valid);
  assert(Command(IMULAB_INIT, 0, 0, 0) == PX4LITE_NOT_READY);
  Step(10U);
  assert(Command(IMULAB_START, 0, 0, 0) == PX4LITE_OK);
  Step(10U);
  imu.header.sample_time_ms--;
  attitude.last_sample_time_ms--;
  Px4Lite_ImuLabPush(&lab, &imu, &attitude);
  imu.header.sample_time_ms += 2U;
  Px4Lite_ImuLabPush(&lab, &imu, &attitude);
  Read(IMULAB_ACCEL);
  assert(view.phase == IMULAB_RUNNING && view.count == 1U && view.frame.sample_ms == 9420U);
}

/** @brief 180 秒满窗口用周期信号检查计数、方差以及末帧尖峰。 */
static void TestFullWindow(void)
{
  uint32_t i;
  Reset(1234U);
  assert(Command(IMULAB_START, 0, 180, 0) == PX4LITE_OK);
  for (i = 0; i <= 18000U; ++i) {
    imu.accel_mg[2] = (i == 18000U) ? 1000 : ((i & 1U) ? 1001 : 999);
    imu.accel_mg[1] = (i == 17997U) ? 140 : 0;
    Step(10U);
  }
  Read(IMULAB_ACCEL);
  assert(view.phase == IMULAB_DONE && view.count == 18001U && view.elapsed_ms == 180000U);
  assert(view.stat[1].max == 140.0f && view.stat[1].max_dev == 140.0f);
  ExpectNear(view.stat[2].mean, 1000.0f, 0.001f);
  ExpectNear(view.stat[2].sd, sqrtf(18000.0f / 18001.0f), 0.001f);
}

/** @brief 只接受规定的延时、间隔和容量。拒绝越界参数时不能启动或写槽。 */
static void TestRecordLimits(void)
{
  static const uint8_t delay[] = {0U, 3U, 5U, 10U};
  static const uint8_t interval[] = {1U, 2U, 5U, 10U, 15U, 30U, 60U};
  Px4Lite_ImuLabFrame_t frame;
  unsigned i;
  Reset(300U);
  assert(IMULAB_RECORD_CAPACITY == 10U);
  assert(Px4Lite_ImuLabRecord(NULL, 0U, &frame) == PX4LITE_INVALID_PARAM);
  assert(Px4Lite_ImuLabRecord(&lab, 0U, NULL) == PX4LITE_INVALID_PARAM);
  assert(Px4Lite_ImuLabRecord(&lab, 10U, &frame) == PX4LITE_INVALID_PARAM);
  assert(Px4Lite_ImuLabRecord(&lab, 0U, &frame) == PX4LITE_NOT_READY);
  assert(Record(0U, 1U, 0U) == PX4LITE_INVALID_PARAM);
  assert(Record(0U, 1U, 11U) == PX4LITE_INVALID_PARAM);
  assert(Record(0U, 0U, 2U) == PX4LITE_INVALID_PARAM);
  assert(Record(2U, 1U, 1U) == PX4LITE_INVALID_PARAM);
  assert(Record(0U, 3U, 2U) == PX4LITE_INVALID_PARAM);
  assert(Record(0U, 255U, 1U) == PX4LITE_INVALID_PARAM);
  assert(Command(255U, 0, 0, 0) == PX4LITE_INVALID_PARAM);
  for (i = 0; i < sizeof(interval) / sizeof(interval[0]); ++i) {
    assert(Record(delay[i % 4U], interval[i], 10U) == PX4LITE_OK);
    assert(Record(0U, 0U, 1U) == PX4LITE_BUSY);
    assert(Command(IMULAB_RECORD_CLEAR, 0, 0, 0) == PX4LITE_BUSY);
    Read(IMULAB_ACCEL);
    assert(view.record_target == 10U && view.record_interval_s == interval[i]);
    assert(Command(IMULAB_RECORD_STOP, 0, 0, 0) == PX4LITE_OK);
    Read(IMULAB_ACCEL);
    assert(view.record_phase == IMULAB_IDLE && view.record_count == 0U);
  }
}

/** @brief 立即与周期采集追加到同一表。锁存、统计和记录彼此独立，满十条不覆盖。 */
static void TestRecordIsolation(void)
{
  Px4Lite_ImuLabFrame_t frame;
  unsigned i;
  Reset(1000U);
  assert(Command(IMULAB_LATCH, 0, 0, 0) == PX4LITE_OK);
  Step(10U);
  assert(Command(IMULAB_START, 0, 0, 0) == PX4LITE_OK);
  assert(Record(0U, 0U, 1U) == PX4LITE_OK);
  assert(Px4Lite_ImuLabRecord(&lab, 0U, &frame) == PX4LITE_NOT_READY);
  imu.accel_mg[0] = -500;
  imu.accel_mg[2] = 866;
  imu.temperature_cdeg = 2468;
  Step(10U);
  Read(IMULAB_ACCEL);
  assert(view.record_count == 1U && view.record_phase == IMULAB_DONE);
  assert(view.held && view.frame.sample_ms == 1010U && view.frame.accel[0] == 0.0f);
  assert(Px4Lite_ImuLabRecord(&lab, 0U, &frame) == PX4LITE_OK);
  assert(frame.valid && frame.sample_ms == 1020U && frame.sequence == 3U);
  assert(frame.temp_cdeg == 2468 && frame.accel[0] == -500.0f);
  ExpectNear(frame.tilt[1], 30.0f, 0.01f);
  assert(Record(0U, 1U, 10U) == PX4LITE_OVERFLOW);
  assert(Record(0U, 1U, 9U) == PX4LITE_OK);
  imu.accel_mg[2] = 1000;
  for (i = 0; i <= 800U; ++i) {
    imu.accel_mg[0] = (int32_t)i;
    Step(10U);
  }
  Read(IMULAB_ACCEL);
  assert(view.record_count == 10U && view.record_target == 10U && view.record_phase == IMULAB_DONE);
  assert(view.count == 802U && view.phase == IMULAB_RUNNING && view.held);
  assert(view.frame.sample_ms == 1010U && view.stat[0].max == 800.0f);
  assert(Record(0U, 0U, 1U) == PX4LITE_OVERFLOW);
  Read(IMULAB_ACCEL);
  assert(view.record_result == PX4LITE_OVERFLOW && view.record_count == 10U && view.phase == IMULAB_RUNNING);
  Step(10U);
  assert(Command(IMULAB_STOP, 0, 0, 0) == PX4LITE_OK);
  assert(Command(IMULAB_CLEAR, 0, 0, 0) == PX4LITE_OK);
  for (i = 0; i < 10U; ++i) {
    assert(Px4Lite_ImuLabRecord(&lab, (uint8_t)i, &frame) == PX4LITE_OK);
    assert(frame.sample_ms == (i ? 1030U + (i - 1U) * 1000U : 1020U));
    assert(frame.accel[0] == (i ? (float)(i - 1U) * 100.0f : -500.0f));
  }
  assert(Command(IMULAB_START, 0, 0, 0) == PX4LITE_OK);
  Step(10U);
  assert(Command(IMULAB_RECORD_CLEAR, 0, 0, 0) == PX4LITE_OK);
  Step(10U);
  Read(IMULAB_SYSTEM);
  assert(view.record_count == 0U && view.record_phase == IMULAB_IDLE);
  assert(view.count == 2U && view.phase == IMULAB_RUNNING && view.held && view.frame.sample_ms == 1010U);
  assert(Px4Lite_ImuLabRecord(&lab, 0U, &frame) == PX4LITE_NOT_READY);
  assert(Px4Lite_ImuLabRecord(&lab, 9U, &frame) == PX4LITE_NOT_READY);
}

/** @brief 倒计时终点恰逢开机时钟及序号回绕。间隔以实际首帧锚定，后续迟到不累计。 */
static void TestRecordClock(void)
{
  Px4Lite_ImuLabFrame_t frame;
  unsigned i;
  Reset(UINT32_MAX - 3009U);
  imu.header.sequence = UINT32_MAX - 300U;
  Step(10U);
  assert(Record(3U, 1U, 3U) == PX4LITE_OK);
  for (i = 0; i < 299U; ++i) { Step(10U); }
  Read(IMULAB_TILT);
  assert(view.record_phase == IMULAB_WAIT && view.record_count == 0U && view.record_remaining_ms == 10U);
  Step(10U);
  assert(Px4Lite_ImuLabRecord(&lab, 0U, &frame) == PX4LITE_OK);
  assert(frame.valid && frame.sample_ms == 0U && frame.sequence == 0U);
  Read(IMULAB_TILT);
  assert(view.record_phase == IMULAB_RUNNING && view.record_remaining_ms == 1000U);
  for (i = 0; i < 99U; ++i) { Step(10U); }
  Step(17U);
  assert(Px4Lite_ImuLabRecord(&lab, 1U, &frame) == PX4LITE_OK && frame.sample_ms == 1007U);
  for (i = 0; i < 99U; ++i) { Step(10U); }
  Step(3U);
  assert(Px4Lite_ImuLabRecord(&lab, 2U, &frame) == PX4LITE_OK && frame.sample_ms == 2000U);
}

/** @brief 中止或失联都保留已取到的实测记录，不允许迟到帧补写缺席样本。 */
static void TestRecordInterruptions(void)
{
  unsigned reason;
  Px4Lite_ImuLabFrame_t frame;
  for (reason = 0U; reason < 4U; ++reason) {
    Reset(2000U);
    assert(Record(0U, 1U, 3U) == PX4LITE_OK);
    Step(10U);
    switch (reason) {
      case 0: assert(Command(IMULAB_RECORD_STOP, 0, 0, 0) == PX4LITE_OK); break;
      case 1: Px4Lite_ImuLabService(&lab, 2211U, 0U); break;
      case 2: Px4Lite_ImuLabService(&lab, 2011U, 1U); break;
      default: Step(201U); break;
    }
    Step(1000U);
    Read(IMULAB_ACCEL);
    assert(view.record_phase == (reason ? IMULAB_PARTIAL : IMULAB_DONE));
    assert(view.record_result == (reason ? PX4LITE_STALE : PX4LITE_OK));
    assert(view.record_count == 1U && view.phase == IMULAB_IDLE);
    assert(Px4Lite_ImuLabRecord(&lab, 0U, &frame) == PX4LITE_OK && frame.sample_ms == 2010U);
    assert(Px4Lite_ImuLabRecord(&lab, 1U, &frame) == PX4LITE_NOT_READY);
  }
  Reset(500U);
  assert(Record(3U, 0U, 1U) == PX4LITE_OK);
  Px4Lite_ImuLabService(&lab, 3700U, 0U);
  assert(lab.record_phase == IMULAB_WAIT);
  Px4Lite_ImuLabService(&lab, 3701U, 0U);
  Step(3220U);
  Read(IMULAB_SYSTEM);
  assert(view.record_phase == IMULAB_PARTIAL && !view.record_count && view.record_result == PX4LITE_NOT_READY);
}

/** @brief 连续 180 秒小角增量与回程相消，区分净角度与累计路程。 */
static void TestTurnPrecision(void)
{
  unsigned i;
  Reset(10U);
  assert(Command(IMULAB_START, 0U, 180U, 0U) == PX4LITE_OK);
  Step(10U);
  for (i = 0U; i < 18000U; ++i) {
    imu.gyro_mdps[0] = 100;
    imu.gyro_mdps[1] = i < 9000U ? 100 : -100;
    Step(10U);
  }
  Read(IMULAB_CORR);
  assert(view.phase == IMULAB_DONE);
  ExpectNear(view.net[0], 18.0f, 0.00001f);
  ExpectNear(view.net[1], 0.0f, 0.00001f);
  ExpectNear(view.travel[1], 18.0f, 0.00001f);
  assert(Command(IMULAB_CLEAR, 0U, 0U, 0U) == PX4LITE_OK);
  assert(lab.net_residual[0] == 0.0f && lab.travel_residual[1] == 0.0f);
}

/** @brief 复现实板 Y 轴偶尔跨过 500 mdps 的情况，不能因噪声拒绝校准或只取低值。 */
static void TestNoisyStillBias(void)
{
  unsigned manual, i;
  for (manual = 0U; manual < 2U; ++manual) {
    Reset(100U);
    if (manual) {
      ChangeBiasMode(PX4LITE_BIAS_OFF);
      ChangeBiasMode(PX4LITE_BIAS_MANUAL);
      assert(Px4Lite_AttitudeRequest(&attitude, PX4LITE_ATTITUDE_ACTION_BIAS, 100U) == PX4LITE_OK);
    } else {
      /* 估计任务取时后被采样抢占，新帧可比此轮 now_ms 略晚。 */
      Px4Lite_AttitudeStartAuto(&attitude, 99U);
      Px4Lite_AttitudeService(&attitude, 99U);
      assert(attitude.operation.measurement_valid && attitude.operation.auto_calibrating);
    }
    for (i = 0U; i < 320U; ++i) {
      imu.gyro_mdps[1] = (i % 10U == 1U) ? -610 : -260;
      imu.gyro_mdps[2] = -275;
      Step(10U);
    }
    assert(attitude.operation.phase == PX4LITE_ATTITUDE_SUCCEEDED && attitude.operation.bias_valid);
    ExpectNear(attitude.gyro_bias_dps[1], -0.295f, 0.002f);
    ExpectNear(attitude.gyro_bias_dps[2], -0.275f, 0.0001f);
    /* 校准结束后保留真实的低速转动。 */
    imu.gyro_mdps[1] = -295;
    imu.gyro_mdps[2] = -175;
    Step(10U);
    ExpectNear(lab.live.corr[2], 0.1f, 0.0001f);
  }
}

/** @brief 持续旋转、均值接近零的往返晃动和冲击都不得作为静止样本采纳。 */
static void TestBiasMotionRejection(void)
{
  unsigned kind, i;
  for (kind = 0U; kind < 3U; ++kind) {
    Reset(0U);
    Px4Lite_AttitudeStartAuto(&attitude, 0U);
    for (i = 0U; i < 1000U; ++i) {
      if (kind == 0U) { imu.gyro_mdps[2] = -519; }
      else if (kind == 1U) { imu.gyro_mdps[2] = ((i / 100U) & 1U) ? 397 : -397; }
      else { imu.gyro_mdps[2] = (i % 80U == 0U) ? 1200 : 0; }
      Step(10U);
    }
    assert(!attitude.gyro_bias_valid && attitude.operation.phase == PX4LITE_ATTITUDE_FAILED);
    assert(attitude.operation.reason == PX4LITE_ATTITUDE_REASON_NOT_STILL);
  }
}

/** @brief 执行 IMU 教学测量的主机回归用例。 */
int main(void)
{
  TestBiasModes();
  TestNoisyStillBias();
  TestBiasMotionRejection();
  TestTurnPrecision();
  TestAutoTimeout();
  TestBiasContinuity();
  TestLatchAndBias();
  TestDelayedWindow();
  TestStatisticsAndIntegral();
  TestWrap();
  TestFusion();
  TestTiltedHeading();
  TestPartial();
  TestFullWindowWithGaps();
  TestRejectedAndExpired();
  TestSourceLoss();
  TestFullWindow();
  TestRecordLimits();
  TestRecordIsolation();
  TestRecordClock();
  TestRecordInterruptions();
  printf("IMU lab tests passed; state=%u view=%u frame=%u bytes\n",
         (unsigned)sizeof(lab), (unsigned)sizeof(view), (unsigned)sizeof(view.frame));
  return 0;
}
