/**
 * @file test_lora_lab_limit.c
 * @brief 用真实教学发送会话复核功率门限、请求竞争和停止后的行为。
 * @details 模拟已读回的配置和编码器边界，不访问串口、Flash 或射频设备。
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../../Framework/Src/px4lite_lora_lab.c"
#include "../../Framework/Src/px4lite_lora_test.c"

#ifndef TEST_LORA_SPECIAL
/** @brief 普通模式不应请求专项配置、撤销等待帧或切入专项编码。 */
void Px4Lite_LoRaCancelPendingTx(void) { assert(0); }
uint8_t Px4Lite_LoRaTxDrained(void) { return 1U; }
Px4Lite_Result_t Px4Lite_LoRaTestProfile(uint8_t fixed, uint8_t profile, uint32_t now)
{ (void)fixed; (void)profile; (void)now; assert(0); return PX4LITE_IO_ERROR; }
Px4Lite_Result_t Px4Lite_MavlinkTxRun(uint32_t now) { (void)now; return PX4LITE_IDLE; }
Px4Lite_Result_t Px4Lite_MavlinkSendLabTest(uint16_t target, uint8_t channel, uint16_t length,
    uint32_t round, uint32_t sequence, uint32_t now)
{ (void)target; (void)channel; (void)length; (void)round; (void)sequence; (void)now; assert(0); return PX4LITE_IO_ERROR; }
#endif

static Px4Lite_LoRaConfig_t radio;
static unsigned data_checks, active_group, node_calls, channel_calls;
static uint8_t requested_node, requested_channel;

/** @brief 非功率条件始终满足，单独改变读回功率及其有效性。 */
void Px4Lite_LoRaCopyConfig(Px4Lite_LoRaConfig_t *out) { *out = radio; }
uint8_t Px4Lite_LoRaIsPresent(void) { return 1U; }
void Px4Lite_LoRaGetDebugInfo(Px4Lite_CommDebugInfo_t *out) { memset(out, 0, sizeof(*out)); }
void Px4Lite_CommConfigRun(uint32_t now) { (void)now; }
void Px4Lite_CommConfigCopy(Px4Lite_CommConfigSnapshot_t *out) { memset(out, 0, sizeof(*out)); }
Px4Lite_Result_t Px4Lite_CommConfigRequest(uint8_t node, uint32_t now)
{
  (void)now;
  node_calls++;
  requested_node = node;
  return PX4LITE_OK;
}
Px4Lite_Result_t Px4Lite_LoRaApplyChannel(uint8_t channel, uint32_t now)
{
  (void)now;
  channel_calls++;
  requested_channel = channel;
  radio.request_id++;
  return PX4LITE_OK;
}
void Px4Lite_LocalMsgLogEvent(uint16_t id, uint32_t now, uint16_t fault, uint8_t source, uint8_t active)
{ (void)id; (void)now; (void)fault; (void)source; (void)active; }
Px4Lite_Result_t Px4Lite_MavlinkLabDataReady(uint8_t data, uint32_t now)
{
  (void)now;
  assert(data == PX4LITE_LAB_ENVIRONMENT);
  data_checks++;
  return PX4LITE_OK;
}
void Px4Lite_MavlinkCancelLabGroup(void) { active_group = 0U; }

/** @brief 每项从空闲、在位、其他配置已通过校验的会话开始。 */
static void Begin(uint8_t known, uint8_t power)
{
  memset(&radio, 0, sizeof(radio));
  radio.ready = 1U;
  radio.result = 2U;
  radio.channel_known = known;
  radio.tx_power_dbm = power;
  data_checks = active_group = node_calls = channel_calls = 0U;
  Px4Lite_LoraLabInit(0U);
}

/** @brief 环境数据组有两帧，可复核第一帧提交后的剩余组。 */
static Px4Lite_Result_t Submit(Px4Lite_LabOperation_t operation)
{
  Px4Lite_LabRequest_t request = {0};
  request.operation = operation;
  request.data = PX4LITE_LAB_ENVIRONMENT;
  request.interval_ms = 1000U;
  request.node_id = 31U;
  request.channel = 26U;
  return Px4Lite_LoraLabRequest(&request);
}

/** @brief 校验公开快照和发送器看到的待发标志一致。 */
static Px4Lite_LabSnapshot_t Check(uint8_t running, uint8_t pending)
{
  Px4Lite_LabSnapshot_t state;
  Px4Lite_LabData_t data;
  Px4Lite_LoraLabCopy(&state);
  assert(state.running == running && state.pending == pending);
  assert(Px4Lite_LoraLabPending(&data) == pending);
  if (pending) { assert(data == PX4LITE_LAB_ENVIRONMENT); }
  return state;
}

/** @brief 已发布的超限或未知功率直接拒绝；已受理但未消费的命令也必须再次校验。 */
static void TestBlocked(Px4Lite_LabOperation_t operation, uint8_t known, uint8_t power)
{
  Px4Lite_LabSnapshot_t state;
  Begin(known, power);
  assert(Submit(operation) == PX4LITE_NOT_READY);
  radio.channel_known = 1U;
  radio.tx_power_dbm = 21U;
  Px4Lite_LoraLabRun(10U);
  Check(0U, 0U);
  assert(!data_checks);

  assert(Submit(operation) == PX4LITE_OK);
  radio.channel_known = known;
  radio.tx_power_dbm = power;
  Px4Lite_LoraLabRun(20U);
  state = Check(0U, 0U);
  if (known && power > 21U) { assert(state.result == PX4LITE_LAB_POWER_LIMIT); }
  assert(!data_checks && Submit(operation) == PX4LITE_NOT_READY);
  radio.channel_known = 1U;
  radio.tx_power_dbm = 21U;
  Px4Lite_LoraLabRun(5000U);
  Check(0U, 0U);
  assert(!data_checks);
}

/** @brief 正常单发与连续发送均可启动；功率变更取消半组或下一周期，不自动续发。 */
static void TestInterrupted(Px4Lite_LabOperation_t operation, uint8_t complete, uint8_t known, uint8_t power)
{
  uint8_t continuous = (uint8_t)(operation == PX4LITE_LAB_START);
  Px4Lite_LabSnapshot_t state;
  Begin(1U, 21U);
  assert(Submit(operation) == PX4LITE_OK);
  Px4Lite_LoraLabRun(10U);
  Check(continuous, 1U);
  assert(data_checks == 1U);
  active_group = !complete;
  Px4Lite_LoraLabTxResult(PX4LITE_OK, complete, 20U);
  Check(continuous, (uint8_t)!complete);
  radio.channel_known = known;
  radio.tx_power_dbm = power;
  Px4Lite_LoraLabRun(30U);
  state = Check(0U, 0U);
  if (known && power > 21U) { assert(state.result == PX4LITE_LAB_POWER_LIMIT); }
  assert(!active_group && state.queued_frames == 1U);
  radio.channel_known = 1U;
  radio.tx_power_dbm = 21U;
  Px4Lite_LoraLabRun(2000U);
  Check(0U, 0U);
  assert(Submit(PX4LITE_LAB_START) == PX4LITE_OK);
  Px4Lite_LoraLabRun(2010U);
  Check(1U, 1U);
  assert(Submit(PX4LITE_LAB_STOP) == PX4LITE_OK);
  Px4Lite_LoraLabRun(2020U);
  Check(0U, 0U);
}

/** @brief 发送门限不能占住请求槽或阻断停止、参数编辑和配置入口。 */
static void TestManagement(void)
{
  Px4Lite_LabSnapshot_t state;
  Begin(1U, 30U);
  assert(Submit(PX4LITE_LAB_START) == PX4LITE_NOT_READY);
  assert(Submit(PX4LITE_LAB_STOP) == PX4LITE_OK);
  Px4Lite_LoraLabRun(10U);
  Check(0U, 0U);
  assert(Submit(PX4LITE_LAB_EDIT) == PX4LITE_OK);
  Px4Lite_LoraLabRun(20U);
  state = Check(0U, 0U);
  assert(state.interval_ms == 1000U && state.data == PX4LITE_LAB_ENVIRONMENT);
  assert(Submit(PX4LITE_LAB_APPLY_CHANNEL) == PX4LITE_OK);
  Px4Lite_LoraLabRun(30U);
  assert(channel_calls == 1U && requested_channel == 26U && !node_calls);
  assert(Submit(PX4LITE_LAB_SAVE_NODE) == PX4LITE_OK);
  Px4Lite_LoraLabRun(40U);
  assert(node_calls == 1U && requested_node == 31U && channel_calls == 1U);
  assert(Submit(PX4LITE_LAB_RESTORE) == PX4LITE_OK);
  Px4Lite_LoraLabRun(50U);
  assert(channel_calls == 2U && requested_channel == 23U && node_calls == 2U && requested_node == 0U);
  Check(0U, 0U);
  assert(!data_checks);
}

int main(void)
{
  static const Px4Lite_LabOperation_t operations[] = {PX4LITE_LAB_SEND, PX4LITE_LAB_START};
  unsigned i;
  for (i = 0U; i < sizeof(operations) / sizeof(operations[0]); i++) {
    TestBlocked(operations[i], 1U, 22U);
    TestBlocked(operations[i], 1U, 24U);
    TestBlocked(operations[i], 1U, 27U);
    TestBlocked(operations[i], 1U, 30U);
    TestBlocked(operations[i], 1U, 0U);
    TestBlocked(operations[i], 0U, 21U);
    TestInterrupted(operations[i], 0U, 1U, 24U);
    TestInterrupted(operations[i], 0U, 0U, 21U);
    TestInterrupted(operations[i], 0U, 1U, 0U);
  }
  TestInterrupted(PX4LITE_LAB_START, 1U, 1U, 30U);
  TestManagement();
  puts("LoRa lab: 21 dBm / request and dispatch gates / cancel partial group / no restart / controls PASS");
  return 0;
}
