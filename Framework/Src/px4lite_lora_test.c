/**
 * @file px4lite_lora_test.c
 * @brief 独立的 LoRa 教学测试轮次。仅 CommTask 所有，不接管普通遥测、树莓派或接收服务。
 * @details 只接受本次事务的真实读回，静默和切换均先撤销未提交帧，失败不自动恢复发射。
 */
#include "px4lite_lora_test.h"
#include "px4lite_mavlink_tx.h"
#include "px4lite_config.h"
#include "lora_tx_power.h"
#include <string.h>

/** @brief 生命周期与专项会话一致，所有时标均为无符号毫秒值。 */
static struct {
  uint32_t request_id;    /**< 绑定具体的临时写与独立回读，防止重连读回冒充本轮成功。 */
  uint32_t started_ms;    /**< 配置请求起点，防止等待被中止的事务。 */
  uint32_t next_ms;       /**< 下一帧最早提交时间，不补发过期帧。 */
  uint32_t idle_before;   /**< 本轮在途帧提交前的模块空闲累计次数。 */
  uint8_t restore;        /**< 1表示正等待透明基准生效。 */
  uint8_t channel;        /**< 上次独立核验通过的课堂信道。 */
  uint8_t in_flight;      /**< 正在等待本轮一帧收尾。 */
} s_trial;

void Px4Lite_LoraTestInit(Px4Lite_LabTest_t *test)
{
  memset(&s_trial, 0, sizeof(s_trial));
  memset(test, 0, sizeof(*test));
  test->target = 1U;
  test->length = 96U;
  test->count = 100U;
  test->interval_ms = 2000U;
}

/** 只校验当前型号实际具有的参数；T12S 的普通包没有 E22 的分包寄存器。 */
static uint8_t TestProfileMatches(const Px4Lite_LoRaConfig_t *r, uint8_t profile)
{
#if LORA_RADIO_T12S
  return (uint8_t)(profile == PX4LITE_LAB_BASELINE && r->air_bps == LORA_T12S_AIR_BPS);
#else
  return (uint8_t)(r->net_id == 0U &&
      r->air_bps == (profile == PX4LITE_LAB_AIR_4800 ? 4800U : 9600U) &&
      r->packet_bytes == (profile == PX4LITE_LAB_PACKET_64 ? 64U : 240U) &&
      r->lbt_enabled == (profile == PX4LITE_LAB_LBT));
#endif
}

uint8_t Px4Lite_LoraLabNormalReady(const Px4Lite_LoRaConfig_t *r)
{
  return (uint8_t)(r->ready && r->channel_known && !r->busy && !r->fixed_transmission &&
      !r->fixed_verified && TestProfileMatches(r, PX4LITE_LAB_BASELINE));
}

/** @brief 核对可观察字段及本机身份，不把定点地址当作 MAVLink 节点号。 */
static uint8_t TestRadioMatches(const Px4Lite_LoRaConfig_t *r, uint8_t fixed, uint8_t profile)
{
  return (uint8_t)(r->ready && !r->busy && r->result == 2U &&
      r->request_id == s_trial.request_id && r->completed_request_id == s_trial.request_id &&
      r->completed_result == 2U && r->fixed_verified == fixed && r->fixed_transmission == fixed &&
      r->test_profile == profile && r->channel_known &&
      Px4Lite_LoraLabChannelValid(r->channel) &&
      r->radio_address == 0U && r->uart_baud == PX4LITE_LORA_UART_BAUD_BPS && r->uart_format == 0U &&
      TestProfileMatches(r, profile) &&
      (!fixed || Lora_TxPowerAllowed(r->channel_known, r->tx_power_dbm)) && Px4Lite_LoRaIsPresent());
}

/** @brief 参数白名单与发送预算独立于屏幕，禁止伪造请求跳过对比条件。 */
static uint8_t TestValid(const Px4Lite_LabRequest_t *r, uint32_t air_bps)
{
  if (r->profile >= PX4LITE_LAB_PROFILE_COUNT ||
      (r->target != 1U && r->target != 2U && r->target != UINT16_MAX) ||
      !Px4Lite_LoraLabLengthValid(r->length) ||
      (r->interval_ms != 1000U && r->interval_ms != 2000U && r->interval_ms != 5000U) ||
      (r->count != 0U && r->count != 10U && r->count != 50U && r->count != 100U)) { return 0U; }
  if (r->profile >= PX4LITE_LAB_AIR_4800 && (r->length != 96U || r->interval_ms != 2000U)) { return 0U; }
  /* 两跳串行，按较慢的一跳预留占空预算；合法间隔均为整秒。 */
  if (air_bps > PX4LITE_LORA_UART_BAUD_BPS) { air_bps = PX4LITE_LORA_UART_BAUD_BPS; }
  return (uint8_t)((r->length + 3U) * 10U * 100U <=
                   air_bps * (r->interval_ms / 1000U) * PX4LITE_LORA_TX_DUTY_LIMIT_PCT);
}

/** @brief 停止本轮，已交给硬件的帧只观察收尾，禁止重放待发内容。 */
static void TestStop(Px4Lite_LabTest_t *t)
{
  Px4Lite_LoRaCancelPendingTx();
  s_trial.in_flight = 0U;
  t->running = 0U;
  t->draining = (uint8_t)!Px4Lite_LoRaTxDrained();
}

/** @brief 配置异常和发送故障均锁定在专项隔离状态，用户可再次 Apply 或恢复普通。 */
static void TestFail(Px4Lite_LabTest_t *t)
{
  TestStop(t);
  t->failed = 1U;
  t->errors++;
  t->verified = 0U;
  t->configuring = 0U;
  t->mode = PX4LITE_LAB_MODE_SILENT;
}

/** @brief 进入专项先关广播，回普通也要保留静默直至确认透明模式。 */
static void TestApply(Px4Lite_LabSnapshot_t *s, const Px4Lite_LabRequest_t *r, uint32_t now)
{
  Px4Lite_LabTest_t *t = &s->test;
  uint8_t restore = (uint8_t)(r->operation == PX4LITE_LAB_NORMAL);
  TestStop(t);
  t->mode = PX4LITE_LAB_MODE_SILENT;
  t->verified = 0U;
  t->failed = 0U;
  t->profile = restore ? PX4LITE_LAB_BASELINE : r->profile;
  /* 普通模式只按了 Silent，不改写任何寄存器即可恢复原本已确认的透明设置。 */
  if (restore && Px4Lite_LoraLabNormalReady(&s->radio) && Px4Lite_LoRaIsPresent()) {
    t->mode = PX4LITE_LAB_MODE_NORMAL;
    return;
  }
  if (s->address.busy || s->radio.busy || t->profile >= PX4LITE_LAB_PROFILE_COUNT ||
      Px4Lite_LoRaTestProfile((uint8_t)!restore, t->profile, now) != PX4LITE_OK) {
    TestFail(t);
    return;
  }
  Px4Lite_LoRaCopyConfig(&s->radio);
  s_trial.request_id = s->radio.request_id;
  s_trial.started_ms = now;
  s_trial.restore = restore;
  t->configuring = 1U;
}

/** @brief 服务已受理的模式、读回和轮次；配置变化和拔插仅停止，不自动重新启动。 */
void Px4Lite_LoraTestStep(Px4Lite_LabSnapshot_t *s, const Px4Lite_LabRequest_t *r, uint32_t now)
{
  Px4Lite_LabTest_t *t = &s->test;
  if (r && (r->operation == PX4LITE_LAB_SILENT || r->operation == PX4LITE_LAB_TEST_STOP ||
            r->operation == PX4LITE_LAB_STOP)) {
    TestStop(t);
    if (r->operation == PX4LITE_LAB_SILENT || t->configuring) {
      t->mode = PX4LITE_LAB_MODE_SILENT;
      t->verified = 0U;
      t->configuring = 0U;
    }
    return;
  }
  if (r && (r->operation == PX4LITE_LAB_TEST_APPLY || r->operation == PX4LITE_LAB_NORMAL)) {
    TestApply(s, r, now);
    return;
  }
  t->draining = (uint8_t)!Px4Lite_LoRaTxDrained();
  if (t->configuring) {
    if (s->radio.request_id != s_trial.request_id || (uint32_t)(now - s_trial.started_ms) >= 10000U) {
      TestFail(t);
    } else if (!s->radio.busy) {
      if (!TestRadioMatches(&s->radio, (uint8_t)!s_trial.restore, t->profile)) { TestFail(t); return; }
      s_trial.channel = s->radio.channel;
      t->configuring = 0U;
      t->verified = (uint8_t)!s_trial.restore;
      t->mode = s_trial.restore ? PX4LITE_LAB_MODE_NORMAL : PX4LITE_LAB_MODE_TEST;
    }
    return;
  }
  if (t->mode != PX4LITE_LAB_MODE_TEST) { return; }
  if (!t->verified || !TestRadioMatches(&s->radio, 1U, t->profile) ||
      s->radio.channel != s_trial.channel || s->address.busy) { TestFail(t); return; }
  if (s_trial.in_flight && !t->draining) {
    s_trial.in_flight = 0U;
    if (s_trial.idle_before == s->radio.module_idle) { TestFail(t); return; }
  }
  if (!r || r->operation != PX4LITE_LAB_TEST_START || t->running || t->draining) { return; }
  if (r->profile != t->profile || !TestValid(r, s->radio.air_bps)) { TestFail(t); return; }
  t->target = r->target; t->length = r->length; t->count = r->count; t->interval_ms = r->interval_ms;
  if (++t->round_id == 0U) { t->round_id = 1U; }
  t->queued = 0U; t->errors = 0U;
  t->running = 1U;
  s_trial.next_ms = now;
}

/** @brief 不抢占在途帧，不补发逾期周期。queued只表示本地驱动接受。 */
Px4Lite_Result_t Px4Lite_LoraTestTx(Px4Lite_LabSnapshot_t *s, uint32_t now)
{
  Px4Lite_LabTest_t *t = &s->test;
  Px4Lite_Result_t result;
  if (t->mode != PX4LITE_LAB_MODE_TEST || !t->running || t->draining || t->configuring ||
      (int32_t)(now - s_trial.next_ms) < 0) { return PX4LITE_IDLE; }
  if (!t->verified || !TestRadioMatches(&s->radio, 1U, t->profile) ||
      s->radio.channel != s_trial.channel) { TestFail(t); return PX4LITE_IDLE; }
  result = Px4Lite_MavlinkSendLabTest(t->target, s_trial.channel, t->length, t->round_id, t->queued + 1U, now);
  if (result == PX4LITE_BUSY) { return result; }
  if (result != PX4LITE_OK) { TestFail(t); return result; }
  s_trial.idle_before = s->radio.module_idle;
  s_trial.in_flight = 1U;
  t->draining = 1U;
  ++t->queued;
  if (t->count && t->queued >= t->count) { t->running = 0U; }
  s_trial.next_ms = now + t->interval_ms;
  return PX4LITE_OK;
}
