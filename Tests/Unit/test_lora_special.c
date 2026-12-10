/**
 * @file test_lora_special.c
 * @brief 通过生产实验请求和派发入口回放静默、事务号竞争、断流和周期回绕。
 */
#define TEST_LORA_SPECIAL 1
#define main TestLegacyLab
#include "test_lora_lab_limit.c"
#undef main

static uint32_t normal_calls, submissions, cancellations, pending_id, last_time;
static uint8_t tx_drained=1U, profile_fixed, desired, busy_once;
static Px4Lite_LabRequest_t choice;
static const uint8_t classroom_channels[] = {PX4LITE_LAB_CHANNELS};

void Px4Lite_LoRaCancelPendingTx(void) { cancellations++; }
uint8_t Px4Lite_LoRaTxDrained(void) { return tx_drained; }
Px4Lite_Result_t Px4Lite_MavlinkTxRun(uint32_t now)
{ (void)now; ++normal_calls; return PX4LITE_OK; }
Px4Lite_Result_t Px4Lite_LoRaTestProfile(uint8_t fixed, uint8_t profile, uint32_t now)
{
  (void)now;
  assert(!radio.busy);
  radio.ready=0U; radio.busy=1U; radio.fixed_verified=0U; radio.result=1U;
  profile_fixed=fixed; desired=profile; pending_id=++radio.request_id;
  return PX4LITE_OK;
}
/** @brief 验证目标、实际信道、轮号和从1开始的组内编号。 */
Px4Lite_Result_t Px4Lite_MavlinkSendLabTest(uint16_t target,uint8_t channel,uint16_t len,
    uint32_t round,uint32_t seq,uint32_t now)
{
  assert(target==choice.target && len==choice.length && channel==classroom_channels[2] && seq==s_state.test.queued+1U);
  assert(round==s_state.test.round_id && round!=0U && tx_drained && radio.fixed_verified);
  if(busy_once) { busy_once=0U; return PX4LITE_BUSY; }
  ++submissions; last_time=now; tx_drained=0U; return PX4LITE_OK;
}
static void Complete(void)
{
  radio.busy=0U; radio.ready=1U; radio.result=radio.completed_result=2U;
  radio.completed_request_id=pending_id;
  radio.fixed_verified=radio.fixed_transmission=profile_fixed;
  radio.test_profile=desired; radio.lbt_enabled=(desired==1U);
#if LORA_RADIO_T12S
  assert(desired==PX4LITE_LAB_BASELINE);
  radio.air_bps=LORA_T12S_AIR_BPS;
#else
  radio.air_bps=desired==2U?4800U:9600U; radio.packet_bytes=desired==3U?64U:240U;
#endif
}
static void ResetTrial(void)
{
  Begin(1U,LORA_TX_MAX_DBM);
  normal_calls=submissions=cancellations=0U;
  tx_drained=1U; profile_fixed=desired=busy_once=0U;
  radio.channel=classroom_channels[2]; radio.uart_baud=9600U;
#if LORA_RADIO_T12S
  radio.air_bps=LORA_T12S_AIR_BPS;
#else
  radio.air_bps=9600U; radio.packet_bytes=240U;
#endif
  memset(&choice,0,sizeof(choice)); choice.target=2U; choice.length=96U;
  choice.count=10U; choice.interval_ms=2000U;
}
static Px4Lite_Result_t Request(Px4Lite_LabOperation_t op)
{ choice.operation=op; return Px4Lite_LoraLabRequest(&choice); }
static void Cycle(uint32_t now)
{
  Px4Lite_LoraLabBeforeService(); Px4Lite_LoraLabRun(now); (void)Px4Lite_LoraLabDispatch(now);
}
/** @brief 完成一轮真实请求和模拟硬件回读，期间不得穿插普通广播。 */
static void ApplyTrial(uint8_t profile, uint32_t now)
{
  choice.profile=profile;
  assert(Request(PX4LITE_LAB_TEST_APPLY)==PX4LITE_OK);
  assert(Request(PX4LITE_LAB_EDIT)==PX4LITE_BUSY);
  Cycle(now); assert(s_state.test.configuring && !s_state.test.verified);
  assert(Request(PX4LITE_LAB_TEST_START)==PX4LITE_NOT_READY);
  Complete(); Cycle(now+10U);
  assert(s_state.test.verified && s_state.test.mode==PX4LITE_LAB_MODE_TEST && !s_state.test.running);
}
/** @brief 忙时不计数，回绕和超期均不追发，停止后不得恢复普通广播。 */
static void TestTimingAndSilence(void)
{
  uint32_t start=UINT32_MAX-200U;
  ResetTrial(); Cycle(start-50U); assert(normal_calls==1U);
  assert(Submit(PX4LITE_LAB_START)==PX4LITE_OK); Cycle(start-40U); assert(s_state.running);
  ApplyTrial(0U,start-30U);
  assert(!s_state.running && !s_state.pending && normal_calls==2U);
  assert(Request(PX4LITE_LAB_TEST_START)==PX4LITE_OK);
  busy_once=1U; Cycle(start); assert(!submissions);
  Cycle(start+10U); assert(submissions==1U && s_state.test.draining);
  ++radio.module_idle; tx_drained=1U;
  Cycle(start+2009U); assert(submissions==1U);
  Cycle(start+2010U); assert(submissions==2U);
  ++radio.module_idle; tx_drained=1U;
  Cycle(start+10000U); assert(submissions==3U && last_time==start+10000U);
  ++radio.module_idle; tx_drained=1U; Cycle(start+10010U); assert(submissions==3U);
  assert(Request(PX4LITE_LAB_TEST_STOP)==PX4LITE_OK); Cycle(start+10020U);
  assert(!s_state.test.running && s_state.test.verified);
  assert(Request(PX4LITE_LAB_TEST_START)==PX4LITE_OK);
  assert(Request(PX4LITE_LAB_SILENT)==PX4LITE_OK);
  assert(Request(PX4LITE_LAB_STOP)==PX4LITE_OK); Cycle(start+10030U);
  assert(cancellations && s_state.test.mode==PX4LITE_LAB_MODE_SILENT && !s_state.test.verified);
  assert(Submit(PX4LITE_LAB_SEND)==PX4LITE_NOT_READY);
  Cycle(start+30000U); assert(normal_calls==2U && submissions==3U);
  assert(Request(PX4LITE_LAB_NORMAL)==PX4LITE_OK); Cycle(start+31000U);
  assert(!profile_fixed && s_state.test.configuring);
  assert(Request(PX4LITE_LAB_SILENT)==PX4LITE_OK); Complete(); Cycle(start+32000U);
  assert(normal_calls==2U && s_state.test.mode==PX4LITE_LAB_MODE_SILENT);
  assert(Request(PX4LITE_LAB_NORMAL)==PX4LITE_OK); Cycle(start+32010U);
  assert(normal_calls==3U && !s_state.running);
}
/** @brief 禁止伪造档位、目标、周期及比较条件；功率或硬件身份改变必须中断。 */
static void TestRejected(void)
{
  unsigned kind;
  for(kind=0;kind<10;kind++) {
#if LORA_RADIO_T12S
    ResetTrial(); ApplyTrial(PX4LITE_LAB_BASELINE,0U);
    if(kind==1U) { choice.interval_ms=250U; }
#else
    ResetTrial(); ApplyTrial(kind==1U?3U:2U,0U);
    if(kind==1U) { choice.interval_ms=1000U; }
#endif
    if(kind==0U) { choice.length=128U; }
    if(kind==2U) { choice.target=3U; }
    if(kind==3U) { choice.count=42U; }
    assert(Request(PX4LITE_LAB_TEST_START)==PX4LITE_OK);
    if(kind==4U) { radio.tx_power_dbm=24U; }
    if(kind==5U) { radio.channel_known=0U; }
    if(kind==6U) { radio.channel=classroom_channels[1]; }
    if(kind==7U) { radio.request_id++; }
    if(kind==8U) { radio.fixed_verified=0U; }
    if(kind==9U) { radio.air_bps=0U; }
    Cycle(20U); Cycle(5000U);
    assert(!submissions && !normal_calls && s_state.test.failed && !s_state.test.verified);
  }
#if LORA_RADIO_T12S
  ResetTrial();
  for(choice.profile=PX4LITE_LAB_LBT;choice.profile<=PX4LITE_LAB_PACKET_64;++choice.profile) {
    assert(Request(PX4LITE_LAB_TEST_APPLY)==PX4LITE_INVALID_PARAM);
  }
#endif
  ResetTrial(); ApplyTrial(0U,0U);
  assert(Request(PX4LITE_LAB_TEST_START)==PX4LITE_OK); Cycle(20U);
  tx_drained=1U; Cycle(40U); /* 无 module_idle 增量，不能将发送失败计为完成。 */
  assert(s_state.test.failed && s_state.test.errors==1U && !s_state.test.running);
}
/** @brief 独立读回必须归属本次事务；初始透明参数异常允许显式恢复。 */
static void TestRecovery(void)
{
  ResetTrial();
  assert(Request(PX4LITE_LAB_TEST_APPLY)==PX4LITE_OK); Cycle(10U);
  Complete(); --radio.completed_request_id; Cycle(100U);
  assert(!s_state.test.verified && s_state.test.failed && !normal_calls);
  ResetTrial(); assert(Request(PX4LITE_LAB_TEST_APPLY)==PX4LITE_OK); Cycle(UINT32_MAX-50U);
  Cycle(9948U); assert(s_state.test.configuring);
  Cycle(9949U); assert(s_state.test.failed && !s_state.test.configuring && !normal_calls);
  Complete(); Cycle(10000U); assert(!normal_calls && !s_state.test.verified);
  ResetTrial(); radio.ready=0U; radio.result=3U; radio.lbt_enabled=1U;
  assert(Request(PX4LITE_LAB_NORMAL)==PX4LITE_OK); Cycle(0U);
  assert(s_state.test.configuring && !profile_fixed && !normal_calls);
  Complete(); Cycle(10U); assert(normal_calls==1U && s_state.test.mode==PX4LITE_LAB_MODE_NORMAL);
}

static void TestSilentChannelRecovery(void)
{
  ResetTrial();
  choice.channel=classroom_channels[1];
  radio.air_bps=5000U; radio.ready=0U; radio.tx_power_dbm=12U;
  assert(Request(PX4LITE_LAB_TEST_APPLY)==PX4LITE_OK); Cycle(10U);
  assert(Request(PX4LITE_LAB_APPLY_CHANNEL)!=PX4LITE_OK);
  radio.busy=0U; radio.result=radio.completed_result=3U; radio.completed_request_id=pending_id;
  Cycle(20U);
  assert(s_state.test.mode==PX4LITE_LAB_MODE_SILENT && s_state.test.failed && !normal_calls);
  assert(Request(PX4LITE_LAB_SEND)==PX4LITE_NOT_READY);
  assert(Request(PX4LITE_LAB_RESTORE)==PX4LITE_NOT_READY);
#if LORA_RADIO_T12S
  radio.channel_known=0U; Cycle(25U);
  assert(Request(PX4LITE_LAB_APPLY_CHANNEL)==PX4LITE_NOT_READY);
  radio.channel_known=1U; Cycle(30U);
  assert(Request(PX4LITE_LAB_APPLY_CHANNEL)==PX4LITE_OK); Cycle(40U);
  assert(channel_calls==1U && requested_channel==choice.channel && !normal_calls);
  radio.busy=1U; Cycle(50U);
  assert(Request(PX4LITE_LAB_NORMAL)==PX4LITE_BUSY);
  radio.busy=0U; radio.ready=1U; radio.result=radio.completed_result=2U;
  radio.air_bps=LORA_T12S_AIR_BPS; radio.tx_power_dbm=LORA_T12S_TX_DBM;
  radio.channel=radio.completed_channel=choice.channel; radio.completed_write=1U;
  radio.completed_request_id=radio.request_id; Cycle(60U); Cycle(3000U);
  assert(!s_channel_waiting && s_state.test.mode==PX4LITE_LAB_MODE_SILENT && !normal_calls && !submissions);
  assert(Request(PX4LITE_LAB_NORMAL)==PX4LITE_OK); Cycle(3010U);
  assert(s_state.test.mode==PX4LITE_LAB_MODE_NORMAL && normal_calls==1U);
#else
  assert(Request(PX4LITE_LAB_APPLY_CHANNEL)==PX4LITE_NOT_READY);
#endif
}
int main(void)
{
  TestTimingAndSilence(); TestRejected(); TestRecovery(); TestSilentChannelRecovery();
  puts("LoRa special PASS: isolation, no catch-up, wrap, cancellation, stale transaction, power, recovery");
  return 0;
}
