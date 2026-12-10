/**
 * @file test_lora_classroom_integration.c
 * @brief 串联课堂请求、定点试验、真实 MAVLink 编码和 E22 配置收发。
 * @details 复用内存寄存器和 BSP 回放。普通调度器仅模拟一帧待发心跳，不访问硬件。
 */
#define main DriverOnlyRegression
#include "test_lora_special_config.c"
#undef main

/* 驱动和 Framework 原本是独立编译单元，隔离各自的快照变量。 */
#define s_state lab_state
#define s_published lab_published
#include "../../Framework/Src/px4lite_lora_lab.c"
#undef s_published
#undef s_state
#include "../../Framework/Src/px4lite_lora_test.c"

/* 仅替换普通业务调度和传感器取数，专项 TUNNEL 保留真实生产编码器。 */
#define Px4Lite_MavlinkTxRun UnusedNormalScheduler
#define Px4Lite_MavlinkLabDataReady UnusedDataCheck
#include "../../Framework/Src/px4lite_mavlink_tx.c"
#undef Px4Lite_MavlinkLabDataReady
#undef Px4Lite_MavlinkTxRun

static Px4Lite_LabSnapshot_t view;
static uint32_t normal_calls,heartbeats,submitted,last_round,last_sequence;
static uint8_t heartbeat_due;

/** @brief 仿照平台适配层逐字段转换，不将不同层的结构体强制转型。 */
void Px4Lite_LoRaCopyConfig(Px4Lite_LoRaConfig_t *out)
{
  Lora_ConfigSnapshot_t value;
  Lora_E22_CopyConfig(&value);
  memset(out,0,sizeof(*out));
  out->generation=value.generation; out->request_id=value.request_id;
  out->completed_request_id=value.completed_request_id; out->completed_result=(uint8_t)value.completed_result;
  out->completed_write=value.completed_write; out->completed_channel=value.completed_channel;
  out->busy=value.busy; out->ready=value.ready; out->result=(uint8_t)value.result;
  out->channel_known=value.channel_known; out->channel=value.channel;
  out->radio_address=value.radio_address; out->net_id=value.net_id; out->center_khz=value.center_khz;
  out->uart_baud=value.uart_baud; out->uart_format=value.uart_format; out->air_bps=value.air_bps;
  out->packet_bytes=value.packet_bytes; out->tx_power_dbm=value.tx_power_dbm;
  out->fixed_transmission=value.fixed_transmission; out->fixed_verified=value.fixed_verified;
  out->lbt_enabled=value.lbt_enabled; out->test_profile=value.test_profile;
  Lora_E22_CopyTxFacts(&out->uart_done,&out->module_idle);
}

uint8_t Px4Lite_LoRaIsPresent(void) { return Lora_E22_IsPresent(); }
uint8_t Px4Lite_LoRaIsTxIdle(void) { return Lora_E22_IsTxIdle(); }
uint8_t Px4Lite_LoRaTxDrained(void) { return Lora_E22_TxDrained(); }
void Px4Lite_LoRaCancelPendingTx(void) { Lora_E22_CancelPendingTx(); }
Px4Lite_Result_t Px4Lite_LoRaTestProfile(uint8_t fixed,uint8_t profile,uint32_t now)
{
  int32_t result=Lora_E22_ConfigTestProfile(fixed,profile,now);
  return result==0 ? PX4LITE_OK : (result==1 ? PX4LITE_BUSY : PX4LITE_NOT_READY);
}
void Px4Lite_LoRaGetDebugInfo(Px4Lite_CommDebugInfo_t *out) { memset(out,0,sizeof(*out)); }
void Px4Lite_CommConfigRun(uint32_t now) { (void)now; }
void Px4Lite_CommConfigCopy(Px4Lite_CommConfigSnapshot_t *out) { memset(out,0,sizeof(*out)); }
Px4Lite_Result_t Px4Lite_CommConfigRequest(uint8_t node,uint32_t now)
{ (void)node; (void)now; assert(0); return PX4LITE_NOT_READY; }
Px4Lite_Result_t Px4Lite_LoRaApplyChannel(uint8_t channel,uint32_t now)
{ (void)channel; (void)now; assert(0); return PX4LITE_NOT_READY; }
void Px4Lite_LocalMsgLogEvent(uint16_t id,uint32_t now,uint16_t fault,uint8_t source,uint8_t active)
{ (void)id; (void)now; (void)fault; (void)source; (void)active; }
Px4Lite_Result_t Px4Lite_MavlinkLabDataReady(uint8_t data,uint32_t now)
{ (void)data; (void)now; return PX4LITE_NOT_READY; }
uint8_t Px4Lite_IdentityGetMavlinkSystemId(void) { return 42U; }

/** @brief 让普通心跳始终有机会被调度，核实静默与专项隔离发生在调度之前。 */
Px4Lite_Result_t Px4Lite_MavlinkTxRun(uint32_t now)
{
  mavlink_message_t hb;
  uint8_t wire[MAVLINK_MAX_PACKET_LEN];
  uint16_t size;
  assert(now==now_ms);
  normal_calls++;
  if(!heartbeat_due || !Lora_E22_IsTxIdle()) { return PX4LITE_IDLE; }
  mavlink_msg_heartbeat_pack_chan(42U,191U,MAVLINK_COMM_0,&hb,2U,8U,0U,0U,4U);
  size=mavlink_msg_to_send_buffer(wire,&hb);
  assert(Lora_E22_Send(wire,size)==LORA_RESULT_OK);
  heartbeat_due=0U; heartbeats++;
  return PX4LITE_OK;
}

static uint32_t U32(const uint8_t *p)
{ return p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24); }

/** @brief 逐字节复核真实定点包的前缀、CRC 和轮号，再提交同一帧给真实异步驱动。 */
Px4Lite_Result_t Px4Lite_LoRaSend(const uint8_t *data,uint16_t length)
{
  mavlink_message_t message,parser={0};
  mavlink_status_t status={0},decoded;
  mavlink_tunnel_t tunnel;
  uint16_t i;
  assert(length==99U && data[0]==0U && data[1]==2U && data[2]==26U);
  for(i=3U;i<length;i++) {
    uint8_t result=mavlink_frame_char_buffer(&parser,&status,data[i],&message,&decoded);
    assert(result==(i+1U==length?MAVLINK_FRAMING_OK:MAVLINK_FRAMING_INCOMPLETE));
  }
  assert(message.msgid==MAVLINK_MSG_ID_TUNNEL && message.sysid==42U);
  mavlink_msg_tunnel_decode(&message,&tunnel);
  assert(tunnel.payload_type==0x8050U && tunnel.payload[1]==2U && tunnel.payload[14]==96U);
  assert(U32(tunnel.payload+10U)==now_ms);
  last_round=U32(tunnel.payload+2U); last_sequence=U32(tunnel.payload+6U);
  assert(Lora_E22_Send(data,length)==LORA_RESULT_OK);
  submitted++;
  return PX4LITE_OK;
}

/** @brief 以和 CommTask 相同的先后顺序推进，禁止跨过待 AUX 帧的撤销窗口。 */
static void Cycle(void)
{
  Lora_Result_t result;
  now_ms+=10U;
  Px4Lite_LoraLabBeforeService();
  result=Lora_E22_Service(now_ms);
  assert(result==LORA_RESULT_OK || result==LORA_RESULT_BUSY);
  Px4Lite_LoraLabRun(now_ms);
  (void)Px4Lite_LoraLabDispatch(now_ms);
  Px4Lite_LoraLabCopy(&view);
}

static Px4Lite_Result_t Request(Px4Lite_LabOperation_t operation,uint8_t profile)
{
  Px4Lite_LabRequest_t request={0};
  request.operation=operation; request.profile=profile; request.target=2U;
  request.length=96U; request.count=10U; request.interval_ms=2000U;
  return Px4Lite_LoraLabRequest(&request);
}

/** @brief 配置期间监视各层的异步序号、静默状态和底层寄存器事务。 */
static void Configure(Px4Lite_LabOperation_t op,uint8_t profile)
{
  uint32_t old_id=view.radio.request_id,started=now_ms;
  assert(Request(op,profile)==PX4LITE_OK);
  Cycle();
  assert(view.test.configuring && view.radio.busy && view.radio.request_id==old_id+1U);
  while(view.test.configuring) {
    assert(view.test.mode==PX4LITE_LAB_MODE_SILENT && !view.test.verified);
    assert(now_ms-started<10000U);
    Cycle();
  }
  assert(!view.radio.busy && view.radio.completed_request_id==old_id+1U);
  if(view.test.failed) {
    assert(!view.test.verified && view.test.mode==PX4LITE_LAB_MODE_SILENT);
  } else if(op==PX4LITE_LAB_TEST_APPLY) {
    assert(view.test.verified && view.test.mode==PX4LITE_LAB_MODE_TEST);
    assert(view.radio.fixed_verified && view.radio.test_profile==profile);
    assert(view.radio.completed_result==LORA_CFG_READY);
  } else {
    assert(!view.radio.fixed_transmission && view.test.mode==PX4LITE_LAB_MODE_NORMAL);
  }
}

/** @brief 完整十帧试验每 2 秒仅提交一帧；最后一次提交和模块收尾分开观察。 */
static void FullRound(void)
{
  uint32_t calls=normal_calls,sent=frames,first_ms;
  unsigned int i;
  heartbeat_due=1U;
  Configure(PX4LITE_LAB_TEST_APPLY,PX4LITE_LAB_BASELINE);
  assert(writes==1U && reads==3U && view.test.verified);
  assert(Request(PX4LITE_LAB_SEND,0U)==PX4LITE_NOT_READY);
  assert(Request(PX4LITE_LAB_TEST_START,PX4LITE_LAB_BASELINE)==PX4LITE_OK);
  first_ms=now_ms+10U;
  for(i=0U;i<=1800U;i++) {
    Cycle();
    assert(view.test.round_id==1U && last_round==1U);
    assert(view.test.queued==1U+i/200U && last_sequence==view.test.queued);
    assert(frames==sent+view.test.queued && normal_calls==calls);
  }
  assert(now_ms-first_ms==18000U && submitted==10U && !view.test.running && view.test.draining);
  for(i=0U;i<250U;i++) { Cycle(); }
  assert(!view.test.draining && !view.test.failed && view.radio.module_idle==10U);
  assert(frames==sent+10U && heartbeat_due && normal_calls==calls);
}

static void CheckChangeAndSilence(void)
{
  uint32_t calls=normal_calls,sent=frames,w,r;
  unsigned int i;
  Configure(PX4LITE_LAB_TEST_APPLY,PX4LITE_LAB_LBT);
  assert(view.radio.lbt_enabled);
  w=writes; r=reads;
  Configure(PX4LITE_LAB_TEST_APPLY,PX4LITE_LAB_AIR_4800);
  assert(writes==w+2U && reads==r+3U && view.radio.air_bps==4800U);
  assert(history[w][3]==0x64U && history[w][6]==0x4DU && history[w+1U][3]==0x63U);
  assert(Request(PX4LITE_LAB_TEST_START,PX4LITE_LAB_AIR_4800)==PX4LITE_OK);
  aux_low=1U; Cycle();
  assert(view.test.round_id==2U && last_round==2U && last_sequence==1U);
  assert(view.test.draining && frames==sent && submitted==11U && !Lora_E22_TxDrained());
  assert(Request(PX4LITE_LAB_SILENT,0U)==PX4LITE_OK);
  aux_low=0U; Cycle(); /* 若 BeforeService 顺序错误，驱动会在这一拍把旧帧交给 DMA。 */
  assert(view.test.mode==PX4LITE_LAB_MODE_SILENT && !view.test.running && !view.test.draining);
  for(i=0U;i<250U;i++) { Cycle(); }
  assert(frames==sent && Lora_E22_TxDrained() && normal_calls==calls && heartbeat_due);
  Configure(PX4LITE_LAB_NORMAL,0U);
  assert(heartbeats==1U && frames==sent+1U && !heartbeat_due && normal_calls==calls+1U);
  assert(!view.radio.fixed_verified && view.radio.air_bps==9600U && view.radio.packet_bytes==240U);
}

static void CheckInterlock(void)
{
  uint32_t sent=frames,w=writes,calls=normal_calls;
  heartbeat_due=1U;
  reg[4]=(uint8_t)((reg[4]&0xFCU)|2U);
  Configure(PX4LITE_LAB_TEST_APPLY,PX4LITE_LAB_PACKET_64);
  assert(view.test.failed && view.radio.tx_power_dbm==24U && !Lora_E22_ConfigReady());
  assert(Request(PX4LITE_LAB_TEST_START,PX4LITE_LAB_PACKET_64)==PX4LITE_NOT_READY);
  assert(writes==w && frames==sent);
  reg[4]|=3U; wrong_read=1U;
  Configure(PX4LITE_LAB_TEST_APPLY,PX4LITE_LAB_PACKET_64);
  assert(view.test.failed && view.radio.completed_result==LORA_CFG_VERIFY);
  assert(writes==w+1U && frames==sent && normal_calls==calls && heartbeat_due);
  Configure(PX4LITE_LAB_TEST_APPLY,PX4LITE_LAB_PACKET_64);
  assert(view.test.verified && !view.test.running && view.radio.packet_bytes==64U);
  assert(frames==sent && normal_calls==calls && submitted==11U);
}

int main(void)
{
  assert(Lora_E22_Init()==LORA_RESULT_OK);
  Px4Lite_MavlinkSetTxEnabled(1U);
  Px4Lite_LoraLabInit(now_ms);
  do { Cycle(); assert(now_ms<2000U); } while(view.radio.busy);
  assert(view.radio.ready && !view.radio.fixed_transmission && reads==1U);
  FullRound();
  CheckChangeAndSilence();
  CheckInterlock();
  puts("LoRa classroom PASS: request -> config -> real TUNNEL -> E22 / 10 frames / AUX cancel / silent / restore / power");
  return 0;
}
