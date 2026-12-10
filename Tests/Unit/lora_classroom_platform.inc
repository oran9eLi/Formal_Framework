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
{
  int32_t result=Lora_E22_ConfigRequest(channel,now);
  return result==0 ? PX4LITE_OK : (result==1 ? PX4LITE_BUSY : PX4LITE_NOT_READY);
}
void Px4Lite_LocalMsgLogEvent(uint16_t id,uint32_t now,uint16_t fault,uint8_t source,uint8_t active)
{ (void)id; (void)now; (void)fault; (void)source; (void)active; }
Px4Lite_Result_t Px4Lite_MavlinkLabDataReady(uint8_t data,uint32_t now)
{ (void)data; (void)now; return PX4LITE_NOT_READY; }
uint8_t Px4Lite_IdentityGetMavlinkSystemId(void) { return 42U; }
