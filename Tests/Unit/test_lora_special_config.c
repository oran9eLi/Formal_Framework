/**
 * @file test_lora_special_config.c
 * @brief 主机回放 E22 临时定点配置、模式隔离和发送时序。
 * @details 仅模拟 BSP 和模块寄存器，使用真实 Driver，不访问硬件或修改工程配置。
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define BSP_CRITICAL_H
typedef struct { int unused; } UART_HandleTypeDef;
static uint32_t BSP_Critical_Enter(void) { return 0U; }
static void BSP_Critical_Exit(uint32_t key) { (void)key; }
#include "../../Sensor/Src/lora_e22.c"
#include "../../Sensor/Src/lora_e22_config.c"

static uint32_t now_ms=1000U,tc,frames,reads,writes,aborts;
static uint8_t mode,aux_low,aux_missing,drop_read,wrong_ack,wrong_read;
static uint8_t response[10],available,reg[7]={0U,0U,0U,0x64U,0x0BU,26U,0x0DU};
static uint8_t history[64][7];
static uint8_t packet[131]={0U,1U,26U,0xFDU};

uint32_t BSP_Time_GetTickMs(void) { return now_ms; }
int32_t BSP_LoRa_Init(void) { return 0; }
void BSP_LoRa_SetMode(uint8_t value) { mode=value; }
uint8_t BSP_LoRa_IsReady(void) { return !aux_low; }
uint8_t BSP_LoRa_IsBusy(void) { return aux_low; }
uint8_t BSP_LoRa_ProbeAuxPresent(void) { return !aux_missing; }
uint32_t BSP_LoRa_GetUartBaud(void) { return 9600U; }
uint8_t BSP_LoRa_IsTxBusy(void) { return 0U; }
void BSP_LoRa_AbortTx(void) { aborts++; }
uint32_t BSP_LoRa_GetTxCompleteCount(void) { return tc; }
uint32_t BSP_LoRa_GetUartErrorCount(void) { return 0U; }
uint8_t BSP_LoRa_ConsumeRecoverRxRequest(void) { return 0U; }
void BSP_LoRa_RecoverRx(void) {}
uint32_t BSP_LoRa_GetRxOverflowCount(void) { return 0U; }
void BSP_LoRa_ResetRxBoundary(void) { available=0U; }
uint16_t BSP_LoRa_GetRxCount(void) { return available; }
uint16_t BSP_LoRa_GetRxData(uint8_t *dst,uint16_t limit)
{
  assert(limit==available);
  memcpy(dst,response,available); available=0U;
  return limit;
}

/** @brief 只认可 C1 七字节读取和 C2 临时写 REG0..3，独立模拟应答及真实寄存器。 */
int32_t BSP_LoRa_StartSend(const uint8_t *data,uint16_t len)
{
  assert(!aux_low && !available);
  tc++;
  if(mode==0U) { frames++; return 0; }
  assert(mode==2U);
  if(len==3U) {
    assert(data[0]==0xC1U && data[1]==0U && data[2]==7U);
    reads++;
    if(drop_read) { drop_read=0U; return 0; }
    memcpy(response,data,3U);
    memcpy(response+3U,reg,7U);
    available=10U;
  } else {
    assert(len==7U && data[0]==0xC2U && data[1]==3U && data[2]==4U);
    assert((data[3]&0xF8U)==(reg[3]&0xF8U) && (data[4]&0x3FU)==(reg[4]&0x3FU));
    assert(data[5]==reg[5] && (data[6]&0xAFU)==(reg[6]&0xAFU));
    memcpy(reg+3U,data+3U,4U);
    assert(writes<64U);
    memcpy(history[writes++],reg,7U);
    memcpy(response,data,len); response[0]=0xC1U; available=7U;
    if(wrong_ack) { response[6]^=0x10U; wrong_ack=0U; }
    if(wrong_read) { reg[4]^=0x08U; wrong_read=0U; } /* 回显正确，非目标位却变化。 */
  }
  return 0;
}

/** @brief 推进完整事务，每个阶段检查发送关闸和完成序号。 */
static Lora_ConfigSnapshot_t Finish(void)
{
  Lora_ConfigSnapshot_t cfg;
  uint32_t id,start=now_ms;
  Lora_E22_CopyConfig(&cfg); id=cfg.request_id;
  assert(cfg.busy);
  while(cfg.busy) {
    assert(now_ms-start<9600U);
    assert(!cfg.fixed_verified && !cfg.ready && !Lora_E22_ConfigReady());
    assert(cfg.request_id==id && cfg.completed_request_id!=id);
    assert(Lora_E22_Send(packet,sizeof(packet))==LORA_RESULT_BUSY);
    now_ms+=10U; (void)Lora_E22_Service(now_ms); Lora_E22_CopyConfig(&cfg);
  }
  assert(mode==0U && cfg.completed_request_id==id && cfg.completed_result==cfg.result);
  return cfg;
}

static Lora_ConfigSnapshot_t Boot(void)
{
  assert(Lora_E22_Init()==LORA_RESULT_OK);
  return Finish();
}

/** @brief 校验换组及恢复都只产生一个事务号，事务未完成不接受第二次切换。 */
static Lora_ConfigSnapshot_t Apply(uint8_t fixed,uint8_t profile)
{
  Lora_ConfigSnapshot_t before,after;
  Lora_E22_CopyConfig(&before);
  assert(Lora_E22_ConfigTestProfile(fixed,profile,now_ms)==0);
  assert(Lora_E22_ConfigTestProfile(fixed,profile,now_ms)==1);
  assert(Lora_E22_ConfigRequest(29U,now_ms)==1);
  after=Finish();
  assert(after.request_id==before.request_id+1U && !after.completed_write);
  return after;
}

static void ExpectProfile(uint8_t profile)
{
  uint32_t w=writes,r=reads;
  uint8_t via_base=(uint8_t)(profile!=0U && (reg[3]!=0x64U || (reg[4]&0xC0U)!=0U || (reg[6]&0x50U)!=0x40U));
  Lora_ConfigSnapshot_t cfg=Apply(1U,profile);
  assert(cfg.ready && cfg.fixed_verified && cfg.test_profile==profile && cfg.result==LORA_CFG_READY);
  assert(cfg.fixed_transmission && cfg.channel_known && cfg.channel==26U && cfg.tx_power_dbm==21U);
  assert(cfg.lbt_enabled==(profile==1U) && cfg.air_bps==(profile==2U?4800U:9600U));
  assert(cfg.packet_bytes==(profile==3U?64U:240U) && Lora_E22_ConfigReady());
  assert(writes==w+1U+via_base && reads==r+2U+via_base);
  if(via_base) {
    assert(history[w][3]==0x64U && (history[w][4]&0xC0U)==0U && history[w][6]==0x4DU);
  }
  assert(Lora_E22_ConfigRequest(23U,now_ms)<0);
}

static void Step(uint32_t elapsed)
{
  now_ms+=elapsed;
  assert(Lora_E22_Service(now_ms)==LORA_RESULT_OK);
}

/** @brief 覆盖三种地址、四种长度及非法头，撤销操作不得打断已入 DMA 的帧。 */
static void CheckFrames(void)
{
  uint8_t i;
  uint32_t sent=frames,cancelled=aborts;
  const uint8_t plain[]={0xFDU,0U};
  assert(Lora_E22_Send(plain,sizeof(plain))==LORA_RESULT_INVALID_PARAM);
  packet[1]=3U; assert(Lora_E22_Send(packet,35U)==LORA_RESULT_INVALID_PARAM);
  packet[1]=1U; packet[2]=23U; assert(Lora_E22_Send(packet,35U)==LORA_RESULT_INVALID_PARAM);
  packet[2]=26U; packet[3]=0xFEU; assert(Lora_E22_Send(packet,35U)==LORA_RESULT_INVALID_PARAM);
  packet[3]=0xFDU; assert(Lora_E22_Send(packet,36U)==LORA_RESULT_INVALID_PARAM);
  aux_low=1U;
  assert(Lora_E22_Send(packet,35U)==LORA_RESULT_OK && !Lora_E22_TxDrained());
  Lora_E22_CancelPendingTx(); aux_low=0U; Step(10U);
  assert(Lora_E22_TxDrained() && frames==sent);
  for(i=0U;i<4U;i++) {
    packet[0]=i==2U?0xFFU:0U; packet[1]=i==2U?0xFFU:(i==1U?2U:1U);
    assert(Lora_E22_Send(packet,(uint16_t)(35U+32U*i))==LORA_RESULT_OK);
    Lora_E22_CancelPendingTx();
    assert(!Lora_E22_TxDrained() && frames==sent+i+1U && aborts==cancelled);
    Step(10U); Step(20U);
    assert(Lora_E22_TxDrained() && !Lora_E22_IsTxIdle());
    Step(500U);
  }
}

/** @brief 慢速帧强制静默延长，LBT 的正常侦听不触发拔出或发送超时。 */
static void CheckTiming(void)
{
  uint32_t sent=frames,error;
  ExpectProfile(2U);
  assert(Lora_E22_Send(packet,131U)==LORA_RESULT_OK);
  Step(10U); Step(20U); Step(250U);
  assert(!Lora_E22_IsTxIdle());
  Step(175U); assert(Lora_E22_IsTxIdle());
  ExpectProfile(1U);
  error=aborts;
  aux_low=1U;
  assert(Lora_E22_Send(packet,131U)==LORA_RESULT_OK);
  Step(2000U); assert(!Lora_E22_TxDrained() && frames==sent+1U);
  aux_low=0U; Step(10U); aux_low=1U; Step(10U); Step(2000U);
  assert(!Lora_E22_TxDrained() && frames==sent+2U && aborts==error);
  aux_low=0U; Step(10U);
  assert(Lora_E22_TxDrained() && aborts==error);
  Step(300U);
}

/** @brief 硬件残留定点、写应答错误、独立读回不符、超时和退出失败均不能直接发射。 */
static void CheckFailures(void)
{
  uint32_t w;
  Lora_ConfigSnapshot_t cfg=Boot();
  assert(cfg.fixed_transmission && !cfg.fixed_verified && !Lora_E22_ConfigReady());
  ExpectProfile(0U);
  wrong_ack=1U; cfg=Apply(1U,1U);
  assert(cfg.result==LORA_CFG_VERIFY && !cfg.ready && !cfg.fixed_verified);
  Step(10U); assert(!Lora_E22_ConfigReady());
  wrong_read=1U; w=writes; cfg=Apply(1U,3U);
  assert(cfg.result==LORA_CFG_VERIFY && !cfg.ready && writes==w+1U);
  drop_read=1U; cfg=Apply(1U,0U);
  assert(cfg.result==LORA_CFG_TIMEOUT && !Lora_E22_ConfigReady());
  ExpectProfile(0U);
  w=writes; reg[4]=(uint8_t)(reg[4]&0xFCU); cfg=Apply(1U,2U);
  assert(cfg.tx_power_dbm==30U && !cfg.ready && !Lora_E22_ConfigReady() && writes==w);
  reg[4]|=3U; reg[5]=24U; cfg=Apply(1U,2U);
  assert(!cfg.ready && writes==w);
  reg[5]=26U; reg[1]=1U; cfg=Apply(1U,0U);
  assert(!cfg.ready && writes==w);
  reg[1]=0U; reg[2]=1U; cfg=Apply(1U,0U);
  assert(!cfg.ready && writes==w);
  reg[2]=0U; reg[3]=0x84U; cfg=Apply(1U,0U);
  assert(!cfg.ready && writes==w);
  reg[3]=0x64U;
  assert(Lora_E22_ConfigTestProfile(1U,0U,now_ms)==0);
  aux_missing=1U; cfg=Finish(); aux_missing=0U;
  assert(cfg.result==LORA_CFG_IO && !cfg.channel_known && !cfg.fixed_verified && !Lora_E22_ConfigReady());
  (void)Boot(); ExpectProfile(3U);
  cfg=Apply(0U,0U);
  assert(cfg.ready && !cfg.fixed_transmission && !cfg.fixed_verified && !cfg.lbt_enabled);
  assert(cfg.air_bps==9600U && cfg.packet_bytes==240U && cfg.channel==26U && cfg.tx_power_dbm==21U);
  assert(Lora_E22_Send(packet,131U)==LORA_RESULT_INVALID_PARAM && Lora_E22_IsTxIdle());
}

int main(void)
{
  Lora_ConfigSnapshot_t cfg=Boot();
  assert(cfg.ready && !cfg.fixed_verified && Lora_E22_TxDrained());
  assert(Lora_E22_ConfigTestProfile(1U,4U,now_ms)<0 && Lora_E22_ConfigTestProfile(2U,0U,now_ms)<0);
  assert(Lora_E22_Send(packet,sizeof(packet))==LORA_RESULT_INVALID_PARAM);
  ExpectProfile(0U); CheckFrames();
  ExpectProfile(1U); ExpectProfile(2U); ExpectProfile(3U);
  CheckTiming(); CheckFailures();
  puts("E22 special profiles PASS: C2/C1 verification, baseline, mode guard, power, LBT, timing, recovery");
  return 0;
}
