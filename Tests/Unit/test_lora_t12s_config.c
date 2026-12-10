/** @brief 用真实配置与收发状态机验证 T12S 的六字节协议、课堂预设和发送门控。 */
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

static uint32_t clock_ms = 1000U, transfers, reads, saves, temporary_writes, data_frames;
static uint8_t mode, write_echo, ignore_write, drop_read, bad_header;
static uint8_t active[5], saved[5], rx[16], rx_size;
static void (*receive_air_packet)(const uint8_t *,uint16_t);

uint32_t BSP_Time_GetTickMs(void) { return clock_ms; }
int32_t BSP_LoRa_Init(void) { return 0; }
void BSP_LoRa_SetMode(uint8_t value) { mode = value; }
uint8_t BSP_LoRa_IsReady(void) { return 1U; }
uint8_t BSP_LoRa_IsBusy(void) { return 0U; }
uint8_t BSP_LoRa_ProbeAuxPresent(void) { return 1U; }
uint32_t BSP_LoRa_GetUartBaud(void) { return 9600U; }
uint8_t BSP_LoRa_IsTxBusy(void) { return 0U; }
void BSP_LoRa_AbortTx(void) {}
uint32_t BSP_LoRa_GetTxCompleteCount(void) { return transfers; }
uint32_t BSP_LoRa_GetUartErrorCount(void) { return 0U; }
uint8_t BSP_LoRa_ConsumeRecoverRxRequest(void) { return 0U; }
void BSP_LoRa_RecoverRx(void) {}
uint32_t BSP_LoRa_GetRxOverflowCount(void) { return 0U; }
void BSP_LoRa_ResetRxBoundary(void) { rx_size = 0U; }
uint16_t BSP_LoRa_GetRxCount(void) { return rx_size; }
uint16_t BSP_LoRa_GetRxData(uint8_t *dst,uint16_t limit)
{
  uint16_t count = rx_size < limit ? rx_size : limit;
  memcpy(dst,rx,count);
  rx_size -= (uint8_t)count;
  memmove(rx,rx+count,rx_size);
  return count;
}

int32_t BSP_LoRa_StartSend(const uint8_t *src,uint16_t len)
{
  assert(!rx_size);
  transfers++;
  if (mode == 0U) {
    data_frames++;
    if (receive_air_packet) { receive_air_packet(src,len); }
    return 0;
  }
  assert(mode == 3U);
  if (len == 3U) {
    assert(src[0] == 0xC1U && src[1] == 0xC1U && src[2] == 0xC1U);
    reads++;
    if (!drop_read) {
      rx[0] = bad_header ? 0xC1U : 0xC0U;
      memcpy(rx + 1U,active,sizeof(active));
      rx_size = 6U;
    }
  } else {
    assert(len == 6U && (src[0] == 0xC0U || src[0] == 0xC2U));
    if (src[0] == 0xC0U) { saves++; } else { temporary_writes++; }
    if (!ignore_write) {
      memcpy(active,src + 1U,sizeof(active));
      if (src[0] == 0xC0U) { memcpy(saved,active,sizeof(saved)); }
    }
    if (write_echo) {
      memcpy(rx,src,len);
      rx_size=(uint8_t)len;
    }
  }
  return 0;
}

static Lora_ConfigSnapshot_t Finish(void)
{
  unsigned int steps = 0U;
  Lora_ConfigSnapshot_t snapshot;
  while (Lora_E22_ConfigBusy()) {
    assert(++steps <= 310U && !Lora_E22_ConfigReady());
    clock_ms += 10U;
    (void)Lora_E22_Service(clock_ms);
  }
  Lora_E22_CopyConfig(&snapshot);
  assert(!snapshot.busy && mode == 0U && !rx_size);
  return snapshot;
}

static Lora_ConfigSnapshot_t Boot(const uint8_t *raw)
{
  memcpy(saved,raw,sizeof(saved));
  memcpy(active,saved,sizeof(active));
  assert(Lora_E22_Init() == LORA_RESULT_OK);
  return Finish();
}

static void AcceptFrame(const uint8_t *frame,uint16_t len)
{
  uint32_t before = data_frames;
  unsigned int steps = 0U;
  assert(Lora_E22_Send(frame,len) == LORA_RESULT_OK);
  do {
    assert(++steps <= 200U);
    clock_ms += 10U;
    (void)Lora_E22_Service(clock_ms);
  } while (!Lora_E22_IsTxIdle());
  assert(data_frames == before + 1U);
}

int main(void)
{
  const uint8_t factory[5] = {0U,0U,0x13U,0x18U,0x04U};
  const uint8_t other[5] = {0x12U,0x34U,0x53U,2U,0xACU};
  const uint8_t expected[5] = {0U,0U,0x17U,2U,0x27U};
  uint8_t frame[131] = {0xFDU}, addressed[131] = {0U,1U,5U,0xFDU};
  Lora_ConfigSnapshot_t state = Boot(factory);
  assert(state.channel_known && !state.ready && state.channel == 24U && state.center_khz == 2424000UL);
  assert(state.uart_baud == 9600U && state.air_bps == 10000U && state.tx_power_dbm == 12U);
  assert(state.packet_bytes == 0U && !Lora_E22_ConfigReady());
  assert(Lora_E22_Send(frame,32U) == LORA_RESULT_BUSY && saves == 0U && reads == 1U);

  state = Boot(other);
  assert(state.radio_address == 0x1234U && state.uart_format == 1U && state.fixed_transmission && state.lbt_enabled);
  assert(saves == 0U && Lora_E22_ConfigRequest(23U,clock_ms) < 0);
  assert(Lora_E22_ConfigRequest(2U,clock_ms) == 0);
  state = Finish();
  assert(!memcmp(saved,expected,5U) && state.completed_write && Lora_E22_ConfigReady());
  assert(saves == 1U && reads == 4U && state.center_khz == 2410000UL);
  assert(state.uart_baud == 9600U && !state.uart_format && state.air_bps == 2000000UL);
  assert(state.tx_power_dbm == 4U && state.radio_address == 0U && !state.fixed_transmission && !state.lbt_enabled);
  /* 重复 Apply 应只读；切换信道后复核全帧。 */
  assert(Lora_E22_ConfigRequest(2U,clock_ms) == 0);
  state = Finish();
  assert(state.ready && saves == 1U && reads == 5U);
  write_echo = 1U;
  assert(Lora_E22_ConfigRequest(5U,clock_ms) == 0);
  state = Finish();
  assert(state.ready && state.channel == 5U && state.center_khz == 2425000UL && saved[4] == 0x27U);
  assert(saves == 2U && reads == 7U);
  assert(Lora_E22_Send(frame,122U) == LORA_RESULT_INVALID_PARAM);
  AcceptFrame(frame,121U);
  assert(Lora_E22_Send(addressed,35U) == LORA_RESULT_INVALID_PARAM);

  assert(Lora_E22_ConfigTestProfile(1U,2U,clock_ms) < 0);
  assert(Lora_E22_ConfigTestProfile(1U,0U,clock_ms) == 0);
  state = Finish();
  assert(state.fixed_verified && active[4] == 0xA7U && saved[4] == 0x27U && temporary_writes == 1U);
  assert(Lora_E22_Send(frame,32U) == LORA_RESULT_INVALID_PARAM);
  assert(Lora_E22_Send(addressed,131U) == LORA_RESULT_INVALID_PARAM);
  addressed[2] = 8U;
  assert(Lora_E22_Send(addressed,99U) == LORA_RESULT_INVALID_PARAM);
  addressed[2] = 5U;
  AcceptFrame(addressed,99U);
  assert(Lora_E22_ConfigTestProfile(0U,0U,clock_ms) == 0);
  state = Finish();
  assert(state.ready && !state.fixed_verified && active[4] == saved[4] && temporary_writes == 2U);

  /* 一帧正确的写回显不能替代重新读取实际参数。 */
  ignore_write = 1U;
  assert(Lora_E22_ConfigRequest(8U,clock_ms) == 0);
  state = Finish();
  assert(state.result == LORA_CFG_VERIFY && state.channel == 5U && !Lora_E22_ConfigReady());
  ignore_write = 0U;
  bad_header = 1U;
  assert(Lora_E22_ConfigRequest(8U,clock_ms) == 0);
  state = Finish();
  assert(!state.channel_known && state.result == LORA_CFG_VERIFY && saves == 3U);
  bad_header = 0U;
  drop_read = 1U;
  state = Boot(expected);
  assert(!state.channel_known && !state.ready && saves == 3U && data_frames == 2U);
  assert(Lora_E22_ConfigRequest(5U,clock_ms) < 0);
  drop_read = 0U;
  {
    const uint8_t dbm[4] = {12U,10U,7U,4U};
    uint8_t raw[5], code;
    memcpy(raw,expected,sizeof(raw));
    for (code = 0U; code < 4U; ++code) {
      raw[4] = (uint8_t)(0x24U | code);
      state = Boot(raw);
      assert(state.ready && state.channel_known && state.tx_power_dbm == dbm[code]);
      assert(Lora_E22_ConfigReady() == (code == 3U));
      if (code != 3U) { assert(Lora_E22_Send(frame,32U) == LORA_RESULT_BUSY); }
    }
    assert(saves == 3U && data_frames == 2U);
  }
  puts("T12S PASS: boot read / explicit factory provisioning / independent verify / addressed and transparent frames");
  return 0;
}
