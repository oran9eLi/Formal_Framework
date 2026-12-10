/**
 * @file test_lora_tx_power.c
 * @brief 用真实 E22 配置和收发状态机验证 21 dBm 发送上限。
 * @details 仅替换 BSP；配置事务、普通帧和 AUX 等待共用同一模拟时钟及串口。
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

static uint32_t clock_ms = 1000U, tx_complete, normal_frames, reads, writes;
static uint8_t mode, aux_busy, no_reply;
static uint8_t registers[7] = {0U, 0U, 0U, 0x64U, 3U, 23U, 3U};
static uint8_t rx[MAVLINK_MAX_PACKET_LEN];
static uint16_t remaining;
static const uint8_t payload[] = {0xA5U, 0x5AU};

uint32_t BSP_Time_GetTickMs(void) { return clock_ms; }
int32_t BSP_LoRa_Init(void) { return 0; }
void BSP_LoRa_SetMode(uint8_t value) { mode = value; }
uint8_t BSP_LoRa_IsReady(void) { return !aux_busy; }
uint8_t BSP_LoRa_IsBusy(void) { return aux_busy; }
uint8_t BSP_LoRa_ProbeAuxPresent(void) { return 1U; }
uint32_t BSP_LoRa_GetUartBaud(void) { return 9600U; }
uint8_t BSP_LoRa_IsTxBusy(void) { return 0U; }
void BSP_LoRa_AbortTx(void) {}
uint32_t BSP_LoRa_GetTxCompleteCount(void) { return tx_complete; }
uint32_t BSP_LoRa_GetUartErrorCount(void) { return 0U; }
uint8_t BSP_LoRa_ConsumeRecoverRxRequest(void) { return 0U; }
void BSP_LoRa_RecoverRx(void) {}
uint32_t BSP_LoRa_GetRxOverflowCount(void) { return 0U; }
void BSP_LoRa_ResetRxBoundary(void) { remaining = 0U; }
uint16_t BSP_LoRa_GetRxCount(void) { return remaining; }
uint16_t BSP_LoRa_GetRxData(uint8_t *dst, uint16_t capacity)
{
  uint16_t n = remaining < capacity ? remaining : capacity;
  memcpy(dst, rx, n);
  remaining -= n;
  memmove(rx, rx + n, remaining);
  return n;
}

/** @brief 配置模式只允许读七个寄存器和单独写 CH，普通模式记录实际发出的帧。 */
int32_t BSP_LoRa_StartSend(const uint8_t *data, uint16_t len)
{
  assert(!aux_busy && !remaining);
  tx_complete++;
  if (mode == 0U) {
    assert(len == sizeof(payload) && !memcmp(data, payload, len));
    normal_frames++;
  } else {
    assert(mode == 2U);
    if (len == 3U) {
      assert(data[0] == 0xC1U && data[1] == 0U && data[2] == 7U);
      reads++;
      if (!no_reply) {
        memcpy(rx, data, 3U);
        memcpy(rx + 3U, registers, sizeof(registers));
        remaining = 10U;
      }
    } else {
      assert(len == 4U && data[0] == 0xC0U && data[1] == 5U && data[2] == 1U);
      writes++;
      registers[5] = data[3];
      memcpy(rx, data, 4U);
      rx[0] = 0xC1U;
      remaining = 4U;
    }
  }
  return 0;
}

static void AssertBlocked(void)
{
  uint32_t before = normal_frames;
  assert(!Lora_E22_ConfigReady() && !Lora_E22_IsTxIdle());
  assert(Lora_E22_Send(payload, sizeof(payload)) == LORA_RESULT_BUSY);
  assert(normal_frames == before);
}

/** @brief 按 CommTask 周期推进真实事务，返回已发布的最终读回。 */
static Lora_ConfigSnapshot_t FinishConfig(void)
{
  Lora_ConfigSnapshot_t snapshot;
  unsigned int steps = 0U;
  while (Lora_E22_ConfigBusy()) {
    assert(++steps <= 310U);
    AssertBlocked();
    clock_ms += 10U;
    (void)Lora_E22_Service(clock_ms);
  }
  Lora_E22_CopyConfig(&snapshot);
  assert(!snapshot.busy && mode == 0U && !remaining);
  return snapshot;
}

static Lora_ConfigSnapshot_t Boot(uint8_t reg1)
{
  Lora_ConfigSnapshot_t snapshot;
  registers[4] = reg1;
  registers[5] = 23U;
  assert(Lora_E22_Init() == LORA_RESULT_OK);
  Lora_E22_CopyConfig(&snapshot);
  assert(snapshot.busy && !snapshot.channel_known && !snapshot.ready);
  return FinishConfig();
}

/** @brief 禁发不阻止正常接收，也不将配置应答误作 MAVLink 数据。 */
static void CheckReceive(void)
{
  mavlink_message_t message;
  Lora_RxFrame_t frame;
  uint16_t len;
  assert(Lora_E22_CopyRxFrame(&frame) == LORA_RESULT_NO_DATA);
  mavlink_msg_heartbeat_pack_chan(42U, 191U, MAVLINK_COMM_1, &message, 2U, 8U, 0U, 0U, 4U);
  len = remaining = mavlink_msg_to_send_buffer(rx, &message);
  clock_ms += 10U;
  assert(Lora_E22_Service(clock_ms) == LORA_RESULT_OK && !remaining);
  assert(Lora_E22_CopyRxFrame(&frame) == LORA_RESULT_OK);
  assert(frame.msg_id == MAVLINK_MSG_ID_HEARTBEAT && frame.frame_len == len);
}

static void CheckPowerLevels(void)
{
  static const uint8_t dbm[] = {30U, 27U, 24U, 21U};
  uint8_t code;
  for (code = 0U; code < 4U; ++code) {
    uint32_t before = normal_frames, read_start = reads, write_start = writes;
    Lora_ConfigSnapshot_t snapshot = Boot(code);
    assert(snapshot.ready && snapshot.channel_known && snapshot.result == LORA_CFG_READY);
    assert(snapshot.tx_power_dbm == dbm[code] && snapshot.channel == 23U);
    assert(reads == read_start + 1U && writes == write_start);
    CheckReceive();
    if (code != 3U) { AssertBlocked(); }
    assert(Lora_E22_ConfigRequest(26U, clock_ms) == 0);
    snapshot = FinishConfig();
    assert(snapshot.ready && snapshot.channel_known && snapshot.channel == 26U);
    assert(snapshot.completed_write && snapshot.completed_result == LORA_CFG_READY);
    assert(snapshot.tx_power_dbm == dbm[code] && registers[4] == code);
    assert(reads == read_start + 3U && writes == write_start + 1U);
    assert(normal_frames == before);
    if (code == 3U) {
      assert(Lora_E22_ConfigReady() && Lora_E22_IsTxIdle());
      assert(Lora_E22_Send(payload, sizeof(payload)) == LORA_RESULT_OK);
      assert(normal_frames == before + 1U);
      clock_ms += 10U;
      assert(Lora_E22_Service(clock_ms) == LORA_RESULT_OK);
      clock_ms += 20U;
      assert(Lora_E22_Service(clock_ms) == LORA_RESULT_OK);
    } else { AssertBlocked(); }
  }
}

/** @brief 重新读回期间要撤销等待 AUX 的旧帧，恢复后不得补发。 */
static void CheckPendingFrame(void)
{
  uint32_t before = normal_frames;
  Lora_ConfigSnapshot_t snapshot = Boot(3U);
  assert(snapshot.ready && Lora_E22_ConfigReady());
  aux_busy = 1U;
  assert(Lora_E22_Send(payload, sizeof(payload)) == LORA_RESULT_OK);
  assert(normal_frames == before && !Lora_E22_IsTransportIdle());
  registers[4] = 2U;
  Lora_E22_ConfigInit(clock_ms);
  aux_busy = 0U;
  snapshot = FinishConfig();
  assert(snapshot.ready && snapshot.tx_power_dbm == 24U);
  assert(normal_frames == before && Lora_E22_IsTransportIdle());
  AssertBlocked();
  registers[4] = 3U;
  Lora_E22_ConfigInit(clock_ms);
  snapshot = FinishConfig();
  assert(snapshot.ready && Lora_E22_IsTxIdle());
  CheckReceive();
  assert(normal_frames == before);
  /* 相同等待过程没有发生配置变化时，AUX 恢复应只发一帧。 */
  aux_busy = 1U;
  assert(Lora_E22_Send(payload, sizeof(payload)) == LORA_RESULT_OK);
  assert(normal_frames == before);
  aux_busy = 0U;
  clock_ms += 10U;
  assert(Lora_E22_Service(clock_ms) == LORA_RESULT_OK && normal_frames == before + 1U);
  clock_ms += 10U;
  assert(Lora_E22_Service(clock_ms) == LORA_RESULT_OK);
  clock_ms += 20U;
  assert(Lora_E22_Service(clock_ms) == LORA_RESULT_OK && normal_frames == before + 1U);
}

static void CheckInvalidConfig(void)
{
  Lora_ConfigSnapshot_t snapshot;
  uint32_t before = normal_frames;
  Lora_E22_ConfigInvalidate();
  Lora_E22_CopyConfig(&snapshot);
  assert(!snapshot.channel_known && !snapshot.ready);
  AssertBlocked();
  no_reply = 1U;
  snapshot = Boot(3U);
  assert(!snapshot.channel_known && !snapshot.ready);
  AssertBlocked();
  no_reply = 0U;
  snapshot = Boot(0x43U); /* 21 dBm 但分包长度不符。 */
  assert(snapshot.channel_known && !snapshot.ready && snapshot.result == LORA_CFG_PROFILE);
  assert(snapshot.tx_power_dbm == 21U && Lora_E22_ConfigRequest(26U, clock_ms) < 0);
  AssertBlocked();
  registers[3] = 0x62U; /* 21 dBm 但空速不符。 */
  snapshot = Boot(3U);
  assert(snapshot.channel_known && !snapshot.ready && snapshot.result == LORA_CFG_PROFILE);
  AssertBlocked();
  assert(normal_frames == before);
}

int main(void)
{
  assert(!Lora_TxPowerAllowed(0U, 21U) && !Lora_TxPowerAllowed(1U, 0U));
  assert(Lora_TxPowerAllowed(1U, 20U) && Lora_TxPowerAllowed(1U, 21U));
  assert(!Lora_TxPowerAllowed(1U, 22U));
  AssertBlocked();
  CheckPowerLevels();
  CheckPendingFrame();
  CheckInvalidConfig();
  puts("LoRa TX power PASS: 21 dBm only / RX / channel verify / AUX recheck / invalid config");
  return 0;
}
