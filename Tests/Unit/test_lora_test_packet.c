/**
 * @file test_lora_test_packet.c
 * @brief 用真实 MAVLink2 编解码验证无线心跳、定点/广播测试帧、长度和禁发条件。
 * @details 只替换平台提交、空闲与本机身份，串口提交成功不代表无线接收成功。
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../../Framework/Src/px4lite_mavlink_tx.c"

static uint8_t s_wire[131]; /**< 最大 128 字节 MAVLink 帧及 3 字节 E22 前缀。 */
static uint16_t s_wire_length;
static unsigned s_submits;
static FILE *s_receiver_capture;
static uint8_t s_idle = 1U;
static Px4Lite_Result_t s_result = PX4LITE_OK;

/** @brief 本机系统号特意与 E22 的 A、B 地址不同。 */
uint8_t Px4Lite_IdentityGetMavlinkSystemId(void) { return 42U; }
/** @brief 模拟平台已汇总功率、配置与半双工空闲条件。 */
uint8_t Px4Lite_LoRaIsTxIdle(void) { return s_idle; }
Px4Lite_Result_t Px4Lite_RpiMavlinkSend(const uint8_t *data, uint16_t len)
{ (void)data; (void)len; assert(0); return PX4LITE_IO_ERROR; }
/** @brief 按真实发送口的复制语义记录整个 UART 输入，允许提交瞬间再次变忙。 */
Px4Lite_Result_t Px4Lite_LoRaSend(const uint8_t *data, uint16_t length)
{
  assert(data && length <= sizeof(s_wire));
  memcpy(s_wire, data, length);
  s_wire_length = length;
  ++s_submits;
  return s_result;
}

/** @brief 独立按小端读回非对齐字段，不复用生产写函数。 */
static uint32_t ReadU32(const uint8_t *p)
{
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/** @brief 从透明帧起点或定点前缀之后解码，整帧应恰在最后一个字节完成。 */
static uint8_t Decode(uint16_t start, mavlink_message_t *message)
{
  mavlink_message_t parser;
  mavlink_status_t state, result;
  uint16_t i;
  uint8_t framing = MAVLINK_FRAMING_INCOMPLETE;
  memset(&parser, 0, sizeof(parser));
  memset(&state, 0, sizeof(state));
  memset(&result, 0, sizeof(result));
  for (i = start; i < s_wire_length; ++i) {
    framing = mavlink_frame_char_buffer(&parser, &state, s_wire[i], message, &result);
    if (i + 1U < s_wire_length) { assert(framing == MAVLINK_FRAMING_INCOMPLETE); }
  }
  return framing;
}

static void CheckHeartbeat(void)
{
  mavlink_message_t message;
  mavlink_heartbeat_t heartbeat;
  unsigned before = s_submits;
  s_send_target = MAV_TX_TARGET_LORA;
  Px4Lite_MavlinkSetTxEnabled(1U);
  assert(MavTx_SendHeartbeat(2000U) == PX4LITE_OK);
  assert(s_submits == before + 1U && s_wire[0] == MAVLINK_STX && s_wire_length == 21U);
  assert(Decode(0U, &message) == MAVLINK_FRAMING_OK);
  assert(message.msgid == MAVLINK_MSG_ID_HEARTBEAT && message.sysid == 42U && message.compid == 191U);
  mavlink_msg_heartbeat_decode(&message, &heartbeat);
  assert(heartbeat.type == MAV_TYPE_ONBOARD_CONTROLLER && heartbeat.system_status == MAV_STATE_ACTIVE);
  s_wire[s_wire_length - 1U] ^= 1U;
  assert(Decode(0U, &message) == MAVLINK_FRAMING_BAD_CRC);
}

/** @brief 核验一次独立发送的无线地址和 MAVLink 内外各层长度、序号、时间及填充。 */
static void CheckFrame(uint16_t target, uint8_t channel, uint16_t length, uint32_t round_id,
                       uint32_t sequence, uint32_t now_ms)
{
  mavlink_message_t message;
  mavlink_tunnel_t tunnel;
  unsigned i, before = s_submits;
  mavlink_status_t *link = mavlink_get_channel_status(MAVLINK_COMM_0);
  uint8_t tx_seq = link->current_tx_seq;
  assert(Px4Lite_MavlinkSendLabTest(target, channel, length, round_id, sequence, now_ms) == PX4LITE_OK);
  assert(s_submits == before + 1U && s_wire_length == length + 3U);
  assert(s_wire[0] == (uint8_t)(target >> 8) && s_wire[1] == (uint8_t)target && s_wire[2] == channel);
  assert(s_wire[3] == 0xFDU && s_wire[4] == length - 12U && !s_wire[5] && !s_wire[6]);
  assert(Decode(3U, &message) == MAVLINK_FRAMING_OK);
  assert(message.msgid == MAVLINK_MSG_ID_TUNNEL && message.sysid == 42U && message.compid == 191U);
  assert(message.seq == tx_seq && link->current_tx_seq == (uint8_t)(tx_seq + 1U));
  assert(message.len == length - 12U && !message.incompat_flags);
  mavlink_msg_tunnel_decode(&message, &tunnel);
  assert(tunnel.payload_type == 0x8050U && !tunnel.target_system && !tunnel.target_component);
  assert(tunnel.payload_length == length - 17U && tunnel.payload[0] == 42U);
  assert(tunnel.payload[1] == (target == UINT16_MAX ? 255U : target));
  assert(ReadU32(tunnel.payload + 2U) == round_id && ReadU32(tunnel.payload + 6U) == sequence);
  assert(ReadU32(tunnel.payload + 10U) == now_ms && tunnel.payload[14] == length);
  for (i = 15U; i < tunnel.payload_length; ++i) { assert(tunnel.payload[i] == 0xA5U); }
  for (; i < sizeof(tunnel.payload); ++i) { assert(!tunnel.payload[i]); }
  if (s_receiver_capture) {
    assert(fwrite(s_wire + 3U, 1U, length, s_receiver_capture) == length);
  }
  /* 损坏校验前最后一个有效字节，真实解码器必须拒收。 */
  s_wire[s_wire_length - 3U] ^= 1U;
  assert(Decode(3U, &message) == MAVLINK_FRAMING_BAD_CRC);
}

/** @brief 禁发、不支持参数、链路忙和提交失败都不得消耗发送序号。 */
static void CheckRejected(void)
{
  const uint8_t channel = PX4LITE_LAB_DEFAULT_CHANNEL;
  mavlink_status_t *link = mavlink_get_channel_status(MAVLINK_COMM_0);
  uint8_t tx_seq = link->current_tx_seq;
  unsigned before = s_submits;
  Px4Lite_MavlinkSetTxEnabled(0U);
  assert(Px4Lite_MavlinkSendLabTest(1U, channel, 32U, 1U, 2U, 3U) == PX4LITE_NOT_READY);
  Px4Lite_MavlinkSetTxEnabled(1U);
  s_idle = 0U;
  assert(Px4Lite_MavlinkSendLabTest(2U, channel, 64U, 1U, 2U, 3U) == PX4LITE_BUSY);
  s_idle = 1U;
  assert(Px4Lite_MavlinkSendLabTest(0U, channel, 32U, 1U, 2U, 3U) == PX4LITE_INVALID_PARAM);
  assert(Px4Lite_MavlinkSendLabTest(255U, channel, 32U, 1U, 2U, 3U) == PX4LITE_INVALID_PARAM);
  assert(Px4Lite_MavlinkSendLabTest(1U, 24U, 32U, 1U, 2U, 3U) == PX4LITE_INVALID_PARAM);
  assert(Px4Lite_MavlinkSendLabTest(1U, channel, 31U, 1U, 2U, 3U) == PX4LITE_INVALID_PARAM);
  assert(Px4Lite_MavlinkSendLabTest(1U, channel, 129U, 1U, 2U, 3U) == PX4LITE_INVALID_PARAM);
#if LORA_RADIO_T12S
  assert(Px4Lite_MavlinkSendLabTest(1U, channel, 128U, 1U, 2U, 3U) == PX4LITE_INVALID_PARAM);
#endif
  assert(s_submits == before && link->current_tx_seq == tx_seq);
  s_result = PX4LITE_BUSY;
  assert(Px4Lite_MavlinkSendLabTest(1U, channel, 32U, 1U, 2U, 3U) == PX4LITE_BUSY);
  s_result = PX4LITE_IO_ERROR;
  assert(Px4Lite_MavlinkSendLabTest(1U, channel, 32U, 1U, 2U, 3U) == PX4LITE_IO_ERROR);
  assert(s_submits == before + 2U && link->current_tx_seq == tx_seq);
  s_result = PX4LITE_OK;
}

int main(int argc, char **argv)
{
  static const uint16_t targets[] = {1U, 2U, UINT16_MAX};
  static const uint8_t channels[] = {PX4LITE_LAB_CHANNELS};
#if LORA_RADIO_T12S
  static const uint16_t lengths[] = {32U, 64U, 96U};
#else
  static const uint16_t lengths[] = {32U, 64U, 96U, 128U};
#endif
  mavlink_status_t *link = mavlink_get_channel_status(MAVLINK_COMM_0);
  unsigned a, c, n;
  if (argc == 2) {
    s_receiver_capture = fopen(argv[1], "wb");
    assert(s_receiver_capture);
  }
  CheckHeartbeat();
  link->current_tx_seq = 255U;
  link->flags = MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
  s_send_target = MAV_TX_TARGET_RPI;
  s_rpi_tx_seq = 37U;
  s_next_heartbeat_ms = 1234U;
  CheckRejected();
  for (a = 0U; a < 3U; ++a) {
    for (c = 0U; c < 4U; ++c) {
      for (n = 0U; n < sizeof(lengths) / sizeof(lengths[0]); ++n) {
        CheckFrame(targets[a], channels[c], lengths[n], 0xABCDEF01UL, 0x12345678UL, UINT32_MAX);
      }
    }
  }
  CheckFrame(1U, PX4LITE_LAB_DEFAULT_CHANNEL, 32U, 0U, 0U, 0U);
  assert(link->flags == MAVLINK_STATUS_FLAG_OUT_MAVLINK1);
  assert(s_send_target == MAV_TX_TARGET_RPI && s_rpi_tx_seq == 37U && s_next_heartbeat_ms == 1234U);
  if (s_receiver_capture) { assert(fclose(s_receiver_capture) == 0); }
  puts("Radio lab packet: transparent heartbeat, targets, channels, wire lengths, CRC and TX sequence PASS");
  return 0;
}
