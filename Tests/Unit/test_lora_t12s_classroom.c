/** @brief 用模拟的 T12S 寄存器和一台可改址的接收端，复现四项实验的操作顺序。 */
#define main T12sDriverRegression
#include "test_lora_t12s_config.c"
#undef main
#include "lora_classroom_platform.inc"

static Px4Lite_LabSnapshot_t view;
static uint8_t heartbeat_due, receiver_channel = 2U;
static uint16_t receiver_address, expected_target, expected_length;
static unsigned int received_heartbeats, received_trials, discarded;

uint8_t Px4Lite_ControlCnsArmed(void) { return 0U; }
Px4Lite_Result_t Px4Lite_RpiMavlinkSend(const uint8_t *data,uint16_t len)
{ (void)data; (void)len; assert(0); return PX4LITE_IO_ERROR; }
Px4Lite_Result_t Px4Lite_LoRaSend(const uint8_t *data,uint16_t len)
{ return Lora_E22_Send(data,len) == LORA_RESULT_OK ? PX4LITE_OK : PX4LITE_IO_ERROR; }

/* 测试决定哪一拍心跳到期，实际心跳和定点 TUNNEL 均调用生产编码、传输函数。 */
Px4Lite_Result_t Px4Lite_MavlinkTxRun(uint32_t now)
{
  if (!heartbeat_due || !Px4Lite_LoRaIsTxIdle()) { return PX4LITE_IDLE; }
  heartbeat_due = 0U;
  return MavTx_SendHeartbeat(now);
}

/* 在驱动实际输出串口字节时，模拟模块按信道和地址投递，然后由 MAVLink 解析器验 CRC。 */
static void ReceiverInput(const uint8_t *bytes,uint16_t length)
{
  mavlink_message_t parser = {0}, message;
  mavlink_status_t state = {0}, decoded;
  uint8_t fixed = active[4] & 0x80U;
  uint8_t channel = fixed ? bytes[2] : active[3];
  uint16_t address = fixed ? (uint16_t)((bytes[0] << 8) | bytes[1]) :
                             (uint16_t)((active[0] << 8) | active[1]);
  uint16_t i;
  if (fixed) { assert(length == expected_length + 3U && address == expected_target && channel == active[3]); }
  if (channel != receiver_channel || (address != receiver_address && address != UINT16_MAX)) {
    discarded++;
    return;
  }
  for (i = fixed ? 3U : 0U; i < length; ++i) {
    uint8_t result = mavlink_frame_char_buffer(&parser,&state,bytes[i],&message,&decoded);
    assert(result == (i + 1U == length ? MAVLINK_FRAMING_OK : MAVLINK_FRAMING_INCOMPLETE));
  }
  assert(message.sysid == 42U);
  if (fixed) {
    mavlink_tunnel_t tunnel;
    assert(message.msgid == MAVLINK_MSG_ID_TUNNEL);
    mavlink_msg_tunnel_decode(&message,&tunnel);
    assert(tunnel.payload_type == 0x8050U && tunnel.payload[0] == 42U);
    assert(tunnel.payload[1] == (uint8_t)expected_target && tunnel.payload[14] == expected_length);
    /* 每轮从序号 1 开始，本用例每轮结束前恰好解码十个帧。 */
    assert(tunnel.payload[6] == received_trials % 10U + 1U);
    received_trials++;
  } else {
    assert(message.msgid == MAVLINK_MSG_ID_HEARTBEAT);
    received_heartbeats++;
  }
}

static void Cycle(void)
{
  clock_ms += 10U;
  Px4Lite_LoraLabBeforeService();
  (void)Lora_E22_Service(clock_ms);
  Px4Lite_LoraLabRun(clock_ms);
  (void)Px4Lite_LoraLabDispatch(clock_ms);
  Px4Lite_LoraLabCopy(&view);
}

static void Configure(Px4Lite_LabOperation_t op,uint8_t channel)
{
  Px4Lite_LabRequest_t request = {0};
  uint32_t start = clock_ms;
  request.operation = op;
  request.channel = channel;
  assert(Px4Lite_LoraLabRequest(&request) == PX4LITE_OK);
  do { Cycle(); assert(clock_ms - start < 3000U); } while (view.radio.busy || view.test.configuring);
  assert(!view.test.failed && view.radio.ready && view.radio.completed_result == LORA_CFG_READY);
}

static void Heartbeat(void)
{
  uint32_t start = clock_ms;
  heartbeat_due = 1U;
  do { Cycle(); assert(clock_ms - start < 1000U); } while (heartbeat_due || !Px4Lite_LoRaIsTxIdle());
}

static void Round(uint16_t target,uint16_t len)
{
  Px4Lite_LabRequest_t request = {0};
  uint32_t start = clock_ms, before = data_frames;
  expected_target = target;
  expected_length = len;
  request.operation = PX4LITE_LAB_TEST_START;
  request.count = 10U;
  request.interval_ms = 2000U;
  request.target = target;
  request.length = len;
  assert(Px4Lite_LoraLabRequest(&request) == PX4LITE_OK);
  do { Cycle(); assert(clock_ms - start < 20000U); } while (view.test.running || view.test.draining);
  assert(!view.test.failed && view.test.queued == 10U && data_frames == before + 10U);
}

int main(void)
{
  const uint8_t factory[5] = {0U,0U,0x13U,0x18U,0x04U};
  memcpy(active,factory,sizeof(active));
  memcpy(saved,factory,sizeof(saved));
  receive_air_packet = ReceiverInput;
  assert(Lora_E22_Init() == LORA_RESULT_OK);
  Px4Lite_MavlinkSetTxEnabled(1U);
  Px4Lite_LoraLabInit(clock_ms);
  do { Cycle(); assert(clock_ms < 3000U); } while (view.radio.busy);
  assert(view.radio.channel_known && !view.radio.ready && !data_frames && !saves);
  Configure(PX4LITE_LAB_APPLY_CHANNEL,2U);
  assert(view.radio.completed_write && view.radio.channel == 2U && saved[2] == 0x17U && saved[4] == 7U);
  Heartbeat();
  assert(received_heartbeats == 1U && !discarded);

  Configure(PX4LITE_LAB_APPLY_CHANNEL,5U);
  Heartbeat();
  assert(received_heartbeats == 1U && discarded == 1U);
  receiver_channel = 5U;
  Heartbeat();
  assert(received_heartbeats == 2U && view.radio.center_khz == 2425000U);

  Configure(PX4LITE_LAB_TEST_APPLY,0U);
  assert(view.test.verified && view.radio.fixed_verified && (active[4] & 0x80U));
  heartbeat_due = 1U;
  receiver_address = 1U;
  Round(1U,32U);
  Round(2U,64U);
  assert(received_trials == 10U && discarded == 11U);
  receiver_address = 2U;
  Round(2U,64U);
  Round(2U,96U);
  Round(UINT16_MAX,32U);
  assert(received_trials == 40U && discarded == 11U && heartbeat_due);

  receiver_address = 0U;
  Configure(PX4LITE_LAB_NORMAL,0U);
  assert(view.test.mode == PX4LITE_LAB_MODE_NORMAL && !view.radio.fixed_transmission);
  assert(!memcmp(active,saved,sizeof(saved)) && saves == 2U && temporary_writes == 2U);
  assert(!heartbeat_due && received_heartbeats == 3U);
  puts("T12S classroom PASS: factory Apply / heartbeat / channel mismatch-match / A-B-broadcast / 32-64-96 / normal heartbeat (simulated receiver)");
  return 0;
}
