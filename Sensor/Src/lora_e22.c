/**
 * @file lora_e22.c
 * @brief Driver 层 E22 原始配置与 MAVLink 收发边界。
 * @details 依赖 BSP UART/GPIO/时间，不调用 HAL；CommTask 独占，配置字节不进入生产解析器。
 */

#include "lora_e22.h"
#include "lora_e22_config.h"
#include "lora_t12s_profile.h"
#include "bsp_critical.h"
#include "bsp_lora.h"
#include "bsp_time.h"

/* 按工程级定义启用本地捕获；Driver 不依赖 Framework 配置头。 */
#if defined(PX4LITE_ENABLE_LOCAL_CAPTURE) && PX4LITE_ENABLE_LOCAL_CAPTURE
#define LORA_E22_LOCAL_CAPTURE 1U
#else
#define LORA_E22_LOCAL_CAPTURE 0U
#endif

#if defined(__CC_ARM)
/*
 * ARMCC5 must use MAVLink's field-by-field wire encoder.  This avoids
 * depending on packed C structure layout and packed member pointer types.
 */
#define MAVLINK_ALIGNED_FIELDS   0
#define MAVLINK_COMM_NUM_BUFFERS 1
#pragma diag_suppress 66
#endif

#include "common/mavlink.h"
#if defined(__CC_ARM)
#pragma diag_default 66
#endif
#include <string.h>

#define LORA_E22_MAVLINK_SYSID_MAX 256U
/* 接收帧有界队列：一个 comm 周期内可能解析出多帧，不能只保留最后一帧。 */
#define LORA_E22_RX_QUEUE_LEN 8U
/* 单次 Service 最大处理 RX 字节数，避免极端积压独占 comm 周期。 */
#define LORA_E22_RX_SERVICE_BYTE_BUDGET 128U

static Lora_RxFrame_t s_rx_queue[LORA_E22_RX_QUEUE_LEN];
static volatile uint16_t s_rx_q_head;
static volatile uint16_t s_rx_q_tail;
static volatile uint16_t s_rx_q_count;

static mavlink_status_t s_parse_status;
static mavlink_message_t s_parse_msg;
#if LORA_E22_LOCAL_CAPTURE
static uint8_t s_diagnostic_raw[LORA_E22_TX_BUF_SIZE];
static uint16_t s_diagnostic_length;
static Lora_DiagnosticRx_t s_diagnostic_rx;
static Lora_DiagnosticTx_t s_diagnostic_tx;
/** @brief 注册只读任务钩子，关闭捕获不改变解析和UART流程。 */
void Lora_E22_SetDiagnosticCallbacks(Lora_DiagnosticRx_t rx, Lora_DiagnosticTx_t tx)
{ s_diagnostic_rx = rx; s_diagnostic_tx = tx; }
/** @brief 报告已发生的本机事务阶段，不进行业务解析。 */
static void Lora_E22_ReportTx(uint8_t stage)
{ if (s_diagnostic_tx) { s_diagnostic_tx(stage); } }
#else
#define Lora_E22_ReportTx(stage) ((void)0)
#endif

static uint32_t s_last_rx_ms;
static uint32_t s_rx_frame_count;
static uint32_t s_tx_frame_count;
static uint32_t s_uart_done_count,s_tx_tc_baseline,s_uart_done_ms;
static uint32_t s_module_idle_count;
static uint8_t s_uart_done_seen;
static uint32_t s_tx_busy_count;
static uint32_t s_crc_error_count;
static uint32_t s_send_error_count;
static uint32_t s_parse_error_count;
static uint32_t s_rx_byte_count;
static uint32_t s_rx_drop_count;
static uint32_t s_rx_sequence_lost_count;
static uint32_t s_last_tx_ms;
static uint32_t s_last_msg_id;
static uint32_t s_last_aux_ready_ms;
static uint32_t s_init_wait_start_ms;
static uint32_t s_parse_last_byte_ms;
static uint8_t s_initialized;
static uint8_t s_local_failed;
static uint8_t s_bsp_reinit_needed;
static volatile uint8_t s_reinit_request;
static uint8_t s_rx_sequence_seen[LORA_E22_MAVLINK_SYSID_MAX];
static uint8_t s_rx_sequence_last[LORA_E22_MAVLINK_SYSID_MAX];

/* Non-blocking transmit state machine, advanced from Lora_E22_Service().
   The comm task never blocks on the air interface: a frame is staged here,
   the machine waits (without spinning) for AUX to go idle, starts a USART3
   TX DMA, then counts local TX done when the UART DMA transfer completes.
   Peer link online is still proven by RX. */
#define LORA_E22_BITS_PER_BYTE          10U
#define LORA_E22_BASE_AIR_BPS           9600U /**< 普通课堂配置空速，bit/s。 */
#define LORA_E22_LBT_WAIT_MS            2200U /**< 发送前监听最长 2 s，另留 200 ms 调度裕量。 */
#define LORA_E22_TIMEOUT_MIN_MS         20U
#define LORA_E22_AIR_TIMEOUT_MARGIN_MS  200U
#define LORA_E22_UART_TIMEOUT_MARGIN_MS 100U
#define LORA_E22_PRESENT_TIMEOUT_MS     2000U
#define LORA_E22_LOSS_MIN_EXPECTED      32U
#define LORA_E22_INIT_AUX_TIMEOUT_MS    500U
#define LORA_E22_PARSE_IDLE_RESET_MS    200U
#define LORA_E22_SEQUENCE_JUMP_MAX      64U
/* AUX 输入下拉释放探测周期。静态 AUX 高电平只能表示 ready，不能区分在位空闲和拔出悬空。 */
#define LORA_E22_AUX_PROBE_PERIOD_MS    250U
/* 在位时连续多次主动探测失败才判拔出，避免 E22 忙态/接收窗口导致灯色反复跳变。 */
#define LORA_E22_AUX_PROBE_FAIL_LIMIT   4U
/* AUX 低电平忙态保持时间：收到 UART 字节后的短窗口内不把 AUX 低电平当作拔出。 */
/* 本机发射占空上限，与 px4lite_config.h 的 PX4LITE_LORA_TX_DUTY_LIMIT_PCT 预算一致。
   连续满占空发射会让 E22 持续大电流+发热，诱发模块内部死锁(只能断电恢复)，
   同时半双工链路也需要给对端和本机接收留出空口窗口。 */
#define LORA_E22_TX_DUTY_LIMIT_PCT      40U

typedef enum {
  LORA_TX_IDLE = 0,
  LORA_TX_WAIT_AUX,
  LORA_TX_SENDING
} Lora_TxState_t;

static Lora_TxState_t s_tx_state;
/* Owner: comm task only. Staged TX frame; must not be re-encoded until the
   in-flight frame returns to LORA_TX_IDLE (see Lora_E22_Send / Lora_E22_TxStep). */
static uint8_t s_tx_pending[LORA_RADIO_TX_CAPACITY];
static uint16_t s_tx_pending_len;
static uint32_t s_tx_state_ms;
/* 上一帧发完后强制静默到该时刻，保证发射占空 <= LORA_E22_TX_DUTY_LIMIT_PCT。 */
static uint32_t s_tx_gap_until_ms;
static uint8_t s_aux_present;
static uint8_t s_aux_probe_fail_count;
static uint32_t s_next_presence_probe_ms;

static uint32_t Lora_E22_SaturatedAddU32(uint32_t a, uint32_t b);
static uint16_t Lora_E22_CalcLossRateX10(uint32_t lost_count, uint32_t expected_count);
static uint32_t Lora_E22_CalcTimeoutMs(uint16_t length_bytes, uint32_t bitrate_bps, uint32_t margin_ms);
static uint32_t Lora_E22_GetAuxWaitTimeoutMs(void);
static uint32_t Lora_E22_GetUartDmaTimeoutMs(uint16_t length_bytes);
static uint32_t Lora_E22_GetAirDoneTimeoutMs(uint16_t length_bytes);
static uint8_t Lora_E22_UpdateSequenceStats(uint8_t system_id, uint8_t sequence, uint32_t now_ms);
static void Lora_E22_RecordAuxReady(uint32_t now_ms);
static uint8_t Lora_E22_ProbePresence(uint32_t now_ms, uint8_t force);
static uint8_t Lora_E22_LocalUnavailable(uint32_t now_ms);
static void Lora_E22_ResetParser(void);
static void Lora_E22_ResetSession(uint32_t now_ms, uint8_t local_failed);
static void Lora_E22_TxStep(uint32_t now_ms);

static uint32_t Lora_E22_SaturatedAddU32(uint32_t a, uint32_t b)
{
  if (a > (0xFFFFFFFFUL - b)) { return 0xFFFFFFFFUL; }
  return a + b;
}

static uint16_t Lora_E22_CalcLossRateX10(uint32_t lost_count, uint32_t expected_count)
{
  uint64_t scaled;

  if (expected_count == 0U) { return 0U; }
  if (expected_count < LORA_E22_LOSS_MIN_EXPECTED) { return 0U; }

  scaled = (((uint64_t)lost_count * 1000ULL) + ((uint64_t)expected_count / 2ULL)) / (uint64_t)expected_count;
  if (scaled > 1000ULL) { return 1000U; }
  return (uint16_t)scaled;
}

static uint32_t Lora_E22_CalcTimeoutMs(uint16_t length_bytes, uint32_t bitrate_bps, uint32_t margin_ms)
{
  uint32_t bits;
  uint32_t transfer_ms;
  uint32_t timeout_ms;

  if ((length_bytes == 0U) || (bitrate_bps == 0U)) { return LORA_E22_TIMEOUT_MIN_MS; }

  bits        = (uint32_t)length_bytes * LORA_E22_BITS_PER_BYTE;
  transfer_ms = ((bits * 1000U) + bitrate_bps - 1U) / bitrate_bps;
  timeout_ms  = transfer_ms + margin_ms;

  return (timeout_ms < LORA_E22_TIMEOUT_MIN_MS) ? LORA_E22_TIMEOUT_MIN_MS : timeout_ms;
}

/** @brief 按有效读回计算空口时间；无读回时使用当前模块的基准档。 */
static uint32_t Lora_E22_AirBps(const Lora_ConfigSnapshot_t *config)
{
#if LORA_RADIO_T12S
  return (config->channel_known && config->air_bps) ? config->air_bps : LORA_T12S_AIR_BPS;
#else
  return (config->channel_known && config->air_bps==4800U) ? 4800U : LORA_E22_BASE_AIR_BPS;
#endif
}

/** @brief AUX 的空口等待包含 LBT 侦听时间，本地 UART 的 DMA 超时仍按串口波特率计算。 */
static uint32_t Lora_E22_AirTimeoutMs(uint16_t bytes)
{
  Lora_ConfigSnapshot_t config;
  Lora_E22_CopyConfig(&config);
  return Lora_E22_CalcTimeoutMs(bytes, Lora_E22_AirBps(&config), LORA_E22_AIR_TIMEOUT_MARGIN_MS) +
         ((config.channel_known && config.lbt_enabled) ? LORA_E22_LBT_WAIT_MS : 0U);
}

static uint32_t Lora_E22_GetAuxWaitTimeoutMs(void)
{
  return Lora_E22_AirTimeoutMs(LORA_E22_TX_BUF_SIZE);
}

static uint32_t Lora_E22_GetUartDmaTimeoutMs(uint16_t length_bytes)
{
  return Lora_E22_CalcTimeoutMs(length_bytes, BSP_LoRa_GetUartBaud(), LORA_E22_UART_TIMEOUT_MARGIN_MS);
}

static uint32_t Lora_E22_GetAirDoneTimeoutMs(uint16_t length_bytes)
{
  return Lora_E22_AirTimeoutMs(length_bytes);
}

static uint8_t Lora_E22_UpdateSequenceStats(uint8_t system_id, uint8_t sequence, uint32_t now_ms)
{
  uint8_t delta;

  (void)now_ms;

  if (s_rx_sequence_seen[system_id] == 0U) {
    s_rx_sequence_seen[system_id] = 1U;
    s_rx_sequence_last[system_id] = sequence;
    return 0U;
  }

  delta = (uint8_t)(sequence - s_rx_sequence_last[system_id]);
  if (delta == 0U) {
    return 0U;
  }

  /* 只按序号跳变幅度判断，不再按静默时长判断：静默再久也不能免罚，
     否则"走远失联很久再回来"这种真实丢包会被当成正常重新同步而永远
     算作 0% 丢包。序号跳变过大(通常是对端序号被重置/重启)才不计入，
     真实的连续丢包(哪怕跨越很长静默时间)必须计数。 */
  if (delta <= LORA_E22_SEQUENCE_JUMP_MAX) {
    s_rx_sequence_lost_count += (uint32_t)(delta - 1U);
  }
  s_rx_sequence_last[system_id] = sequence;
  return 0U;
}

/**
 * @brief 记录 E22 AUX 最近一次处于高电平就绪的时间。
 *
 * @param[in] now_ms 当前 comm 周期时间，单位：ms。
 *
 * @note AUX 在空中发送期间会短暂拉低，因此这里只记录硬件事实，不直接判定 OFFLINE。
 */
static void Lora_E22_RecordAuxReady(uint32_t now_ms)
{
  if (BSP_LoRa_IsReady() != 0U) {
    s_last_aux_ready_ms = now_ms;
  }
}

/**
 * @brief 主动探测 AUX 是否仍由在位 E22 模块驱动。
 *
 * @param[in] now_ms 当前 comm 周期时间，单位：ms。
 * @param[in] force 非 0 表示忽略周期限制立即探测。
 *
 * @return 1 表示本机 E22 在位，0 表示拔出或不可用。
 *
 * @details
 * 拔出后 AUX 可能悬空保持高电平，因此不能用 `BSP_LoRa_IsReady()` 证明模块在位。
 * 本函数只在发送状态机空闲、占空静默期结束后调用 BSP 输入下拉释放探测，避免打断正常
 * DMA 发送和空中发送；探测为不在位时，上层会清空本轮 LoRa 会话。
 */
static uint8_t Lora_E22_ProbePresence(uint32_t now_ms, uint8_t force)
{
  uint8_t raw_present;

  if ((force == 0U) && (s_next_presence_probe_ms != 0U) && ((int32_t)(now_ms - s_next_presence_probe_ms) < 0)) {
    return s_aux_present;
  }

  if (s_tx_state != LORA_TX_IDLE) { return s_aux_present; }
  if ((int32_t)(now_ms - s_tx_gap_until_ms) < 0) { return s_aux_present; }

  s_next_presence_probe_ms = now_ms + LORA_E22_AUX_PROBE_PERIOD_MS;

  /*
   * AUX 首次读低且此前探测正常时，可能是 E22 正在接收、内部处理或空中发送后的忙态，
   * 不累计拔出失败次数；真正的长期低电平由 LocalUnavailable 的 2s 超时处理。
   * 若已经出现一次释放后未回高，则继续探测并去抖，以便确认模块确已拔出。
   */
  if ((BSP_LoRa_IsReady() == 0U) && (s_aux_present != 0U) && (s_aux_probe_fail_count == 0U)) {
    return s_aux_present;
  }

  raw_present = (BSP_LoRa_ProbeAuxPresent() != 0U) ? 1U : 0U;
  if (raw_present != 0U) {
    s_aux_present = 1U;
    s_aux_probe_fail_count = 0U;
    s_last_aux_ready_ms = now_ms;
  } else if (s_aux_present != 0U) {
    if (s_aux_probe_fail_count < 255U) { s_aux_probe_fail_count++; }
    if (s_aux_probe_fail_count >= LORA_E22_AUX_PROBE_FAIL_LIMIT) {
      s_aux_present = 0U;
    }
  } else {
    s_aux_probe_fail_count = LORA_E22_AUX_PROBE_FAIL_LIMIT;
  }
  return s_aux_present;
}

/**
 * @brief 判断本机 E22 模块是否已经长期不可用。
 *
 * @param[in] now_ms 当前 comm 周期时间，单位：ms。
 *
 * @return 1 表示本机模块不可用，0 表示仍可认为本机模块存在。
 *
 * @note AUX 在 DMA 发送和空中发送期间会短暂拉低，因此发送状态机未超时时不把 AUX 低电平当作拔掉。
 */
static uint8_t Lora_E22_LocalUnavailable(uint32_t now_ms)
{
  uint32_t tx_guard_ms;
  uint32_t aux_low_ms;

  if (s_aux_present == 0U) { return 1U; }
  if (BSP_LoRa_IsReady() != 0U) { return 0U; }
  if (s_last_aux_ready_ms == 0U) { return 1U; }

  aux_low_ms = (uint32_t)(now_ms - s_last_aux_ready_ms);

  tx_guard_ms = Lora_E22_GetAuxWaitTimeoutMs();
  tx_guard_ms = Lora_E22_SaturatedAddU32(tx_guard_ms, Lora_E22_GetUartDmaTimeoutMs(LORA_E22_TX_BUF_SIZE));
  tx_guard_ms = Lora_E22_SaturatedAddU32(tx_guard_ms, Lora_E22_GetAirDoneTimeoutMs(LORA_E22_TX_BUF_SIZE));
  if ((s_tx_state != LORA_TX_IDLE) && ((uint32_t)(now_ms - s_tx_state_ms) <= tx_guard_ms)) { return 0U; }

  return (aux_low_ms > LORA_E22_PRESENT_TIMEOUT_MS) ? 1U : 0U;
}

/** @brief 清除本编译单元接收通道的真实状态及输出副本，丢弃旧会话半帧。 */
static void Lora_E22_ResetParser(void)
{
  memset(mavlink_get_channel_status(MAVLINK_COMM_0), 0, sizeof(mavlink_status_t));
  memset(mavlink_get_channel_buffer(MAVLINK_COMM_0), 0, sizeof(mavlink_message_t));
  memset(&s_parse_status, 0, sizeof(s_parse_status));
  memset(&s_parse_msg, 0, sizeof(s_parse_msg));
  s_parse_last_byte_ms = 0U;
#if LORA_E22_LOCAL_CAPTURE
  s_diagnostic_length = 0U;
#endif
}

/**
 * @brief 清空当前 LoRa 插拔会话。
 * @details
 * E22 热拔出后必须把 RX/TX 队列、统计、序号估算和待发送帧一起清零，
 * 否则屏幕仍会显示上一轮插入时的收发计数，重新插入后丢包率也会沿用旧基线。
 */
static void Lora_E22_ResetSession(uint32_t now_ms, uint8_t local_failed)
{
  uint32_t primask;
  uint8_t ready = ((local_failed == 0U) && (BSP_LoRa_IsReady() != 0U)) ? 1U : 0U;

  if (s_tx_state != LORA_TX_IDLE) { Lora_E22_ReportTx(4U); }

  BSP_LoRa_AbortTx();

  Lora_E22_ConfigInvalidate();
  primask = BSP_Critical_Enter();
  memset(s_rx_queue, 0, sizeof(s_rx_queue));
  s_rx_q_head = 0U;
  s_rx_q_tail = 0U;
  s_rx_q_count = 0U;
  Lora_E22_ResetParser();

  s_last_rx_ms        = 0U;
  s_rx_frame_count    = 0U;
  s_tx_frame_count    = 0U;
  s_tx_busy_count     = 0U;
  s_crc_error_count   = 0U;
  s_send_error_count  = 0U;
  s_parse_error_count = 0U;
  s_rx_byte_count     = 0U;
  s_rx_drop_count     = 0U;
  s_rx_sequence_lost_count = 0U;
  s_last_tx_ms        = 0U;
  s_last_msg_id       = 0U;
  s_last_aux_ready_ms = (ready != 0U) ? now_ms : 0U;
  s_init_wait_start_ms = 0U;
  memset(s_rx_sequence_seen, 0, sizeof(s_rx_sequence_seen));
  memset(s_rx_sequence_last, 0, sizeof(s_rx_sequence_last));
  s_tx_state          = LORA_TX_IDLE;
  s_tx_pending_len    = 0U;
  s_tx_state_ms       = 0U;
  s_tx_gap_until_ms   = 0U;
  s_aux_present       = ready;
  s_aux_probe_fail_count = (ready != 0U) ? 0U : LORA_E22_AUX_PROBE_FAIL_LIMIT;
  s_next_presence_probe_ms = (ready != 0U) ? (now_ms + LORA_E22_AUX_PROBE_PERIOD_MS) : 0U;
  s_initialized       = 0U;
  s_local_failed      = (local_failed != 0U) ? 1U : 0U;
  s_bsp_reinit_needed = 1U;
  s_reinit_request    = ready;
  BSP_Critical_Exit(primask);
}

/** @brief 主动停用时废弃本机收发会话，恢复后重新确认 AUX 在位。 */
void Lora_E22_Pause(uint32_t now_ms)
{
  Lora_E22_ResetSession(now_ms, 1U);
}

/**
 * @brief 初始化本机 E22，并确认 AUX 已进入可用状态。
 *
 * @details
 * AUX 已经为高时先做主动在位探测，排除拔出后的悬空高电平；AUX 为低时则允许进入
 * 有界启动等待，因为热插入模块在上电、自检或重新锁存 M0/M1 模式期间也会保持低电平。
 */
Lora_Result_t Lora_E22_Init(void)
{
  uint32_t now_ms;

  if (s_tx_state != LORA_TX_IDLE) { Lora_E22_ReportTx(4U); }

  s_initialized = 0U;
  BSP_LoRa_SetMode(0U); /* normal mode M0=0 M1=0 */
  now_ms = BSP_Time_GetTickMs();
  if ((BSP_LoRa_IsReady() != 0U) && (Lora_E22_ProbePresence(now_ms, 1U) == 0U)) {
    s_local_failed = 1U;
    s_init_wait_start_ms = now_ms;
    return LORA_RESULT_IO_ERROR;
  }
  if (BSP_LoRa_IsReady() == 0U) {
    if (s_init_wait_start_ms == 0U) { s_init_wait_start_ms = now_ms; }
    if ((uint32_t)(now_ms - s_init_wait_start_ms) > LORA_E22_INIT_AUX_TIMEOUT_MS) {
      s_init_wait_start_ms = now_ms;
      s_local_failed       = 1U;
      /* 冷启动可能错过模式脚下降沿。重试前置高，使下次进入普通模式产生真实下降沿。 */
      BSP_LoRa_SetMode(3U);
      return LORA_RESULT_IO_ERROR;
    }
    return LORA_RESULT_BUSY;
  }
  s_init_wait_start_ms = 0U;
  s_local_failed       = 0U;

  memset(s_rx_queue, 0, sizeof(s_rx_queue));
  s_rx_q_head = 0U;
  s_rx_q_tail = 0U;
  s_rx_q_count = 0U;
  Lora_E22_ResetParser();

  s_last_rx_ms        = 0U;
  s_rx_frame_count    = 0U;
  s_tx_frame_count    = 0U;
  s_tx_busy_count     = 0U;
  s_crc_error_count   = 0U;
  s_send_error_count  = 0U;
  s_parse_error_count = 0U;
  s_rx_byte_count     = 0U;
  s_rx_drop_count     = 0U;
  s_rx_sequence_lost_count = 0U;
  s_last_tx_ms        = 0U;
  s_last_msg_id       = 0U;
  s_last_aux_ready_ms = now_ms;
  memset(s_rx_sequence_seen, 0, sizeof(s_rx_sequence_seen));
  memset(s_rx_sequence_last, 0, sizeof(s_rx_sequence_last));
  s_tx_state          = LORA_TX_IDLE;
  s_tx_pending_len    = 0U;
  s_tx_state_ms       = 0U;
  s_tx_gap_until_ms   = 0U;
  s_aux_present       = 1U;
  s_aux_probe_fail_count = 0U;
  s_next_presence_probe_ms = now_ms + LORA_E22_AUX_PROBE_PERIOD_MS;
  s_initialized       = 1U;
  Lora_E22_ConfigInit(now_ms);

  return LORA_RESULT_OK;
}

void Lora_E22_RequestReinit(void)
{
  s_bsp_reinit_needed = 1U;
  s_reinit_request    = 1U;
}

Lora_Result_t Lora_E22_Service(uint32_t now_ms)
{
  uint8_t temp[128];
  uint16_t available;
  uint16_t received;
  uint16_t rx_budget = LORA_E22_RX_SERVICE_BYTE_BUDGET;
  uint16_t i;
  Lora_Result_t init_result;

  if(s_initialized && Lora_E22_ConfigBusy()) {
    Lora_E22_TxStep(now_ms);
    init_result=(Lora_E22_ConfigService(now_ms)<0)?LORA_RESULT_IO_ERROR:LORA_RESULT_BUSY;
    if(init_result==LORA_RESULT_IO_ERROR) { Lora_E22_ResetSession(now_ms,1U); }
    return init_result;
  }
  if (s_initialized == 0U) {
    if (Lora_E22_ProbePresence(now_ms, 0U) != 0U) {
      s_local_failed      = 0U;
      s_bsp_reinit_needed = 1U;
      s_reinit_request    = 1U;
    } else {
      s_local_failed      = 1U;
      s_bsp_reinit_needed = 1U;
      /* 保留 Health/recovery 已置位的请求，使热插入时 AUX 尚低也能进入有界初始化等待。 */
    }
  }

  if (s_reinit_request != 0U) {
    s_reinit_request = 0U;
    if (s_bsp_reinit_needed != 0U) {
      s_bsp_reinit_needed = 0U;
      if (BSP_LoRa_Init() != 0) {
        s_bsp_reinit_needed = 1U;
        s_reinit_request    = 0U;
        s_initialized       = 0U;
        s_local_failed      = 1U;
        return LORA_RESULT_IO_ERROR;
      }
      s_local_failed = 0U;
    }
    init_result = Lora_E22_Init();
    if (init_result != LORA_RESULT_OK) {
      if (init_result == LORA_RESULT_BUSY) {
        s_reinit_request = 1U;
      } else {
        /* 硬失败后交回 2 s recovery backoff，避免模块缺席时每 10 ms 重复初始化 UART。 */
        s_bsp_reinit_needed = 1U;
        s_reinit_request    = 0U;
      }
      return init_result;
    }
  }

  if (s_initialized == 0U) { return LORA_RESULT_IO_ERROR; }

  if(Lora_E22_ConfigBusy()) { return LORA_RESULT_BUSY; }
  if(Lora_E22_ConfigService(now_ms)<0) { Lora_E22_ResetSession(now_ms,1U); return LORA_RESULT_IO_ERROR; }
  Lora_E22_RecordAuxReady(now_ms);
  if (Lora_E22_ProbePresence(now_ms, 0U) == 0U) {
    Lora_E22_ResetSession(now_ms, 1U);
    return LORA_RESULT_IO_ERROR;
  }
  if (Lora_E22_LocalUnavailable(now_ms) != 0U) {
    Lora_E22_ResetSession(now_ms, 1U);
    return LORA_RESULT_IO_ERROR;
  }

  if (BSP_LoRa_ConsumeRecoverRxRequest() != 0U) {
    BSP_LoRa_RecoverRx();
    Lora_E22_ResetParser();
  }

  while ((rx_budget != 0U) && ((available = BSP_LoRa_GetRxCount()) > 0U)) {
    uint16_t chunk_len = (available > sizeof(temp)) ? (uint16_t)sizeof(temp) : available;
    if (chunk_len > rx_budget) { chunk_len = rx_budget; }

    received = BSP_LoRa_GetRxData(temp, chunk_len);

    if (received == 0U) { break; }
    rx_budget = (received >= rx_budget) ? 0U : (uint16_t)(rx_budget - received);
    s_rx_byte_count += received;

    for (i = 0U; i < received; i++) {
      uint8_t framing;

      if ((mavlink_get_channel_status(MAVLINK_COMM_0)->parse_state != MAVLINK_PARSE_STATE_IDLE) &&
          ((uint32_t)(now_ms - s_parse_last_byte_ms) > LORA_E22_PARSE_IDLE_RESET_MS)) {
        Lora_E22_ResetParser();
      }
      s_parse_last_byte_ms = now_ms;

#if LORA_E22_LOCAL_CAPTURE
      /* 原字节窗遵循生产解析器的帧状态；payload里的FD/FE不会重置。 */
      if (mavlink_get_channel_status(MAVLINK_COMM_0)->parse_state <= MAVLINK_PARSE_STATE_IDLE) {
        s_diagnostic_length = 0U;
        if (temp[i] == 0xFD || temp[i] == 0xFE) { s_diagnostic_raw[s_diagnostic_length++] = temp[i]; }
      } else if (s_diagnostic_length < sizeof(s_diagnostic_raw) && s_diagnostic_length) {
        s_diagnostic_raw[s_diagnostic_length++] = temp[i];
      }
#endif

      framing = mavlink_frame_char(MAVLINK_COMM_0, temp[i], &s_parse_msg, &s_parse_status);
      /* 库输出的 drop 字段是本字节解析错误数，非累计丢帧数；CRC 由 framing 独立报告。 */
      s_parse_error_count += s_parse_status.packet_rx_drop_count;
      if ((framing == MAVLINK_FRAMING_BAD_CRC) || (framing == MAVLINK_FRAMING_BAD_SIGNATURE)) {
        mavlink_status_t *parser = mavlink_get_channel_status(MAVLINK_COMM_0);
        mavlink_message_t *message = mavlink_get_channel_buffer(MAVLINK_COMM_0);

        s_parse_error_count++;
        if (framing == MAVLINK_FRAMING_BAD_CRC) { s_crc_error_count++; }
#if LORA_E22_LOCAL_CAPTURE
        if (s_diagnostic_rx) { s_diagnostic_rx(0, 0U, now_ms, 0U); }
        s_diagnostic_length = 0U;
#endif
        parser->msg_received = MAVLINK_FRAMING_INCOMPLETE;
        parser->parse_state = MAVLINK_PARSE_STATE_IDLE;
        /* 与库 parse_char 一致：失败帧的末字节可能已是下一帧 STX。 */
        if (temp[i] == MAVLINK_STX) {
#if LORA_E22_LOCAL_CAPTURE
          s_diagnostic_raw[0] = temp[i]; s_diagnostic_length = 1U;
#endif
          parser->parse_state = MAVLINK_PARSE_STATE_GOT_STX;
          message->len = 0U;
          mavlink_start_checksum(message);
        }
      }

      if (framing == MAVLINK_FRAMING_OK) {
#if LORA_E22_LOCAL_CAPTURE
        if (s_diagnostic_rx && s_diagnostic_length) { s_diagnostic_rx(s_diagnostic_raw, s_diagnostic_length, now_ms, 1U); }
        s_diagnostic_length = 0U;
#endif
        /* --- complete MAVLink frame received --- */
        uint32_t primask;
        Lora_RxFrame_t *slot;

        primask = BSP_Critical_Enter();

        if (s_rx_q_count >= LORA_E22_RX_QUEUE_LEN) {
          s_rx_q_tail = (uint16_t)((s_rx_q_tail + 1U) % LORA_E22_RX_QUEUE_LEN);
          s_rx_q_count--;
          s_rx_drop_count++;
        }

        slot               = &s_rx_queue[s_rx_q_head];
        slot->rx_time_ms   = now_ms;
        slot->frame_len    = mavlink_msg_get_send_buffer_length(&s_parse_msg);
        slot->system_id    = s_parse_msg.sysid;
        slot->component_id = s_parse_msg.compid;
        slot->sequence     = s_parse_msg.seq;
        slot->payload_len  = s_parse_msg.len;
        slot->msg_id       = s_parse_msg.msgid;
        memcpy(slot->data, _MAV_PAYLOAD(&s_parse_msg), s_parse_msg.len);
        s_rx_q_head = (uint16_t)((s_rx_q_head + 1U) % LORA_E22_RX_QUEUE_LEN);
        s_rx_q_count++;
        (void)Lora_E22_UpdateSequenceStats(s_parse_msg.sysid, s_parse_msg.seq, now_ms);
        s_rx_frame_count++;
        s_last_rx_ms  = now_ms;
        s_last_msg_id = s_parse_msg.msgid;

        BSP_Critical_Exit(primask);
      }

    }
  }

  Lora_E22_TxStep(now_ms);
  Lora_E22_RecordAuxReady(now_ms);
  return LORA_RESULT_OK;
}

Lora_Result_t Lora_E22_CopyRxFrame(Lora_RxFrame_t *out)
{
  uint32_t primask;

  if (out == 0) { return LORA_RESULT_INVALID_PARAM; }

  primask = BSP_Critical_Enter();

  if (s_rx_q_count == 0U) {
    BSP_Critical_Exit(primask);
    return LORA_RESULT_NO_DATA;
  }

  *out = s_rx_queue[s_rx_q_tail];
  s_rx_q_tail = (uint16_t)((s_rx_q_tail + 1U) % LORA_E22_RX_QUEUE_LEN);
  s_rx_q_count--;

  BSP_Critical_Exit(primask);
  return LORA_RESULT_OK;
}

Lora_State_t Lora_E22_GetState(uint32_t now_ms, uint32_t offline_timeout_ms)
{
  (void)offline_timeout_ms;

  if(s_initialized && Lora_E22_ConfigBusy()) { return LORA_STATE_ONLINE; }
  if (s_initialized == 0U) {
    if (Lora_E22_ProbePresence(now_ms, 0U) != 0U) {
      s_local_failed       = 0U;
      s_bsp_reinit_needed = 1U;
      s_reinit_request    = 1U;
      return LORA_STATE_NOT_READY;
    }
    return (s_local_failed != 0U) ? LORA_STATE_FAILED : LORA_STATE_NOT_READY;
  }
  Lora_E22_RecordAuxReady(now_ms);

  if (Lora_E22_LocalUnavailable(now_ms) != 0U) {
    Lora_E22_ResetSession(now_ms, 1U);
    return LORA_STATE_FAILED;
  }

  return LORA_STATE_ONLINE;
}

/**
 * @brief 判断本机 E22 模块是否存在且近期 AUX 有就绪事实。
 */
uint8_t Lora_E22_IsPresent(void)
{
  uint32_t now_ms;

  if(s_initialized && Lora_E22_ConfigBusy()) { return 1U; }
  now_ms = BSP_Time_GetTickMs();
  if (Lora_E22_ProbePresence(now_ms, 0U) == 0U) { return 0U; }
  if (s_initialized == 0U) { return 1U; }
  return (Lora_E22_LocalUnavailable(now_ms) == 0U) ? 1U : 0U;
}

/** @brief 仅在尚未交给 UART 时撤销数据帧；不打断配置命令或已启动的 DMA。 */
void Lora_E22_CancelPendingTx(void)
{
  if(s_tx_state==LORA_TX_WAIT_AUX) {
    s_tx_state=LORA_TX_IDLE;
    s_tx_pending_len=0U;
    Lora_E22_ReportTx(4U);
  }
}

/** @brief 数据帧是否全部出队，与占空静默期和无线发送资格无关。 */
uint8_t Lora_E22_TxDrained(void) { return (uint8_t)(s_tx_state==LORA_TX_IDLE); }

/** @brief 定点试验帧必须带课堂地址、当前信道和 MAVLink 2 起始字节，普通模式禁止误投。 */
static uint8_t Lora_E22_FrameAllowed(const uint8_t *data,uint16_t len)
{
  Lora_ConfigSnapshot_t config;
  uint8_t test_frame;
  Lora_E22_CopyConfig(&config);
  test_frame=(uint8_t)((len==35U || len==67U || len==99U || len==131U) &&
             ((data[0]==0U && (data[1]==1U || data[1]==2U)) ||
              (data[0]==0xFFU && data[1]==0xFFU)) && data[3]==0xFDU);
  if(config.fixed_transmission) {
    return (uint8_t)(config.fixed_verified && test_frame && data[2]==config.channel);
  }
  return (uint8_t)!test_frame;
}

/* Advance the transmit state machine. Called every comm cycle from
   Lora_E22_Service() and once from Lora_E22_Send(). Never blocks. */
static void Lora_E22_TxStep(uint32_t now_ms)
{
  uint32_t timeout_ms;

  switch (s_tx_state) {
    case LORA_TX_WAIT_AUX:
      /* 排队后功率读回可能已失效。尚未交给DMA的帧立即撤销，不留到重新配置后补发。 */
      if (!Lora_E22_ConfigReady() || !Lora_E22_FrameAllowed(s_tx_pending,s_tx_pending_len)) {
        Lora_E22_CancelPendingTx();
        break;
      }
      if (BSP_LoRa_IsBusy() == 0U) {
        int32_t r;
        s_tx_tc_baseline=BSP_LoRa_GetTxCompleteCount(); s_uart_done_seen=0U;
        r = BSP_LoRa_StartSend(s_tx_pending, s_tx_pending_len);
        if (r == 0) {
          s_tx_state    = LORA_TX_SENDING;
          s_tx_state_ms = now_ms;
        } else if (r < 0) {
          s_send_error_count++;
          s_tx_state = LORA_TX_IDLE;
          Lora_E22_ReportTx(4U);
        }
        /* r == 1: DMA still busy, stay and retry (bounded below). */
      }
      timeout_ms = Lora_E22_GetAuxWaitTimeoutMs();
      if ((s_tx_state == LORA_TX_WAIT_AUX) && ((uint32_t)(now_ms - s_tx_state_ms) > timeout_ms)) {
        s_tx_busy_count++;
        s_tx_state = LORA_TX_IDLE;
        Lora_E22_ReportTx(5U);
      }
      break;

    case LORA_TX_SENDING:
      if(!s_uart_done_seen && BSP_LoRa_GetTxCompleteCount()!=s_tx_tc_baseline) {
        s_uart_done_seen=1U; s_uart_done_ms=now_ms; s_uart_done_count++;
        Lora_E22_ReportTx(2U);
      }
      if(s_uart_done_seen && BSP_LoRa_IsReady() && (uint32_t)(now_ms-s_uart_done_ms)>=20U) {
        uint32_t air_ms;
        Lora_ConfigSnapshot_t config;
        uint32_t bps;
        Lora_E22_CopyConfig(&config);
        bps=Lora_E22_AirBps(&config);
        s_tx_frame_count++; s_module_idle_count++; s_last_tx_ms=now_ms; s_tx_state=LORA_TX_IDLE;
        Lora_E22_ReportTx(3U);
        if(bps) {
          air_ms=(((uint32_t)s_tx_pending_len*LORA_E22_BITS_PER_BYTE*1000U)+bps-1U)/bps;
          s_tx_gap_until_ms=now_ms+air_ms*(100U-LORA_E22_TX_DUTY_LIMIT_PCT)/LORA_E22_TX_DUTY_LIMIT_PCT;
        }
      } else if((!s_uart_done_seen && !BSP_LoRa_IsTxBusy()) ||
                (uint32_t)(now_ms-s_tx_state_ms)>Lora_E22_GetUartDmaTimeoutMs(s_tx_pending_len)+Lora_E22_GetAuxWaitTimeoutMs()) {
#if LORA_E22_LOCAL_CAPTURE
        uint8_t timed_out=(uint8_t)((uint32_t)(now_ms-s_tx_state_ms)>Lora_E22_GetUartDmaTimeoutMs(s_tx_pending_len)+Lora_E22_GetAuxWaitTimeoutMs());
#endif
        BSP_LoRa_AbortTx(); s_send_error_count++; s_tx_state=LORA_TX_IDLE;
#if LORA_E22_LOCAL_CAPTURE
        Lora_E22_ReportTx(timed_out?5U:4U);
#endif
      }
      break;

    case LORA_TX_IDLE:
    default:
      break;
  }
}

uint8_t Lora_E22_IsTransportIdle(void)
{
  if ((s_initialized == 0U) || (s_aux_present == 0U) || (s_local_failed != 0U)) { return 0U; }
  if (s_tx_state != LORA_TX_IDLE) { return 0U; }
  /* 强制静默期内同样报忙，MAVLink 调度器不编码、不消耗序号。 */
  if ((int32_t)(BSP_Time_GetTickMs() - s_tx_gap_until_ms) < 0) { return 0U; }
  return 1U;
}

Lora_Result_t Lora_E22_Send(const uint8_t *data, uint16_t len)
{
  if (data == 0 || len == 0U || len > sizeof(s_tx_pending)) { return LORA_RESULT_INVALID_PARAM; }
  if (s_initialized == 0U || !Lora_E22_ConfigReady() || Lora_E22_ConfigBusy()) { return LORA_RESULT_BUSY; }
  if (!Lora_E22_FrameAllowed(data,len)) { return LORA_RESULT_INVALID_PARAM; }
  if ((s_aux_present == 0U) || (s_local_failed != 0U)) { return LORA_RESULT_IO_ERROR; }

  /* One frame in flight at a time. While a frame is staged or sending,
     report BUSY so the MAVLink scheduler retries after its short backoff
     instead of overwriting the in-flight frame. */
  if (s_tx_state != LORA_TX_IDLE) {
    s_tx_busy_count++;
    return LORA_RESULT_BUSY;
  }
  /* 占空静默期内拒绝新帧，双保险(调度器正常情况下已被 IsTxIdle 挡住)。 */
  if ((int32_t)(BSP_Time_GetTickMs() - s_tx_gap_until_ms) < 0) {
    s_tx_busy_count++;
    return LORA_RESULT_BUSY;
  }

  memcpy(s_tx_pending, data, len);
  s_tx_pending_len = len;
  s_tx_state       = LORA_TX_WAIT_AUX;
  s_tx_state_ms    = BSP_Time_GetTickMs();
  Lora_E22_ReportTx(1U);

  /* Start immediately if the module is already idle; otherwise the state
     machine in Lora_E22_Service() carries it forward without ever blocking
     the comm task. */
  Lora_E22_TxStep(BSP_Time_GetTickMs());
  return LORA_RESULT_OK;
}

void Lora_E22_GetDebugInfo(Lora_DebugInfo_t *info)
{
  uint32_t primask;

  if (info == 0) { return; }

  primask = BSP_Critical_Enter();
  info->rx_frame_count    = s_rx_frame_count;
  info->tx_frame_count    = s_tx_frame_count;
  info->tx_busy_count     = s_tx_busy_count;
  info->crc_error_count   = s_crc_error_count;
  info->send_error_count  = s_send_error_count;
  info->parse_error_count = s_parse_error_count;
  info->rx_byte_count     = s_rx_byte_count;
  info->rx_drop_count     = s_rx_drop_count;
  info->rx_sequence_lost_count = s_rx_sequence_lost_count;
  info->rx_sequence_expected_count = Lora_E22_SaturatedAddU32(s_rx_frame_count, s_rx_sequence_lost_count);
  info->last_rx_ms        = s_last_rx_ms;
  info->last_tx_ms        = s_last_tx_ms;
  info->last_msg_id       = s_last_msg_id;
  BSP_Critical_Exit(primask);

  info->rx_loss_rate_x10  = Lora_E22_CalcLossRateX10(info->rx_sequence_lost_count, info->rx_sequence_expected_count);
  info->rx_overflow_count = BSP_LoRa_GetRxOverflowCount();
}

/** @brief 正常帧发送准入，事务期间禁止新提交。 */
uint8_t Lora_E22_IsTxIdle(void)
{ return (Lora_E22_ConfigReady() && !Lora_E22_ConfigBusy())?Lora_E22_IsTransportIdle():0U; }
/** @brief 硬件会话有效且无本机失败，供同层配置准入使用。 */
uint8_t Lora_E22_HasInitializedSession(void) { return (s_initialized && !s_local_failed)?1U:0U; }
/** @brief 清除模式切换前后的 MAVLink 边界，不清累计错误计数。 */
void Lora_E22_ResetReceiveBoundary(void)
{
  uint32_t key;
  BSP_LoRa_ResetRxBoundary(); Lora_E22_ResetParser();
  key=BSP_Critical_Enter(); s_rx_q_head=0U; s_rx_q_tail=0U; s_rx_q_count=0U;
  memset(s_rx_sequence_seen,0,sizeof(s_rx_sequence_seen)); BSP_Critical_Exit(key);
}
/** @brief 复制传输完成事实，命令事务 TC 不混入正常帧计数。 */
void Lora_E22_CopyTxFacts(uint32_t *uart_done,uint32_t *module_idle)
{
  uint32_t key=BSP_Critical_Enter();
  if(uart_done) { *uart_done=s_uart_done_count; } if(module_idle) { *module_idle=s_module_idle_count; }
  BSP_Critical_Exit(key);
}
