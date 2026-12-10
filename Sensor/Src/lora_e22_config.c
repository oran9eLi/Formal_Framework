/**
 * @file lora_e22_config.c
 * @brief Driver 层 E28-T12S / E22-400T30D 的独占串口配置状态机。
 * @details 两种模块共用在位检测、排空、限时写入、独立读回及退出确认。
 * 寄存器布局和模式引脚值由目标硬件选择；不调用 HAL、不处理业务请求。
 */
#include "lora_e22_config.h"
#include "lora_tx_power.h"
#include "lora_e22.h"
#include "bsp_lora.h"
#include "bsp_critical.h"
#include <string.h>
/** @brief 配置阶段；每个阶段只由 comm 任务推进。 */
typedef enum { CFG_IDLE=0, CFG_DRAIN, CFG_ENTER, CFG_READ_SEND, CFG_READ_WAIT,
  CFG_WRITE_SEND, CFG_WRITE_WAIT, CFG_VERIFY_SEND, CFG_VERIFY_WAIT, CFG_EXIT } ConfigPhase_t;
static ConfigPhase_t s_phase;
static Lora_ConfigSnapshot_t s_state,s_published;
#if LORA_RADIO_T12S
#define CONFIG_MODE            3U  /**< M2 已由 R3 上拉。 */
#define CONFIG_READ_LENGTH     6U
#define CONFIG_PARAM_OFFSET    1U
#define CONFIG_CHANNEL_INDEX   3U
#define CONFIG_PARAM_LENGTH    5U
#define CONFIG_STABLE_MS       120U
#else
#define CONFIG_MODE            2U
#define CONFIG_READ_LENGTH     10U
#define CONFIG_PARAM_OFFSET    3U
#define CONFIG_CHANNEL_INDEX   5U
#define CONFIG_PARAM_LENGTH    7U
#endif
static uint8_t s_before[7],s_rx[10],s_tx[7],s_rx_len,s_write,s_target,s_verified,s_exit_failed;
static uint8_t s_test_request,s_test_fixed,s_test_profile,s_baseline_pending;
static uint32_t s_started_ms,s_step_ms,s_uart_error,s_tx_tc;
/** @brief 发布短快照；禁止在临界区执行 UART 操作。 */
static void Config_Publish(void)
{ uint32_t key=BSP_Critical_Enter(); s_published=s_state; BSP_Critical_Exit(key); }
/** @brief 完成绑定事务号与操作目标，后续启动读取不能冒充旧写请求。 */
static void Config_Complete(void)
{
  s_state.completed_request_id=s_state.request_id; s_state.completed_result=s_state.result;
  s_state.completed_write=s_write; s_state.completed_channel=s_target; s_state.generation++;
}
/** @brief 清除硬件失效后的配置事实，显式中止在途事务并回正常模式。 */
void Lora_E22_ConfigInvalidate(void)
{
  BSP_LoRa_SetMode(0U);
  s_state.ready=0U; s_state.channel_known=0U; s_state.fixed_verified=0U; s_state.result=LORA_CFG_IO;
  if(s_state.busy) { Config_Complete(); }
  s_state.busy=0U; s_phase=CFG_IDLE; s_verified=0U; s_exit_failed=1U; Config_Publish();
}
#if LORA_RADIO_T12S
/** @brief 台架预设使用 9600 8N1、2 Mbps、地址 0、推挽输出且关闭 LBT。 */
static uint8_t Config_T12sBase(const uint8_t *p)
{
  return (uint8_t)(p[0] == 0U && p[1] == 0U && (p[2] & 0x3FU) == 0x17U &&
                   s_state.uart_format == 0U && (p[4] & 0x0CU) == 0x04U &&
                   Lora_T12sClassroomChannel(p[3]));
}

/** @brief 仅透明预设开放普通收发；发射功率在统一门控处独立验证。 */
static uint8_t Config_Profile(const uint8_t *p)
{
  return (uint8_t)(Config_T12sBase(p) && (p[4] & 0x80U) == 0U);
}

/** @brief 原样保留完整参数，仅切换定点位。 */
static void Config_BuildTestTarget(const uint8_t *actual,uint8_t fixed,uint8_t profile)
{
  (void)profile;
  memcpy(s_before, actual, CONFIG_PARAM_LENGTH);
  s_before[4] = (uint8_t)((s_before[4] & 0x7FU) | (fixed ? 0x80U : 0U));
}

/** @brief 按多制式 T12S V2.0 手册解码。连续模式空速自适应，频点取决于 UART。 */
static void Config_DecodeReadback(const uint8_t *p)
{
  static const uint32_t uart_baud[] = {1200U,4800U,9600U,19200U,57600U,115200U,460800U,921600U};
  static const uint32_t air_bps[] = {0U,1000U,5000U,10000U,50000U,100000U,1000000U,LORA_T12S_AIR_BPS};
  static const uint8_t step_mhz[] = {0U,1U,1U,1U,2U,2U,3U,5U};
  static const uint8_t continuous_step_mhz[] = {2U,4U,2U,2U,4U,4U,0U,0U};
  static const uint8_t power_dbm[] = {12U,10U,7U,4U};
  static const uint8_t uart_format[] = {0U,1U,2U,0U};
  uint8_t uart_code = (p[2] >> 3) & 7U;
  uint8_t air_code = p[2] & 7U;
  uint32_t step = air_code ? step_mhz[air_code] : continuous_step_mhz[uart_code];

  s_state.radio_address = (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
  s_state.uart_format = uart_format[p[2] >> 6];
  s_state.uart_baud = uart_baud[uart_code];
  s_state.air_bps = air_bps[air_code];
  s_state.channel = p[3];
  s_state.center_khz = step ? 2400000UL + (uint32_t)p[3] * step * 1000U : 0U;
  s_state.fixed_transmission = (p[4] >> 7) & 1U;
  s_state.lbt_enabled = (p[4] >> 3) & 1U;
  s_state.tx_power_dbm = power_dbm[p[4] & 3U];
  s_state.packet_bytes = 0U;
  s_state.net_id = 0U;
  s_state.channel_known = 1U;
}
#define Config_ClassChannel Lora_T12sClassroomChannel
#else
/** @brief 课堂基础参数校验。REG1低两位功率独立限制，允许超限模块继续读回和配置信道。 */
static uint8_t Config_Profile(const uint8_t *p)
{ return (p[0]==0U && p[1]==0U && p[2]==0U && p[3]==0x64U && (p[4]&0xE4U)==0U && (p[6]&0xF0U)==0U)?1U:0U; }
/** @brief 只允许课堂分组信道，不能借预设切换去修改信道。 */
static uint8_t Config_ClassChannel(uint8_t channel)
{ return (uint8_t)(channel==23U || channel==26U || channel==29U || channel==32U); }

/** @brief 只从当前硬件读回派生目标。保留功率、信道、WOR、保留位及所有寻址字段。 */
static void Config_BuildTestTarget(const uint8_t *actual,uint8_t fixed,uint8_t profile)
{
  memcpy(s_before,actual,7U);
  s_before[3]=(uint8_t)((actual[3]&0xF8U) | (profile==2U ? 0x03U : 0x04U));
  s_before[4]=(uint8_t)((actual[4]&0x3FU) | (profile==3U ? 0x80U : 0U));
  s_before[6]=(uint8_t)((actual[6]&0xAFU) | (fixed ? 0x40U : 0U) | (profile==1U ? 0x10U : 0U));
}
/** @brief 解码有效读回，供界面核对模块实际配置，包括与课堂预设不符的值。 */
static void Config_DecodeReadback(const uint8_t *registers)
{
  static const uint32_t uart_baud[] = {1200U, 2400U, 4800U, 9600U, 19200U, 38400U, 57600U, 115200U};
  /* E22-400T30D 的空速编码 0、1、2 均为 2.4 kbit/s，串口格式编码 0 和 3 均为 8N1。 */
  static const uint16_t air_bps[] = {2400U, 2400U, 2400U, 4800U, 9600U, 19200U, 38400U, 62500U};
  static const uint8_t uart_format[] = {0U, 1U, 2U, 0U};
  static const uint8_t packet_bytes[] = {240U, 128U, 64U, 32U};
  static const uint8_t tx_power_dbm[] = {30U, 27U, 24U, 21U};
  s_state.radio_address = (uint16_t)(((uint16_t)registers[0] << 8) | registers[1]);
  s_state.net_id = registers[2];
  s_state.uart_baud = uart_baud[registers[3] >> 5];
  s_state.uart_format = uart_format[(registers[3] >> 3) & 0x03U];
  s_state.air_bps = air_bps[registers[3] & 0x07U];
  s_state.packet_bytes = packet_bytes[registers[4] >> 6];
  s_state.tx_power_dbm = tx_power_dbm[registers[4] & 0x03U];
  s_state.channel = registers[5];
  s_state.center_khz = 410125UL + 1000UL * s_state.channel;
  s_state.fixed_transmission = (registers[6] >> 6) & 0x01U;
  s_state.lbt_enabled = (registers[6] >> 4) & 0x01U;
  s_state.channel_known = 1U;
}
#endif
/** @brief 更换阶段并启动有界等待。 */
static void Config_Phase(ConfigPhase_t phase,uint32_t now)
{ s_phase=phase; s_step_ms=now; }
/** @brief 恢复正常模式；尚未确认退出之前禁止正常发送。 */
static void Config_Exit(Lora_ConfigResult_t result,uint32_t now)
{
  s_state.result=result; s_state.ready=0U; s_verified=(result==LORA_CFG_READY)?1U:0U;
  BSP_LoRa_AbortTx(); BSP_LoRa_SetMode(0U); Lora_E22_ResetReceiveBoundary();
  Config_Phase(CFG_EXIT,now);
}
/** @brief 建立读写事务，原发送通过 DRAIN 阶段收尾。 */
static void Config_Begin(uint8_t write,uint8_t channel,uint32_t now)
{
  s_write=write; s_target=channel; s_verified=0U; s_exit_failed=0U;
  s_test_request=0U; s_baseline_pending=0U;
  s_state.fixed_verified=0U; s_state.test_profile=0U;
#if LORA_RADIO_T12S
  s_state.channel_known=0U;
#endif
  s_state.request_id++;
  s_state.busy=1U; s_state.ready=0U; s_state.result=LORA_CFG_BUSY;
  s_started_ms=now; s_uart_error=BSP_LoRa_GetUartErrorCount();
  Config_Phase(CFG_DRAIN,now); Config_Publish();
}
/** @brief 硬件重新初始化后读回，保留完成序号但撤销旧参数读回。 */
void Lora_E22_ConfigInit(uint32_t now_ms)
{ if(s_state.busy) { Lora_E22_ConfigInvalidate(); } s_state.channel_known=0U; Config_Begin(0U,0U,now_ms); }
/** @brief 显式应用所选信道；T12S 同时应用完整的课堂透明预设。 */
int32_t Lora_E22_ConfigRequest(uint8_t channel,uint32_t now_ms)
{
  if(s_state.busy) { return 1; }
#if LORA_RADIO_T12S
  if(!s_state.channel_known) { return -1; }
#else
  if(!s_state.ready) { return -1; }
#endif
  if(s_state.fixed_verified || !Lora_E22_HasInitializedSession() ||
     !Lora_E22_IsPresent() || !Config_ClassChannel(channel)) { return -1; }
  Config_Begin(1U,channel,now_ms); return 0;
}
/** @brief 重启或校验失败后仍允许重新读取硬件；仅核验正常模式退出后开放无线发送。 */
int32_t Lora_E22_ConfigTestProfile(uint8_t fixed,uint8_t profile,uint32_t now_ms)
{
  if(s_state.busy) { return 1; }
#if LORA_RADIO_T12S
  if (fixed && profile != 0U) { return -1; }
#endif
  if(fixed>1U || (fixed && profile>3U) || !Lora_E22_HasInitializedSession() || !Lora_E22_IsPresent()) { return -1; }
  Config_Begin(0U,0U,now_ms);
  s_test_request=1U; s_test_fixed=fixed; s_test_profile=fixed ? profile : 0U;
  return 0;
}
/** @brief 校验固定课堂字段。模式和试验变量可从刚上电读到的定点配置恢复。 */
static void Config_StartTestWrite(const uint8_t *actual,uint32_t now)
{
#if LORA_RADIO_T12S
  if (!Config_T12sBase(actual) ||
      (s_test_fixed && !Lora_TxPowerAllowed(s_state.channel_known,s_state.tx_power_dbm))) {
    Config_Exit(LORA_CFG_PROFILE,now);
    return;
  }
  Config_BuildTestTarget(actual,s_test_fixed,0U);
#else
  if(actual[0] || actual[1] || actual[2] || (actual[3]&0xF8U)!=0x60U ||
     (actual[4]&0x24U)!=0U || !Config_ClassChannel(actual[5]) || (actual[6]&0xA0U)!=0U ||
     (s_test_fixed && !Lora_TxPowerAllowed(s_state.channel_known,s_state.tx_power_dbm))) {
    Config_Exit(LORA_CFG_PROFILE,now);
    return;
  }
  /* 非基准组从定点基准派生。已经是基准时本次初读即提供基准证据。 */
  Config_BuildTestTarget(actual,s_test_fixed,0U);
  s_baseline_pending=(uint8_t)(s_test_profile!=0U && memcmp(s_before,actual,7U)!=0);
  if(!s_baseline_pending) { Config_BuildTestTarget(actual,s_test_fixed,s_test_profile); }
#endif
  Config_Phase(CFG_WRITE_SEND,now);
}
/** @brief 接收精确有界响应，不交给 MAVLink 解析器；多余字节视作协议异常。 */
static int32_t Config_ReadResponse(uint8_t expected)
{
  uint16_t available=BSP_LoRa_GetRxCount();
  if(available>(uint16_t)(expected-s_rx_len)) { return -1; }
  if(available) { s_rx_len=(uint8_t)(s_rx_len+BSP_LoRa_GetRxData(s_rx+s_rx_len,available)); }
  if(s_rx_len<expected || BSP_LoRa_IsTxBusy()) { return 0; }
  if(BSP_LoRa_GetTxCompleteCount()==s_tx_tc) { return -1; }
  return 1;
}
/** @brief 发送一次原始配置命令，缓存直到 DMA 完成。 */
static void Config_Send(uint8_t write,ConfigPhase_t wait,uint32_t now)
{
  int32_t result;
  uint16_t length;
#if LORA_RADIO_T12S
  if (write) {
    s_tx[0] = s_test_request ? 0xC2U : 0xC0U;
    memcpy(s_tx + 1U, s_before, CONFIG_PARAM_LENGTH);
    length = CONFIG_READ_LENGTH;
  } else {
    memset(s_tx, 0xC1, 3U);
    length = 3U;
  }
#else
  if(write && s_test_request) {
    s_tx[0]=0xC2U; s_tx[1]=3U; s_tx[2]=4U;
    memcpy(s_tx+3U,s_before+3U,4U); length=7U;
  } else {
    s_tx[0]=write?0xC0U:0xC1U; s_tx[1]=write?5U:0U; s_tx[2]=write?1U:7U; s_tx[3]=s_target;
    length=write?4U:3U;
  }
#endif
  s_rx_len=0U; BSP_LoRa_ResetRxBoundary(); s_tx_tc=BSP_LoRa_GetTxCompleteCount();
  result=BSP_LoRa_StartSend(s_tx,length);
  if(result==0) { if(write) { s_state.channel_known=0U; } Config_Phase(wait,now); }
  else if(result<0) { Config_Exit(LORA_CFG_IO,now); }
}
/** @brief 一次最多推进一阶段；所有失败均经过正常模式退出。 */
int32_t Lora_E22_ConfigService(uint32_t now)
{
  int32_t response;
  uint8_t profile;
  /* 已正常退出的试验校验失败保持关闸，可显式重试，避免自动重启误用未确认的配置。 */
  if(s_phase==CFG_IDLE) { return (s_exit_failed || (!s_test_request && s_state.result!=LORA_CFG_READY && s_state.result!=LORA_CFG_PROFILE))?-1:0; }
  if(s_phase!=CFG_EXIT && (BSP_LoRa_GetUartErrorCount()!=s_uart_error ||
     (uint32_t)(now-s_started_ms)>(s_test_request?9000U:2500U) ||
     (uint32_t)(now-s_step_ms)>((s_test_request && s_phase==CFG_DRAIN)?4500U:500U))) {
    Config_Exit((BSP_LoRa_GetUartErrorCount()!=s_uart_error)?LORA_CFG_IO:LORA_CFG_TIMEOUT,now);
  }
  switch(s_phase) {
    case CFG_DRAIN:
      if(Lora_E22_IsTransportIdle() && BSP_LoRa_IsReady()) {
        if(BSP_LoRa_GetUartBaud()!=9600U) { Config_Exit(LORA_CFG_PROFILE,now); break; }
        Lora_E22_ResetReceiveBoundary(); BSP_LoRa_SetMode(CONFIG_MODE); Config_Phase(CFG_ENTER,now);
      }
      break;
    case CFG_ENTER:
      if((uint32_t)(now-s_step_ms)>=20U && BSP_LoRa_IsReady()) { Config_Phase(CFG_READ_SEND,now); }
      break;
    case CFG_READ_SEND: case CFG_VERIFY_SEND:
      if(BSP_LoRa_IsReady() && (s_phase==CFG_READ_SEND || !s_test_request || (uint32_t)(now-s_step_ms)>=120U)) {
        Config_Send(0U,(s_phase==CFG_READ_SEND)?CFG_READ_WAIT:CFG_VERIFY_WAIT,now);
      }
      break;
    case CFG_WRITE_SEND:
      if(BSP_LoRa_IsReady()) { Config_Send(1U,CFG_WRITE_WAIT,now); }
      break;
    case CFG_WRITE_WAIT:
#if LORA_RADIO_T12S
      /* 手册给出的查询命令是 C1。收到写回显时先比对，最终仍须重新查询。 */
      response = Config_ReadResponse(CONFIG_READ_LENGTH);
      if (response < 0 || (response > 0 &&
          ((s_rx[0] != 0xC0U && s_rx[0] != s_tx[0]) ||
           memcmp(s_rx + 1U,s_before,CONFIG_PARAM_LENGTH) != 0))) {
        Config_Exit(LORA_CFG_VERIFY,now);
      } else if (BSP_LoRa_GetTxCompleteCount() != s_tx_tc && !BSP_LoRa_IsTxBusy() &&
                 BSP_LoRa_IsReady() && (uint32_t)(now - s_step_ms) >= CONFIG_STABLE_MS &&
                 (s_rx_len == 0U || s_rx_len == CONFIG_READ_LENGTH)) {
        Config_Phase(CFG_VERIFY_SEND,now);
      }
#else
      response=Config_ReadResponse(s_test_request?7U:4U);
      if(response<0) { Config_Exit(LORA_CFG_VERIFY,now); }
      else if(response>0) {
        if(s_rx[0]!=0xC1U || memcmp(s_rx+1U,s_tx+1U,s_test_request?6U:3U)!=0) { Config_Exit(LORA_CFG_VERIFY,now); }
        else { Config_Phase(CFG_VERIFY_SEND,now); }
      }
#endif
      break;
    case CFG_READ_WAIT: case CFG_VERIFY_WAIT:
      response=Config_ReadResponse(CONFIG_READ_LENGTH);
      if(response<0) { Config_Exit(LORA_CFG_VERIFY,now); }
      else if(response>0) {
        const uint8_t *actual = s_rx + CONFIG_PARAM_OFFSET;
#if LORA_RADIO_T12S
        if(s_rx[0]!=0xC0U) { Config_Exit(LORA_CFG_VERIFY,now); break; }
#else
        if(s_rx[0]!=0xC1U || s_rx[1]!=0U || s_rx[2]!=7U || s_rx[8]>83U) { Config_Exit(LORA_CFG_VERIFY,now); break; }
#endif
        Config_DecodeReadback(actual);
        profile=Config_Profile(actual);
        if(s_test_request && s_phase==CFG_READ_WAIT) { Config_StartTestWrite(actual,now); }
        else if(s_test_request) {
          if(memcmp(s_before,actual,CONFIG_PARAM_LENGTH)!=0) { Config_Exit(LORA_CFG_VERIFY,now); }
          else if(s_baseline_pending) {
            s_baseline_pending=0U;
            Config_BuildTestTarget(actual,s_test_fixed,s_test_profile);
            Config_Phase(CFG_WRITE_SEND,now);
          } else { Config_Exit(LORA_CFG_READY,now); }
        } else if(s_phase==CFG_VERIFY_WAIT) {
          Config_Exit((profile && memcmp(s_before,actual,CONFIG_PARAM_LENGTH)==0)?LORA_CFG_READY:LORA_CFG_VERIFY,now);
        }
#if LORA_RADIO_T12S
        else if(s_write) {
          s_before[0]=0U;
          s_before[1]=0U;
          s_before[2]=0x17U; /* 8N1、9600、2 Mbps FSK。 */
          s_before[3]=s_target;
          s_before[4]=(uint8_t)((actual[4] & 0x70U) | 0x07U); /* 只保留原 OPTION 的未定义位。 */
          if (memcmp(s_before,actual,CONFIG_PARAM_LENGTH)==0) { Config_Exit(LORA_CFG_READY,now); }
          else { Config_Phase(CFG_WRITE_SEND,now); }
        } else { Config_Exit(profile ? LORA_CFG_READY : LORA_CFG_PROFILE,now); }
#else
        else if(!profile) { Config_Exit(LORA_CFG_PROFILE,now); }
        else if(!s_write || s_state.channel==s_target) { Config_Exit(LORA_CFG_READY,now); }
        else {
          memcpy(s_before,actual,CONFIG_PARAM_LENGTH);
          s_before[CONFIG_CHANNEL_INDEX]=s_target;
          Config_Phase(CFG_WRITE_SEND,now);
        }
#endif
      }
      break;
    case CFG_EXIT:
      if(BSP_LoRa_GetUartErrorCount()!=s_uart_error) {
        s_state.result=LORA_CFG_IO; s_state.ready=0U; s_state.channel_known=0U;
        s_state.busy=0U; s_exit_failed=1U; Config_Complete(); s_phase=CFG_IDLE; break;
      }
      if((uint32_t)(now-s_step_ms)>=20U && BSP_LoRa_IsReady()) {
        /* 恢复正常模式后再主动探测 AUX，不信任拔出后的悬空高电平。 */
        if(!BSP_LoRa_ProbeAuxPresent() || BSP_LoRa_GetUartErrorCount()!=s_uart_error) {
          s_state.result=LORA_CFG_IO; s_state.channel_known=0U; s_verified=0U; s_exit_failed=1U;
        }
        Lora_E22_ResetReceiveBoundary(); s_state.ready=s_verified; s_state.busy=0U;
        if(s_verified && s_test_request && s_test_fixed) {
          s_state.fixed_verified=1U; s_state.test_profile=s_test_profile;
        }
        Config_Complete(); s_phase=CFG_IDLE;
      } else if((uint32_t)(now-s_step_ms)>500U) {
        s_state.ready=0U; s_state.channel_known=0U; s_state.busy=0U; s_state.result=LORA_CFG_TIMEOUT;
        s_exit_failed=1U; Config_Complete(); s_phase=CFG_IDLE;
      }
      break;
    default: break;
  }
  Config_Publish(); return (s_phase!=CFG_IDLE)?1:(s_exit_failed?-1:0);
}
/** @brief 配置期间暂停普通探测和恢复。 */
uint8_t Lora_E22_ConfigBusy(void) { return s_state.busy; }
/** @brief 所有普通无线帧共用此准入条件，配置口本地读写不受功率限制。 */
uint8_t Lora_E22_ConfigReady(void)
{
  return (uint8_t)(s_state.ready && !s_state.busy &&
                   Lora_TxPowerAllowed(s_state.channel_known, s_state.tx_power_dbm));
}
/** @brief 临界区复制已发布配置，不读取总线。 */
void Lora_E22_CopyConfig(Lora_ConfigSnapshot_t *out)
{ uint32_t key; if(!out) { return; } key=BSP_Critical_Enter(); *out=s_published; BSP_Critical_Exit(key); }
